# `chip_core.sv` — SoC Shell, Clocking & 1:2 Bridges

**Source file:** `src/chip_core.sv`
**Clock domains:** `clk` (2× external clock) and `clk_cpu` (1× ICG-gated CPU clock)

---

## 1. Purpose

`chip_core.sv` is the synthesizable digital top level inside the padring. It integrates:
- **Clock generation:** 2× `clk` → 1× `clk_cpu` via a foundry Integrated Clock Gate (`icgtp_4`).
- **Dual reset domains:** `rst_n_sdram` (always alive while external `rst_n=1`) vs `rst_n_datapath` (gated by mailbox `RUN`/`HALT`).
- **Midpoint-only 1:2 clock-ratio bridges** between `datapath` (1×) and both `sdram_ctrl` (2×) and `net_ni` (2×).
- **Host interface (`g_hostif` when `SPI_EN == 1`):** `host_spi_slave`, `mailbox`, SDRAM port mux, `net_spi_slave`, and `net_ni`.
- **Quiescence & cleanup handshake:** guarantees every in-flight SDRAM and NET transaction drains before `STATUS.DONE` unlocks `CMD_HALT`.
- **Pad mapping:** assigns all 6 dedicated input pads and 48 bidirectional pads (`sdram_*`, host SPI, switch SPI, spares, pull-ups/downs, `OE`/`IE`).

---

## 2. Schematic

```
                     ┌──────────────────────────────────────────────────────────┐
  clk ──────────────►│ rst_n sync & clk_div_en toggle                           │
  rst_n ────────────►│   rst_n_sdram    = rst_n_q1 (SDRAM, SPI, mailbox, NI)    │
                     │   rst_n_datapath = rst_n_q1 & mb_core_rst_n (cores)      │
                     │   icgtp_4(CLK=clk, E=clk_div_en) ──► clk_cpu (1x)        │
                     └──────────────────────────────────────────────────────────┘

  ┌────────────┐  req(1x)   ┌─────────────────────┐  mux (mb_busy?)  ┌────────────┐
  │  datapath  ├───────────►│ 1:2 SDRAM Bridge    ├─────────────────►│ sdram_ctrl │◄─► bidir[42:0]
  │  (clk_cpu) │◄───────────┤ midpoint staging    │◄─────────────────┤   (2x clk) │
  │            │ ready(1x)  │ (clk_div_en == 0)   │        ▲         └────────────┘
  │            │            └─────────────────────┘        │ mb_sd_*
  │            │                                     ┌─────┴──────┐
  │            │  net_req   ┌─────────────────────┐  │  mailbox   │◄── host_spi_slave (clk & sclk) ◄─► in[2:0], bi[46]
  │            ├───────────►│ 1:2 NET Bridge      │  │  (2x clk)  │
  │            │◄───────────┤ midpoint staging    │  └─────┬──────┘
  │            │ net_resp   └─────────┬───────────┘        │ host_we/sel
  │            │                      ▼                    ▼
  │            │            ┌──────────────────────────────────────┐
  │            │            │         net_ni  (clk & sclk)         │◄─► in[5:3], bi[47]
  └────────────┘            └──────────────────────────────────────┘
```

---

## 3. Clocking & Reset Architecture

### 2× → 1× Integrated Clock Gate

```systemverilog
always_ff @(posedge clk) begin
  rst_n_q1       <= rst_n;
  rst_n_datapath <= rst_n_q1 & mb_core_rst_n;
  rst_n_sdram    <= rst_n_q1;
  if (!rst_n_datapath) clk_div_en <= 1'b1;
  else                 clk_div_en <= ~clk_div_en;
end
```

```
clk        : _|¯|_|¯|_|¯|_|¯|_|¯|_
clk_div_en : ¯¯¯|___|¯¯¯|___|¯¯¯|_
clk_cpu    : _|¯|_____|¯|_____|¯|_   (rises only when clk_div_en == 1)
```

- In synthesis (`__librelane__` or `SYNTHESIS`), `u_cpu_clk_gate` is an explicit `(* keep *) gf180mcu_fd_sc_mcu7t5v0__icgtp_4` cell.
- In simulation, a negative-level latch (`always_latch if (!clk) clk_gate_en_lat = clk_div_en`) ANDed with `clk` models the glitch-free ICG.
- Resetting `clk_div_en <= 1'b1` while `!rst_n_datapath` guarantees the first rising `clk` after `RUN` releases `rst_n_datapath` produces an immediate `clk_cpu` edge.

### Why Two Reset Domains?

`rst_n_datapath = rst_n_q1 & mb_core_rst_n`, whereas `rst_n_sdram = rst_n_q1`:
- At power-on, `mailbox` boots with `mb_core_rst_n = 0`, holding the cores in reset while `sdram_ctrl` finishes its 200 µs init and the host loads the program via SPI.
- When the host issues `CMD_HALT`, `mb_core_rst_n` returns to `0`, resetting only `datapath` (including flushing the I$ and resetting all core PCs) while leaving `sdram_ctrl`, `host_spi_slave`, `mailbox`, `net_spi_slave`, and `net_ni` untouched.

---

## 4. Midpoint-Only 1:2 Clock-Ratio Bridge

### The Problem It Solves

`clk_cpu` passes through an ICG cell, so its rising edge is delayed relative to `clk` by insertion skew. If a 2× register (`clk` domain) changed its output on the same `clk` edge that drives `clk_cpu` (`clk_div_en == 1`), that transition could race ahead of the skewed `clk_cpu` clock tree and cause a **hold-time violation** at the 1× receiver.

### The Fix: Stage Outputs Only on `clk_div_en == 0`

```systemverilog
if (!clk_div_en) begin
  // Midpoint edge (half a clk_cpu period away from clk_cpu posedge):
  // safe to launch into clk_cpu domain!
  if (ctrl_mem_ready && !mb_busy) begin
    req_done_2x <= 1'b1;
    ready_mid_q <= 1'b1;
    dout_mid_q  <= ctrl_mem_dout;
    ready_hold  <= 1'b0;
  end else begin
    ready_mid_q <= ready_hold;
    dout_mid_q  <= dout_hold;
    ready_hold  <= 1'b0;
  end
end else if (ctrl_mem_ready && !mb_busy) begin
  // Active clk_cpu edge: park the response in *_hold until the next midpoint edge
  req_done_2x <= 1'b1;
  ready_hold  <= 1'b1;
  dout_hold   <= ctrl_mem_dout;
end
```

Timeline when `ctrl_mem_ready` arrives on an active `clk_cpu` edge (`clk_div_en == 1`):

```
clk (2x)    : _|¯|_|¯|_|¯|_|¯|_
clk_div_en  : ¯¯¯|___|¯¯¯|___|¯
clk_cpu(1x) : _|¯|_____|¯|_____
ctrl_ready  : ___|¯¯¯|_________   (arrives at clk_div_en == 1)
ready_hold  : _______|¯¯¯|_____   (parked for 1 half-cycle)
ready_mid_q : ___________|¯¯¯|_   (launched at clk_div_en == 0 — 1/2 clk_cpu setup & hold!)
dp_ready_1x : _______________|¯   (sampled cleanly on next clk_cpu posedge)
```

Key guards:
- `req_done_2x` gates `mux_valid = mb_busy ? mb_sd_valid : (req_valid_2x && !req_done_2x)` so each 1× request triggers at most one SDRAM transaction.
- `!mb_busy` ensures the datapath bridge ignores `ctrl_mem_ready` pulses belonging to the host mailbox.
- `ready_mid_q` and `dout_mid_q` carry `(* keep *)` attributes so synthesis preserves the clean staging boundary.
- The exact same bridge pattern is instantiated inside `g_hostif` for the `net_ni` core port (`net_ready_mid_q` / `net_rdata_mid_q`).

---

## 5. Quiescence & Cleanup Handshake

Before the host issues `CMD_HALT`, the chip must prove that:
1. All 4 cores executed `HALT` and drained all local LSU/I$/arbiter transactions (`dp_quiescent` → `dp_done_2x`).
2. Both 1:2 bridges are completely empty (`bridges_idle`).
3. `net_ni` has finished transmitting any queued TX packets and discarded stale RX packets (`net_quiescent`).

```systemverilog
wire bridges_idle  = !req_valid_2x && !req_done_2x && !ready_hold && !ready_mid_q &&
                     !net_req_valid_2x && !net_req_done_2x && !net_ready_hold && !net_ready_mid_q;
wire start_cleanup = mb_core_rst_n && dp_done_2x && bridges_idle;
wire cluster_done  = start_cleanup && net_quiescent;

always_ff @(posedge clk) begin
  if (!rst_n_sdram)                     net_cleanup_q <= 1'b0;
  else if (start_cleanup)               net_cleanup_q <= 1'b1;
  else if (mb_core_rst_n && !dp_done_2x) net_cleanup_q <= 1'b0;
end
```

Notice the subtle `net_cleanup_q` lifecycle:
- **Before first `RUN`:** `net_cleanup_q == 0`, so pre-RUN bring-up packets can buffer for program 1.
- **On `start_cleanup`:** `net_cleanup_q` latches to `1`, telling `net_ni` to drop post-halt deliveries so they cannot leak into run N+1.
- **Across `HALT`:** `mb_core_rst_n` drops to `0`, so `net_cleanup_q` **stays `1`** while halted.
- **On next `RUN`:** `mb_core_rst_n` goes `1` while `dp_done_2x == 0`, cleanly releasing `net_cleanup_q <= 0`.

---

## 6. Slot Gating (`SPI_EN`) & Pad Map

`localparam bit SPI_EN = (NUM_BIDIR_PADS >= 48) && (NUM_INPUT_PADS >= 6);`

- When `SPI_EN == 1` (`SLOT_1X0P5`), `g_hostif` instantiates `host_spi_slave`, `mailbox`, the NET 1:2 bridge, and (if `NET_RING_EN` is defined) `net_spi_slave` + `net_ni`.
- When `SPI_EN == 0`, `g_no_hostif` ties `mb_core_rst_n = 1` (cores free-run from `PC = 0`), `mb_busy = 0`, and `net_ready_1x = 1` / `net_rdata_1x = 0`.

| Pad Index | Signal | `OE` | `IE` | `PU` / `PD` |
|---|---|---|---|---|
| `input[0]` | Mailbox `spi_sclk` | — | — | `PD = 1` |
| `input[1]` | Mailbox `spi_mosi` | — | — | `PD = 1` |
| `input[2]` | Mailbox `spi_cs_n` | — | — | `PU = 1` |
| `input[3]` | Switch NET `spi_s_sclk` | — | — | `PD = 1` |
| `input[4]` | Switch NET `spi_s_mosi` | — | — | `PD = 1` |
| `input[5]` | Switch NET `spi_s_cs_n` | — | — | `PU = 1` |
| `bidir[15:0]` | `sdram_dq[15:0]` | `sdram_dq_oe` | `~sdram_dq_oe` | `0` |
| `bidir[28:16]` | `sdram_addr[12:0]` | `1` | `0` | `0` |
| `bidir[30:29]` | `sdram_ba[1:0]` | `1` | `0` | `0` |
| `bidir[32:31]` | `sdram_dqm[1:0]` | `1` | `0` | `0` |
| `bidir[38:33]` | `csn`, `rasn`, `casn`, `wen`, `cke`, `clk` | `1` | `0` | `0` |
| `bidir[39]` | `sdram_init_done` | `1` | `0` | `0` |
| `bidir[42:40]` | `sdram_cs_id[2:0]` | `1` | `0` | `0` |
| `bidir[43]` | `gpio` (`0xF000_0010`) | `gpio_oe` | `~gpio_oe` | `PU = ~gpio_oe` |
| `bidir[44]` | `net_tx_rdy` (`\|tx_elig`) | `1` | `0` | `0` |
| `bidir[45]` | `clk_cpu_div2` (diag toggle) | `1` | `0` | `0` |
| `bidir[46]` | Mailbox `spi_miso` | `mb_miso_oe` | `0` | `0` |
| `bidir[47]` | Switch NET `spi_s_miso` | `spi_s_miso_oe` | `0` | `0` |

`bidir_ie` is gated to `sdram_dq[15:0]` (`~sdram_dq_oe`) and `bidir[43]` (`~gpio_oe` when `SPI_EN == 1`) so tri-stated MISO and output pads never enable unused input receivers. When `SPI_EN == 1`, `bidir_cs[43] = 1` (Schmitt trigger input on `gpio`) and `bidir_sl[45:43] = 3'b111` (slow slew to limit SSO noise on adjacent `sdram_cs_id[2:0]`); all other `bidir_cs`, `bidir_sl`, and `bidir_pd` bits are `0`. `bidir_in[43]` passes through a 2-FF `clk`-domain synchronizer (`gpio_in_sync`) before entering `net_ni`. In `librelane/slots/slot_1x0p5.yaml`, all 8 SPI pads (`input[5:0]`, `bidir[47:46]`) sit together on `PAD_NORTH` and `bidir[45:38]` sit on `PAD_WEST`.

---

## 7. Verification

- **`tb/chip_quiescence_tb.sv`** (`make halt-quiesce-check`):
  - Forces `mb_core_rst_n`, `dp_quiescent`, `req_valid_2x`, and `net_req_valid_2x` on a real `chip_core` instance to verify every link in the quiescence chain:
    1. A pending SDRAM bridge (`req_valid_2x=1`) blocks both `cluster_done` and `net_cleanup_q` even when `dp_quiescent=1`.
    2. A pending NET bridge (`net_req_valid_2x=1`) likewise blocks completion.
    3. Once both bridges drain, `net_cleanup_q` asserts, partial TX buffers clear, while a complete queued TX packet holds `cluster_done` low until the switch drains it over real pads `input[5:3]` + `bidir[47]` (`bidir_oe[47]` checked every bit).
    4. Across `HALT` (`running=0`), `net_cleanup_q` stays asserted; on the next `RUN` (`running=1`), `net_cleanup_q` cleanly releases.
- **`tb/chip_e2e_tb.sv` + `tb/chip_e2e_env.svh`** (`make e2e`, `make e2e-stress`):
  - Zero-force full-chip verification over external pads: real 200 µs SDRAM init, SPI mailbox program load + readback, 4-core execution of `e2e_prog.s` (SMEM, FPU, collectives, NET loopback, SDRAM stores, `FENCE.I`, `HALT`), `CMD_HALT`, host readback of all 28 result words, and a second `CMD_RUN` restart without resetting the chip.
  - Monitors every output pad for `X`-leaks (`x_leaks == 0`) and checks SDR SDRAM model AC timing errors (`== 0`).
- **`formal/chip_core_bridges.sby`** (`make formal`): unbounded multiclock `abc pdr` proof of the 1:2 SDRAM/NET staging FFs, zero `mb_busy` cross-leak, and `cluster_done` quiescence safety.
- **`tb/prog_sdram_tb.sv`** (`make run-prog-sdram PROG=tb/halt_quiesce.s PLUSARGS=+EXPECT_HALT_PENDING`):
  - Replicates `chip_core`'s 1:2 bridge and verifies that halting at the end of a cache line while a prefetched refill is in flight never asserts `DONE` early and hands SDRAM cleanly back to the host.

---

## 8. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.*`:

- **Two-clock divider & ICG (`357.59 µs` onward):** Add `clk` (25 ns, 40 MHz), `clk_div_en`, and `clk_cpu` (50 ns, 20 MHz). Observe `clk_cpu` rising strictly on alternating `clk` edges when `clk_div_en = 1`, and `rst_n_datapath` releasing cleanly after `mb_core_rst_n = 1` (`357.59 µs`).
- **Midpoint 2× → 1× staging (`370.04 – 372.50 µs`):** Watch `dp_mem_valid → req_valid_2x` launch into `u_sdram_ctrl`, and `ready_mid_q` / `dout_mid_q` update *only* when `clk_div_en == 0` so `dp_ready_1x` / `dp_dout_1x` have a full 25 ns setup/hold margin into `clk_cpu`.
- **SDRAM mux handover & quiescence (`412.19 – 422.89 µs`):** Watch `u_datapath.quiescent = 1` (`412.24 µs`) → `g_hostif.u_net_ni.cleanup_done_q = 1` (`412.31 µs`) → `mb_core_rst_n = 0` (`416.01 µs`), after which `mb_busy = 1` hands `u_sdram_ctrl` back to `u_mailbox` for host `CMD_READ` (`421.71 µs`).
