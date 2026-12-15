# `chip_core.sv` — SoC Shell, Clocking & 1:2 Bridges

**Source file:** `src/chip_core.sv`
**Clock domains:** `clk` (2× external clock, 40 MHz / 25 ns), `clk_cpu` (1× ICG-gated CPU clock, 20 MHz / 50 ns), plus async SPI `sclk` domains inside `host_spi_slave` and `net_spi_slave`

---

## 1. The Big Idea

`chip_core.sv` is the synthesizable digital top level inside the GF180 padring. It glues the **1× compute cluster** (`datapath.sv` @ 20 MHz) to the **2× memory/IO subsystems** (`sdram_ctrl`, `mailbox`, `net_ni` @ 40 MHz) with:
- A glitch-free foundry Integrated Clock Gate (`icgtp_4`) generating `clk_cpu`,
- Two independent reset domains (`rst_n_sdram` vs `rst_n_datapath`),
- **Midpoint-only 1:2 clock-ratio bridges** (for both SDRAM and NET) that prevent ICG hold-skew violations and duplicate requests,
- A complete **quiescence & multi-run cleanup handshake** (`net_cleanup_q`), and
- Full padring electrical configuration (`OE`/`IE`/`CS`/`SL`/`PU`/`PD`) for all 6 input + 48 bidirectional pads.

---

## 2. Parameters & Port Interface

| Parameter | Default | Description |
|---|---|---|
| `NUM_INPUT_PADS` / `NUM_BIDIR_PADS` | *(required)* | `6` / `48` on `SLOT_1X0P5` (`SPI_EN = (NUM_BIDIR_PADS >= 48) && (NUM_INPUT_PADS >= 6)`) |
| `SDRAM_CLK_FREQ` / `SDRAM_MIN_CLK_FREQ` | `40` / `20` | Max/min SDRAM clock in MHz forwarded to `u_sdram_ctrl` |

| Port | Dir | Width | Domain | Description |
|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk` / async | External 2× clock & active-low reset from pads |
| `input_in`, `input_pu`, `input_pd` | in/out/out | `NUM_INPUT_PADS` | async/`sclk` | `in[2:0]` = host SPI; `in[5:3]` = NET SPI |
| `bidir_in/out/oe/ie/cs/sl/pu/pd` | in/out | `NUM_BIDIR_PADS` | `clk` / static | 48 bidirectional pad controls |
| `f_*` *(under `FORMAL`)* | out | various | `clk`/`clk_cpu` | Formal taps for `formal/chip_core_bridges.sby` |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/chip_core.sv`)

### 3.1 Dual Reset Synchronizer & 2× → 1× ICG Clock Divider

```systemverilog
  always_ff @(posedge clk) begin
    rst_n_q1       <= rst_n;
    rst_n_datapath <= rst_n_q1 & mb_core_rst_n;
    rst_n_sdram    <= rst_n_q1;
    if (!rst_n_datapath) clk_div_en <= 1'b1;
    else                 clk_div_en <= ~clk_div_en;
  end
```
- **Why two resets?** `rst_n_sdram = rst_n_q1` resets `sdram_ctrl`, `mailbox`, `host_spi_slave`, `net_spi_slave`, and `net_ni` **only** on external `rst_n`. `rst_n_datapath = rst_n_q1 & mb_core_rst_n` lets the host hold `datapath` in reset at power-on (while loading code over SPI) and reset only `datapath` on `CMD_HALT` without killing the mailbox or SDRAM!
- **Why `clk_div_en <= 1'b1` during reset?** Guarantees the very first `posedge clk` after `CMD_RUN` releases `rst_n_datapath` produces an immediate `clk_cpu` rising edge.
- Under `SYNTHESIS`/`__librelane__`, `u_cpu_clk_gate` is an explicit `(* keep *) gf180mcu_fd_sc_mcu7t5v0__icgtp_4` cell (`CLK=clk, E=clk_div_en, TE=0, Q=clk_cpu`).

### 3.2 Midpoint-Only 1:2 Clock-Ratio Bridge (SDRAM & NET)

```systemverilog
  always_ff @(posedge clk) begin
    if (!rst_n_sdram) begin
      req_valid_2x <= 1'b0; ... ready_hold <= 1'b0; ready_mid_q <= 1'b0;
    end else begin
      req_valid_2x <= dp_mem_valid; ...
      if (!dp_mem_valid || !req_valid_2x) begin
        req_done_2x <= 1'b0;
        ready_hold  <= 1'b0;
        if (!clk_div_en) ready_mid_q <= 1'b0;
      end else begin
        if (!clk_div_en) begin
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
          req_done_2x <= 1'b1;
          ready_hold  <= 1'b1;
          dout_hold   <= ctrl_mem_dout;
        end
      end
    end
  end

  always_ff @(posedge clk_cpu) begin
    rst_n_cpu <= rst_n_datapath;
    if (!rst_n_cpu) begin
      dp_ready_1x <= 1'b0; dp_dout_1x <= 32'd0; clk_cpu_div2_q <= 1'b0;
    end else begin
      dp_ready_1x    <= ready_mid_q;
      dp_dout_1x     <= dout_mid_q;
      clk_cpu_div2_q <= ~clk_cpu_div2_q;
    end
  end
```
Walk through **why every guard exists**:
1. **Why `ready_mid_q`/`dout_mid_q` ONLY update when `!clk_div_en` (midpoint edge):** `clk_cpu` lags `clk` by ICG + CTS skew. If a `clk`-domain FF changed on an active `clk_cpu` edge (`clk_div_en == 1`), it could race ahead of `clk_cpu` and cause a **hold violation** at `dp_ready_1x`/`dp_dout_1x`. Staging exclusively on `!clk_div_en` puts every transition **25 ns (half a `clk_cpu` cycle)** away from every `clk_cpu` rising edge!
2. **Why `ready_hold`/`dout_hold` exist:** When `ctrl_mem_ready` arrives on an active edge (`clk_div_en == 1`), we cannot update `ready_mid_q` yet — so `ready_hold`/`dout_hold` parks it for 1 `clk` cycle until the next `!clk_div_en` midpoint edge!
3. **Why `req_done_2x` exists:** `dp_mem_valid` stays `1` for multiple 2× `clk` cycles while `dp_ready_1x` travels back into `datapath`. `mux_valid = mb_busy ? mb_sd_valid : (req_valid_2x && !req_done_2x)` drops immediately when `req_done_2x <= 1`, preventing `sdram_ctrl` from launching a **duplicate** transaction!
4. **Why `&& !mb_busy`:** Prevents host mailbox SDRAM completions from leaking into the datapath bridge.
5. **Exact same 8-register bridge** is instantiated inside `g_hostif` for the `net_ni` core port (`net_req_valid_2x`, `net_req_done_2x`, `net_ready_hold`, `net_ready_mid_q`, `net_rdata_mid_q`, `net_ready_1x`, `net_rdata_1x`).

### 3.3 Quiescence & Multi-Run `net_cleanup_q` Handshake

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
- **Why `net_cleanup_q` stays `1` across `CMD_HALT` until the next `CMD_RUN`:**
  - Before the *first* `RUN` (`mb_core_rst_n = 0, dp_done_2x = 0`): `net_cleanup_q == 0`, so pre-RUN bring-up packets can buffer for program 1.
  - Once program 1 finishes (`start_cleanup == 1`): `net_cleanup_q <= 1`, instructing `net_ni` to purge stale RX queues, drop incoming `OP_WRITE`s, and finish draining queued TX packets → `net_quiescent = 1` → `cluster_done = 1` (`STATUS.DONE`).
  - When host sends `CMD_HALT` (`mb_core_rst_n` drops `1 → 0`): `else if (mb_core_rst_n && !dp_done_2x)` is **false**, so `net_cleanup_q` **stays `1`** while halted (post-halt switch packets cannot leak into program 2!).
  - When host sends `CMD_RUN` for program 2 (`mb_core_rst_n = 1, dp_done_2x = 0`): `net_cleanup_q` clears cleanly back to `0`!

### 3.4 GPIO Input Synchronizer & Padring Map (`SLOT_1X0P5`, `SPI_EN = 1`)
- `gpio_in_sync[1:0]` 2-FF synchronizes async `bidir_in[43]` into `clk` before `net_ni.gpio_in_i`.
- Pad assignments:
  - `input[2:0]` = host SPI (`sclk/mosi` `PD=1`, `cs_n` `PU=1`), `input[5:3]` = NET SPI (`sclk/mosi` `PD=1`, `cs_n` `PU=1`).
  - `bidir[15:0]` = `sdram_dq` (`OE=sdram_dq_oe, IE=~sdram_dq_oe`), `bidir[42:16]` = SDRAM addr/ba/dqm/ctrl/init_done/cs_id (`OE=1, IE=0`).
  - `bidir[43]` = `gpio` (`CS=1` Schmitt, `SL=1` slow slew, `PU=IE=~gpio_oe`), `bidir[44]` = `net_tx_rdy` (`SL=1`), `bidir[45]` = `clk_cpu_div2_q` (`SL=1`, slow slew on `[45:43]` limits SSO noise onto adjacent `sdram_cs_id[2:0]`).
  - `bidir[46]` = host SPI MISO (`OE=mb_miso_oe, IE=0`), `bidir[47]` = NET SPI MISO (`OE=spi_s_miso_oe, IE=0`).

---

## 4. Deep Cycle-by-Cycle Worked Traces (Both Bridge Arrival Phases)

### Case A: `ctrl_mem_ready` Arrives on an ACTIVE `clk_cpu` Edge (`clk_div_en == 1`)
```
  clk (2x) edge :  E0 (div=1)       E1 (div=0, MID)  E2 (div=1, ACT)  E3 (div=0, MID)  E4 (div=1, ACT)
  clk_cpu       :  RISES            (low)            RISES            (low)            RISES
  --------------+------------------+----------------+----------------+----------------+----------------
  ctrl_ready    :  1 (ARRIVED!)     0                0                0                0
  AT posedge    :  div==1! Park in  div==0! Move     clk_cpu samples  div==0! Clear    dp_mem_valid=0
                   ready_hold<=1,   hold -> mid_q!   ready_mid_q=1    ready_mid_q<=0   clears
                   req_done_2x<=1   ready_hold<=0    into dp_ready_1x!                 req_done_2x<=0
```

### Case B: `ctrl_mem_ready` Arrives on a MIDPOINT Edge (`clk_div_en == 0`)
- Writes **directly** into `ready_mid_q <= 1, dout_mid_q <= ctrl_mem_dout, req_done_2x <= 1` on that midpoint edge (skipping `ready_hold`), delivering 25 ns setup and 25 ns hold margin into the next `clk_cpu` edge!

---

## 5. Verification & Waveform Tour

- **`tb/chip_quiescence_tb.sv`**: Proves every link in the quiescence chain (`req_valid_2x`, `net_req_valid_2x`, TX drain over real SPI pads, `net_cleanup_q` persistence across `HALT → RUN`).
- **`formal/chip_core_bridges.sby`**: Unbounded multiclock `abc pdr` proof of midpoint-only staging, zero `mb_busy` cross-leak, and `cluster_done` quiescence safety.
- **`tb/chip_e2e_tb.sv` + `tb/chip_e2e_env.svh`** (`make e2e`, `make e2e-stress`, `make gls-sdf`): Zero-force full-chip verification over external pads.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.*`:
- **Two-clock divider & ICG (`357.59 µs`):** `clk_cpu` rises strictly when `clk_div_en = 1`.
- **Midpoint staging (`370.04 – 372.50 µs`):** `ready_mid_q`/`dout_mid_q` update *only* when `clk_div_en == 0`.
- **SDRAM mux handover & quiescence (`412.19 – 422.89 µs`):** `quiescent=1` (`412.24 µs`) → `cleanup_done_q=1` (`412.31 µs`) → `mb_core_rst_n=0` (`416.01 µs`) → `mb_busy=1` for host `CMD_READ` (`421.71 µs`).
