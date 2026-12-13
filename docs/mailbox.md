# `mailbox.sv` — Host Control & SDRAM Boot Mailbox

**Source file:** `src/mailbox.sv`
**Clock domain:** `clk` (2× chip clock; reset **only** by external `rst_n_sdram`, never by `HALT`)

---

## 1. Purpose

`mailbox.sv` is the host's control plane for bringing up, programming, running, halting, and reading results back from the 4-core cluster. It:
- Exposes 8 host registers over `host_spi_slave.sv`
- Streams arbitrary-length SDRAM `WRITE` (via an 8-word FIFO) and `READ` (with 1-word prefetch) transfers while cores are halted
- Controls core execution via `core_rst_n` (`RUN`/`HALT`) and `entry_pc`
- Sidebands host writes/reads of `NET_CFG` and `NET_CTRL` directly to `net_ni.sv`

---

## 2. Schematic

```
  From host_spi_slave: byte8_i, frame_done_i, cmd_rnw_i, cmd_addr_i, rx_data_i
        │                                                       ▲
        │                                                       │ tx_data_o, tx_load_o
        ▼                                                       │ (comb at byte8_i)
  ┌─────────────────────────────────────────────────────────────┴──────┐
  │                         mailbox.sv                                 │
  │                                                                    │
  │  Registers: ID("FRNX"), STATUS, ARG0[27:0], ARG1[31:0], err_q      │
  │  Core Ctl:  core_rst_n_q (0=HALT, 1=RUN), entry_w -> entry_pc      │
  │                                                                    │
  │  FSM: S_IDLE ──(CMD_WRITE)──► S_W_WAIT ──► [ 8-entry Write FIFO ]──┼──► sd_valid/addr/
  │          │                                  {arg0_byte, rx_data}   │    din/wmask
  │          └───(CMD_READ)───► S_R_PRIME ◄────────────────────────────┼──◄ sd_ready/dout
  │                                │ sd_ready                          │
  │                                ▼                                   │
  │                           S_R_WAITDATA (readback -> REG_DATA)      │
  │                                                                    │
  │  NET Sideband (REG_NETCFG/NETCTL) ─────────────────────────────────┼──► net_we/sel/wdata
  └────────────────────────────────────────────────────────────────────┘
```

---

## 3. Register, Command & Error Tables

### Registers (`cmd_addr_i[6:0]`)

| Addr | Name | R/W | Contents / Behavior |
|---|---|---|---|
| `0x00` | `REG_ID` | R | `32'h4652_4E58` (`"FRNX"`) |
| `0x04` | `REG_STATUS` | R | `{16'h0, err_q[7:0], 4'b0, (core_rst_n_q & done_i), mem_rdy_i, core_rst_n_q, busy_c}` |
| `0x08` | `REG_CMD` | W | Command opcode in `rx_data_i[7:0]` |
| `0x0C` | `REG_ARG0` | R/W | 28-bit **word address** (`sd_addr = {arg0[25:0], 2'b00}`); auto-increments on each `DATA` word |
| `0x10` | `REG_ARG1` | R/W | Transfer word count (`count`) |
| `0x14` | `REG_DATA` | R/W | Data stream port (reads outside `S_R_WAITDATA` return `0` and set error) |
| `0x20` | `REG_NETCFG` | R/W | Sideband to `net_ni` (`net_sel = 0`; reads `net_cfg_rdata`) |
| `0x24` | `REG_NETCTL` | R/W | Sideband to `net_ni` (`net_sel = 1`; writes `net_enable`, reads `net_ctrl_rdata`) |

### Commands (`REG_CMD`) & Error Codes (`STATUS[15:8]`)

| CMD | Code | Action & Preconditions |
|---|---|---|
| `CMD_NOP` | `8'h01` | When idle: clears `err_q`. When `busy_c`: **aborts** active transfer, resets FIFO pointers/count, sets `ERR_CMD_BUSY` (any in-flight `sd_valid` finishes cleanly). |
| `CMD_WRITE` | `8'h02` | Requires `!core_rst_n_q` (else `ERR_RUN`) and `arg1 != 0` (else `ERR_ARG`). Enters `S_W_WAIT`. |
| `CMD_READ` | `8'h03` | Requires `!core_rst_n_q` and `arg1 != 0`. Issues word-0 SDRAM prefetch and enters `S_R_PRIME`. |
| `CMD_RUN` | `8'h04` | Requires `!core_rst_n_q` (else `ERR_RUN`) and `arg0 < PROG_END (0x1000)` (else `ERR_ARG`). Latches `entry_pc = arg0 << 2` and sets `core_rst_n_q <= 1`. |
| `CMD_HALT` | `8'h05` | If `core_rst_n_q == 1`, requires `done_i == 1` (quiescent, else `ERR_RUN`). Clears `core_rst_n_q <= 0`. |
| `CMD_ACK` | `8'h06` | Clears sticky `err_q <= 8'h00`. |

Error codes: `0x01` `ERR_ILLEGAL`, `0x02` `ERR_CMD_BUSY`, `0x03` `ERR_DIR`, `0x04` `ERR_ARG`, `0x05` `ERR_FIFO`, `0x06` `ERR_RUN`, `0x10` `ERR_NO_XFER`.

---

## 4. Key Implementation Details

### 4.1 8-Entry Write FIFO & Single-Writer Bookkeeping

SDRAM forced refreshes or slow page conflicts can stall longer than an SPI frame. Storing `{arg0_byte, rx_data_i}` in an 8-entry FIFO (`fifo_q[0:7]`, 60 bits wide) lets the host stream `DATA` frames back-to-back without polling between words:

```systemverilog
wire nop_abort = cmd_frame && busy_c && (rx_data_i[7:0] == CMD_NOP);
wire fifo_push = data_frame && (state == S_W_WAIT) && !fifo_full && !nop_abort;
wire fifo_pop  = (fifo_cnt != 4'd0) && !sd_valid && !nop_abort;

// Single update site handles simultaneous push + pop and NOP abort atomically:
if (nop_abort) begin
  fifo_cnt <= 4'd0; fifo_wp <= 3'd0; fifo_rp <= 3'd0;
end else begin
  fifo_cnt <= fifo_cnt + {3'b0, fifo_push} - {3'b0, fifo_pop};
end
```

`busy_c = (state != S_IDLE) || sd_valid || (fifo_cnt != 4'd0)` remains high until the very last queued FIFO word has been accepted and acknowledged by `sdram_ctrl`.

### 4.2 Prefetch Read Pipeline

Because `host_spi_slave` needs `tx_data_o` immediately at `byte8_i` (bit 7), `mailbox` cannot wait for an SDRAM read after seeing a `REG_DATA` read command. Instead:
- `CMD_READ` immediately kicks off word 0 (`S_R_PRIME`) and latches `sd_dout` into `readback` (`S_R_WAITDATA`).
- When the host reads `REG_DATA`, `host_spi_slave` latches `readback` via `tx_load_o` at `byte8_i`, and on that same `posedge clk` the mailbox advances `arg0`/`count` and (if `count > 1`) immediately starts prefetching `arg0 + 1` (`{arg0_next[25:0], 2'b00}`, computed via a balanced 4×7-bit parallel-prefix incrementer shared with `arg0 <= arg0_next` to meet 40 MHz `clk` timing; proven equivalent to `arg0 + 28'd1` and `{arg0[25:0], 2'b00} + 28'd4` in `formal/opt_equiv.sby`). That overlaps SDRAM read + refresh latency with the remaining 40 `sclk` cycles of the 48-bit frame (8-bit dummy byte + 32-bit MISO shift-out), enabling back-to-back reads near full `clk` speed.
- If the host streams a `DATA` read too early (still in `S_R_PRIME`, e.g. right after `CMD_READ` before initial word-0 prefetch completes), `mailbox` returns `0` and flags `ERR_DIR` without advancing `arg0`/`count`.

---

## 5. Verification

- **`tb/mailbox_tb.sv`** (15+ numbered test suites against a programmable-latency/stallable SDRAM responder):
  - Tests 1–6: Reset state (`core_rst_n=0`), `ID`, `STATUS`, `HALT`, 3-word `WRITE` + `ARG0` auto-increment, 3-word `READ` readback.
  - Tests 7–13: Every error code (`ERR_NO_XFER`, `ERR_ILLEGAL`, `ERR_ARG` on count=0 and `RUN >= 0x1000`, `ERR_CMD_BUSY`, `ERR_DIR`), `NOP`/`ACK` error clearing, mid-frame abort + `NOP` abort recovery.
  - Test 14: Full `RUN`/`HALT`/`DONE` matrix — verifies `WRITE`/`READ`/`RUN`/`HALT` all return `ERR_RUN` (`0x06`) while `CORES_RUN` without `DONE`, and that `WRITE`/`READ` stay rejected even when `DONE=1` until `CMD_HALT` completes.
  - Tests 15a–15k: Stalled-SDRAM FIFO fill/drain (`sd_lat=20`), **exact same-cycle `fifo_push && fifo_pop` race** (`saw_push_pop == 1` asserted!), `ERR_FIFO` overflow (10 words while stalled), `NOP` abort with queued FIFO entries (no stale replay on next `WRITE`), premature `S_R_PRIME` read (`ERR_DIR`), `REG_NETCFG`/`REG_NETCTL` 1-cycle sideband pulses, `miso_oe` discipline, overlong 56-clock frame, fast detuned async `sclk` phase sweep, back-to-back fast `CMD_READ` prefetch overlap (`sd_lat=25`), and empty `cs_n` / aborted-read recovery.
- **`tb/chip_e2e_tb.sv` & `tb/chip_gls_tb.sv`:** Full host boot, program write + readback verification, `CMD_RUN`, `STATUS.DONE` polling, `CMD_HALT`, result readback, and multi-program back-to-back runs (`make e2e-stress`).

---

## 6. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.g_hostif.u_mailbox.*`:

- **Program load via FIFO (`214.91 – 340.31 µs`):** `state` enters `1 (S_WRITE)`; watch `fifo_push` / `fifo_pop` / `fifo_cnt` absorb SDRAM latency & refreshes while streaming all 88 words of `tb/walkthrough.s` into Bank 0.
- **SPI readback verify (`346.01 – 347.19 µs`, `352.51 – 353.69 µs`):** `state` steps `2 (S_R_PRIME) → 3 (S_READ) → 0` to prefetch and return `prog[0]` (`0x020000DB`) and `prog[87]` (`0x00000013`).
- **`CMD_RUN` → `STATUS.DONE` → `CMD_HALT` → Result readback (`357.59 – 422.89 µs`):** `mb_core_rst_n` rises at `357.59 µs`, host polls `REG_STATUS` until `done_i = 1` (`412.31 µs`), drops `mb_core_rst_n` via `CMD_HALT` (`416.01 µs`), and runs `CMD_READ` (`421.71 – 422.89 µs`) to read back `0x00A0_1010`.
