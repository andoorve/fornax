# `mailbox.sv` — Host Control & SDRAM Boot Mailbox

**Source file:** `src/mailbox.sv`
**Clock domain:** `clk` (2× chip clock; reset **only** by external `rst_n_sdram`, never by `CMD_HALT`)

---

## 1. The Big Idea

`mailbox.sv` is the host's control plane over `host_spi_slave.sv`. Because it is never reset by `CMD_HALT`, the host can repeatedly load programs, run the 4 cores (`CMD_RUN`), poll `STATUS.DONE`, stop the cores (`CMD_HALT`), and read back SDRAM results in one session without toggling external `rst_n`. Two mechanisms keep SPI streaming fast across SDRAM stalls:
1. **8-entry Write FIFO (`fifo_q[0:7]`):** Absorbs SDRAM row-conflict and forced-refresh latency so `REG_DATA` writes stream back-to-back without polling.
2. **1-word Read Prefetch (`readback`):** Launches word `k + 1` on the exact `byte8_i` edge that hands word `k` to `host_spi_slave`, overlapping SDRAM read latency with the remaining 40 `sclk` bits of the frame!

---

## 2. Parameters & Port Interface

| Parameter | Default | Description |
|---|---|---|
| `ID_VAL` | `32'h4652_4E58` (`"FRNX"`) | Read-only identity constant at `REG_ID` (`0x00`) |

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk` | — | 2× chip clock & external `rst_n_sdram` |
| `byte8_i`, `frame_done_i`, `cmd_rnw_i`, `cmd_addr_i`, `rx_data_i` | in | 1/1/1/7/32 | `clk` | — | Decoded SPI frame events & payload from `host_spi_slave` |
| `tx_data_o`, `tx_load_o` | out | 32 / 1 | comb | — | Combinational read mux; `tx_load_o = byte8_i && cmd_rnw_i` |
| `sd_valid/addr/din/wmask/burst4`, `sd_ready/dout`, `mem_rdy_i` | out/in | 1/28/32/4/1 / 1/32/1 | `clk` | `0` | SDRAM request port (`sd_burst4=0`, byte-addressed) & `sdram_init_done` |
| `net_we/sel/wdata`, `net_cfg_rdata`, `net_ctrl_rdata` | out/in | 1/1/32 / 32/32 | `clk` | `0` | 1-`clk` sideband to `net_ni` (`0`=`NET_CFG`, `1`=`NET_CTRL`) |
| `core_rst_n`, `entry_pc`, `done_i`, `busy`, `err` | out/in | 1/32/1/1/8 | `clk` | `0` | Core reset, `{4'b0, entry_w, 2'b00}`, `cluster_done`, `busy_c`, `err_q` |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/mailbox.sv`)

### 3.1 4×7-Bit Parallel-Prefix `arg0_next` Incrementer

```systemverilog
  always_comb begin
    arg0_gp[0] = &arg0[6:0];   arg0_gp[1] = &arg0[13:7];   arg0_gp[2] = &arg0[20:14];
    arg0_gc[0] = 1'b1;
    arg0_gc[1] = arg0_gp[0];
    arg0_gc[2] = arg0_gp[0] & arg0_gp[1];
    arg0_gc[3] = arg0_gp[0] & arg0_gp[1] & arg0_gp[2];
    for (int g = 0; g < 4; g++) begin
      arg0_next[g*7 + 0] = arg0[g*7 + 0] ^  arg0_gc[g];
      ...
      arg0_next[g*7 + 6] = arg0[g*7 + 6] ^ (arg0_gc[g] & (&arg0[g*7 +: 6]));
    end
  end
  wire [27:0] arg0_next_byte = {arg0_next[25:0], 2'b00};
```
- **Why not just write `arg0 + 28'd1`?** On 40 MHz `clk` (25 ns), a 28-bit ripple-carry incrementer feeding both `arg0 <= arg0_next` and `sd_addr <= arg0_next_byte` had a 28-deep AND chain. Splitting into four 7-bit carry-lookahead groups cuts logic depth by > 3× (`formal/opt_equiv.sby` proves bit-exact equivalence to `arg0 + 28'd1` and `{arg0[25:0], 2'b00} + 28'd4`!).

### 3.2 Single-Writer FIFO Control & `busy_c`

```systemverilog
  wire cmd_frame  = frame_done_i && !cmd_rnw_i && (cmd_addr_i == REG_CMD);
  wire data_frame = frame_done_i && !cmd_rnw_i && (cmd_addr_i == REG_DATA);
  wire busy_c     = (state != S_IDLE) || sd_valid || (fifo_cnt != 4'd0);
  wire nop_abort  = cmd_frame && busy_c && (rx_data_i[7:0] == CMD_NOP);
  wire fifo_push  = data_frame && (state == S_W_WAIT) && !fifo_full && !nop_abort;
  wire fifo_pop   = (fifo_cnt != 4'd0) && !sd_valid && !nop_abort;
```
- **Why `busy_c` includes `sd_valid || (fifo_cnt != 0)`:** After the host writes the final word of `CMD_WRITE`, `state` returns to `S_IDLE`, **but** up to 8 words may still be draining from `fifo_q` into `sdram_ctrl`! Keeping `busy_c == 1` until `fifo_cnt == 0 && !sd_valid` guarantees `chip_core`'s SDRAM mux (`mb_busy`) stays owned by `mailbox` until the very last word commits.
- **Single-writer `fifo_cnt` update (at bottom of `always_ff`):**
  ```systemverilog
  if (nop_abort) begin
    fifo_cnt <= 4'd0; fifo_wp <= 3'd0; fifo_rp <= 3'd0;
  end else begin
    fifo_cnt <= fifo_cnt + {3'b0, fifo_push} - {3'b0, fifo_pop};
  end
  ```
  Handles simultaneous `fifo_push && fifo_pop` atomically on the same cycle, and resets `wp/rp/cnt` together on `CMD_NOP` abort so stale words can never replay on a future `CMD_WRITE`!

### 3.3 Read Data Mux & `byte8_i` Prefetch Overlap

```systemverilog
  always_comb begin
    unique case (cmd_addr_i)
      REG_ID:     tx_data_o = ID_VAL;
      REG_STATUS: tx_data_o = {16'h0, err_q, 4'b0000, core_rst_n_q & done_i, mem_rdy_i, core_rst_n_q, busy_c};
      REG_ARG0:   tx_data_o = {4'b0000, arg0};
      REG_ARG1:   tx_data_o = arg1;
      REG_DATA:   tx_data_o = (state == S_R_WAITDATA) ? readback : 32'h0;
      REG_NETCFG: tx_data_o = net_cfg_rdata;
      REG_NETCTL: tx_data_o = net_ctrl_rdata;
      default:    tx_data_o = 32'h0;
    endcase
  end
  assign tx_load_o = byte8_i && cmd_rnw_i;
```
And inside `always_ff` on `byte8_i && cmd_rnw_i && cmd_addr_i == REG_DATA`:
```systemverilog
  if (state == S_R_WAITDATA) begin
    arg0  <= arg0_next;
    count <= count - 32'd1;
    if (count > 32'd1) begin
      state <= S_R_PRIME; sd_valid <= 1'b1; sd_addr <= arg0_next_byte; sd_wmask <= 4'h0;
    end else state <= S_IDLE;
  end else if (state == S_R_PRIME || state == S_W_WAIT) err_q <= ERR_DIR;
  else err_q <= ERR_NO_XFER;
```
- **Why prefetch starts at `byte8_i` (bit 7) instead of `frame_done_i` (bit 47):** `host_spi_slave` latches `readback` at `byte8_i` — leaving **40 `sclk` cycles** (8 dummy + 32 data) while word `k` shifts out. Starting SDRAM read `k + 1` on that exact `byte8_i` edge hides SDRAM + refresh latency completely behind the SPI shift-out!

### 3.4 `frame_done_i` Command Dispatch & Safety Guards

- `REG_CMD`:
  - If `busy_c && rx_data_i[7:0] == CMD_NOP`: aborts transfer (`state <= S_IDLE`, `err_q <= ERR_CMD_BUSY`, FIFO cleared by `nop_abort`, in-flight `sd_valid` drains cleanly).
  - If `busy_c`: sets `ERR_CMD_BUSY`.
  - When idle:
    - `CMD_NOP` / `CMD_ACK` (`01`/`06`): clears `err_q <= 0`.
    - `CMD_HALT` (`05`): if `core_rst_n_q && !done_i` → `ERR_RUN` (refuses to hard-reset non-quiescent cores!); else `core_rst_n_q <= 0`.
    - `CMD_RUN` (`04`): requires `!core_rst_n_q` (else `ERR_RUN`) and `arg0 < PROG_END (28'h1000)` (else `ERR_ARG`); latches `entry_w <= arg0[25:0]` and sets `core_rst_n_q <= 1`.
    - `CMD_WRITE` (`02`) / `CMD_READ` (`03`): require `!core_rst_n_q` (else `ERR_RUN`) and `arg1 != 0` (else `ERR_ARG`).
- `REG_NETCFG` (`0x20`) / `REG_NETCTL` (`0x24`): emit 1-`clk` `net_we_q` sideband pulse directly to `net_ni` (allowed in any mailbox state).
- `REG_DATA` write: pushes `{arg0_byte, rx_data_i}` to `fifo_q` in `S_W_WAIT` (or sets `ERR_FIFO` if full), increments `arg0`, decrements `count` (`state <= S_IDLE` when `count == 1`).

---

## 4. Deep Cycle-by-Cycle Worked Traces

### Trace 1: Streaming `CMD_WRITE` with Simultaneous `fifo_push && fifo_pop`
1. Host sets `ARG0 = 0x100, ARG1 = 3, CMD = CMD_WRITE` → `state <= S_W_WAIT, count <= 3, busy_c = 1`.
2. Word 0 `frame_done_i`: `fifo_push = 1` → `fifo_q[0] <= {0x400, w0}`, `fifo_wp <= 1, fifo_cnt <= 1, arg0 <= 0x101, count <= 2`.
3. Next `clk`: `!sd_valid && fifo_cnt != 0` → `fifo_pop = 1` → `sd_valid <= 1, sd_addr <= 0x400, sd_din <= w0, sd_wmask <= 4'hF`, `fifo_rp <= 1, fifo_cnt <= 0`.
4. If word 1's `frame_done_i` lands on the exact cycle `fifo_pop == 1`: `fifo_push = 1` writes `fifo_q[wp]`, `fifo_pop = 1` reads `fifo_q[rp]`, and `fifo_cnt <= fifo_cnt + 1 - 1` stays exact!
5. Word 2 (`count == 1`): `state <= S_IDLE`, while `busy_c` remains `1` until `fifo_cnt == 0 && !sd_valid`.

### Trace 2: Pipelined `CMD_READ` Overlap (`ARG0 = 0x100, ARG1 = 2`)
1. `CMD_READ` enters `S_R_PRIME` and launches word 0 (`sd_addr <= 0x400`).
2. `sd_ready == 1` latches `readback <= mem[0x400]`, `state <= S_R_WAITDATA`.
3. Frame 0 `byte8_i` (bit 7): `host_spi_slave` latches `readback` (`mem[0x400]`) AND `mailbox` immediately launches word 1 (`sd_addr <= 0x404, state <= S_R_PRIME`).
4. During the remaining 40 `sclk` cycles of Frame 0, `sdram_ctrl` returns `mem[0x404]` → `readback`, moving `mailbox` back to `S_R_WAITDATA` before Frame 1 starts!
5. Frame 1 `byte8_i`: `host_spi_slave` latches `mem[0x404]`, `count == 1` → `state <= S_IDLE`.

---

## 5. Verification & Waveform Tour

- **`tb/mailbox_tb.sv`**: 15+ suites covering all registers, all 7 error codes, `RUN`/`HALT`/`DONE` matrix, stalled-SDRAM FIFO, **exact same-cycle `fifo_push && fifo_pop`**, `ERR_FIFO`, `NOP` abort with queued FIFO entries, premature `S_R_PRIME` read (`ERR_DIR`), `NET_CFG`/`NET_CTRL` pulses, and fast `CMD_READ` overlap (`sd_lat = 25`).
- **`formal/mailbox.sby` & `formal/opt_equiv.sby`**: Unbounded proofs of FIFO invariants, `nop_abort` cleanliness, `busy_c` ownership, and 4×7b `arg0_next` equivalence.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.g_hostif.u_mailbox.*`:
- **Program load via FIFO (`214.91 – 340.31 µs`):** Watch `fifo_push`/`fifo_pop`/`fifo_cnt` absorb SDRAM refreshes while loading 88 words.
- **`CMD_RUN` → `STATUS.DONE` → `CMD_HALT` → `CMD_READ` (`357.59 – 422.89 µs`):** `mb_core_rst_n` rises (`357.59 µs`), `done_i = 1` (`412.31 µs`), `CMD_HALT` (`416.01 µs`), `CMD_READ` (`421.71 – 422.89 µs`).
