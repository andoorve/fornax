# `net_spi_slave.sv` — Switch SPI Mode-0 32-Bit Word Pump & CDC

**Source file:** `src/net_spi_slave.sv`
**Clock domains:** `sclk_i` (`input_in[3]`, async switch SPI clock) and `clk` (2× chip clock)

---

## 1. The Big Idea

`net_spi_slave.sv` is the physical SPI transport and CDC boundary for [`net_ni.sv`](net_ni.md) (symmetric with `host_spi_slave.sv` + `mailbox.sv`). Rather than oversampling every `sclk_i` edge in `clk`, it runs 32-bit Mode-0 shift registers **directly in `sclk_i`** (supporting `sclk_i` up to `~clk`, detuned, slow, or frame-gated) and crosses **whole 32-bit words** into `clk` via 2-FF toggle handshakes (toggling at most once per 32 `sclk_i` cycles).

**Switch link contract:** Standard **SPI Mode 0** (`CPOL = 0, CPHA = 0`, MSB-first; MOSI sampled on `posedge sclk_i`, MISO launched/shifted on `negedge sclk_i`); `cs_n_i` high `>= 6 clk` cycles between frames.

---

## 2. Port Interface

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk` / async | — | 2× chip clock; `rst_n` (`rst_n_sdram`) is sync in `clk` and async active-low in `sclk_i` |
| `sclk_i`, `mosi_i`, `cs_n_i` | in | 1 each | `sclk_i` / async | — | Switch SPI Mode-0 pads (`input_in[5:3]`) |
| `miso_o`, `miso_oe_o` | out | 1 each | `negedge sclk_i` / comb | `0` | `s_miso[31]` and `!cs_n_i` → `bidir[47]` |
| `tx_word_i` | in | 32 | `clk` (quasi-static) | — | Next MISO word from `net_ni.xc_word` (latched on `negedge sclk_i` at every 32-bit word boundary) |
| `cs_active_o`, `fr_start_o`, `fr_end_o` | out | 1 each | `clk` | `0` | 2-FF synced `!cs_n_i` and 1-`clk` falling / rising edge pulses |
| `wd_evt_o`, `wd_idx_o`, `rx_word_o` | out | 1 / 8 / 32 | `clk` | `0` | 1-`clk` pulse per completed 32-bit MOSI word, frame word index (`0 = CMD`), and data |
| `lat_evt_o`, `lat_idx_o` | out | 1 / 8 | `clk` | `0` | 1-`clk` pulse when `tx_word_i` latches into `s_miso`, plus latched word index |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/net_spi_slave.sv`)

### 3.1 Synchronous Frame-Epoch Reset & `posedge sclk_i` MOSI Pump

```systemverilog
  wire       s_active    = !cs_n_i;
  wire       s_new_frame = (c_frame_tog != s_frame_seen);
  wire [4:0] s_pos_cur   = s_new_frame ? 5'd0 : s_pos;
  wire [7:0] s_wcnt_cur  = s_new_frame ? 8'd0 : s_wcnt;

  always_ff @(posedge sclk_i or negedge rst_n) begin
    if (!rst_n) ...
    else if (s_active) begin
      s_mosi <= {s_mosi[30:0], mosi_i};
      if (s_new_frame) s_frame_seen <= c_frame_tog;
      if (s_pos_cur == 5'd31) begin
        s_rx_word   <= {s_mosi[30:0], mosi_i};
        s_wd_idx    <= s_wcnt_cur;
        s_wd_req    <= ~s_wd_req;
        s_wcnt      <= (s_wcnt_cur == 8'hFF) ? 8'hFF : (s_wcnt_cur + 8'd1);
        s_pos       <= 5'd0;
        s_load_miso <= 1'b1;
      end else begin
        s_wcnt      <= s_wcnt_cur;
        s_pos       <= s_pos_cur + 5'd1;
        s_load_miso <= 1'b0;
      end
    end else begin
      s_pos <= 5'd0; s_wcnt <= 8'd0; s_load_miso <= 1'b0;
    end
  end
```
Walk through **every guard**:
- **Zero async `cs_n_i` reset:** `s_new_frame = (c_frame_tog != s_frame_seen)` resets `s_pos_cur = 0` and `s_wcnt_cur = 0` synchronously on bit 0 of every new frame — working identically for frame-gated and free-running `sclk_i`.
- **`s_wcnt` saturates at `8'hFF`:** Prevents an overlong frame (> 256 words) from wrapping `s_wcnt` back to `0` and spuriously re-decoding a data word as a `CMD` word!
- **`s_rx_word`, `s_wd_idx`, `s_wd_req` NEVER reset on `!s_active`:** Even if `cs_n_i` rises right after bit 31 of the final word of `OP_WRITE`/`OP_CFG`, `s_rx_word` stays frozen while `wd_sync` delivers `wd_evt_o` to `net_ni` 2–3 `clk` cycles later!

### 3.2 `negedge sclk_i` — MISO Shift & Stale-Latch Prevention

```systemverilog
  always_ff @(negedge sclk_i or negedge rst_n) begin
    if (!rst_n) begin
      s_miso <= 32'd0; s_lat_idx <= 8'd0; s_lat_req <= 1'b0;
    end else if (s_active) begin
      if (s_new_frame) begin
        s_miso <= 32'd0;
      end else if (s_load_miso) begin
        s_miso    <= tx_word_i;
        s_lat_idx <= s_wcnt;
        s_lat_req <= ~s_lat_req;
      end else begin
        s_miso <= {s_miso[30:0], 1'b0};
      end
    end else begin
      s_miso <= 32'd0;
    end
  end
```
- **Why `if (s_new_frame) s_miso <= 32'd0;` comes BEFORE `else if (s_load_miso)`:** If the previous frame stopped `sclk_i` right after bit 31 `posedge` (leaving `s_load_miso == 1` unconsumed), this branch prevents firing a stale `s_lat_req` toggle on the new frame and keeps word 0 MISO clean `0`.

### 3.3 `clk` Domain — 2-FF Toggle & `cs_n` Synchronizers (`fr_end_d`)

```systemverilog
  assign cs_active_o = !cs_sync[1];
  assign fr_start_o  = cs_last  && !cs_sync[1];
  assign fr_end_o    = !cs_last &&  cs_sync[1];
  assign wd_evt_o    = (wd_sync[1]  != wd_last);
  assign lat_evt_o   = (lat_sync[1] != lat_last);
  ...
  cs_sync   <= {cs_sync[0], cs_n_i};
  cs_last   <= cs_sync[1];
  seen_sync <= {seen_sync[0], s_frame_seen};
  fr_end_d  <= fr_end_o;
  if (fr_end_d && cs_sync[1]) c_frame_tog <= ~seen_sync[1];
```
- Delaying `fr_end_o` by 1 `clk` to `fr_end_d` ensures `seen_sync[1]` reflects even a **1-bit aborted frame** before `c_frame_tog` updates, while empty `cs_n_i` pulses (0 `sclk` edges) leave `~seen_sync[1]` equal to the existing `c_frame_tog` (immune!).

---

## 4. Deep Cycle-by-Cycle Worked Trace: Full-Duplex Word Boundary (`word k → word k+1`)

```
  sclk_i edge :  bit 30(pos)  bit 31(pos)                  bit 31(neg)                  next bit 0(pos)
  ------------+--------------+----------------------------+----------------------------+------------------
  s_mosi      :  shift b30    s_rx_word <= {s_mosi, mosi}  (frozen for 32 sclk!)        shift new b0
  s_wd_idx    :               <= s_wcnt_cur (= k)          (frozen for 32 sclk!)
  s_wd_req    :               TOGGLE! ──(2-FF wd_sync)──►  wd_evt_o in clk (2-3 clk)
  s_wcnt      :               <= k + 1
  s_load_miso :  0            <= 1                         (consumed!)                  <= 0
  s_miso      :  shift        shift                        <= tx_word_i (word k+1!)     shift bit 30..0
  miso_o      :  old b1       old b0                       NEW word[31] (1/2 cyc setup!)
  s_lat_req   :                                            TOGGLE! ──(2-FF lat_sync)──► lat_evt_o in clk
                                                                                        (net_ni stages word k+2)
```
This also explains why `net_ni` requires a **word 1 bubble** after `word 0 (CMD)`: `s_miso` latches `tx_word_i` on bit 31 `negedge` of `word 0` — half an `sclk` cycle after `s_wd_req` toggled, before `wd_sync` has crossed into `clk`. Word 1 on MISO is therefore a bubble (`0`), giving `clk` all 32 `sclk` cycles of word 1 to decode `CMD` and load `xc_word` for word 2!

---

## 5. Verification & Waveform Tour

- **`tb/spi_net_engine_tb.sv`**: Fast, slow (10 MHz), and frame-gated `sclk_i`, including **Test 17: empty `cs_n` pulse + 1-bit & 13-bit mid-word abort recovery**.
- **`tb/spi_mport_ni_tb.sv`**: Real `switch/spi_mport.sv` master at detuned (~48.8 MHz) and slow (20 MHz) clocks.
- **`formal/net_spi_slave.sby`**: Unbounded multiclock formal proof of epoch resync, counter saturation, and clean `s_rx_word` handoff.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.g_hostif.u_net_spi_slave.*` alongside `chip_e2e_tb.u_mport.*`:
- **`OP_CFG` (`202.88 µs`), `OP_READ` (`394.11 µs`), `OP_WRITE` (`403.00 µs`):** Watch `fr_start_o`, `wd_evt_o`/`wd_idx_o`, `lat_evt_o`/`lat_idx_o`, `fr_end_o`, and `miso_oe_o`.
