# `host_spi_slave.sv` — Host SPI Slave (Mode 0, 48-Bit Symmetric Frames)

**Source file:** `src/host_spi_slave.sv`
**Clock domains:** `sclk_i` (async host SPI clock, Mode 0) and `clk` (2× chip clock)

---

## 1. The Big Idea

`host_spi_slave.sv` is the physical SPI transport for `mailbox.sv`. Rather than oversampling every `sclk_i` edge in `clk`, it runs Mode-0 shift registers **directly in `sclk_i`** (supporting `sclk_i` up to `~clk`, detuned, slow, or frame-gated) and crosses **whole command bytes and 32-bit words** into `clk` via 2-FF toggle handshakes.

Every transaction is a symmetric **48-bit (6-byte) Mode-0 frame** (`CPOL=0, CPHA=0`, MSB-first):
```
Bit:   47     46 ....... 40     39 ....... 32     31 ....................... 0
     ┌─────┬──────────────────┬─────────────────┬──────────────────────────────┐
MOSI │ RnW │  cmd_addr[6:0]   │   pad (0x00)    │     write data [31:0]        │
     ├─────┴──────────────────┼─────────────────┼──────────────────────────────┤
MISO │    (hi-Z, oe = 0)      │ (turnaround, 0) │     read data  [31:0] (oe=1) │
     └────────────────────────┴─────────────────┴──────────────────────────────┘
                              ▲                 ▲                              ▲
                        byte8_o (bit 7)   s_load_miso (bit 15)          frame_done_o (bit 47)
```
**Host contract:** `sclk_i <= clk` and `cs_n_i` high for `>= 6 clk` cycles between frames.

---

## 2. Port Interface

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk` / async | — | 2× clock; `rst_n` (`rst_n_sdram`) is sync in `clk` and async active-low in `sclk_i` |
| `sclk_i`, `mosi_i`, `cs_n_i` | in | 1 each | `sclk_i` / async | — | SPI Mode-0 pads (`input_in[2:0]`) |
| `tx_data_i`, `tx_load_i` | in | 32 / 1 | `clk` | — | Read register value and 1-`clk` load pulse from `mailbox` (at `byte8_o`) |
| `miso_o`, `miso_oe_o` | out | 1 each | `negedge sclk_i` + `cs_n_i` | `0` | `s_tx_sr[31]` and glitch-free tri-state enable → `bidir[46]` |
| `byte8_o`, `frame_done_o` | out | 1 each | `clk` | `0` | 1-`clk` pulses after byte 0 (bit 7) and full 48-bit frame (bit 47) |
| `cmd_rnw_o`, `cmd_addr_o`, `rx_data_o` | out | 1 / 7 / 32 | `clk` | `0` | Decoded command & 32-bit MOSI payload to `mailbox` |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/host_spi_slave.sv`)

### 3.1 Hard `inv_8` on `cs_n_i` & Synchronous Frame-Epoch Decode

```systemverilog
`ifdef SYNTHESIS
  (* keep *) gf180mcu_fd_sc_mcu7t5v0__inv_8 u_cs_inv (.I(cs_n_i), .ZN(s_active));
`else
  assign s_active = !cs_n_i;
`endif
  wire              s_new_frame = (c_frame_tog != s_frame_seen);
  wire [CNT_W-1:0]  s_pos_cur   = s_new_frame ? '0 : s_pos;
```
- **Why `u_cs_inv` (`inv_8`)?** The GF180 Schmitt pad `inputs[2].pad/Y` has `max_fanout = 1`; without `u_cs_inv`, OpenROAD builds a 7-deep `buf_3` daisy chain on `cs_n_i`.
- **Why `s_new_frame = (c_frame_tog != s_frame_seen)`?** No flip-flop uses `cs_n_i` as an async reset. Instead, `clk` flips `c_frame_tog` after every `cs_n_i` rising edge so bit 0 of the next frame sees `s_new_frame == 1` and starts cleanly at `s_pos_cur = 0`!

### 3.2 `posedge sclk_i` — MOSI Capture, Toggle Handoffs & Half-Cycle-Early `s_tx_epoch`

```systemverilog
  always_ff @(posedge sclk_i or negedge rst_n) begin
    if (!rst_n) ...
    else if (s_active) begin
      if (s_new_frame) s_frame_seen <= c_frame_tog;

      if (s_pos_cur < CNT_W'(8)) begin
        s_cmd_sr <= {s_cmd_sr[6:0], mosi_i};
        if (s_pos_cur == CNT_W'(7)) s_cmd_req <= ~s_cmd_req;
      end else if (s_pos_cur >= CNT_W'(16) && s_pos_cur < CNT_W'(FRAME_BITS)) begin
        s_data_sr <= {s_data_sr[30:0], mosi_i};
        if (s_pos_cur == CNT_W'(FRAME_BITS - 1)) s_done_req <= ~s_done_req;
      end

      s_load_miso  <= (s_pos_cur == CNT_W'(15)) && s_cmd_sr[7];
      if ((s_pos_cur == CNT_W'(15)) && s_cmd_sr[7]) s_tx_epoch <= s_frame_seen;
      s_rd_data_en <= (s_pos_cur >= CNT_W'(15)) && (s_pos_cur < CNT_W'(FRAME_BITS - 1)) &&
                      s_cmd_sr[7];
      s_pos        <= (s_pos_cur < CNT_W'(FRAME_BITS)) ? (s_pos_cur + CNT_W'(1)) : CNT_W'(FRAME_BITS);
    end else begin
      s_pos <= '0; s_load_miso <= 1'b0; s_rd_data_en <= 1'b0;
    end
  end
```
Walk through **every guard**:
1. **Bits 0..7 (`s_cmd_sr`):** Toggles `s_cmd_req` at bit 7, then stays untouched for 40+ `sclk_i` cycles (completely quasi-static when `clk` reads it!).
2. **Bits 8..15 (dummy byte):** Gives `clk` 8 full `sclk_i` cycles to sync `s_cmd_req` (2–3 `clk`), pulse `byte8_o`/`tx_load_i` (1 `clk`), and latch `xc_tx_data` (1 `clk`).
3. **Bit 15 (`s_load_miso`, `s_tx_epoch`):** Arms the bit-15 `negedge` load of `s_tx_sr <= xc_tx_data` AND captures `s_tx_epoch <= s_frame_seen` **half a cycle early** (on `posedge` while `s_miso_oe_active == 0`) to keep the `xor2` (`s_tx_epoch == c_frame_tog`) off the 12.5 ns `negedge → bidir_PAD[46]` critical path!
4. **Bit 47 (`s_rd_data_en` drops, `s_pos` saturates at 48):** Dropping `s_rd_data_en` on bit 47 `posedge` causes bit 47 `negedge` to clear `s_tx_active`/`s_miso_oe_active <= 0` (preserving full half-cycle hold on LSB bit 0!). Saturating `s_pos` at 48 ensures overlong frames (> 48 clocks) never wrap or fire `frame_done_o` twice.

### 3.3 `negedge sclk_i` — MISO Shift & Dedicated Fanout-1 `s_miso_oe_active`

```systemverilog
  (* keep *) always_ff @(negedge sclk_i or negedge rst_n) begin
    ... // s_tx_active (drives 32-FF s_tx_sr shift enable)
  end
  (* keep *) always_ff @(negedge sclk_i or negedge rst_n) begin
    ... // s_miso_oe_active (fanout-1 replica feeding miso_oe_o directly!)
  end
  assign miso_o    = s_tx_sr[31];
  assign miso_oe_o = s_active && s_miso_oe_active && (s_tx_epoch == c_frame_tog);
```
- Splitting `s_miso_oe_active` from `s_tx_active` keeps `miso_oe_o` off the 32-FF buffer tree.
- `(s_tx_epoch == c_frame_tog)` guarantees zero MISO OE glitch after an aborted read frame (see Trace B below!).

### 3.4 `clk` Domain — 2-FF Toggle & `cs_n` Synchronizers (`fr_end_d`)

```systemverilog
  wire fr_end   = !cs_last && cs_sync[1];
  wire cmd_evt  = (cmd_sync[1]  != cmd_last);
  wire done_evt = (done_sync[1] != done_last);
  ...
  cs_sync   <= {cs_sync[0], !s_active};
  cs_last   <= cs_sync[1];
  seen_sync <= {seen_sync[0], s_frame_seen};
  fr_end_d  <= fr_end;
  if (fr_end_d && cs_sync[1]) c_frame_tog <= ~seen_sync[1];
```
- Delaying `fr_end` by 1 `clk` to `fr_end_d` ensures `seen_sync[1]` reflects even a **1-bit aborted frame** before `c_frame_tog` updates — and if `cs_n_i` pulses empty (0 `sclk` edges), `~seen_sync[1]` equals the existing `c_frame_tog` (immune!).

---

## 4. Deep Cycle-by-Cycle Worked Traces

### Trace A: Normal 48-Bit Read Frame (`RnW = 1`)
```
  sclk_i bit  :  0..6   7(pos)  8..14   15(pos)          15(neg)          16(pos)..47(pos)  47(neg)     cs_n↑
  s_cmd_req   :  ──────►TOGGLE
  clk domain  :           └─(2-FF sync, ~3 clk)─► byte8_o -> tx_load_i -> xc_tx_data <= tx_data_i
  s_tx_epoch  :                         <= s_frame_seen (already == c_frame_tog!)
  s_tx_sr     :  0                                       <= xc_tx_data    shift [31..0]     <= 0
  miso_oe_o   :  0                      0                1 (bits 31..0)   1                 0           0
```

### Trace B: Aborted Mid-Read Frame Recovery (Zero MISO OE Glitch!)
1. Host runs a read in epoch `0` (`c_frame_tog=0, s_frame_seen=0, s_tx_epoch=0`), clocks through bit 20 (`s_miso_oe_active = 1`), then aborts by raising `cs_n_i = 1` and stopping `sclk_i`.
2. `s_miso_oe_active` stays stuck at `1`, but during the `>= 6 clk` gap, `clk` sees `fr_end_d` and flips **`c_frame_tog <= 1`**.
3. Host lowers `cs_n_i = 0` (`s_active = 1`) for the next frame (a WRITE): because `s_tx_epoch (0) != c_frame_tog (1)`, **`miso_oe_o` stays rock-solid `0`** across bit 0 until bit 0 `negedge sclk_i` clears `s_miso_oe_active <= 0`!

---

## 5. Verification & Waveform Tour

- **`tb/mailbox_tb.sv`**: Detuned ~48.5 MHz `sclk` vs 50 MHz `clk`: 24-bit abort, continuous `miso_oe_o` monitor, overlong 56-clock frame (`fdone_cnt == 1`), phase sweep `0..18 ns`, back-to-back `CMD_READ` overlap, empty `cs_n` pulse, 1-bit abort, aborted mid-read (Trace B), and free-running `sclk`.
- **`formal/host_spi_slave.sby`**: Unbounded multiclock formal proof of epoch sync, `miso_oe_o` glitch-freedom, and single `frame_done_o` per frame.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.g_hostif.u_host_spi_slave.*` alongside `mb_sclk`, `mb_mosi`, `mb_miso`, `mb_cs_n`:
- **48-bit Mode-0 frames (`214.91 µs`, `346.01 µs`, `421.71 µs`):** Watch `byte8_o`, `tx_load_i`, `frame_done_o`, and `miso_oe_o` (`1` strictly during read data bits `31..0`).
