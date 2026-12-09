# `spi_slave.sv` — Host SPI Slave (Mode 0, 40-Bit Frames)

**Source file:** `src/spi_slave.sv`
**Clock domain:** `clk` (2× chip clock; oversamples asynchronous `sclk_i`, `mosi_i`, `cs_n_i`)

---

## 1. Purpose

Provides the physical SPI transport for the host mailbox (`mailbox.sv`). Uses **SPI Mode 0** (`CPOL = 0`, `CPHA = 0`, MSB-first) with fixed **40-bit frames**:

```
Bit:   39     38 ....... 32     31 ....................... 0
     ┌─────┬──────────────────┬──────────────────────────────┐
MOSI │ RnW │  cmd_addr[6:0]   │     write data [31:0]        │
     ├─────┴──────────────────┼──────────────────────────────┤
MISO │    (hi-Z, oe = 0)      │     read data  [31:0] (oe=1) │
     └────────────────────────┴──────────────────────────────┘
                              ▲                              ▲
                          byte8_o (bit 7)             frame_done_o (bit 39)
```

---

## 2. Schematic

```
  Async Pads                  3-FF Sync (clk domain)
  sclk_i ──► [FF0]──►[FF1]──►[FF2] ──► sclk_rise = q[1] & ~q[2]
                                   ──► sclk_fall = ~q[1] & q[2]
  cs_n_i ──► [FF0]──►[FF1]──►[FF2] ──► csn_rise  = q[1] & ~q[2], csn_active = ~q[1]
  mosi_i ──► [FF0]──►[FF1]         ──► mosi_q[1] (time-aligned with sclk_q[1])
                         │
                         ▼
               ┌────────────────────────┐
               │ bit_cnt (0..40)        │
               │ cmd_sr[7:0]  (bits 0-7)│──► cmd_rnw_o, cmd_addr_o, byte8_o
               │ data_sr[31:0](bits 8+) │──► rx_data_o, frame_done_o
               └────────────────────────┘
                         ▲ tx_load_i, tx_data_i (from mailbox at byte8_o)
               ┌─────────┴──────────────┐
               │ tx_sr[31:0], tx_active │──► miso_o = tx_sr[31], miso_oe_o = tx_active
               └────────────────────────┘
```

---

## 3. CDC & Timing Subtleties

### 3.1 Metastability-Safe Edge Detection (`q[1]` vs `q[2]`)

Edges are detected strictly between the 2nd and 3rd synchronizer stages (`q[1]` vs `q[2]`), never on `q[0]`, so a metastable `q[0]` never fans into shift/counter logic. `mosi_q` has 2 stages so `mosi_q[1]` aligns with `sclk_q[1]`.

Host timing contract (`HOST_IF.md §2`):
- `sclk` low phase `>= 4` chip clocks (3 sync FFs + 1 action cycle).
- First data rising edge `>= 5` chip clocks after the 8th command rising edge (3 sync + `byte8_o` decode + `tx_load_i`).
- `cs_n` high `>= 4` chip clocks between frames.

### 3.2 Shift-Guard on `bit_cnt >= 9` & Overlong Frame Protection

```systemverilog
if (sclk_rise) begin
  if (bit_cnt < 6'd8) cmd_sr  <= {cmd_sr[6:0], mosi_q[1]};
  else                data_sr <= {data_sr[30:0], mosi_q[1]};
  if (bit_cnt < CNT_W'(FRAME_BITS)) bit_cnt <= bit_cnt + 6'd1;
  if (bit_cnt == 6'd7)              byte8_o      <= 1'b1;
  if (bit_cnt == 6'd39)             frame_done_o <= 1'b1;
end
// Guard: do NOT shift on bit 7's falling edge (bit_cnt == 8) — host hasn't
// sampled MSB (tx_sr[31]) yet!
if (sclk_fall && tx_active && bit_cnt >= 6'd9) begin
  tx_sr <= {tx_sr[30:0], 1'b0};
end
if (tx_load_i) begin
  tx_sr     <= tx_data_i;
  tx_active <= 1'b1;
end
```

Three important edge-case guards:
1. **`bit_cnt >= 6'd9` on MISO shift:** When bit 7 rises, `bit_cnt` becomes `8` and `byte8_o` loads `tx_sr <= tx_data_i`. When bit 7 falls, `bit_cnt` is still `8`, so the guard keeps `tx_sr[31]` parked on `miso_o` for the host to sample on bit 8's rising edge!
2. **Overlong frames (`bit_cnt < 40`):** `bit_cnt` saturates at `40`, so extra clocks after bit 39 never wrap `bit_cnt` or fire `frame_done_o` a second time.
3. **Aborted frames (`csn_rise`):** Raising `cs_n` early resets `cmd_sr`, `data_sr`, `bit_cnt`, and `tx_active <= 0` without pulsing `frame_done_o` — incomplete frames commit nothing, and `miso_oe_o` stays tri-stated except during the read data phase.

---

## 4. Verification

- **`tb/mailbox_tb.sv`** thoroughly tests `spi_slave.sv` alongside `mailbox.sv`:
  - **Mid-frame abort (Test 12):** Clocks only 20 bits then raises `cs_n`; verifies no write commits and subsequent frames re-sync cleanly.
  - **`miso_oe_o` monitor (Test 15g):** Continuously checks `miso_oe_o == 1` during read data bits, `0` during write data bits, and `0` whenever `cs_n` is high.
  - **Overlong 48-clock frame (Test 15h):** Verifies `frame_done_o` pulses **exactly once** (`fdone_cnt == 1`).
  - **Async `sclk` phase sweep (Test 15i):** Sweeps phase offset `0..18 ns` in 3 ns steps across a 20 ns chip clock at the minimum 4-clock (`80 ns`) `sclk` low phase, verifying bit-exact `ID` readback at every phase.
- **`tb/chip_e2e_tb.sv` & `tb/chip_gls_tb.sv`:** Full host SPI boot and multi-program streaming over pads `input[1:0]` + `bidir[51:50]`.
