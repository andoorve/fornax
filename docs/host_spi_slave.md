# `host_spi_slave.sv` — Host SPI Slave (Mode 0, 48-Bit Symmetric Frames)

**Source file:** `src/host_spi_slave.sv`
**Clock domains:** `sclk_i` (host SPI clock) and `clk` (2× chip clock)

---

## 1. Purpose

Provides the physical SPI transport for the host mailbox (`mailbox.sv`). Uses standard **SPI Mode 0** (`CPOL = 0`, `CPHA = 0`, MSB-first; MOSI sampled on `posedge sclk_i`, MISO launched/shifted on `negedge sclk_i`) with symmetric **48-bit (6-byte) frames** for both reads and writes:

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

---

## 2. Schematic

```
  Host SPI Pads (in[2:0], bi[46])            Chip 2x clk Domain
  ┌─────────────────────────────────────┐    ┌────────────────────────────────────┐
  │  sclk_i domain (Mode 0 shift regs)  │    │  2-FF syncs + mailbox handoff      │
  │  s_cmd_sr[7:0]   ───────────────────┼───►│ cmd_sync  ──► cmd_r, byte8_o       │
  │    (toggle s_cmd_req @ bit 7)       │    │                                    │
  │  s_data_sr[31:0] ───────────────────┼───►│ done_sync ──► rx_r, frame_done_o   │
  │    (toggle s_done_req @ bit 47)     │    │                                    │
  │  s_tx_sr[31:0]   ◄─ xc_tx_data ◄────┼────┤ tx_load_i (at byte8_o)             │
  │    (negedge launch @ bit 15..47)    │    │                                    │
  │  s_frame_seen    ◄─ c_frame_tog ◄───┼────┤ cs_sync (fr_end_d && cs_sync[1])   │
  └─────────────────────────────────────┘    └────────────────────────────────────┘
```

---

## 3. Two-Clock CDC & Timing Subtleties

Matches the exact CDC pattern used in `src/net_ni.sv`:

### 3.1 Per-Word 2-FF Toggle CDC (No Per-Bit Oversampling)

Rather than oversampling every `sclk_i` edge in `clk`, shift registers run directly in `sclk_i` (supporting `sclk_i` up to `~clk`, detuned, slow, or frame-gated):
- **Byte 0 → `clk` (`s_cmd_req`):** At bit 7 `posedge sclk_i`, `s_cmd_sr` finishes capturing `{RnW, addr[6:0]}` (then stays untouched until bit 0 of the next frame) and toggles `s_cmd_req`. `clk` sees `cmd_evt`, registers `cmd_r`, and pulses `byte8_o`.
- **`clk` → Read Data (`xc_tx_data`):** On read frames (`tx_load_i` high with `byte8_o`), `clk` latches `tx_data_i` into `xc_tx_data` during the **8-`sclk` dummy byte** (bits 8..15). At bit 15 `negedge sclk_i`, `s_tx_sr <= xc_tx_data` launches bit 31 onto `miso_o` half a cycle before bit 16's rising edge.
- **Full Frame → `clk` (`s_done_req`):** At bit 47 `posedge sclk_i`, `s_data_sr` finishes capturing the 32-bit MOSI word (then stays untouched until bit 16 of the next frame) and toggles `s_done_req`. `clk` sees `done_evt`, registers `rx_r`, and pulses `frame_done_o`.
- **Host timing contract (`HOST_IF.md §2`):** `sclk_i <= clk` (standard Mode 0) and `cs_n_i` high `>= 6` chip clocks between frames.

### 3.2 Synchronous Frame-Epoch Reset (No Async `cs_n` Reset)

No flip-flop uses `cs_n_i` as an asynchronous reset:
- On `cs_n_i` rising (`fr_end`, delayed 1 `clk` to `fr_end_d && cs_sync[1]` so `seen_sync` reflects even a 1-bit aborted frame), `clk` sets `c_frame_tog <= ~seen_sync[1]`.
- At the first `posedge sclk_i` of the next frame (`s_new_frame = (c_frame_tog != s_frame_seen)`), `s_pos_cur` starts cleanly at `0` and `s_frame_seen <= c_frame_tog` — working identically for frame-gated and free-running `sclk_i`, and immune to empty `cs_n_i` pulses.
- For free-running `sclk_i`, `!s_active` also clears `s_pos`/`s_tx_active` synchronously while `cs_n_i` is high.

### 3.3 Edge-Case Guards

1. **Glitch-free `miso_oe_o` & 40 MHz pad timing:** `miso_oe_o = s_active && s_miso_oe_active && (s_tx_epoch == c_frame_tog)`. Under `SYNTHESIS`, a `(* keep *)` `inv_8` (`u_cs_inv`) isolates `cs_n_i` (`in_s` `max_fanout = 1`) to a single load; `s_miso_oe_active` is a dedicated fanout-1 `(* keep *)` replica of `s_tx_active` (off the 32-FF `s_tx_sr` enable tree); and `s_tx_epoch` captures `s_frame_seen` on bit 15 `posedge` (half a cycle before `s_miso_oe_active` sets on bit 15 `negedge`) to keep `xor2` off the half-cycle `negedge → bidir_PAD[46]` path. `s_rd_data_en` drops on bit 47 `posedge` so bit 47 `negedge` clears `s_tx_active`/`s_miso_oe_active <= 0` (preserving full half-cycle hold on bit 0). After an aborted read, `c_frame_tog` flips while `s_active == 0`, so `(s_tx_epoch == c_frame_tog)` stays `0` across bit 0 of the next frame with zero switching hazard. Raising `cs_n_i` drops `miso_oe_o` immediately.
2. **Overlong frames (`s_pos < 48`):** `s_pos` saturates at `48`, so extra clocks after bit 47 never wrap or fire `frame_done_o` twice.
3. **Aborted frames:** Raising `cs_n_i` before bit 47 never toggles `s_done_req`, so incomplete writes commit nothing.

---

## 4. Verification

- **`tb/mailbox_tb.sv`** tests `host_spi_slave.sv` alongside `mailbox.sv` at fast detuned `sclk` (`~48.5 MHz` vs `50 MHz clk`):
  - **Mid-frame abort (Test 12):** Clocks 24 bits of a 48-bit frame then raises `cs_n`; verifies no write commits and subsequent frames re-sync cleanly.
  - **`miso_oe_o` monitor (Test 15g):** Continuously checks `miso_oe_o == 1` only during read data bits (`bits 31..0`), `0` during cmd/dummy/write bits, and `0` whenever `cs_n` is high.
  - **Overlong 56-clock frame (Test 15h):** Verifies `frame_done_o` pulses **exactly once** (`fdone_cnt == 1`).
  - **Async `sclk` phase sweep (Test 15i):** Sweeps phase offset `0..18 ns` in 3 ns steps at ~48.5 MHz detuned `sclk`, verifying bit-exact `ID` readback at every phase.
  - **Back-to-back fast `CMD_READ` overlap (Test 15j):** Streams 3 consecutive `REG_DATA` reads against 25-cycle SDRAM latency with zero errors.
  - **Empty `cs_n` pulse, 1-bit abort, aborted mid-read & free-running `sclk` recovery (Tests 15k–15l):** Verifies `c_frame_tog`/`fr_end_d` immunity, zero `miso_oe_o` leaks, and free-running `sclk` write/read operation.
- **`tb/chip_e2e_tb.sv` & `tb/chip_gls_tb.sv`:** Full host SPI boot and multi-program streaming over pads `input[2:0]` + `bidir[46]` at ~38.1 MHz `sclk` (40 MHz `clk`).

---

## 5. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.g_hostif.u_host_spi_slave.*` alongside external pins `chip_e2e_tb.mb_sclk`, `mb_mosi`, `mb_miso`, `mb_cs_n`:

- **48-bit Mode-0 frame & toggle CDC (`214.91 µs` & `346.01 µs`):** Zoom into any SPI transaction during `CMD_WRITE` (`214.91 – 340.31 µs`) or `CMD_READ` (`346.01 µs`, `421.71 µs`). Watch `mb_cs_n = 0` shift `{RnW, addr[6:0], 8'h00, data[31:0]}` on detuned `~38.1 MHz` `mb_sclk`, pulse `byte8_o` after the command byte (triggering `tx_load_i` for read frames), and pulse `frame_done_o` cleanly in the 40 MHz `clk` domain.
- **MISO tri-state discipline:** Verify `miso_oe_o` is `1` only during the 32-bit data phase of read frames (`RnW = 1`) and `0` on writes and idle gaps.
