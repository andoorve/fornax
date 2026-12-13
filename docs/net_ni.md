# `net_spi_slave.sv` & `net_ni.sv` — Off-Chip Switch Network Interface

**Source files:** `src/net_spi_slave.sv` (async SPI Mode-0 shift regs + 2-FF toggle CDC), `src/net_ni.sv` (pure single-clock `clk` engine, queues, MMIO, CRC-16)
**Clock domains:** `spi_s_sclk` (inside `net_spi_slave.sv`) and `clk` (2× chip clock, `net_ni.sv`)

---

## 1. Purpose

Connects the 4 cores on a chip to an off-chip SPI network switch (`switch/spi_mport.sv` + `switch/switch_top.sv`) for multi-chip message passing. The die stores **no routing tables or topology** — it implements:
- **4 per-core TX buffers** (`t_buf[0:3][0:7]`, `MAX_PAYLOAD_WORDS = 6` → 2 header + up to 6 payload words)
- **4 per-core RX queues** (`q_buf[0:3][0:7]`)
- **Full-duplex 32-bit SPI slave link engine** with 2-clock CDC and on-the-fly **CRC-16/CCITT-FALSE** generation
- **Core MMIO window** (mapped at `0xF000_0000` by `lsu.sv` + `datapath.sv`) and host sideband (`NET_CFG`/`NET_CTRL`)

---

## 2. Schematic

```
  Switch SPI Master (in[5:3], bi[47])             Chip 2x clk Domain
  ┌─────────────────────────────────┐             ┌──────────────────────────────────────┐
  │  spi_s_sclk domain (Mode 0)     │  2-FF sync  │                                      │
  │  s_mosi[31:0] ─► s_rx_word ─────┼────────────►│ Link Engine (OP_POLL / OP_READ /     │
  │  s_wcnt/pos   ─► s_wd_idx       │  s_wd_req   │              OP_WRITE / OP_CFG)      │
  │                 (toggle @ b31)  │  (toggle)   │   • CRC-16/CCITT-FALSE on OP_READ    │
  │                                 │             │   • RR picker (rr_ptr) + 16-clk age  │
  │  s_miso[31:0] ◄─ xc_word ◄──────┼─────────────┤   • Multicast RX commit (w_msk[3:0]) │
  │    (negedge launched)           │  s_lat_req  └──────────┬────────────────▲──────────┘
  │  s_frame_seen ◄─ c_frame_tog ◄──┼─────────────┤ cs_sync  │ RX queues      │ TX bufs
  └─────────────────────────────────┘             │          ▼                │
                                                  ┌──────────────────────────────────────┐
  From mailbox sideband (host_we/sel) ───────────►│ 4x q_buf[0..7]     4x t_buf[0..7]    │
  From datapath NET bridge (core_req/id/we/addr) ►│ NET_ID, NET_STATUS, NET_TX/RX, CTRL  │
  quiesce_i ──► cleanup & quiescent_o             └──────────────────────────────────────┘
```

---

## 3. Two-Clock CDC (`spi_s_sclk` ↔ `clk`)

Rather than oversampling every SPI bit (which limits `sclk` to `< clk/4`), `net_ni.sv` implements standard **SPI Mode 0** (MOSI sampled on `posedge spi_s_sclk`, MISO launched/shifted on `negedge spi_s_sclk`) directly in the `spi_s_sclk` domain (allowing `sclk` near `clk`, detuned, slow, or frame-gated) and crosses **whole words** via 2-FF toggle handshakes (toggling at most once per 32 `sclk` cycles):

- **Switch → Chip (`s_wd_req`):** At bit 31 (`s_pos_cur == 5'd31`) `posedge`, `sclk` snapshots `{s_mosi[30:0], spi_s_mosi}` into `s_rx_word`, saves `s_wd_idx <= s_wcnt_cur`, arms `s_load_miso <= 1'b1`, and toggles `s_wd_req`. `clk` detects `wd_evt = (wd_sync[1] != wd_last)` and reads `s_rx_word` directly (quasi-static for 32 `sclk` cycles).
- **Chip → Switch (`s_lat_req`):** On the immediately following `negedge spi_s_sclk` (`s_load_miso == 1`), `sclk` latches `xc_word` into `s_miso` (putting bit 31 on `spi_s_miso` half a cycle before the next word's bit-31 rising edge), saves `s_lat_idx <= s_wcnt`, and toggles `s_lat_req`. `clk` sees `lat_evt` and advances `OP_READ` through a 2-stage pipeline (`lat_p1`: register CDC `lat_idx_i`; `lat_p2`: compare against CMD-latched `s_total_q`, read `t_buf`, fold `crc_step32`; publish `xc_word`/`sent_word`/`tx_crc` next cycle — well inside the 32-`sclk` word window, and canceled immediately on `fr_end_i`, `fr_start_i && op_active`, or a new CMD).
- **Synchronous frame-epoch reset (no async `cs_n` reset):**
  - On `spi_s_cs_n` rising (`fr_end`, delayed 1 `clk` to `fr_end_d && cs_sync[1]` so `seen_sync` reflects even a 1-bit aborted frame), `clk` sets `c_frame_tog <= ~seen_sync[1]` (immune to empty `cs_n` pulses).
  - At the first `posedge spi_s_sclk` of the next frame (`s_new_frame = (c_frame_tog != s_frame_seen)`), `s_pos_cur` and `s_wcnt_cur` reset synchronously to `0` and `s_frame_seen <= c_frame_tog` — working identically for frame-gated and free-running `sclk` (`cs_n` high `>= 6 clk` cycles between frames; `switch/spi_mport.sv` enforces a 6-cycle `cs_gap`). Free-running `sclk` also clears frame counters immediately while `!s_active`.
  - Handoff registers (`s_rx_word`, `s_wd_idx`, `s_wd_req`, `s_lat_req`) reset **only** on `!rst_n`, so `clk` can still safely read the final word of `OP_WRITE`/`OP_CFG` even if `cs_n` rises right after bit 31 (keyed on `fr_valid` rather than `op_active`).

---

## 4. Switch Link Protocol

Every `cs_n` frame sends word 0 = `CMD {30'b0, OP[1:0]}`, word 1 = **bubble** (lets `clk` decode CMD and stage word 2 in `xc_word`), and words `2+` = payload:

| `OP` | Name | Words (`2+`) | Behavior |
|---|---|---|---|
| `2'd0` | `OP_POLL` | 1 word (MISO) | `{13'b0, net_enable, link_ok, ~q_full[3:0], tx_pick[1:0], pick_pending[10:0]}` where `pick_pending = 3 + t_len[tx_pick]` (0 if none eligible). |
| `2'd1` | `OP_READ` | `LEN + 3` words (MISO) | Streams `tx_pick`'s buffer: word 0 with forced `MAGIC = 2'b10`, word 1 (SRC), `LEN` payload words, and trailing `{CRC16, 16'h0}` (CRC-16/CCITT-FALSE, poly `0x1021`, init `0xFFFF`). Advances `rr_ptr <= tx_pick + 1`. If `tx_pick_v == 0`, sets `s_null = 1` and streams `0` without touching any core's TX buffer. Aborted frames release `t_sending` on `fr_end`. |
| `2'd2` | `OP_WRITE` | `LEN + 3` words (MOSI) | Checks `MAGIC == 2'b10` and `LEN <= 6` on word 2; writes words `0..LEN+1` into `q_buf[c]` for every core in `w_msk = rx_word[13:10]` (if `net_enable && link_ok && !quiesce_i && !q_full[c]`); commits `q_full[c] <= 1` on word `LEN+1` (`w_committed` prevents duplicate commit if a core pops before the CRC word ends); consumes trailing CRC word. |
| `2'd3` | `OP_CFG` | 2 words (MOSI) | Word 2 sets `{link_ok, rsvd, id_board[13:0], id_rank[15:0]}`; word 3 updates 8-bit `link_errs` mirror. |

**TX Push-Quiet Debounce (`LOC_ARB_AGE = 16`):** A queued core (`t_queued[c] = 1`) counts `t_age[c]` up to `16` quiet `clk` cycles before asserting `tx_elig[c]`, ensuring software can overwrite a packet by re-pushing word 0 without racing the link engine. A same-cycle race guard (`rd_start_now`) also blocks a core push on the exact cycle `OP_READ` claims that core's buffer.

---

## 5. Core MMIO Contract & Quiescence

Mapped at `0xF000_0000 + (core_addr << 2)` via `datapath.sv`:

| `core_addr` | Byte Offset | Name | Access | Behavior |
|---|---|---|---|---|
| `3'd0` | `0x00` | `NET_ID` | R | `{id_board[15:0], id_rank[15:0]}` (0 until `OP_CFG`) |
| `3'd1` | `0x04` | `NET_STATUS` | R | `{8'b0, link_errs[7:0], 13'b0, link_ok, ~(t_queued[c]\|t_sending[c]), q_full[c]}` |
| `3'd2` | `0x08` | `NET_TX_DATA` | W | Word 0 latches `LEN` (ignored if `> 6`); `1 + LEN` more pushes set `t_queued[c] = 1`. Re-pushing a MAGIC word 0 while queued (not sending) restarts the count. Pushes while `t_sending` are ignored. |
| `3'd3` | `0x0C` | `NET_RX_DATA` | R | Pops `q_buf[c][q_len - q_rem]` and decrements `q_rem`; hitting `q_rem == 1` clears `q_full[c]`. Persistent counter: stopping mid-pop holds the slot occupied (backpressuring the switch via `~q_full`); over-reads wrap into the next packet until resynced. |
| `3'd4` | `0x10` | `GPIO` | R/W | Bidirectional pad `bidir[43]` (Schmitt input, slow slew, PU when `OE=0`, reset `0` on external `rst_n`). Write: `bit 0 = OUT`, `bit 1 = OE`. Read: `{29'b0, IN, OE, OUT}` where `IN` is 2-FF synced in `chip_core`. Preserved across `quiesce_i`/`CMD_HALT`. |
| `3'd6` | `0x18` | `NET_CTRL` | R | `{31'b0, net_enable}` (written only by host sideband `host_we && host_sel`; `0→1` clears `link_errs`). |

`net_ni` also exports a registered switch hint `tx_rdy_o` (`tx_rdy_q <= |tx_elig`, `clk` domain) routed to `bidir[44]` (`net_tx_rdy`).

**Quiescence (`quiesce_i` → `quiescent_o`):**
```systemverilog
assign quiescent_o = quiesce_i && cleanup_done_q && !core_req && !cp_busy &&
                     !(|t_queued) && !(|t_sending) &&
                     !(op_active && (op == OP_READ) && !s_null);
```
When `quiesce_i` asserts and the core port is idle, `net_ni` clears all RX queues (`q_full <= 0`) and idle partial TX counts (`t_cnt`), discards incoming `OP_WRITE`s, waits for any queued/in-flight `OP_READ` (including its CRC word) to finish, and holds `quiescent_o = 1` stably even while the switch keeps polling (`OP_POLL`/`OP_CFG`).

---

## 6. Verification

- **`tb/spi_net_engine_tb.sv`** (18 directed unit tests against a standard Mode-0 multi-mode switch BFM):
  1. `OP_CFG` (`NET_ID`, `LINK_OK`, `LINK_ERRS`), `ENABLE = 0` gating TX/RX, `ENABLE 0→1` clearing `LINK_ERRS`.
  2. Full `OP_POLL` + `OP_READ` (`LEN = 0, 1, 2, 6`) + bit-exact CRC-16/CCITT-FALSE checks (plus known-answer vectors `"1234" → 0x5349`, `"12345678" → 0xA12B`, `0xDEADBEEFCAFEBABE → 0x07BA`).
  3. Multicast `OP_WRITE` (`mask = 4'b0011`), core pop & `RX_AVAIL` clearing.
  4. Round-robin fairness + non-zero MOSI on `OP_READ`'s CRC word (regression proving no spurious CMD re-decode) + `LOC_ARB_AGE` debounce check.
  5. `s_null` `OP_READ` preserving an unrelated core's partial TX buffer.
  6. **Slow `sclk` (10 MHz < `clk/2`)** + **fast core RX pop during slow CRC word** (proving `w_committed` prevents duplicate commit on `fr_end`) + **frame-gated `sclk`** (stopped between frames).
  7. Bad-MAGIC and `LEN > MAXP` `OP_WRITE` rejection, `LINK_OK = 0` blocking, mid-frame aborted `OP_WRITE` atomicity, bad-LEN TX word 0 ignored, re-push word 0 restart, over-read desync/resync, `quiesce_i` cleanup, and **Test 17: empty `cs_n` pulse + 1-bit & 13-bit mid-word abort recovery** (verifying `c_frame_tog`/`fr_end_d` epoch resync).
- **`tb/spi_mport_ni_tb.sv`:** Connects real `switch/spi_mport.sv` (switch-side SPI master) directly to `src/net_ni.sv` on detuned (`~48.8 MHz`) and slow (`20 MHz`) clocks across all 4 link ops, `LEN = 0/1/2/6`, RR, CRC-16, and `ENABLE` gating.
- **`tb/chip_quiescence_tb.sv` & `tb/chip_e2e_tb.sv`:** Full-chip quiescence and live core-0-to-core-3 loopback over real `input[5:3]` + `bidir[47]` pads via `spi_mport.sv`.

---

## 7. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.g_hostif.u_net_ni.*`, `u_net_spi_slave.*`, and `chip_e2e_tb.u_mport.*`:

- **Link bringup (`202.88 µs`):** `u_mport.cmd_cfg` sends `OP_CFG` (`link_ok=1, board=1, rank=5`); host writes `NETCTL = 1`. At `382.14 µs`, all 4 cores read `NET_ID` (`0x0001_0005`).
- **TX push → Switch `OP_READ` → CRC-16 → Switch `OP_WRITE` → RX pop (`384.59 – 409.00 µs`):**
  1. Core 0 writes 4 words (`hdr=0x8001_6002, src, 0xCAFE_1111, 0xCAFE_2222`) to `NET_TX_DATA` (`384.59 – 390.84 µs`); `tx_pick_v` rises at **`391.39 µs`**.
  2. `u_mport.cmd_read` fires at **`394.11 µs`** to drain the packet and verify CRC-16 (`tx_crc`).
  3. `u_mport.cmd_write` fires at **`403.00 µs`** to reflect the packet into Core 3's RX buffer.
  4. Core 3 exits `rx_wait` and pops all 4 words from `NET_RX_DATA` at **`408.64 µs`**, computing `x30 = 0xCAFE_3333`.
- **Quiescence cleanup (`412.24 – 412.31 µs`):** Once `datapath.quiescent = 1`, `u_net_ni` asserts `cleanup_done_q = 1` at `412.31 µs`.
