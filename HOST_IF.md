# Fornax Host Interface Specification — v1 (mailbox, word-at-a-time)

The 4-core cluster is operated as a co-processor: a host drives it over SPI,
loads a program into SDRAM, starts the cores, and polls for completion.
V1 moves data one 32-bit word per mailbox access (no burst DMA engine — that
is V2). This document is the protocol contract; `src/mailbox.sv` /
`src/host_spi_slave.sv` implement it (V1), `scripts/asm.py` programs still assemble
unchanged.

## 1. Pin assignment

Chip pins are fixed by the wafer.space `1x0p5` bondout (`chip_top.sv`:
`NUM_INPUT_PADS=6`, `NUM_BIDIR_PADS=48`; 43 bidir pads `[42:0]` are used by
SDRAM, `[45:43]` are auxiliary West pads (`gpio`, `net_tx_rdy`, `clk_cpu_div2`),
and all 6 Schmitt-trigger SPI inputs + 2 tri-state MISO pads sit on North).

*v3 note:* mailbox SPI traffic may transit the off-chip switch transparently;
mailbox sideband `0x20` reads `NET_ID` (read-only) and `0x24` reads/writes
`NET_CTRL` (`ENABLE`), see `docs/net_ni.md`.

| Signal | Pad | Direction (from chip's view) | Notes |
|---|---|---|---|
| `spi_sclk` | `input_PAD[0]` (`in_s`, PD) | input | host-driven Mode-0 clock (async CDC into `clk`) |
| `spi_mosi` | `input_PAD[1]` (`in_s`, PD) | input | host → chip data |
| `spi_cs_n` | `input_PAD[2]` (`in_s`, PU) | input | active-low frame |
| `spi_miso` | `bidir_PAD[46]` (`bi_24t`) | tri-state output | driven during read data phase (`miso_oe`) |
| `spi_s_*` | `input_PAD[5:3]`, `bidir_PAD[47]` | SPI slave | off-chip NET switch link (`docs/net_ni.md`) |
| `gpio` | `bidir_PAD[43]` (`bi_24t`, Schmitt, slow slew) | bidirectional | core MMIO `0xF000_0010` (`W:{OE,OUT}`, `R:{IN,OE,OUT}`; West, PU when `OE=0`) |
| `net_tx_rdy` | `bidir_PAD[44]` (`bi_24t`, slow slew) | output | registered `net_ni` TX-ready hint (`\|tx_elig`; West) |
| `clk_cpu_div2` | `bidir_PAD[45]` (`bi_24t`, slow slew) | output | `clk_cpu/2` diagnostic toggle (`0` when reset/halted; West) |

`clk` and `rst_n` keep their dedicated pads and are not part of this count.

## 2. SPI framing

- Standard Mode 0 (CPOL=0, CPHA=0), MSB-first: chip samples `spi_mosi` on
  `posedge spi_sclk` and launches/shifts `spi_miso` on `negedge spi_sclk`.
- Every access (both reads and writes) is a symmetric **48-bit (6-byte) frame**
  while `spi_cs_n` is low:
  1. **Byte 0 (command byte)**: bit 7 = `RnW` (1 = read, 0 = write), bits 6:0 =
     register address (§3).
  2. **Byte 1 (pad / turnaround byte)**: host drives `0x00` on writes; provides
     an 8-`sclk` CDC turnaround window on reads while the `clk` domain decodes
     byte 0 and stages the 32-bit read value.
  3. **Bytes 2–5 (32-bit data)**: on write, host → chip; on read, chip drives
     `spi_miso` (`miso_oe = 1` across bits 31..0), host may clock don't-care
     bytes.
- Byte order within the 32-bit field: big-endian (MSB first), matching the
  MSB-first bit order.
- Shift registers run directly in the asynchronous `spi_sclk` domain (up to
  `spi_sclk <= clk`, free-running or frame-gated) with per-frame 2-FF toggle
  CDC into `clk` and synchronous frame-epoch reset (no async `cs_n` reset).
  The host must hold `spi_cs_n` high for at least **6 chip-clock cycles**
  between frames.
- On `CMD_READ`, wait ~32 chip clocks after the `CMD_READ` frame for initial
  SDRAM word-0 prefetch (covers row-miss + refresh); subsequent words in a
  multi-word `CMD_READ` prefetch at byte 0 (`byte8_i`) and overlap the
  remaining 40 `sclk` cycles automatically.
- Reads of `STATUS` (reg `0x04`) are always safe, including while busy.

## 3. Register map

All registers are 32-bit. Addresses are 7-bit register indices.

| Addr | Name | R/W | Reset | Description |
|---|---|---|---|---|
| 0x00 | `ID` | R | `0x46524E58` | `"FRNX"`. Presence/health check. |
| 0x04 | `STATUS` | R | 0 | bit0 `BUSY` (command in flight), bit1 `CORES_RUN`, bit2 `MEM_RDY` (SDRAM init complete), bit3 `DONE` (cores halted and local work drained, §5), bits[15:8] `ERR` code (§6) |
| 0x08 | `CMD` | W | — | write executes a command (§4). Write while `BUSY` is an error. |
| 0x0C | `ARG0` | W | 0 | command argument 0 |
| 0x10 | `ARG1` | W | 0 | command argument 1 |
| 0x14 | `DATA` | R/W | — | data window (§4.1). Auto-increments `ARG0` on each access. |
| 0x20 | `NET_CFG` | R/W | `0xFFFF_0000` | **NET ring** (NET_RING.md §4/§6): write `{N[15:0], RANK[15:0]}` (`RANK=0xFFFF` ignored). Writable only while `NET_CTRL.ENABLE=0`. Sidebanded past the SDRAM port; allowed in any mailbox state. Read returns the NI's current `{N, RANK}`. |
| 0x24 | `NET_CTRL` | R/W | 0 | **NET ring**: write bit0 `ENABLE`. `ENABLE` 0→1 clears the NI counters and `RING_OK`. Reads return `{31'h0, ENABLE}`. |

`ARG0`/`ARG1` may be read back (R) so the host can recover the data-window
pointer after a partial transfer.

## 4. Commands

Write `CMD` to execute. Arguments are taken from `ARG0`/`ARG1` at the moment
`CMD` is written.

| Opcode | Name | `ARG0` | `ARG1` | Action |
|---|---|---|---|---|
| 0x01 | `NOP` | — | — | no-op; clears `ERR` |
| 0x02 | `WRITE` | SDRAM word addr | word count | each `DATA` write stores one 32-bit word at `ARG0`, then `ARG0++`; command stays `BUSY` until count words received |
| 0x03 | `READ` | SDRAM word addr | word count | each `DATA` read returns the word at `ARG0`, then `ARG0++`; `BUSY` until count words served |
| 0x04 | `RUN` | entry word addr | reserved, write 0 | releases the core-domain reset; all 4 cores begin fetching at `ARG0`. Rejected (`ERR=0x06`) while `CORES_RUN` is set — `HALT` first. |
| 0x05 | `HALT` | — | — | asserts core-domain reset; cores stop. SDRAM contents preserved (no init re-run). Rejected (`ERR=0x06`) while `CORES_RUN` is set without `DONE` — abort a running program with external reset instead (§5). |
| 0x06 | `ACK` | — | — | clears sticky `ERR` |

Aborting a `WRITE`/`READ` mid-transfer (raising `spi_cs_n` before the word
count is satisfied) leaves `BUSY` set; the host must issue `NOP` (does **not**
clear a partial transfer) — V1 rule: a partially received `WRITE` stores
nothing; a partially served `READ` is restarted by issuing `READ` again.
Avoid both; transfer whole commands.

## 4.1 Data window semantics

`DATA` accesses only valid while a `WRITE`/`READ` is in flight. Any `DATA`
access outside an active transfer returns 0 / is ignored and sets `ERR=0x10`.

## 5. SDRAM memory map & boot convention

SDRAM is word-addressed (32-bit words, 28-bit word address). V1 conventions:

| Region | Word addr range | Use |
|---|---|---|
| Program | `0x000_0000`–`0x000_0FFF` | 4K words (16 KB) shared program image, loaded **once at physical 0x0** (bank 0) with `WRITE` before `RUN`; the single instruction-fetch refill port reads bank 0 on every chip, so no per-bank replication |
| Data | `0x000_1000`+ | host/kernel data, layout agreed per program |

The program image is shared by all lanes (ISA.md "Shared instruction image &
peer-mask cohorts"): load one copy at word 0 of bank 0; lanes 1–3 banks start
NOP-filled and serve only as per-lane private data scratch regions. Each lane
ends with `halt` (`0x0000007B`). `STATUS.DONE` asserts after all
lanes halt, accepted SDRAM and core NET requests drain, and queued or active
local NET transmissions finish. Cleanup discards unread local RX packets and
partially assembled TX packets; once cleanup begins, incoming packets for these
cores are dropped until the next `RUN`. Ring forwarding continues. Packets
already sent may still be in flight or arrive after a later `RUN`; `DONE` does
not guarantee remote receipt or an idle ring.

The network must make progress for queued local transmissions to drain. For
example, a queued packet with NET disabled keeps `DONE` low until NET is enabled.
A spinning lane or blocked collective also prevents `DONE`. The host may poll
`STATUS` while running.

Host SDRAM `READ`/`WRITE` commands are **rejected while `CORES_RUN` is set**
(`ERR=0x06`). Poll `DONE` → issue `HALT` → `READ` results. `DONE` clears on
core reset (`HALT` or external reset); a new `RUN` starts with `DONE` clear.

### Byte endianness

SDRAM is little-endian at the byte level: byte `n` of the address space is bits
`[8*(n%4)+7 : 8*(n%4)]` of word `n>>2` (byte at offset 0 = bits [7:0]). This is
fixed by the LSU byte-lane mapping (`src/lsu.sv`: `lb` extracts per
`addr[1:0]`, `sb` steers `wmask = 4'b0001 << addr[1:0]`), identically for SDRAM
and scratchpad. Two independent orderings, do not conflate them:

- **Wire** (SPI frame §2): the 32-bit data field is transmitted MSB-first
  (big-endian byte order). Transport only; irrelevant to memory layout.
- **Payload**: byte placement inside each word must be little-endian. A byte
  array `AB CD EF…` loaded via `WRITE` packs as word 0 = `0x4443_4241` (A in
  bits [7:0]), word 1 starting with `EF…`.

Consequence: word-aligned data (`sw`/`lw`, program images) is
endianness-neutral and needs no special host handling; only sub-word access
(`lb/lh/sb/sh`, strings, packed byte structures) observes the layout above.

Boot sequence:

```
1. reset chip (rst_n)
2. READ  ID  → expect 0x46524E58
3. poll STATUS until `MEM_RDY` (bit2) — SDRAM init takes ~200 µs; writes
   issued earlier queue in an 8-word FIFO and overflow (`ERR=0x05`)
4. CMD=HALT                        (ensure cores in reset)
5. CMD=WRITE, ARG0=PROG, ARG1=len  ; stream program words via DATA
6. CMD=WRITE, ARG0=DATA_BASE, ...  ; stream initial data
7. CMD=RUN,   ARG0=entry
8. poll STATUS until `DONE` (bit3) set → cores halted and local work drained
9. CMD=HALT
10. CMD=READ results via CMD=READ from data region
11. next image: CMD=WRITE directly (cores already halted; HALT also reset the I$)
```

## 6. Error codes (`STATUS.ERR`, sticky until `ACK`/`NOP`)

| Code | Meaning |
|---|---|
| 0x01 | illegal command opcode |
| 0x02 | `CMD` written while `BUSY` |
| 0x03 | `DATA` accessed with no transfer in flight |
| 0x04 | bad argument (e.g. `READ`/`WRITE` count 0, or `RUN` entry ≥ region end) |
| 0x05 | `DATA` write FIFO overflow — host streamed faster than the SDRAM drained; one or more words were **lost**. The host cannot know which, so: `NOP`-abort, then re-issue the **entire** transfer (words already queued before the overflow are indistinguishable from the lost ones) |
| 0x06 | SDRAM `READ`/`WRITE` or `RUN` while `CORES_RUN` is set, or `HALT` while running without `DONE` (§5) |

## 7. V2 deltas (not implemented in V1)

- Burst DMA engine: `WRITE`/`READ` stream over the SDRAM `burst4` path;
  mailbox arbiter yields the SDRAM port to LSU traffic once `CORES_RUN`.
- `IRQ` on bidir pad 49: asserted on `STATUS.DONE` set (all lanes halted) and
  on `ERR` set.
- Per-core run masks and per-core status via `ARG1`.

## 8. V3: QSPI data phase (not implemented in V1/V2)

Full-frame QSPI (quad from the command byte on) is rejected: quad-mode
*slave* support on MCUs is rare, and it costs 2 extra pins for marginal gain
on the short command/argument phase. Instead, V3 keeps the V1/V2 frame shape
and widens **only the `DATA` phase** to dual/quad — the flash-style pattern:

- Pins: `spi_io0..spi_io3` replace the single `spi_mosi`/`spi_miso` pair
  (IO0/IO1 reuse the V1 pins, IO2/IO3 come from the reserved bidir pads).
  `spi_sclk`/`spi_cs_n` unchanged.
- Mode selection: after the command byte, a 2-bit **mode** field on IO0/IO1:
  `0b00` = 1-bit (V1/V2 behavior, default), `0b01` = dual, `0b10` = quad,
  `0b11` reserved. V1 hosts that never clock a mode field default to `0b00`
  — the next 2 bits they clock are simply the first data bits, which in
  1-bit mode are taken from IO0 as before. Backwards compatible by
  construction.
- In dual/quad mode, command byte, mode field, and the `STATUS`-register
  readback phase stay 1-bit; only `DATA`-window words transfer 2/4 bits per
  `spi_sclk` edge, MSB-first across lanes (IO0 = MSB).
- Turnaround: 4 chip-clock-cycle gap (CS stays low) between the last write
  bit and the first read bit when direction flips mid-transfer.
- Throughput target: quad @ 10 MHz ≈ 4× word rate of V1; combined with the
  V2 DMA engine this is the bulk-data configuration.

Host support caveat stands: worth building only if the V2 host can drive
quad mode (FPGA, or an MCU with a real quad controller). A plain-SPI host
ignores V3 entirely.
