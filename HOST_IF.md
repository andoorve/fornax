# Host Interface Specification — v1 (mailbox, word-at-a-time)

The 4-core cluster is operated as a co-processor: a host drives it over SPI,
loads a program into SDRAM, starts the cores, and polls for completion.
V1 moves data one 32-bit word per mailbox access (no burst DMA engine — that
is V2). This document is the protocol contract; `src/mailbox.sv` /
`src/spi_slave.sv` implement it (V1), `scripts/asm.py` programs still assemble
unchanged.

## 1. Pin assignment

Chip pins are fixed by the wafer.space bondout. The interface uses pads that
are currently free (`chip_top.sv`: `NUM_INPUT_PADS=2`, 43 of 52 bidir pads
used by SDRAM, leaving bits 51–43).

| Signal | Pad | Direction (from chip's view) | Notes |
|---|---|---|---|
| `spi_sclk` | input pad 0 | input | host-driven clock, sampled by chip `clk` |
| `spi_mosi` | input pad 1 | input | host → chip data |
| `spi_miso` | bidir pad 51 | output (oe=0) | chip → host data |
| `spi_cs_n` | bidir pad 50 | input (oe=0) | active-low frame |
| — | bidir pads 49–43 | unused | reserved (IRQ in V2) |

`clk` and `rst_n` keep their dedicated pads and are not part of this count.

## 2. SPI framing

- Mode 0 (CPOL=0, CPHA=0), MSB-first.
- Every access is a fixed 40-bit frame while `spi_cs_n` is low:
  1. **Command byte**: bit 7 = `RnW` (1 = read, 0 = write), bits 6:0 = register
     address (§3).
  2. **32-bit data**: on write, host → chip; on read, chip drives `spi_miso`,
     host may clock don't-care bytes.
- Byte order within the 32-bit field: big-endian (MSB first), matching the
  MSB-first bit order.
- `spi_sclk`, `spi_mosi`, `spi_cs_n` are asynchronous to `clk`; the chip
  synchronizes them with 2-FF synchronizers and samples logic on `clk`. The
  host must hold each frame's `spi_cs_n` high for at least 4 chip-clock cycles
  between frames.
- Because of the synchronizer latency, the **low phase of `spi_sclk` must
  span at least 3 chip-clock cycles** (the chip shifts `miso` on the
  detected falling edge, up to 3 clocks after the real edge; the first data
  bit after the command byte needs the same gap while the mailbox decodes
  and loads the read value). At `clk` = 50 MHz this caps a 50%-duty SPI
  clock at ~8 MHz.
- Reads of `STATUS` (reg 0) are always safe, including while busy.

## 3. Register map

All registers are 32-bit. Addresses are 7-bit register indices.

| Addr | Name | R/W | Reset | Description |
|---|---|---|---|---|
| 0x00 | `ID` | R | `0x434C5354` | `"CLST"`. Presence/health check. |
| 0x04 | `STATUS` | R | 0 | bit0 `BUSY` (command in flight), bit1 `CORES_RUN`, bit2 `MEM_RDY` (SDRAM init complete — poll before the first `WRITE`/`READ` after reset), bits[15:8] `ERR` code (§6) |
| 0x08 | `CMD` | W | — | write executes a command (§4). Write while `BUSY` is an error. |
| 0x0C | `ARG0` | W | 0 | command argument 0 |
| 0x10 | `ARG1` | W | 0 | command argument 1 |
| 0x14 | `DATA` | R/W | — | data window (§4.1). Auto-increments `ARG0` on each access. |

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
| 0x04 | `RUN` | entry word addr | reserved, write 0 | releases the core-domain reset; all 4 cores begin fetching at `ARG0` |
| 0x05 | `HALT` | — | — | asserts core-domain reset; cores stop. SDRAM contents preserved (no init re-run). |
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
| Program | `0x000_0000`–`0x000_0FFF` | 4K words (16 KB) program image, loaded with `WRITE` before `RUN` |
| Reserved | `0x000_1000` | **done word** — program writes `0xDEAD_C0DE` here as its last action |
| Data | `0x000_1001`+ | host/kernel data, layout agreed per program |

Done convention: the host detects completion by `READ`-ing the done word and
comparing against `0xDEAD_C0DE`. No mailbox snoop logic, no interrupt in V1.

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

Consequence: word-aligned data (`sw`/`lw`, program images, the done word) is
endianness-neutral and needs no special host handling; only sub-word access
(`lb/lh/sb/sh`, strings, packed byte structures) observes the layout above.

Boot sequence:

```
1. reset chip (rst_n)
2. READ  ID  → expect 0x434C5354
3. poll STATUS until `MEM_RDY` (bit2) — SDRAM init takes ~200 µs; writes
   issued earlier queue in an 8-word FIFO and overflow (`ERR=0x05`)
4. CMD=HALT                        (ensure cores in reset)
5. CMD=WRITE, ARG0=PROG, ARG1=len  ; stream program words via DATA
6. CMD=WRITE, ARG0=DATA_BASE, ...  ; stream initial data
7. CMD=WRITE, ARG0=0x1000, ARG1=1  ; DATA = 0  (clear done word)
8. CMD=RUN,   ARG0=entry
9. poll: CMD=READ, ARG0=0x1000, ARG1=1; DATA == 0xDEAD_C0DE → done
10. CMD=HALT ; READ results via CMD=READ from data region
```

## 6. Error codes (`STATUS.ERR`, sticky until `ACK`/`NOP`)

| Code | Meaning |
|---|---|
| 0x01 | illegal command opcode |
| 0x02 | `CMD` written while `BUSY` |
| 0x03 | `DATA` accessed with no transfer in flight |
| 0x04 | bad argument (e.g. `READ`/`WRITE` count 0, or `RUN` entry ≥ region end) |
| 0x05 | `DATA` write FIFO overflow — host streamed faster than the SDRAM drained; one or more words were **lost**. The host cannot know which, so: `NOP`-abort, then re-issue the **entire** transfer (words already queued before the overflow are indistinguishable from the lost ones) |

## 7. V2 plan: burst DMA + IRQ (not implemented)

### 7.0 What V2 does and does not buy

The SPI wire stays 1 word per 40-bit frame in V2 — the DMA engine does **not**
raise wire throughput (that is V3, §8). V2 buys:

1. **SDRAM efficiency**: streams move over the controller's `burst4` path
   (4-beat groups, row hits) instead of scattered single-word requests.
2. **Overlap**: cores may `RUN` while a stream drains; the SDRAM arbiter
   interleaves DMA and LSU traffic.
3. **IRQ**: the host stops polling `STATUS`/done words.

Boot-time math (4 banks × 16 KB, 50 MHz `clk`): V1 ≈ 82 ms @ 8 MHz SPI.
V2 alone ≈ unchanged (wire-limited). V2 + V3 quad ≈ 20 ms. If boot latency
is the driver, sequence V3 first; V2 second for overlap + IRQ.

### 7.1 Protocol deltas (backwards compatible)

New opcodes; V1 hosts never issue them and see no V1 behavior change.

| Opcode | Name | `ARG0` | `ARG1` | Action |
|---|---|---|---|---|
| 0x07 | `SWRITE` | base word addr | count | accepted immediately if DMA idle; host streams `DATA` as in V1, engine drains the write FIFO over `burst4`; IRQ on drain-complete |
| 0x08 | `SREAD` | base word addr | count | engine prefetches count words over `burst4` into a read FIFO; each `DATA` read pops it at full wire rate; IRQ on FIFO empty |
| 0x09 | `IACK` | — | — | read-to-clear the IRQ source latch (also clears `ERR` like `ACK`) |

Register deltas:

| Addr | Name | R/W | Description |
|---|---|---|---|
| 0x18 | `IRQS` | R/W1C | bit0 stream complete, bit1 `ERR` set, bit2 done-word write (snoop) |
| 0x1C | `WCNT` | R | words left in the active stream (drain progress, unlike `ARG0` which tracks host-side commit) |

`STATUS` gains bit3 `WACT` (write stream draining), bit4 `RACT` (read stream
active). `BUSY` (bit0) keeps meaning "mailbox-owned command in flight"; a
draining `SWRITE` after its last `DATA` frame sets `WACT`, not `BUSY`, so the
host can `RUN` immediately.

### 7.2 IRQ

`IRQ` on bidir pad 49 (already reserved in §1), level-high, OR of the
`IRQS` latch bits; cleared by W1C through `IRQS` (or `IACK` for all).
Done-word snoop: the DMA write path compares accepted writes against the
done-word address of the target bank (`addr[22:21]` = bank, word offset
0x1000) and value `0xDEAD_C0DE`; match latches `IRQS[2]`. This replaces the
host's ~10 µs done-word poll loop.

### 7.3 SDRAM arbitration

Today the mailbox owns the whole port while `BUSY` (`mb_busy` mux in
`chip_core`) — fine because cores are halted. With overlap that mux becomes
a real arbiter:

- LSU/icache requests win when `CORES_RUN` and a request is pending
  (compute latency matters more than stream drain).
- The DMA engine otherwise holds the port for exactly one `burst4` group
  (4 beats: `valid` held, `addr[3:2]` stepped per `ready`, same handshake
  the datapath arbiter uses in `datapath.sv`), then re-arbitrates — no
  starvation either way.
- `sdram_ctrl` needs no changes: burst4 is already a requester-side pattern.

The V1 8-deep write FIFO grows to serve as the DMA buffer (target ≥ 32
entries: 8 beats of wire-rate cushion above `burst4` drain rate). Overflow
still fails loudly: `ERR=0x05`, whole-transfer re-issue (§6).

### 7.4 Per-core run masks

`RUN` `ARG1` becomes a 4-bit core-enable mask (0 = all cores, reserved bits
must be 0 → `ERR=0x04` otherwise). Mailbox holds per-core `entry_pc[0:3]`
(latched from `ARG0` + mask) and per-core reset bits; `datapath` takes
`entry_pc[3:0]` + per-core reset instead of the single `entry_pc`, with the
existing single-`entry_pc` behaviour as the all-cores special case. `STATUS`
gains a 4-bit `CORES_RUN` field (bits [19:16]) replacing the single bit1
(bit1 kept as its OR for V1 hosts).

### 7.5 Implementation order and test plan

1. **Max-rate stress TB first** (cheap, de-risks the FPGA V1): boot at ~8 MHz
   SPI with forced refresh pressure; assert no `ERR=0x05`.
2. **V3 quad DATA phase** (§8) — self-contained wire-speed win, spec already
   written; mailbox TB gains a quad-mode BFM.
3. **V2 DMA engine + arbiter + IRQ** — `mailbox_dma.sv` sibling of the
   mailbox FSM sharing the FIFO; `prog_sdram_tb` gains a `+V2` mode: cores
   running while a background `SWRITE` drains, IRQ-driven completion, no
   `ERR=0x05` under LSU+DMA load.
4. **Run masks** — `prog_sdram_tb` `+HEX0..3` boot with mask 0b0001, cores
   1–3 verified still halted.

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
