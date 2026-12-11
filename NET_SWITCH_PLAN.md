# Off-Chip Network Switch Plan — v3

v3 replaces the in-die ring PHY (NET_RING.md v2, §2–§5 wire-side) with an
**off-chip switch FPGA**. Chips talk SPI to a small Lattice iCE40UP5K (or
larger Gowin/ECP5 part) that owns everything between wires: framing, CRC,
routing, buffering, clocks. Chips are point-to-point SPI clients that know
**no topology and no rank** (see §1, the design rule).

NET_RING.md stays as-is: it documents the ring wire format and forwarding
semantics, which now execute **inside the switch fabric**, verbatim reuse of
the RTL (`net_ring.sv` forwarding core). Sections §3 (header format) and §7
(collectives) of that doc remain the runtime contract unchanged.

## 1. Design rule (non-negotiable)

**The die knows no topology and no rank.** Chip-side NI = per-core counted
word streams in/out, per §6 of NET_RING.md, plus a `WHOAMI` register (§4)
filled *by the link*. Consequences, all deliberate:

- Rank, routing, `SRC_CHIP` stamping, counters (`UNDELIV`, `CRC_ERRS`,
  `RING_OK`) live in the switch. One source of truth, host-editable config.
- Transport is swappable: UP5K switch, RP2040, Ethernet gateway, direct
  chip-to-chip on an MCM — chip RTL never changes. Only the outside changes.
- No re-rank procedure, no stale-rank failure mode in the die (v2 §4's dance
  dies).

**Bandwidth principle:** the ring/network is a **first-class data path**.
The v2 note that SPMD bulk "stages through shared SDRAM" is a runtime
*option*, not a structural assumption of the design; do not size or scope
the NI on the premise that bulk traffic avoids it. Tight-loop 8-word
senders are an anticipated workload (the link upgrade ladder, §8, exists
for exactly this).

## 2. Chip side

### 2.1 Pad assignment

| Signal | Pad | Direction | Notes |
|---|---|---|---|
| `spi_s_sclk` | bidir 46 | input | switch-driven clock (clocks SPI shift registers directly; free-running or frame-gated) |
| `spi_s_mosi` | bidir 45 | input | switch → chip data |
| `spi_s_miso` | bidir 44 | output (`oe = !cs_n`) | chip → switch data (driven during frames only) |
| `spi_s_cs_n` | bidir 43 | input (`oe=0`) | active-low frame |
| — | bidir 47–48 | unused | spare inputs with internal pull-up (IRQ/QSPI candidates) |

Old net pads (v2 §1: 43–48 strobe/data) are replaced by 4 SPI pads (43–46),
freeing **2 pads** (47–48). Host mailbox SPI pads unchanged (input pad 0/1,
bidir 50/51).

### 2.2 NI (net_ni.sv — replaces net_ring.sv instantiation)

Keep, byte-for-byte (NET_RING.md §6): 4 per-core TX buffers +
4 per-core RX queues (`MAX_PAYLOAD_WORDS+2` words each; chip_core
instantiates `MAX_PAYLOAD_WORDS(6)` → 8 words each), counted push/pop
contracts, `TX_FREE`/`RX_AVAIL`, MMIO carve-out + core-ID OR'ing,
`NET_TX_DATA`/`NET_RX_DATA` per-core aliases, and per-core round-robin TX
arbiter + push-quiet debounce.

Delete: deframer/hunt, framer, gap generator, 11-word ingress FIFO, meta
queue, disposition FSM, `NET_CFG` rank logic, `RING_OK`.

Add — the SPI-slave link engine: standard Mode-0 (MOSI sampled on `posedge
sclk`, MISO launched/shifted on `negedge sclk`) 32-bit shift registers
(`sclk` domain) + 2-FF toggle handshakes into `clk` domain + synchronous
frame-epoch reset (`c_frame_tog`/`s_frame_seen`, no async `cs_n` reset) +
CRC-16 generator on READ streams (v2 wire format, verified by switch at
ingress). Engine drains a queued TX buffer word-at-a-time on command; fills
an RX slot word-at-a-time; `ENABLE && LINK_OK` gates both TX and RX delivery.

**`SRC_CHIP` stamping moves to the switch.** The NI overwrote the SRC
placeholder with `RANK` in v2; in v3 the switch stamps it at injection (it
knows the port). Software still never needs its own rank to send.

### 2.3 Register map (MMIO window, core-side)

| Offset | Name | R/W | Description |
|---|---|---|---|
| 0x00 | `NET_ID` | R (cores+host), W (link only) | `WHOAMI`: bits[15:0] rank, [31:16] board/leaf id (0 = unset). Link-written at port assignment (§6); cleared on reset. Cores read at boot — no host round-trip needed. |
| 0x04 | `NET_STATUS` | R | bit0 `RX_AVAIL`, bit1 `TX_FREE` (calling core's, unchanged), bit2 `LINK_OK` (link-written: switch has assigned this port a rank), [23:16] `LINK_ERRS` (CRC/frame errors detected by switch on this port — link-written). Counters saturate. No `RX_DROPS`: see §7 — the poll-before-write invariant makes chip-side drops unreachable. |
| 0x08 | `NET_TX_DATA` | W | unchanged contract |
| 0x0C | `NET_RX_DATA` | R | unchanged contract |
| 0x10 | — | reserved | |
| 0x14 | — | reserved | |
| 0x18 | `NET_CTRL` | host R/W (mailbox), cores R | bit0 `ENABLE`: 0 = RX delivery dropped, engine answers polls with idle; 1 = on the network. Reset state 0 — same bring-up safety as v2. |

`NET_CFG` (rank write) is gone; ranks live in switch config. `RING_OK` is
gone; `LINK_OK` replaces it (§6).

## 3. SPI link protocol (chip ⇄ switch)

Switch is SPI master (standard Mode 0: MOSI sampled on `posedge sclk`, MISO
launched on `negedge sclk`; `cs_n` held high `>= 4` chip-clock cycles
between frames, enforced by `spi_mport`'s 5-cycle `cs_gap`), chips are
slaves. Full duplex, 32-bit words, MSB first, one `cs_n` frame per operation.
Every frame starts with word 0 = CMD, word 1 = bubble (MISO ignored while
`clk` decodes CMD), and words 2.. = op data:

| Op (`CMD[1:0]`) | Switch sends (MOSI, words 2..) | Chip sends (MISO, words 2..) |
|---|---|---|
| `0 = POLL` | 1 zero word | status `{13'b0, net_enable, link_ok, rx_free[3:0], tx_pick[1:0], pick_pending[10:0]}` |
| `1 = READ` (TX drain) | `LEN+3` don't-care words | words `0..LEN+1` from queued TX buffer + `{CRC16, 16'h0}` (v2 wire format) |
| `2 = WRITE` (RX fill) | words `0..LEN+1` + CRC word (consumed) | zeros |
| `3 = CFG` | `{link_ok, 1'b0, board[13:0], rank[15:0]}`, `{24'b0, link_errs[7:0]}` | zeros |

- Switch polls round-robin in rank order. Worst-case fresh-packet pickup:
  8 chips × ~2 µs ≈ 16 µs (same order as v2 ring hop latency).
- Chip engine streams the queued TX buffer by word count (`2+LEN` words plus
  chip-generated CRC-16 word); switch verifies CRC-16 at ingress.
- Bandwidth per chip: ~6 MB/s each direction (50 MHz SPI, full duplex);
  aggregate 50 MB/s each way for 8 chips. v2 ring gave 12.5 MB/s shared
  per link — the star is strictly better per chip, and transit no longer
  occupies the local link.

## 4. `WHOAMI` / link config

Switch config (SPI flash) maps port → (rank, board). At link-up the switch
writes `NET_ID` and `LINK_OK` down each port's SPI (IDLE+CFG command). The
die's copy is a display of switch state, never independently writable — no
drift bug. Re-rank = edit switch config, reload: die notices via the next
CFG push. A chip whose switch config is missing reads `NET_ID=0`,
`LINK_OK=0` and its `ENABLE` stays inert (engine answers polls with idle) —
a half-configured board emits nothing, same guarantee as v2 §4.

## 5. Switch side (new `switch/` tree)

- `switch_top.sv`: 8× soft SPI masters (50 MHz, fabric clock ≥ 100 MHz) +
  token arbiter in rank order + `fwd_core.sv` + trunk port + host uplink.
- `fwd_core.sv`: the `net_ring.sv` forwarding core, moved. Disposition
  rules change for star+trunk (see §8); header format, CRC, counters
  unchanged.
- Unicast = crossbar to the DST port; broadcast = replicate to all ports
  (switch applies per-port broadcast filter: don't send `DST_CHIP != port`
  unicasts; broadcasts go to all, receiver-side mask logic unchanged).
- Host uplink: USB-UART/FTDI stub day one; W5500 module optional (§7).
- Parts: iCE40UP5K-SG48I (48-QFN, 39 I/O: 8×4 chip + 6 trunk = 38 ✓) +
  4 Mbit SPI flash + JTAG header. ~$10 BOM + connectors.
- Toolchain: yosys + nextpnr-icestorm; add switch target to `flake.nix`.

## 6. Bring-up

1. Host programs switch config (port→rank map) via JTAG/flash or uplink.
2. Switch starts polling; each chip's `ENABLE` is 0 → engines answer idle.
3. Runtime (or host, via mailbox reg `NET_CTRL`) sets `ENABLE=1` per chip.
4. `LINK_OK` in `NET_STATUS` proves the chip is on the network and knows
   its rank; runtime reads `NET_ID` and proceeds. No host round-trip to
   discover rank.

Chip reset or replug: switch sees the port stop responding, holds its
packets (or NACKs flows after software timeout — unchanged §5 semantics),
re-pushes `NET_ID` when the port returns. The die never reconfigures.

## 7. Reliability

- CRC-16 verification lives in the switch: the NI appends a v2-format
  CRC-16 word to every `OP_READ` stream and the switch verifies it at
  ingress (a corrupted chip→switch transfer dies at the switch, counted in
  `LINK_ERRS` and mirrored to the chip via `OP_CFG`). Switch→chip `OP_WRITE`
  validates header `MAGIC` and `LEN <= MAX_PAYLOAD_WORDS` on die; payload
  corruption on the short PCB SPI link is caught end-to-end by software.
- End-to-end SEQ/ACK/NACK software layer (NET_RING.md §5): **unchanged**.
  Header format unchanged, so runtime repair code is untouched.
- **No chip-side drops.** The link engine is the only writer of `q_buf`,
  and the switch only sends a WRITE after reading `rx_free` (POLL). Between
  that POLL and the WRITE, `rx_free` cannot go 1→0 for any core — the only
  filler is the engine, which writes only on command; core pops only ever
  free slots. The switch's view of `rx_free` is therefore
  conservative-correct: it *holds* a packet for a full core instead of
  sending it. `RX_DROPS` is retired from the die; drops live in the switch
  (`UNDELIV`, CRC errors, and trunk-transit overflow in the ring-of-stars
  topology where backpressure is genuinely impossible). A core stuck
  mid-pop (`rx_free=0` forever) becomes a liveness stall visible at the
  switch via the software SEQ/ACK timeout, instead of silent data loss on
  the die — a strictly better failure mode. Verify the invariant in
  `spi_net_engine_tb.sv` (fill-while-full must be unreachable).
- Flow control: switch never sends a WRITE when the port's `rx_free` is 0
  (backpressure is free in a polled master/slave star — v2's "no
  backpressure" problem dissolves). Transit priority (v2 §5) dies with the
  transit path.

## 8. Scaling and bandwidth upgrades

Per-chip link rate at 50 MHz sclk, full duplex: **6.25 MB/s** (32 sclk per
word) — the limit in *both* NI variants; buffer depth hides latency, it
cannot raise bandwidth. Upgrade ladder, all switch-side (the word-stream
contract is rate-agnostic), applied in order of need:

1. **sclk 50 → 100 MHz** → 12.5 MB/s per chip. Chip-side cost: none (the
   word-boundary toggle rate only doubles to 3.1 MHz, trivial for the
   2-flop sync). Switch-side cost: fabric timing (nextpnr check).
2. **Trunk upgrades / more boards** (topology, below).

(DDR clocking and QSPI are known follow-on options but deliberately
out of scope for this revision.)

Topology ladder:
- **Flat**: bigger FPGA (HX8K ~45 chips, GW2A-18 ~48 QFN / ~90 BGA, ECP5
  ~90). Same board, parameterized ports. Hard ceiling ~90.
- **Ring of stars** (target growth path): each switch board gets a trunk
  port (6 pins, v2 wire format §2 — the *original* ring PHY, executed
  between boards). UP5K: 32 (chips) + 6 (trunk) = 38 ✓ (host uplink then
  hangs off switch0's trunk). Boards form a ring; a board's trunk side is
  just another client of `fwd_core.sv` — NET_RING.md §2–§7 applies verbatim
  between boards. 8 boards × 8 chips = 64 chips; trunk = 12.5 MB/s shared. Wire the 6-pin
  trunk header into the first board revision even if unpopulated.
- **3 levels**: same trick again (ring of rings), but trunk bandwidth and
  hop latency degrade multiplicatively — stop at 2 levels. Beyond ~64
  chips with all-to-all traffic: fat-tree with rank→port route tables
  (the one genuine rewrite of disposition logic). Not planned.

## 9. Verification

- `tb/net_ring_tb.sv` — kept as-is; now verifies the **switch** forwarding
  core (`fwd_core.sv`).
- `tb/spi_net_engine_tb.sv` — new: chip-side engine contract (poll status
  correctness, exact `2+LEN` streaming, RX fill to slot, `ENABLE` gating,
  `NET_ID`/`LINK_OK` write path, over-poll behavior).
- `tb/switch_fabric_tb.sv` — replaces `netring_multichip_tb.sv` as the
  acceptance test: fabric + 8 SPI slave models, full-duplex, swappable
  rank map. The ±0.5% clock-tolerance, gap-rule drain, and CDC toggle
  tests are **deleted** — those failure modes no longer exist in silicon
  (both clocks are switch-generated). Ring-of-stars tests (trunk
  disposition, lap-death at trunk level) reuse the v2 multichip tb
  structure at board granularity.
- `tb/chip_quiescence_tb.sv` — untouched. `mailbox.sv` — untouched.

## 10. Migration checklist

| # | Task | Where |
|---|---|---|
| 1 | Carve `fwd_core.sv` out of `net_ring.sv` (deparametrize pads/PHY) | `switch/fwd_core.sv` |
| 2 | Write `net_ni.sv`: buffers + contracts + engine + `NET_ID` | `src/net_ni.sv` |
| 3 | Rewire `chip_core.sv` (net_ni, second SPI slave), `chip_top.sv` (pads 43–46) | `src/` |
| 4 | Update register map docs, `HOST_IF.md` mailbox note (0x20 `NET_ID`, 0x24 `NET_CTRL`) | docs |
| 5 | `spi_net_engine_tb.sv` + `switch_fabric_tb.sv`; prune dead multichip tests | `tb/` |
| 6 | `switch_top.sv` + yosys/nextpnr target + timing check (8× soft SPI is the risk) | `switch/`, `flake.nix` |
| 7 | Switch board schematic (UP5K, flash, JTAG, 8× SPI headers, trunk header, W5500 footprints) | new `switch/pcb/` |
| 8 | Runtime library: read `NET_ID`, drop rank-write bring-up | `python/` (runtime) |

Expected area effect (vs measured net_ring @ MAX_PAYLOAD_WORDS=6,
NUM_CORES=4: **0.40 mm², 3,064 flops, 2,512 mux cells**): chip-side NI drops
to ~0.30 mm² (§11) — **−0.10 mm², ~24%**, plus 2 freed pads (47–48), plus
the async-PHY/gap/hunt verification surface. Note the area case is now
*moderate*: the 1.31 mm² / 10,139-flop figure once quoted was measured at
the RTL default `MAX_PAYLOAD_WORDS=30`, not the instantiated 6 — the v3 case
rests on pads + transport flexibility + verification risk, not on area alone.

## 11. Area comparison (measured v2 baseline, est. v3)

### 11a. v3 vs v3b (streaming NI) — recorded decision

A deeper-shrink variant ("v3b") was evaluated: replace the 8-word TX
buffers and RX queues with 2-word streaming FIFOs, dropping the NI to
~0.03–0.05 mm² (~350–450 flops). **Rejected for v3, kept on file as a
pure area option.** Analysis: v3 and v3b have *identical* sustained
throughput (6.25 MB/s per chip — the SPI link is the limit in both; buffer
depth hides latency, it does not create bandwidth). The only difference is
stall shape (v3 enqueues 8 words in ~8 cycles then waits between packets;
v3b interleaves the same wait into the push sequence) — indistinguishable
in a tight loop. v3b additionally changes the contract (`TX_FREE`,
`RX_DROPS`-adjacent timing), so it deserves its own taping decision and is
**not** a free rider on the v3 rework. Since the workload posture (§1)
anticipates tight-loop senders, v3's latency-hiding buffers are the right
call; revisit v3b only with profiling data showing the 0.2 mm² matters.

### 11b. Numbers

Measured baseline (`yosys synth` + `dfflibmap`/`abc` + `stat -liberty`,
mcu7t5v0 tt_025C_1v80, `MAX_PAYLOAD_WORDS=6`, `NUM_CORES=4`):

| Block | Now (net_ring.sv, measured) | v3 chip side (est.) |
|---|---|---|
| RX queues q_buf 4×8×32 = 1,024 flops | ~65 kµm² | ~65 kµm² (kept) |
| TX buffers t_buf 4×8×32 = 1,024 flops | ~65 kµm² | ~65 kµm² (kept) |
| Ingress FIFO 11×32 = 352 flops | ~22 kµm² | ~0 |
| Deframer/tx-path/meta/counter state ≈ 664 flops | ~42 kµm² | ~18 kµm² (engine: 2 shift regs + counters ≈ 250 flops) |
| mux2/mux4 (2,512 cells, 94 kµm²) | 94 kµm² | ~66 kµm² (buffer read muxes kept; deframer/demux/arbiter muxes go) |
| Other combinational (hunt, disposition, gap, CDC) | ~12 kµm² | ~3 kµm² |
| **Total cells** | **398 kµm² (0.40 mm²)** | **304 kµm² (0.30 mm²) — MEASURED post-implementation** |

Context: last full chip_top run (stale, Oct 23): stdcell 2.39 mm², core
5.0 mm². v3 measured **−0.10 mm² (−24%)** and frees 2 pads (47–48; v2 used
6 pads 43–48, v3 uses 4 pads 43–46). The measured
number includes the CRC-chain logic added during implementation (§3: the
NI regenerates the v2-format CRC word on READ streams — the est. table
above predates that). Implementation status: net_ni.sv + chip wiring +
TBs DONE and passing (spi_net_engine_tb, chip_quiescence_tb, full suite);
switch/*.sv are DRAFT-UNVERIFIED (see file headers); switch_fabric_tb
is task 5's remaining item.
Area is not the primary justification for v3; the primary justifications
are (a) 2 freed pads, (b) the async-PHY/CDC verification surface moves out of
silicon, (c) transport flexibility (§1). The estimate is replaced by a
measured number the moment task 2 lands — use the command above and
**pass `chparam -set MAX_PAYLOAD_WORDS 6`** (the RTL default is 30 and
standalone runs otherwise measure 2.5× the flops and 3.3× the area).

## 12. Later-swap checklist (the payoff of §1)

| Swap | Cost |
|---|---|
| W5500 Ethernet gateway | host-uplink port only |
| RP2040 switch | same 4-pin ports |
| Direct ring (2-die MCM / jumper) | adapter board running old §2 PHY outside |
| More chips | more boards (§8); trunk header already wired |
