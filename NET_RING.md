# Chip-to-Chip Ring Network Specification — v2

v2 changes from v1: 16-bit chip IDs (2-word header, `DST_CHIP`/`SRC_CHIP`,
`0xFFFF` = broadcast), parametrized packet size (`MAX_PAYLOAD_WORDS`, RTL
parameter, wire cap 1023, default 30; `LEN` widened to 10 bits), `ENABLE`
moved from `NET_CFG` to `NET_CTRL` (0x18). Wire format is not backward
compatible with v1.

Unidirectional store-and-forward ring over free bidir pads 43–48, for
core-to-core communication across chips. Any number of chips (≤ 65535); every
chip has the identical bondout (requires the 52-bidir pad slot, same as the
SPI mailbox — `SPI_EN`).

The host is **not** part of this plane except at bring-up, when it writes
each chip's `NET_CFG` (rank, ring size, enable) over SPI (§4). Only cores
send and receive (§6). The host still programs each chip independently over
its own SPI mailbox (`HOST_IF.md`).

## 1. Pin assignment

TX pads drive (oe=1), RX pads listen (oe=0). Board wiring: chip *i* TX →
chip *i+1* RX (ring closes on chip *N−1* → 0).

| Signal | Pad | Direction | Notes |
|---|---|---|---|
| `net_tx_strb` | bidir 48 | output | forwarded clock (`~clk`), receiver samples on rising edge |
| `net_tx_data[1:0]` | bidir 47:46 | output | 2-bit symbol, MSB pair first |
| `net_rx_strb` | bidir 45 | input | predecessor's `net_tx_strb` |
| `net_rx_data[1:0]` | bidir 44:43 | input | predecessor's `net_tx_data` |

Pad 49 is spare (input, pull-up) — host IRQ candidate.

## 2. Link PHY

- **Clocking:** every chip has its own oscillator. Same nominal frequency
  (50 MHz); any two chips within ±0.5% (ordinary crystal oscillators are
  ±100 ppm). The gap rule below absorbs the rate mismatch.
- **TX:** runs in the `clk` domain (same domain as `sdram_ctrl`). Data
  launches on `clk` rising; `net_tx_strb = ~clk`, so the receiver's sampling
  edge sits mid-eye. One 2-bit symbol per `clk` → **100 Mb/s = 12.5 MB/s**
  per link, **16 `clk` per 32-bit word**. The strobe runs whenever the chip
  is out of reset.
- **RX:** a deframer (§3) in the `net_rx_strb` domain shifts symbols into
  32-bit words. Each complete word (+ SOP flag) is latched into a holding
  register and handed to `clk` with a toggle handshake (one word per 16
  strobe cycles; a 2-flop synchronizer captures it within ~3 `clk`). This is
  the only CDC block; no async FIFO.
- **Inter-packet gap:** TX emits ≥ 16 idle symbols after each packet,
  shrinking to 8 when another complete packet is already waiting to be
  forwarded, with the width latched at the instant the packet finishes
  transmitting (a lazily-emitted gap would stop draining entirely). A
  backlogged hop thus drains ≥ 1.4% faster than any upstream hop can fill it
  (max packet 33 words = 528 symbols: 544/536), which covers the ±0.5%
  clock tolerance with 3× margin.
- **Reset:** the network sits on chip reset, **not** the core-domain reset —
  `HALT` on one chip must not break the ring.
- **Line coding:** none. Idle is symbol `00`. Packets are delimited by
  idle gaps and counted by `LEN` (§3); no 8b/10b, no comma symbols.

## 3. Framing

Word-at-a-time, 16 symbols per word, bit pairs `{d[31:30]}..{d[1:0]}`.
Store-and-forward: a hop receives and CRC-checks the entire packet before
forwarding or delivering it.

| Word | Field | Notes |
|---|---|---|
| 0 | `{MAGIC[1:0], DST_CHIP[15:0], DST_CORE_MASK[3:0], LEN[9:0]}` | `MAGIC=2'b10`; chips 0..65534, `DST_CHIP=0xFFFF` = broadcast; mask bit *c* = deliver to core *c* |
| 1 | `{SRC_CHIP[15:0], SRC_CORE[1:0], RSVD[13:0]}` | `RSVD` must be 0 |
| 2..LEN+2 | payload | `LEN` = 0..`MAX_PAYLOAD_WORDS` |
| last | `{CRC16[15:0], 16'h0}` | CRC-16/CCITT over words 0..LEN+1 |

`MAX_PAYLOAD_WORDS` is an RTL parameter (wire cap 1023 since `LEN` is 10
bits; default 30). All buffers scale with it. Packets are
3..(3+`MAX_PAYLOAD_WORDS`) words. TX hardware fills `MAGIC`, `SRC_CHIP` (=
`RANK`), `SRC_CORE` (writing core), `LEN` (payload words pushed), `RSVD`;
software supplies only `DST_CHIP` and `DST_CORE_MASK`. TX generates the CRC
for every packet, forwarded ones included (one TX path). The NI overwrites
whatever the core pushed in `SRC_CHIP`/`SRC_CORE`/`MAGIC` — software never
needs to know `RANK` to send.

**Delimiting.** The first symbol of every packet is non-zero (`MAGIC` =
`10`), so the deframer starts a packet on the first non-zero symbol after
idle, then counts `16 × (LEN + 3)` symbols. Header check on words 0–1:
`MAGIC == 2'b10`, `LEN ≤ MAX_PAYLOAD_WORDS`, `RSVD == 0`. On header-check
or CRC failure the
receiver enters **hunt**: wait for 8 consecutive `00` symbols (≤ the
minimum gap), then resume. Payload zeros can cause false starts during
hunt; they fail the header check or CRC and hunt repeats, so the deframer
re-locks within a packet or two.

**Disposition** of a CRC-good packet at chip `RANK` (first match wins):

0. `ENABLE=0` → discard (a disabled chip never forwards, §4).
1. `DST_CHIP == RANK` → deliver, consume.
2. `SRC_CHIP == RANK` → consume (packet completed its lap). If it was a
   unicast, count `UNDELIV` (no such chip).
3. `DST_CHIP == 0xFFFF` → deliver **and** forward.
4. Otherwise → forward.

Every packet dies after at most one lap; no TTL. A send to the own chip goes once around the ring and is
delivered by rule 1. Delivery copies the packet to the RX queue of every core
whose `DST_CORE_MASK` bit is set (`4'b0000` = no core delivery, e.g. ring
ping). SRC/DST never change in flight.

**Drops:** CRC/header error (count `CRC_ERRS`, hunt); full per-core RX
queue (that core's copy only, count `RX_DROPS`); returned unicast
(`UNDELIV`). Nothing else drops.

## 4. Bring-up (host writes ranks)

Every chip comes out of reset with `ENABLE=0`: TX holds idle `00`, and
everything received is discarded. A partially configured ring therefore
cannot emit garbage.

1. Host selects each chip in turn and writes `NET_CFG = {N=n, RANK=r}`
   (with `NET_CTRL.ENABLE=0`) and then `NET_CTRL.ENABLE=1` over SPI,
   `r = 0..n−1` in physical ring order (the host knows
   the wiring). This is the host's only network action. Routing needs
   ranks only to be **unique**; ring order matters only for the
   collectives' neighbor assumption (§7). A mis-ordered ring still
   delivers correctly, with more hops.
2. Ring ping (runtime init, software): core 0 on rank 0 sends a header with
   `DST_CHIP=0xFFFF, DST_CORE_MASK=0`. Every chip that receives a CRC-good
   packet sets `RING_OK`; rank 0's `RING_OK` proves the ring is closed.
   Each chip's runtime checks its own `RING_OK`.

Disabling any one chip flushes the ring (all in-flight packets die there).
To re-rank: disable, write the new `RANK`/`N`, re-enable. Never change a
rank while its packets are in flight — a packet whose `SRC_CHIP` no longer
exists circles until some chip is disabled. A chip that resets comes back
disabled, which breaks the ring until the host reconfigures it.

## 5. Reliability / flow control

- No link-level ACK or backpressure (a unidirectional ring has no return
  path). With no waiting on downstream, deadlock is impossible.
- **Transit priority:** a chip sends a locally originated packet only when
  the ingress buffer holds no packet to forward and no packet is arriving.
  During one local send (≤ 33 words) upstream can deliver at most one max
  packet, so the ingress buffer is one max packet plus slack (35 words), and
  the gap rule (§2) drains the backlog. Cost: under saturated upstream
  traffic, local injection can starve.
- End-to-end reliability is software (runtime library convention, not
  hardware): payload word 0 = `{TYPE[3:0], SEQ[7:0], …}` with `TYPE`
  `0=DATA`, `1=NACK`, `2=ACK`. The sender numbers packets per
  (destination, source-core) flow, starting at SEQ 0, arithmetic mod 256
  (dedupe/ACK window < 256 outstanding). The receiver tracks the expected
  SEQ per flow, keyed by the `SRC_CHIP`/`SRC_CORE` header fields: an initial
  SEQ > 0 means head packets dropped (NACK 0..k−1), an interior gap means
  dropped packets (NACK the missing SEQs). The sender retains a per-flow
  retransmit buffer until ACK and retransmits on NACK or ACK-timeout;
  duplicates (retransmit after lost ACK) are discarded by SEQ dedupe.
  A flow whose *every* packet drops is invisible to the receiver — no flow
  exists, no gap exists — so NACK alone cannot detect it; that case is the
  sender's ACK timeout, and is also why a NACK that itself drops self-heals
  (sender just retransmits). Broadcast carries no per-chip ACK (a herd back
  through the forwarders): the sender re-injects on watchdog timeout, and
  receivers dedupe by SEQ, since a re-injected broadcast re-delivers to
  chips that already applied it (same requirement for Scan's hop-wise
  delivery).
- CRC-16 catches bit errors; corrupted packets die at the first hop and
  bump `CRC_ERRS`.

## 6. Network interface (core registers)

Buffers (all sized by `MAX_PAYLOAD_WORDS`, shown at the default of 30): four
**per-core TX buffers, 32 words each** (2-word header + 30 payload; CRC is
generated on the fly); a **35-word ingress buffer**; four **per-core RX
queues, one 32-word packet each** (2-word header + payload, CRC stripped).
TX and RX are exact mirrors: each core owns its TX buffer and its RX queue,
touched by no other core — no claim protocol, no command register, no
cross-core races. The NI arbitrates between queued TX buffers (round-robin,
under transit priority, §5) at serialization time. Total ≈ 291 words
(≈ 9.3k flops) — map to SRAM macros if area demands (RTL
decision). SPMD still stages bulk through shared SDRAM; the ring serves
control messages and small payloads.

**Symmetric contracts.** Length is always known up front (store-and-forward
on RX; the header's `LEN` on TX), so the NI counts accesses instead of
keeping protocol state:

- **TX:** push header word 0 first (the NI latches `LEN` from it), then
  words 1..`LEN`+1 — exactly `2 + LEN` pushes. The NI counts pushes; when
  the count completes, the buffer auto-queues for the arbiter. Re-pushing
  word 0 restarts the count (cheap discard of a half-composed packet).
  Pushes beyond `2 + LEN` are ignored. `TX_FREE` (per core) is 1 only while
  the buffer is neither queued nor being serialized; it clears at the first
  push of word 0 and returns ≈ `3 + LEN` words at link rate after queuing
  (`2 + LEN` pushed + the CRC word the NI appends on the wire).
- **RX:** with `RX_AVAIL` set, read header words 0–1, then `LEN` payload
  words — exactly `2 + LEN` reads, counted by the NI. On completion the
  slot frees (`RX_AVAIL` clears). A core that stops mid-pop leaves the slot
  occupied (next packet → `RX_DROPS`); a software bug that over-reads eats
  the next packet's header. Interrupts mid-pop are safe — the read counter
  is per-core state.

After all cores halt and their requests drain, completion cleanup discards
unread RX and incomplete TX. Queued and active local packets must finish before
`STATUS.DONE`; forwarding continues, but local deliveries are discarded until
the next `RUN`. Packets already in flight can arrive after `RUN`; see
`HOST_IF.md` §5.

Registers live in the core MMIO map: an **uncached, fixed-latency window in
the LSU address decode** (ordinary `LW`/`SW`; no custom opcodes), with a
**dedicated port to the NI — not through the SDRAM controller** — so NI
state machines (the RX read-counter) never sit behind the SDRAM TDM arbiter.
The decode ORs the issuing core's ID into the NI port, which is what makes
the per-core `NET_TX_DATA`/`NET_RX_DATA` aliases work. Exact base/offsets
from the NI base below; the window carve-out itself = RTL task. The host
reaches `NET_CFG` only, as mailbox
register 0x20 and `NET_CTRL` as mailbox register 0x24 (`HOST_IF.md` §3,
space extended); it has no access to the
others. Cores push/pop words directly — the link needs one word per 16
`clk`. No DMA engine yet (§8).

| Offset | Name | R/W | Description |
|---|---|---|---|
| 0x00 | `NET_CFG` | host R/W, cores R | bits[15:0] `RANK` (0xFFFF invalid, write ignored), [31:16] `N`. Writable only while `ENABLE=0`. |
| 0x04 | `NET_STATUS` | R | bit0 `RX_AVAIL`, bit1 `TX_FREE`, bit2 `RING_OK`, [15:8] `RX_DROPS`, [23:16] `CRC_ERRS`, [31:24] `UNDELIV`. `RX_AVAIL`/`TX_FREE`/`RX_DROPS` are the calling core's buffer/queue. Counters saturate; `NET_CTRL.ENABLE` 0→1 clears counters and `RING_OK`. |
| 0x08 | `NET_TX_DATA` | W | per-core alias: pushes land in the calling core's TX buffer per the TX contract above |
| 0x0C | `NET_RX_DATA` | R | per-core alias: pops from the calling core's RX queue per the RX contract above; valid iff `RX_AVAIL` |
| 0x10 | — | — | reserved |
| 0x14 | — | — | reserved |
| 0x18 | `NET_CTRL` | host R/W, cores R | bit0 `ENABLE` (0 = TX holds idle `00`, all received packets discarded; 1 = on the ring). Writes while a packet is in flight are forbidden (§4). |

## 7. Collective algorithms (runtime library)

All MPI-class collectives are software algorithms over `p2p_send`/`p2p_recv`
plus broadcast. n = `N` chips (from `NET_CFG`), S bytes per chip, link
12.5 MB/s:

| Collective | Algorithm | Link traffic | Notes |
|---|---|---|---|
| Barrier | token lap + RELEASE bcast | ~0 | ≈ 2n min-packet hops ≈ 21 µs @ n=8, plus per-hop software; watchdog-guarded |
| Bcast | root injects, DST=0xFFFF | S | one pipelined lap |
| Gather(v) | chunks DST=root, serialized arrival | S | v-variants free (LEN per packet) |
| Scatter(v) | root injects chunk i, DST=i | S | |
| All-gather(v) | each chip broadcasts its S/n chunk | (n−1)/n·S | |
| Reduce | slices accumulate hop-by-hop toward root | S | scalar = token+add |
| Reduce-scatter | rotate slices with hop-wise accumulation | (n−1)/n·S | the workhorse |
| Allreduce | reduce-scatter + all-gather | 2(n−1)/n·S | scalars: reduce+bcast (same latency, simpler) |
| Scan/Exscan | prefix token: deliver, then add, then forward | S | Exscan = deliver-before-add |
| All-to-all | ring-ordered pairwise injection | ≈ (n−1)/2·S per link | the one loser on a unidirectional ring: n=8 → 3.5× bcast; needs 2nd ring or bidir links if it profiles |

Delegate core 0 runs the ring protocol; local distribution via shared SDRAM
+ chip-local `collective.sv`. Vector data stages through SDRAM. Failure
semantics: collectives are watchdog/timeout-guarded (barrier model); P2P is
NACK-guarded. Every packet, broadcast included, terminates after at most
one lap (§3). Rank `r`'s downstream neighbor is `r+1 mod N` (host assigns
ranks in ring order, §4).

- Per-hop latency ≈ packet length × 16 `clk` (store-and-forward) + gap +
  CDC. Back-to-back packets pipeline at link rate (no throughput loss); a
  single packet still costs n × per-hop serialization across its lap, since
  every hop re-buffers it. Min packet (3 words) ≈ 1.3 µs/hop.
- Ring-wide broadcast: one pass, fully pipelined — every link carries S
  once; all n chips hold the data after n−1 hops.
- Chip-local collective unit (`collective.sv`) unchanged. HW collective
  packets (e.g. NI-side barrier counter) would claim header `RSVD` bits —
  add only if software barriers profile hot.

## 8. Limits and upgrade paths

- Max 65535 chips (ranks 0..65534; `DST_CHIP=0xFFFF` = broadcast).
- Future: DDR on `net_tx_strb` (2 symbols per edge) → 25 MB/s; DMA send/recv
  engine (buffer pointers, core IRQ) once profiling shows stolen core
  cycles; pad 49 as host IRQ.
- Not in scope: host send/receive on the ring, coherence, remote memory (RDMA),
  wormhole routing, credit flow control, HW collectives (until software
  versions profile hot).

## 9. Verification (acceptance)

- **Unit** (`tb/net_ring_tb.sv`, per repo convention): framing and
  delimiting (hunt/re-lock after CRC error, false starts on payload zeros),
  header check, all four disposition rules incl. lap-death and `UNDELIV`,
  the TX/RX access contracts (word-0 latch, count completion, over-
  push/over-read, `TX_FREE`/`RX_AVAIL` transitions), the full disposition
  chain incl. lap-death and `UNDELIV`, and CRC error injection.
- **Multi-chip** (`tb/netring_multichip_tb.sv`) — the plan's acceptance test:
  3–4 × `chip_top` wired in a ring, each with an independent clock detuned
  within ±0.5%, and the following proven in simulation, since none of them
  can be verified by review:
  gap-rule drain (backlog drains at 544/536 under maximum clock offset —
  run long enough to cover the drift integral), the `rx_strb` CDC toggle
  handoff, bring-up ordering (§4: partial configuration emits only idle),
  ring ping → `RING_OK`, broadcast delivery, and end-to-end NACK/ACK repair
  across a dropped packet.
