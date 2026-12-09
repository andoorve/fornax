# `icache.sv` & `cache_sram_I.sv` — Direct-Mapped Instruction Cache

**Source files:** `src/icache.sv`, `src/cache_sram_I.sv`
**Clock domain:** `clk` (`clk_cpu`, 1× in `datapath.sv` where `TDM_DUAL = 0`; optional 2× TDM mode when `TDM_DUAL = 1`)

---

## 1. Purpose

- **`icache.sv`**: 1 KB direct-mapped instruction cache (64 sets × 16-byte lines = 4 words/line = 256 SRAM rows) implementing the **skew-1 certified-ready** contract for `fetch.sv` and `datapath.sv`'s broadcast arbiter, with 4-word line refills from SDRAM.
- **`cache_sram_I.sv`**: Packs `{pad, tag, data}` together in a single row of `sram256_sp` so every SRAM read simultaneously yields both the 32-bit instruction word and its tag.

---

## 2. Schematic

```
                          ┌───────────────────────────────────────────────────┐
                          │               icache.sv (TDM_DUAL=0)              │
  cpu_addr_i [25:0] ─────►├──►(state==S_MREQ ? p0_fill_addr : cpu_addr_i)     │
                          │         │                        │                │
                          │         ▼                        ▼                │
                          │  ┌────────────────┐      ┌───────────────┐        │
                          │  │ cache_sram_I   │      │ pend0_q       │        │
                          │  │ 256 x 48b SRAM │      │ pend0_p4_q    │        │
                          │  │ (16b tag + 32b │      │ pend0_rd_q    │        │
                          │  │  data per row) │      │ pend0_valid_q │        │
                          │  └───────┬────────┘      └───────┬───────┘        │
                          │          │                       │                │
                          │   rdata  │  tag_o                │ tag compare    │
                          │     │    └──────────────►[ == ]◄─┘ + valid0[63:0] │
                          │     │                       │                     │
                          │     ▼                       ▼ p0_cert             │
  cpu_dout_o  ◄───────────┼─────┘               ┌───────┴────────┐            │
  cpu_ready_o ◄───────────┼─────────────────────┤ (S_STREAM) &&  │            │
                          │                     │    p0_cert     │            │
                          │                     └───────┬────────┘            │
                          │                             │ !p0_cert & p0_cont  │
                          │                             ▼ (p0_miss)           │
  ram_valid_o / addr ◄────┼────────────────────[ S_STREAM <-> S_MREQ ]        │
  ram_rdata_i / rdy  ────►┼────────────────────  fill_cnt=0..3, fill_aborted  │
                          └───────────────────────────────────────────────────┘
```

---

## 3. Address Breakdown & `cache_sram_I.sv` Packing

In `datapath.sv`, `icache` is instantiated with `NUM_SETS = 64`, `LINE_BYTES = 16`, `ADDR_WIDTH = 26` (`CORE_MEM_W`):

```
cpu_addr_i[25:0]:
  [25:10] : 16-bit TAG       (TAG_BITS = 16)
  [9:4]   :  6-bit SET index (SET_BITS = 6, 64 sets)
  [3:2]   :  2-bit WORD off  (4 words per 16-byte line)
  [1:0]   :  byte offset     (unused, word-aligned)
```

`cache_sram_I.sv` concatenates `{set_idx[5:0], word_off[1:0]}` as an 8-bit `idx` (`256` rows) and packs `{tag[15:0], wdata[31:0]}` into `48` bits (`6` bytes, `PAD_BITS = 0`) stored in `sram256_sp #(.DEPTH(256), .WIDTH(48))` — i.e., **6 × `256×8` GF180 SRAM macros**.

*(When `ADDR_WIDTH = 32` as in `icache_tb.sv`, `TAG_BITS = 22`, `SUM_BITS = 54`, so `cache_sram_I.sv` pads 2 zero bits to `PACK_BITS = 56` = 7 bytes.)*

---

## 4. Skew-1 Certification, Misses & Refill FSM

### 4.1 Implicit Reads & Certification

The SRAM is read **every cycle** in `S_STREAM`. On cycle N, the metadata for the address being read (`cpu0_addr`) is registered into `pend0_*`:

```systemverilog
pend0_q       <= cpu0_addr;
pend0_p4_q    <= cpu0_addr + WORD_STEP;
pend0_rd_q    <= (state != S_MREQ);
pend0_valid_q <= valid0[set_idx] ||
                 (cache_we && p0_last_beat && !fill_aborted_q && !flush &&
                  (p0_saved_idx == set_idx));
flush_q       <= flush;
```

On cycle N+1, `cache_sram_I` outputs `cache_rdata` and `cache_tag_out` for `pend0_q`:

```systemverilog
assign p0_cert     = pend0_rd_q && pend0_valid_q && !flush_q &&
                     (cache_tag_out == pend0_q[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS]);
assign cpu_ready_o = (state == S_STREAM) && p0_cert;
assign cpu_dout_o  = cache_rdata;
```

Notice the bypass term in `pend0_valid_q`: if beat 3 of a refill commits `valid0[p0_saved_idx] <= 1` on the exact edge that `S_MREQ` returns to `S_STREAM`, `pend0_valid_q` already sees the line as valid so the first post-refill read does not spuriously re-miss.

### 4.2 Lineage-Qualified Miss Detection

```systemverilog
assign p0_cont = (cpu0_addr == pend0_q) || (cpu0_addr == pend0_p4_q);
assign p0_miss = (state == S_STREAM) && !flush && !cpu_halted_i &&
                 p0_cont && pend0_rd_q && !p0_cert;
```

Why `p0_cont` matters: if a branch redirect or arbiter leader switch just moved `cpu0_addr` away from `pend0_q`, `p0_cont == 0` suppresses triggering a useless SDRAM refill for the abandoned stream. Similarly, `!cpu_halted_i` guarantees halted cores can never start new refills (while any refill already in `S_MREQ` finishes cleanly).

### 4.3 4-Word Line Refill & Flush-During-Refill Race Fix

When `p0_miss` fires:
1. `state <= S_MREQ`, `addr_q <= pend0_q`, `fill_cnt <= 0`.
2. `ram_valid_o = 1`, driving `p0_fill_addr = {addr_q[...:OFFSET_BITS], fill_cnt, 2'b00}` across beats `0, 1, 2, 3`.
3. Every `ram_ready_i` asserts `cache_we = 1`, writing `{tag, ram_rdata_i}` into the SRAM row and advancing `fill_cnt`.
4. At `p0_last_beat && ram_ready_i`, `valid0[p0_saved_idx] <= 1'b1` (unless aborted) and `state <= S_STREAM`.

**Flush-during-refill guard (`fill_aborted_q`):**
```systemverilog
always_ff @(posedge clk) begin
  if (!rst_n)                                       fill_aborted_q <= 1'b0;
  else if (flush && (state == S_MREQ))              fill_aborted_q <= 1'b1;
  else if ((state != S_MREQ) || (p0_last_beat && ram_ready_i)) fill_aborted_q <= 1'b0;
end
```
If `FENCE.I` asserts `flush` while `S_MREQ` is mid-fill (even on exact beat 3!), `valid0` clears immediately and `fill_aborted_q` blocks the completing refill from marking the stale pre-flush line valid.

---

## 5. Optional Legacy Modes (`HASH_ON`, `TDM_DUAL = 1`)

- **`HASH_ON` (`0` in `datapath.sv`):** Optional XOR tag-folding (`HASH_MODE = 1` slice or `HASH_MODE = 2` folded+rotated) to reduce conflict misses. Forbidden when `TDM_DUAL != 0`.
- **`TDM_DUAL = 1` (`0` in `datapath.sv`):** Time-division-multiplexes a single 2×-clocked SRAM across two independent cores (Port 0 owns sets `0..31`, Port 1 owns sets `32..63`, via `part_addr`/`unpart_addr` with separate `valid0` halves, separate `flush`/`flush1_i`, and complementary `clk_2x` hold registers `p0_dout_q`/`p1_dout_q`). Retained and still tested by `icache_tb.sv`.

---

## 6. Verification

- **`tb/icache_tb.sv`** instantiates **both** a single-port (`TDM_DUAL = 0`) and a dual-port (`TDM_DUAL = 1`) `icache` and checks:
  - **Single-port (`TDM_DUAL = 0`):**
    - Cold miss (exact 4 RAM beats) + warm hits across all 4 words of the line (0 RAM beats).
    - Mid-line cold miss starting at word offset 2 (`0x28`), verifying all 4 words (`0x20..0x2C`) warm up.
    - Conflict miss (`+0x400`, same set / different tag) and `flush` invalidation.
    - **Flush-during-refill (`4b`):** Injects `flush` on exact beat `0`, `1`, `2`, and `3` while backing RAM switches from `0xBAD0_xxxx` to `0xC0DE_xxxx`; verifies `fill_aborted_q` never lets stale `0xBAD0` data be certified and forces a clean 4-beat re-miss.
  - **TDM dual-port (`TDM_DUAL = 1`):** Simultaneous cold misses, concurrent warm hits, non-blocking P0 miss during P1 hits (and vice versa), `ready` stability across peer traffic, isolated `flush0`/`flush1_i`, separate address spaces, and `cpu_halted` suppressing new misses while completing already-accepted refills.
- **`tb/datapath_tb.sv` & `tb/stress_smc_fencei.s`:** Full self-modifying code + staggered `FENCE.I` through the broadcast arbiter.
