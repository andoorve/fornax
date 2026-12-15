# `icache.sv` & `cache_sram_I.sv` — Direct-Mapped Instruction Cache

**Source files:** `src/icache.sv`, `src/cache_sram_I.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. The Big Idea: Implicit Reads + Skew-1 Certification

Instead of an explicit `req_valid` handshake, `icache.sv` reads its SRAM **every single cycle** in `S_STREAM` using whatever address is sitting on `cpu_addr_i`:
- On cycle **T0**, `cpu_addr_i = A` reads row `A[9:2]` of `cache_sram_I` (`256 × 48b`, storing `{tag[15:0], data[31:0]}` together in one row) while `icache` latches `pend0_q <= A` and its read metadata.
- On cycle **T1**, the SRAM outputs `cache_rdata` and `cache_tag_out` for `pend0_q = A`. `icache` certifies the word (`p0_cert`) by checking `pend0_rd_q`, `pend0_valid_q`, `!flush_q`, and `cache_tag_out == pend0_q[tag]`.
- On a hit (`p0_cert == 1`): `cpu_ready_o = 1`, `cpu_dout_o = cache_rdata` (1 word/cycle, zero extra muxes!).
- On a miss (`!p0_cert`): `icache` only starts a 4-word SDRAM refill (`S_MREQ`) if the CPU is **still continuing that address lineage** (`p0_cont`) rather than having just branched away!

---

## 2. Parameters & Port Interface (`icache.sv`)

| Parameter | Default | Production (`datapath.sv`) | Notes |
|---|---|---|---|
| `NUM_SETS` / `LINE_BYTES` | `64` / `16` | `64` / `16` | 64 sets × 4 words/line = 256 SRAM rows (`SET_BITS = 6, OFFSET_BITS = 4`) |
| `ADDR_WIDTH` | `32` | `26` (`CORE_MEM_W`) | Gives `TAG_BITS = 16`, `PACK_BITS = 48` (6 × `256×8` SRAM tiles, `PAD_BITS = 0`) |

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk_cpu` | — | Core clock & synchronous active-low reset |
| `flush`, `cpu_halted_i` | in | 1 each | `clk_cpu` | — | `FENCE.I` invalidation (`icache_flush_any`) and `&cores_halted` (suppresses new misses) |
| `cpu_addr_i`, `cpu_dout_o`, `cpu_ready_o` | in/out/out | 26/32/1 | `clk_cpu` | `0` | Skew-1 certified-ready bus to `datapath` broadcast arbiter |
| `ram_addr_o`, `ram_rdata_i`, `ram_valid_o`, `ram_ready_i` | out/in/out/in | 26/32/1/1 | `clk_cpu` | `0` | 4-beat line-refill port to 5-port SDRAM arbiter (Port 4, Bank 0) |

---

## 3. Block-by-Block Annotated RTL Walkthrough

### 3.1 Single-Row Tag + Data Packing (`src/cache_sram_I.sv`)

```systemverilog
  localparam integer SUM_BITS   = TAG_BITS + DATA_WIDTH;
  localparam integer PACK_BYTES = (SUM_BITS + 7) / 8;
  localparam integer PACK_BITS  = 8 * PACK_BYTES;
  localparam integer PAD_BITS   = PACK_BITS - SUM_BITS;
  ...
  assign sram_din = (PAD_BITS > 0) ? {{PAD_BITS{1'b0}}, sram_tag, wdata} : {sram_tag, wdata};
```
- For `ADDR_WIDTH = 26`, `TAG_BITS = 16` + `DATA_WIDTH = 32` = **`48` bits = 6 byte tiles** (`PAD_BITS = 0`).
- Every row `idx = {set[5:0], word[1:0]}` holds both the 32-bit instruction and its 16-bit tag so one synchronous SRAM read delivers both `rdata` and `tag_o` on the same clock edge. Meanwhile `valid0[63:0]` lives in flip-flops (1 bit per 16B set) so `FENCE.I` can invalidate the entire cache in **1 cycle** (`valid0 <= '0`).

### 3.2 Flush-During-Refill Guard (`fill_aborted_q`)

```systemverilog
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      fill_aborted_q <= 1'b0;
    end else if (flush && (state == S_MREQ)) begin
      fill_aborted_q <= 1'b1;
    end else if ((state != S_MREQ) || (p0_last_beat && ram_ready_i)) begin
      fill_aborted_q <= 1'b0;
    end
  end
```
- **What breaks without `fill_aborted_q`:** Suppose Core 0 writes self-modifying code to SDRAM and executes `FENCE.I` (`flush = 1`) while `icache` is on beat 1 of refilling an old line in `S_MREQ`. `flush` clears `valid0 <= '0` immediately — **but** 3 cycles later, beat 3 of the old refill arrives and would set `valid0[p0_saved_idx] <= 1`, silently certifying stale pre-flush instructions!
- Setting `fill_aborted_q <= 1` lets the refill finish its remaining SDRAM beats cleanly (never violating the SDRAM arbiter handshake) while **blocking** `valid0[p0_saved_idx] <= 1` at beat 3!

### 3.3 Certification, Lineage & Miss Detection (`p0_cert`, `p0_cont`, `p0_miss`)

```systemverilog
  assign p0_cert = pend0_rd_q && pend0_valid_q && !flush_q &&
                   (cache_tag_out == pend0_q[ADDR_WIDTH-1 : OFFSET_BITS+SET_BITS]);
  assign p0_cont = (cpu_addr_i == pend0_q) || (cpu_addr_i == pend0_p4_q);
  assign p0_miss = (state == S_STREAM) && !flush && !cpu_halted_i &&
                   p0_cont && pend0_rd_q && !p0_cert;
```
Walk through **every single term**:
- `pend0_rd_q`: must be `1` (last cycle was a CPU read, not an `S_MREQ` write whose SRAM `Q` output is `XX`!).
- `pend0_valid_q`: the set was valid when the read launched.
- `!flush_q`: `flush` was not asserted on the cycle the read launched.
- `cache_tag_out == pend0_q[tag]`: tag match!
- **`p0_cont = (cpu_addr_i == pend0_q) || (cpu_addr_i == pend0_p4_q)`:** Only trigger a miss if the fetch unit is *still asking for this address stream* (either parked on `pend0_q` or streaming sequentially to `pend0_q + 4`). If a branch or arbiter leader switch just moved `cpu_addr_i` elsewhere, `p0_cont == 0` suppresses a wasted 4-beat SDRAM refill!
- **`!cpu_halted_i`:** Halted cores can never start a new refill (while an already-active `S_MREQ` drains to completion so the chip reaches quiescence).

### 3.4 `valid0` Update & Post-Refill `pend0_valid_q` Bypass

```systemverilog
  always_ff @(posedge clk) begin
    if (!rst_n || flush) begin
      valid0 <= '0;
    end else if (cache_we && p0_last_beat && !fill_aborted_q) begin
      valid0[p0_saved_idx] <= 1'b1;
    end
  end
  ...
  pend0_q       <= cpu_addr_i;
  pend0_p4_q    <= cpu_addr_i + WORD_STEP;
  pend0_rd_q    <= (state != S_MREQ);
  pend0_valid_q <= valid0[cpu_set_idx] ||
                   (cache_we && p0_last_beat && !fill_aborted_q && !flush &&
                    (p0_saved_idx == cpu_set_idx));
  flush_q       <= flush;
```
- **Why `!rst_n || flush` comes first in `valid0`:** Even if `flush` arrives on **exact beat 3** (`cache_we && p0_last_beat`), `if (!rst_n || flush)` takes priority so `valid0` stays `'0`!
- **Why `pend0_valid_q` has the beat-3 bypass term:** Keeps `pend0_valid_q` exact on any edge where `valid0[p0_saved_idx]` is being written to `1` simultaneously with a read to the same set (while `!flush` ensures an exact-beat-3 flush still forces `pend0_valid_q <= 0`).

### 3.5 Refill Address & Output Muxes

```systemverilog
  assign p0_fill_addr = {addr_q[ADDR_WIDTH-1:OFFSET_BITS], fill_cnt, 2'b00};
  assign ram_addr_o   = p0_fill_addr;
  assign ram_valid_o  = (state == S_MREQ);
  assign cache_we     = (state == S_MREQ) && ram_ready_i;
  assign cache_wdata  = ram_rdata_i;
  assign sram_addr    = (state == S_MREQ) ? p0_fill_addr : cpu_addr_i;
  assign cpu_ready_o  = (state == S_STREAM) && p0_cert;
  assign cpu_dout_o   = cache_rdata;
```
- Notice `p0_fill_addr` always starts at `fill_cnt = 0` (`word 0` of the 16B line) and sweeps `0, 1, 2, 3` — even if the miss occurred at word offset `2` (`0x28`), all 4 words (`0x20..0x2C`) are filled into the SRAM rows!

---

## 4. Deep Cycle-by-Cycle Worked Traces

### Trace 1: Cold Miss → 4-Beat Refill → First Certified Hit

```
  Cycle | state  | cpu_addr_i | pend0_q | pend0_rd | pend0_vld | p0_cert | p0_miss | ram_valid / beat | valid0[0] | cpu_ready_o
  ------+--------+------------+---------+----------+-----------+---------+---------+------------------+-----------+------------
   T0   | STREAM |   0x000    |  0x000  |    0     |     0     |    0    |    0    |        0         |     0     |      0
   T1   | STREAM |   0x000    |  0x000  |    1     |     0     |    0    |   1 !   |        0         |     0     |      0
        |        | (p0_cont=1)|         |          |           |         | ->MREQ! | (addr_q<=0x000)  |           |
  T2..4 |  MREQ  |   0x000    |  0x000  |    0     |     0     |    0    |    0    | 1 / beats 0,1,2  |     0     |      0
   T5   |  MREQ  |   0x000    |  0x000  |    0     |     0     |    0    |    0    | 1 / beat 3 (rdy) |  0 -> 1 ! |      0
        | ->STRM |            |         |          |           |         |         | (last beat!)     |           |
   T6   | STREAM |   0x000    |  0x000  |    0     |     1     |    0    |    0    |        0         |     1     |      0
        |        | (SRAM rd!) |         | (T5=wr3) |           | (rd=0)  |         |                  |           |
   T7   | STREAM |   0x000    |  0x000  |    1     |     1     |   1 !   |    0    |        0         |     1     |  1 (HIT!)
```

### Trace 2: Branch Away Suppressing a False Miss (`p0_cont == 0`)
- **T0:** `fetch` drives speculative lead `cpu_addr_i = 0x018` (cold line) while `0x010` resolves as a taken branch to `0x200`. `pend0_q <= 0x018, pend0_p4_q <= 0x01C, pend0_rd_q <= 1, pend0_valid_q <= 0`.
- **T1:** `fetch` redirects `cpu_addr_i` to `0x200`. SRAM fails certification for `0x018` (`p0_cert = 0`), **but** `p0_cont = (0x200 == 0x018) || (0x200 == 0x01C) = 0` → `p0_miss = 0`! No wasted refill is launched.

### Trace 3: Flush on Beat 2 vs Exact Beat 3
- **Beat 2 flush:** `valid0 <= '0`, `fill_aborted_q <= 1`; beat 3 writes SRAM but `!fill_aborted_q` blocks `valid0[p0_saved_idx] <= 1`; `S_STREAM` misses cleanly and fetches new code.
- **Exact beat 3 flush:** `if (!rst_n || flush) valid0 <= '0;` overrides the beat-3 commit branch, and `!flush` in `pend0_valid_q` blocks the bypass — stale data can never be certified.

---

## 5. Verification & Waveform Tour

- **`tb/icache_tb.sv`**: Cold miss, warm hits, mid-line miss (`0x28`), conflict miss (`+0x400`), `flush` invalidation, **flush-during-refill on exact beat `0`, `1`, `2`, and `3`** (`0xBAD0 → 0xC0DE`), and `cpu_halted_i` suppression.
- **`formal/icache.sby`**: Unbounded formal proof of skew-1 certification soundness, flush-during-refill safety, and SDRAM handshake invariants.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.u_datapath.u_icache.*`:
- **Cold 4-word refill (`357.59 – 358.44 µs`):** `ram_valid_o = 1` fills `0x000..0x00C` from Bank 0; `cpu_ready_o` rises on certification.
- **1-CPI broadcast hits (`358.49 – 358.69 µs`):** `cpu_ready_o = 1` every `clk_cpu` cycle, `ram_valid_o = 0`.
- **Staggered `FENCE.I` flushes (`390.94`, `395.69`, `411.44 µs`):** `u_icache.flush` clears `valid0[63:0]` and forces a fresh refill for `halt` (`0x14C`).
