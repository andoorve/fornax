# `fetch.sv` — Skew-1 Instruction Fetch Unit

**Source file:** `src/fetch.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. The Big Idea: Why Is Fetch Tricky on a Synchronous SRAM I$?

A synchronous SRAM instruction cache (`icache.sv`) has **1-cycle read latency** (**skew-1**):
- On cycle **T0**, you drive address `A` onto `imem_addr`.
- On cycle **T1**, the cache returns `imem_rdata = mem[A]` with `imem_ready = 1`.

A naive fetch unit that waited until T1 to ask for `A + 4` would stall every other cycle (**0.5 CPI**). To sustain **1 instruction per cycle (1.0 CPI)**, `fetch.sv` leads by **1 word**:
- While Decode/Execute runs instruction `pc_r` (say `0x08`),
- `imem_rdata` is already delivering the **next** instruction `want = pc_r + 4` (`0x0C`),
- and `imem_addr_r` is *simultaneously* asking the I$ for `pc_r + 8` (`0x10`).

The entire design of `fetch.sv` keeps that 1-word lead clean — never dropping, duplicating, or mislabeling an instruction — across stalls, I$ misses, arbiter switches, and branches (including short branches like `pc + 4` and `pc + 8`).

---

## 2. Port Interface

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk_cpu` | — | Core clock & synchronous active-low reset |
| `stall`, `branch_taken`, `branch_target` | in | 1 / 1 / 32 | comb | — | From `datapath` cohort (`fetch_stall`, `fetch_br_taken`, `fetch_br_target`) |
| `imem_addr`, `imem_rdata`, `imem_ready` | out/in/in | 32 / 32 / 1 | `clk_cpu` | `entry_pc` | Skew-1 certified-ready bus to `datapath` broadcast I$ arbiter |
| `inst_vld`, `inst`, `pc` | out | 1 / 32 / 32 | `clk_cpu` | `0 / NOP / entry_pc` | Presented instruction slot (`vld_r`, `inst_r`, `pc_r`) |
| `rf_rs1_rep`, `rf_rs2_rep` | out | 20 each | `clk_cpu` | `20'd0` | 4× `(* keep *)` 5-bit copies of `inst[19:15]` and `inst[24:20]` for `register_file` |
| `entry_pc` | in | 32 | static | — | Reset PC latched from `mailbox` `CMD_RUN` |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/fetch.sv`)

### 3.1 The Present Bank & Stream Bank Registers

```systemverilog
  // --- stream registers ---
  logic [31:0] imem_addr_r;  // Address driven on the imem bus
  logic        aligned_r;    // 1 = the word arriving next cycle is `want`

  // --- present registers (decode-facing) ---
  logic [31:0] inst_r;  // Presented word
  logic [ 4:0] rs1_r0, rs1_r1, rs1_r2, rs1_r3;
  logic [ 4:0] rs2_r0, rs2_r1, rs2_r2, rs2_r3;
  logic [31:0] pc_r;    // Presented PC when vld_r=1; wanted PC when vld_r=0
  logic        vld_r;   // Presented word valid
```
- Notice the **dual meaning of `pc_r`**:
  - When `vld_r == 1`, `pc_r` is the PC of the instruction currently sitting in `inst_r`.
  - When `vld_r == 0` (pipeline bubble after reset, branch, or miss), `pc_r` is the PC of the instruction we are **waiting to fetch**!
- `aligned_r` is the single bit that tells `fetch` whether the word emerging on `imem_rdata` **this** cycle actually belongs to `want` (`1`) or is a stale drain beat from an old address (`0`).

### 3.2 Acceptance, Alignment & Self-Correcting `aligned_r`

```systemverilog
  assign can_accept     = !vld_r || !stall;
  assign want           = vld_r ? (pc_r + 32'd4) : pc_r;
  assign inst_latch_en  = imem_ready && can_accept && aligned_r && !branch_taken;
  assign want_next_nobr = (imem_ready && can_accept && aligned_r) ? (want + 32'd4) : want;
  assign aligned_nobr   = (imem_addr_r == want_next_nobr);
  assign aligned_br     = (imem_addr_r == branch_target);
  assign vld_next       = !branch_taken && (inst_latch_en || (vld_r && stall));
```
Walk through **every line** here:
1. **`can_accept = !vld_r || !stall`:** We can overwrite `inst_r` if the slot is empty (`!vld_r`) OR if decode is consuming the current instruction on this edge (`!stall`).
2. **`want = vld_r ? (pc_r + 4) : pc_r`:** If we already hold instruction `pc_r`, the next instruction we need is `pc_r + 4`; if the slot is empty (`vld_r == 0`), we still need `pc_r` itself.
3. **`inst_latch_en = imem_ready && can_accept && aligned_r && !branch_taken`:**
   - Why `&& aligned_r`? If `aligned_r == 0`, `imem_rdata` belongs to a stale address — latching it would mislabel `inst_r`!
   - Why `&& !branch_taken`? On a taken branch cycle, `imem_rdata` is offering the *fall-through* instruction (`pc_r + 4`). Latching it would execute the wrong instruction after the branch!
4. **`aligned_nobr = (imem_addr_r == want_next_nobr)` and `aligned_br = (imem_addr_r == branch_target)`:**
   - **Why this single comparison is completely self-correcting:** Because the I$ is skew-1, *next* cycle's `imem_rdata` is guaranteed to equal `mem[imem_addr_r]` (the read we are issuing *this* cycle!). Therefore, next cycle's arriving word will match `want_next` if and only if `imem_addr_r == want_next`!
5. **`vld_next = !branch_taken && (inst_latch_en || (vld_r && stall))`:**
   - Next cycle's slot is valid iff we didn't branch AND either we just latched a new word (`inst_latch_en`) OR we are holding an existing stalled word (`vld_r && stall`).

### 3.3 Bus Rewind (Parking) & Precomputed Non-Branch Next State

```systemverilog
  assign rewind = aligned_r && (imem_addr_r != want) &&
                  ((vld_r && stall) || !imem_ready);

  (* keep *) logic [31:0] imem_addr_nobr;
  (* keep *) logic [31:0] pc_nobr;
  assign imem_addr_nobr = rewind ? want :
                          (imem_ready && can_accept) ? (imem_addr_r + 32'd4) :
                          imem_addr_r;
  assign pc_nobr        = (vld_r && !stall) ? (pc_r + 32'd4) : pc_r;
```
Walk through **why every clause of `rewind` and `imem_addr_nobr` matters**:
- **When does `rewind` fire?** Suppose we are streaming at 1 CPI (`imem_addr_r == want + 4`, `aligned_r == 1`), and suddenly either decode stalls (`vld_r && stall`) OR the I$ misses / switches leader (`!imem_ready`). Right now `imem_rdata` holds `mem[want]`, which we **cannot latch** — and next cycle `imem_rdata` will scroll forward to `mem[want + 4]`! Pulling `imem_addr_r <= want` **rewinds** the bus so `mem[want]` comes right back out of SRAM ready for 0-cycle wakeup!
- **Why does `imem_addr_nobr` advance on `(imem_ready && can_accept)` WITHOUT checking `aligned_r`?** Look at Trace 1 (cycle T2) below: after a cold boot or stall, `imem_addr_r` is parked at `want` with `aligned_r == 0` while `mem[want]` is already in flight. Allowing `imem_addr_r` to advance to `want + 4` when `imem_ready && can_accept` is how `fetch` **regains its 1-word stream lead** to hit 1.0 CPI! And once `imem_addr_r` reaches `want + 4`, if we ever stall or miss, `rewind` immediately pulls it back — so `imem_addr_r` can **never** run past `want + 4` (no speculative I$ misses past loops or `HALT`!).
- **Why `(* keep *)` on `imem_addr_nobr` and `pc_nobr`?** `branch_taken` arrives late in the `clk_cpu` cycle (`register_file → alu/br_eq → ctlpath → cohort`). Keeping `branch_taken` completely out of `rewind`, `want + 4`, and `imem_addr_r + 4` ensures `branch_taken` only drives a **single final 2:1 mux** at the FF D-pins!

### 3.4 Sequential Update & Replicated `rs1`/`rs2` Flip-Flops

```systemverilog
  always_ff @(posedge clk) begin
    if (!rst_n) begin
      inst_r      <= 32'h0000_0013;   // NOP (ADDI x0, x0, 0)
      imem_addr_r <= entry_pc;
      pc_r        <= entry_pc;
      vld_r       <= 1'b0;
      aligned_r   <= 1'b1;            // bus parked at want (= entry_pc) from cycle 0
    end else begin
      if (inst_latch_en) inst_r <= imem_rdata;
      imem_addr_r <= branch_taken ? branch_target : imem_addr_nobr;
      pc_r        <= branch_taken ? branch_target : pc_nobr;
      vld_r       <= vld_next;
      aligned_r   <= branch_taken ? aligned_br : aligned_nobr;
    end
  end
```
- Four separate `(* keep *) always_ff` blocks latch `imem_rdata[19:15]` (`rs1_r0..3`) and `imem_rdata[24:20]` (`rs2_r0..3`) on the exact same `inst_latch_en` (resetting to `5'd0` to match the reset NOP). `(* keep *)` prevents Yosys `opt_merge` from collapsing them back into a single high-fanout register driving all 32 bits of `register_file`.

---

## 4. Five Deep Cycle-by-Cycle Worked Traces

### Trace 1: Cold Boot (How `fetch` Gains Its 1-Word Lead to Reach 1.0 CPI)

Out of reset (`entry_pc = 0x000`): `vld_r = 0, pc_r = 0x000, imem_addr_r = 0x000, aligned_r = 1`.
Suppose the I$ takes 1 cycle to warm up (`imem_ready = 0` at T0, then `1` from T1 onward):

```
  Cycle | vld_r | pc_r  | want  | imem_addr_r | imem_rdata (rdy) | aligned_r | inst_latch_en | Next State
  ------+-------+-------+-------+-------------+------------------+-----------+---------------+----------------------------------
   T0   |   0   | 0x000 | 0x000 |    0x000    |    — (rdy=0)     |     1     |       0       | rewind=0 (addr==want); hold bus=0x000,
        |       |       |       |             |                  |           |               | aligned_nobr = (0x000==0x000) = 1
   T1   |   0   | 0x000 | 0x000 |    0x000    | mem[0x000](rdy=1)|     1     |       1 !     | LATCH 0x000! vld->1, pc->0x000,
        |       |       |       |             |                  |           |               | bus->0x004, aligned_nobr=(0x000==0x004)=0
   T2   |   1   | 0x000 | 0x004 |    0x004    | mem[0x000](rdy=1)|     0     |       0       | 0x000 retires! vld->0, pc->0x004,
        |       |       |       |             | (ignored: aln=0) |           |               | bus->0x008 (rdy&can_acc!), aligned=(0x004==0x004)=1
   T3   |   0   | 0x004 | 0x004 |    0x008    | mem[0x004](rdy=1)|     1     |       1 !     | LATCH 0x004! vld->1, pc->0x004,
        |       |       |       |             |                  |           |               | bus->0x00C, aligned=(0x008==0x008)=1
   T4   |   1   | 0x004 | 0x008 |    0x00C    | mem[0x008](rdy=1)|     1     |       1 !     | LATCH 0x008! vld->1, pc->0x008, bus->0x010 (1 CPI!)
   T5   |   1   | 0x008 | 0x00C |    0x010    | mem[0x00C](rdy=1)|     1     |       1 !     | LATCH 0x00C! vld->1, pc->0x00C, bus->0x014 (1 CPI!)
```

### Trace 2: Multi-Cycle Stall (`stall = 1` for 2 Cycles) → Zero-Bubble Wakeup via `rewind`

```
  Cycle | vld_r | pc_r | want | stall | imem_addr_r | imem_rdata (rdy) | aligned_r | What Happens
  ------+-------+------+------+-------+-------------+------------------+-----------+------------------------------------------
   T0   |   1   | 0x10 | 0x14 |   1   |    0x18     | mem[0x14] (1)    |     1     | can_accept=0; rewind=1 (addr 0x18 != 0x14)!
        |       |      |      |       |             | (can't latch yet)|           | bus -> 0x14; want_next=0x14; aligned -> 0 (0x18!=0x14)
   T1   |   1   | 0x10 | 0x14 |   1   |    0x14     | mem[0x18] (1)    |     0     | rewind=0 (addr==want); hold bus=0x14;
        |       |      |      |       |             | (ignored: aln=0) |           | aligned -> 1 (0x14 == 0x14)!
   T2   |   1   | 0x10 | 0x14 |   0   |    0x14     | mem[0x14] (1)    |     1     | 0x10 retires AND LATCHES 0x14 on SAME edge!
        |       |      |      |       |             |                  |           | (0-bubble wakeup!) bus -> 0x18, aligned -> 0 (0x14!=0x18)
   T3   |   1   | 0x14 | 0x18 |   0   |    0x18     | mem[0x14] (1)    |     0     | 0x14 retires (vld->0, pc->0x18), bus->0x1C, aligned->1
   T4   |   0   | 0x18 | 0x18 |   0   |    0x1C     | mem[0x18] (1)    |     1     | LATCH 0x18! 1 CPI fully restored!
```

### Trace 3: Exact 1-Cycle Stall (`stall = 1` on T0 Only, e.g., 2-Cycle `FADD.S`)

```
  Cycle | vld_r | pc_r | want | stall | imem_addr_r | imem_rdata (rdy) | aligned_r | What Happens
  ------+-------+------+------+-------+-------------+------------------+-----------+------------------------------------------
   T0   |   1   | 0x10 | 0x14 |   1   |    0x18     | mem[0x14] (1)    |     1     | rewind=1 -> bus -> 0x14, aligned -> 0
   T1   |   1   | 0x10 | 0x14 |   0   |    0x14     | mem[0x18] (1)    |     0     | aligned=0 so NO latch! 0x10 retires -> vld->0,
        |       |      |      |       |             | (ignored!)       |           | pc->0x14, bus->0x18 (rdy&can_acc!), aligned->1 (0x14==0x14)
   T2   |   0   | 0x14 | 0x14 |   0   |    0x18     | mem[0x14] (1)    |     1     | LATCH 0x14! vld->1, pc->0x14, bus->0x1C, aligned->1 (1 CPI!)
```

### Trace 4: Far Branch Redirect (`0x10` Branches to `0x200`)

```
  Cycle | vld_r | pc_r  | br_taken | target | imem_addr_r | imem_rdata   | aligned_r | What Happens
  ------+-------+-------+----------+--------+-------------+--------------+-----------+---------------------------------------
   T0   |   1   | 0x010 |    1     | 0x200  |    0x018    | mem[0x14](1) |     1     | !branch_taken blocks latch! vld->0,
        |       |       |          |        |             | (discarded!) |           | pc->0x200, bus->0x200, aligned_br=(0x18==0x200)=0
   T1   |   0   | 0x200 |    0     |   —    |    0x200    | mem[0x18](1) |     0     | aligned=0 ignores drain beat; bus->0x204,
        |       |       |          |        |             | (ignored!)   |           | aligned_nobr=(0x200==0x200)=1
   T2   |   0   | 0x200 |    0     |   —    |    0x204    | mem[0x200](1)|     1     | LATCH mem[0x200]! vld->1, pc->0x200, bus->0x208
```

### Trace 5: Short-Distance Branch Corner Cases (`pc + 4` and `pc + 8`)
- **Branch at `0x10` to `0x14` (`pc + 4`, e.g., `FENCE.I`):** At T0, `imem_addr_r = 0x18 != 0x14`, so `aligned_br = 0`. `mem[0x14]` arriving on T0 is discarded (`!branch_taken`), `imem_addr_r` reloads `0x14`, and `0x14` is cleanly refetched from scratch (essential for `FENCE.I` so post-flush code is fetched!).
- **Branch at `0x10` to `0x18` (`pc + 8`, skipping 1 word):** At T0, `imem_addr_r` is **already `0x18 == branch_target`**, so `aligned_br = 1`! On T1, `mem[0x18]` is already arriving on `imem_rdata` with `aligned_r = 1` and latches immediately (1-cycle redirect, zero corruption!).

---

## 5. Verification & Waveform Tour

- **`tb/fetch_tb.sv`**: 13 directed scenarios against a strict skew-1 memory model (`0xA000_0000 | addr`), covering all 5 traces above plus alternating stalls, `imem_ready=0` gaps, `branch_taken` during stall/miss/bubble, and `pc+4`/`pc+8`/`pc+12` short branches.
- **`formal/fetch.sby`**: Unbounded proof of exact PC-to-instruction labeling (`inst_vld => inst == mem[pc]`), bit-exact `rf_rs1_rep`/`rf_rs2_rep` equality across all 4 slices, and bounded lead (`imem_addr_r == want || imem_addr_r == want + 4`).

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.u_datapath.gen_core[0].u_fetch.*`:
- **Cold boot & 1-CPI streaming (`358.44 – 358.69 µs`):** `inst_vld = 1`, `aligned_r = 1`, `pc` advances `0x000 → 0x004 → 0x008 → 0x00C → 0x010` on consecutive 50 ns `clk_cpu` edges.
- **2-cycle `JAL` / `JALR` redirect (`358.69 – 360.29 µs`):** `jal x4, sub_fn` (`0x010`) redirects to `0x01C` (`359.34 µs`), then `jalr` (`0x020`) returns to `0x014` (`360.14 µs`).
