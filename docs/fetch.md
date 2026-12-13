# `fetch.sv` — Skew-1 Instruction Fetch Unit

**Source file:** `src/fetch.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. Purpose

`fetch.sv` bridges the **skew-1 certified-ready** `imem` interface (`icache.sv` + broadcast arbiter) and the core's combinational decode/execute stage (`backend.sv` + `ctlpath.sv`). It achieves **1 instruction per cycle (1 CPI)** during sequential streaming while handling arbitrary stalls, cache misses, and branch redirects with only **5 state registers**.

---

## 2. Schematic

```
                           ┌─────────────────────────────────────────┐
                           │                fetch.sv                 │
  branch_target ──────────►│                                         │
  branch_taken  ──────────►│  ┌─────────────┐                        │
  stall         ──────────►│  │ imem_addr_r ├────────────────────────┼──► imem_addr
                           │  └──────┬──────┘                        │
                           │         │ == want_next ?                │
                           │         ▼                               │
                           │  ┌─────────────┐                        │
                           │  │  aligned_r  │───┐                    │
                           │  └─────────────┘   │ inst_latch_en      │
                           │                    ▼                    │
  imem_ready    ───────────┼─────────────────►[AND]──► en            │
  imem_rdata    ───────────┼─────────────────────────►┌────────┐     │
                           │                          │ inst_r ├─────┼──► inst
                           │   entry_pc ──(rst)──►    │  pc_r  ├─────┼──► pc
                           │                          │ vld_r  ├─────┼──► inst_vld
                           │                          └────────┘     │
                           └─────────────────────────────────────────┘
```

---

## 3. The Skew-1 Contract & Self-Correcting `aligned_r`

### Memory Contract
The instruction memory promises:
- When `imem_ready == 1`, `imem_rdata` is the word for the `imem_addr` driven on the **previous** clock edge.
- Holding `imem_addr` keeps `imem_rdata` and `imem_ready` stable; changing `imem_addr` requires at least 1 cycle before the new word arrives.

### Why `aligned_r` Needs Only One Bit

Let `want` be the PC of the next instruction fetch needs to latch into `inst_r`:
```systemverilog
assign can_accept     = !vld_r || !stall;
assign want           = vld_r ? (pc_r + 32'd4) : pc_r;
assign inst_latch_en  = imem_ready && can_accept && aligned_r && !branch_taken;
assign want_next_nobr = (imem_ready && can_accept && aligned_r) ? (want + 32'd4) : want;
assign aligned_nobr   = (imem_addr_r == want_next_nobr);
assign aligned_br     = (imem_addr_r == branch_target);
assign vld_next       = !branch_taken && (inst_latch_en || (vld_r && stall));
```

Because the skew-1 memory guarantees next cycle's `imem_rdata` equals `mem[imem_addr_r]`, whether the arriving word will match `want` next cycle is simply a comparison of fetch's own registers (precomputed for both non-branch and branch paths so late `branch_taken` hits only a final 2:1 mux):

```systemverilog
always_ff @(posedge clk) begin
  if (!rst_n) begin
    inst_r      <= 32'h0000_0013;   // NOP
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

In parallel with `inst_r`, four `(* keep *)` 5-bit flip-flop banks (`rf_rs1_rep[19:0]`, `rf_rs2_rep[19:0]`) latch `imem_rdata[19:15]` and `imem_rdata[24:20]` on the same `inst_latch_en` (resetting to `5'd0` to match the NOP) so each 8-bit register-file read slice gets a local select driver. `formal/fetch.sby` proves unboundedly that all 4 copies match `inst[19:15]` / `inst[24:20]` on every cycle.

---

## 4. Operating Modes & Timelines

### 4.1 Steady-State 1-CPI Stream

Once warm, `imem_addr_r` leads `want` by 1 word (`pc_r + 8`) while `mem[want]` arrives on `imem_rdata`:

```
Cycle | present (pc_r/vld) | want | imem_addr_r | imem_rdata (arriving) | aligned_r | Action
------+--------------------+------+-------------+-----------------------+-----------+-------------------
  N   | 0x08 / 1           | 0x0C | 0x10        | mem[0x0C]             | 1         | latch 0x0C, bus->0x14
 N+1  | 0x0C / 1           | 0x10 | 0x14        | mem[0x10]             | 1         | latch 0x10, bus->0x18
```

### 4.2 Stall / Miss Rewind (Bus Parking)

```systemverilog
assign rewind = aligned_r && (imem_addr_r != want) &&
                ((vld_r && stall) || !imem_ready);

assign imem_addr_nobr = rewind ? want :
                        (imem_ready && can_accept) ? (imem_addr_r + 32'd4) :
                        imem_addr_r;
```

- When decode stalls (`vld_r && stall`) or the I$ drops `imem_ready` (miss / arbiter switch), `imem_addr_r` is one word ahead of `want`. `rewind` pulls `imem_addr_r` back to `want` so the exact word needed on un-stall sits ready at the SRAM output (**0-cycle wakeup** after multi-cycle stalls, and no speculative misses past `want + 4`).
- Notice `imem_addr_nobr` and `pc_nobr` are marked `(* keep *)` so late-arriving `branch_taken` only passes through a single final 2:1 mux right at the FF D-pins.

### 4.3 Uniform 2-Cycle Branch Redirect

On `branch_taken = 1`:
1. `inst_latch_en` is masked (`&& !branch_taken`), discarding the fall-through word arriving on `imem_rdata`.
2. `vld_r <= 0`, `pc_r <= branch_target`, `imem_addr_r <= branch_target`.
3. `aligned_r <= (imem_addr_r == branch_target)`. Regardless of whether `branch_target` is `pc+4`, `pc+8`, `pc+12`, or far away, `fetch` re-derives cleanly and delivers the target without corrupting instructions or hanging.

---

## 5. Verification

- **`tb/fetch_tb.sv`** drives `fetch` against a strict skew-1 certified-ready memory model (`imem_rdata <= 32'hA000_0000 | imem_addr`) across **13 targeted scenarios**:
  1. Warm 1-CPI sequential stream (`0x00..0x0C`).
  2. Multi-cycle stall on `0x10` (3 cycles) verifying 0-bubble delivery of `0x14` on un-stall, then 1-CPI recovery.
  3. Branch redirect to `0x200`.
  4. `imem_ready = 0` backpressure gap verifying `inst_vld` drains cleanly and resumes without losing `0x20C`.
  5. Exact 1-cycle stall on `0x214`.
  6. Alternating 1-cycle stalls on consecutive instructions (`0x224`, `0x228`, `0x22C`).
  7. `branch_taken` asserted while `stall = 1` (redirect overrides stall).
  8. `branch_taken` asserted during an `imem_ready = 0` miss gap.
  9. Simultaneous `stall = 1` and `imem_ready = 0`.
  10. Back-to-back branches + `stall = 1` asserted during a bubble (`vld_r = 0`, must still latch `0x600`).
  11–13. Short-distance branch regressions: branch to `pc + 4` (beat already on bus), branch skipping 1 word (`pc + 8`, in-flight read), and branch skipping 2 words (`pc + 12`) — specifically catching edge cases that broke earlier `want_q` variants.

---

## 6. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.u_datapath.gen_core[0].u_fetch.*`:

- **Cold boot & 1-CPI streaming (`358.44 – 358.69 µs`):** After the first I$ refill completes, `inst_vld` stays `1` and `pc` advances `0x000 → 0x004 → 0x008 → 0x00C → 0x010` on consecutive 50 ns `clk_cpu` edges with `aligned_r = 1`.
- **2-cycle `JAL` / `JALR` redirect (`358.69 – 360.29 µs`):** At `pc = 0x010` (`jal x4, sub_fn`), watch `branch_taken = 1` redirect `imem_addr` to `0x01C`, drop `aligned_r` and `inst_vld` for the skew-1 bubble, then resume at `0x01C` (`359.34 µs`) and return via `jalr` (`0x020`) to `0x014` (`360.14 µs`).
