# FP Extension Plan — Per-Core (Zfinx) + Collective FP

**STATUS: IMPLEMENTED** — steps 1–8 done (per-core fpu.sv + collective FP +
assembler + tbs + ISA.md). All 12 testbenches pass; `tb/fp_demo.s` system test
verified on the 4-core SDRAM testbench (x14 = 14.0f, x15 = 56.0f identical on
all cores). Encoding detail that differs from the original plan text below:
`fpu_op = {funct7[6:0], funct3, rs2[0]}` (11 bits) with `rs2[0]` masked to 0
except on fcvt (it carries the W/WU selector there; on other ops it is the
register number's LSB). NaN results are always the positive canonical
`0x7FC00000`. `coll.fmax/fmin` use a sign-magnitude key transform (signed-int
pattern order is wrong for negative floats); `coll.fadd` runs 3 sequential
adds through one shared fpu instance (~8 cycles).

Adds binary32 (`.s`) floating point to the 4-core RV32I cluster: per-core FP via
**Zfinx** (FP ops on integer registers `x0–x31`, no separate FP regfile) and FP
collective reductions (`coll.fadd`, `coll.fmax`, `coll.fmin`) on the Fast
Collective Interconnect.

Scope decisions (fixed):
- **Zfinx**, not standard F: no f0–f31 regfile, no fcsr, no NaN-boxing. Integer
  registers carry bit patterns directly (32-bit float = 32-bit int).
- **Round-to-nearest-even only**, no `frm`, no `fflags`.
- **Flush-to-zero** (FTZ) on input and output: subnormal inputs flush to ±0,
  subnormal results flush to ±0. One AND gate on `exp == 0`, skips all
  subnormal corners.
- **Canonical NaN** `0x7FC00000` for all NaN results/propagation. No payload
  preservation, no signaling NaN traps.
- `fdiv.s` / `fsqrt.s` / `fmadd`: **not in this plan** (softfloat in software if
  ever needed).

Sources of truth after merge: this doc (semantics/cycle counts),
`src/core_defines.svh` (encodings), `src/fpu.sv` (per-core unit),
`src/collective.sv` (collective FP), `scripts/asm.py` (syntax), `ISA.md` (ref).

---

## 1. Per-core FP (Zfinx, opcode `0x53`)

### 1.1 Semantics

- All ops take/produce 32-bit IEEE-754 binary32 patterns in `x` regs.
- Rounding: RNE only. Overflow → ±inf, underflow → FTZ to ±0.
- Invalid ops (`x/0` finite → NaN, `0/0`, `inf-inf`, NaN operand): result is
  canonical NaN. Divide-by-etc not applicable in phase A.
- `x0` is hardwired zero — as an FP bit pattern that's `+0.0`. Writing FP
  results to `x0` is silently discarded (same as integer ops).
- No FP flags raised or recorded anywhere.

### 1.2 Encoding + cycle counts

Standard F-extension encodings, operands in integer regs (Zfinx). All R-type
form: `funct7 | rs2 | rs1 | rm/funct3 | rd | 0x53`.

| funct7 | funct3 | Mnemonic | Semantics | Cycles |
|---|---|---|---|---|
| 0x00 | 000 | `fadd.s rd, rs1, rs2` | `rd = rs1 + rs2` (FP) | 2 |
| 0x04 | 000 | `fsub.s rd, rs1, rs2` | `rd = rs1 - rs2` | 2 |
| 0x08 | 000 | `fmul.s rd, rs1, rs2` | `rd = rs1 * rs2` | 3 |
| 0x10 | 000 | `fsgnj.s rd, rs1, rs2` | sign(rs2) → sign(rs1) | 1 |
| 0x10 | 001 | `fsgnjn.s rd, rs1, rs2` | ~sign(rs2) → sign(rs1) | 1 |
| 0x10 | 010 | `fsgnjx.s rd, rs1, rs2` | sign xor → rd = abs or -abs(rs1) | 1 |
| 0x14 | 000 | `fmin.s rd, rs1, rs2` | FP min; one NaN → other operand; both NaN → canonical | 1 |
| 0x14 | 001 | `fmax.s rd, rs1, rs2` | FP max, same NaN rule | 1 |
| 0x50 | 000 | `fle.s rd, rs1, rs2` | `rd = (rs1 <= rs2)`; NaN → 0 | 1 |
| 0x50 | 001 | `flt.s rd, rs1, rs2` | `rd = (rs1 < rs2)`; NaN → 0 | 1 |
| 0x50 | 010 | `feq.s rd, rs1, rs2` | `rd = (rs1 == rs2)`; NaN → 0 | 1 |
| 0x60 | rs2=0 | `fcvt.w.s rd, rs1` | float→int32, RNE, saturate to 2^31-1 / -2^31 on overflow, NaN → 0 | 2 |
| 0x60 | rs2=1 | `fcvt.wu.s rd, rs1` | float→uint32, RNE, saturate, NaN → 0 | 2 |
| 0x68 | rs2=0 | `fcvt.s.w rd, rs1` | int32→float, RNE | 2 |
| 0x68 | rs2=1 | `fcvt.s.wu rd, rs1` | uint32→float, RNE | 2 |

Unused `rs2` fields in `fcvt`/compare rows: assembler forces 0/1 as shown;
decoder ignores them except where listed. Any `funct7`/`funct3` combination not
in the table: decode as no-writeback no-op (`reg_wen = 0`) — matches the
current `default:` fallback philosophy in `decode.sv`.

`fmul` = 3 cycles: cyc1 24×24 mantissa multiply, cyc2 normalize (LZC + shift),
cyc3 round + pack. `fadd/fsub` = 2: cyc1 align (27-bit shift) + add/sub, cyc2
normalize + round. `fcvt` = 2 (shared normalize path).

### 1.3 Microarchitecture: `src/fpu.sv`

Single shared FSM per core, `valid/ready` handshake, mirrors LSU/collective
integration:

```
inputs : op (funct7+funct3), a, b (32-bit patterns), start
outputs: result (32-bit), done (1-cycle pulse), busy
```

- **State 0 (idle)**: single-cycle ops (sign splice, min/max, compares)
  complete combinationally in the issue cycle — `done` asserted immediately.
  Multi-cycle ops advance to their FSM.
- **Shared datapath blocks** (used by fadd/fmul/fcvt): one leading-zero counter,
  one normalizer (shift + exponent bias add), one RNE rounder + packer.
  Op-specific: mantissa align-shifter (fadd), 24×24 multiplier (fmul),
  int↔float bias/clamp logic (fcvt).
- **FTZ gates**: input flush `(|a[30:23]) &→ mantissa`, output flush on
  `result_exp == 0` after normalize, before round.
- **NaN canonicalization**: any op seeing NaN input or producing NaN outputs
  `0x7FC00000` (with sign preserved for `fadd/fsub/fmul` per spec, forced
  positive for min/max/compare results where spec says canonical).
- Cycle counts live in one case table keyed by `fpu_op` — retunable without
  touching the handshake.

### 1.4 Integration points (per core)

The core is non-pipelined: instruction N's regfile write lands at its final
posedge; instruction N+1 (presented the next cycle) reads updated registers.
A multi-cycle FPU result therefore needs **no forwarding** — exactly like
`coll_ready` today.

| File | Change |
|---|---|
| `src/core_defines.svh` | `define OP_FP 7'h53`; `F7_FP_*` / `F3_FP_*` defines; `FP_OP_WIDTH`, per-op op codes; `WB_SEL_FPU 2'd4`→ widen `WB_SEL_*` to 3 bits (currently 2-bit, 3 used) |
| `src/decode.sv` | `OP_FP` case: `is_fpu = 1`, `fpu_op = {funct7, funct3}`, `reg_wen` per table (0 for illegal encodings). New output ports `is_fpu`, `fpu_op` |
| `src/fpu.sv` | **new** — module as §1.3 |
| `src/backend.sv` | instantiate `fpu`; feed `rd1/rd2` as `a/b`; `fpu_result` into writeback mux (`WB_SEL_FPU`); export `is_fpu`, `fpu_busy` to ctlpath |
| `src/ctlpath.sv` | `stall = inst_vld & ((is_mem & ~lsu_resp_valid) \| (is_coll & ~coll_ready) \| (is_fpu & fpu_busy))`; `reg_wen` gated by `~(is_fpu & fpu_busy)`; `wb_sel`: `is_fpu → WB_SEL_FPU` |
| `src/datapath.sv` | route new backend ports per core (no collective involvement) |
| `ISA.md` | new section: FP ops, Zfinx note, cycle counts, FTZ/RNE rules |

Branch integration: `feq/flt/fle` write a GPR, then use existing `beq/bne` —
no changes to the branch comparator path.

## 2. Collective FP

### 2.1 Encoding — `coll_op` widens 4 → 5 bits

Today `coll_op = {funct7[0], funct3}` (`COLL_OP_WIDTH = 4`). FP collectives
need `funct7[1]` too:

```
coll_op = {funct7[1], funct7[0], funct3}   // COLL_OP_WIDTH = 5
```

Existing values (`funct7[1] = 0`) are unchanged — pure width extension. New:

| coll_op | funct7[1:0] | Mnemonic | Semantics | Latency |
|---|---|---|---|---|
| 5'h10 | 10, funct3=000 | `coll.fadd rd, rs1` | FP sum over mask | ~7 cycles |
| 5'h12 | 10, funct3=010 | `coll.fmax rd, rs1` | FP max over mask | 3 cycles |
| 5'h13 | 10, funct3=011 | `coll.fmin rd, rs1` | FP min over mask | 3 cycles |

(0x11, 0x14–0x17 reserved.)

### 2.2 Semantics + determinism guarantee

- **Reduction order is fixed in hardware**: `(d0 ⊕ d1) ⊕ (d2 ⊕ d3)` then pair
  combine — same tree as existing integer `coll.add`. With 4 cores, arrival
  order cannot change the result: **`coll.fadd` is bit-exact deterministic**,
  independent of which core arrives first. Document as a guarantee in ISA.md.
- Sub-mask behavior: non-participating cores contribute the op identity
  (`+0.0` for fadd; fmax/fmin: contribute only if in mask — reuses the
  existing `coll_data_q` mask-fill with FP identity values).
- NaN: any participating operand NaN → result canonical NaN.
- `±0.0` for fmax/fmin: `+0.0` wins (defined, deterministic).
- Same RNE/FTZ rules as per-core — `coll.fadd` equals a sequential per-core
  `fadd` chain in the same tree order.

### 2.3 Microarchitecture (`src/collective.sv`)

- **fmax/fmin (3 cycles)**: sign-magnitude transform per core
  (`coll_cmp_in`-style, pre-flipped in stage 1 like the integer path), reuse
  the existing pairwise compare tree + flip-mask select logic; one extra FP
  NaN-check OR-tree. NaN in any operand forces canonical NaN at the output
  mux.
- **fadd (~7 cycles)**: after group match (stage 1, existing), run **one**
  FP adder instance (reuse the `fpu.sv` add path / module) sequentially:
  pair-add (0+1), pair-add (2+3), final add — 3 × 2 cycles. `coll_ready`
  stretches via the existing `coll_done_q` mechanism; cores are already
  stalled on `~coll_ready`, no new stall logic.
- No new comparators beyond the sign-magnitude select; the integer compare
  tree is shared (operand mux selects FP-flipped or integer-flipped inputs
  by op class).

## 3. Assembler (`scripts/asm.py`)

- `FPU_OPS` table: mnemonic → `(opcode 0x53, funct7, funct3)`, R-type
  encoding via existing `enc_r`. `fcvt.*` force `rs2` field to 0/1.
- `COLL_OPS`: widen values to 5 bits; add `fadd: 0x10, fmax: 0x12, fmin:
  0x13`; the coll emit path writes `funct7[1:0] = op[4:3]` (today it only
  writes `funct7[0]`).
- Pseudo-ops (optional, only if used by tests): `fabs.s` = `fsgnjx`,
  `fneg.s` = `fsgnjn`, `fmax`/`fmin` short forms.
- Extend `self_test()` with encode checks for every new mnemonic.

## 4. Test plan

Unit (iverilog, match existing `tb/*_tb.sv` style):
1. `tb/fpu_tb.sv` — every op: reference model in SV (or Python-generated
   vectors). Must cover: normal, ±0, ±inf, NaN in/out, overflow→inf,
   underflow→FTZ, RNE tie cases, fmax/fmin NaN rule, fcvt saturation
   boundaries (2^31-1, -2^31, values just above), fcvt RNE ties.
2. `tb/collective_tb.sv` — extend: fadd/fmax/fmin with all mask patterns,
   non-participating cores, NaN propagation, **arrival-order permutation
   test** (drive coll_req for 4 cores in all 4! orders, assert identical
   `coll_rdata`).

System (`tb/prog_tb.sv` + asm test programs):
3. Dot-product of float vectors in SMEM (fcvt + fmul + fadd chain, back-to-back
   dependent FP ops — catches the no-forwarding assumption).
4. Parallel sum: each core computes local float partial sum → `coll.fadd` →
   compare against golden scalar (determinism).
5. Branch-on-FP-compare loop (feq/flt + beq pattern).
6. Illegal FP encoding → no writeback, core continues.

Gates: all existing tbs still pass; librelane run closes timing with fpu.sv in
the netlist; area delta reported (expect ~+3–4k gates/core for fpu + ~1k for
collective adder).

## 5. Implementation order

| Step | Deliverable | Test gate |
|---|---|---|
| 1 | `fpu.sv` + `fpu_tb.sv` (standalone, no core integration) | fpu_tb passes full vector set |
| 2 | Decode/core_defines + backend/ctlpath/datapath wiring | datapath_tb: single FP ops, multi-cycle stall, writeback, no-forwarding chain test |
| 3 | asm.py FPU_OPS + self_test | assembler round-trip |
| 4 | System FP tests (dot product, FP branch loop) | prog_tb passes |
| 5 | COLL_OP_WIDTH 5-bit widen (no new ops) | all tbs + collective_tb regression |
| 6 | coll.fmax/fmin (compare path) | collective_tb |
| 7 | coll.fadd (sequential adder) + arrival-order determinism test | collective_tb + parallel-sum prog test |
| 8 | ISA.md + full-doc sync, librelane timing/area run | run closes, delta recorded |

Steps 1–4 (per-core) and 5–7 (collective) are independently landable; step 5
is pure refactoring and must not change behavior.

## 6. Risks / open items

- **Clock target**: cycle counts assume ~50 MHz `clk_cpu`. If timing slack is
  tight at 2× or the SDC target rises, `fmul`/`fadd` states split further —
  only the case table changes (§1.3). Verify with the existing run's WNS
  before freezing cycle counts.
- **Zfinx toolchain**: if out-of-tree GCC/clang binaries are ever used,
  `-march=rv32im_zfinx` needs binutils ≥ 2.38 / GCC ≥ 13. Our asm.py is
  unaffected.
- **No fflags**: code that reads FP exception flags (rare; libm does not) will
  misbehave silently. Accepted.
- **collective.sv group semantics**: a group fires on matching *mask*; the
  lead core's op is applied. FP collectives inherit this — software must not
  mix `coll.fadd` and `coll.add` in the same mask group in one barrier
  interval. Document in ISA.md.
