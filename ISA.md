# Fornax ISA Reference — 4-Core RV32I + Zfinx FP Cluster

4-core RV32I compute cluster with per-core 1 KB scratchpads (SMEM), Zfinx
single-precision FP, a 1-cycle Fast Collective Interconnect (with FP
reductions), and shared instruction caches. This document is
the assembly reference: syntax, semantics, and encodings.

Sources of truth: `src/core_defines.svh` (encodings), `src/decode.sv` /
`src/datapath.sv` (semantics), `scripts/asm.py` (syntax), `MULTICORE_PLAN.md` §3.1.

## Registers

`x0`–`x31`, 32-bit. `x0` is hardwired zero. Standard aliases supported:
`zero, ra, sp, gp, tp, t0–t6, s0–s11 (s0=fp), a0–a7`.

## Program layout

```asm
label:  mnem  operands        # comment
```

Labels are PC-relative for branches/jumps, absolute for loads/stores/immediates.
Immediates: decimal or `0x…` hex. Assemble with:

```
python3 scripts/asm.py prog.s -o tb/prog.hex
```

Output is `$readmemh` hex, one 32-bit word per line; gaps padded with `nop`
(`0x00000013`). The 4-core testbench splits it into `prog_mem.chip*.bank*.hex`.

## Instruction classes

### RV32I base (opcode table per RISC-V spec)

| Class | Instructions | Semantics |
|---|---|---|
| R-type | `add sub sll slt sltu xor srl sra or and` | `rd = f(rs1, rs2)`, `sub/sra` use funct7=0x20 |
| I-type ALU | `addi slti sltiu xori ori andi` | `rd = f(rs1, imm)` |
| Shifts-I | `slli srli srai` | shamt = imm[4:0] |
| Loads | `lb lh lw lbu lhu` | `rd = sext/zext(M[rs1+imm])` |
| Stores | `sb sh sw` | `M[rs1+imm] = rs2[..]` |
| Branches | `beq bne blt bge bltu bgeu` | PC-relative ±4 KiB |
| Upper imm | `lui rd, imm20` / `auipc rd, imm20` | `rd = imm20<<12` / `rd = pc + (imm20<<12)` |
| Jumps | `jal` (J-type, ±1 MiB), `jalr` (I-type, `(rs1+imm)&~1`, ±2 KiB) | write `pc+4` to `rd`, jump |
| Misc | `fence`, `fence.i` | encoded, no-ops at this complexity level |

Memory operand syntax: `op rd, imm(rs1)` or `op rd, rs1, imm`.

### Scratchpad loads/stores (custom-1, opcode `0x0B` load / `0x2B` store)

Same syntax as base loads/stores; access the core's **private** 1 KB SMEM
(256 rows × 32-bit) instead of SDRAM. Fully local per core, no cross-core access.

| Loads | Stores | Semantics |
|---|---|---|
| `lbs lhs lws` | `sbs shs sws` | like `lb/lh/lw`/`sb/sh/sw`, against SMEM |

### Zfinx single-precision FP (opcode `0x53`)

Standard F-extension encodings, but operands/results are **integer registers**
`x0–x31` holding raw binary32 bit patterns (Zfinx — no separate FP regfile,
no fcsr). Syntax: `fop.s rd, rs1, rs2` (fcvt: `fcvt.x.y rd, rs1`).

Semantics (fixed, documented):
- **Round-to-nearest-even only** (no `frm`, no rounding modes).
- **Flush-to-zero**: subnormal inputs and results flush to ±0.
- **Canonical NaN** `0x7FC00000` (positive) for all NaN results; no `fflags`.
- `x0` = `+0.0` as an FP pattern; writes to `x0` discarded.
- Illegal FP encodings decode as no-ops (no writeback).
- `fmul.s` is hardware only when `FPU_HW_MUL` is defined (`core_defines.svh`);
  otherwise it decodes as an illegal no-op (same as the line above) and the
  FPU is synthesized without the multiplier.

| funct7 | funct3 | Mnemonic | Semantics | Cycles |
|---|---|---|---|---|
| 0x00 | 000 | `fadd.s rd, rs1, rs2` | FP add | 2 |
| 0x04 | 000 | `fsub.s rd, rs1, rs2` | FP subtract | 2 |
| 0x08 | 000 | `fmul.s rd, rs1, rs2` | FP multiply | 5 |
| 0x10 | 000 | `fsgnj.s rd, rs1, rs2` | `rd = {rs2[31], rs1[30:0]}` | 1 |
| 0x10 | 001 | `fsgnjn.s rd, rs1, rs2` | `rd = {~rs2[31], rs1[30:0]}` | 1 |
| 0x10 | 010 | `fsgnjx.s rd, rs1, rs2` | `rd = {rs1[31]^rs2[31], rs1[30:0]}` | 1 |
| 0x14 | 000 | `fmin.s rd, rs1, rs2` | FP min; NaN operand → canonical NaN | 1 |
| 0x14 | 001 | `fmax.s rd, rs1, rs2` | FP max; same NaN rule | 1 |
| 0x50 | 000 | `fle.s rd, rs1, rs2` | `rd = rs1 <= rs2` (NaN → 0) | 1 |
| 0x50 | 001 | `flt.s rd, rs1, rs2` | `rd = rs1 < rs2` (NaN → 0) | 1 |
| 0x50 | 010 | `feq.s rd, rs1, rs2` | `rd = rs1 == rs2` (NaN → 0; +0 == −0) | 1 |
| 0x60, rs2=0 | 000 | `fcvt.w.s rd, rs1` | float → int32, RNE, saturate, NaN → 0 | 2 |
| 0x60, rs2=1 | 000 | `fcvt.wu.s rd, rs1` | float → uint32, RNE, saturate | 2 |
| 0x68, rs2=0 | 000 | `fcvt.s.w rd, rs1` | int32 → float | 2 |
| 0x68, rs2=1 | 000 | `fcvt.s.wu rd, rs1` | uint32 → float | 2 |

`fdiv.s` / `fsqrt.s` / `fmadd` are not implemented (software softfloat if
needed).

FP collectives: FP compare order used by `coll.fmax/fmin` is the IEEE total
order; `coll.fadd` is bit-exact **deterministic** regardless of core arrival
order (fixed hardware reduction tree `(d0+d1)+(d2+d3)` then combine).

### Collective ops (custom-2, opcode `0x5B`, `coll.*`)

R-type encoding: `coll_op = {funct7[1:0], funct3}`, `rs2[5:4]` = source-core
selector (used by `shuffle`/`scatter_b`), `rd` = result. Operand forms: 0 ops
(`barrier`), 1 op (`core_id`, `barrier rd`), 2 ops (`coll.add rd, rs1`),
3 ops (`coll.shuffle rd, rs1, rs2`). `funct7[1] = 1` selects the FP group.

All collective ops except `core_id` block until cores in `eff_mask` arrive.

| funct4 | funct3 | Mnemonic | Semantics | Identity |
|---|---|---|---|---|
| 0x0 | 0x0 | `barrier` | synchronize; `rd = {28'd0, eff_mask}` | — |
| 0x0 | 0x1 | `coll.add` | `rd = sum(rs1[k])` over participating cores | 0 |
| 0x0 | 0x2 | `coll.max` | signed max of `rs1[k]` | -2^31 |
| 0x0 | 0x3 | `coll.min` | signed min of `rs1[k]` | 2^31-1 |
| 0x0 | 0x4 | `coll.xor` | bitwise XOR | 0 |
| 0x0 | 0x5 | `coll.or` | bitwise OR | 0 |
| 0x0 | 0x6 | `coll.and` | bitwise AND | -1 |
| 0x0 | 0x7 | `coll.shuffle rd, rs1, rs2` | `rd[c] = rs1[rs2[5:4]]` (broadcast/permute) | 0 |
| 0x1 | 0x0 | `core_id` | **non-blocking**; `rd = core index` | — |
| 0x1 | 0x1 | `coll.ballot` | `rd = {28'd0, v3..v0}`, `v[k] = eff_mask[k] & (rs1[k] != 0)` | 0 |
| 0x1 | 0x2 | `coll.maxu` | unsigned max | 0 |
| 0x1 | 0x3 | `coll.minu` | unsigned min | 0xFFFFFFFF |
| 0x1 | 0x4 | `coll.allgather_b` | `rd[c] = {b3,b2,b1,b0}`, `b[k] = rs1[k][7:0]` if in mask else 0 | 0 |
| 0x1 | 0x5 | `coll.scatter_b rd, rs1, rs2` | root `s = rs2[5:4]`; `rd[c] = {24'd0, rs1[s][c*8 +: 8]}` | 0 |
| 0x2 | 0x0 | `coll.fadd rd, rs1` | FP sum over mask, RNE/FTZ, deterministic tree; NaN → canonical | 0 |
| 0x2 | 0x2 | `coll.fmax rd, rs1` | FP max over mask (IEEE order); NaN → canonical | -inf |
| 0x2 | 0x3 | `coll.fmin rd, rs1` | FP min over mask; NaN → canonical | +inf |

FP collectives (`funct7[1] = 1`): non-participating cores contribute the
identity (±0 for fadd, ∓inf for fmax/fmin). ~8 cycles (fadd) / 3 cycles
(fmax/fmin) vs 2 cycles for integer ops. Do not mix integer and FP collectives
in the same mask group within one barrier interval (the lead core's op wins).

### Halt (custom-3, opcode `0x7B`)

| Encoding | Mnemonic | Semantics |
|---|---|---|
| `0x0000007B` | `halt` | stops the issuing lane: the lane's PC stays at the `halt` instruction and nothing further issues until the next `RUN` or external reset |

`halt` is not a branch. It retires without side effects and never writes a
register. The host sees `STATUS.DONE` after all four lanes halt and local work
drains; see `HOST_IF.md` §5 for the completion flow. Programs assembled before this
change encoded `halt` as the self-branch `beq x0, x0, 0` (`0x00000063`), which
remains an ordinary infinite branch — reassemble old binaries.

## Pseudo-instructions

| Pseudo | Expands to | Notes |
|---|---|---|
| `nop` | `addi x0, x0, 0` | |
| `li rd, imm` | `addi` or `lui`+`addi` | fits ±2048 → 1 instr |
| `mv rd, rs` | `addi rd, rs, 0` | |
| `not rd, rs` | `xori rd, rs, -1` | |
| `neg rd, rs` | `sub rd, x0, rs` | |
| `seqz rd, rs` | `sltiu rd, rs, 1` | |
| `snez rd, rs` | `sltu rd, x0, rs` | |
| `sltz rd, rs` | `slt rd, rs, x0` | |
| `sgtz rd, rs` | `slt rd, x0, rs` | |
| `j label` | `jal x0, label` | J-type, ±1 MiB range |
| `jr rs` | `jalr x0, 0(rs)` | |
| `ret` | `jalr x0, 0(ra)` | |
| `call label` | `jal ra, label` | function call, link in `ra` |
| `tail label` | `jal x0, label` | tail call, no link |
| `la rd, sym` | `auipc rd, %pcrel_hi(sym)` + `addi rd, rd, %pcrel_lo(sym)` | PC-relative address of label/imm (position-independent) |
| `beqz/bnez/bltz/bgez/blez/bgtz rs, label` | `beq/bne/blt/bge/x0-swapped branches` | |
| `bgt/btle/bltu…` variants | swapped-operand branches | |
| `halt` | dedicated `0x0000007B` | stops the lane until the next `RUN` (custom-3, see §Collective ops) |

`%pcrel_hi(sym)` / `%pcrel_lo(sym)` and absolute `%hi(sym)` / `%lo(sym)` are also
usable by hand. Constraint: `%pcrel_lo` must sit in the instruction immediately
after its `%pcrel_hi` `auipc` (the assembler computes it relative to the
preceding instruction's PC).

## Calling convention

Standard RISC-V register conventions apply:

- **Args**: `a0`–`a7` (`x10`–`x17`), return value in `a0`/`a1`.
- **Link register**: `ra` (`x1`). **Stack pointer**: `sp` (`x2`).
- Caller-saved: `t0–t6`, `a0–a7`. Callee-saved: `s0–s11`. There is no hardware
  enforcement — convention only.

Call a leaf function:

```asm
        li   a0, 42
        jal  myfunc        # writes pc+4 into ra (x1), jumps to label
        # a0 now holds return value
...
myfunc: addi a0, a0, 1
        ret                # = jalr x0, 0(ra)
```

`jal` with one operand defaults `rd = ra`; `jal rd, label` picks another link
register (useful for a non-clobbering call from a leaf). `jalr` for computed
targets: `jalr rd, imm(rs1)` — range ±2 KiB only, so prefer `jal` for direct calls.

Non-leaf functions save `ra` on the stack (scratchpad or SDRAM):

```asm
myfunc: sws  ra, -4(sp)     # save return addr in private SMEM
        addi sp, sp, -4
        ...
        addi sp, sp, 4
        lws  ra, -4(sp)
        ret
```

To target a specific core's entry point or take an address, use `la` (PC-relative
`auipc`+`addi` pair) or `li` for absolute immediates.

## Worked example

See `tb/sample.s` — sum 1..10 across a loop, store result, `halt`:

```asm
        li   x5, 0
        li   x6, 10
loop:   beqz x6, done
        add  x5, x5, x6
        addi x6, x6, -1
        j    loop
done:   sw   x5, 0x500(x0)
        halt
```

## Syntax quick reference

One line per mnemonic, exact operand forms as accepted by `scripts/asm.py`.
`imm` = number or label, `shamt` = 0–31, `label`/`sym` = label or number.

```asm
# RV32I base
add  rd, rs1, rs2          # also sub sll slt sltu xor srl sra or and
addi rd, rs1, imm          # also slti sltiu xori ori andi
slli rd, rs1, shamt        # also srli srai
lw   rd, imm(rs1)          # also lb lh lbu lhu; or: lw rd, rs1, imm
sw   rs2, imm(rs1)         # also sb sh; or: sw rs2, rs1, imm
beq  rs1, rs2, label       # also bne blt bge bltu bgeu
lui  rd, imm20             # imm20 or %hi(sym)
auipc rd, imm20            # imm20 or %pcrel_hi(sym)
jal  [rd,] label           # rd defaults to ra
jalr [rd,] imm(rs1)        # also jalr rs (= jalr ra, 0(rs))
fence                      # also fence.i

# Scratchpad (private SMEM)
lws  rd, imm(rs1)          # also lbs lhs lbus lhus
sws  rs2, imm(rs1)         # also sbs shs

# Collective (all cores must participate except core_id)
barrier                    # or: barrier rd
core_id rd
coll.add rd, rs1           # also coll.max min xor or and maxu minu ballot allgather_b
coll.shuffle rd, rs1, rs2  # src core = rs2[5:4]
coll.scatter_b rd, rs1, rs2  # root core = rs2[5:4]

# Pseudo
nop
li   rd, imm               # 1 word if fits ±2048, else 2
la   rd, sym               # sym = label or absolute address; always 2 words
mv   rd, rs
not  rd, rs
neg  rd, rs
seqz rd, rs                # also snez sltz sgtz
j    label                 # also tail label
jr   rs
ret
call label
beqz rs, label             # also bnez bltz bgez blez bgtz
bgt  rs1, rs2, label       # also ble bgtu bleu
halt
```

Directives: `.org addr` (set PC, 4-byte aligned), `.word v1, v2, …` (raw words).
Comments: `#`, `//`, or `;` to end of line. Labels end with `:` and may share a
line with an instruction. Register names: `x0–x31` or ABI aliases.

## Shared instruction image & peer-mask cohorts

All four lanes execute **one shared code image** fetched from a single
instruction cache (`SHARED_FETCH_PLAN.md`). Hardware contract:

- **One shared I$, broadcast fetch.** A round-robin arbiter drives one lane's
  `imem_addr` to the I$; every lane whose previous-cycle address matched the
  served address receives the certified word simultaneously. Lanes executing
  the same PC stay in cycle-lockstep (peer-mask cohorts): a lane that finishes
  an ordinary instruction before its cohort mates retires it once and waits
  for the whole mask, then all mates resume together. Divergent branches/JALR
  split the cohort; same-target reconvergences (including barrier exits)
  re-merge automatically.
- **Progress restriction (intra-cohort).** Non-collective cohort peers wait
  for each other across LSU/NET stalls. Software must not create a dependency
  where one lane's outstanding memory/NET operation requires another lane in
  the *same cohort* to execute a subsequent instruction (put a collective or
  divergent control flow between them if needed). Collectives bypass the wait
  and are exempt.
- **Shared image / coherence rule.** The I$ refill port has no core id: it
  always refills from **bank 0** (`imiss = {pc[25:21], 2'b00, pc[20:0]}`). A
  lane `c` store to address `a` patches instruction word `a` **iff `c == 0`**;
  stores from lanes 1–3 land in their own bank and never reach the code image.
  Self-modifying code must therefore run its stores on lane 0 (or replicate
  identical words), synchronize across lanes, and execute `FENCE.I` on each
  reader lane. All lanes must see the **same word at a given PC** — per-lane
  private data belongs in the scratchpad (SMEM) or in each lane's own bank,
  never in the shared code stream.

## Known limits

- Assembler is single-file, no `.data`/`.text` sections, no includes/relocation.
- No CSR pseudo-ops (`csrr`/`csrw`/…): `core_defines.svh` defines SYSTEM
  encodings, but `decode.sv` never decodes `OP_SYSTEM` — unsupported in hardware.
- Symbol-operand load/store forms (`lw rd, symbol`) not supported — use `la` +
  offset load.
- `halt` = dedicated custom-3 encoding (`0x0000007B`); the lane stops at the
  `halt` instruction until the next `RUN`; nothing below it executes.
- Collective ops assume all 4 cores run the same instruction stream region;
  `eff_mask`/barrier semantics in `MULTICORE_PLAN.md` §3.1.
