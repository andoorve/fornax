# `register_file.sv` — 32×32 Integer Register File

**Source file:** `src/register_file.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. Purpose

Implements the architectural RISC-V integer register file (`x0`–`x31`) for each core. Under the **Zfinx** extension, single-precision FP instructions (`OP_FP`) read and write these exact same registers — eliminating the area of a second 32×32 FP register file (~4,000 FFs chip-wide).

---

## 2. Port Interface

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk` | in | 1 | `clk_cpu` | — | Core 1× clock |
| `we` | in | 1 | `clk_cpu` | — | Write enable from `ctlpath.reg_wen` (asserted only on retiring cycle) |
| `A1_rep` | in | 20 | `clk_cpu` | — | 4 replicated 5-bit copies of `rs1` (`{rs1_s3, rs1_s2, rs1_s1, rs1_s0}`) from `fetch.rf_rs1_rep` |
| `A2_rep` | in | 20 | `clk_cpu` | — | 4 replicated 5-bit copies of `rs2` (`{rs2_s3, rs2_s2, rs2_s1, rs2_s0}`) from `fetch.rf_rs2_rep` |
| `A3` | in | 5 | `clk_cpu` | — | Destination register `rd` (`inst[11:7]`) from `decode.reg_d` |
| `wd` | in | 32 | `clk_cpu` | — | Writeback data from `backend.wb_data` |
| `rd1` | out | 32 | comb | — | Combinational read port 1 (`x[rs1]`, `0` when `rs1 == 0`) |
| `rd2` | out | 32 | comb | — | Combinational read port 2 (`x[rs2]`, `0` when `rs2 == 0`) |

---

## 3. Schematic

```
  A1_rep[4:0]   ──► [ Slice 0 (bits  7:0 ) 32:1 mux ] ──► rd1[7:0]
  A1_rep[9:5]   ──► [ Slice 1 (bits 15:8 ) 32:1 mux ] ──► rd1[15:8]
  A1_rep[14:10] ──► [ Slice 2 (bits 23:16) 32:1 mux ] ──► rd1[23:16]
  A1_rep[19:15] ──► [ Slice 3 (bits 31:24) 32:1 mux ] ──► rd1[31:24]
                         ▲
                         │ (same 4-slice structure for A2_rep -> rd2[31:0])
                         │
               ┌─────────┴──────────────────────────────────┐
  A3[4:0] ────►│  31 x 32-bit Flip-Flop Array (992 FFs)     │
  wd[31:0] ───►│  registers[1:31] (no reset; x0 hardwired 0)│
  we ─────────►│  if (we && A3 != 5'd0) registers[A3] <= wd │
  clk ────────►└────────────────────────────────────────────┘
```

---

## 4. Cycle-by-Cycle Read/Write Contract (No Forwarding Needed)

Because decode, execute, and writeback occupy a single unpipelined stage (`inst_r` in `fetch.sv`), back-to-back RAW dependencies resolve naturally through the flip-flop edge:

```
  clk_cpu    : ───┐   ┌───┐   ┌───┐   ┌───┐
                  └───┘   └───┘   └───┘   └───
  inst_r     :    │ ADD x3, x1, x2 │ SUB x4, x3, x1 │
  A1_rep     :    │       x1       │       x3       │
  we / A3    :    │    1 / x3      │    1 / x4      │
  wd         :    │   x1 + x2      │ (x1+x2) - x1   │
  reg[x3]    : ───┴────────────────┴─── new x3 ─────┴───
  rd1        :    │     old x1     │    new x3      │
```

On the rising edge ending `ADD x3, x1, x2`, two things happen simultaneously:
1. `registers[3]` latches `wd = x1 + x2`.
2. `fetch.sv` advances `inst_r` (and `rf_rs1_rep`) to `SUB x4, x3, x1`.

Immediately after `clk_cpu` rises, `rd1` reads the freshly latched `registers[3]` combinationally. No bypass muxes or hazard detectors are required.

---

## 5. Deep RTL & Physical Design Analysis

### 5.1 Replicated Byte-Slice Read Selects (`A1_rep` / `A2_rep`)

```systemverilog
genvar s;
generate
  for (s = 0; s < 4; s++) begin : gen_slice
    logic [4:0] a1_s, a2_s;
    assign a1_s = A1_rep[s*5 +: 5];
    assign a2_s = A2_rep[s*5 +: 5];
    assign rd1[s*8 +: 8] = (a1_s != 5'd0) ? registers[a1_s][s*8 +: 8] : 8'b0;
    assign rd2[s*8 +: 8] = (a2_s != 5'd0) ? registers[a2_s][s*8 +: 8] : 8'b0;
  end
endgenerate
```

- **Problem solved (40 MHz timing closure):** A single 5-bit `rs1` register driving a 32-bit × 32-entry combinational read mux fans out to ~291 mux-select pins, forcing a deep high-fanout buffer tree (~5–6 stages) directly on the `inst_r → rd1 → alu/fpu/branch` critical path.
- **Fix:** `fetch.sv` instantiates 4 `(* keep *)` 5-bit flip-flop copies of `inst[19:15]` (`rf_rs1_rep`) and `inst[24:20]` (`rf_rs2_rep`). Each copy drives only one 8-bit byte slice (~60–72 loads, buffer depth 3), and OpenROAD places each select FF cluster right next to its 8-bit mux slice.
- **Invariant:** In normal operation all 4 slices carry identical 5-bit register indices; `register_file.sv` does not check equality across slices.

### 5.2 Deliberate Absence of Reset
`registers[1:31]` has no `rst_n` input. Adding async/sync reset to 992 FFs × 4 cores = 3,968 FFs would bloat both cell area and the reset routing tree. `x0` is hardwired to `0` on read and write, and software (or `addi xN, x0, ...`) initializes registers before reading them.

### 5.3 `x0` Write Protection
`if (we && A3 != 5'd0)` guarantees that even if an instruction has `reg_wen = 1` with `rd = x0` (e.g., `JAL x0, target`, `COLL_BARRIER`, or `ADDI x0, x0, 0`), no storage element is written and `rd1`/`rd2` always return `0` when reading `x0`.

---

## 6. Verification

- **`tb/register_file_tb.sv`**:
  1. `x0` write protection (`we = 1, A3 = 0, wd = 32'hDEAD_BEEF` → both `rd1` and `rd2` read `0`).
  2. Full write + simultaneous dual-port readback across all 31 registers (`A1 = i`, `A2 = 32 - i`).
  3. Write-enable gating (`we = 0` preserves `x5`).
- **`tb/backend_tb.sv`**: Tests `x0` write protection through `COLL_SCATTER_B` and back-to-back RAW register chains (`ADD`, `LW`, `JALR`, `FADD.S`).
