# `register_file.sv` — 32×32 Integer Register File

**Source file:** `src/register_file.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. Purpose

Implements the architectural RISC-V integer register file (`x0`–`x31`) for each core. Under the **Zfinx** extension, single-precision FP instructions also read and write these exact same registers — eliminating the area of a second 32×32 FP register file.

---

## 2. Schematic

```
               ┌────────────────────────────────────────────┐
  A1_rep[19:0]►│ 4x 8-bit slices:                           ├──► rd1[31:0]  (combinational)
  A2_rep[19:0]►│   (a_s != 0) ? registers[a_s][s*8 +: 8] : 0├──► rd2[31:0]  (combinational)
               │                                            │
  A3[4:0] ────►│  31 x 32-bit Flip-Flop Array               │
  wd[31:0] ───►│  registers[1:31]                           │
  we ─────────►│  if (we && A3 != 0)                        │
  clk ────────►│    registers[A3] <= wd;                    │
               └────────────────────────────────────────────┘
```

---

## 3. Implementation & Timing Contract

```systemverilog
logic [31:0] registers[1:31];

always_ff @(posedge clk) begin
  if (we && A3 != 5'd0) begin
    registers[A3] <= wd;
  end
end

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

- **Replicated byte-slice selects (`A1_rep`/`A2_rep`):** `fetch.sv` supplies 4 `(* keep *)` 5-bit flip-flop copies of `rs1` (`inst[19:15]`) and `rs2` (`inst[24:20]`), one per 8-bit read slice. This splits the ~291-load 32:1 mux select tree into 4 local cones (~60–72 loads, buffer depth 3) so OpenROAD places each select register beside its slice.

- **Storage:** Only `registers[1:31]` are instantiated (31 × 32 = 992 flip-flops per core); `x0` is hardwired to zero on both read and write.
- **No reset:** Deliberately has no `rst_n` input to avoid a 992-FF reset tree per core (~4,000 FFs chip-wide). Software initializes registers before reading them (with `x0` always 0).
- **No forwarding needed:** Because decode, execute, and writeback share a single unpipelined backend stage (only fetch is pipelined ahead of `inst_r`), an instruction writes `registers[A3]` on the retiring `posedge clk`, and the very next instruction is presented on the following cycle — reading the new value combinationally via `rd1`/`rd2`.

---

## 4. Verification

- **`tb/register_file_tb.sv`** verifies:
  1. `x0` write protection: writing `32'hDEAD_BEEF` with `we = 1, A3 = 0` leaves both `rd1` and `rd2` equal to `0`.
  2. Full write + dual-port simultaneous readback of unique patterns across all 31 registers (`x1`–`x31`), reading `A1 = i` and `A2 = 32 - i` in parallel.
  3. Write-enable gating: `we = 0` with `A3 = 5, wd = 32'hFFFF_FFFF` does not clobber `x5`.
- **`tb/backend_tb.sv`:** Also tests writing to `x0` via `COLL_SCATTER_B` and back-to-back dependent register chains (`ADD`, `LW`, `JALR`, `FADD.S`).
