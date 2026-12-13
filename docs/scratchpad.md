# `scratchpad.sv` — 2×-Clocked TDM Dual-Port Scratchpad

**Source file:** `src/scratchpad.sv`
**Clock domains:** `clk` (`clk_cpu`, 1× input pipeline) and `clk_2x` (2× SRAM macro & output hold registers)

---

## 1. Purpose

Gives each of the 4 cores a private 1 KB (`256 × 32b`) fast local memory while using only **2** physical single-port `512 × 32b` SRAM blocks (`SMEM0` shared by Cores 0–1, `SMEM1` shared by Cores 2–3). By running each single-port SRAM at `clk_2x` (2× `clk_cpu`), Port 0 and Port 1 take turns in alternating half-cycles with zero stalls or arbitration conflicts.

---

## 2. Schematic

```
  Port 0 (Even Core: {1'b0, sp_addr[C0]})          Port 1 (Odd Core: {1'b1, sp_addr[C1]})
  addr, we, wmask, wdata                           addr1_i, we1_i, wmask1_i, wdata1_i
        │                                                 │
        ▼  (posedge clk — 1x input pipeline)              ▼  (posedge clk — 1x input pipeline)
  ┌───────────┐                                     ┌───────────┐
  │ addr0_q   │                                     │ addr1_q   │
  │ we0_q     │                                     │ we1_q     │
  │ wmask0_q  │                                     │ wmask1_q  │
  │ wdata0_q  │                                     │ wdata1_q  │
  └─────┬─────┘                                     └─────┬─────┘
        │              clk_div_en (TDM phase)             │
        └────────────────────► [ 2:1 MUX ] ◄──────────────┘
                                    │ sram_addr/we/wmask/wdata
                                    ▼
                        ┌───────────────────────┐
                        │  sram512_sp (512x32)  │◄── clk_2x
                        │  4 x sram512x8 macros │
                        └───────────┬───────────┘
                                    │ sram_rdata (valid 1 clk_2x after READ; X after WRITE)
                                    │
                   ┌────────────────┴────────────────┐
                   ▼ (!hold_clk_div_en && !we_d)     ▼ (hold_clk_div_en && !we_d)
           ┌───────────────┐                 ┌───────────────┐
           │  rdata0_hold  │                 │  rdata1_hold  │  (posedge clk_2x)
           └───────┬───────┘                 └───────┬───────┘
                   ▼                                 ▼
                 rdata                            rdata1_o
```

*(When `TDM_DUAL == 0`, the input pipeline, phase mux, and hold registers compile out and the SRAM connects directly to Port 0 on `clk`.)*

---

## 3. Why Every Stage Exists

### 3.1 The `clk_cpu` Input Pipeline (Timing Closure)

Core LSUs live in different parts of the die from the SRAM macro. Driving raw `clk_cpu` LSU outputs directly into the `clk_2x` SRAM pins would force a long cross-chip wire + 2:1 mux + SRAM setup time to all fit in **one `clk_2x` half-cycle (25 ns @ 40 MHz)**.

Registering both ports into `addr0_q`/`addr1_q` on `posedge clk` splits the path cleanly:
- **Stage 1 (`clk_cpu`, 50 ns budget):** Long wire from core LSU to scratchpad input FFs.
- **Stage 2 (`clk_2x`, 25 ns budget):** Local 2:1 mux right next to the SRAM macro.

### 3.2 TDM Phase Waveform (`clk_div_en` vs `hold_clk_div_en`)

In `datapath.sv`, `sp_clk_div_en` and `sp_hold_clk_div_en` are local `clk_2x` flip-flops driven by `(!rst_n) ? 1'b1 : ~clk_div_en` (so they track `chip_core.clk_div_en` with local fanout):

```
clk_2x          : _|¯|_|¯|_|¯|_|¯|_|¯|_|¯|_
clk (clk_cpu)   : _|¯|_____|¯|_____|¯|_____
sp_clk_div_en   : ¯¯¯|___|¯¯¯|___|¯¯¯|___|¯
                     ▲   ▲   ▲   ▲
                     │   │   │   └─ div=0: P1 cmd launched; sram_rdata has P0's read -> rdata0_hold
                     │   │   └───── div=1: P0 cmd launched; sram_rdata has P1's read -> rdata1_hold
                     │   └───────── div=0: P1 cmd launched; sram_rdata has P0's read -> rdata0_hold
                     └───────────── div=1: P0 cmd launched (first cycle)
```

Step-by-step for one `clk_cpu` cycle:
1. At `clk_div_en == 1` (`posedge clk_2x`): `sram_*` drives **Port 0** (`addr0_q`, `we0_q`, ...); SRAM samples Port 0's op.
2. One `clk_2x` cycle later (`hold_clk_div_en == 0`):
   - `sram_rdata` now holds **Port 0's** read output → captured into `rdata0_hold` (if `!we_d`).
   - Simultaneously, `sram_*` drives **Port 1** (`addr1_q`, `we1_q`, ...); SRAM samples Port 1's op.
3. One `clk_2x` cycle later (`hold_clk_div_en == 1`):
   - `sram_rdata` now holds **Port 1's** read output → captured into `rdata1_hold` (if `!we_d`).

### 3.3 The `we_d` Write-Garbage Guard

The GF180 `sram512x8m8wm1` macro (and its behavioral wrapper) drives **`8'hXX` (undefined)** onto `Q` for 1 `clk_2x` cycle after any write. If Port 0 performed a write, capturing `sram_rdata` into `rdata0_hold` on the next `clk_2x` edge would overwrite `rdata0_hold` with `X`. Delaying `sram_we` by 1 `clk_2x` cycle fixes this cleanly without affecting the peer port:

```systemverilog
logic we_d;
always_ff @(posedge clk_2x) begin
  if (!rst_n) we_d <= 1'b0;
  else        we_d <= sram_we;
end

always_ff @(posedge clk_2x) begin
  if (!rst_n) begin
    rdata0_hold <= '0;
    rdata1_hold <= '0;
  end else if (!hold_clk_div_en) begin
    if (!we_d) rdata0_hold <= sram_rdata;
  end else begin
    if (!we_d) rdata1_hold <= sram_rdata;
  end
end
```

Because `we_d` is delayed by exactly 1 `clk_2x` cycle (matching the SRAM's 1-`clk_2x` read/write `Q` latency), a write on Port 0 only blocks Port 0's own hold-register update — **never** Port 1's read on the very next `clk_2x` edge!

---

## 4. Verification

- **`tb/lsu_tb.sv`** specifically stress-tests `scratchpad #(.ROWS(512), .TDM_DUAL(1))`:
  - **0-idle-cycle back-to-back `SWS → LWS`** on both Port 0 and Port 1.
  - **Port address isolation:** writing `0x0BAD_C0DE` to P0 offset 16 and `0x1BAD_C0DE` to P1 offset 16, confirming neither corrupts the other.
  - **Cross-port write-during-read stress:** Port 0 streams `SWS` every single cycle for 8 cycles while Port 1 performs `LWS` to two different rows (and the reverse: Port 1 streams `SWS` while Port 0 performs `LWS`). Because `sram512x8m8wm1_wrapper.sv` injects `8'hXX` on write cycles, any bug in `we_d` or phase alignment immediately fails with `X` or stale data.
- **`tb/chip_e2e_tb.sv` (`e2e_prog.s`):** Exercises 0-gap `SWS → LWS` and `SBS` on all 4 cores (both `SMEM0` and `SMEM1`) through real GF180 SRAM models in both RTL and post-PnR SDF GLS.

---

## 5. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.u_datapath.gen_smem[0].u_scratchpad.*` alongside `dut.clk`, `dut.clk_div_en`, and `dut.clk_cpu`:

- **2× TDM interleaving (`362.14 – 363.59 µs`):** Because all 4 cores are lockstepped in one cohort (`0xFFFF`), Core 0 (Port 0) and Core 1 (Port 1) submit `sws`/`lws`/`sbs`/`lbus` on the **exact same `clk_cpu` cycle**. Watch `clk_div_en = 1` steer Core 0 (`addr0_q` → `{1'b0, addr}`) and `clk_div_en = 0` steer Core 1 (`addr1_q` → `{1'b1, addr}`) onto the single 2× 512×32 SRAM macro with zero stalls.
- **Byte write mask & isolation (`363.19 – 363.59 µs`):** `sbs x9, 34(x0)` writes only byte lane 2 (`0xA0` on Core 0, `0xA1` on Core 1); the final `lws` returns `0x00A0_1010` on Core 0 and `0x00A1_1111` on Core 1 (`g_vcd_core[0..1].g_vcd_reg[8].x`).
