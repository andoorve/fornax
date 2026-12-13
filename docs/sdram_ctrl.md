# `sdram_ctrl.sv` — 16-Bit SDR SDRAM Controller

**Source file:** `src/sdram_ctrl.sv`
**Clock domain:** `clk` (2× external clock; e.g., 40–50 MHz)

---

## 1. Purpose

Interfaces the chip to up to **8 × 16-bit SDR SDRAM chips** (e.g., Winbond `W9825G6KH-5`, 32 MB/chip = **256 MB total**) over a shared 16-bit DQ bus + 3-bit chip-select ID (`sdram_cs_id`, feeding an external 3-to-8 decoder like `74HC138`). Supports:
- Automatic 200 µs power-up initialization across all 8 chips
- **32 independent open-row trackers** (8 chips × 4 banks) with open-page or closed-page policy
- **Credit-based auto-refresh scheduler** (soft idle refresh + forced starvation-proof refresh)
- 32-bit word reads/writes assembled from 2×16-bit `BL = 2` beats with byte-level `DQM` masking
- **Pipelined 4-word `burst4` reads** (1 word every 2 `clk` cycles) for fast I$ refills
- Optional runtime configuration register port (`cfg_wr`/`cfg_rd`)

---

## 2. Schematic & Address Mapping

```
  From chip_core mux (datapath bridge or host mailbox)
  addr[27:0], din[31:0], wmask[3:0], valid, burst4
        │
        ├──► Address Decode:
        │      cur_chip_w = addr[27:25]                 (3b -> 8 chips)
        │      cur_bank_w = addr[22:21]                 (2b -> 4 banks/chip)
        │      cur_row_w  = {addr[24:23], addr[20:10]}  (13b -> 8192 rows)
        │      col        = {addr[9:2], 1'b0}           (9b -> BL=2 halfwords)
        │
        ├──► 32 Open-Row Trackers (partitioned 4 x 8-to-1 bank hit muxes)
        │      -> cur_bank_open, same_row_hit
        │
        ├──► Credit Refresh Scheduler (ref_timer, ref_credit, soft/force thresh)
        │
        ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │  17-State Command / Data FSM                                        │
  │   Init:   RESET -> ASSERT_CKE -> INIT_PRE_ALL -> INIT_REF0 ->       │
  │           INIT_REF1 -> INIT_MRS -> IDLE (init_done = 1)             │
  │   Active: IDLE -> [PRE_BANK] -> ACTIVATE -> READ_CMD -> READ_L/H    │
  │                                          -> WRITE_L -> WRITE_H      │
  │   Refr:   IDLE -> [PRE_ALL] -> REFRESH (chips 0..7) -> IDLE         │
  │   Shared: WAIT_STATE (counts down wait_cnt, jumps to ret_state)     │
  └──────────────────────────┬──────────────────────────────────────────┘
                             │
   sdram_clk = ~clk          ▼
   dq_negedge @(negedge clk)  SDRAM Pins: cke, csn, cs_id[2:0], rasn, casn,
                              wen, ba[1:0], addr[12:0], dqm[1:0], dq_out/in/oe
```

---

## 3. Dual-Frequency Timing & Refresh Credits

### Safe Timing Across a Frequency Range

```systemverilog
// Min-wait timings use FASTEST clock (SDRAM_CLK_FREQ = 40 MHz) with ceiling division:
localparam integer WAIT_200US    = 200 * SDRAM_CLK_FREQ;
localparam integer TRP_CYC_DFLT  = max(2, ns2cyc(15, SDRAM_CLK_FREQ));
localparam integer TRCD_CYC_DFLT = max(2, ns2cyc(15, SDRAM_CLK_FREQ));
localparam integer TRFC_CYC_DFLT = ns2cyc(66, SDRAM_CLK_FREQ);

// Max refresh interval uses SLOWEST clock (SDRAM_MIN_CLK_FREQ = 20 MHz) with floor division:
localparam integer TREFI_CYC_DFLT = (7800 * SDRAM_MIN_CLK_FREQ) / 1000;  // 156 cycles
```

- Running slower than `SDRAM_CLK_FREQ` only adds margin to `tRP`/`tRCD`/`tRFC`.
- Running faster than `SDRAM_MIN_CLK_FREQ` refreshes *more* often than 7.8 µs, which is always DRAM-safe; running down to `SDRAM_MIN_CLK_FREQ` never under-refreshes.

### Credit-Based Refresh
- `ref_timer` counts down `tim_trefi_cyc` → `0`, incrementing `ref_credit` (capped at `ref_credits_max = 8`).
- At the end of `INIT_MRS`, `ref_credit` resets to `0` so init-period ticks don't cause an immediate burst of refreshes right after `init_done`.
- In `IDLE`:
  - `ref_credit >= ref_force_thresh (4)` → **forced refresh** (preempts pending `valid` requests).
  - `ref_credit >= ref_soft_thresh (1) && !(valid && !ready)` → **soft refresh** during idle cycles.
- Before `REFRESH`, if any of the 32 banks are open (`bank_open_valid != 0`), `PRE_ALL` issues `CMD_PRE (A10=1)` to all 8 chips (`chip_cnt = 0..7`), then `REFRESH` issues `CMD_REF` to all 8 chips and decrements `ref_credit`.

---

## 4. Timing Closure Tricks & `burst4` Pipeline

### 4.1 Partitioned Open-Row Hit Logic

```systemverilog
generate
  for (gb = 0; gb < 4; gb++) begin : gen_bank_hit
    (* keep *) logic [12:0] open_row_b;
    assign open_row_b            = open_row[{cur_chip_w, gb[1:0]}];
    assign bank_open_by_bank[gb] = bank_open_valid[{cur_chip_w, gb[1:0]}];
    assign row_match_by_bank[gb] = bank_open_by_bank[gb] && (open_row_b == cur_row_w);
  end
endgenerate
assign cur_bank_open = bank_open_by_bank[cur_bank_w];
assign same_row_hit  = row_match_by_bank[cur_bank_w];
```

Explicit `(* keep *)` boundaries partition the 32-entry open-row lookup into four parallel 8-to-1 bank muxes + 13-bit comparators, followed by a single 4-to-1 mux on `cur_bank_w`. Similarly, in `IDLE`, `wait_cnt_nxt = tim_trp_cyc` and `ret_state_nxt = ACTIVATE` are pre-loaded unconditionally on `valid && !ready`, pulling `same_row_hit` out of the `wait_cnt`/`ret_state` cones (only read if IDLE enters `WAIT_STATE` for a row-conflict precharge).

### 4.2 16-Bit DQ Capture & `burst4` Pipelined Reads

- `sdram_clk = ~clk` (180° inverted clock); `dq_negedge` samples `sdram_dq_in` on `negedge clk` when `cap_read_negedge = 1` (default).
- **Single read (`burst4 = 0`):** `READ_CMD` → wait `CAS` cycles → `READ_L` (`dout[15:0]`) → `READ_H` (`dout[31:16]`) → `WAIT_STATE` (1 cycle if open-page, `tRP` if closed-page w/ auto-precharge `A10=1`) → `ready = 1`.
- **4-word I$ refill (`burst4 = 1`):** `READ_CMD` starts beat 0 at `{addr[9:4], 3'b000}` and arms `cmd_beat_cnt = 1`. A sideband block at the bottom of `always_comb` injects `CMD_READ` for words 1, 2, 3 every 2 cycles (`cmd_phase` toggles `0 → 1`):

```systemverilog
if (cmd_beat_cnt != 2'd0) begin
  if (!cmd_phase) begin
    cmd_phase_nxt = 1'b1;
  end else begin
    command_nxt      = CMD_READ;
    saddr_nxt        = {2'b00, (!pol_keep_open && (cmd_beat_cnt == 2'd3)),
                        1'b0, addr[9:4], cmd_beat_cnt, 1'b0};
    cmd_phase_nxt    = 1'b0;
    cmd_beat_cnt_nxt = cmd_beat_cnt + 2'd1;
  end
end
```

On the data side, `READ_H` pulses `ready_nxt = 1'b1` and loops directly back to `READ_L` for beats `0, 1, 2` (delivering 4 consecutive 32-bit words spaced **exactly 2 `clk` cycles apart**), then finishes on beat 3.

### 4.3 Runtime Config Bus (`cfg_addr[5:0]`)

Addresses `0x00`–`0x0D` read/write all 7 timing counters (`tRP`, `tRCD`, `tMRD`, `tRFC`, `tWR`, `tDAL`, `tREFI`), `CAS` (auto-triggers `MRS`), `keep_open`, `read_negedge`, `read_extra_cyc`, and refresh thresholds; `0x10` triggers `MRS` (bit 0) or full `reinit` (bit 1); `0x11` reads `init_done`. (Tied off in `chip_core.sv`, fully exercised by `sdram_ctrl_tb.sv`.)

---

## 5. Verification

- **`tb/sdram_ctrl_tb.sv`** connects `sdram_ctrl` to **8 × 16-bit SDR SDRAM models** (`tb/sdram_model.sv` by default, or unpatched vendor models via `SDRAM_MODEL=...`) behind a 3-to-8 CS decoder at 50 MHz (`-DT5CL2`):
  1. Waits through the real 200 µs power-up & init sequence, then checks all 15 `cfg_*` default readbacks.
  2. Single-word write/read and open-page same-row hits (`col 0x00, 0x01, 0x7F, 0xFF`).
  3. All 6 byte/halfword `wmask` patterns (`0001`, `0010`, `0100`, `1000`, `0011`, `1100`) verifying `DQM`.
  4. Multi-bank concurrent open rows (Banks 0–3) and same-bank row conflicts (`R010 → R1ABC → R000`).
  5. Runtime `MRS` pulse while banks are open + closed-page policy (`KEEP_OPEN = 0`).
  6. Accelerated `tREFI = 10` forcing refreshes under continuous traffic without data loss.
  7. All 8 chips (`ch = 0..7`) concurrent open-row interleaving & chip-select isolation.
  8. `burst4` 4-word reads (open-page hit, row-conflict, and closed-page), explicitly asserting exact `(2, 2, 2)` cycle inter-beat spacing even after `valid` drops on beat 0.
  9. Checks `timing_errors == 0` across **all 8** SDRAM models (verifying every AC timing & JEDEC protocol rule).
- **`formal/sdram_ctrl.sby`** (`make formal`): unbounded `abc pdr` (`prove_c0b0`, `prove_c7b3`) + depth-100 `bmc` proving JEDEC command timing (`tRP`/`tRCD`/`tRAS`/`tRC`/`tWR`/`tRFC`), bank-state legality, refresh cadence, and credit invariants.
- **`tb/prog_sdram_tb.sv`, `tb/chip_e2e_tb.sv`, `tb/chip_gls_tb.sv`:** Full-chip runs against SDR SDRAM models (checking `timing_errors == 0`).

---

## 6. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.u_sdram_ctrl.*` alongside external pad wires `chip_e2e_tb.sdram_ba`, `sdram_addr`, `sdram_rasn`, `sdram_casn`, `sdram_wen`, `sdram_dq`:

- **Bank-striped row miss → open-row hits → row change (`370.04 – 382.09 µs`):**
  1. At `370.04 µs` (`sw x8, 0x400(x0)`), all 4 cores miss on row 1 in their private banks (`sdram_ba = 0..3`), issuing `ACTIVATE` + `WRITE` (`BL=2`, two 16-bit halfwords per 32-bit word).
  2. Between `372.09 – 376.99 µs` (`0x404..0x40C`), row 1 stays open (keep-open policy), so subsequent `sw` and `lw` issue `WRITE`/`READ` directly with no `PRECHARGE`/`ACTIVATE`.
  3. At `379.84 µs` (`sw x23, 0(x25)` at `0x1000` = row 4), watch `u_sdram_ctrl` issue `PRECHARGE` on row 1, wait `tRP`, `ACTIVATE` row 4, and `WRITE`.
- **Periodic `AUTO-REFRESH` (`357.61`, `361.76`, `365.66`, `369.56`, `373.46 µs`…):** Watch `ref_credit` decrement `1 → 0` every `3.9 µs` (`156` cycles at 40 MHz) without violating any `W9825G6KH` AC timing checks.
- *(Optional)* Pass `+VCD_FULL` to also view the 200 µs power-up `PRECHARGE ALL` + `AUTO-REFRESH` + `LMR` sequence.
