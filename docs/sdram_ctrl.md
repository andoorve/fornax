# `sdram_ctrl.sv` — 16-Bit SDR SDRAM Controller

**Source file:** `src/sdram_ctrl.sv`
**Clock domain:** `clk` (2× external clock, 40 MHz / 25 ns; `dq_negedge` samples `sdram_dq_in` on `negedge clk`; `sdram_clk = ~clk`)

---

## 1. The Big Idea

`sdram_ctrl.sv` connects Fornax's 32-bit `valid`/`ready` memory bus to up to **8 × 16-bit SDR SDRAM chips** (`W9825G6KH-5`, 32 MB/chip = **256 MB total**) over a shared 16-bit `DQ` bus + 3-bit chip-select ID (`sdram_cs_id` → external 3-to-8 decoder). Because SDR SDRAM is 16 bits wide with `BL = 2`, every 32-bit word transfers as two 16-bit halfwords (`READ_L`/`READ_H` or `WRITE_L`/`WRITE_H`) with per-byte `DQM[1:0]`, backed by **32 open-row trackers**, a **credit-based auto-refresh scheduler**, and a **pipelined 4-word `burst4` read injector**.

---

## 2. Parameters & Port Interface

| Parameter | Default | Meaning |
|---|---|---|
| `SDRAM_CLK_FREQ` / `SDRAM_MIN_CLK_FREQ` | `40` / `20` | Fastest MHz (sizes min-wait counters with ceiling div) / Slowest MHz (sizes `tREFI` with floor div = `156` cyc) |
| `TRP_NS` / `TRCD_NS` / `TCH_NS` / `TRFC_NS` / `TREFI_NS` | `15 / 15 / 2 / 66 / 7800` | JEDEC AC timings (`CAS = 3'd2`, `TWR_CYC_DFLT = 2`) |
| `REF_CREDITS_MAX` / `FORCE` / `SOFT` | `8 / 4 / 1` | Credit refresh thresholds |
| `KEEP_OPEN_DFLT` / `READ_NEGEDGE_DFLT` / `READ_EXTRA_CYC_DFLT` | `1 / 1 / 0` | Open-page policy, `negedge clk` DQ capture, extra CAS delay |
| `INIT_WAIT_CYC` | `0` | `0` = `200 * SDRAM_CLK_FREQ` (`8000` cyc @ 40 MHz); nonzero overrides for fast sim/formal |

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk` | — | 2× clock & synchronous active-low reset |
| `addr`, `din`, `wmask`, `valid`, `burst4` | in | 28/32/4/1/1 | `clk` | — | Byte addr (`[1:0]` unused), write data, byte mask (`0000`=read), request, 4-word read burst |
| `dout`, `ready`, `init_done` | out | 32 / 1 / 1 | `clk` | `0` | Read word, 1-`clk` completion pulse (4 pulses on `burst4`), init done |
| `cfg_wr/rd/addr/wdata/rdata/done` | in/out | 1/1/6/32/32/1 | `clk` | `0` | Runtime config register bus (`0x00..0x11`, tied off in `chip_core.sv`) |
| `sdram_clk/cke/csn/rasn/casn/wen/cs_id/ba/addr/dqm/dq_*` | out/in | — | `clk`/`~clk` | `NOP` | External JEDEC SDR SDRAM pins |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/sdram_ctrl.sv`)

### 3.1 Address Decode, 180° Clocking & Partitioned 32-Bank Hit Logic

```systemverilog
  assign col_ap = {3'b001, 1'b0, addr[9:2], 1'b0};   // A10=1 (auto-precharge), A9=0, A0=0 (BL=2)
  assign col_ko = {3'b000, 1'b0, addr[9:2], 1'b0};   // A10=0 (keep open),      A9=0, A0=0 (BL=2)
  assign sdram_clk = ~clk;
  always_ff @(negedge clk) dq_negedge <= sdram_dq_in;
  assign dq_rd = cap_read_negedge ? dq_negedge : sdram_dq_in;

  assign cur_chip_w = addr[27:25];
  assign cur_bank_w = addr[22:21];
  assign cur_row_w  = {addr[24:23], addr[20:10]};

  for (gb = 0; gb < 4; gb++) begin : gen_bank_hit
    (* keep *) logic [12:0] open_row_b;
    assign open_row_b            = open_row[{cur_chip_w, gb[1:0]}];
    assign bank_open_by_bank[gb] = bank_open_valid[{cur_chip_w, gb[1:0]}];
    assign row_match_by_bank[gb] = bank_open_by_bank[gb] && (open_row_b == cur_row_w);
  end
  assign cur_bank_open = bank_open_by_bank[cur_bank_w];
  assign same_row_hit  = row_match_by_bank[cur_bank_w];
```
- **Why `A[9] = 0` in `col_ap`/`col_ko`:** 9-bit-column chips (`W9825G6KH`) ignore `A[9]`, while 10-bit-column parts use it; forcing `0` prevents row bit `addr[10]` from ever leaking into `A[9]`.
- **Why `dq_negedge` samples on `negedge clk`:** Since `sdram_clk = ~clk`, the SDRAM launches read data after `negedge clk` (`posedge sdram_clk`). Sampling on the *next* `negedge clk` gives a full 25 ns cycle of round-trip flight + `tAC` margin.
- **Why `(* keep *)` partitions the 32-to-1 lookup into four 8-to-1 bank muxes:** Stops Yosys from merging `cur_bank_w` into the 13-bit comparator tree before the final 4-to-1 bank select, keeping `IDLE` timing well under 25 ns.

### 3.2 Continuous Credit-Based Refresh Timer (`always_comb`)

```systemverilog
  ref_credit_nxt = ref_credit;
  if (ref_timer <= 16'd1) begin
    ref_timer_nxt = tim_trefi_cyc;
    if (ref_credit < ref_credits_max) ref_credit_nxt = ref_credit + 1'b1;
  end else begin
    ref_timer_nxt = ref_timer - 1'b1;
  end
```
- **Why `ref_timer` NEVER pauses during `PRE_ALL`/`REFRESH`:** Pausing the timer during refresh would cause the average refresh period to drift past 7.8 µs at 20 MHz. And if `ref_timer == 1` on the exact cycle `REFRESH` finishes chip 7, `ref_credit_nxt` increments here and then immediately decrements in `REFRESH` — canceling cleanly without losing a credit!
- At the end of `INIT_MRS` (`chip_cnt == 7`), `ref_credit_nxt = 4'd0; ref_timer_nxt = tim_trefi_cyc;` discards init-period ticks so `init_done` is not followed by back-to-back refresh bursts.

### 3.3 `IDLE` Dispatch & Fused Row-Conflict Precharge

```systemverilog
  IDLE: begin
    ...
    end else if (ref_credit >= ref_force_thresh ||
                (ref_credit >= ref_soft_thresh && !(valid && !ready))) begin
      chip_cnt_nxt = 3'd0;
      if (bank_open_valid != '0) begin ret_state_nxt = REFRESH; state_nxt = PRE_ALL; end
      else state_nxt = REFRESH;
    end else if (valid && !ready) begin
      ba_nxt        = cur_bank_w;
      cs_id_nxt     = cur_chip_w;
      wait_cnt_nxt  = tim_trp_cyc;    // pre-loaded unconditionally!
      ret_state_nxt = ACTIVATE;       // pre-loaded unconditionally!
      if (pol_keep_open) begin
        if (same_row_hit)      state_nxt = (wmask == 4'b0000) ? READ_CMD : WRITE_L;
        else if (cur_bank_open) begin
          command_nxt = CMD_PRE; saddr_nxt[10] = 1'b0; state_nxt = WAIT_STATE;
        end else               state_nxt = ACTIVATE;
      end else                 state_nxt = ACTIVATE;
    end
  end
```
- **Priority order in `IDLE`:** `ctl_reinit_pulse > ctl_mrs_pulse > forced/soft refresh > valid && !ready`.
- **Why `wait_cnt_nxt = tim_trp_cyc` and `ret_state_nxt = ACTIVATE` are pre-loaded unconditionally:** They are *only* consumed if `IDLE` enters `WAIT_STATE` (row-conflict `CMD_PRE`). If `IDLE` instead goes to `READ_CMD`, `WRITE_L`, or `ACTIVATE`, those states overwrite `wait_cnt_nxt`/`ret_state_nxt` before entering `WAIT_STATE`! This removes `same_row_hit` from the 16-bit `wait_cnt` timing cone and saves 1 full cycle by fusing `PRE_BANK` into `IDLE`.

### 3.4 `READ_CMD`/`READ_L`/`READ_H`, `WRITE_L`/`WRITE_H`, `WAIT_STATE` & Sideband `burst4` Injector

```systemverilog
  READ_CMD: begin
    command_nxt      = CMD_READ;  dqm_nxt = 2'b00;
    saddr_nxt        = burst4 ? {3'b000, 1'b0, addr[9:4], 3'b000} : (pol_keep_open ? col_ko : col_ap);
    rd_beat_cnt_nxt  = 2'd0;
    cmd_beat_cnt_nxt = burst4 ? 2'd1 : 2'd0;
    cmd_phase_nxt    = 1'b0;
    wait_cnt_nxt     = 16'(cap_cas_lat) + 16'(cap_read_extra_cyc);
    ret_state_nxt    = READ_L;
    state_nxt        = WAIT_STATE;
  end
  ...
  // At bottom of always_comb (runs CONCURRENTLY with WAIT_STATE / READ_L / READ_H!):
  if (cmd_beat_cnt != 2'd0) begin
    if (!cmd_phase) cmd_phase_nxt = 1'b1;
    else begin
      command_nxt      = CMD_READ;
      dqm_nxt          = 2'b00;
      ba_nxt           = cur_bank_w;
      cs_id_nxt        = cur_chip_w;
      saddr_nxt        = {2'b00, (!pol_keep_open && (cmd_beat_cnt == 2'd3)),
                          1'b0, addr[9:4], cmd_beat_cnt, 1'b0};
      cmd_phase_nxt    = 1'b0;
      cmd_beat_cnt_nxt = cmd_beat_cnt + 2'd1;
    end
  end
```
- **Why the sideband injector sits at the bottom of `always_comb`:** While the main FSM counts down `CAS` in `WAIT_STATE` and captures halfwords in `READ_L`/`READ_H`, `cmd_phase` toggles `0 → 1` every 2 cycles and overrides `command_nxt = CMD_READ` for words 1, 2, 3 (automatically setting `A10 = 1` on beat 3 if `pol_keep_open == 0`)!
- In `READ_H`, `if (burst4 && rd_beat_cnt != 2'd3)` pulses `ready_nxt = 1` and loops straight back to `READ_L` — delivering 4 consecutive 32-bit words spaced **exactly `(2, 2, 2)` `clk` cycles apart**!
- In `WRITE_L`/`WRITE_H`, `dqm_nxt = ~wmask[1:0]` then `~wmask[3:2]`, `oe_nxt = 1`, and `WAIT_STATE` waits `tWR` (open-page) or `tDAL = tWR + tRP` (closed-page) before pulsing `ready` via `update_ready`.

---

## 4. Deep Cycle-by-Cycle Worked Traces

### Trace 1: Row-Conflict Write (`pol_keep_open = 1`, `tRP = tRCD = tWR = 2`)
1. **T0 (`IDLE`):** Row 1 open, write targets Row 4 (`same_row_hit = 0, cur_bank_open = 1`) → issues `CMD_PRE (A10=0)`, jumps to `WAIT_STATE` (`wait_cnt=2, ret=ACTIVATE`).
2. **T1–T2 (`WAIT_STATE`):** `CMD_NOP` for `tRP`, then enters `ACTIVATE`.
3. **T3 (`ACTIVATE`):** Issues `CMD_ACT (Row 4)`, updates `open_row[chip,bank] <= 4`, enters `WAIT_STATE` (`wait_cnt=2, ret=WRITE_L`).
4. **T4–T5 (`WAIT_STATE`):** `CMD_NOP` for `tRCD`, then enters `WRITE_L`.
5. **T6 (`WRITE_L`):** `CMD_WRITE`, `dq = din[15:0]`, `dqm = ~wmask[1:0]`, `oe = 1` → `WRITE_H`.
6. **T7 (`WRITE_H`):** `CMD_NOP`, `dq = din[31:16]`, `dqm = ~wmask[3:2]`, `oe = 1`, `update_ready = 1` → `WAIT_STATE` (`wait_cnt=2, ret=IDLE`).
7. **T8–T9 (`WAIT_STATE`):** Counts down `tWR`, pulses **`ready <= 1`** at T9, returns to `IDLE`!

### Trace 2: Pipelined 4-Word `burst4` Read (Open-Row Hit, `CAS = 2`)
```
  clk (2x)     :  T0        T1        T2        T3        T4        T5        T6        T7        T8        T9        T10
  state        :  READ_CMD  WAIT(2)   WAIT(1)   READ_L    READ_H    READ_L    READ_H    READ_L    READ_H    READ_L    READ_H
  command      :  READ(w0)  NOP       READ(w1)  NOP       READ(w2)  NOP       READ(w3)  NOP       NOP       NOP       NOP
  cmd_beat_cnt :  0 -> 1    1(ph0->1) 1->2(ph0) 2(ph0->1) 2->3(ph0) 3(ph0->1) 3->0(ph0) 0         0         0         0
  dq_rd (in)   :  —         —         —         w0[15:0]  w0[31:16] w1[15:0]  w1[31:16] w2[15:0]  w2[31:16] w3[15:0]  w3[31:16]
  ready (out)  :  0         0         0         0         1 (w0!)   0         1 (w1!)   0         1 (w2!)   0         1 (w3!)
```

---

## 5. Verification & Waveform Tour

- **`tb/sdram_ctrl_tb.sv`**: 8 × 16-bit SDR SDRAM models behind a 3:8 decoder at 50 MHz (`-DT5CL2`): 200 µs init, all 15 `cfg_*` readbacks, open-page hits, all 6 `wmask`/`DQM` patterns, 4-bank interleaving, row conflicts, runtime `MRS` + closed-page mode, `tREFI = 10` refresh stress, all 8 chips, `burst4` exact `(2,2,2)` spacing, and `timing_errors == 0` across all 8 chips.
- **`formal/sdram_ctrl.sby`**: Unbounded `abc pdr` (`prove_c0b0`, `prove_c7b3`) + depth-100 `bmc` proving JEDEC AC timing, bank-state legality, and refresh cadence.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.u_sdram_ctrl.*` alongside external pad wires `sdram_ba/addr/rasn/casn/wen/dq`:
- **Row miss → open-row hits → row change (`370.04 – 382.09 µs`):** Row-1 `ACTIVATE`+`WRITE` (`370.04 µs`), open-row hits (`372.09–376.99 µs`), row-4 `PRECHARGE`+`ACTIVATE` (`379.84 µs`).
- **Periodic `AUTO-REFRESH` (`357.61`, `361.76`, `365.66`…):** `ref_credit` decrements `1 → 0` every `3.9 µs` (`156` cycles @ 40 MHz) with zero AC timing errors.
