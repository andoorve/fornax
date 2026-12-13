# `lsu.sv` — Load / Store Unit

**Source file:** `src/lsu.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. Purpose

`lsu.sv` executes every memory instruction for one core across three destinations:
1. **Private Scratchpad (`req_scratchpad == 1`):** 1-cycle stores (`SBS`/`SHS`/`SWS`) and 3-cycle loads (`LBS`/`LHS`/`LWS`/`LBUS`/`LHUS`) to the 2× TDM scratchpad.
2. **SDRAM (`req_scratchpad == 0 && req_addr[31:28] != 4'hF`):** Variable-latency loads/stores routed through `datapath.sv`'s 5-port SDRAM arbiter.
3. **NET MMIO Window (`req_scratchpad == 0 && req_addr[31:28] == 4'hF`):** Flagged with `sdram_is_net = 1` so `datapath.sv` diverts it to the NET arbiter instead of SDRAM.

---

## 2. Schematic & FSM

```
  From Core (backend + ctlpath)
  req_valid, req_store, req_scratchpad, req_ldtype, req_addr, req_wdata
        │
        ├──► Byte/Halfword Store Steering (req_store_wmask, req_store_wdata)
        │         │
        │         ├──► Scratchpad Port (sp_addr, sp_we=sp_store_1cyc, sp_wmask, sp_wdata)
        │         │                               ▲ sp_rdata
        │         └──► Registered Op Latch (op_*) │
        │                 │                       │
        │                 ▼                       │
        │         SDRAM / NET Port                │
        │         sdram_valid, sdram_is_net,      │
        │         sdram_addr, sdram_din/wmask     │
        │                 │                       │
        │          sdram_dout -> rdata_q ─────────┼──► raw_rdata (sp_rdata vs rdata_q)
        │                                         │        │
        │                                         │        ▼
        │                                         │  Load Slice & Sign/Zero Extend
        │                                         │  (LB/LH/LW/LBU/LHU) -> resp_data
        └─────────────────────────────────────────┘

  FSM Transitions:
                  req_valid & sp & store (sp_store_1cyc=1, resp_valid=1)
                 ┌──────┐
                 │      ▼
             ┌───┴────────┐  req_valid & !sp    ┌─────────┐  sdram_ready  ┌────────┐
     rst ───►│   S_IDLE   ├────────────────────►│  S_MEM  ├──────────────►│ S_RESP │
             └─▲────────┬─┘                     └─────────┘               │(resp_  │
               │        │ req_valid & sp & !store                         │valid=1)│
               │        ▼                       ┌──────────┐    1 cyc     │        │
               │        └──────────────────────►│ S_SPWAIT ├─────────────►│        │
               │                                └──────────┘              └───┬────┘
               └──────────────────────────────────────────────────────────────┘
                                                  1 cyc
```

---

## 3. Timing Contracts & Subtle Details

### 3.1 1-Cycle Scratchpad Store vs 3-Cycle Scratchpad Load

```systemverilog
assign sp_store_1cyc = req_valid && (state == S_IDLE) && req_scratchpad && req_store;
assign sp_addr       = (state == S_IDLE) ? req_addr[SP_ADDR_W+1:2] : op_addr[SP_ADDR_W+1:2];
assign sp_we         = sp_store_1cyc;
assign resp_valid    = (state == S_RESP) || sp_store_1cyc;
```

- **Scratchpad store (`1 cycle`):** In `S_IDLE`, `sp_we = 1` and `resp_valid = 1` assert combinationally. On `posedge clk`, `scratchpad.sv`'s input pipeline captures `{sp_addr, sp_we, sp_wmask, sp_wdata}` and executes the write in the next TDM phase, while the core immediately retires the store!
- **Scratchpad load (`3 cycles`):**
  1. Cycle 1 (`S_IDLE`): `sp_addr` is driven; `scratchpad`'s input register captures it on `posedge clk` as `lsu` enters `S_SPWAIT`.
  2. Cycle 2 (`S_SPWAIT`): The 2× TDM SRAM performs the read and captures `sram_rdata` into `rdata0_hold`/`rdata1_hold`; `lsu` enters `S_RESP`.
  3. Cycle 3 (`S_RESP`): `raw_rdata = sp_rdata` reads the stable hold register, slices/extends into `resp_data`, and asserts `resp_valid = 1` for register-file writeback.
- **0-gap `SWS → LWS` hazard freedom:** Because both store and load pass through the exact same `clk_cpu` input register inside `scratchpad.sv` in order, a `SWS` on cycle N commits into the SRAM during cycle N+1's TDM slot — strictly *before* a back-to-back `LWS` issued on cycle N+1 reads that same row during cycle N+2's TDM slot!

### 3.2 Byte / Halfword Steering & Load Extension

- **Stores:**
  - `SB`/`SBS`: `wmask = 4'b0001 << req_addr[1:0]`, `wdata = {4{req_wdata[7:0]}}`.
  - `SH`/`SHS`: `wmask = req_addr[1] ? 4'b1100 : 4'b0011`, `wdata = {2{req_wdata[15:0]}}`.
  - `SW`/`SWS`: `wmask = 4'b1111`, `wdata = req_wdata`.
- **Loads:** In `S_RESP`, `load_ext` extracts byte `op_addr[1:0]` (`LB`/`LBU`) or halfword `op_addr[1]` (`LH`/`LHU`) and sign- or zero-extends to 32 bits.

### 3.3 NET Window Classification

```systemverilog
op_is_net <= !req_scratchpad && (req_addr[31:28] == 4'hF);
```
Because `op_is_net` is qualified by `!req_scratchpad`, a scratchpad access whose upper address bits happen to be `4'hF` still goes strictly to scratchpad and never sets `sdram_is_net`.

---

## 4. Verification

- **`tb/lsu_tb.sv`** instantiates **two `lsu` units** (Even Port 0 and Odd Port 1) sharing a real `scratchpad #(.ROWS(512), .TDM_DUAL(1))` with the exact `datapath.sv` clock/TDM-phase topology and a 4-cycle SDRAM responder:
  1. **SDRAM sub-word ops:** `LW`, `LB`/`LBU` on all 4 byte lanes, `LH`/`LHU` low/high, `SW`, `SB` on all 4 byte lanes, `SH` low/high — verifying exact single-transaction count per op (`sd_tx_cnt == tx_before + 1`) and exact latency.
  2. **Scratchpad 0-gap back-to-back `SWS → LWS`:** Verifies exact **1-cycle store** and **3-cycle load** latency at the real writeback `posedge clk` on both Port 0 and Port 1, port isolation, and `LBS`/`LBUS`/`LHS`/`LHUS`/`SBS`/`SHS`.
  3. **Concurrent cross-port TDM stress:** Port 0 streams `SWS` every single cycle while Port 1 executes `LWS` (and vice versa).
  4. **`sdram_is_net` decode:** Verifies `1` for `0xF000_0020` non-SP load, `0` for normal SDRAM load, and `0` for `0xF000_0020` scratchpad load.

---

## 5. Waveform Tour (`tb/walkthrough.vcd`)

Generate the shared E2E waveform via [walkthrough.md](walkthrough.md#1-generate-the-shared-e2e-waveform-tbwalkthroughvcd) and inspect `chip_e2e_tb.dut.u_datapath.gen_core[0].u_lsu.*`:

- **1-cycle SMEM store & 3-cycle b2b load (`362.14 – 363.59 µs`):** `sws x3, 32(x0)` asserts `sp_store_1cyc = 1` at `362.19 µs` without leaving `S_IDLE (0)`. The immediately following `lws x8, 32(x0)` steps `state: 0 → 3 (S_SPWAIT) → 2 (S_RESP) → 0` (`362.34 – 362.44 µs`). Repeat for `sbs` (`363.19 µs`) + `lbus` (`363.34 – 363.44 µs`, unsigned byte-2 extract `0x0000_00A0`).
- **SDRAM path (`370.04 – 382.09 µs`):** `sw`/`lw` to `0x400..0x1000` hold `state = 1 (S_MEM)` with `sdram_is_net = 0` until the 5-port arbiter returns `sdram_ready`.
- **NET MMIO diversion (`382.14 – 391.14 µs`):** `lw`/`sw` to `0xF000_0000` (`NET_ID` / `NET_TX_DATA`) enter `S_MEM` with `sdram_is_net = 1`, routing into `u_datapath.net_req_valid` instead of SDRAM.
