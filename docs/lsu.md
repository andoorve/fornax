# `lsu.sv` — Load / Store Unit

**Source file:** `src/lsu.sv`
**Clock domain:** `clk` (`clk_cpu`, 1×)

---

## 1. The Big Idea

Each of the 4 cores has one `lsu.sv` that executes every memory instruction (`LOAD`/`STORE` and custom `LOAD_S`/`STORE_S`) and routes it to one of three destinations:
1. **Private Scratchpad (`req_scratchpad == 1`):** 1-cycle stores (`SBS`/`SHS`/`SWS`) and 3-cycle loads (`LBS`/`LHS`/`LWS`/`LBUS`/`LHUS`) to the 2× TDM `scratchpad.sv`.
2. **Private SDRAM Bank (`req_scratchpad == 0 && req_addr[31:28] != 4'hF`):** Variable-latency loads/stores routed through `datapath.sv`'s 5-port SDRAM arbiter (`bank = core_id`).
3. **Off-Chip Network MMIO (`req_scratchpad == 0 && req_addr[31:28] == 4'hF`):** Tagged with `sdram_is_net = 1` so `datapath.sv` diverts the transaction to `net_ni.sv` instead of SDRAM.

---

## 2. Parameters & Port Interface

| Parameter | Default | Production (`datapath.sv`) | Notes |
|---|---|---|---|
| `ADDR_WIDTH` / `DATA_WIDTH` | `32` / `32` | `32` / `32` | RV32 effective address & word width |
| `MEM_ADDR_W` | `28` | `26` (`CORE_MEM_W`) | Local byte address width forwarded to SDRAM/NET arbiters |
| `SP_ADDR_W` | `9` | `8` (`SP_CORE_ADDR_W`) | Word address width for per-core 256-word (1 KB) scratchpad half |

| Port | Dir | Width | Domain | Reset | Description |
|---|---|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | `clk_cpu` | — | Core clock & synchronous active-low reset |
| `req_valid` | in | 1 | comb | — | From `ctlpath.lsu_req_valid` (`inst_vld_exec & is_mem`) |
| `req_ready`, `busy` | out | 1 each | `clk_cpu` | `1` / `0` | `state == S_IDLE` and `state != S_IDLE` |
| `req_store`, `req_scratchpad`, `req_ldtype` | in | 1 / 1 / 3 | comb | — | Store vs load, scratchpad vs SDRAM/NET, and `funct3` (`B`/`H`/`W`/`BU`/`HU`) |
| `req_addr`, `req_wdata` | in | 32 each | comb | — | Effective address (`alu_result`) and store value (`rd2`) |
| `resp_valid`, `resp_load`, `resp_data` | out | 1 / 1 / 32 | comb/`clk_cpu` | `0` | 1-cycle retire pulse, load flag, and sign/zero-extended load word |
| `sdram_addr`, `sdram_valid`, `sdram_is_net`, `sdram_din`, `sdram_wmask` | out | 26/1/1/32/4 | `clk_cpu` | `0` | Registered SDRAM/NET request outputs |
| `sdram_dout`, `sdram_ready` | in | 32 / 1 | `clk_cpu` | — | Read data and completion pulse from SDRAM or NET arbiter |
| `sp_addr`, `sp_we`, `sp_wmask`, `sp_wdata` | out | 8/1/4/32 | comb/`clk_cpu` | `0` | Scratchpad port (captured by `scratchpad.sv`'s 1× input pipeline) |
| `sp_rdata` | in | 32 | `clk_2x` hold | — | Stable read data from `scratchpad.sv`'s `rdata0_hold`/`rdata1_hold` |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/lsu.sv`)

### 3.1 The 1-Cycle Scratchpad Store Fast Path (`sp_store_1cyc`)

```systemverilog
  assign sp_store_1cyc = req_valid && (state == S_IDLE) && req_scratchpad && req_store;
  assign req_ready     = (state == S_IDLE);
  assign busy          = (state != S_IDLE);
```
- **What happens:** When a scratchpad store (`SBS`/`SHS`/`SWS`) arrives while `state == S_IDLE`, `sp_store_1cyc` goes `1` immediately in that very cycle.
- **Why `req_valid` MUST qualify `sp_store_1cyc`:** Suppose Core 0 retires a 1-cycle `SWS` ahead of a slower cohort peer. On the next cycle, `datapath.sv` sets `lane_done_q[0] = 1`, which drops `inst_vld_exec[0] = 0`, which drops `req_valid = 0`. Without `req_valid` in `sp_store_1cyc`, `sp_we` would keep firing on every wait cycle!
- **Why `ctlpath.sv` does NOT gate `req_valid` by `~resp_valid`:** Because `resp_valid = (state == S_RESP) || sp_store_1cyc`, gating `req_valid` by `~resp_valid` would create a zero-delay combinational loop (`req_valid → sp_store_1cyc → resp_valid → ~req_valid`).

### 3.2 Store Byte-Lane Steering (`req_store_wmask`, `req_store_wdata`)

```systemverilog
  always_comb begin
    case (req_ldtype)
      `F3_STORE_B: begin
        req_store_wmask = 4'b0001 << req_addr[1:0];
        req_store_wdata = {4{req_wdata[7:0]}};
      end
      `F3_STORE_H: begin
        req_store_wmask = req_addr[1] ? 4'b1100 : 4'b0011;
        req_store_wdata = {2{req_wdata[15:0]}};
      end
      default: begin
        req_store_wmask = 4'b1111;
        req_store_wdata = req_wdata;
      end
    endcase
  end
```
- **Why replicate instead of shifting `req_wdata`?** Replicating `{4{req_wdata[7:0]}}` (for `SB`/`SBS`) and `{2{req_wdata[15:0]}}` (for `SH`/`SHS`) is pure wiring (zero gates!) and puts the store byte/halfword into the exact target lane selected by `req_store_wmask` — working identically for both `scratchpad` and `sdram_ctrl` (`DQM`).

### 3.3 Registered SDRAM Outputs vs Combinational Scratchpad Outputs

```systemverilog
  assign sdram_valid  = op_sd_valid;
  assign sdram_is_net = op_is_net;
  assign sdram_addr   = op_addr[MEM_ADDR_W-1:0];
  assign sdram_wmask  = op_wmask;
  assign sdram_din    = op_wdata;

  assign sp_addr     = (state == S_IDLE) ? req_addr[SP_ADDR_W+1:2] : op_addr[SP_ADDR_W+1:2];
  assign sp_we       = sp_store_1cyc;
  assign sp_wmask    = req_store_wmask;
  assign sp_wdata    = req_store_wdata;
```
- **SDRAM/NET outputs are registered flip-flops (`op_*`):** Breaks the combinational timing path from `register_file → alu` into `datapath.sv`'s 5-port SDRAM arbiter and 4-core NET arbiter.
- **Scratchpad outputs drive directly in `S_IDLE`:** Because `scratchpad.sv` already has its own `clk_cpu` input pipeline (`addr0_q/1_q`), driving `sp_addr = req_addr[SP_ADDR_W+1:2]` directly in `S_IDLE` saves a full cycle on both stores (1 cyc total) and loads (3 cyc total). Once in `S_SPWAIT`/`S_RESP`, `sp_addr` holds `op_addr[SP_ADDR_W+1:2]` cleanly.

### 3.4 Load Extraction & Sign/Zero Extension (`raw_rdata` → `load_ext`)

```systemverilog
  assign raw_rdata = op_scratchpad ? sp_rdata : rdata_q;
  ...
  assign resp_valid = (state == S_RESP) || sp_store_1cyc;
  assign resp_load  = (state == S_IDLE) ? !req_store : !op_store;
  assign resp_data  = ((state == S_IDLE) || op_store) ? 32'd0 : load_ext;
```
- In `S_RESP`, `raw_rdata` picks `sp_rdata` (the stable `scratchpad` hold register) for scratchpad loads or `rdata_q` (captured when `sdram_ready` pulsed in `S_MEM`) for SDRAM/NET loads.
- `load_ext` slices byte `op_addr[1:0]` (`F3_LOAD_B`/`BU`) or halfword `op_addr[1]` (`F3_LOAD_H`/`HU`) and sign- or zero-extends to 32 bits.

### 3.5 The 4-State FSM (`always_ff`)

```systemverilog
      case (state)
        S_IDLE: begin
          if (req_valid && !(req_scratchpad && req_store)) begin
            op_store      <= req_store;
            op_scratchpad <= req_scratchpad;
            op_sd_valid   <= !req_scratchpad;
            op_is_net     <= !req_scratchpad && (req_addr[31:28] == 4'hF);
            op_ldtype     <= req_ldtype;
            op_addr       <= req_addr;
            op_wmask      <= req_store ? req_store_wmask : 4'b0000;
            op_wdata      <= req_store ? req_store_wdata : {DATA_WIDTH{1'b0}};
            state         <= req_scratchpad ? S_SPWAIT : S_MEM;
          end
        end
        S_MEM: begin
          if (sdram_ready) begin
            op_sd_valid <= 1'b0;
            rdata_q     <= sdram_dout;
            state       <= S_RESP;
          end
        end
        S_SPWAIT: state <= S_RESP;
        S_RESP:   state <= S_IDLE;
```
- Notice `!(req_scratchpad && req_store)`: 1-cycle scratchpad stores **never leave `S_IDLE`** and never overwrite `op_*`!
- Notice `!req_scratchpad && (req_addr[31:28] == 4'hF)`: a scratchpad instruction whose upper address nibble happens to be `4'hF` still routes strictly to scratchpad (`op_is_net <= 0`, `op_sd_valid <= 0`).
- Notice `op_wmask <= req_store ? req_store_wmask : 4'b0000`: `sdram_ctrl.sv` uses `wmask == 4'b0000` to mean **READ**, so loads must always drive `op_wmask = 4'b0000`.

---

## 4. Deep Cycle-by-Cycle Worked Traces

### Trace 1: `sbs` + `lbus` Byte-Lane Steering & Extraction
Suppose `x9 = 32'h0000_00A0` and scratchpad word 8 (`0x20`) holds `32'h0000_1010`:
- **T0 (`sbs x9, 34(x0)` → `req_addr = 0x22`, `req_addr[1:0] = 2'd2`):**
  - `req_store_wmask = 4'b0001 << 2 = 4'b0100`; `req_store_wdata = 32'hA0A0_A0A0`.
  - `sp_store_1cyc = 1` → `sp_we = 1`, `resp_valid = 1`; `state` stays `S_IDLE`; `sbs` retires at T0→T1!
- **T1 (`lbus x10, 34(x0)`):** `state` transitions `S_IDLE → S_SPWAIT`; latches `op_addr = 0x22, op_ldtype = F3_LOAD_BU, op_scratchpad = 1`; `sp_addr = 8` captured by `scratchpad` at T1→T2.
- **T2 (`S_SPWAIT`):** `scratchpad` reads word 8 (`0x00A0_1010`, already written during T1!) into `rdata0_hold`/`rdata1_hold`; `state` transitions `S_SPWAIT → S_RESP`.
- **T3 (`S_RESP`):** `raw_rdata = sp_rdata = 0x00A0_1010`; `op_addr[1:0] == 2'd2` extracts `raw_rdata[23:16] = 8'hA0`; `F3_LOAD_BU` zero-extends → `resp_data = 32'h0000_00A0`, `resp_valid = 1` → `x10` writes at T3→T4, `state → S_IDLE`!

### Trace 2: SDRAM / NET Load (`LW` to `0x400` or `0xF000_0000`)
- **T0 (`S_IDLE`):** `req_valid = 1, req_scratchpad = 0` → latches `op_sd_valid <= 1`, `op_is_net <= (addr[31:28] == 4'hF)`, `op_wmask <= 4'b0000`, `state <= S_MEM`.
- **T1..Tk (`S_MEM`):** `sdram_valid = 1` held steady until arbiter returns `sdram_ready = 1` at `Tk`, capturing `rdata_q <= sdram_dout`, clearing `op_sd_valid <= 0`, and advancing `state <= S_RESP`.
- **Tk+1 (`S_RESP`):** `raw_rdata = rdata_q`, `resp_valid = 1`, `resp_data = load_ext` → writes `rd` and returns to `S_IDLE`.

---

## 5. Verification & Waveform Tour

- **`tb/lsu_tb.sv`**: Two `lsu` units sharing a real `scratchpad #(.ROWS(512), .TDM_DUAL(1))` + 4-cycle SDRAM responder: all SDRAM sub-word ops across all lanes, 0-gap `SWS → LWS` on both ports, cross-port TDM write-during-read stress, and `sdram_is_net` decode.
- **`formal/lsu_scratchpad.sby`**: Unbounded formal proof of `lsu` + `scratchpad` TDM coherence.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.u_datapath.gen_core[0].u_lsu.*`:
- **1-cycle SMEM store & 3-cycle b2b load (`362.14 – 363.59 µs`):** `sws` asserts `sp_store_1cyc = 1` (`362.19 µs`); `lws` steps `state: 0 → 3 → 2 → 0` (`362.34 – 362.44 µs`); `sbs` (`363.19 µs`) + `lbus` (`363.34 – 363.44 µs`) extracts `0x0000_00A0`.
- **SDRAM (`370.04 – 382.09 µs`) & NET MMIO (`382.14 – 391.14 µs`):** `state = 1 (S_MEM)` with `sdram_is_net = 0` (SDRAM) vs `sdram_is_net = 1` (`0xF000_0000`).
