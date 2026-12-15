# `scratchpad.sv` — 2×-Clocked TDM Dual-Port Scratchpad

**Source file:** `src/scratchpad.sv`
**Clock domains:** `clk` (`clk_cpu`, 1× = 20 MHz, 50 ns) for the input pipeline; `clk_2x` (`clk`, 2× = 40 MHz, 25 ns) for the physical SRAM macro and output hold registers.

---

## 1. The Big Idea

Each of Fornax's 4 cores needs a fast, private **1 KB (`256 × 32b`)** local scratchpad (`OP_LOAD_S` / `OP_STORE_S`) with zero arbitration stalls. However, the GF180MCU SRAM library only provides **single-port** hard macros (`sram512x8m8wm1`).

Instead of placing 4 separate SRAM blocks on die, Fornax pairs cores onto **two** `512 × 32b` single-port SRAM blocks:
- **`SMEM0`**: shared by **Core 0** (Port 0, rows `0..255`, address `{1'b0, sp_addr[7:0]}`) and **Core 1** (Port 1, rows `256..511`, address `{1'b1, sp_addr[7:0]}`).
- **`SMEM1`**: shared by **Core 2** (Port 0, rows `0..255`) and **Core 3** (Port 1, rows `256..511`).

Because the cores run on `clk_cpu` (1×, 50 ns) while the SRAM runs on `clk_2x` (2×, 25 ns), **every single `clk_cpu` cycle contains two `clk_2x` rising edges**:
- On the **first `clk_2x` edge (`clk_div_en == 1`)**, the SRAM services **Port 0** (even core).
- On the **second `clk_2x` edge (`clk_div_en == 0`)**, the SRAM services **Port 1** (odd core).

To both cores, the single-port SRAM behaves like a true conflict-free dual-port memory: both cores can read or write on the exact same `clk_cpu` cycle with zero stalls.

---

## 2. Parameters & Port Interface

| Parameter | Default | Production (`datapath.sv`) | Meaning |
|---|---|---|---|
| `ROWS` | `512` | `512` | Total rows across both cores (`512` → `sram512_sp`, `256` → `sram256_sp`) |
| `ADDR_WIDTH` | `$clog2(ROWS)` | `9` | Bit `[8]` selects the core's half (`0` = even core, `1` = odd core); `[7:0]` = word offset |
| `DATA_WIDTH` | `32` | `32` | Word width (4 byte lanes) |
| `TDM_DUAL` | `0` | `1` | `1` enables 2× TDM dual-port logic; `0` compiles a direct 1× single-port SRAM |

| Port | Dir | Width | Clock Domain | Meaning |
|---|---|---|---|---|
| `clk` | in | 1 | `clk_cpu` (1×) | Captures both ports' incoming LSU requests into the input pipeline (`addr0_q/1_q`, etc.) |
| `clk_2x` | in | 1 | `clk` (2×) | Clocks the physical SRAM macro `u_mem`, `we_d`, and the output hold registers (`rdata0_hold`/`rdata1_hold`) |
| `clk_div_en` | in | 1 | `clk_2x` | Local TDM phase FF from `datapath.sv`: `1` = Port 0 drives SRAM inputs, `0` = Port 1 drives SRAM inputs |
| `hold_clk_div_en` | in | 1 | `clk_2x` | Dedicated local FF replica of `clk_div_en` (identical waveform, separate fanout) selecting which hold register captures `sram_rdata` |
| `rst_n` | in | 1 | sync | Active-low reset; also drives `u_mem` chip enable (`CEN = ~rst_n`) |
| `addr`, `we`, `wmask`, `wdata` | in | 9 / 1 / 4 / 32 | `clk_cpu` | **Port 0** (even core) address, write enable, byte mask, write data |
| `rdata` | out | 32 | `clk_2x` (held) | **Port 0** read data (`rdata0_hold`) |
| `addr1_i`, `we1_i`, `wmask1_i`, `wdata1_i` | in | 9 / 1 / 4 / 32 | `clk_cpu` | **Port 1** (odd core) address, write enable, byte mask, write data |
| `rdata1_o` | out | 32 | `clk_2x` (held) | **Port 1** read data (`rdata1_hold`) |

---

## 3. Block-by-Block Annotated RTL Walkthrough (`src/scratchpad.sv`)

### 3.1 Single-Port Bypass (`TDM_DUAL == 0`)

```systemverilog
    if (TDM_DUAL == 0) begin : g_single_port
      assign sram_clk   = clk;
      assign sram_addr  = addr;
      assign sram_we    = we;
      assign sram_wmask = wmask;
      assign sram_wdata = wdata;
      assign rdata      = sram_rdata;
      assign rdata1_o   = {DATA_WIDTH{1'b0}};
```
- When `TDM_DUAL == 0` (used only in standalone unit tests), all TDM pipeline registers disappear. `u_mem` runs directly on `clk` and serves Port 0 with 1-cycle synchronous read latency; Port 1's output ties to `0`.

### 3.2 Layer 1 — The 1× `clk_cpu` Input Pipeline (`TDM_DUAL == 1`)

```systemverilog
      logic [    ADDR_WIDTH-1:0] addr0_q,  addr1_q;
      logic                      we0_q,    we1_q;
      logic [(DATA_WIDTH/8)-1:0] wmask0_q, wmask1_q;
      logic [    DATA_WIDTH-1:0] wdata0_q, wdata1_q;

      always_ff @(posedge clk) begin
        if (!rst_n) begin
          addr0_q   <= '0; we0_q    <= 1'b0; wmask0_q <= '0; wdata0_q <= '0;
          addr1_q   <= '0; we1_q    <= 1'b0; wmask1_q <= '0; wdata1_q <= '0;
        end else begin
          addr0_q   <= addr;    we0_q    <= we;    wmask0_q <= wmask;    wdata0_q <= wdata;
          addr1_q   <= addr1_i; we1_q    <= we1_i; wmask1_q <= wmask1_i; wdata1_q <= wdata1_i;
        end
      end
```
- **What happens:** On every rising edge of `clk` (`clk_cpu`, 50 ns period), both Port 0 and Port 1 latch their entire LSU request (`addr`, `we`, `wmask`, `wdata`) into local flip-flops sitting physically right next to the SRAM macro.
- **Why this stage exists (40 MHz timing closure):** Core LSUs sit far away from `SMEM0`/`SMEM1` on the die. Without `addr0_q`/`addr1_q`, the combinational path `register_file → alu → lsu → long cross-die wire → 2:1 TDM mux → SRAM setup` would all have to fit inside a single **25 ns `clk_2x` period**. Adding this 1× register gives the cross-die haul the full **50 ns `clk_cpu` period**, leaving only a tiny local 2:1 mux inside the 25 ns `clk_2x` window.
- **Consequence for latency:** Because the LSU request is captured at the end of cycle T0 (`posedge clk`), the physical SRAM does not execute it until cycle T1.
  - For a **store (`SWS`/`SHS`/`SBS`)**, the core does *not* need any return value — once Layer 1 latches `{addr0_q, we0_q=1, wmask0_q, wdata0_q}` at the end of T0, the core immediately retires the store (**1 `clk_cpu` cycle!**), and the SRAM commits the write in the background during T1.
  - For a **load (`LWS`/`LHS`/`LBS`)**, the core *must* wait for the read data to come back through Layers 2 → 3 → 4, which takes **3 `clk_cpu` cycles** (`T0 = S_IDLE` drives `addr`, `T1 = S_SPWAIT` runs the 2× SRAM read + hold capture, `T2 = S_RESP` reads the stable hold register and writes `register_file`).
- **What breaks if you remove `!rst_n` clearing `we0_q`/`we1_q`:** Unknown `X` on `we0_q` right after reset could corrupt SRAM rows on the first `clk_2x` edge.

### 3.3 Layer 2 — The 2× TDM Input Mux

```systemverilog
      assign sram_clk   = clk_2x;
      assign sram_addr  = clk_div_en ? addr0_q  : addr1_q;
      assign sram_we    = clk_div_en ? we0_q    : we1_q;
      assign sram_wmask = clk_div_en ? wmask0_q : wmask1_q;
      assign sram_wdata = clk_div_en ? wdata0_q : wdata1_q;
```
- **What happens:** `clk_div_en` toggles `1 → 0 → 1 → 0` on every `clk_2x` edge.
  - During the first half of each `clk_cpu` cycle (`clk_div_en == 1`), `addr0_q/we0_q/wmask0_q/wdata0_q` (Port 0) drive the SRAM pins.
  - During the second half (`clk_div_en == 0`), `addr1_q/we1_q/wmask1_q/wdata1_q` (Port 1) drive the SRAM pins.
- Because `addr0_q` and `addr1_q` only change on `posedge clk_cpu`, each port's request stays completely steady across its entire 25 ns `clk_2x` slot.

### 3.4 Layer 3 & Layer 4 — The `we_d` Write-Garbage Guard & Output Hold Registers

```systemverilog
      logic we_d;
      always_ff @(posedge clk_2x) begin
        if (!rst_n) we_d <= 1'b0;
        else        we_d <= sram_we;
      end

      always_ff @(posedge clk_2x) begin
        if (!rst_n) begin
          rdata0_hold <= {DATA_WIDTH{1'b0}};
          rdata1_hold <= {DATA_WIDTH{1'b0}};
        end else if (!hold_clk_div_en) begin
          if (!we_d) rdata0_hold <= sram_rdata;
        end else begin
          if (!we_d) rdata1_hold <= sram_rdata;
        end
      end

      assign rdata      = rdata0_hold;
      assign rdata1_o   = rdata1_hold;
```
Walk through **every single piece** of these two `always_ff` blocks:
1. **Why `rdata0_hold` updates when `!hold_clk_div_en` (the opposite of `clk_div_en == 1`):**
   - Port 0's address is driven into `u_mem` when `clk_div_en == 1`, and `u_mem` samples it on that rising `clk_2x` edge.
   - Because synchronous SRAM has **1-`clk_2x`-cycle read latency**, Port 0's read word does not appear on `sram_rdata` until **one `clk_2x` cycle later** — by which time `clk_div_en` (and its replica `hold_clk_div_en`) has flipped to **`0`**!
   - Symmetrically, Port 1's address is sampled when `clk_div_en == 0`, and its read word appears on `sram_rdata` one `clk_2x` cycle later when `hold_clk_div_en == 1`.
2. **Why `we_d` is required:**
   - The physical GF180 `sram512x8m8wm1` macro (and its behavioral wrapper `sram512x8m8wm1_wrapper.sv`) drives **`8'hXX` (undefined)** onto `Q` for 1 `clk_2x` cycle after any write (`sram_we == 1`).
   - Delaying `sram_we` by 1 `clk_2x` cycle (`we_d <= sram_we`) aligns `we_d` **1-to-1** with `sram_rdata`: on any `clk_2x` edge where `sram_rdata` contains write-cycle `XX` garbage, `we_d == 1`!
   - **What breaks if you remove `if (!we_d)`:** Whenever Port 0 performs a `SWS`, on the next `clk_2x` edge (`hold_clk_div_en == 0`), `rdata0_hold` would latch `32'hXXXX_XXXX`! Even worse, if you tried to guard with raw `sram_we` instead of delayed `we_d`, a write on Port 0 (`sram_we=1` at `div=1`) would wrongly block **Port 1's** read capture on that same edge, and then fail to block Port 0's `XX` on the next edge!
3. **Why `hold_clk_div_en` is a separate input port from `clk_div_en`:**
   - Both carry the exact same phase waveform, driven by two explicit `(* keep *) gf180mcu_fd_sc_mcu7t5v0__dffq_4` cells in `datapath.sv`. Separating them prevents one FF from driving both the 46-bit input TDM mux and the 64-FF hold-register enable cone.

### 3.5 Backing SRAM Tiler Instantiation (`ROWS == 512` vs `256`)

```systemverilog
    if (ROWS == 512) begin : g_sp512
      sram512_sp #(.DEPTH(ROWS), .WIDTH(DATA_WIDTH)) u_mem (
          .clk(sram_clk), .rst_n(rst_n), .we(sram_we),
          .wmask(sram_wmask), .addr(sram_addr), .din(sram_wdata), .dout(sram_rdata)
      );
    end else if (ROWS == 256) begin : g_sp256
      ...
    end
```
- Instantiates 4 × `sram512x8m8wm1` tiles (16,384 bits = 2 KB per `scratchpad` instance, 2 instances chip-wide = 8 tiles).

---

## 4. Deep Cycle-by-Cycle Worked Traces

### Trace 1: Port 0 WRITES While Port 1 READS in the Same `clk_cpu` Cycle (`we_d` in Action)

In `clk_cpu` cycle **T0**:
- **Core 0 (Port 0)** executes `SWS` writing `0xAAAA_BBBB` to row `0x010` (`we = 1`). Suppose `rdata0_hold` currently holds `0x1111_2222`.
- **Core 1 (Port 1)** executes `LWS` reading row `0x120` (`we1_i = 0`), which holds `0xDEAD_BEEF` in SRAM.

At the **T0 → T1** `posedge clk_cpu`, Layer 1 latches `addr0_q = 0x010, we0_q = 1, wdata0_q = 0xAAAA_BBBB` and `addr1_q = 0x120, we1_q = 0`. Now follow every `clk_2x` rising edge:

```
  clk_2x edge :     E1 (start of T1)          E2 (midpoint of T1)       E3 (start of T2)
  clk_div_en  :     1  (Port 0's turn)        0  (Port 1's turn)        1  (Port 0's turn)
  ------------+-----------------------------+-------------------------+-------------------------
  BEFORE edge :
    sram_addr :     0x010 (Port 0)            0x120 (Port 1)            (T2's Port 0 addr)
    sram_we   :     1     (WRITE!)            0     (READ!)             (T2's Port 0 we)
    we_d      :     0     (from prior cyc)    1     (from E1's write!)  0  (from E2's read!)
    sram_rdata:     (prior cycle's Q)         32'hXXXX_XXXX (GARBAGE!)  0xDEAD_BEEF (Port 1!)
  ------------+-----------------------------+-------------------------+-------------------------
  AT posedge  :
    u_mem     :     WRITES 0xAAAA_BBBB        READS row 0x120           (starts T2's Port 0)
                    into row 0x010;           -> Q becomes 0xDEAD_BEEF
                    -> Q becomes 32'hXXXX!
    we_d <=   :     1  (captured sram_we=1)   0  (captured sram_we=0)   ...
    hold reg  :     hold_div=1 -> P1's slot   hold_div=0 -> P0's slot   hold_div=1 -> P1's slot
                    (captures prior P1 read)  we_d == 1 -> BLOCKED!     we_d == 0 -> CAPTURES!
                                              rdata0_hold STAYS         rdata1_hold <= 0xDEAD_BEEF!
                                              0x1111_2222 (no XX!)
```

- At **E2**, `we_d == 1` blocks `rdata0_hold` from latching `32'hXXXX_XXXX`.
- At **E3**, `we_d` has already dropped back to `0` (from Port 1's read at E2), so `rdata1_hold` captures `0xDEAD_BEEF` cleanly!

### Trace 2: Zero-Gap `SWS` Immediately Followed by `LWS` to the Same Address (Core 0)

```asm
sws x3, 32(x0)   # writes 0xCAFE_1234 to word 8 (addr = 0x008) in cycle T0
lws x8, 32(x0)   # reads word 8 (addr = 0x008) in cycle T1 (zero gap!)
```

```
  clk_cpu :    T0 (SWS)             T1 (LWS cyc 1)          T2 (LWS cyc 2)           T3 (LWS cyc 3)
  lsu     :    S_IDLE               S_IDLE -> S_SPWAIT      S_SPWAIT -> S_RESP       S_RESP -> S_IDLE
  --------+-----------------------+-----------------------+------------------------+-----------------------
  Port 0  :    addr=0x008, we=1     addr=0x008, we=0        addr=0x008, we=0         (next inst)
  inputs       wdata=0xCAFE_1234    (lsu drives req_addr)   (lsu holds op_addr)
  --------+-----------------------+-----------------------+------------------------+-----------------------
  Layer 1 :    (prev cycle)         addr0_q = 0x008         addr0_q = 0x008          (T3's op)
  (1x FF)                           we0_q   = 1 (SWS!)      we0_q   = 0 (LWS!)
                                    wdata0_q= 0xCAFE_1234
  --------+-----------------------+-----------------------+------------------------+-----------------------
  u_mem   :    (prev cycle)         At T1 start (div=1):    At T2 start (div=1):     (next op)
  (2x)                              WRITES 0xCAFE_1234      READS row 0x008 ->
                                    into row 0x008!         gets 0xCAFE_1234!
                                    At T1 mid (div=0):      At T2 mid (div=0):
                                    we_d=1 blocks XX        rdata0_hold<=0xCAFE_1234
  --------+-----------------------+-----------------------+------------------------+-----------------------
  Retire  :    T0->T1: SWS retires  T1->T2: stall=1         T2->T3: stall=1          T3->T4: LWS writes
               (1 clk_cpu cycle!)   (waiting in S_SPWAIT)   (rdata0_hold ready!)     x8=0xCAFE_1234 (3 cyc!)
```

Both `SWS` and `LWS` enter Layer 1 (`addr0_q`/`we0_q`) in strict program order, so `SWS` commits to `u_mem` at the start of **T1** — a full `clk_cpu` cycle before `LWS` reads `u_mem` at the start of **T2**. Zero forwarding muxes are needed.

*(On Core 1 / Port 1, the exact same sequence shifts by 1 `clk_2x` half-cycle: `SWS` writes at T1 midpoint `div=0`, `LWS` reads at T2 midpoint `div=0`, `rdata1_hold` captures at T2→T3 `div=1`, and `LWS` retires at T3→T4! That is why Port 1 requires `S_SPWAIT` → `S_RESP` — `rdata1_hold` only becomes valid at the T2→T3 edge!)*

---

## 5. Verification & Waveform Tour

- **`tb/lsu_tb.sv`**: Two `lsu` units sharing a real `scratchpad #(.ROWS(512), .TDM_DUAL(1))`: 0-gap `SWS → LWS` (1-cyc store / 3-cyc load) on both ports, port isolation, and concurrent cross-port write-during-read stress (Trace 1).
- **`formal/lsu_scratchpad.sby`**: Unbounded formal proof of TDM phase alignment, `we_d` guard, and 0-gap `SWS → LWS` coherence.
- **`tb/chip_e2e_tb.sv` & `make gls-sdf`**: Exercises `SMEM0` and `SMEM1` through real GF180 SRAM models with SDF back-annotation.

### Waveform Tour (`tb/walkthrough.vcd`)
Inspect `chip_e2e_tb.dut.u_datapath.gen_smem[0].u_scratchpad.*` alongside `dut.clk`, `dut.clk_div_en`, and `dut.clk_cpu`:
- **2× TDM interleaving (`362.14 – 363.59 µs`):** Core 0 (`clk_div_en=1`) and Core 1 (`clk_div_en=0`) submit `sws`/`lws`/`sbs`/`lbus` on the same `clk_cpu` cycle; watch `we_d` pulse high for 1 `clk_2x` cycle after each write to block `XX` from `rdata0_hold`/`rdata1_hold`.
- **Byte write mask & isolation (`363.19 – 363.59 µs`):** `sbs x9, 34(x0)` updates only byte lane 2; final `lws` returns `0x00A0_1010` (Core 0) and `0x00A1_1111` (Core 1).
