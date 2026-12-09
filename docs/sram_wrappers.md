# SRAM Tiling & GF180 Macro Wrappers

**Source files:**
- `src/sram256_sp.sv` & `src/sram256x8m8wm1_wrapper.sv` (used by `cache_sram_I.sv` for I$)
- `src/sram512_sp.sv` & `src/sram512x8m8wm1_wrapper.sv` (used by `scratchpad.sv` for SMEM0 & SMEM1)

**Clock domain:** Driven by caller (`clk_cpu` for I$; `clk_2x` for TDM scratchpads)

---

## 1. Purpose

The GF180MCU open-source SRAM IP (`gf180mcu_ocd_ip_sram`) provides fixed **8-bit-wide** single-port hard macros (`256×8` and `512×8`). These 4 files form a two-layer abstraction:
1. **Tiling layer (`sram256_sp.sv`, `sram512_sp.sv`):** Composes an arbitrary `DEPTH` (multiple of 256 or 512) × `WIDTH` (multiple of 8) memory with byte-granularity write masks (`wmask`) out of `BANKS × BYTES` 8-bit tiles.
2. **Macro wrapper layer (`sram256x8m8wm1_wrapper.sv`, `sram512x8m8wm1_wrapper.sv`):** Instantiates the hard GF180 SRAM primitive in ASIC builds, or a strict behavioral simulation model in RTL sim.

---

## 2. Schematic

```
  addr[ADDR_BITS-1:0], din[WIDTH-1:0], we, wmask[BYTES-1:0], rst_n
        │
        ├──► row = addr[ROW_BITS-1:0]  (8b for 256, 9b for 512)
        ├──► bank_sel = addr[ADDR_BITS-1:ROW_BITS]  (if BANKS > 1; wrap-clamped if non-pow2)
        │
        ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │  Bank b (0..BANKS-1)  x  Byte Lane j (0..BYTES-1)                   │
  │                                                                     │
  │    we_this = we && wmask[j] && (bank_sel == b)                      │
  │                                                                     │
  │    ┌─────────────────────────────────────────────────────────────┐  │
  │    │  sram{256,512}x8m8wm1_wrapper                               │  │
  │    │   CEN  = ~rst_n             (active-low chip enable)        │  │
  │    │   GWEN = ~we_this           (active-low global write en)    │  │
  │    │   WEN  = we_this ? 00 : FF  (active-low per-bit write en)   │  │
  │    │   A = row,  D = din[j*8+:8] ──► Q = q_byte[b][j]            │  │
  │    └─────────────────────────────────────────────────────────────┘  │
  └───────────────────────────────┬─────────────────────────────────────┘
                                  │
                     (if BANKS > 1: mux bank_vec[bank_q] where bank_q <= bank_sel)
                                  ▼
                            dout[WIDTH-1:0]
```

### Chip SRAM Footprint

| Consumer | Tiler Instance | Tiles Used | Total Bits |
|---|---|---|---|
| Shared I$ (`cache_sram_I`) | `sram256_sp #(.DEPTH(256), .WIDTH(48))` | 6 × `sram256x8m8wm1` | 12,288 bits (1 KB data + 512 B tag) |
| `SMEM0` (Cores 0–1) | `sram512_sp #(.DEPTH(512), .WIDTH(32))` | 4 × `sram512x8m8wm1` | 16,384 bits (2 KB) |
| `SMEM1` (Cores 2–3) | `sram512_sp #(.DEPTH(512), .WIDTH(32))` | 4 × `sram512x8m8wm1` | 16,384 bits (2 KB) |
| **Total on die** | — | **14 hard SRAM macros** | **44,056 bits (5.5 KB)** |

---

## 3. Macro Polarity & Write-Cycle `X` Injection

Inside `sram{256,512}x8m8wm1_wrapper.sv`, `` `ifdef GF180 `` (automatically enabled if `SRAM_gf180mcu_ocd_ip_sram` or `USE_POWER_PINS` is defined) instantiates the `(* keep *)` hard macro `gf180mcu_ocd_ip_sram__sram{256,512}x8m8wm1`.

In RTL simulation (`else` branch), the behavioral model **deliberately drives `8'hXX` on write and disabled cycles**:

```systemverilog
always_ff @(posedge CLK) begin
  if (!CEN) begin
    if (!GWEN) begin  // write cycle: Q undefined
      for (int i = 0; i < 8; i = i + 1) if (!WEN[i]) mem[A][i] <= D[i];
      q_reg <= 8'hXX;
    end else begin    // read cycle
      q_reg <= mem[A];
    end
  end else begin
    q_reg <= 8'hXX;
  end
end
```

This matches the real GF180 macro's behavior (where `Q` is undefined during a write) and guarantees RTL simulations immediately catch missing hold guards like `scratchpad.sv`'s `we_d` or `icache.sv`'s `!cache_we`.

---

## 4. Verification

- **`tb/icache_tb.sv`:** Exercises `sram256_sp` + `sram256x8m8wm1_wrapper` (`256×56`, 7 byte tiles) across single-port and TDM read/write interleaving.
- **`tb/lsu_tb.sv`:** Exercises `sram512_sp` + `sram512x8m8wm1_wrapper` (`512×32`, 4 byte tiles) with byte/halfword `wmask` (`SBS`/`SHS`/`SWS`) and back-to-back cross-port write-during-read stress (proving `q_reg <= 8'hXX` never leaks into peer reads).
- **`tb/chip_gls_tb.sv` (`make gls` / `make gls-sdf`):** Replaces the behavioral models with the real PDK Verilog models (`gf180mcu_ocd_ip_sram__sram{256,512}x8m8wm1.v`) and full SDF timing annotation.
