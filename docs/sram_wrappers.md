# SRAM Tiling & GF180 Macro Wrappers

**Source files:**
- `src/sram256_sp.sv` & `src/sram256x8m8wm1_wrapper.sv` (used by `cache_sram_I.sv` for I$)
- `src/sram512_sp.sv` & `src/sram512x8m8wm1_wrapper.sv` (used by `scratchpad.sv` for `SMEM0` & `SMEM1`)

**Clock domain:** Driven by caller (`clk_cpu` @ 1× for I$; `clk` @ 2× for TDM scratchpads)

---

## 1. The Big Idea

The GF180MCU open-source SRAM IP (`gf180mcu_ocd_ip_sram`) provides fixed **8-bit-wide** single-port hard macros (`256×8` and `512×8`). These 4 files implement a clean two-layer abstraction:
1. **Tiling layer (`sram256_sp.sv`, `sram512_sp.sv`):** Composes an arbitrary `DEPTH` (multiple of 256 or 512) × `WIDTH` (multiple of 8) memory with byte-granularity write masks (`wmask`) out of a `BANKS × BYTES` grid of 8-bit tiles.
2. **Macro wrapper layer (`sram256x8m8wm1_wrapper.sv`, `sram512x8m8wm1_wrapper.sv`):** Instantiates the `(* keep *)` hard GF180 primitive in ASIC/GLS builds, or a strict **`8'hXX`-injecting behavioral simulation model** in RTL sim so write-cycle read-garbage bugs are caught immediately.

---

## 2. Parameters & Port Interfaces

| Tiler Parameter | Default (`sram256_sp` / `sram512_sp`) | Constraint |
|---|---|---|
| `DEPTH` | `256` / `512` | Must be a multiple of `256` / `512` (`$fatal` in `initial`) |
| `WIDTH` | `56` / `32` | Must be a multiple of `8` (`$fatal` in `initial`) |

| Port | Dir | Width | Polarity / Notes |
|---|---|---|---|
| `clk`, `rst_n` | in | 1 each | Rising-edge synchronous clock; `rst_n` drives macro `CEN = ~rst_n` |
| `we`, `wmask` | in | 1 / `WIDTH/8` | Active-high write enable & per-byte write mask |
| `addr`, `din`, `dout` | in/in/out | `$clog2(DEPTH)` / `WIDTH` / `WIDTH` | Synchronous 1-cycle read (`dout` is `XX` after write or `rst_n=0`) |
| Macro pins (`CEN`, `GWEN`, `WEN[7:0]`) | in | 1 / 1 / 8 | All **active-low**: `CEN = ~rst_n`, `GWEN = ~we_this`, `WEN = we_this ? 8'h00 : 8'hFF` |

---

## 3. Block-by-Block Annotated RTL Walkthrough

### 3.1 Row/Bank Split & Non-Power-of-2 Wrap (`sram256_sp.sv` / `sram512_sp.sv`)

```systemverilog
  assign row = addr[ROW_BITS-1:0];
  ...
  if (BANKS <= 1) begin : g_bank_single
    assign bank_sel = {BANK_BITS_EFF{1'b0}};
  end else begin : g_bank_multi
    ...
    if (BANKS_IS_POW2) assign bank_sel = bank_raw;
    else begin : g_bank_wrap
      assign ge       = (bank_u >= BANKS_U32);
      assign sub_u    = bank_u - BANKS_U32;
      assign bank_sel = ge ? sub_u[BANK_BITS_EFF-1:0] : bank_raw;
    end
  end
```
- **What happens:** Low address bits (`addr[7:0]` for 256, `addr[8:0]` for 512) index the row inside every tile; upper bits select which bank is active.
- If `BANKS` is not a power of 2 (e.g., `DEPTH = 768` → 3 banks), `g_bank_wrap` clamps out-of-range bank indices by subtracting `BANKS` so simulation/synthesis never indexes past `BANKS-1`. For Fornax (`DEPTH = 256` and `512`, `BANKS = 1`), `g_bank_single` eliminates all bank logic.

### 3.2 Tile Grid & Active-Low Polarity Translation

```systemverilog
  for (b = 0; b < BANKS; b = b + 1) begin : gen_bank
    for (j = 0; j < BYTES; j = j + 1) begin : gen_lane
      assign din8    = din[j*8+:8];
      assign we_this = we && wmask[j] && (bank_sel == BIDX);
      sram256x8m8wm1_wrapper u_tile (
          .CLK (clk),
          .CEN (~rst_n),
          .GWEN(~we_this),
          .WEN (we_this ? 8'h00 : 8'hFF),
          .A   (row),
          .D   (din8),
          .Q   (q_byte[b][j])
      );
    end
  end
```
- Each byte lane `j` gets its own independent `we_this = we && wmask[j] && (bank_sel == BIDX)`.
- **Partial-byte writes (`SBS`/`SHS`):** When `we = 1` and `wmask = 4'b0100`, only lane `2` sees `we_this = 1` (`GWEN=0, WEN=8'h00`, writing byte 2 and driving `Q = 8'hXX`). Lanes `0, 1, 3` see `we_this = 0` (`GWEN=1, WEN=8'hFF`) and perform harmless reads without disturbing their stored bytes.
- When `BANKS > 1`, `g_out_multi` registers `bank_q <= bank_sel` on `posedge clk` so `dout = bank_vec[bank_q]` matches the 1-cycle synchronous read latency of the tiles.

### 3.3 Hard Macro vs `8'hXX`-Injecting Behavioral Model (`sram{256,512}x8m8wm1_wrapper.sv`)

```systemverilog
`ifdef GF180
  (* keep *)
  gf180mcu_ocd_ip_sram__sram256x8m8wm1 u_prim ( ... );
`else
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
`endif
```
- **Why `q_reg <= 8'hXX` on write and standby cycles is a huge safety feature:** Real GF180 SRAM macros leave `Q` undefined during writes (`GWEN=0`) and standby (`CEN=1`). Injecting `8'hXX` in RTL simulation immediately exposes any missing write-garbage guard (such as `scratchpad.sv`'s `we_d` or `icache.sv`'s `pend0_rd_q`) in `make test` instead of letting it hide until post-PnR SDF GLS!

### Chip SRAM Footprint (14 Hard Macros = 5.5 KB Total)
| Consumer | Tiler Instance | Tiles Used | Total Bits |
|---|---|---|---|
| Shared I$ (`cache_sram_I`) | `sram256_sp #(.DEPTH(256), .WIDTH(48))` | 6 × `sram256x8m8wm1` | 12,288 bits (1 KB data + 512 B tags) |
| `SMEM0` (Cores 0–1) | `sram512_sp #(.DEPTH(512), .WIDTH(32))` | 4 × `sram512x8m8wm1` | 16,384 bits (2 KB) |
| `SMEM1` (Cores 2–3) | `sram512_sp #(.DEPTH(512), .WIDTH(32))` | 4 × `sram512x8m8wm1` | 16,384 bits (2 KB) |

---

## 4. Verification

- **`tb/icache_tb.sv`**: Exercises `sram256_sp` (`256×56`, 7 byte tiles).
- **`tb/lsu_tb.sv`**: Exercises `sram512_sp` (`512×32`, 4 byte tiles) with partial `wmask` and cross-port write-during-read stress (proving `8'hXX` never leaks into peer reads).
- **`tb/chip_gls_tb.sv` (`make gls` / `make gls-sdf`)**: Substitutes real GF180 PDK SRAM Verilog models with full SDF timing annotation.
