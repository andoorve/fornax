# Fornax

**Fornax** is a 4-core RV32I + Zfinx single-precision floating-point compute cluster targeting GF180MCU (`wafer.space` MPW, `1x0p5` slot: 6 input pads, 48 bidirectional pads, 3.3 V OCD SRAM macros).

## Architecture & Documentation

- **[`docs/walkthrough.md`](docs/walkthrough.md)** — End-to-end trace of boot, instruction fetch, memory paths, cohorts/collectives, and HALT.
- **[`docs/README.md`](docs/README.md)** — Per-module RTL documentation and verification map for `src/`.
- **[`ISA.md`](ISA.md)** — RV32I + scratchpad (`LWS`/`SWS`) + collective (`OP_COLL`) + Zfinx FP + `HALT` instruction set reference.
- **[`HOST_IF.md`](HOST_IF.md)** — Host SPI mailbox boot/control protocol.
- **[`NET_RING.md`](NET_RING.md)** — Inter-chip packet framing, collectives, and reliability model (transported over the off-chip SPI switch in `switch/`).

`src/chip_top.sv` instantiates the GF180 padring, tapeout ID cells, and `src/chip_core.sv` — integrating 4 RV32I+Zfinx cores behind a shared 1 KB instruction cache + broadcast arbiter, 2× time-division-multiplexed 2 KB scratchpads, a fast collective interconnect, an 8-chip external SDRAM controller, a host SPI mailbox, and a switch-facing SPI network interface (`net_ni`).

## Dependencies

Fornax ships a Nix flake/shell with all required RTL, simulation, and LibreLane PnR tools. Install Nix by following the [LibreLane Nix instructions](https://librelane.readthedocs.io/en/latest/installation/nix_installation/index.html), then enter the shell from the repo root:

```
nix-shell
```

## Prerequisites

Fornax targets the open_pdks `gf180mcuD` PDK. Clone it via [Ciel](https://github.com/fossi-foundation/ciel):

```
make clone-pdk
```

## Verification and Simulation

Verification uses SystemVerilog testbenches compiled with [Icarus Verilog](https://github.com/steveicarus/iverilog) and linted with Verilator.

Run the full lint, assembler self-test, unit, switch, quiescence, and E2E RTL regression suite:

```
make test
```

Run the multi-program back-to-back stress suite:

```
make e2e-stress
```

Run all 11 SymbiYosys formal verification suites (`mailbox`, `net_ni`, `host_spi_slave`, `net_spi_slave`, `fetch`, `icache`, `chip_core` 1:2 bridges, `lsu` + 2× TDM `scratchpad`, `collective`, `sdram_ctrl`, `opt_equiv`):

```
make formal
```

Run post-PnR gate-level simulation (zero-delay or SDF-annotated):

```
make gls
make gls-sdf
```

> [!NOTE]
> Gate-level simulation requires a completed LibreLane run; `GLS_NL` and `GLS_SDF` default to `final/` (override with `GLS_NL=<path>` / `GLS_SDF=<path>` for a specific `librelane/runs/<timestamp>/` run).
>
> Simulations default to the Apache-2.0 behavioral SDR SDRAM model (`tb/sdram_model.sv`). To simulate against an unpatched Winbond `W9825G6KH.v` + `Config-AC.v` vendor model, place both files in `tb/` (gitignored) and pass `SDRAM_MODEL=tb/W9825G6KH.v` to `make test`, `make e2e`, `make e2e-stress`, `make gls`, or `make gls-sdf`.

## Implement the Design

Inside the Nix shell, run the LibreLane synthesis, PnR, and signoff flow (defaults: `SLOT=1x0p5`, `SCL=gf180mcu_fd_sc_mcu7t5v0`, `PAD=gf180mcu_fd_io`, `SRAM=gf180mcu_ocd_ip_sram`):

```
make librelane
```

Outputs are written to `librelane/runs/<timestamp>/` and copied to `final/`.

## View the Design

Open the latest run in OpenROAD or KLayout:

```
make librelane-openroad
make librelane-klayout
```

## Precheck

To verify manufacturing readiness for tapeout, run [gf180mcu-precheck](https://github.com/wafer-space/gf180mcu-precheck) against `final/`.
