#!/usr/bin/env bash
# SPDX-FileCopyrightText: © 2025-2026 Murali Andoorveedu
# SPDX-License-Identifier: Apache-2.0
# Run all SystemVerilog testbenches; print one status line per test and a summary.
# Full sim output kept in tb/<name>.log; failing logs shown in full.
set -u
cd "$(dirname "$0")/.."

SDRAM_MODEL="${SDRAM_MODEL:-tb/sdram_model.sv}"
SDRAM_FLAGS="-DT5CL2"
VENDOR_SDRAM=1
if [ "$SDRAM_MODEL" = "tb/sdram_model.sv" ]; then
  SDRAM_FLAGS="-DT5CL2 -DSDRAM_HAS_TIMING_ERRORS"
  VENDOR_SDRAM=0
fi

declare -A SRC=(
  [fpu]="src/fpu.sv"
  [alu]="src/alu.sv"
  [register_file]="src/register_file.sv"
  [decode]="src/decode.sv src/extend.sv"
  [ctlpath]="src/ctlpath.sv"
  [backend]="src/backend.sv src/decode.sv src/extend.sv src/register_file.sv src/alu.sv src/fpu.sv"
  [fetch]="src/fetch.sv"
  [icache]="src/icache.sv src/cache_sram_I.sv src/sram256_sp.sv src/sram256x8m8wm1_wrapper.sv"
  [collective]="src/collective.sv src/fpu.sv"
  [lsu]="src/lsu.sv src/scratchpad.sv src/sram512_sp.sv src/sram512x8m8wm1_wrapper.sv src/sram256_sp.sv src/sram256x8m8wm1_wrapper.sv"
  [datapath]="src/datapath.sv src/collective.sv src/fpu.sv src/fetch.sv src/icache.sv src/cache_sram_I.sv src/sram512_sp.sv src/sram512x8m8wm1_wrapper.sv src/sram256_sp.sv src/sram256x8m8wm1_wrapper.sv src/backend.sv src/decode.sv src/extend.sv src/register_file.sv src/alu.sv src/ctlpath.sv src/lsu.sv src/scratchpad.sv"
  [arb_starve]="" # set below
  [mailbox]="src/mailbox.sv src/host_spi_slave.sv"
  [spi_net_engine]="src/net_spi_slave.sv src/net_ni.sv"
  [spi_mport_ni]="src/net_spi_slave.sv src/net_ni.sv switch/spi_mport.sv"
  [switch_top]="src/net_spi_slave.sv src/net_ni.sv switch/spi_mport.sv switch/switch_top.sv"
  [sdram_ctrl]="src/sdram_ctrl.sv $SDRAM_MODEL"
)
declare -A FLAGS=([sdram_ctrl]="$SDRAM_FLAGS")
SRCD="src/datapath.sv src/collective.sv src/fpu.sv src/fetch.sv src/icache.sv src/cache_sram_I.sv src/sram512_sp.sv src/sram512x8m8wm1_wrapper.sv src/sram256_sp.sv src/sram256x8m8wm1_wrapper.sv src/backend.sv src/decode.sv src/extend.sv src/register_file.sv src/alu.sv src/ctlpath.sv src/lsu.sv src/scratchpad.sv"
SRC[arb_starve]="$SRCD"

# Generate deterministic IEEE-754 binary32 FTZ+RNE golden vectors for fpu_tb
python3 scripts/gen_fpu_vecs.py >/dev/null

order=(fpu alu register_file decode ctlpath backend fetch icache collective lsu datapath arb_starve mailbox spi_net_engine spi_mport_ni switch_top sdram_ctrl)
failed=()

for t in "${order[@]}"; do
  log="tb/${t}_tb.log"
  # nix iverilog stops parsing flags after the first source file: flags must come first
  iverilog -g2012 -I src -I tb ${FLAGS[$t]:-} -o "tb/${t}_tb.vvp" ${SRC[$t]} "tb/${t}_tb.sv" >"$log" 2>&1 \
    && vvp "tb/${t}_tb.vvp" >>"$log" 2>&1
  if grep -q 'ALL PASS' "$log" && { [ "$t" != "sdram_ctrl" ] || [ "$VENDOR_SDRAM" -eq 0 ] || ! grep -qi 'violation' "$log"; }; then
    printf 'PASS %s\n' "$t"
  else
    printf 'FAIL %s (see %s)\n' "$t" "$log"
    failed+=("$t")
  fi
done

# ---- non-testbench checks ----

total=${#order[@]}

# Verilator lint (chip_core + switch/switch_top + switch/spi_mport)
SRCD="$(ls src/*.sv | grep -v chip_top.sv)"
log=tb/lint.log
verilator --lint-only -Wall -Wno-PINCONNECTEMPTY \
  --top-module chip_core -Isrc \
  -GNUM_INPUT_PADS=6 -GNUM_BIDIR_PADS=48 \
  $SRCD >"$log" 2>&1 \
  && verilator --lint-only -Wall --top-module switch_top switch/spi_mport.sv switch/switch_top.sv >>"$log" 2>&1
if [ $? -eq 0 ]; then
  printf 'PASS verilator-lint\n'
else
  printf 'FAIL verilator-lint (see %s)\n' "$log"
  failed+=(verilator-lint)
fi
total=$((total + 1))

# Assembler encoding self-test
log=tb/asm_selftest.log
if python3 scripts/asm.py --self-test >"$log" 2>&1; then
  printf 'PASS asm-selftest\n'
else
  printf 'FAIL asm-selftest (see %s)\n' "$log"
  failed+=(asm-selftest)
fi
total=$((total + 1))

# chip_quiescence_tb: full chip, all src/*.sv except chip_top
log=tb/chip_quiescence_tb.log
iverilog -g2012 -I src -I tb -s chip_quiescence_tb -o tb/chip_quiescence_tb.vvp $SRCD tb/chip_quiescence_tb.sv >"$log" 2>&1 \
  && vvp tb/chip_quiescence_tb.vvp >>"$log" 2>&1
if grep -q 'ALL PASS' "$log"; then
  printf 'PASS chip-quiescence\n'
else
  printf 'FAIL chip-quiescence (see %s)\n' "$log"
  failed+=(chip-quiescence)
fi
total=$((total + 1))

# chip_e2e_tb: full-chip un-forced E2E (SPI boot + SDRAM + 4-core FP/SMEM/coll + net_ni<->spi_mport + HALT + restart)
log=tb/chip_e2e_tb.log
python3 scripts/asm.py tb/e2e_prog.s -o tb/e2e_prog.hex >"$log" 2>&1 \
  && iverilog -g2012 $SDRAM_FLAGS -I src -I tb -I switch -s chip_e2e_tb -o tb/chip_e2e_tb.vvp $SRCD switch/spi_mport.sv "$SDRAM_MODEL" tb/chip_e2e_tb.sv >>"$log" 2>&1 \
  && vvp tb/chip_e2e_tb.vvp >>"$log" 2>&1
if grep -q 'ALL PASS' "$log" && { [ "$VENDOR_SDRAM" -eq 0 ] || ! grep -qi 'violation' "$log"; }; then
  printf 'PASS chip-e2e\n'
else
  printf 'FAIL chip-e2e (see %s)\n' "$log"
  failed+=(chip-e2e)
fi
total=$((total + 1))

# halt_quiesce program through SDRAM chain (fatal() on failure; PASS marker on success)
log=tb/halt_quiesce.log
python3 scripts/asm.py tb/halt_quiesce.s -o tb/prog.hex >"$log" 2>&1 \
  && iverilog -g2012 $SDRAM_FLAGS -I src -I tb -o tb/prog_sdram_tb.vvp src/datapath.sv src/collective.sv src/fpu.sv src/fetch.sv src/icache.sv src/cache_sram_I.sv src/sram512_sp.sv src/sram512x8m8wm1_wrapper.sv src/sram256_sp.sv src/sram256x8m8wm1_wrapper.sv src/backend.sv src/decode.sv src/extend.sv src/register_file.sv src/alu.sv src/ctlpath.sv src/lsu.sv src/scratchpad.sv src/sdram_ctrl.sv src/mailbox.sv src/host_spi_slave.sv "$SDRAM_MODEL" tb/prog_sdram_tb.sv >>"$log" 2>&1 \
  && vvp tb/prog_sdram_tb.vvp +HEX=tb/prog.hex +EXPECT_HALT_PENDING >>"$log" 2>&1
if grep -q 'PASS: host SDRAM read after drained HALT' "$log" && { [ "$VENDOR_SDRAM" -eq 0 ] || ! grep -qi 'violation' "$log"; }; then
  printf 'PASS halt-quiesce-sdram\n'
else
  printf 'FAIL halt-quiesce-sdram (see %s)\n' "$log"
  failed+=(halt-quiesce-sdram)
fi
total=$((total + 1))

echo
if [ ${#failed[@]} -eq 0 ]; then
  echo "All $total tests passed."
else
  echo "${#failed[@]}/$total FAILED: ${failed[*]}"
  for t in "${failed[@]}"; do
    log=tb/${t}_tb.log
    case $t in
      verilator-lint)     log=tb/lint.log ;;
      asm-selftest)       log=tb/asm_selftest.log ;;
      chip-quiescence)    log=tb/chip_quiescence_tb.log ;;
      chip-e2e)           log=tb/chip_e2e_tb.log ;;
      halt-quiesce-sdram) log=tb/halt_quiesce.log ;;
    esac
    echo "--- $log ---"
    cat "$log"
  done
  exit 1
fi
