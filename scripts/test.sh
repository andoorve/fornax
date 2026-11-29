#!/usr/bin/env bash
# Run all SystemVerilog testbenches; print one status line per test and a summary.
# Full sim output kept in tb/<name>.log; failing logs shown in full.
set -u
cd "$(dirname "$0")/.."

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
  [mailbox]="src/mailbox.sv src/spi_slave.sv"
  [net_ring]="src/net_ring.sv"
  [sdram_ctrl]="src/sdram_ctrl.sv tb/W9825G6KH.v"
)
declare -A FLAGS=([sdram_ctrl]="-DT5CL2")
SRCD="src/datapath.sv src/collective.sv src/fpu.sv src/fetch.sv src/icache.sv src/cache_sram_I.sv src/sram512_sp.sv src/sram512x8m8wm1_wrapper.sv src/sram256_sp.sv src/sram256x8m8wm1_wrapper.sv src/backend.sv src/decode.sv src/extend.sv src/register_file.sv src/alu.sv src/ctlpath.sv src/lsu.sv src/scratchpad.sv"
SRC[arb_starve]="$SRCD"

order=(fpu alu register_file decode ctlpath backend fetch icache collective lsu datapath arb_starve mailbox net_ring sdram_ctrl)
failed=()

for t in "${order[@]}"; do
  log="tb/${t}_tb.log"
  # nix iverilog stops parsing flags after the first source file: flags must come first
  iverilog -g2012 -I src -I tb ${FLAGS[$t]:-} -o "tb/${t}_tb.vvp" ${SRC[$t]} "tb/${t}_tb.sv" >"$log" 2>&1 \
    && vvp "tb/${t}_tb.vvp" >>"$log" 2>&1
  if grep -q 'ALL PASS' "$log"; then
    printf 'PASS %s\n' "$t"
  else
    printf 'FAIL %s (see %s)\n' "$t" "$log"
    failed+=("$t")
  fi
done

echo
if [ ${#failed[@]} -eq 0 ]; then
  echo "All ${#order[@]} testbenches passed."
else
  echo "${#failed[@]}/${#order[@]} FAILED: ${failed[*]}"
  for t in "${failed[@]}"; do
    echo "--- tb/${t}_tb.log ---"
    cat "tb/${t}_tb.log"
  done
  exit 1
fi
