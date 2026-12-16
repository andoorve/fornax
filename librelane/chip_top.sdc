current_design $::env(DESIGN_NAME)
set_units -time ns

set clock_port __VIRTUAL_CLK__
if { [info exists ::env(CLOCK_PORT)] } {
    set port_count [llength $::env(CLOCK_PORT)]

    if { $port_count == "0" } {
        puts "\[WARNING] No CLOCK_PORT found. A dummy clock will be used."
    } elseif { $port_count != "1" } {
        puts "\[WARNING] Multi-clock files are not currently supported by the base SDC file. Only the first clock will be constrained."
    }

    if { $port_count > "0" } {
        set ::clock_port [lindex $::env(CLOCK_PORT) 0]
    }
}

if { $::env(CLOCK_PORT) == $::env(CLOCK_NET) } {
    set port_args [get_ports $clock_port]
} else {
    # This should actually use CLOCK_PIN?
    set port_args [get_pins [lindex $::env(CLOCK_NET) 0]]
}

puts "\[INFO] Using clock $clock_port…"
create_clock {*}$port_args -name $clock_port -period $::env(CLOCK_PERIOD)

set icg_pin [get_pins -quiet *u_cpu_clk_gate/Q]
if { [llength $icg_pin] > 0 } {
    puts "\[INFO] Creating divide-by-2 generated clock clk_cpu on [get_full_name $icg_pin]…"
    create_generated_clock -name clk_cpu -source [lindex $port_args 0] -divide_by 2 $icg_pin
}

set main_clocks [all_clocks]

set mb_sclk_pin [get_pins -quiet {inputs[0].pad/Y}]
if { [llength $mb_sclk_pin] > 0 } {
    # Host SPI is an async external boot/control link; +3ns (28ns = 35.7MHz @ 25ns clk)
    # gives +1.5ns half-cycle margin on negedge->bidir_PAD[46] (miso_oe) across PnR jitter.
    set mb_sclk_period [expr {$::env(CLOCK_PERIOD) + 3.0}]
    puts "\[INFO] Creating asynchronous clock mb_sclk (period $mb_sclk_period) on [get_full_name $mb_sclk_pin]…"
    create_clock -name mb_sclk -period $mb_sclk_period $mb_sclk_pin
    # Bound CDC bus & sync datapath delay without masking skew under set_clock_groups;
    # hold across asynchronous clocks is meaningless.
    set_max_delay -ignore_clock_latency $::env(CLOCK_PERIOD) -from $main_clocks -to [get_clocks mb_sclk]
    set_max_delay -ignore_clock_latency $::env(CLOCK_PERIOD) -from [get_clocks mb_sclk] -to $main_clocks
    set_false_path -hold -from $main_clocks -to [get_clocks mb_sclk]
    set_false_path -hold -from [get_clocks mb_sclk] -to $main_clocks
}

set spi_s_sclk_pin [get_pins -quiet {inputs[3].pad/Y}]
if { [llength $spi_s_sclk_pin] > 0 } {
    puts "\[INFO] Creating asynchronous clock spi_s_sclk on [get_full_name $spi_s_sclk_pin]…"
    create_clock -name spi_s_sclk -period $::env(CLOCK_PERIOD) $spi_s_sclk_pin
    set_max_delay -ignore_clock_latency $::env(CLOCK_PERIOD) -from $main_clocks -to [get_clocks spi_s_sclk]
    set_max_delay -ignore_clock_latency $::env(CLOCK_PERIOD) -from [get_clocks spi_s_sclk] -to $main_clocks
    set_false_path -hold -from $main_clocks -to [get_clocks spi_s_sclk]
    set_false_path -hold -from [get_clocks spi_s_sclk] -to $main_clocks
}

if { [llength [get_clocks -quiet mb_sclk]] > 0 && [llength [get_clocks -quiet spi_s_sclk]] > 0 } {
    set_clock_groups -asynchronous -group [get_clocks mb_sclk] -group [get_clocks spi_s_sclk]
}

set input_delay_value [expr $::env(CLOCK_PERIOD) * $::env(IO_DELAY_CONSTRAINT) / 100]
set output_delay_value [expr $::env(CLOCK_PERIOD) * $::env(IO_DELAY_CONSTRAINT) / 100]
puts "\[INFO] Setting output delay to: $output_delay_value"
puts "\[INFO] Setting input delay to: $input_delay_value"

set_max_fanout $::env(MAX_FANOUT_CONSTRAINT) [current_design]
if { [info exists ::env(MAX_TRANSITION_CONSTRAINT)] } {
    set_max_transition $::env(MAX_TRANSITION_CONSTRAINT) [current_design]
}
if { [info exists ::env(MAX_CAPACITANCE_CONSTRAINT)] } {
    set_max_capacitance $::env(MAX_CAPACITANCE_CONSTRAINT) [current_design]
}

set clocks [get_clocks $clock_port]

# Bidirectional pads
set clk_core_inout_ports [get_ports { 
    bidir_PAD[*]
}] 

set_input_delay -min 0 -clock $clocks $clk_core_inout_ports
set_input_delay -max $input_delay_value -clock $clocks $clk_core_inout_ports
set_output_delay $output_delay_value -clock $clocks $clk_core_inout_ports

# Input-only pads
set clk_core_input_ports [get_ports { 
    input_PAD[*]
}] 

set_input_delay -min 0 -clock $clocks $clk_core_input_ports
set_input_delay -max $input_delay_value -clock $clocks $clk_core_input_ports

# Host SPI mailbox: mosi (input_PAD[1]) and cs_n (input_PAD[2]) inputs,
# miso (bidir_PAD[46]) output, referenced to asynchronous mb_sclk (input_PAD[0]).
# Must follow bidir_PAD[*] and input_PAD[*] defaults so it overrides them.
if { [llength [get_clocks -quiet mb_sclk]] > 0 } {
    set mb_spi_in_ports [get_ports {input_PAD[1] input_PAD[2]}]
    set_input_delay -min 0 -clock [get_clocks mb_sclk] $mb_spi_in_ports
    set_input_delay -max $input_delay_value -clock [get_clocks mb_sclk] $mb_spi_in_ports
    set_output_delay $output_delay_value -clock [get_clocks mb_sclk] [get_ports {bidir_PAD[46]}]
}

# v3 NET switch SPI link: mosi (input_PAD[4]) and cs_n (input_PAD[5]) inputs,
# miso (bidir_PAD[47]) output, referenced to asynchronous spi_s_sclk (input_PAD[3]).
# Must follow bidir_PAD[*] and input_PAD[*] defaults so it overrides them.
if { [llength [get_clocks -quiet spi_s_sclk]] > 0 } {
    set net_spi_in_ports [get_ports {input_PAD[4] input_PAD[5]}]
    set_input_delay -min 0 -clock [get_clocks spi_s_sclk] $net_spi_in_ports
    set_input_delay -max $input_delay_value -clock [get_clocks spi_s_sclk] $net_spi_in_ports
    set_output_delay $output_delay_value -clock [get_clocks spi_s_sclk] [get_ports {bidir_PAD[47]}]
}

# Forwarded SDRAM clock output pad (driven by ~clk)
set_false_path -to [get_ports {bidir_PAD[38]}]

# Internal SDRAM DQ output-enable to read-input loopback arc inside bidirectional I/O pads:
# sdram_dq_oe drives bidir[0..15].pad/IE on rising edge, while dq_negedge samples bidir[0..15].pad/Y
# on falling edge during SDRAM read bursts (when sdram_dq_oe is static 0).
set_false_path -through [get_pins -quiet *pad/IE] -through [get_pins -quiet *pad/Y]

# Asynchronous external reset pad (synchronized inside chip_core)
set_false_path -from [get_ports rst_n_PAD]

# Auxiliary West pads: bidir GPIO (bidir_PAD[43], 2-FF synced) and
# async/diagnostic outputs (bidir_PAD[44] = net_tx_rdy, bidir_PAD[45] = clk_cpu_div2)
set_false_path -from [get_ports {bidir_PAD[43]}]
set_false_path -to [get_ports {bidir_PAD[43] bidir_PAD[44] bidir_PAD[45]}]

# Midpoint-launched paths from 2x clk_PAD to 1x clk_cpu:
#   - SDRAM & NET bridge outputs (ready_mid_q/dout_mid_q, net_ready_mid_q/net_rdata_mid_q)
#     update strictly on the midpoint clk_PAD edge (clk_div_en == 0)
#   - Scratchpad TDM rdata0_hold updates strictly on the midpoint edge (!hold_clk_div_en);
#     rdata1_hold is only committed by regfile one full clk_cpu cycle later (S_RESP)
#   - Core reset enters clk_cpu via single-FF rst_n_1x (quasi-static RUN/HALT)
# None of these launch a live 0-cycle same-edge capture on clk_cpu, so -hold -end 1
# shifts the hold check to the active midpoint launch edge without masking real hazards.
if { [llength [get_clocks -quiet clk_cpu]] > 0 } {
    set_multicycle_path 1 -hold -end -from [get_clocks $clock_port] -to [get_clocks clk_cpu]
}

# Output load
set cap_load [expr $::env(OUTPUT_CAP_LOAD) / 1000.0]
puts "\[INFO] Setting load to: $cap_load"
set_load $cap_load [all_outputs]

puts "\[INFO] Setting clock uncertainty to: $::env(CLOCK_UNCERTAINTY_CONSTRAINT)"
set_clock_uncertainty $::env(CLOCK_UNCERTAINTY_CONSTRAINT) [all_clocks]

# Extra hold margin on 3.3V gf180mcu_ocd_ip_sram macros (liberty uses 5V timing)
set sram_clk_pins [get_pins -quiet *u_prim/CLK]
if { [llength $sram_clk_pins] > 0 } {
    puts "\[INFO] Setting 1.5 ns hold uncertainty on [llength $sram_clk_pins] SRAM CLK pins..."
    set_clock_uncertainty -setup $::env(CLOCK_UNCERTAINTY_CONSTRAINT) $sram_clk_pins
    set_clock_uncertainty -hold 1.5 $sram_clk_pins
}

puts "\[INFO] Setting clock transition to: $::env(CLOCK_TRANSITION_CONSTRAINT)"
set_clock_transition $::env(CLOCK_TRANSITION_CONSTRAINT) [all_clocks]

puts "\[INFO] Setting timing derate to: $::env(TIME_DERATING_CONSTRAINT)%"
set_timing_derate -early [expr 1-[expr $::env(TIME_DERATING_CONSTRAINT) / 100]]
set_timing_derate -late [expr 1+[expr $::env(TIME_DERATING_CONSTRAINT) / 100]]

if { [info exists ::env(OPENLANE_SDC_IDEAL_CLOCKS)] && $::env(OPENLANE_SDC_IDEAL_CLOCKS) } {
    unset_propagated_clock [all_clocks]
} else {
    set_propagated_clock [all_clocks]
}

