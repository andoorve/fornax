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
set net_rx_strb_pin [get_pins -quiet {bidir[45].pad/Y}]
if { [llength $net_rx_strb_pin] > 0 } {
    puts "\[INFO] Creating asynchronous clock net_rx_strb on [get_full_name $net_rx_strb_pin]…"
    create_clock -name net_rx_strb -period $::env(CLOCK_PERIOD) $net_rx_strb_pin
    set_clock_groups -asynchronous -group $main_clocks -group [get_clocks net_rx_strb]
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

# NET ring RX data (bidir_PAD[44:43]) is sampled by asynchronous net_rx_strb (bidir_PAD[45])
if { [llength [get_clocks -quiet net_rx_strb]] > 0 } {
    set net_rx_data_ports [get_ports {bidir_PAD[43] bidir_PAD[44]}]
    set_input_delay -min 0 -clock [get_clocks net_rx_strb] $net_rx_data_ports
    set_input_delay -max $input_delay_value -clock [get_clocks net_rx_strb] $net_rx_data_ports
}

# Input-only pads
set clk_core_input_ports [get_ports { 
    input_PAD[*]
}] 

set_input_delay -min 0 -clock $clocks $clk_core_input_ports
set_input_delay -max $input_delay_value -clock $clocks $clk_core_input_ports

# Forwarded SDRAM clock and NET TX strobe output pads (both driven by ~clk)
set_false_path -to [get_ports {bidir_PAD[38]}]
set net_tx_strb_port [get_ports -quiet {bidir_PAD[48]}]
if { [llength $net_tx_strb_port] > 0 } {
    set_false_path -to $net_tx_strb_port
}

# Internal SDRAM DQ output-enable to read-input loopback arc inside bidirectional I/O pads:
# sdram_dq_oe drives bidir[0..15].pad/IE on rising edge, while dq_negedge samples bidir[0..15].pad/Y
# on falling edge during SDRAM read bursts (when sdram_dq_oe is static 0).
set_false_path -through [get_pins -quiet *pad/IE] -through [get_pins -quiet *pad/Y]

# Asynchronous external reset pad (synchronized inside chip_core)
set_false_path -from [get_ports rst_n_PAD]

# TDM Phase-1 (Odd Core) paths from 2x-clocked SRAMs/tag_q/valid_q to 1x clk_cpu:
# Odd cores only launch on the midpoint clk_PAD rising edge (t = T_clk_PAD) when clk_div_en=0,
# and capture on the clk_cpu rising edge (t = 2*T_clk_PAD). They never launch at t = 0, so a
# 0-cycle hold check at t = 0 is a false hold check that causes massive hold buffer insertion
# on the 1x setup path. Using -hold -end 1 shifts the hold check to the active midpoint launch edge.
if { [llength [get_clocks -quiet clk_cpu]] > 0 } {
    set_multicycle_path 1 -hold -end -from [get_clocks $clock_port] -to [get_clocks clk_cpu]
}

# Output load
set cap_load [expr $::env(OUTPUT_CAP_LOAD) / 1000.0]
puts "\[INFO] Setting load to: $cap_load"
set_load $cap_load [all_outputs]

puts "\[INFO] Setting clock uncertainty to: $::env(CLOCK_UNCERTAINTY_CONSTRAINT)"
set_clock_uncertainty $::env(CLOCK_UNCERTAINTY_CONSTRAINT) [all_clocks]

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

