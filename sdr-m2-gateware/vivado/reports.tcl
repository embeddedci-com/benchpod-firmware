# Post-route reports for the SDR M.2 gateware. Run in the LiteX build directory after sdr_m2.tcl:
#   vivado -mode batch -source <path>/reports.tcl
open_checkpoint sdr_m2_route.dcp

report_timing_summary -max_paths 20 -file rpt_timing_summary.rpt
report_utilization -file rpt_utilization.rpt
report_utilization -hierarchical -hierarchical_depth 3 -file rpt_utilization_hier.rpt
report_clock_utilization -file rpt_clock_utilization.rpt
report_io -file rpt_io.rpt
report_drc -file rpt_drc.rpt
report_methodology -file rpt_methodology.rpt
report_clock_interaction -file rpt_clock_interaction.rpt

set rx [get_ports {ad9363_rx_data[*] ad9363_rx_frame}]
set tx [get_ports {ad9363_tx_data[*] ad9363_tx_frame}]
report_timing -from $rx -delay_type min_max -max_paths 26 -nworst 1 -sort_by group -file rpt_ad9363_rx.rpt
report_timing -to   $tx -delay_type min_max -max_paths 26 -nworst 1 -sort_by group -file rpt_ad9363_tx.rpt

# One line per AD9363 port: worst setup and hold slack.
set f [open rpt_ad9363_ports.txt w]
puts $f [format "%-22s %10s %10s" port setup_ns hold_ns]
foreach p [concat [get_ports {ad9363_rx_data[*]}] [get_ports ad9363_rx_frame]] {
    set s [get_property SLACK [get_timing_paths -from $p -setup]]
    set h [get_property SLACK [get_timing_paths -from $p -hold]]
    puts $f [format "%-22s %10s %10s" $p $s $h]
}
foreach p [concat [get_ports {ad9363_tx_data[*]}] [get_ports ad9363_tx_frame]] {
    set s [get_property SLACK [get_timing_paths -to $p -setup]]
    set h [get_property SLACK [get_timing_paths -to $p -hold]]
    puts $f [format "%-22s %10s %10s" $p $s $h]
}
# Clock path into the IDDRs and data path through the IDELAY (taps at 0) for one bit.
set tp [get_timing_paths -from [get_ports {ad9363_rx_data[0]}] -setup]
puts $f "rx_data[0] setup path: data delay [get_property DATAPATH_DELAY $tp] ns, capture clock delay [get_property ENDPOINT_CLOCK_DELAY $tp] ns"
close $f

# Where the GTP and the PCIe block went (PG054: lane 0 on GTPE2_CHANNEL_X0Y3 for this part).
set f [open rpt_pcie_locs.txt w]
foreach c [get_cells -hierarchical -filter {PRIMITIVE_TYPE =~ IO.gt.* || PRIMITIVE_TYPE =~ ADVANCED.*PCIE*}] {
    puts $f "[get_property PRIMITIVE_TYPE $c] [get_property LOC $c] $c"
}
foreach c [get_cells -hierarchical -filter {REF_NAME =~ PCIE_2_1 || REF_NAME =~ GTPE2_*}] {
    puts $f "[get_property REF_NAME $c] [get_property LOC $c] $c"
}
close $f
report_cdc -details -file rpt_cdc.rpt

# Verify the round-trip budgets are actually applied at all four pads.
foreach port {ad9363_spi_clk lora_sck ad9363_spi_miso lora_miso} {
    set direction [expr {[string match "*miso" $port] ? "-from" : "-to"}]
    set path [get_timing_paths $direction [get_ports $port] -delay_type max -max_paths 1]
    if {![llength $path] || [get_property REQUIREMENT $path] != 6.0} {
        error "Missing 6 ns SPI timing budget on $port"
    }
    report_timing $direction [get_ports $port] -delay_type max -file rpt_$port.rpt
}
