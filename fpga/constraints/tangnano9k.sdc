# Timing constraints for ChronosRT FPGA Safety Supervisor on Tang Nano 9K (27 MHz)
# Period = 1000 / 27 = 37.037 ns
create_clock -name clk_sys -period 37.037 [get_ports {clk_sys}]
