set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file dirname $script_dir]
set ips_dir    [file join $fpga_dir ips]
set psram_dir  [file join $ips_dir gowin_psram_hs]
set gowin_app  "/Volumes/SSB/Applications/GowinIDE.app"
if {[info exists ::env(GOWIN_APP)]} { set gowin_app $::env(GOWIN_APP) }
set src_ip_dir [file join $gowin_app Contents Resources Gowin_EDA IDE ipcore PSRAM_HS psram_hs_1ch]

file mkdir $psram_dir
foreach f {PSRAM_TOP.v psram_code.v psram_local_define.v psram_local_param.v} {
    file copy -force [file join $src_ip_dir $f] [file join $psram_dir $f]
}

# Enforce verified GW1NR-LV9QN88PC6/I5 (QFN88P) SiP PSRAM clock bonding defines & params
# (Official Gowin 1CH/2CH RefDesign: Die 0 single-ended CK0, Die 1 diff CK1 with clock_reverse!)
set fh [open [file join $psram_dir psram_define.v] "w"]
puts $fh "`define EBR_BASED"
puts $fh "`define module_name_psram PSRAM_Memory_Interface_HS_Top"
puts $fh "`define clock_reverse"
puts $fh "`define CK0_SINGLE"
puts $fh "`define CK1_DIFF"
puts $fh "`define burst16"
close $fh

set fh [open [file join $psram_dir psram_param.v] "w"]
puts $fh "parameter Memory_Clock = 72;"
puts $fh "parameter PSRAM_WIDTH = 8;"
puts $fh "parameter DQ_WIDTH = 16;"
puts $fh "parameter ADDR_WIDTH = 21;"
puts $fh "parameter Burst_Length = \"16_Bytes\";"
puts $fh "parameter burst_num = 4;"
puts $fh "parameter Fixed_Latency_Enable = \"Fixed\";"
puts $fh "parameter Initial_Latency = 6;"
puts $fh "parameter Drive_Strength = 50;"
puts $fh "parameter Deep_Power_Down = \"OFF\";"
puts $fh "parameter Hybrid_Sleep_Mode = \"OFF\";"
puts $fh "parameter Refresh_Rate = \"normal\";"
puts $fh "parameter PASR = \"full\";"
puts $fh "parameter C0_Reverse_Clk = \"false\";"
puts $fh "parameter C0_Diff_Clk = \"false\";"
puts $fh "parameter C1_Reverse_Clk = \"true\";"
puts $fh "parameter C1_Diff_Clk = \"true\";"
close $fh

puts "=== Verified GW1NR-9C PSRAM_HS IP + clock_reverse + CK0_SINGLE/CK1_DIFF ready ==="
exit
