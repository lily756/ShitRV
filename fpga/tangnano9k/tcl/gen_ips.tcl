set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file dirname $script_dir]
set ips_dir    [file join $fpga_dir ips]
set tmp_proj   [file join $ips_dir _proj]
file delete -force $tmp_proj

create_project -name ip_gen_proj -dir $tmp_proj -pn GW1NR-LV9QN88PC6/I5 -device_version C -force
read_ipc [file join $ips_dir gowin_psram_hs gowin_psram_hs.ipc]
puts "ips: [get_ips PSRAM_Memory_Interface_HS_Top]"
generate_target [get_ips PSRAM_Memory_Interface_HS_Top]
exit
