# Generate Official Gowin IPs for Tang Nano 9K (GW1NR-LV9QN88PC6/I5, GW1NR-9C)
set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file dirname $script_dir]
set ips_dir    [file join $fpga_dir ips]
set tmp_proj   [file join $ips_dir _proj]
file delete -force $tmp_proj
file mkdir $ips_dir

create_project -name ip_gen_proj -dir $tmp_proj -pn GW1NR-LV9QN88PC6/I5 -device_version C -force

puts "=== Generating Gowin DVI TX IP from .ipc ==="
read_ipc [file join $ips_dir gowin_dvi_tx gowin_dvi_tx.ipc]
generate_target [get_ips gowin_dvi_tx]

puts "=== Gowin IP generation complete ==="
exit
