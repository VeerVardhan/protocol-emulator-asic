#!/bin/bash
cd /tmp/feas
top=$1; files=$2; params=$3; lib=${LIB:-pdk/slow.lib}; log=syn/$top${TAG}.log
yowasp-yosys -l $log -p "read_verilog -sv $files; $params hierarchy -top $top; synth -top $top -flatten; dfflegalize -cell \$_DFF_P_ 01 -cell \$_DFF_PN0_ 01 -cell \$_DLATCH_P_ x; dfflibmap -liberty $lib; abc -liberty $lib -script syn/abc.script; opt_clean -purge; stat -liberty $lib; write_verilog -noattr -noexpr syn/$top${TAG}_net.v" >/dev/null 2>&1 || { echo "FAIL $top"; grep -i error $log | head; exit 1; }
cells=$(grep -E "cells$" $log | tail -1 | awk '{print $1}')
area=$(grep -E "Chip area" $log | tail -1 | grep -oE "[0-9.]+$")
dly=$(grep -oE "Delay =[ ]*[0-9.]+ ps" $log | tail -1)
ff=$(grep -E "^ +[0-9]+ .*sg13g2_(s?df|dl)" $log | awk '{s+=$1} END{print s}')
echo "$top$TAG cells=$cells ff=$ff area_um2=${area%.*} $dly"
cat > syn/$top${TAG}.tcl <<T
read_liberty /tmp/feas/$lib
read_verilog /tmp/feas/syn/$top${TAG}_net.v
link_design $top
create_clock -name clk -period 16.667 [get_ports clk]
set_input_delay 2 -clock clk [delete_from_list [all_inputs] [get_ports clk]]
set_output_delay 2 -clock clk [all_outputs]
set_load 0.01 [all_outputs]
report_checks -path_delay max -fields {fanout} -digits 2 -group_count 1
report_wns
T
/tmp/mamba/envs/sta/bin/sta -exit syn/$top${TAG}.tcl > syn/$top${TAG}.sta 2>&1
echo "   STA(slow 1.08V/125C, no wires): $(grep -E 'wns' syn/$top${TAG}.sta) $(grep -E 'data arrival time' syn/$top${TAG}.sta | head -1)"
