#!/bin/sh
# Hierarchical QoR check for hierarchy_timing + abc -use_timing_attrs.
#
#   NANGATE=/path/to/NangateOpenCellLibrary_typical.lib \
#     sh examples/hierarchy_timing/measure.sh
#
# The liberty is not shipped here. Nangate45 typical from OpenROAD
# flow-scripts is a usable open library (time_unit 1ns).
set -eu
cd "$(dirname "$0")/../.."
LIB=${NANGATE:?set NANGATE to a liberty file}
YOSYS=${YOSYS:-yosys}
PERIOD=${PERIOD:-8000}
PS_PER_LEVEL=${PS_PER_LEVEL:-50}
OUT=${OUT:-/tmp/hierarchy-timing-qor}
mkdir -p "$OUT"
python3 examples/hierarchy_timing/gen_chain.py --stages 8 --width 16 --depth 4 > "$OUT/chain.v"

run() {
	tag=$1
	extra=$2
	"$YOSYS" -q -l "$OUT/$tag.log" -p "
		read_verilog $OUT/chain.v
		hierarchy -top top
		proc; opt
		techmap; opt_clean
		$extra
		stat -liberty $LIB
		write_blif -impltf $OUT/$tag.blif
	"
	"$YOSYS" -q -p "read_blif $OUT/$tag.blif; hierarchy -top top; flatten; write_blif -impltf $OUT/${tag}_flat.blif"
}

run base "abc -liberty $LIB -D $PERIOD"
run timed "hierarchy_timing -top top -period $PERIOD -ps_per_level $PS_PER_LEVEL; abc -liberty $LIB -D $PERIOD -use_timing_attrs"
echo "Logs and BLIF are in $OUT"
echo "Chip area lines:"
grep "Chip area for top module" "$OUT/base.log" "$OUT/timed.log"
