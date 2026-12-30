#!/bin/bash
# Builds the FPGA bitstream. Needs yosys, nextpnr-ecp5 and ecppack.
#
#   ./build.sh            synthesis, then place and route with the default seed
#   ./build.sh synth      synthesis only                       -> work/gpuchip.json
#   ./build.sh pnr SEED   place and route one seed, and pack   -> gpuchip_sSEED.bit and .svf
set -eu
cd "$(dirname "$0")"
RIX=../external/RasterIX/rtl
DEFAULT_SEED=11

synth() {
    [ -d $RIX/Float/rtl ] || { echo "RasterIX is missing: git submodule update --init --recursive"; exit 1; }
    grep -q "parameter DS_RASTER" $RIX/RasterIX/RasterIXCoreIF.v \
        || { echo "RasterIX is not patched: git -C external/RasterIX apply ../RasterIX.patch"; exit 1; }

    rm -rf work && mkdir work
    cp -r $RIX/RasterIX $RIX/Float $RIX/3rdParty work/
    # simulation-only statements, and the variant this board does not use (Yosys runs out of memory on it)
    grep -rlE '\$(error|finish|display)' work/RasterIX --include='*.v' \
        | xargs sed -i -E 's/.*\$(error|finish|display).*/;/'
    rm -f work/RasterIX/RasterIXCoreEF.v work/RasterIX/RasterIX_EF.v

    echo "synthesis (about 10 minutes), log in work/yosys.log"
    yosys gpuchip.ys > work/yosys.log 2>&1 || { grep -m5 ERROR work/yosys.log; exit 1; }
}

pnr() {
    local out=work/s$1
    echo "place and route, seed $1 (about an hour), log in $out.log"
    PINS=pins.tsv nextpnr-ecp5 --85k --package CABGA381 --speed 8 \
        --json work/gpuchip.json --lpf ../rtl/gpu_chip.lpf --seed "$1" --pre-place place.py \
        --textcfg $out.config > $out.log 2>&1 || { grep -m5 ERROR $out.log; exit 1; }
    grep "Max frequency for clock" $out.log | tail -2

    # Two things nextpnr does not check: every SDRAM register has to sit in its pin (IOLOGIC), and the FMC data
    # pins have to switch direction within 10 ns.
    local io oe
    io=$(grep -oE "IOLOGIC: +[0-9]+/" $out.log | head -1 | grep -oE "[0-9]+")
    oe=$(grep "Max delay posedge .*clk_sdram -> <async>" $out.log | tail -1 | sed -E 's/.*: *([0-9.]+) ns.*/\1/')
    echo "registers in pins: ${io:-0} (at least 50), clock to asynchronous pins: ${oe:-?} ns (at most 10)"
    [ "${io:-0}" -ge 50 ] && awk -v d="${oe:-99}" 'BEGIN { exit !(d <= 10) }' \
        || { echo "do not use this seed"; exit 1; }

    # The chip on this board reports the ID of the LFE5UM-85F.
    ecppack --idcode 0x01113043 --svf gpuchip_s$1.svf $out.config gpuchip_s$1.bit
    echo "gpuchip_s$1.bit"
}

case "${1:-all}" in
    synth) synth ;;
    pnr)   pnr "${2:-$DEFAULT_SEED}" ;;
    all)   synth; pnr "$DEFAULT_SEED" ;;
    *)     sed -n '2,6p' "$0"; exit 1 ;;
esac
