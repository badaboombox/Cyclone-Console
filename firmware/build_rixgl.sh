#!/bin/sh
# Compiles the RasterIX driver (lib/gl) into librixgl.a, JOBS files at a time. Called by the Makefile, which sets
# OBJDIR, RIXGL_DIR, CXX, CXXFLAGS, RIX_OPT_HOT, AR and OUT.
set -e

: "${OBJDIR:?}" "${RIXGL_DIR:?}" "${CXX:?}" "${AR:?}" "${OUT:?}"
JOBS=${JOBS:-6}

rm -rf "$OBJDIR"
mkdir -p "$OBJDIR"

n=0
for f in "$RIXGL_DIR"/lib/gl/*.cpp \
         "$RIXGL_DIR"/lib/gl/*/*.cpp \
         "$RIXGL_DIR"/lib/gl/*/*/*.cpp \
         "$RIXGL_DIR"/lib/gl/*/*/*/*.cpp; do
    [ -f "$f" ] || continue
    # the path becomes part of the name: lib/gl has files with equal names, and the linker script picks by it
    o="$OBJDIR/$(echo "${f#"$RIXGL_DIR"/}" | sed 's,[/.],_,g').o"
    # the one file that is faster and smaller with its own optimisation level; the last -O wins
    case "$f" in
        */renderer/Rasterizer.cpp) extra="${RIX_OPT_HOT:-}" ;;
        *)                         extra="" ;;
    esac
    # shellcheck disable=SC2086
    $CXX -c $CXXFLAGS $extra "$f" -o "$o" &
    n=$((n + 1))
    [ $((n % JOBS)) -ne 0 ] || wait
done
wait

built=$(ls "$OBJDIR" | wc -l)
[ "$built" -eq "$n" ] || { echo "only $built of $n driver files compiled"; exit 1; }
rm -f "$OUT"
$AR rcs "$OUT" "$OBJDIR"/*.o
echo "librixgl.a: $n objects"
