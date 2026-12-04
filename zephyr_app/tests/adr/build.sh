#!/bin/sh
# Host experiments behind ADR_PLAN.md.  Output: build/ladder, build/opus_switch_test
#   ./build.sh [-DHDR=3] [-DMARGIN_MS=10] [-DCRC_ON=1]     (options for ladder.c)
#   build/ladder                            fastest codec that streams at each BW/SF
#   build/opus_switch_test <8kHz-mono-s16.raw> <switch every ms> [out-48k.raw] [f][r]
#       e.g. build/opus_switch_test ../../../codec2/raw/hts1a.raw 40
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$HERE/../../.." && pwd)
B=$HERE/build
mkdir -p "$B"
gcc -O1 "$@" -I"$R/lr20xx_driver/inc" "$HERE/ladder.c" "$R/lr20xx_driver/src/lr20xx_radio_lora.c" -lm -o "$B/ladder"
# fixed-point libopus for the host (shared with tests/host_sim if already built there)
OP=$HERE/../host_sim/build/opus
if [ ! -f "$OP/libopus.a" ]; then
  OP=$B/opus
  cmake -S "$R/opus" -B "$OP" -DCMAKE_BUILD_TYPE=Release -DOPUS_FIXED_POINT=ON \
        -DOPUS_ENABLE_FLOAT_API=OFF -DOPUS_DISABLE_INTRINSICS=ON > "$B/opus-cmake.log" 2>&1
  cmake --build "$OP" -j 8 > "$B/opus-build.log" 2>&1
fi
gcc -O1 -I"$R/opus/include" "$HERE/opus_switch_test.c" "$OP/libopus.a" -lm -o "$B/opus_switch_test"
echo "built $B/ladder $B/opus_switch_test"
