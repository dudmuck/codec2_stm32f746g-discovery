#!/bin/sh
# Build the host simulation of the transceiver application.
#   ./build.sh                                   -> build/sim (AddressSanitizer + UBSan)
#   ./build.sh sim_tsan "-fsanitize=thread"      -> build/sim_tsan
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$HERE/../../.." && pwd)
A=$R/zephyr_app/src
D=$R/lr20xx_driver
B=${SIM_BUILD_DIR:-$HERE/build}
OUT=${1:-sim}
SAN=${2:--fsanitize=address,undefined -fno-omit-frame-pointer}
RF_FREQ_HZ=${SIM_RF_FREQ_HZ:-917600000}
mkdir -p "$B"

# libopus for the host: fixed point, like the firmware
if [ ! -f "$B/opus/libopus.a" ]; then
  cmake -S "$R/opus" -B "$B/opus" -DCMAKE_BUILD_TYPE=Release -DOPUS_FIXED_POINT=ON \
        -DOPUS_ENABLE_FLOAT_API=OFF -DOPUS_DISABLE_INTRINSICS=ON > "$B/opus-cmake.log" 2>&1
  cmake --build "$B/opus" -j 8 > "$B/opus-build.log" 2>&1
fi

# Native Codec2 for the ADR stream, with the same three speech modes.
# The stamp names the submodule commit, so that moving it rebuilds the library.
C2_STAMP=$B/codec2/.adr-700c-$(git -C "$R/codec2" rev-parse HEAD)
if [ ! -f "$B/codec2/src/libcodec2.a" ] || [ ! -f "$C2_STAMP" ]; then
  rm -rf "$B/codec2"
  cmake -S "$R/codec2" -B "$B/codec2" -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF \
        -DCMAKE_C_FLAGS="-ffunction-sections -fdata-sections -DCODEC2_MODE_EN_DEFAULT=0 -DCODEC2_MODE_3200_EN=1 -DCODEC2_MODE_1600_EN=1 -DCODEC2_MODE_700C_EN=1" \
        > "$B/codec2-cmake.log" 2>&1
  cmake --build "$B/codec2" --target codec2 -j 8 > "$B/codec2-build.log" 2>&1
  touch "$C2_STAMP"
fi

CF="-std=gnu11 -O1 -g -pthread -Wall -Wno-unused-function $SAN \
 -I$R/codec2/src -I$B/codec2 -DCONFIG_APP_ADR=1 -DCONFIG_APP_ADR_FALLBACK_RATE=3 -I$HERE/shim -I$A -I$A/radio -I$R/opus_wrapper -I$R/opus/include -I$D/inc \
 -DENABLE_LR20XX -DMODEM_LORA -DCONFIG_APP_RF_FREQ_HZ=$RF_FREQ_HZ -DCONFIG_APP_TX_DBM=-5 -DCONFIG_APP_ADR_BENCH_TX_ROW=0 \
 -DCONFIG_APP_CODEC_STACK_SIZE=32768 -DCONFIG_MAIN_THREAD_PRIORITY=4"
O=$B/obj_$OUT; mkdir -p "$O"
# the application, unmodified
for f in $A/adr_codec.c $A/codec2_resample.c $A/adr_format.c $A/adr_policy.c $A/adr_stream.c $A/stream.c $A/console.c $A/sine_table.c $A/radio/radio.c $A/radio/radio_lr20xx.c $A/radio/lr20xx.c \
         $D/src/lr20xx_system.c $D/src/lr20xx_radio_common.c $D/src/lr20xx_radio_fifo.c \
         $D/src/lr20xx_workarounds.c $D/src/lr20xx_regmem.c $D/src/lr20xx_radio_lora.c \
         $HERE/sim_kernel.c $HERE/sim_radio.c $HERE/sim_audio.c $HERE/sim_main.c; do
  gcc $CF -c "$f" -o "$O/$(basename "$f" .c).o"
done
gcc $CF -Dmain=app_main -c "$A/main.c" -o "$O/main.o"
gcc $CF -include stdio.h -c "$R/opus_wrapper/opus_wrapper.c" -o "$O/opus_wrapper.o"
gcc $CF "$O"/*.o "$B/opus/libopus.a" "$B/codec2/src/libcodec2.a" -Wl,--gc-sections -lm -o "$B/$OUT"
gcc $CF "$HERE/adr_policy_test.c" "$O/adr_policy.o" "$O/adr_format.o" -o "$B/adr_policy_test"
gcc $CF "$HERE/channel_scan_test.c" "$A/channel_scan_math.c" -lm -o "$B/channel_scan_test"
echo "built $B/$OUT"
