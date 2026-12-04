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
mkdir -p "$B"

# libopus for the host: fixed point, like the firmware
if [ ! -f "$B/opus/libopus.a" ]; then
  cmake -S "$R/opus" -B "$B/opus" -DCMAKE_BUILD_TYPE=Release -DOPUS_FIXED_POINT=ON \
        -DOPUS_ENABLE_FLOAT_API=OFF -DOPUS_DISABLE_INTRINSICS=ON > "$B/opus-cmake.log" 2>&1
  cmake --build "$B/opus" -j 8 > "$B/opus-build.log" 2>&1
fi

CF="-std=gnu11 -O1 -g -pthread -Wall -Wno-unused-function $SAN \
 -I$HERE/shim -I$A -I$A/radio -I$R/opus_wrapper -I$R/opus/include -I$D/inc \
 -DENABLE_LR20XX -DMODEM_LORA -DCONFIG_APP_RF_FREQ_HZ=917600000 -DCONFIG_APP_TX_DBM=-5 \
 -DCONFIG_APP_CODEC_STACK_SIZE=32768 -DCONFIG_MAIN_THREAD_PRIORITY=4"
O=$B/obj_$OUT; mkdir -p "$O"
# the application, unmodified
for f in $A/stream.c $A/console.c $A/sine_table.c $A/radio/radio.c $A/radio/radio_lr20xx.c $A/radio/lr20xx.c \
         $D/src/lr20xx_system.c $D/src/lr20xx_radio_common.c $D/src/lr20xx_radio_fifo.c \
         $D/src/lr20xx_workarounds.c $D/src/lr20xx_regmem.c $D/src/lr20xx_radio_lora.c \
         $HERE/sim_kernel.c $HERE/sim_radio.c $HERE/sim_audio.c $HERE/sim_main.c; do
  gcc $CF -c "$f" -o "$O/$(basename "$f" .c).o"
done
gcc $CF -Dmain=app_main -c "$A/main.c" -o "$O/main.o"
gcc $CF -include stdio.h -c "$R/opus_wrapper/opus_wrapper.c" -o "$O/opus_wrapper.o"
gcc $CF "$O"/*.o "$B/opus/libopus.a" -lm -o "$B/$OUT"
echo "built $B/$OUT"
