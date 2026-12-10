#!/bin/sh
# One two-node run: node a talks, node b answers, node a talks again.
#   ./run.sh <rate 0..8> <seconds per over> <flags> [tag]
#   flags: T test mode (numbered frames)   B key with the PTT button
#          D node b also keys up during node a's first over
#          A manual ADR, using the rate argument as a rung index
#          N adaptive ADR, alternating SIM_ADR_TURNS overs (default 8)
#          P with N pins node a to rung 0
#          C with N collides the first two transmissions
#          E with N starts with two closely spaced overs from A
#          W exercises touchscreen commands while receiving, transmitting and idle
#          Y exercises retuning (build with SIM_RF_FREQ_HZ=915100000)
#          Z starts ADR through touch and UART, then exercises the fixed fallback
#          M with A sends a measurement burst within the given test duration
#          I uses the SF8/1000 16-byte measurement profile
#          J sends and scores a repeated payload for generator replay
#   env:   SIM_EXTRA_MS=n   lengthen each over by n ms (moves the PTT release
#                           relative to the packet boundaries)
#          SIM_LEVEL_IRQ=1  FIFO threshold flags are level- instead of edge-type
#          SIM_ADR_SNR_A/B= comma-separated per-over SNRs in quarter dB
#          SIM_ADR_JITTER_QDB= per-packet spread around a scripted SNR
#          SIM_DROP_ADR_A/B=announce|end|stream|header|fade|gate_at|gate_below
#                           |payload|payload_right|check_byte|check_end
#          SIM_DROP_ADR_A_OVER/B_OVER= optional 1-based over for the fault
#          SIM_SPK=1        save what node b's speaker played (16-bit mono)
# Logs: build/out/<tag>.a.log, <tag>.b.log
HERE=$(cd "$(dirname "$0")" && pwd)
B=${SIM_BUILD_DIR:-$HERE/build}
BIN=${SIM_BIN:-$B/sim}
rate=$1; secs=$2; flags=$3; tag=${4:-r$1$3}
mkdir -p "$B/out"; ab=$B/out/ab.$tag.$$; ba=$B/out/ba.$tag.$$; rm -f "$ab" "$ba"; mkfifo "$ab" "$ba"
trap 'rm -f "$ab" "$ba"' EXIT
export ASAN_OPTIONS=detect_leaks=0 UBSAN_OPTIONS=print_stacktrace=1
SIM_DROP_ADR="${SIM_DROP_ADR_B:-}" SIM_DROP_ADR_OVER="${SIM_DROP_ADR_B_OVER:-}" SIM_ADR_SNR="${SIM_ADR_SNR_B:-}" \
SIM_SPK_FILE=${SIM_SPK:+$B/out/$tag.b.spk} "$BIN" b "$ba" "$ab" "$rate" "$secs" "$flags" > "$B/out/$tag.b.log" 2>&1 &
bpid=$!
SIM_DROP_ADR="${SIM_DROP_ADR_A:-}" SIM_DROP_ADR_OVER="${SIM_DROP_ADR_A_OVER:-}" SIM_ADR_SNR="${SIM_ADR_SNR_A:-}" \
SIM_SPK_FILE= "$BIN" a "$ab" "$ba" "$rate" "$secs" "$flags" > "$B/out/$tag.a.log" 2>&1
a_status=$?
wait "$bpid"
b_status=$?
[ "$a_status" -eq 0 ] && [ "$b_status" -eq 0 ]
