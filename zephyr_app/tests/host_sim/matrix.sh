#!/bin/sh
# matrix.sh <secs> <flags> <tagprefix>: all 9 rates in parallel, then a summary table.
# Each row: frames a put on air vs. what b counted, and the same for b -> a.
# Set SIM_MATRIX_JOBS=1..9 to limit concurrent real-time simulators.
HERE=$(cd "$(dirname "$0")" && pwd)
B=${SIM_BUILD_DIR:-$HERE/build}
secs=$1; flags=$2; pre=$3
jobs=${SIM_MATRIX_JOBS:-9}
case "$jobs" in
  [1-9]) ;;
  *) echo 'SIM_MATRIX_JOBS must be between 1 and 9' >&2; exit 2 ;;
esac
batch=0
for r in 0 1 2 3 4 5 6 7 8; do
  "$HERE/run.sh" "$r" "$secs" "$flags" "$pre$r" &
  batch=$((batch + 1))
  if [ "$batch" -eq "$jobs" ]; then
    wait
    batch=0
  fi
done
wait
get() { sed -n "s/.*$2=\([0-9]*\).*/\1/p" $1 | tail -1; }
printf "%-4s | %-28s | %-28s | %s\n" rate "a->b sent/recv+drop dup cor" "b->a sent/recv+drop dup cor" "underfl aborts problems verdict"
for r in 0 1 2 3 4 5 6 7 8; do
  a=$B/out/$pre$r.a.log; b=$B/out/$pre$r.b.log
  bpf=$(sed -n 's/.*_bytes_per_frame:\([0-9]*\).*/\1/p' $a | head -1)
  rate=$(sed -n 's/.*UART selected rate: \(.*\)/\1/p' $a | tr -d '\r')
  sa=$(( $(get $a air_bytes) / bpf )); sb=$(( $(get $b air_bytes) / bpf ))
  la=$(grep -a "Test stats" $a | tail -1); lb=$(grep -a "Test stats" $b | tail -1)
  fa=$(echo "$la" | sed -n 's/.*frames=\([0-9]*\).*/\1/p'); da=$(echo "$la" | sed -n 's/.*dropped=\([0-9]*\).*/\1/p')
  fb=$(echo "$lb" | sed -n 's/.*frames=\([0-9]*\).*/\1/p'); db=$(echo "$lb" | sed -n 's/.*dropped=\([0-9]*\).*/\1/p')
  ua=$(echo "$la" | sed -n 's/.*dup=\([0-9]*\).*/\1/p'); ca=$(echo "$la" | sed -n 's/.*corrupt=\([0-9]*\).*/\1/p')
  ub=$(echo "$lb" | sed -n 's/.*dup=\([0-9]*\).*/\1/p'); cb=$(echo "$lb" | sed -n 's/.*corrupt=\([0-9]*\).*/\1/p')
  uf=$(( $(get $a tx_underflow_bytes) + $(get $b tx_underflow_bytes) )); ab=$(( $(get $a tx_aborts) + $(get $b tx_aborts) ))
  prob=$(cat $a $b | grep -a -c -E "AddressSanitizer|runtime error|TX underflow|TX_SLOW|stillTxing|overflow prevented|FIFO overflow|SIM:|CORRUPT|DUP|Encode|TX start failed")
  v=PASS
  case "$flags" in
    *D*) [ "$((fb + db))" -le "$sa" ] && [ "$fa" = "$sb" ] || v=CHECK ;;
    *)   [ "$fb" = "$sa" ] && [ "$fa" = "$sb" ] && [ "$db$da" = "00" ] || v=FAIL ;;
  esac
  [ "$ua$ca$ub$cb$prob" = "00000" ] || v=FAIL
  printf "%-4s | %5s / %5s + %-4s %2s %2s  | %5s / %5s + %-4s %2s %2s  | %4s %4s %4s  %s\n" "$rate" "$sa" "$fb" "$db" "$ub" "$cb" "$sb" "$fa" "$da" "$ua" "$ca" "$uf" "$ab" "$prob" "$v"
done
