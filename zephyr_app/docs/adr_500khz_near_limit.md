# ADR v3 near-limit recheck

Measured on 2026-12-07 with format v3 firmware (`ec68a7d`) and both newer
LR2021 shields at 917.6 MHz. Board B sent to Board A at PA row 8 through
the marked 20 dB fixed pad and LDA, matching the direction used for
the Section 9.7 calibration. The 0 dB LDA reference received all
24 packets, with median signal RSSI of −99 dBm.

The threshold check used 200 numbered packets per attenuation cell and
the full packet length and 1000 kHz modulation of each rung. PER counts
missing and corrupt packets. The SNR is the median for correctly
received packets. The fit pools non-monotonic PER cells before
interpolation at 1% and rounds SNR toward stronger signal to 0.25 dB,
as in Section 9.7. The rounded fit is compared with the active threshold.

The gate check used numbered frames in actual ADR overs on rungs 3–7.
For each rung, the held over used the calibration cell nearest 1% PER.
Separate short overs changed only the attenuation during the 500 kHz
announce, then restored the same near-limit attenuation for the 1000 kHz
stream. The console logs give the raw announce SNR, the normalized SNR
used for the first early frames, and the gate threshold. Packet error
counts for these overs exclude the announce and a header-only end.

## Receive thresholds

A cell that directly measured 1% PER supplied the threshold where
interpolation was unnecessary. All seven rounded estimates are within
0.5 dB of the active Section 9.7 thresholds. The firmware retains the
active thresholds.

| Rung | LDA at 1% PER (dB) | Fitted SNR (dB) | Rounded SNR (dB) | Active Section 9.7 SNR (dB) | Rounded minus active (dB) |
|---:|---:|---:|---:|---:|---:|
| 1 | 12.57 | −4.33 | −4.25 | −4.75 | +0.50 |
| 2 | 15.47 | −7.25 | −7.25 | −7.25 | 0.00 |
| 3 | 18.70 | −10.25 | −10.25 | −10.25 | 0.00 |
| 4 | 21.30 | −13.00 | −13.00 | −12.75 | −0.25 |
| 5 | 24.17 | −16.08 | −16.00 | −15.75 | −0.25 |
| 6 | 26.90 | −19.00 | −19.00 | −18.50 | −0.50 |
| 7 | 30.13 | −21.75 | −21.75 | −21.75 | 0.00 |

[Per-cell packet counts and SNR](adr_500khz_threshold_recheck.csv)

## Early-frame gate

| Rung | Held LDA (dB) | Held stream PER | Held frames played / sent | Held corrupt frames played | Held intact frames concealed | Early frames gated after weak announce |
|---:|---:|---:|---:|---:|---:|---:|
| 3 | 18.7 | 0.00% | 150 / 150 | 0 | 0 | 1 |
| 4 | 21.3 | 0.00% | 205 / 205 | 0 | 0 | 3 |
| 5 | 24.3 | 1.92% | 204 / 205 | 2 | 1 | 3 |
| 6 | 26.9 | 0.00% | 621 / 621 | 0 | 0 | 11 |
| 7 | 30.0 | 0.00% | 425 / 425 | 0 | 0 | 7 |

All five stronger announces passed the early frames. The rung 3 held
announce was exactly on its gate and likewise passed. Every weak
announce crossed below its gate after the 2.75 dB correction, and
the receiver muted all 25 early frames from the five first packets.
Each first stream packet arrived with sequence zero. The 500 kHz
announce correction in the console traces was 11 quarter-dB in
all 15 overs.

In the held rung 5 over, one bad payload CRC left two corrupt early
frames played and caused one intact last frame to be concealed. The
rung 7 weak-announce over also played two corrupt early frames from
a later packet that failed CRC. These are the early-play and
last-frame CRC trade-offs recorded in Section 9.2. All overs
received the end flag with zero TX queue overflows or mic overruns.
Both boards returned to fixed 64K, PA row 8, LDA at 0 dB.

[Per-over gate and CRC counters](adr_500khz_gate_recheck.csv)
