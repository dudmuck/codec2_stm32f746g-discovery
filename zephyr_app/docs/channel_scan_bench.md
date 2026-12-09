# Startup channel scan bench checks

Measured on 2026-12-09 with both newer LR2021 shields and the existing
Board A → marked 20 dB fixed pad → Vaunix LDA-802EH → Board B path. The
scan used continuous FSK receive at the 24 channel centres. The scanner
took 64 half-dB RSSI reads per channel, averaged the readings in linear
power, and kept four sweeps per bar. For conducted transmission the
boards used PA row 8 with `CONFIG_APP_TX_DBM=-5`.

## Quiet baseline and timing

At LDA 120 dB, each board recorded 25 sweeps with the 1111 kHz filter
and 25 more with the 111 kHz comparison filter. The floor is the median
across the 24 channel means. Sweep time covers the RF retunes, RSSI
reads, and per-channel averages.

| Board | Filter (kHz) | Floor (dBm) | Channel means (dBm) | Median sweep (ms) | Sweep range (ms) |
|---|---:|---:|---:|---:|---:|
| A | 1111 | −107.95 | −108.25 to −107.56 | 68.93 | 68.85–69.13 |
| A | 111 | −118.10 | −118.45 to −117.25 | 68.98 | 68.87–69.11 |
| B | 1111 | −108.27 | −108.59 to −108.09 | 69.13 | 68.92–69.35 |
| B | 111 | −117.99 | −118.22 to −117.40 | 68.99 | 68.91–69.15 |

The wider filter raised the floor by 10.15 dB on A and 9.72 dB on B.
The 1111 kHz channel means spanned at most 0.69 dB on either board.
Channel 21, which includes the 925 MHz crystal harmonic candidate, was
within 0.12 dB of each board's median.

The following are sample standard deviations in dB of non-overlapping
groups at channel 14. The 256-read column uses six groups of four sweeps.
The wide-filter scatter decreased throughout the measured range of group
sizes.

| Board | Filter (kHz) | N = 1 | N = 4 | N = 16 | N = 64 | N = 256 |
|---|---:|---:|---:|---:|---:|---:|
| A | 1111 | 3.075 | 1.589 | 0.715 | 0.373 | 0.109 |
| B | 1111 | 3.142 | 1.707 | 0.822 | 0.391 | 0.171 |
| A | 111 | 3.029 | 1.728 | 1.070 | 0.569 | 0.347 |
| B | 111 | 3.123 | 1.611 | 0.768 | 0.442 | 0.228 |

[Per-channel sweeps](channel_scan_baseline.csv) ·
[Channel 14 raw RSSI samples](channel_scan_baseline_raw.csv)

## Level response

Board B sent a carrier at 917.6 MHz while A scanned. The carrier at
LDA 0 read −100.5 dBm on the bar and −100.2 dBm on the peak, against the
previous bench reference of about −100 dBm. The bar measures signal
plus noise. After subtracting the quiet channel's linear power, the
carrier estimate fell by 9.62 dB between LDA 0 and 10 dB.

The quiet mean on channel 14 was −108.13 dBm. The table excludes the
first three updates from the detection denominator so every scored
bar represents four sweeps. The weakest tested signal meeting the
90% criterion was at LDA 12 dB.

| LDA (dB) | Median bar (dBm) | Peak (dBm) | Updates ≥1 dB above quiet |
|---:|---:|---:|---:|
| 0 | −100.50 | −100.2 | 22 / 22 |
| 10 | −106.30 | −105.6 | 22 / 22 |
| 11 | −106.65 | −106.0 | 22 / 22 |
| 12 | −106.85 | −105.7 | 21 / 22 |
| 13 | −107.05 | −106.0 | 13 / 22 |
| 14 | −107.45 | −106.5 | 3 / 22 |
| 15 | −107.60 | −106.6 | 2 / 22 |
| 20 | −107.95 | −107.0 | 0 / 22 |

[Per-sweep level response](channel_scan_level_response.csv)

## Filter shape

The carrier offset is relative to channel 14. At each offset the
LDA was at 0 dB and set to the carrier frequency. Both midpoint tones
appeared in both adjacent channels, 1.4–1.6 dB down from the
−100.5 dBm centre reference.

| Offset (kHz) | Channel 13 (dBm) | Channel 14 (dBm) | Channel 15 (dBm) |
|---:|---:|---:|---:|
| −600 | −100.80 | −103.00 | −107.95 |
| −500 | −102.10 | −102.10 | −108.15 |
| −300 | −104.00 | −99.95 | −107.80 |
| 0 | −108.10 | −100.50 | −107.95 |
| +300 | −107.85 | −100.00 | −104.00 |
| +500 | −108.05 | −101.90 | −101.95 |
| +600 | −108.20 | −103.00 | −100.70 |

[Per-sweep filter shape](channel_scan_filter_shape.csv)

## Strong carriers and packet signals

At LDA 0 dB, carriers at the centres of channels 3, 14, and 20 raised
the corresponding bars by 7.31, 7.73, and 7.42 dB. The largest rise
on any other channel in these captures was 0.45 dB.

| Signal on channel 14 | Median bar (dBm) | Peak (dBm) | Median sweep (ms) |
|---|---:|---:|---:|
| Quiet | −108.10 | −106.9 | 69.00 |
| ADR over | −100.40 | −100.0 | 69.01 |
| Fixed 64K over | −102.45 | −100.0 | 68.99 |

The scanner completed all 25 sweeps in both packet captures. With ADR,
the largest rise off channel 14 was 0.50 dB. With fixed 64K, adjacent
channels 13 and 15 rose 1.03 and 1.45 dB. Every other channel rose at
most 0.13 dB in that capture. The fixed 64K adjacent-channel rise is
an exception to the plan's expectation of unchanged off-channel
readings. It was confined to the adjacent filters while sweep
timing stayed stable.

[Strong carriers](channel_scan_strong_signals.csv) ·
[Packet signal captures](channel_scan_packet_signals.csv)

## BACK, USE and reset

BACK returned to the startup menu at 917.6 MHz on both boards. After
both boards used channel 3 from the scan and selected a rate, each
received 63 of 63 frames in the ADR over from the other board. Reset
restored 917.6 MHz.

The conducted checks used the serial console. The normal LoRa builds
also opened the scan, reported 24 bars in one sweep log, and returned
to the rate menu. The FSK build, scan-disabled build, host scan
arithmetic and channel tests, nine fixed rates, and host ADR matrix
passed.

## Radio-screen channel setting

The existing band-end, channel mismatch, and rung 7 flatness measurements
cover Section 5 check 7. [RF channel selection bench check](rf_channel_selection.md)
