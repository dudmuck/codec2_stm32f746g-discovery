# RF channel selection bench check

Tested on 2026-12-08 with two newer LR2021 shields. Board A and Board B
were connected through the marked 20 dB fixed pad and Vaunix LDA-802EH.
Both boards used PA row 8 with `CONFIG_APP_TX_DBM=-5`. The firmware
calibrated the LF receive path at 908, 916, and 924 MHz at startup. The
LDA frequency was set to the transmitting channel for each check.

## Link checks

These checks used numbered frames and 0 dB of LDA attenuation. The ADR
transmitter was pinned to rung 1 (Opus 48K). Each successful ADR over
ended on the end flag, with zero concealed frames or bad packets.

| Mode | A channel | B channel | Direction | Received / sent |
|---|---:|---:|:---:|---:|
| Fixed 64K | 0 | 0 | A → B | 41 / 41 |
| Fixed 64K | 0 | 0 | B → A | 41 / 41 |
| ADR | 0 | 0 | A → B | 63 / 63 |
| ADR | 0 | 0 | B → A | 62 / 62 |
| Fixed 64K | 23 | 23 | A → B | 41 / 41 |
| Fixed 64K | 23 | 23 | B → A | 41 / 41 |
| ADR | 23 | 23 | A → B | 63 / 63 |
| ADR | 23 | 23 | B → A | 62 / 62 |
| ADR | 14 | 15 | A → B | 0 / 63 |
| ADR | 14 | 15 | B → A | 0 / 62 |
| ADR, rematched | 14 | 14 | A → B | 62 / 62 |
| ADR, rematched | 14 | 14 | B → A | 62 / 62 |

The mismatch produced no received announce or stream in either direction.
The next over in each direction passed after rematching at 917.6 MHz,
without resetting either board.

The host simulation verified stepping in both directions from an off-grid
915.1 MHz boot, both channel limits, refusal during transmit or receive,
and refusal while ADR measurement RX was active. The bench used the
console, which posts the same channel commands as the touchscreen.

## Rung 7 sensitivity

Board B sent 200 numbered 68-byte packets per attenuation cell at
SF12 / 1000 kHz. Packet error rate includes missing and corrupt packets.
SNR and signal RSSI are medians of the correctly received packets.
The 1% PER estimates interpolate between the adjacent cells bracketing 1%.

| Channel | Frequency (MHz) | LDA at 1% PER (dB) | SNR at 1% PER (dB) |
|---:|---:|---:|---:|
| 0 | 903.6 | 29.70 | −21.75 |
| 14 | 917.6 | 29.50 | −21.75 |
| 23 | 926.6 | 29.70 | −22.00 |

Across the three channels, the fitted SNR varied by 0.25 dB and the
fitted LDA attenuation varied by 0.20 dB.

At channel 14 the fitted SNR was −21.75 dB, exactly the active rung 7
threshold and the fitted SNR from the [Section 9.8 recheck](adr_500khz_near_limit.md).
The 29.50 dB LDA estimate was 0.26 dB below the most recent
[pre-change measurement](fhss_go_no_go.md) and 0.63 dB below the older
Section 9.8 LDA estimate of 30.13 dB. The Section 9.8 tolerance of
0.5 dB applied to the receive SNR threshold. The LDA estimates measure
the full conducted path and use 200-packet cells near a 1% error rate.

| Channel | LDA (dB) | Good / sent | Wrong | Missing | PER | Median SNR (dB) | Median signal RSSI (dBm) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 29.1 | 200 / 200 | 0 | 0 | 0.0% | −21.50 | −128 |
| 0 | 29.7 | 198 / 200 | 1 | 1 | 1.0% | −21.75 | −129 |
| 0 | 30.3 | 194 / 200 | 6 | 0 | 3.0% | −22.00 | −129 |
| 14 | 29.1 | 200 / 200 | 0 | 0 | 0.0% | −21.25 | −128 |
| 14 | 29.7 | 197 / 200 | 2 | 1 | 1.5% | −22.00 | −129 |
| 14 | 30.3 | 188 / 200 | 9 | 3 | 6.0% | −22.25 | −129 |
| 23 | 29.1 | 200 / 200 | 0 | 0 | 0.0% | −20.75 | −128 |
| 23 | 29.7 | 198 / 200 | 0 | 2 | 1.0% | −22.00 | −128 |
| 23 | 30.3 | 194 / 200 | 5 | 1 | 3.0% | −22.25 | −129 |

All nine cells had zero duplicates and FIFO overflows.

## CAD bench exit

With the optional CAD bench build on Board A, both boards selected
channel 15 (918.6 MHz). A received 63 of 63 ADR frames from B before
running CAD acquisition. Exiting CAD restored A to 918.6 MHz and A
received all 63 frames in the next over.
