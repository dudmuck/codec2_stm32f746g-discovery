# FHSS work item 1

The sensitivity comparison uses both newer LR2021 shields, with the
marked 20 dB fixed pad and Vaunix LDA in the cable path. The radios ran
at 917.6 MHz on PA row 8. The 0 dB LDA reference received 16 of 16
packets in each direction. The measurements use relative LDA readings
and assume the PA output is comparable across bandwidths.

## Packet sensitivity

Each threshold cell sent 200 numbered packets at the full audio-packet
length for its mode. PER counts missing and corrupt packets. The fit
pools adjacent cells with non-monotonic PER and interpolates at 1%.
Higher LDA means the link tolerated more attenuation.

| Candidate and ADR comparison | Direction | Candidate LDA at 1% PER | ADR LDA at 1% PER | Candidate minus ADR |
|---|---|---:|---:|---:|
| H0 vs rung 6, Codec2 3200 | A → B | 23.37 dB | 26.15 dB | −2.78 dB |
| H0 vs rung 6, Codec2 3200 | B → A | 24.80 dB | 27.00 dB | −2.20 dB |
| H1 vs rung 7, Codec2 1600 | A → B | 26.13 dB | 29.27 dB | −3.13 dB |
| H1 vs rung 7, Codec2 1600 | B → A | 27.50 dB | 29.76 dB | −2.26 dB |
| H2 vs rung 8, Codec2 700C | A → B | 29.40 dB | 30.90 dB | −1.50 dB |
| H2 vs rung 8, Codec2 700C | B → A | 30.55 dB | 32.65 dB | −2.10 dB |

The sweep sent 6,000 sensitivity packets and 32 reference packets
with zero receive overflows or duplicates. Every 125 kHz setting
required more signal than its same-codec ADR control. The bench
results therefore give no range-extension case for FHSS. A decision
in favor of FHSS would depend on frequency diversity and acceptable
sync acquisition at the weaker signal levels.

[Per-cell packet counts and SNR](fhss_sensitivity.csv)

## CAD strong-signal screen

The receiver scanned all 50 channels at 125 kHz. For each setting,
the quiet run measured 200 sweeps with the other board silent. The
false-sweep rate below scales the count of sweeps with at least one
detection to 1,000 sweeps. In the signal runs, Board B sent sequence-
numbered 394–395 ms sync bursts on channel 30, 917.8 MHz, at PA row 8.
The gaps varied between bursts. Board A counted each unique valid
sync payload acquired on the transmitted channel. The selected CAD
exit mode held RX after a detection, including false detections.

| SF | Symbols | Fast | Preamble only | Quiet mean / max (ms) | Quiet sweeps with hits per 1,000 | Strong sync received / sent |
|---:|---:|:---:|:---:|---:|---:|---:|
| 7 | 1 | Off | Off | 66.12 / 66.14 | 425 | 14 / 20 |
| 7 | 1 | Off | On | 66.33 / 66.35 | 0 | 20 / 20 |
| 7 | 1 | On | Off | 66.11 / 66.14 | 290 | 16 / 20 |
| 7 | 1 | On | On | 66.31 / 66.35 | 0 | 20 / 20 |
| 7 | 2 | Off | Off | 117.31 / 117.35 | 80 | 19 / 20 |
| 7 | 2 | Off | On | 117.53 / 117.55 | 0 | 20 / 20 |
| 7 | 2 | On | Off | 69.33 / 74.30 | 65 | 18 / 20 |
| 7 | 2 | On | On | 66.41 / 68.37 | 0 | 20 / 20 |
| 8 | 1 | Off | Off | 119.11 / 119.14 | 340 | 10 / 20 |
| 8 | 1 | Off | On | 119.52 / 119.56 | 0 | 20 / 20 |
| 8 | 1 | On | Off | 119.12 / 119.14 | 350 | 13 / 20 |
| 8 | 1 | On | On | 119.53 / 119.55 | 0 | 20 / 20 |
| 8 | 2 | Off | Off | 221.51 / 221.55 | 130 | 18 / 20 |
| 8 | 2 | Off | On | 221.93 / 221.96 | 0 | 20 / 20 |
| 8 | 2 | On | Off | 129.79 / 149.84 | 110 | 17 / 20 |
| 8 | 2 | On | On | 119.82 / 123.62 | 0 | 20 / 20 |
| 9 | 1 | Off | Off | 226.71 / 226.74 | 345 | 9 / 20 |
| 9 | 1 | Off | On | 227.53 / 227.55 | 0 | 20 / 20 |
| 9 | 1 | On | Off | 226.71 / 226.73 | 380 | 7 / 20 |
| 9 | 1 | On | On | 227.53 / 227.55 | 0 | 20 / 20 |
| 9 | 2 | Off | Off | 431.51 / 431.53 | 205 | 9 / 20 |
| 9 | 2 | Off | On | 432.32 / 432.36 | 0 | 11 / 20 |
| 9 | 2 | On | Off | 249.48 / 275.87 | 140 | 16 / 20 |
| 9 | 2 | On | On | 228.47 / 235.72 | 0 | 18 / 20 |

All preamble-only settings reported zero false detections in their
quiet samples. That result is based on 200 sweeps per setting. With
SF9, one-symbol preamble-only CAD averaged about 228 ms, within the
324 ms preamble budget, and acquired 20 of 20 strong bursts with fast
CAD on or off. Two-symbol SF9 with fast CAD off took about 432 ms,
beyond the preamble, and acquired 11 of 20 strong bursts even with
preamble-only detection.

[CAD measurements](fhss_cad.csv)
