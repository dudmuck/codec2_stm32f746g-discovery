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

## Weak-signal acquisition

The follow-up sent 100 bounded bursts per cell at 917.8 MHz, B → A.
It tested the settings that acquired at least 19 of 20 strong-reference
bursts. The best column gives the highest tested attenuation that
achieved at least 99%. The next weaker column brackets it. These are
observed sample rates.

| SF | Symbols | Fast | Preamble only | Best measured ≥99% cell | Adjacent failure or strong reference |
|---:|---:|:---:|:---:|---|---|
| 7 | 1 | Off | On | 24.1 dB, 99/100 | 24.8 dB, 86/100 |
| 7 | 1 | On | On | 23.3 dB, 100/100 | 24.1 dB, 98/100 |
| 7 | 2 | Off | Off | — | 0 dB, 90/100 |
| 7 | 2 | Off | On | 24.1 dB, 100/100 | 24.8 dB, 98/100 |
| 7 | 2 | On | On | 24.8 dB, 99/100 | 25.6 dB, 95/100 |
| 8 | 1 | Off | On | 25.2 dB, 100/100 | 26.0 dB, 88/100 |
| 8 | 1 | On | On | 24.5 dB, 99/100 | 25.2 dB, 97/100 |
| 8 | 2 | Off | On | 25.2 dB, 100/100 | 26.0 dB, 98/100 |
| 8 | 2 | On | On | 26.8 dB, 100/100 | 27.5 dB, 96/100 |
| 9 | 1 | Off | On | 27.6 dB, 99/100 | 28.4 dB, 92/100 |
| 9 | 1 | On | On | 26.9 dB, 99/100 | 27.6 dB, 94/100 |

Each of the leading preamble-only settings also ran 1,000 quiet
sweeps. All three reported zero detections.

| SF | Symbols | Fast | Receiver | Mean / max sweep (ms) | Quiet sweeps with detections |
|---:|---:|:---:|:---:|---:|---:|
| 7 | 2 | On | A | 66.39 / 68.35 | 0 / 1,000 |
| 8 | 2 | On | B | 119.80 / 123.63 | 0 / 1,000 |
| 9 | 1 | Off | A | 227.51 / 227.55 | 0 / 1,000 |

## Same-channel comparison and decision

The packet references below repeated the full-length 125 kHz
measurements at the CAD transmit frequency of 917.8 MHz, B → A.

| Mode | Best CAD settings, preamble only | Data LDA at 1% PER | Highest tested LDA with ≥99/100 sync | Sync minus data |
|---|---|---:|---:|---:|
| H0 | SF7, 2 symbols, fast | 24.60 dB | 24.80 dB | +0.20 dB |
| H1 | SF8, 2 symbols, fast | 27.80 dB | 26.80 dB | −1.00 dB |
| H2 | SF9, 1 symbol, fast off | 30.36 dB | 27.60 dB | −2.76 dB |

On this bench, H2 can acquire with 50 channels and the planned
preamble when the signal is strong enough. Its best observed sync
point was about 5 dB below the ADR rung 8 data-packet attenuation
point. The results support a no-go for FHSS as a range improvement.
Frequency diversity remains a separate reason to consider FHSS.
This bench test measured quiet acquisition and sensitivity.

Both boards returned to the normal 917.6 MHz measurement build and
parked at fixed 64K on PA row 8. The LDA returned to 0 dB and 917.6 MHz.

[917.8 MHz per-cell packet counts and SNR](fhss_cad_channel_sensitivity.csv)

## Owner decision

On 2026-12-08 the owner decided not to build FHSS. A selectable fixed
frequency within 902 to 928 MHz is planned instead, so the link can move
off an occupied frequency without losing ADR range.

Two points were left open, in case hopping is reconsidered:

- SF9 with 2-symbol fast preamble-only CAD caught 18 of 20 strong bursts.
  Both misses were detections on the wrong channel. It was not tested at
  weak levels. At SF8 the same setting was 1.6 to 2.3 dB more sensitive
  than the other preamble-only settings, so it could narrow H2's gap
  between sync and data. It cannot close the data gap to rung 8.
- The strongest level tested was the 0 dB LDA reference, about −100 dBm
  at the receiver. Wrong-channel detections at close range were not
  measured.
