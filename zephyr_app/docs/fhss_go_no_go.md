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
