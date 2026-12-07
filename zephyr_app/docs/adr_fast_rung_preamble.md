# ADR fast-rung preamble comparison

Section 9.9 bench check, 2026-12-07. Both boards used newer LR2021
shields at 917.6 MHz on PA row 8. The RF path used the marked 20 dB
fixed pad and the Vaunix LDA. The LDA values below are additional
attenuation beyond the fixed pad.

Temporary firmware switched both radios between 8 and 12 preamble
symbols for ADR rung 0 (SF5) and rung 1 (SF6). Both profiles used
1000 kHz LoRa, CR 4/5, and the rung's full 244-byte packet length.
Fixed-rate packets and the rendezvous announce used 8 symbols.
The 0 dB reference passed 33 of 33 packets in each direction with
each preamble, with median signal RSSI of −101 dBm A → B and
−99 dBm B → A.

Each sensitivity cell alternated 200-packet bursts for the two
preamble lengths at the same attenuation. PER counts missing and
corrupt packets. Following Section 9.7, the fit pools adjacent cells
where PER falls as attenuation increases, then interpolates at 1%.
A positive change means the 12-symbol preamble tolerated more
attenuation on this bench.

## Fitted 1% packet-error points

The table pools the initial sweep and seven repeated paired cells
near the fitted thresholds. It covers 8,400 sensitivity packets and
132 reference packets. All bursts reported zero duplicates and
receive overflows.

| ADR rung | Direction | 8 symbols LDA (dB) | 12 symbols LDA (dB) | Change with 12 symbols (dB) | Fitted signal RSSI, 8 / 12 symbols (dBm) |
|---:|---|---:|---:|---:|---:|
| 0 | A → B | 8.90 | 9.03 | +0.13 | −111.0 / −111.0 |
| 0 | B → A | 9.92 | 9.90 | −0.02 | −109.0 / −109.0 |
| 1 | A → B | 11.83 | 11.70 | −0.13 | −113.0 / −113.0 |
| 1 | B → A | 12.80 | 12.70 | −0.10 | −112.0 / −112.0 |

The 12-symbol results varied in sign across directions on rung 0
and were slightly weaker in both directions on rung 1. The largest
absolute shift was 0.13 dB. The firmware keeps eight symbols on
both rungs. Both boards were restored to their original ADR v3 images
and parked at fixed 64K on PA row 8 with the LDA at 0 dB.

[Per-burst measurements](adr_fast_rung_preamble.csv)
