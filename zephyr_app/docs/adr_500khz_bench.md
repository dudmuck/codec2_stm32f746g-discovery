# 500 kHz LoRa cabled measurements

Section 9.8 item 1 used both newer LR2021 shields at 917.6 MHz and
PA row 8. The path was Board A, marked 20 dB pad, Vaunix LDA, then
Board B. The SMBV stayed off. The fixed pad is additional to the LDA
settings in the table.

Measurement profile 0 used rung 7, SF12 / 1000 kHz and 68 bytes.
Profile 4 used SF11 / 500 kHz and 100 bytes. Profile 5 used SF12 /
500 kHz and 68 bytes. Both stations verified the bandwidth, SF and
payload length on the console before each burst. The receiver scored
numbered packets by content. PER includes wrong and missing packets.

The 1% estimates interpolate between measured 200-packet cells. SNR is
the median chip reading over correctly received packets at each cell.
Gain is the difference in the fitted LDA settings against rung 7 in
the same direction. These are relative measurements on this bench.

## Fitted 1% packet-error points

| TX → RX | Test profile | LDA at 1% PER | Median SNR at 1% PER | LDA gain vs rung 7 |
|---|---|---:|---:|---:|
| A → B | SF12 / 1000 kHz, 68 B | 29.15 dB | −21.69 dB | Reference |
| A → B | SF11 / 500 kHz, 100 B | 28.80 dB | −18.75 dB | −0.35 dB |
| A → B | SF12 / 500 kHz, 68 B | 31.60 dB | −21.75 dB | +2.45 dB |
| B → A | SF12 / 1000 kHz, 68 B | 29.24 dB | −21.45 dB | Reference |
| B → A | SF11 / 500 kHz, 100 B | 29.95 dB | −18.56 dB | +0.71 dB |
| B → A | SF12 / 500 kHz, 68 B | 32.70 dB | −21.25 dB | +3.46 dB |

The SF12 / 500 kHz points were both measured directly at 198/200.
The established baseline and candidates were bracketed with 0.6 dB
spacing at the cells around 1% PER. The sensitivity sweep covered
0–35 dB LDA, or 20–55 dB nominal attenuation including the pad.
The extra SF12 / 500 kHz range supports Decision 11 option A if the
added latency is acceptable. The SF11 / 500 kHz estimates are below
the 1 dB criterion for moving rung 7.

## SF12 SNR offset at matched attenuation

For each pairing, both bandwidths received 16/16 packets. The
comparison used weak levels to avoid the compressed strong-signal
readings.

| TX → RX | LDA | 1000 kHz median | 500 kHz median | 500 minus 1000 |
|---|---:|---:|---:|---:|
| A → B | 17 dB | −10.00 dB | −7.75 dB | +2.25 dB |
| A → B | 21 dB | −14.00 dB | −11.50 dB | +2.50 dB |
| A → B | 25 dB | −18.00 dB | −15.50 dB | +2.50 dB |
| B → A | 17 dB | −9.50 dB | −6.50 dB | +3.00 dB |
| B → A | 21 dB | −13.75 dB | −10.25 dB | +3.50 dB |
| B → A | 25 dB | −17.375 dB | −14.50 dB | +2.875 dB |

The paired offset ranged from +2.25 to +3.50 dB, with a median of
+2.69 dB. Converting a 500 kHz reading to the 1000 kHz scale means
subtracting the offset. The direction-to-direction spread is relevant
when choosing a conversion for the early-frame gate.

## Maximum-attenuation leakage check

The same 68-byte SF12 / 500 kHz profile ran at PA row 8, with the
cable and pad still connected. At the LDA maximum of 120 dB, each
transmitter sent 60 packets. Neither receiver reported any complete
packet, including bad packets. At the weak conducted controls, A → B
scored 16/16 packets at 30 dB before and after, and B → A scored
16/16 at 31 dB before and after. These checks found no decodable
leakage at the test power on this bench.

PA row 8 is the lowest setting verified on this bench. The referenced
Pi power ladder measured a lower output on row 9 using the +22 dBm
power field. That row requires characterization on these shields
before being used as a known lower setting.

Both boards returned to idle fixed 64K with ADR off, PA row 8 and
0 dB LDA at 917.6 MHz. Both firmware builds, the host policy test,
31 manual ADR cases, 15 adaptive ADR cases and all nine host
fixed-rate cases passed.

[Per-burst measurements](adr_500khz_bench.csv)
