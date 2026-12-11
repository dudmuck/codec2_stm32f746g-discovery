# Raspberry Pi power state and Board A reception

Turning both Pis off left the median weak-signal SNR unchanged at
903, 915, and 927 MHz.

Board B sent numbered 244-byte test packets on rung 0 (LoRa SF5,
1000 kHz, CR 4/5). Board A received through the existing cabled path
with a marked 20 dB fixed pad and a Vaunix LDA. Both boards used PA
row 8. The LDA used the matching calibration frequency at 903, 915
and 927 MHz. The SMBV was outside the path.

With both Pis on, a short scout selected a weak attenuation at each
frequency. Both power states then used that same attenuation for three
200-packet bursts per frequency, with a 200-packet 0 dB LDA reference
at each frequency. The Pis-on sweep preceded the Pis-off sweep.
Packet error rate (PER) counts all missing or incorrect numbered packets.
SNR and signal RSSI are pooled medians of correctly received packets
at the matched weak settings.

| Frequency | Weak LDA | SNR on / off | Signal RSSI on / off | Good packets on / off | PER on / off |
|---:|---:|---:|---:|---:|---:|
| 903 MHz | 5.4 dB | −0.25 / −0.25 dB | −107 / −107 dBm | 594/600 / 591/600 | 1.00% / 1.50% |
| 915 MHz | 7.9 dB | −2.00 / −2.00 dB | −109 / −109 dBm | 561/600 / 556/600 | 6.50% / 7.33% |
| 927 MHz | 6.1 dB | 0.00 / 0.00 dB | −107 / −107 dBm | 581/600 / 589/600 | 3.17% / 1.83% |

All six 0 dB LDA references scored 200/200. At 903 and 915 MHz their
median SNRs were +4.50 and +4.75 dB in both states. At 927 MHz the
reference median moved from +5.25 to +5.00 dB with the Pis off.
There were zero duplicate packets and receive overflows.

The weak-signal median SNR and signal RSSI were identical at each
frequency. Turning the Pis off recovered eight packets at 927 MHz,
while Board A received three fewer at 903 MHz and five fewer at
915 MHz. This single ordered comparison showed no consistent
weak-signal improvement with the Pis off. Bench drift remains
possible because both sweeps were run in one order.

[Per-burst measurements](../zephyr_app/docs/adr_pi_band_check.csv)

After the test, both boards returned to 917.6 MHz in fixed 64K mode
with ADR off, PA row 8, and the LDA at 0 dB. Both Pis were off at
handback.
