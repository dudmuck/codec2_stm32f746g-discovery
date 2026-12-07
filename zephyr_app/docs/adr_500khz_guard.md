# ADR v3 bandwidth-switch guard

Measured on 2026-12-07 with ADR format v3 firmware (`ec68a7d`), both newer
LR2021 shields at 917.6 MHz, PA row 8, a marked 20 dB fixed pad and the
LDA at 0 dB. A DSLogic U3Pro16 captured both boards at 125 MS/s with a
1.6 V threshold. The consoles keyed numbered test frames over serial.
The two-byte announce used SF12 / 500 kHz. Each captured receiver then
switched to 1000 kHz, using SF6 on rung 1 or SF5 on pinned rung 0.

| Direction | Rung | Announce RX IRQ to SetRx complete | Announce TX IRQ to first data SetTx | Receiver ready before first data SetTx | Frames played / sent | Peak TX queue |
|---|---:|---:|---:|---:|---:|---:|
| A → B | 1 | 1.074 ms | 21.143 ms | 16.654 ms | 17 / 17 | 960 B |
| B → A | 1 | 1.070 ms | 21.007 ms | 16.522 ms | 17 / 17 | 960 B |
| A → B | 0 | 1.070 ms | 14.670 ms | 10.185 ms | 12 / 12 | 1,440 B |
| B → A | 0 | 1.071 ms | 21.099 ms | 16.613 ms | 11 / 11 | 1,200 B |

SetRx completion is the receiver's BUSY falling edge after the SPI
SetRx command. The margin uses the start of the transmitter's first
data SetTx command. There were zero concealed or bad frames, timeouts,
TX queue overflows, or mic overruns. The configured guard stays at
10 ms. Both boards returned to idle fixed 64K on PA row 8.

Board B initially reported SPI status errors during radio initialization
with its CH9 MISO probe attached. The analyzer decoded LR2021 v1.24
replies while the STM32 reported errors. Board B initialized after the
CH9 probe was removed and its MCU reset. For B, IRQ, BUSY and SPI MOSI
give the timing, and the console confirms reception and frame counts.
The capture with CH9 removed has no usable Board B MISO status bytes.

## Capture timestamps

Times are seconds from the start of each capture. Announce IRQs are the
DIO8 rising edges before the radio reconfiguration, identified by the
following SPI activity.

| Direction / rung | Announce SetTx | TX IRQ | RX IRQ | RX SetRx | RX BUSY falling | First data SetTx |
|---|---:|---:|---:|---:|---:|---:|
| A → B / 1 | 0.188498016 | 0.354631816 | 0.358046672 | 0.359011864 | 0.359121072 | 0.375774696 |
| B → A / 1 | 0.187313280 | 0.353447176 | 0.356861936 | 0.357824456 | 0.357932056 | 0.374454000 |
| A → B / 0 | 0.175728232 | 0.341860784 | 0.345275656 | 0.346235952 | 0.346346088 | 0.356530736 |
| B → A / 0 | 0.184549096 | 0.350684344 | 0.354099072 | 0.355062136 | 0.355170232 | 0.371783184 |
