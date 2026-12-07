# LR2021 shield swap and cabled sensitivity

The owner exchanged the two LR2021 shields while leaving the Discovery
boards in place. Board A kept its ST-Link identity and received the
shield previously on Board B. The cabled path remained Board A, marked
20 dB fixed pad, Vaunix LDA, then Board B. Tests used 917.6 MHz, PA row 8,
and the same full-length ADR v2 numbered measurement packets as the
[original directional comparison](../zephyr_app/ADR_PLAN.md#94-tests-the-first-version-has-not-had).
Both directions were measured at each listed attenuation. The table
gives packet errors over packets sent. The earlier scout cells are labeled.

| Rung | LDA | Board A RX before | Board A RX after | Board B RX before | Board B RX after |
|---:|---:|---:|---:|---:|---:|
| 0 | 4.7 dB | 12/200 (6.00%) | 1/400 (0.25%) | 1/200 (0.50%) | 3/400 (0.75%) |
| 0 | 5.4 dB | 24/200 (12.00%) | 3/400 (0.75%) | 0/200 (0.00%) | 8/400 (2.00%) |
| 0 | 8.2 dB | 17/67 (25.37%, scout) | 58/600 (9.67%) | 15/200 (7.50%) | 38/400 (9.50%) |
| 1 | 8.2 dB | 15/200 (7.50%) | 0/200 (0.00%) | unavailable at this setting | 2/200 (1.00%) |
| 3 | 15.3 dB | 7/200 (3.50%) | 0/400 (0.00%) | 0/200 (0.00%) | 1/400 (0.25%) |
| 3 | 16.1 dB | 6/63 (9.52%, scout) | 2/200 (1.00%) | 1/200 (0.50%) | 1/200 (0.50%) |

Board A's receive error rate fell at every retested weak setting.
At rung 0 and 5.4 dB LDA, its median SNR and signal RSSI stayed at
0.0 dB and −107 dBm. Both directions received every packet in the
0 dB LDA references before and after recovery.

Board B had slightly more errors than A at some settings after the
swap. The original gap narrowed substantially. The swap
changed the shields at both the transmitting and receiving ends and
reseated both shields. This comparison leaves the individual
contribution of each change unresolved.

Board A logged a precise data bus fault while transmitting one rung 0
burst at 8.2 dB LDA. The faulting PC was `0x08052486` and the bus fault
address was `0xce1bfc4c`. The incomplete burst was excluded. Board A was
reflashed with the same 917.6 MHz image, and the matched pair was
repeated after both strong references passed. The extra completed Board
A receive burst accounts for the unequal totals at 8.2 dB. The results CSV labels
the recovery run.

The owner later identified the shield moved from A to B as the older
design and reported that the swap was performed with the boards powered.
The boards received software resets before the initial test. The owner
replaced the older shield with a newer-design shield and confirmed that
both boards were power-cycled before the subsequent calibration.

[Per-burst results](lr2021_shield_swap_sensitivity.csv) ·
[Original measurements](../zephyr_app/docs/adr_board_a_per.csv)
