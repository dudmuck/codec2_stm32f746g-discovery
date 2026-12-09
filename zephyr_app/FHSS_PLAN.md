# Plan: optional frequency hopping at 125 kHz (FHSS) for the LoRa transceiver

Written 2026-12-08 as a proposal and hand-off. Nothing in it is built or
measured in the Zephyr app. It assumes no knowledge of the session that
produced it. Sections 2 to 4 are what is known, section 5 is the design,
section 6 is the work, section 8 lists what the owner has to decide.

**Outcome, 2026-12-08.** Work item 1 was measured; the results are in
`docs/fhss_go_no_go.md`. Every 125 kHz mode needed 1.5 to 3.1 dB more signal
than the ADR rung carrying the same codec, and H2's sync burst was caught
only up to about 5 dB short of rung 8's data limit. The owner decided not to
build hopping (decision 1: no go), so work items 2 to 7 are not planned. A
touchscreen setting for the fixed RF frequency, kept within 902 to 928 MHz,
is planned instead. The rest of this file is the plan as written.

Terms:

- **over**: one push-to-talk transmission, from key-up to release.
- **hopping channel**: one of the RF centre frequencies the link hops between.
- **slot**: the time a transmitter spends on one hopping channel, 400 ms here.
- **sync burst**: the packet with a long preamble that starts each over.
- **CAD**: channel activity detection, the LR2021's fast test for LoRa symbols
  on the tuned frequency.
- **sweep**: one pass of the idle receiver over every hopping channel, one CAD
  per channel.

## 1. Goal and scope

A build option adds a third way to run the link, beside the fixed Opus rates
and ADR: LoRa at 125 kHz bandwidth, hopping over 50 channels in 902 to 928 MHz
as 47 CFR 15.247 requires for a bandwidth below 500 kHz.

- The scheme is the one of the earlier work (section 4): each over starts with
  a sync burst, and the idle receiver sweeps the channels with CAD to catch it.
- It is not part of ADR. No rung hops, and ADR is unchanged.
- With the option off, the image is unchanged.

Done, for the first version, means the exit criteria of section 7.

## 2. What the rules require

Source: 47 CFR 15.247, read on 2026-12-08 from the Cornell LII copy, because
ecfr.gov refused an automated fetch. That copy cites 85 FR 18149 (April 2020)
as the last amendment. Paragraphs are paraphrased here; check the wording at
the eCFR link in section 10 before relying on it.

| paragraph | rule for 902 to 928 MHz |
|---|---|
| (a)(1) | Hopping channels are separated by at least 25 kHz or the 20 dB bandwidth, whichever is greater. Channels are taken from a pseudo-randomly ordered list. Each transmitter uses each frequency equally on average. The receiver bandwidth matches the channel and the receiver hops in step. |
| (a)(1)(i) | 20 dB bandwidth below 250 kHz: at least 50 hopping frequencies, and on any one frequency an average occupancy of at most 0.4 s in any 20 s. 20 dB bandwidth of 250 kHz or more: at least 25 frequencies, 0.4 s in 10 s. The 20 dB bandwidth may not exceed 500 kHz. |
| (a)(2) | A system that does not hop ("digital modulation") needs a 6 dB bandwidth of at least 500 kHz. |
| (b)(2), (b)(3) | 1 W with 50 or more hopping channels, 0.25 W with 25 to 49. 1 W for digital modulation. |
| (e) | Digital modulation: at most 8 dBm in any 3 kHz. |
| (f) | Hybrid systems (hopping and digital modulation together): 0.4 s on a frequency within a period of 0.4 s times the number of hopping frequencies, and 8 dBm in any 3 kHz with hopping switched off. |
| (g), (h) | The limits hold for a continuous data stream. A system may avoid occupied channels by itself; transmitters may not coordinate to avoid each other. |

Two consequences:

- LoRa at 500 and 1000 kHz needs no hopping because it meets (a)(2) and (e).
  LoRa at 125 kHz also meets the density limit of (e) up to about +24 dBm
  (the density in 3 kHz is 16.2 dB below the total power if the spectrum is
  flat). What it fails is the 500 kHz minimum bandwidth of (a)(2). That is the
  reason it has to hop. LoRa at 250 kHz has to hop for the same reason.
- A single packet may not last longer than 0.4 s on one frequency. This limit,
  not the radio, decides which spreading factors can carry voice (section 3).

This plan is a design aid, not a compliance finding. Whoever certifies a
product decides whether the design meets the rules.

## 3. What 125 kHz can carry

### 3.1 Conditions

A setting fits when all of these hold. Time on air is computed with the
Semtech driver's formula, as for the ADR ladder.

- The packet is 4 bytes longer than its audio (3-byte header and one check
  byte, as in ADR), with the LoRa header, CR 4/5, an 8-symbol preamble and no
  LoRa CRC.
- A packet takes at least 10 ms less on air than its audio lasts, so the
  stream keeps up and the radio has time to change channel.
- The packets sent in one slot total at most 400 ms on air.
- A slot lasts at least 400 ms. With 50 channels used in a fixed order, each
  channel then comes round once in 20 s or more (section 5.3).
- A packet holds at most 640 ms of audio and 255 bytes.

### 3.2 Result at 125 kHz, 50 channels

Sensitivity is the datasheet's typical figure (LR20xx datasheet rev 2.2,
Table 3-17: 64-byte payload, CR 4/5, 1 % packet error rate, receive boost 7).
Nothing here is measured on the Discovery boards.

| SF | sensitivity, dBm | raw bit/s | what fits |
|---|---|---|---|
| 5 | −122 | 15,625 | Opus 12K (70 ms on air per 80 ms of audio), Opus 8K, Opus 6K, every Codec2 mode |
| 6 | −125 | 9,375 | Opus 8K (186 ms on air per 200 ms of audio), Opus 6K, every Codec2 mode |
| 7 | −127.5 | 5,469 | Codec2 3200 and every slower Codec2 mode. No Opus. |
| 8 | −130.5 | 3,125 | Codec2 2400 (359 of 400 ms), 1600, 1400, 1300, 1200, 700C |
| 9 | −133 | 1,758 | Codec2 1200 (370 of 400 ms) and 700C. Not 1300, 1400 or 1600. |
| 10 to 12 | −136 to −141.5 | 977 to 293 | Nothing |

So:

- **Codec2**: every mode can be carried. 3200 needs SF7 or faster, 2400 to
  1300 need SF8 or faster, 1200 and 700C reach SF9.
- **Opus**: 6K fits at SF6 and SF5, 8K at SF5 (and at SF6 with 14 ms to
  spare per packet), 12K at SF5 only and with 10 ms to spare per packet. 16K
  and above do not fit: SF5 at 125 kHz carries 15.6 kbit/s before overhead.
- **SF10 and slower are out.** At SF10 a 44-byte packet lasts 535 ms. The
  chip can hop inside a packet (section 9), which would lift the 0.4 s limit,
  but Codec2 700C still does not stream there: 640 ms of audio needs 740 ms
  on air.

### 3.3 The same codec, hopping at 125 kHz and as it is carried today

| codec | hopping at 125 kHz | today, no hopping | difference |
|---|---|---|---|
| Codec2 3200 | SF7, −127.5 dBm | ADR rung 6, SF11 / 1000 kHz, −129 dBm | 1.5 dB worse |
| Codec2 1600 | SF8, −130.5 dBm | ADR rung 7, SF12 / 1000 kHz, −131 dBm | 0.5 dB worse |
| Codec2 700C | SF9, −133 dBm | ADR rung 8, SF12 / 500 kHz, −135.5 dBm | 2.5 dB worse |
| Opus 6K | SF6, −125 dBm | ADR rung 5, SF10 / 1000 kHz, −126 dBm | 1 dB worse |

On the datasheet's figures, hopping at 125 kHz does not extend range. The
codec's bit rate sets the sensitivity; a narrower bandwidth at a lower
spreading factor ends at about the same figure, and the 0.4 s limit costs the
rest. In addition the receiver has to catch the sync burst with CAD, which the
datasheet (section 9.6) puts within 3 dB of full sensitivity when fast CAD is
used. What hopping does give: a fade or an interferer on one frequency costs
one packet in fifty and not the over, and the signal occupies 125 kHz at a
time and not 500 or 1000 kHz.

Narrower than 125 kHz is no better. At 62.5 kHz the slowest setting that
carries voice is SF8 with Codec2 700C, −132 dBm. At 250 kHz (25 channels,
0.4 s in 10 s, 0.25 W) SF10 carries Codec2 1300, 1200 and 700C at −133 dBm,
the same as 125 kHz SF9 with half as many channels to sweep; see section 9.

### 3.4 Proposed modes

All three use 400 ms of audio per packet and one packet per slot. All three
codecs are already in the ADR build.

| mode | LoRa | codec | packet | on air | spare in the slot |
|---|---|---|---|---|---|
| H0 | SF7 / 125 kHz | Codec2 3200 | 20 frames of 8 bytes + 4 = 164 bytes | 262 ms | 138 ms |
| H1 | SF8 / 125 kHz | Codec2 1600 | 10 frames of 8 bytes + 4 = 84 bytes | 257 ms | 143 ms |
| H2 | SF9 / 125 kHz | Codec2 700C | 10 frames of 4 bytes + 4 = 44 bytes | 288 ms | 112 ms |

An Opus mode is possible but worse than what exists (section 3.3): Opus 6K at
SF6, 5 frames of 30 bytes + 4 = 154 bytes per 200 ms, 145 ms on air, two
packets per slot. It is decision 3.

## 4. The earlier implementation

Branch `origin/lr20xx_fhss`, 15 commits on top of `lr20xx`, last commit
`3970ce2`. It is the bare-metal build of `lora_transceiver` with
`-DENABLE_HOPPING=ON`. The module is `lr20xx_hal/fhss.c` (2,155 lines) and
`fhss.h`; the description is in `fhss_readme.md` and `fhss_flow.md`; a review
dated 2026-07-08 is in `docs/fhss_review.md`.

What it does:

- 50 channels, 902.2 MHz + n × 520 kHz, 125 kHz bandwidth, Codec2 only.
- Key-up: a sync packet with a preamble of up to 350 ms on a random channel.
  It carries the state of a 16-bit LFSR that both sides then draw channels
  from.
- Idle receiver: CAD on each channel in turn; a detection leaves the chip in
  receive for the sync packet (CAD exit mode RX).
- Optional acknowledgement, on by default: the receiver answers the sync
  packet, and the transmitter retries on another channel up to 10 times.
- Data: LoRa implicit header, a 3-byte header (marker, sequence number,
  channel) and LoRa CRC. Both sides hop after a count of packets.
- An end packet sends the receiver back to the sweep.

What was measured there (its logs, not re-measured):

- A sweep of 50 channels at SF6 / 125 kHz with 2-symbol fast CAD took 47 to
  51 ms (`longer_scan.txt`), about 1 ms per channel.
- CAD fired on an empty channel a few times per 60 sweeps at the datasheet's
  detection threshold.
- Its readme reports all seven Codec2 modes passing a 15-second test with the
  acknowledgement on, and sync trouble on three of them with it off.
- A strong signal was sometimes detected on a wrong channel (an image).

What its review found, in the order that matters here:

1. No accounting over 20 s. Channels are drawn at random with replacement, so
   the same channel can be used twice within 20 s, for up to 0.7 s.
2. The sync burst exceeds 0.4 s at SF8 and slower (350 ms of preamble plus the
   packet).
3. The receiver hops on a fixed 320 ms timer while the transmitter hops on a
   packet count, and the packet period was computed wrongly for 1300 and 700C.
   This is why the slow modes failed.
4. Stuck states: a corrupted acknowledgement stalls the transmitter; ten
   failed attempts drop the audio silently; the receiver's acknowledge state
   has no timeout.
5. Timing depends on `printf` placement, and the state is safe only because
   everything runs in one main loop.

Recommendation: carry over the scheme and what was learned, not the code. The
code assumes a polled main loop, has the defects above, and predates the
packet engine the Zephyr app now has. What to keep:

- the channel plan;
- the CAD settings: the datasheet's detection thresholds (Table 6-19), exit
  to receive on detection, crystal-on standby between CADs, and clearing the
  receive FIFO when CAD detects (a stale FIFO caused sync failures there);
- the sync packet carrying the hop sequence state, and the end marker;
- the lesson of the image detections: the receiver takes the channel from the
  packet contents, never from where it heard the packet.

## 5. Design for the Zephyr app

### 5.1 Build option and operation

- `CONFIG_APP_FHSS`, a bool that depends on `APP_MODEM_LORA`, default n. All
  hopping code is behind it.
- It can be built together with `APP_ADR`. At run time the link is in one of
  three states: fixed rate (as booted), ADR (`A`), hopping (`H`). Entering one
  leaves the other.
- In hopping, keys `0` to `2` select the mode of section 3.4. Both stations
  select the same mode by hand; there is no negotiation in the first version.
- The fixed rates and ADR behave as today in either build.

### 5.2 Channels

Channel n is 902.2 MHz + n × 520 kHz for n = 0 to 49, that is 902.2 to
927.68 MHz. The spacing has to be at least the 20 dB bandwidth, which for
125 kHz LoRa is well below 520 kHz; the figure is to be measured if a spectrum
analyzer is available (work item 6).

### 5.3 Hop sequence: compliant by construction

Each station has a 16-bit seed, random at boot, and a slot counter that is
never reset. The seed defines a fixed pseudo-random order of the 50 channels
(a shuffle driven by the seed). Slot s uses entry s mod 50 of that order.

The transmitter keeps three rules:

1. One slot, one channel, in the fixed order. This covers the sync burst and
   every data packet. The counter continues from over to over.
2. At most 400 ms on air in a slot.
3. A slot starts at least 400 ms after the previous slot started. Inside an
   over this is the packet period. Between overs it can delay a key-up that
   follows a short over by up to 400 ms.

Then a channel is used once per 50 slots, 50 slots take at least 20 s, and one
use is at most 0.4 s. So no 20-second period holds more than 0.4 s on any
frequency, whatever the operator does with the PTT. Each frequency is used
equally. This replaces the per-visit check of the earlier code and needs no
table of past use.

### 5.4 Key-up: sync burst and sweep

The transmitter sends one sync burst that fills its slot, then data from the
next slot. The burst and the first data packet's audio run at the same time,
so the burst adds no delay to the speech.

Budget at 125 kHz with 50 channels. The sync packet is 5 bytes; the sweep time
is a model (1.5 symbols per channel for fast CAD, as the datasheet states for
an empty channel, plus 0.3 ms per channel for the SPI commands), to be
replaced by work item 1.

| SF | preamble that fits in 395 ms | sweep, 2-symbol fast CAD | sweep, 1-symbol CAD |
|---|---|---|---|
| 7 | 363 symbols, 372 ms | 92 ms | 66 ms |
| 8 | 170 symbols, 348 ms | 169 ms | 117 ms |
| 9 | 79 symbols, 324 ms | 322 ms | 220 ms |

At SF7 and SF8 the preamble covers two sweeps or more, so a false detection
or a missed CAD still leaves a second chance. At SF9 the preamble covers one
2-symbol sweep with nothing to spare. Mode H2 therefore depends on work
item 1: either 1-symbol CAD is reliable enough, or H2 needs fewer channels
(decision 2), or a second burst.

The idle receiver sweeps continuously, in channel order. On a detection the
chip stays in receive on that channel. If no sync packet follows within the
burst length, the sweep resumes.

The sync packet carries the mode, the seed, the slot number of the burst and
a CRC-8. The receiver computes the channel order from the seed and takes the
next slot from the slot number. It does not use the channel it detected on.

No acknowledgement in the first version: it adds about 120 ms at SF9 before
speech can flow, makes the receiving station transmit on a channel that its
own sequence did not choose, and rules out more than one listener. Work
item 5 measures how often the burst is caught; section 9 keeps the
acknowledgement as an option if the figure is poor.

### 5.5 Packets

- Sync: LoRa header, no LoRa CRC, long preamble, 5 bytes as above.
- Data: LoRa header, no LoRa CRC, short preamble. Three header bytes: the slot
  number and an end flag, a sequence number, and a CRC-8 seeded with the
  station seed, so a packet of another sequence fails the check. Then the
  audio frames and the payload check byte of ADR (`adr_payload_crc()`).
- End: the last packet of an over has the end flag and whatever frames remain.

Every data header carries the slot number, so each good packet corrects the
receiver. The receiver never has to guess where the sequence is.

### 5.6 Receiver during an over

The transmitter's slots are a 400 ms grid from key-up. The receiver sets its
grid from the end of the sync packet and corrects it at each good packet.

- After a packet, or at the slot boundary if none came, the receiver tunes to
  the next channel.
- A missed packet is concealed as ADR conceals a lost packet.
- After 3 slots without a valid header (1.2 s), or on an end flag, the
  receiver returns to the sweep.
- First version: a packet's frames are played after its payload check passes.
  The delay from microphone to speaker is then about 0.7 s (0.4 s to fill the
  packet and 0.26 to 0.29 s on air). Playing frames as they arrive, as ADR
  does, needs an SNR gate calibrated at 125 kHz and is left for later.

### 5.7 Radio layer

`src/radio/lr20xx.c` and `radio_lr20xx.c` need, all behind the option:

- CAD: configure (symbols, threshold, fast CAD, exit to receive, timeout) and
  start. The `LR20xx_cadDone` and `LR20xx_preambleDetected` hooks exist but
  the dispatcher never calls them, and the IRQ mask leaves those interrupts
  out. The next CAD is started from the radio thread in the CAD-done handler,
  not from the main loop.
- Standby with the crystal running as the fallback mode while hopping is on.
  It is standby RC today, which costs a crystal start per CAD.
- Image calibration across the band. The datasheet (section 6.4) asks for a
  new image calibration when the frequency moves by more than 10 MHz, and
  rates image rejection at 35 dB without and 45 dB with it. The firmware
  calibrates once, at the start frequency. The driver's front-end
  calibration helper takes up to three frequencies and rounds each up to a
  multiple of 4 MHz: use 908, 916 and 924 MHz, so every channel is within
  7 MHz of one.
- The driver writes the fast-CAD value as a whole byte whose bit 4 is the
  datasheet's "preamble only" flag (`pbl_any`), so the earlier code searched
  for any LoRa symbol. Try both (work item 1).
- A per-packet preamble length (`loRaPacketConfig()` already takes it).

### 5.8 What is reused

- `src/adr_codec.c` for Codec2 and Opus with the 48 kHz to 8 kHz conversion. A
  hopping mode can be described by a `struct adr_rung`.
- The packet check, the transmit queue and the concealment of `adr_stream.c`,
  as patterns. The hopping engine is a new file, `src/fhss_stream.c`, with its
  own states: sweep, sync receive, receive, sync transmit, stream, end.
- `stream.c` and `radio.c` hand over to ADR wherever they test
  `adr_enabled()`. Hopping needs the same hand-over at the same places.
- The host simulation in `tests/host_sim`. Its radio model has no frequency
  and no CAD; both have to be added (work item 2).

## 6. Work

Bench rules are those of `ADR_PLAN.md` section 3.4: transmit power stays at
the default −5 dBm or lower while an RF cable is connected, and the owner is
asked before RF connections change.

1. **Measure first: go or no go.** Two measurements, both with boards A and
   B, the marked 20 dB pad and the Vaunix LDA, at 917.6 MHz and PA row 8, as
   in `docs/adr_500khz_bench.md`. The SMBV is not needed: both results are
   differences in LDA setting on one bench.
   - *Sensitivity.* This needs no hopping code. Add three profiles to the `I`
     list in `src/adr_stream.c`: SF7 / 125 kHz with 164 bytes, SF8 / 125 kHz
     with 84 bytes, SF9 / 125 kHz with 44 bytes. Find the LDA setting at 1 %
     packet error for each and for rungs 6, 7 and 8, in one session, in both
     directions, with 200-packet cells. This replaces the datasheet figures
     of section 3.3 with measured differences.
   - *CAD sweep.* A test command: CAD sweep over the 50 channels at SF7, SF8
     and SF9 / 125 kHz, with 1-symbol and 2-symbol CAD, fast CAD on and off,
     "preamble only" on and off. Record per setting: the time per sweep,
     false detections per 1,000 sweeps with no signal, and with the other
     board sending a long preamble, the LDA setting at which 99 % of sweeps
     detect it, against the 1 % setting of the same SF from the sensitivity
     measurement. This decides whether mode H2 is possible with 50 channels
     and gives the real figures for section 5.4.

   The comparison assumes the transmitter puts out the same power at 125 kHz
   as at 500 and 1000 kHz on PA row 8. If a result comes within about 1 dB of
   changing the decision, the SMBV can settle it with absolute levels.
2. **Host simulation.** Add frequency, preamble length and CAD to
   `sim_radio.c`, and a log of time, channel and time on air for every
   transmission. Add a check that reads the log and fails if any channel has
   more than 0.4 s on air in any 20 s.
3. **Engine.** `CONFIG_APP_FHSS`, `fhss_stream.c`, the radio layer changes of
   section 5.7, the `H` key and mode keys, a line on the display. Develop
   against the simulation: key-up on each of the 50 channels and at random
   points of the sweep; one, two and three lost packets in a row; a lost sync
   burst; a lost end packet; rapid PTT presses.
4. **Retune time.** With the logic analyzer, measure from the end of one
   packet to the transmitter being on the next channel, and to the receiver
   being ready there. Set the gap before each data packet and the data
   preamble length from the result. Every mode has more than 100 ms to spare.
5. **Bench, two boards, cabled.** Per mode: 200 key-ups at a strong level and
   200 near the 1 % level, counting overs whose sync burst was caught; the
   1 % packet-error level while hopping, in both directions, against the
   fixed-frequency figure of item 1; two-way speech; the transmission log through the check of item 2.
6. **Spectrum**, if an analyzer is available: 20 dB bandwidth of the 125 kHz
   signal, and the density in 3 kHz (it matters for decision 2).
7. **Records.** Results beside the ADR ones in `docs/`, a section in
   `README.md`.

## 7. Exit criteria

- With `CONFIG_APP_FHSS=n` the build is unchanged, and the host ADR tests and
  the nine fixed rates pass in both builds.
- The simulation passes the cases of work item 3, and the occupancy check
  passes on every run, the rapid PTT case included.
- On the bench, per mode offered: the sync burst is caught in at least 99 %
  of key-ups at the strong level, and the figure near the 1 % level is
  recorded; speech is intelligible in both directions; the 1 % level is
  recorded per direction beside the ADR rung with the same codec.
- The bench transmission log passes the occupancy check.
- Switching between fixed rate, ADR and hopping leaves no station stuck.

## 8. Decisions for the owner

1. **Go or no go, given section 3.3.** Hopping at 125 kHz is expected to be
   0.5 to 2.5 dB less sensitive than the existing rungs with the same codec.
   Its value is resistance to fading and interference on single frequencies.
   Work item 1 needs only boards A and B and the LDA, and its sensitivity
   half needs no hopping code. Recommended: do work item 1, then decide.
   **Decided 2026-12-08: no go**, after work item 1.
2. **Number of channels.** 50 under (a)(1)(i) (recommended, and assumed
   throughout), or fewer under the hybrid rule (f), which states no minimum
   number of channels and which 125 kHz LoRaWAN equipment in the US is
   commonly tested under with 8 channels. Fewer channels shorten the sweep in
   proportion and make SF9 comfortable (16 channels: about 103 ms), at the
   price of less protection against a bad frequency. This is a regulatory
   reading that I have not verified beyond the sources in section 10.
3. **Modes.** H0, H1 and H2 as in section 3.4 (recommended). Optional: Codec2
   2400 or 1200 instead (both need enabling in `cmake/codec2.cmake`, both run
   with little time to spare), and Opus 6K at SF6.
4. **Acknowledgement.** Leave it out unless work item 5 shows the burst is
   missed too often (recommended).

## 9. Later options, not for now

- **Acknowledged sync**, as in the earlier code, with the transmitter retrying
  in its next slot. The answering station needs a record of its own use of
  that channel in the last 20 s.
- **Joining an over late.** With a seed shared by build option, a receiver
  whose CAD finds any LoRa symbol on a channel knows the slot from the channel
  and can wait on the next one. Untested.
- **Hopping inside a packet.** The LR2021 has it (`SetLoraHopping`, driver
  function `lr20xx_radio_lora_set_freq_hop()`, up to 40 frequencies and a hop
  period in symbols). It would lift the 0.4 s limit on a packet, but no codec
  here fits at SF10 even then. Untested on the chip.
- **250 kHz.** 25 channels, half the sweep, the same −133 dBm with Codec2
  1300, 1200 or 700C at SF10, 0.25 W limit. It depends on the 20 dB bandwidth
  measuring 250 kHz or more.
- **Playing frames as they arrive**, with an SNR gate as in ADR.

## 10. Where the figures come from

- Rules: section 2. Links:
  <https://www.ecfr.gov/current/title-47/chapter-I/subchapter-A/part-15/subpart-C/subject-group-ECFR2f2e5828339709e/section-15.247>
  (authoritative), <https://www.law.cornell.edu/cfr/text/47/15.247> (the copy
  read). On the hybrid rule: <https://docs.helium.com/hotspot-makers/fcc-compliance>
  and the test report at <https://fcc.report/FCC-ID/Z7HEMBLR1302/5610001.pdf>,
  both found by a web search and not read in full.
- Sensitivity, CAD thresholds, fast CAD, image rejection and calibration,
  hopping inside a packet: `/home/wroberts/tmp/rf/lr20xx/LR20xxDatasheet_V2_2.txt`
  (Table 3-17, Table 6-19, sections 6.4, 9.4 to 9.6, 9.8, 9.9.11).
- Time on air and what fits: computed on 2026-12-08 with
  `lr20xx_radio_lora_get_time_on_air_in_ms()` from `lr20xx_driver`. The
  conditions are in section 3.1, so the tables can be reproduced.
- Sweep times in section 5.4: a model, anchored on one measurement of the
  earlier branch (SF6, about 1 ms per channel).
- The earlier implementation: read from branch `origin/lr20xx_fhss`; its test
  results are its own records.
- The Zephyr app: read from the code at commit `d75ee23`.
