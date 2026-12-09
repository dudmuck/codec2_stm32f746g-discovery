# Plan: channel scan and channel setting on the touchscreen

Written 2026-12-09 as a hand-off. It assumes no knowledge of the sessions that
produced it. It replaces frequency hopping, which was a no-go (`FHSS_PLAN.md`,
`docs/fhss_go_no_go.md`, commit 8255c9e). Section 2 holds the owner's
decisions, section 3 the measurements they rest on, section 4 the design and
section 5 the bench checks.

The startup scan and conducted checks are recorded in the
[channel scan bench report](docs/channel_scan_bench.md). The radio-screen
channel controls and the band-end and flatness checks are recorded in the
[RF channel selection bench check](docs/rf_channel_selection.md).

## 1. Goal

Two touchscreen features that share one channel table:

- **Channel scan.** A SCAN button on the startup (rate) screen opens a
  screen with one bar per channel showing received signal strength. It shows
  interference and other signals before a channel is chosen. The scan only
  receives; it never transmits.
- **Channel setting.** The operating channel can be picked from the scan
  (USE), and changed on the radio screen, always inside 902 to 928 MHz.

## 2. Owner decisions

Decided on 2026-12-08 (channels) and 2026-12-09 (scan).

| Item | Decision |
|---|---|
| Channel grid | 1 MHz. Channel n is 903.6 + n MHz, n = 0 to 23, so 903.6 to 926.6 MHz. Today's 917.6 MHz is channel 14. |
| Band limit | The centre stays between 903.0 and 927.0 MHz at any bandwidth, so a 1000 kHz signal keeps at least 0.5 MHz from each band edge. |
| Boot | Every boot uses `CONFIG_APP_RF_FREQ_HZ` (917.6 MHz). Nothing is saved to flash. |
| Scan filter | FSK receive with the 1111 kHz filter (`LR20XX_RADIO_FSK_COMMON_RX_BW_1_111_000_HZ`), one reading per channel at its centre. |
| Reads per channel | 64 instant-RSSI reads per channel per sweep, averaged in linear power. Each bar shows the linear mean of the last 4 sweeps. A peak-hold mark shows the highest single-sweep value since the scan opened or since CLR. |
| Pick from the scan | Yes: tap a bar, then USE sets that channel for this session. |

Both stations are set by hand. There is no over-the-air change of channel.

## 3. What the design rests on

### 3.1 The waeng-1835 measurements

Source: `/mnt/us01devwr01/home/wroberts/waeng-1835/waeng-1835_jam_detect_report.html`,
bench data from 2026-11-12 to 2026-11-19. These are the LR2021 results used
here:

- **Retune in receive.** SetRfFrequency in continuous receive returns OK, the
  chip stays in receive, and the next RSSI read is at the new frequency. A scan
  is one SetRx, then SetRfFrequency plus N GetRssiInst per channel.
- **No settle wait.** Reads were correct 3 µs after BUSY fell. On a second
  host the worst read was 1.6 dB low at 0 to 3 µs and settled from 6 µs.
- **Cost on the chip side** (12.5 MHz SPI):
  - SetRfFrequency: 5.4 µs frame plus 74.1 µs BUSY;
  - GetRssiInst: a 2.5 µs command plus 16.6 µs BUSY, then a 3.8 µs read plus
    10.3 µs BUSY;
  - so one channel costs 79.5 + N × 33.2 µs.
- **Scatter.** One read varies by 3.2 dB at the noise floor (111 kHz filter).
  Averaging is done in linear power.
- **Weakest rise detected.** These are rises above the floor seen in 90 % of
  looks at 1 % false alarms. Read N times and averaged:

  | N | Rise detected |
  |---:|---|
  | 1 | 9 to 13 dB |
  | 8 | 4.6 dB |
  | 16 | about 4 to 5 dB |
  | 64 | about 2 dB (LR1110 and SX1262; the LR2021's 5 dB test steps could not resolve it) |

- **Between channels** (111 kHz filter). The reading is within 1.2 dB over
  ±27 % of the filter width, 1.6 to 3.9 dB low at ±45 %, and 10 to 14 dB low
  at ±63 to 68 %. Rule: the step must not exceed the filter.
- **928.0 MHz.** It is a harmonic of the 32 MHz reference (29 × 32 MHz) and
  reads 5 to 8 dB high. The top channel's filter ends near 927.2 MHz, so it
  is outside the grid.
- **Drift.** The floor drifted 0.2 dB in 6.5 minutes and differs from unit to
  unit.
- **Levels.** All levels are the chip's RSSI readings, not calibrated power.

### 3.2 What follows for this design

- **What a bar means.** With a filter about as wide as ADR's 1000 kHz signal,
  a bar R dB above the floor shows the noise plus interference in the band
  ADR uses. At its weakest rungs ADR would lose about R dB of range on that
  channel.
- **Narrowband signals.** They are diluted by the wide filter. For example,
  −115 dBm in 125 kHz is about 6 dB below the 1 MHz floor and raises the bar
  by about 1 dB, which is also about its effect on ADR.
- **Sweep time.** On the chip side, 24 × (79.5 + 64 × 33.2) µs = 53 ms. The
  STM32's SPI overhead adds to this; bench check 1 measures it. The Zephyr
  layer spins on BUSY in 1 µs steps (`lr20xx_hal_zephyr.c`), so it does not
  add the sleeping waits that slowed the Raspberry Pi host.
- **What the screen shows.**
  - The 4-sweep mean, equivalent to 256 reads, should show rises of about
    1 dB and settles in about 4 sweeps.
  - The peak-hold mark uses single sweeps of 64 reads, about 2 dB.
  - Four short looks per channel, spread over the 4 sweeps, catch short
    bursts better than one long look would.
- **Filter edges, scaled to 1111 kHz.** This scaling is an assumption that
  bench check 4 measures. A signal within ±300 kHz of a centre reads within
  1.2 dB. A tone midway between two channels (500 kHz from both) reads about
  2 to 4 dB low in both. Neighbouring filters overlap slightly, so there is
  no gap.

## 4. Design

### 4.1 Channel table and session frequency

- One table or function for both features: `channel_hz(n) = 903600000 +
  n × 1000000` for n = 0 to 23, and the nearest channel to a frequency.
- Add `range 903000000 927000000` to `APP_RF_FREQ_HZ` in `Kconfig`.
- Add a session frequency, set from `CONFIG_APP_RF_FREQ_HZ` at boot.
  - `start_radio()` (`src/radio/radio.c`) uses it in place of the constant.
  - `fhss_cad_bench_leave()` restores it in place of the constant.
- If the boot frequency is off the grid, the first UP or DOWN goes to the
  nearest channel in that direction. USE always sets a grid channel.

### 4.2 Startup screen

- Add a SCAN button to the rate screen in `src/ui.c`, clear of the rate and
  microphone buttons.
- Add a console key for the same, so bench scripts can drive it. Pick a key
  that is unused at the boot menu.
- Add a line showing the session channel, for example "ch 14  917.6 MHz".

### 4.3 Scan engine

The radio is not started until a rate is chosen (`select_rate()`, then
`configure_radio()` and `start_radio()` in `src/main.c`). `start_radio()`
resets and configures the chip, so the scan owns the chip from the startup
screen until it exits.

- **Entry:**
  1. Reset and initialise the radio as `Init_lr20xx()` does.
  2. Select the FSK packet type, with FSK modulation parameters using the
     1111 kHz filter. Nothing is received, so the filter is the setting that
     matters. Choose a bit rate and deviation the driver accepts with it.
  3. Run front-end calibration at 908, 916 and 924 MHz (the table in
     `src/fhss_cad_bench.c`).
  4. Start continuous receive.
- **Each sweep.** For each channel n = 0 to 23:
  1. SetRfFrequency to `channel_hz(n)` while still in receive, with no wait.
  2. Take 64 GetRssiInst reads, including the half-dB bit.
  3. Average them in linear power.
- **Per-channel state:**
  - the last 4 sweep values;
  - the bar value, the linear mean of the values held so far;
  - the peak, the highest single-sweep value since entry or CLR.
- **Between sweeps:**
  - Post the results to the UI under a lock, as the status line does now.
  - Handle BACK, CLR, bar selection and USE from touch and console.
- **Exit:**
  - BACK: standby, then return to the rate menu.
  - USE: set the session channel to the selected bar, then do the same.
- **Console log.** Every 4 sweeps, print one line: sweep count, time per
  sweep in µs, and the 24 bar values in 0.1 dB. Printing must not hold up the
  sweep.
- **Accidental packets.** An accidental FSK packet start must not stop the
  reads or take the chip out of receive. Bench check 5 tests it.

### 4.4 Scan screen (480 × 272)

- A title bar with the board label, as on the other screens.
- **Bars:**
  - 24 bars across, about 18 px per channel.
  - A fixed scale in RSSI dBm, about −115 to −35 dBm (2.5 px per dB), with
    lines and labels every 10 dB.
- **Colour** by rise of the bar above the quietest channel's bar: under 1 dB
  green, 1 to 3 dB amber, over 3 dB red. This is relative: the quietest
  channel may itself be raised.
- **Marks:**
  - a peak-hold tick on each bar;
  - the session channel outlined;
  - the quietest channel marked.
- **Selection.** Tapping a bar selects it and shows a readout such as
  "ch 7  910.6 MHz  −108.2 dBm avg  −101.5 peak  +0.4 dB".
- **Buttons:**
  - BACK;
  - CLR, which clears the peaks;
  - USE, enabled once a bar is selected.
- **Refresh.** Update once per sweep. The LVGL drawing must not slow the
  sweep noticeably.

### 4.5 Channel setting on the radio screen

- **Controls:**
  - A channel UP/DOWN pair (`make_updown`) and a label such as
    "ch 14  917.6 MHz".
  - It works in fixed mode and in ADR, so keep it out of
    `fixed_radio_buttons`, which ADR disables.
  - Ignore it during an over.
  - Stop at channels 0 and 23 without wrapping.
- **Console.** Add channel up and down keys. Print the frequency at boot and
  after each change.
- **Apply:**
  1. Put the radio in standby.
  2. Call `lorahal.setChannel(hz)`.
  3. Return to receive.

  Gate it as the BW and SF steps are gated (`radio_cfg_allowed()`) in fixed
  mode, and on `adr_idle()` with no measurement running in ADR.
- **Calibration:**
  - Problem: `SetChannel_lr20xx()` recalibrates only after a 50 MHz move
    (`LR20XX_CALIBRATION_DELTA_HZ`), so it never recalibrates inside the band.
    The LR20xx datasheet, section 6.4, asks for recalibration after more than
    10 MHz and gives image rejection of 35 dB uncalibrated and 45 dB
    calibrated.
  - Fix, either of: calibrate at 908, 916 and 924 MHz in `start_radio()`, or
    recalibrate at the new frequency on every change.
  - Either way, channel 14's calibration point changes from today's single
    917.6 MHz point. Bench check 7 rechecks it.

### 4.6 Build and tests

- `CONFIG_APP_CHANNEL_SCAN`, a bool, default y. The scan uses FSK receive
  whichever modem the build selects. The channel setting is part of every
  build.
- **Host tests:**
  - the channel table, its limits and the snapping from an off-grid boot
    frequency;
  - refusal of a channel step during an over;
  - the scan arithmetic: linear mean, 4-sweep ring, peak and CLR. Keep it in
    a form the host build can compile.
- Both firmware builds, the host ADR tests and the nine fixed rates must
  still pass.

## 5. Bench checks

- **Setup:**
  - Cabled as usual: Board A, the marked 20 dB pad, the Vaunix LDA, Board B.
  - PA row 8.
  - Set the LDA's frequency to the channel under test.
- **Rules:**
  - No RF connection changes are needed. Ask the owner before any.
  - The scanning board transmits nothing.
  - For checks 2, 4 and 5, add an opt-in bench command on the other board to
    send an unmodulated carrier on a chosen channel plus an offset in
    100 kHz steps. Put it behind a Kconfig option, as
    `APP_FHSS_CAD_BENCH` is. Use it only with the cable connected.

1. **Quiet baseline and timing.** With B idle and the LDA at 120 dB, run 25
   sweeps on each board as the scanning receiver. Record:
   - each channel's mean;
   - the single-read scatter with the 1111 kHz filter;
   - on one channel, the scatter of the N-read average for N = 1, 4, 16, 64
     and 256;
   - the measured sweep time and each board's floor.

   What to check:
   - The floor should be about 10 dB above a 111 kHz floor. That confirms
     the 1111 kHz filter took effect.
   - If the scatter stops falling as 1/√N, consecutive reads are
     correlated. Report that before changing N.
   - Flag any channel standing above its neighbours: these are the board's
     own spurs. Candidates include harmonics of the Discovery's 25 MHz
     crystal (37 × 25 = 925.0 MHz, in channel 21) and of the audio and
     display clocks.
2. **Level response.**
   - Put the carrier on channel 14 and step the LDA from 0 dB in 10 dB steps,
     then in 1 dB steps near the floor.
   - Record bar and peak against the LDA. Above the floor the slope should
     be 1 dB per dB.
   - Find the weakest LDA at which the 4-sweep bar stands at least 1 dB above
     its quiet mean in at least 90 % of updates.
   - Give the RSSI offset against the bench's known level: LDA 0 is about
     −100 dBm at the receiver, from the ADR calibration.
3. **Packet signals.** B sends an ADR over and a fixed-rate over on
   channel 14. The bar rises and the peak-hold catches the packets.
4. **Between channels.**
   - Put the carrier at channel 14's centre and at ±300, ±500 and ±600 kHz.
   - Record channels 13, 14 and 15.
   - This measures the 1111 kHz filter shape. A tone midway between channels
     should read within about 4 dB in both neighbours.
5. **Strong signals.**
   - With the carrier at LDA 0 on channels 3, 14 and 20 in turn, record all
     24 bars. Note any other bar that rises, from images or neighbouring
     channels.
   - With B sending LoRa packets on channel 14, the other channels'
     readings and the sweep time must not change.
6. **Exit and pick.**
   - On both boards: scan, USE channel 3, choose a rate, and run an ADR over
     in each direction.
   - BACK without USE keeps 917.6 MHz.
   - A reset returns to 917.6 MHz.
7. **Channel setting:**
   - Both boards on channel 0, then on channel 23: an ADR over and a
     fixed-rate over in each direction.
   - A on channel 14 and B on 15: no link and no stuck state, and the link
     returns once they match.
   - The rung 7 1 % packet-error point at channels 0, 14 and 23 in one
     direction, with 200-packet cells. Channel 14 should match the earlier
     figures within 0.5 dB, the tolerance used for the section 9.8 recheck
     in `ADR_PLAN.md`.

## 6. Records

- A README section covering the scan screen, the channel setting and the
  console keys.
- Results in `docs/` with CSVs: baseline and timing, level response, filter
  shape, strong signals, and the band-end and flatness checks.

## 7. Out of scope

- Saving the channel to flash.
- Changing channel over the air.
- Choosing a channel automatically.
- Scanning while the link runs. The scan runs only from the startup screen.
- A detail view in 100 kHz steps with the 111 kHz filter, as in waeng-1835:
  240 bins, about 0.53 s per sweep at 64 reads. This is a later option.
- Measuring band-edge emissions with a spectrum analyzer.
