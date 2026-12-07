# Plan: adaptive data rate (ADR) for the Opus / Codec2 LoRa transceiver

Written 2026-12-04 as a hand-off. It assumes no knowledge of the session that
produced it. Read sections 1 to 4 before touching code; sections 5 to 8 are the
work.

State on 2026-12-06: phases 0 to 4 are complete and their results are recorded
in section 5. Sections 9.1 to 9.6 record the follow-up work, including
Decision 10 and its bench verification.

Decision 11 added Codec2 700C on rung 8 at 500 kHz. Section 9.8 records
the implementation and cabled verification. Section 9.9 records the
preamble comparison and the decision to retain eight symbols.

Terms used throughout:

- **over**: one push-to-talk transmission, from key-up to release.
- **rung**: one step of the rate ladder: a LoRa setting plus a codec setting
  plus a packet layout.
- **rendezvous setting**: the one LoRa setting every idle receiver listens on.
- **announce**: a short packet on the rendezvous setting that starts each over
  and names the rung the rest of the over uses.

## 1. Goal

Two stations in a half-duplex push-to-talk conversation pick the audio quality
that the radio link supports at that moment, without operator action:

- strong signal: fast LoRa setting, high-bitrate Opus;
- weaker signal: slower LoRa setting, lower-bitrate Opus;
- weakest signal: slowest LoRa settings, Codec2 vocoder.

Done, for the first version, means:

1. With a variable attenuator between two stations, sweeping from strong to
   weak moves the conversation down the ladder to Codec2 and back up, with
   audio in every over and no operator action.
2. A lost over (deep fade, collision) does not leave the two stations on
   different settings: the next over gets through.
3. With ADR switched off the firmware behaves and sounds as it does today, and
   stays on-air compatible with the FreeRTOS firmware at the fixed rates.
4. The switching thresholds come from measurements on this hardware, and the
   host simulation covers the scenarios in section 5, phase 4.

Out of scope for the first version: changing rung in the middle of an over,
nets of more than two stations, FSK.

## 2. Starting state (historical)

This section records the pre-Phase-0 setup and build notes from 2026-12-04.
See section 5 for the hardware results, section 7 item 5 for the cabled
bench, and [the README](README.md) for current firmware operation.

Repository `~/src/codec2_stm32f746g-discovery`, branch `zephyr-adr`, started
from `origin/freertos-opus` (cc1e239). Its first commit holds the Zephyr port
(`zephyr_app/`, this plan included), the `opus` submodule update with the
matching `Opus_Lib.cmake` change, and Codec2 as a submodule again. Commit the
ADR work on this branch.

| item | state |
|---|---|
| Zephyr port, `zephyr_app/` | Builds clean for LoRa and FSK (460 KB of 1 MB flash, 181 of 256 KB RAM, 46 of 64 KB DTCM, 0.4 of 8 MB SDRAM). The owner has flashed it and reports it running. Audio, the radio link, the touch screen and stack headroom have **not** been checked on hardware by anyone yet. |
| Opus | Submodule at de57d490 (v1.6.1-120), upstream `main` on 2026-12-04. Fixed point, CBR. |
| Codec2 | Submodule at `codec2/`, 310777b (1.2.0-108), upstream `main` on 2026-12-04; the only change since 96e8a19 is a README. Not built into anything yet. |
| Bench hardware | Both Discovery boards have LR2021 shields fitted and show in `pyocd list` (ST-Link 066EFF3837334D4E43111933 and 0672FF545554827867064554). The R&S SMBV is on USB (`0aad:005f`). The attenuator is a Vaunix Lab Brick LDA-802EH (`041f:121b`; 0 to 120 dB in 0.1 dB steps), driven with `/mnt/foo/vaunix_lda/lda.py` (read its README, and set a floor). **No RF cables are connected yet.** |
| Host simulation, `zephyr_app/tests/host_sim` | Runs the real `stream.c`, `main.c`, radio layer and Semtech driver on Linux against a simulated LR2021; two processes make a link. All nine fixed rates pass with AddressSanitizer and UBSan. The simulated chip encodes assumptions about FIFO interrupt behaviour that have not been compared with the real chip. |
| ADR experiments, `zephyr_app/tests/adr` | `ladder.c` (which codec fits which LoRa setting) and `opus_switch_test.c` (Opus switching at run time). `opus_bandwidth.c` (audio bandwidth libopus picks per ladder rate, section 9.1) was added after phase 4. `./build.sh` builds all three. |

`zephyr_app/README.md` describes the port: build, wiring, threads, files.

Build, as it had to be done on this machine (the `west` script and the SDK host
tools carry stale paths from an old install location, and `ninja` is missing):

    export ZEPHYR_BASE=/run/media/wroberts/data/zephyrproject/zephyr
    export ZEPHYR_SDK_INSTALL_DIR=/run/media/wroberts/data/zephyr-sdk-0.17.4
    cd /run/media/wroberts/data/zephyrproject
    /run/media/wroberts/data/miniconda3/bin/python -m west build -b stm32f746g_disco \
        -d <build dir off the nearly full data drive> ~/src/codec2_stm32f746g-discovery/zephyr_app \
        -o=-j16 -- -G"Unix Makefiles" -DDTC=<dtc wrapper>

The `dtc` wrapper runs the SDK's `dtc` through the SDK's own loader:
`SR=$ZEPHYR_SDK_INSTALL_DIR/sysroots/x86_64-pokysdk-linux; exec $SR/lib/ld-linux-x86-64.so.2 --library-path $SR/lib:$SR/usr/lib $SR/usr/bin/dtc "$@"`.
Re-running the SDK's `setup.sh` and installing ninja would remove the need for
all of this.

## 3. What is known

### 3.1 Checked on the host (repeatable with `tests/adr`)

- **Opus changes mode between frames without side information.** One encoder
  and one decoder, both opened at 48 kHz mono, with bitrate, maximum audio
  bandwidth and frame duration changed as often as every frame: every packet
  had the exact CBR size (30, 40, 60, 80, 120, 160, 240 bytes at 40 ms; 480,
  720 at 60 ms) and there were no decode errors. The decoder was given only
  the packet bytes. State is 15.3 KB (encoder) + 18.4 KB (decoder) in the host
  build.

  What this does not show: the input is 3 s of 8 kHz speech interpolated to
  48 kHz, so it holds no speech above 4 kHz, and the only measure of a clean
  switch is the largest sample-to-sample step near a switch against the
  largest anywhere. By that measure a switch in mid-speech is clean, also with
  noise added above 4 kHz (option `f`). Nobody has listened to a switch
  between the wideband and fullband modes on real fullband speech.

  With option `r` the test resets encoder and decoder (`OPUS_RESET_STATE`) at
  every switch: sizes stay exact, nothing fails, and the CBR, complexity and
  DTX settings survive the reset. A reset in mid-speech makes a click (largest
  step 16888 against 3641 without it), so a reset belongs only at the start of
  an over.
- **Which codec streams at which LoRa setting** (`ladder.c`, using the Semtech
  driver's own time-on-air function): section 4.1.

### 3.2 From the LR2021 driver headers in this repository

- Packet status after a received LoRa packet gives `snr_pkt_raw` (quarter dB),
  `rssi_signal_pkt_in_dbm` (signal power with noise removed), `rssi_pkt_in_dbm`
  (total power) and `detector` (which detector received it).
- `LR20xx_service()` in `src/radio/lr20xx.c` reads the packet status at RX_DONE
  and passes the two RSSI readings and SNR to `rxDoneCB()`. The `?` command
  prints those readings from the last completed packet.
- "Side detectors" let one receiver listen on several spreading factors at
  once. Limits, from `lr20xx_radio_lora.h`: same bandwidth as the main
  detector; the main detector must have the lowest SF; all SFs different and
  within 4 of each other; at 500 kHz and above at most 2 side detectors, and
  only 1 if the main SF is 10 or more. So a receiver covers at most three
  neighbouring SFs, never the whole ladder. Nothing in this repository or in the
  measurement project below has used them.

### 3.3 Existing LoRa measurements

Location: `/mnt/foo/nfs_share_for_pis/lr11xx_module/rssi_calibration/`, with
analysis in `../ADR_ENGINE_STATE.md`. They belong to a different project (a Linux
driver for the same chip) and were taken on a Raspberry Pi with an LR2021,
conducted from the R&S SMBV100A at 915 MHz: CR 4/5, explicit header, CRC on,
8-symbol preamble, low data rate optimisation off, RX boost off, vendor PRAM
patch loaded. Level for 1 % packet error:

| setting | level, dBm | payload | axis | file |
|---|---|---|---|---|
| SF5 / 1000 kHz | −110.3 | 16 B | true power at chip | `lora_bw1000.csv`, "re-measured direct" |
| SF6 / 1000 kHz | −113.2 | 16 B | true power | same |
| SF7 / 1000 kHz | −115.7 | 16 B | true power | same |
| SF8 / 1000 kHz | −118.6 | 16 B | true power | same |
| SF7 / 500 kHz | −119.7 | 16 B | true power | same, "BW500 controls" |
| SF8 / 500 kHz | −122.5 | 16 B | true power | same |
| SF7 / 500 kHz | −120.5 | 235 B | true power | `lora_smbv_sensitivity.csv` |
| SF9 / 500 kHz | −125.8 | 235 B | true power | same |
| SF11 / 500 kHz | −132.5 | 142 B | true power | same |
| SF10 / 500 kHz | −127.6 | 16 B | chip's `rssi_signal_pkt` | `lora_smbv_bw500_20260805.md` |

Chip-reported SNR at the 1 % point, where it was recorded (all 500 kHz):
SF7 −8.25 dB, SF9 about −13.1 dB, SF11 −19.3 to −19.5 dB.

The sessions disagree with each other by about 1 dB (for SF7 / 500 kHz the
235-byte figure is better than the 16-byte one, the opposite of the
payload-length effect another session measured as 1.35 dB). Treat the table as
good to ±1 dB and do not read finer structure into it.

**Not measured anywhere:** SF9 to SF12 at 1000 kHz; SF5, SF6 and SF12 at
500 kHz; anything narrower; chip-reported SNR at the cliff for any 1000 kHz
setting; long packets at 1000 kHz; anything at all on the Discovery board with
its shield and this firmware (which loads no PRAM patch).

Findings from those notes that shape this design (not re-verified here):

1. `rssi_pkt_in_dbm` stops falling at the noise floor: it read −113.5 dBm at
   every level of a 500 kHz waterfall in which packet error went from 0 to
   100 %. It cannot drive ADR. SNR and `rssi_signal_pkt_in_dbm` keep tracking.
2. `snr_pkt_raw` saturates at +14.75 dB, reads about 1.25 dB low near +8 dB, and
   is accurate from 0 dB down.
3. The error cliff is steep: 0 errors in 130 packets, then 2.5 % errors 0.6 dB
   lower. Packet loss gives no early warning; margin has to come from SNR.
4. The LoRa CRC passed corrupt packets at threshold SNR on two separate
   occasions. Control fields need their own check.
5. Packet status is only valid after RX_DONE; without it the chip returns stale
   values with no error.
6. Signal generator traps: the SMBV level is RMS over the whole ARB file
   including the idle gap, so the in-burst level differs per file by 5 to 15 dB;
   a looped file must hold one packet and a gap or the receiver never re-arms;
   gr-lora_sdr cannot produce SF5 or SF6 frames the LR2021 accepts (they were
   measured by capturing an LR2021 transmission and replaying it); select the
   waveform before arming the receiver; upload to `/hdd` on the instrument
   because `/var/user` is full.

### 3.4 Weak signals between two boards: low transmit power, no shielding

Two boards joined by a cable and attenuators are also joined by radiation from
one board to the other. The measurement project found
(`/mnt/foo/nfs_share_for_pis/lr11xx_module/ADR_ENGINE_STATE.md`, sections 10 to
12 and 16.1; not re-verified here):

- On its two-board bench the radiated path was a fixed loss of about 103 dB in
  one direction and 114 dB in the other (−81 and −92 dBm received at +22 dBm
  transmit power with the attenuator at maximum).
- The radiated path and the cable carry the same transmitter output, so
  lowering transmit power lowers both alike. Only the cable loss separates
  them: cable signal over leak, in dB, is the radiated loss minus the cable
  loss. Near 100 dB of attenuation the leak dominated and the attenuator no
  longer set the level.
- So a weak level is reached by lowering transmit power and keeping the
  attenuation small. The owner has decided the bench is built this way;
  shielding is not needed.

The settings that take the LR2021 transmitter down are in
`/mnt/foo/nfs_share_for_pis/hydra_develop/examples/main_examples/mcp_radio/docs/lr2021_low_tx_power_ladder.md`
(conducted, 915 MHz, SF7 / 125 kHz, one Raspberry Pi board; each row below
decoded 10 packets of 10). Rows on the low-frequency PA (`pa_sel` 0,
`pa_hf_duty_cycle` 16):

| row | `pa_lf_mode` | `pa_lf_duty_cycle` | `pa_lf_slices` | `power_half_dbm` | measured, dBm |
|---|---|---|---|---|---|
| 1 | 0 | 0 | 0 | −18 | −17.9 |
| 3 | 3 | 7 | 7 | −30 | −26.9 |
| 5 | 1 | 0 | 0 | −30 | −33.9 |
| 6 | 0 | 0 | 0 | −30 | −37.2 |
| 7 | 3 | 0 | 2 | −30 | −39.4 |
| 8 | 3 | 0 | 0 | −18 | −77.5 |
| 9 | 3 | 0 | 0 | +44 | −80.5 |

Only row 1 is a documented setting; the others use an undefined `pa_lf_mode` or
a power value below the documented range. They repeated to 0.1 dB on that
board, and the measurement project read row 3 as 2.4 dB stronger on a second
board. That note warns against its row 4 (level wanders) and against its rows
on the high-frequency PA (level depends on what is connected to the other RF
port).

For this ladder a sweep has to cover about −95 dBm (where the SNR reading
reaches its +14.75 dB ceiling) to about −133 dBm (below the SF12 level of
about −130 dBm estimated in 4.1):

| transmit setting | cable loss for −95 to −133 dBm | spare under a 103 dB radiated loss |
|---|---|---|
| row 8, −77.5 dBm | 17.5 to 55.5 dB | 47 dB or more |
| row 6, −37.2 dBm | 58 to 96 dB | 7 dB at the weak end: not enough |

Use row 8 or 9 on both stations, with a fixed pad of about 20 dB and a step
attenuator of 40 dB or more. Keep the cable loss at least 20 dB under the
radiated loss.

Not known for this hardware, checked in phase 3:

- the radiated loss between the Discovery boards with a conducted pad reference;
- the level of each row on these LR2021 shields at 917.6 MHz and 1000 kHz;
- whether in rows 8 and 9, where the PA is almost off, something other than
  the PA radiates enough to matter. The fixed-loss model above assumes the PA
  is the source.

**Phase 0 terminated-port readings, 2026-12-04.** Both Discovery boards
with LR2021 shields were terminated in 50 Ω, with no RF cable between them.
Each rate ran for ten seconds per direction at 917.6 MHz. Loss is
`22 dBm − rssi_signal_pkt`, using nominal transmit power and no pad
reference. RSSI and SNR are the last completed packet at each receiver.
Counts are the TX test frames queued and the RX frames counted. The four
error counts are sequence drops, duplicates, corrupt frames and streaming
gaps. A failed run is assigned to the link unless the observed SNR
is more than 5 dB above the section 4.4 limit for the measured SF. This uses
the plan's 3 dB starting margin plus 2 dB for the provisional thresholds and
untested fixed-rate bandwidths. A last-packet reading cannot describe the
SNR of a missing or corrupted packet.

| Rate | Direction | BW (kHz) / SF | Queued / received | Drop / dup / corrupt / gap | `rssi_pkt` (dBm) | `rssi_signal_pkt` (dBm) | SNR (dB) | Loss (dB) | Result |
|---|---|---|---|---|---:|---:|---:|---:|---|
| 6K | A → B | 500 / 9 | 250 / 250 | 0 / 0 / 0 / 0 | -99 | -98 | 9.5 | 120 | Pass |
| 6K | B → A | 500 / 9 | 250 / 250 | 0 / 0 / 0 / 0 | -109 | -109 | 0.75 | 131 | Pass |
| 8K | A → B | 500 / 8 | 249 / 249 | 0 / 0 / 0 / 0 | -99 | -98 | 10.5 | 120 | Pass |
| 8K | B → A | 500 / 8 | 249 / 249 | 0 / 0 / 0 / 0 | -109 | -110 | 1.5 | 132 | Pass |
| 12K | A → B | 500 / 7 | 250 / 250 | 0 / 0 / 0 / 0 | -99 | -98 | 10 | 120 | Pass |
| 12K | B → A | 500 / 7 | 250 / 250 | 0 / 0 / 0 / 0 | -109 | -110 | 1 | 132 | Pass |
| 16K | A → B | 500 / 7 | 249 / 249 | 0 / 0 / 0 / 0 | -99 | -98 | 10 | 120 | Pass |
| 16K | B → A | 500 / 7 | 249 / 249 | 0 / 0 / 0 / 0 | -109 | -110 | 1 | 132 | Pass |
| 24K | A → B | 500 / 6 | 250 / 250 | 0 / 0 / 0 / 0 | -99 | -98 | 9.25 | 120 | Pass |
| 24K | B → A | 500 / 6 | 250 / 250 | 0 / 0 / 0 / 0 | -109 | -109 | 0.5 | 131 | Pass |
| 32K | A → B | 500 / 5 | 250 / 250 | 0 / 0 / 0 / 0 | -99 | -98 | 8 | 120 | Pass |
| 32K | B → A | 500 / 5 | 250 / 250 | 0 / 0 / 1 / 0 | -109 | -109 | 1.25 | 131 | Link |
| 48K | A → B | 812 / 5 | 250 / 250 | 0 / 0 / 0 / 0 | -99 | -98 | 7.25 | 120 | Pass |
| 48K | B → A | 812 / 5 | 250 / 249 | 1 / 0 / 12 / 0 | -108 | -110 | -1 | 132 | Link |
| 64K | A → B | 1000 / 5 | 167 / 167 | 0 / 0 / 0 / 0 | -99 | -98 | 7 | 120 | Pass |
| 64K | B → A | 1000 / 5 | 167 / 107 | 19 / 0 / 22 / 0 | -108 | -111 | -1.75 | 133 | Link |
| 96K | A → B | 1000 / 5 | 166 / 166 | 0 / 0 / 0 / 0 | -99 | -98 | 7.25 | 120 | Pass |
| 96K | B → A | 1000 / 5 | 166 / 105 | 5625 / 76 / 4 / 0 | -108 | -110 | -1.5 | 132 | Link |

The nominal estimate was 120 dB A → B and 131–133 dB B → A. A → B
passed every rate. B → A passed 6K through 24K. The 32K through 96K
failures were link-limited, with last-packet margins of 3.25, 1, 0.25,
and 0.5 dB respectively. In the 96K run, corrupt sequence numbers drove
the drop counter above the number of frames queued, so it cannot estimate
actual packet loss in that run.

The absolute level of a row needs no calibration for ADR work: the receiver's
own SNR and `rssi_signal_pkt_in_dbm` are the measure.

In the firmware today the PA configuration is written once at radio
initialisation (low-frequency PA, mode 0, duty 6, slices 7, in
`src/radio/radio_lr20xx.c`); `set_tx_dbm_lr20xx()` in the same file clamps
`power_half_dbm` to −19 … +44 and uses a 48 µs ramp (the note used 32 µs);
`CONFIG_APP_TX_DBM` has the range −9 … 22 and defaults to −5. The Semtech
driver passes all the fields through unchecked.
`lr20xx_radio_common_set_pa_cfg()` must be called before
`lr20xx_radio_common_set_tx_params()`, with the chip in standby.

## 4. Design

Recommended design for the first version. Section 7 lists the choices that are
the owner's to confirm; the code should keep them easy to change.

### 4.1 Ladder: one bandwidth, SF5 to SF12

1000 kHz, CR 4/5, 8-symbol preamble, explicit header, and no LoRa CRC.
Full stream packets have a three-byte application header and a one-byte
payload check (4.3). Packet timing comes from `tests/adr/build/ladder`
built with `-DHDR=4`. The level column gives the historical Phase 3
Board B estimates from the full-length v1 cabled PER sweep in section 5.
The v2 ADR thresholds are in section 9.7. Section 9.8 adds the v3
500 kHz rung and rendezvous setting.

| rung | SF | codec | codec frame | frames per packet | payload | time on air / audio carried | Board B level at 1% PER (dBm) |
|---|---|---|---|---|---|---|---|
| 0 | 5 | Opus 64 kbit/s fullband | 60 ms, 480 B | half a frame (2 packets per frame) | 244 B | 34 / 60 ms | −109.5 |
| 1 | 6 | Opus 48 kbit/s fullband | 40 ms, 240 B | 1 | 244 B | 28 / 40 ms | −112.5 |
| 2 | 7 | Opus 24 kbit/s wideband | 40 ms, 120 B | 1 | 124 B | 26 / 40 ms | −115.0 |
| 3 | 8 | Opus 16 kbit/s wideband | 40 ms, 80 B | 2 | 164 B | 58 / 80 ms | −119.0 |
| 4 | 9 | Opus 12 kbit/s wideband | 40 ms, 60 B | 4 | 244 B | 149 / 160 ms | −121.2 |
| 5 | 10 | Opus 6 kbit/s narrowband | 40 ms, 30 B | 4 | 124 B | 149 / 160 ms | −124.5 |
| 6 | 11 | Codec2 3200 | 20 ms, 8 B | 12 | 100 B | 226 / 240 ms | −127.5 |
| 7 | 12 | Codec2 1600 | 40 ms, 8 B | 8 | 68 B | 309 / 320 ms | −130.0 |

Why one bandwidth: a rung change is then only an SF change, the chip's SNR
reading has a common scale across rungs, and side detectors remain usable later.
In the earlier 16-byte measurements, 500 kHz measured about 1 dB
better at the one codec rate where both exist (Opus 16 kbit/s: −119.7 against
−118.6 dBm) but cannot carry 48 or 64 kbit/s. A ninth rung at SF12 / 500 kHz
with Codec2 700C (617 ms on air per 640 ms of audio, an estimated 3 to 5 dB
further) is a later option.

Things to respect when building the table:

- Keep it as data, with a rung **ID** that goes on the air separate from the
  rung's **position** in the ladder, so rungs can be added or reordered later
  without changing what an ID means.
- Rungs 4 to 7 are on air 93 to 97% of the time. On hardware, the
  transmit queue peaked at one packet on each rung in both the 10 s and
  60 s tests in section 9.4.
- The 96 kbit/s mode does not fit once the header is added. It stays as a fixed
  rate only.

### 4.2 An over: announce, then stream

The description below is for ADR v2. Section 9.8 records the v3 trial.

Idle receivers listen on the rendezvous setting, SF12 / 1000 kHz. An over is:

1. **Announce**: one 3-byte packet (the header of 4.3) on the rendezvous
   setting, 104 ms on air.
2. Transmitter and receiver both change to the rung named in it.
3. **Stream**: packets on that rung exactly as the firmware streams today, each
   starting with the same header.
4. The over ends with a packet whose header carries the end flag (4.3). The
   receiver returns to the rendezvous setting on that flag, or, if that packet
   is lost, when packets stop arriving (the existing inter-packet timeout).

Why this and not side detectors: the receiver needs no memory of earlier overs,
so a lost over cannot leave the stations on different settings; it works for
any number of listeners; and it depends on no chip feature that is still
untested. The cost is the announce time. On rungs 4 to 7 the transmitter has
to collect most of a packet (160 to 320 ms of audio) before it can start the
stream anyway, and the announce fits inside that wait. On rungs 0 to 3 the
announce and guard outlast the capture of the first frame, so the audio is
delayed by about 50 to 70 ms more than today.

Two details that are easy to get wrong:

- **Guard time after the announce.** The preamble of a stream packet lasts
  0.26 ms at SF5 and 1 ms at SF7. The receiver must be listening on the new SF
  before it starts, so the transmitter has to wait longer than the receiver's
  reconfiguration takes. Measure that time with the logic analyzer (announce
  RX_DONE on DIO8 to the end of the set-RX command) and set the guard from it.
  Start from 10 ms.
- **Transmit format and receive format are separate state.** A to B and B to A
  generally use different rungs. Today one set of globals (`ow`, `nsamp`,
  `_bytes_per_frame`, `frames_per_sec`, `lora_payload_length`, `sf_at_500KHz`,
  `selected_bitrate`, all set once in `main.c`) describes both.

### 4.3 Packet format

Three bytes at the start of every packet, announce and stream alike. It comes
first because the receive FIFO threshold interrupt hands over the start of a
packet while the rest is still on air, so the receiver knows what it is
decoding before the first frame.

| Byte | Layout |
|------|--------|
| 0 | Rung ID in bits 7–4, requested rung in bits 3–0. Value `0xf` means no request. |
| 1 | Announce in bit 7, end in bit 6, sequence number modulo 64 in bits 5–0. Announce has sequence zero. Stream sequencing starts at zero. On rung 0, even and odd sequence numbers identify the first and second halves of a frame. |
| 2 | CRC-8 over bytes 0 and 1, polynomial `0x07`, initial value `0xa2` for format version 2, processed MSB first without a final XOR. |
| Last (audio packets only) | CRC-8 over the audio payload, polynomial `0x07`, initial value `0x00`, processed MSB first without a final XOR. |

A packet whose header check fails contributes no audio (conceal with the
codec's loss concealment) but keeps the timing. A valid header naming a
different rung than the receiver is on ends the over.
The new header seed causes the receiver to reject version 1 ADR packets.

**The end flag always has a packet of its own.** The transmitter completes the
current packet and sends an end packet with any remaining whole frames. With
no frames left, the end packet carries just the header (104 ms on air at rung
7, 52 ms at rung 6, 26 ms at rung 5). The ADR simulation sweeps the PTT release
time and checks for the end flag. It also drops the end packet to check that
the receiver returns to rendezvous on timeout.

On packed rungs the receive FIFO threshold includes the header and one
frame, so the receiver can process early frames as bytes become available.
On rungs 0 to 2, the receiver drains the packet at RX_DONE, including the
payload check byte. The transmitter buffers each data packet before keying.

### 4.4 Choosing the rung

Receiver-driven, one over behind:

1. While receiving an over, a station records the chip's SNR for every packet,
   the announce included. The announce is received at SF12, so it gives a
   reading even when every stream packet of the over is lost on a fast rung;
   the station can then request the right rung instead of only one step
   slower. How far an SF12 reading can be trusted for the fast rungs is item 4
   of section 6.
2. It uses the 10th percentile of valid packet readings (9.3), calculated
   from a quarter-dB histogram. It picks the fastest rung whose required
   SNR plus margin is at or below that reading. Section 9.7 gives the
   active thresholds measured on the newer LR2021 shield.
3. It sends that as the requested rung in every packet of its own next over.
4. A station about to transmit uses the last requested rung it received, if it
   is fresh (within 30 s). Automatic ADR uses rungs 1 through 7 and
   answers a request for rung 0 with rung 1. Rung 0 is available by pinning.

Rules around that:

- The margin is 3 dB to stay on a rung or slow down and 4 dB to request a
  faster rung. A step up also needs a complete, loss-free over with payload.
- If more than a few percent of an over's packets were lost or failed the
  header or payload check, request at least one rung slower than the one used, whatever
  the SNR says.
- No fresh request, or no reply heard between two of this station's own overs:
  use the start rung. Default start rung is 7, so the first over of a
  conversation is Codec2 1600.
- The active rung 1 threshold is −4.75 dB before the margin. A step up
  to rung 1 needs at least −0.75 dB and a complete, loss-free over.
- Keep the policy a pure function of (SNR samples, loss counts, last request,
  ages) in its own file, so it is unit-tested on the host and tuned without
  touching the streaming code.

The Phase 3 cabled SNR table in section 5 established the first measured
thresholds. The original provisional thresholds were SF5 −2, SF6 −5,
SF7 −7.5, SF8 −10, SF9 −13,
SF10 −16, SF11 −19, SF12 −21.5 dB. They came from the earlier measurements
in section 3.3:

- the chip's own SNR reading at the 1 % point: SF7 −8.25, SF9 −13.1, SF11
  −19.4 dB. These were taken at 500 kHz; the SNR a spreading factor needs
  should not depend on bandwidth;
- the steps in level between SF5, SF6, SF7 and SF8 at 1000 kHz, hung on that
  SF7 reading: SF5 −2.9, SF6 −5.8, SF8 −11.2 dB.

The original SF10 and SF12 thresholds were interpolated and extrapolated.

Keep the table in one file that both the policy and the simulation's loss
model read, so that the measured values replace both at once. The simulation
then shows how the policy behaves around the thresholds: stepping, holding,
recovering. It cannot show that the thresholds are right; that is phase 3 and
the bench of phase 4.

### 4.5 Audio and codecs

The design notes and initial resource figures below predate Phase 1.
See its implementation and timing results in section 5 and the later
bandwidth decisions in section 9.1.

- **Audio hardware fixed at 48 kHz.** Today the sample rate and the DMA block
  size follow the Opus mode chosen at boot (`main()` passes them to
  `audio_start()`). Use a
  fixed 20 ms block and make every codec frame a whole number of blocks
  (Opus 40 and 60 ms, Codec2 20 and 40 ms).
- **Opus:** one encoder and one decoder at 48 kHz for all rungs, switched with
  `OPUS_SET_BITRATE`, `OPUS_SET_MAX_BANDWIDTH` and the frame size passed to
  `opus_encode`. `opus_wrapper` creates a codec per mode at that mode's sample
  rate; extend it or bypass it. The bitstream does not depend on the encoder's
  input rate, so the fixed rates stay compatible with the FreeRTOS firmware.
  Reset the encoder at the start of each transmitted over and the decoder at
  the start of each received one (`OPUS_RESET_STATE`), then set bitrate and
  bandwidth. The first version changes rung only between overs, so no stream
  ever switches mode part-way and the gap in 3.1 does not matter yet. The
  firmware does no reset today.
- **Codec2** works at 8 kHz: decimate by 6 before encoding, interpolate by 6
  after decoding. Build only the modes in the ladder (`CODEC2_MODE_*_EN` in
  `codec2.h`).
  - *Sample rate conversion* is in Codec2 already: `fdmdv_48_to_8_short()` and
    `fdmdv_8_to_48_short()` in `codec2/src/fdmdv.c`, with the filter table
    `fdmdv_os_filter48` in `os.h`. The input buffer must hold history in front
    of the pointer passed in: 48 samples at 48 kHz for the first, 8 samples at
    8 kHz for the second. The functions refill that history themselves at the
    end of each call, so the buffer is written to. `fdmdv.c` also holds a
    modem that is not wanted: let the linker drop it, or copy the two
    functions and the table.
  - *Codebooks* are C files that Codec2's build generates from text files with
    a native tool, `generate_codebook` (the command lines are in
    `codec2/src/CMakeLists.txt`; `gencodebooks.cmake` at the top of the
    repository did it for the old build). Generate them once on the PC and
    commit the output with the commands used. That is simpler than building a
    native tool inside the Zephyr build.
- Put codecs behind one small interface (frame duration, frame bytes, encode,
  decode, conceal) so `stream.c` handles a rung, not a codec.

Budgets to watch: the libc heap is 64 KB and already holds both Opus states;
internal RAM has about 66 KiB free after Phase 0 and the SDRAM is almost empty.
The encoder thread stack is 40 KiB.

### 4.6 Frames from bad packets

With no LoRa CRC, a packet received below its rung's required SNR decodes to
noise. The receiver cannot simply judge a packet by its SNR:

- frames are decoded and played while the packet is still arriving
  (`rx_decode_limit()` and `stream_rx_decode()` in `stream.c`);
- the chip's SNR for a packet exists only at RX_DONE (`LR20xx_service()` in
  `radio/lr20xx.c`).

**Format version 2 (decision 9 in section 7):** the last frame waits for
RX_DONE and uses the payload check. Rungs 1 and 2 carry one frame per
packet, and rung 0 requires both half-packet checks for a complete frame.
Missing packets and failed headers also cause concealment (4.3).

On packed rungs 3 to 7, early frames use the previous packet's SNR, or the
announce's SNR for the first packet. The gate threshold is 1.25 dB below
the measured SNR threshold for rung selection. The selection policy
applies its 3 dB margin and counts payload check failures as packet loss.

On rungs 3 to 7 this lets through the first packet of a sudden fade, all but
its last frame: 40 ms of audio on rung 3, 120 ms on rungs 4 and 5, 220 ms on
rung 6 and 280 ms on rung 7. Phase 3 measures how often: in test mode the
content of every frame is known, so count the wrong frames that were played
and the good frames that were concealed, near each rung's cliff.

The two alternatives below were not chosen. They are kept as fall-backs and
are not to be built unless the phase 3 count shows the gate lets too much
through.

The first fall-back is a CRC-8 after each group of frames on the rungs that
need it. `ladder` rebuilt with more overhead per packet
(`./build.sh -DHDR=4` and up) shows the cost: one more byte per packet changes
no rung; two more turn rung 4 from Opus 12 to 8 kbit/s and stretch rung 7 to
9 frames (350 ms) per packet; four more also stretch rungs 5 and 6 to 5 and
13 frames. The format version in the header check (4.3) keeps the two formats
apart.

The second is holding each packet until it is complete, which would let the
packet's own SNR, or a CRC, cover every frame. It adds most of a packet of
delay: about 110 ms on rungs 4 and 5, 210 ms on rung 6 and 270 ms on rung 7.

## 5. Phases

Each phase ends with the fixed-rate regression still passing:
`cd zephyr_app/tests/host_sim && ./build.sh && ./matrix.sh 3 T all_` reports
PASS for all nine rates.

**Phase 0: prove the base on hardware.** Not ADR, but everything else rests on
it. Console is the ST-Link virtual COM port at 115200; keys are listed by any
unknown key. Check: boot banner, rate selection from console and touch screen,
radio initialisation (the firmware loops printing "radio reset" if the LR2021
does not answer), audio in both directions, `K` (stack usage of every thread),
the encode time printed at each unkey. Then two stations: `T` on both for
numbered test frames, key one with `t` / `r`, and read counts and last packet
metrics with `?`. `S` toggles the speaker sine tone. Run `test_radio_link.sh`
in both directions (swap `TX_DEV` and `RX_DEV` using the ST-Link by-id paths).
It covers all nine rates and captures the console, radio setting and stack
usage from both boards. For the terminated radiated bench, build with
`CONFIG_APP_TX_DBM=22`. Restore the default −5 dBm or lower before any RF
cable is connected. Get the owner's approval before changing RF connections.
Record the packet metrics per rate in both directions. Treat a failed run
as a firmware candidate only when the observed SNR is well above the
provisional limit in 4.4 for the actual SF.

The owner selects a rate from the touch screen after reset and listens to
speech in both directions in normal mode. For the FIFO check, the owner
connects the logic analyzer to SCK, MOSI, MISO, NSS, BUSY and DIO8 and captures
a numbered test over. Compare the FIFO threshold interrupts with
`tests/host_sim/sim_radio.c` and correct the simulation where it differs.
*Exit:* all nine fixed rates pass between two stations with no dropped or
duplicated frames, audio is intelligible, no stack above 80 %.

**Phase 0 bench status, 2026-12-04.** Both boards booted, initialized the
LR2021 and accepted all nine console rate selections. The sanitized host
matrix passed all nine rates. The numbered radio test passed all rates A → B
and five rates B → A (measurements in 3.4). The reverse link is too weak to
meet the nine-rate exit criterion on this setup.

The 64K encoder on board A used 26,272 of 32,768 bytes (80.18 %).
The encoder stack was increased to 40 KiB. The 64K recheck used 25,592 of
40,960 bytes (62.48 %) on each board. Every other stack in the ten-second
sweep was under 80 %. Max encode times across the sweep were 13–30 ms at
unkey, with 36 ms observed in a 64K stack recheck. Some frame cycles exceeded
their duration even when frame counts matched. In the console output,
`overflow` in the test summary counts bytes from the next packet carried
forward in the receive buffer.

**Owner listening check, 2026-12-05.** Both touchscreens accepted rate
selection. With antennas fitted on both boards at 16K, speech from A was
clear on B. From B, A played a squelch
tail but no intelligible speech. The owner reproduced the same result on
a second B → A over. The console read after the first test showed
`rssi_signal_pkt` −42 dBm and SNR +15.75 dB on A, and −35 dBm and
+14.75 dB on B. These are the last completed packets. The values were
not captured during the specific failed over. Transmit power for the
listening check was not independently verified.

After flashing the labeled −5 dBm images, the owner heard clear speech on
A during a 16K B → A repeat with the antennas fitted. Both consoles were
captured for the same over. A logged the receive stream start, completed
packets and a normal end-of-stream timeout. Its last packet read
`rssi_pkt` −41 dBm, `rssi_signal_pkt` −39 dBm and SNR +15.00 dB. The
16K speech check has now passed in both directions. The cause of the
earlier reverse audio failure was not established.

**FIFO analyzer check, 2026-12-05.** Captured both LR2021 SPI buses, BUSY,
and DIO8 at 125 MS/s on the U3Pro16. Both boards used antennas at the
default −5 dBm, with a numbered 6K over in each direction (SF9 / 500 kHz).
The hardware asserted DIO8 for TX FIFO low before TX_DONE. In one
240-byte packet the receiver serviced seven RX FIFO high interrupts,
reading 31–32 bytes at a time, then read the last 19 bytes at RX_DONE. This
matches the threshold ordering used by the simulator for a drained FIFO.
The capture does not distinguish edge- and level-triggered behavior while
a FIFO stays past its threshold.

The first capture found a TX-to-RX turnaround fault at +14 dB packet SNR.
After A transmitted a 90-byte tail, the trace showed `SetRx` with the
90-byte setting still in effect. A missed all four 240-byte packets that B
sent and received only B's 90-byte tail (3 of 35 frames). The driver now sets
the maximum length to 255 before entering explicit-header RX. The second
capture confirmed the write between TX_DONE and `SetRx`. A then received
34 of 34 frames and B received 35 of 35, with zero drops, duplicates,
corruption or gaps. The simulator now applies the receive length limit.
With that limit modeled, the pre-fix host matrix reproduced the failure.
The fixed host matrix passed every rate. The captured failure explains how
an over can produce only a squelch tail after a role change. The earlier
speech failures had no synchronized trace.

**Post-fix antenna sweep.** With both probes attached and power at −5 dBm,
each rate ran a three-second numbered over A → B, followed by B → A
without resetting between the two. RSSI columns list `rssi_pkt` and
`rssi_signal_pkt` in dBm, then SNR in dB, for the last completed packet.

| Rate | A → B queued / RX | A → B RSSI / signal / SNR | B → A queued / RX | B → A RSSI / signal / SNR | Result |
|---|---|---|---|---|---|
| 6K | 75 / 75 | -36.00 / -34.00 / 14.00 | 75 / 75 | -36.00 / -34.00 / 14.00 | Pass |
| 8K | 75 / 75 | -35.00 / -33.00 / 16.50 | 75 / 75 | -36.00 / -34.00 / 16.00 | Pass |
| 12K | 74 / 74 | -35.00 / -34.00 / 15.50 | 75 / 75 | -36.00 / -34.00 / 15.25 | Pass |
| 16K | 75 / 75 | -36.00 / -34.00 / 15.00 | 75 / 75 | -36.00 / -34.00 / 15.00 | Pass |
| 24K | 74 / 74 | -36.00 / -34.00 / 13.50 | 74 / 74 | -36.00 / -34.00 / 13.25 | Pass |
| 32K | 74 / 74 | -35.00 / -34.00 / 10.75 | 74 / 74 | -36.00 / -34.00 / 10.75 | Pass |
| 48K | 74 / 74 | -35.00 / -34.00 / 11.75 | 74 / 74 | -35.00 / -34.00 / 11.50 | Pass |
| 64K | 49 / 31 | -35.00 / -34.00 / 11.25 | 50 / 35 | -36.00 / -34.00 / 10.50 | Fail |
| 96K | 50 / 3 | -35.00 / -34.00 / 10.00 | 49 / 49 | -36.00 / -34.00 / 10.50 | Fail |

The seven lower rates had zero drops, duplicates, corruption and gaps.
The highest stack usage was 66.68 % (A's 48K encoder). The 64K run had one
reported corrupt frame in each direction. At 96K, B reported one corrupt
frame. The last-packet SNR for each failing run was at least +10 dB.

In a separate 96K A → B capture, A transmitted 147 packets, B completed
146 receptions. Packet 26 was missing. All 146 received payloads matched
their corresponding TX payloads byte for byte on SPI. The receiver grouped
the subsequent packets at the wrong frame boundaries. The missing packet
did not produce RX_DONE. A later interrupt reported a LoRa header error.
The capture does not establish why the fragment was missed. An experimental
extra 1 ms between fragments did not prevent the 96K failure and was removed.

**Ten-second 64K and 96K serial rerun.** The analyzer stayed connected and
the antenna setup and −5 dBm setting were unchanged. At 64K, A → B counted
44 of 166 frames and B → A counted 61 of 167, both at +11.00 dB last-packet
SNR. Both receivers reported corruption starting at byte 96 of frame 5.
At 96K, A → B counted 161 of 166 with sequence and corruption errors
(+11.75 dB), while B → A received all 166 without errors (+11.50 dB).
Counts include some misaligned frames. The sequence-derived drop counts
cannot estimate RF packet loss once the receiver has lost alignment.

A separate 64K capture showed the receiver report RX_DONE with 240 bytes
ready, read only 96 bytes, then clear the hardware FIFO. The software RX
buffer had reached its 1536-byte capacity. In multi-packet mode, the old
decoder retained decoded bytes until an entire playback-paced decode pass
returned. It now compacts the RX buffer after each decoded frame, before
waiting for playback, so the radio thread can reuse the consumed space.

After this change, the same ten-second serial test delivered 166/166 A → B
and 167/167 B → A at both 64K and 96K. All four runs reported zero sequence
drops, duplicates, corrupt frames and gaps. The RX buffer high-water marks
were 480 bytes at 64K and 720 bytes at 96K on both boards. The simulator
again passed all nine rates. Loss of an entire fragment can still upset
frame alignment in these fixed-rate modes.

**Phase 0 exit on the antenna setup.** The final three-second sweep at
−5 dBm with the analyzer attached passed all nine rates in both directions,
with zero drops, duplicates, corruption and gaps. Across the final sweep
and the ten-second repeats, the highest observed stack usage was 64.14 %
(A's 64K encoder). The earlier 16K listening and touch checks passed and
the FIFO comparison is recorded above. The original terminated-port
measurements remain in 3.4. Phase 1 awaits the owner's go-ahead.

| Rate | A → B queued / RX | A → B RSSI / signal / SNR | B → A queued / RX | B → A RSSI / signal / SNR | Result |
|---|---|---|---|---|---|
| 6K | 75 / 75 | -35.00 / -33.00 / 13.75 | 74 / 74 | -36.00 / -33.00 / 13.75 | Pass |
| 8K | 75 / 75 | -35.00 / -34.00 / 16.50 | 74 / 74 | -36.00 / -34.00 / 16.00 | Pass |
| 12K | 75 / 75 | -35.00 / -33.00 / 15.00 | 74 / 74 | -36.00 / -34.00 / 15.25 | Pass |
| 16K | 74 / 74 | -36.00 / -33.00 / 15.25 | 74 / 74 | -36.00 / -34.00 / 15.00 | Pass |
| 24K | 74 / 74 | -35.00 / -34.00 / 13.50 | 75 / 75 | -36.00 / -34.00 / 13.00 | Pass |
| 32K | 74 / 74 | -35.00 / -34.00 / 10.75 | 74 / 74 | -35.00 / -34.00 / 10.75 | Pass |
| 48K | 74 / 74 | -35.00 / -34.00 / 11.50 | 74 / 74 | -35.00 / -34.00 / 11.25 | Pass |
| 64K | 50 / 50 | -35.00 / -34.00 / 10.50 | 49 / 49 | -36.00 / -34.00 / 11.00 | Pass |
| 96K | 50 / 50 | -36.00 / -34.00 / 10.00 | 50 / 50 | -36.00 / -34.00 / 10.00 | Pass |

**Phase 1: 48 kHz audio and switchable codecs, radio untouched.** Section 4.5.
Add a loopback command that runs microphone to encoder to decoder to speaker
and steps through every ladder codec, printing encode and decode time.
*Exit:* every ladder codec runs in real time using at most 60 % of its frame
duration at worst; switching codec between frames is clean by ear; the nine
fixed rates still pass phase 0's two-station test.

**Phase 1 implementation and timing.** The hardware runs at 48 kHz with
20 ms stereo DMA blocks. Fixed-rate Opus uses the same frame sizes and
maximum encoded bandwidths as before, with a single 48 kHz encoder and
decoder. In local loopback, `L` starts or stops the test and `n` changes
profile at a frame boundary. Codec2 runs at 8 kHz using the submodule's
sample-rate converters. The existing Opus speed option is now on by
default. In the initial room-audio sweep, Opus complexity was 2 at 64K,
3 at 12K/16K/24K, and 5 at 6K/48K. Codec2 uses the submodule's STM32
single-precision compiler flags.

Board A ran each profile for about 2.4 seconds with room audio. It reported
zero capture overruns, playback starvation and discarded frames. Maxima
include sample-rate conversion for Codec2. The percent column uses the
maximum combined time measured for a single frame. It is not the sum of
the independent encode and decode maxima.

| Profile | Frame (ms) | Frames | Max encode (ms) | Max decode (ms) | Max combined (ms) | Frame budget used |
|---|---:|---:|---:|---:|---:|---:|
| Opus 64K | 60 | 41 | 17.22 | 5.26 | 22.32 | 37.2% |
| Opus 48K | 40 | 59 | 14.91 | 3.27 | 18.11 | 45.3% |
| Opus 24K | 40 | 60 | 17.55 | 1.46 | 18.72 | 46.8% |
| Opus 16K | 40 | 60 | 17.09 | 1.14 | 18.16 | 45.4% |
| Opus 12K | 40 | 61 | 17.98 | 1.09 | 19.06 | 47.6% |
| Opus 6K | 40 | 60 | 12.41 | 0.75 | 13.15 | 32.9% |
| Codec2 3200 | 20 | 120 | 3.32 | 3.16 | 6.47 | 32.4% |
| Codec2 1600 | 40 | 59 | 6.53 | 6.48 | 12.96 | 32.4% |

The main stack high-water mark during loopback was 29,312 / 40,960 bytes
(71.56 %). Host checks passed at all nine fixed rates. A host compatibility
check exchanged fixed-size Opus frames between the prior native PCM rates
and the new 48 kHz path in both directions.

The numbered antenna regression at −5 dBm passed all rates through 64K
in both directions. At 96K the initial A → B over passed and B → A lost a
240-byte fragment at a last-packet SNR of +10.75 dB. A counted 39 of 49
frames once the stream lost alignment and read 35,040 of 35,280 queued
bytes. This matches the fixed-rate fragment-loss symptom captured in
Phase 0. A ten-second 96K repeat passed both ways at 166/166 frames with
no errors. The radio path and framing were unchanged in Phase 1.

**Phase 1 listening and exit.** The owner heard their speech on Board A
through the codec sweep, including the transition to Codec2, and reported
no clicks or gaps. The initial speech sweep exceeded the 48K budget
(29.14 ms combined) and logged two capture overruns at 64K. The two
loopback profiles were retuned to Opus complexity 3 at 48K and 1 at 64K.
The repeat used those profiles with the owner at the bench. The table
combines the two tuned retests with the other six profiles from the speech
sweep. All reported zero capture overruns, playback starvation and
discarded frames. The largest measured total was 58.5 % of the frame
duration. The fixed-rate tests are recorded above.

| Profile | Frames | Max encode (ms) | Max decode (ms) | Max combined (ms) | Frame budget used |
|---|---:|---:|---:|---:|---:|
| Opus 64K | 234 | 17.23 | 5.19 | 22.28 | 37.1% |
| Opus 48K | 349 | 20.20 | 3.36 | 23.42 | 58.5% |
| Opus 24K | 175 | 20.25 | 1.46 | 21.41 | 53.5% |
| Opus 16K | 176 | 19.06 | 1.15 | 20.18 | 50.4% |
| Opus 12K | 175 | 18.38 | 1.11 | 19.46 | 48.6% |
| Opus 6K | 175 | 15.54 | 0.81 | 16.32 | 40.8% |
| Codec2 3200 | 349 | 3.36 | 3.42 | 6.77 | 33.9% |
| Codec2 1600 | 175 | 6.55 | 6.87 | 13.40 | 33.5% |

Phase 1 met its measured timing, listening and fixed-rate test criteria
with the intermittent 96K fragment-loss behavior noted above.

**Phase 2: rung per over, chosen by hand.** Sections 4.1 to 4.3: rung table,
header, announce, end packet, separate transmit and receive formats, per-rung
radio and FIFO configuration. Decision 8 of section 7 is made (SNR gate, 4.6):
the packet carries no check bytes beyond the header's, and the receive path
keeps decoding frames as they arrive. This phase builds step 1 of 4.6
(conceal on a failed header check or a missing packet); the SNR part is
phase 3. The transmitter's rung is set from the console; the receiver follows
the announce. In the simulation, packets must carry their
modulation and reach only a receiver that was on the same setting from the
start of the preamble, and reconfiguration must take time.
*Exit:* in simulation and between two stations, an idle receiver receives an
over on any rung without being told; the rung changes from one over to the
next; a lost announce costs that over only.

**Phase 2 bench results, 2026-12-05.** With antennas on both boards at −5 dBm,
the two stations exchanged 16 numbered-frame overs on all eight rungs
without resetting. A sent 282 frames and B sent 284. Each receiver counted
all frames sent by the other board, eight announces and eight end flags,
with zero timeouts, concealments, bad frames, bad headers, FIFO overflows
or microphone overruns. In a separate run, B joined after A's rung 0
announcement and received zero frames from that over. B then received
all 32 frames and the end flag from A's next over on rung 2 without a reset.

On the rung 0 capture, B took 1.06 ms from announce RX_DONE on DIO8 to
BUSY falling after SetRx. A issued the first data SetTx 22.32 ms after its
announce TX_DONE on DIO8, with B ready 19.22 ms before that command. Keep
the configured guard at 10 ms. The [decoded 125 MS/s guard trace](docs/adr_phase2_guard.txt)
includes the IRQ, SPI and BUSY events for these intervals.

The host ADR matrix passed 18 scenarios, including the eight rung exchanges,
lost announce and end packets, missing data, bad headers, and PTT release
timing on split-frame and packed-frame rungs. The host fixed-rate matrix
passed all nine rates. On the boards, fixed 16K passed 75 frames in each
direction. The host voice run exercised Opus 64K and both Codec2 profiles.
The FSK build completed.

**Phase 3: measure, report, do not act.** Record SNR and `rssi_signal_pkt` per
packet, carry the requested rung in the header, show both ends' view on the
console and screen. Add a receive-only test mode that counts packets by
content on a chosen rung and prints SNR statistics, then do section 6. Gate
frames by SNR (step 2 of 4.6) and take its count of wrong frames played and good
frames concealed.

Also prepare the two-board bench of phase 4 (section 3.4). Add a bench
transmit-power setting: a console command, and a Kconfig value for the setting
at boot, that select a row of the table in 3.4 by writing the PA configuration
and then the power value. Then, with test packets and the receive-only mode:

1. *Level of each row:* join the boards through a known pad of about 20 dB
   and read `rssi_signal_pkt_in_dbm` at the other station for each row.
2. *Radiated loss:* at one transmit setting, read the level through a known
   pad, then with the cable removed and both RF ports terminated in 50 Ω. The
   radiated loss is the pad plus the difference. Use full power and a pad of
   about 60 dB, so that the second reading is well above the noise. Both
   directions.
3. *Leak check:* ports terminated, transmitter on the chosen row, the other
   station on rung 7 must receive nothing. Both directions.

*Exit:* required-SNR table measured for all eight rungs on this hardware; a
transmit row and a range of attenuation fixed for phase 4, with the cable loss
at least 20 dB under the measured radiated loss and the leak check passed.

**Phase 3 implementation and initial antenna check.** Each RX_DONE queues its
SNR and signal RSSI with the packet length. The gate uses the packet's reading
for its final frame and the previous reading for earlier frames, starting
with the announce. Both halves of a split frame must pass. This first
test used the measured thresholds directly for the gate. The advertised
request uses the over's minimum SNR with 3 dB margin and requests at least
one rung slower if losses exceed 3% or the announce was the only valid
packet. The TX rung remains the operator's selection.

With antennas and default −5 dBm on both boards, the numbered packet test
scored 200 of 200 packets in each direction at rung 0, with zero bad packets,
duplicates or FIFO overflows. The simulator exercised the gate with a fade
on rungs 0 and 3. A correctly gated split frame on rung 0 produced no
corrupt frames passed or intact frames concealed. On rung 3 one corrupt
early frame passed and two intact frames were concealed. These checks use
strong reception on the boards and a synthetic fade on the host.

The bench owner requires default
−5 dBm or lower when an RF cable is connected. Establish the pad reference at
the allowed power and record the terminated level only if it is above the
noise floor. Use the SF12 / 125 kHz test profile in the reference measurement
if the wider profile prevents a usable reading at default power. Use the
same modulation and transmit settings for its conducted and terminated cells.

**Cabled PA-row readings, 2026-12-05.** Both boards were joined through a
20 dB fixed pad and the Vaunix LDA-802EH calibrated at 917.6 MHz. Each
direction and row ran 200 rung 0 measurement packets without packet errors,
duplicates or overflows. These are the receiving chips' median signal RSSI
readings with the LDA set to 0 dB. They include cable, pad and LDA insertion
loss and the receiver's RSSI offset.

| PA row | A → B signal RSSI (dBm) | B → A signal RSSI (dBm) |
|-------:|-----------------------:|-----------------------:|
| 0 | −30 | −32 |
| 1 | −43 | −43 |
| 3 | −52 | −53 |
| 5 | −59 | −59 |
| 6 | −61 | −61 |
| 7 | −63 | −64 |
| 8 | −101 | −101 |

At LDA 60 dB, the default row gave −89 dBm A → B and −90 dBm B → A with
all 200 packets received in each direction. These are conducted reference
readings through nominal 80 dB of attenuation. Row 8 uses a −9 dBm power
field with the low-power PA configuration and reached the same received
level in both directions. The measured sensitivity sweep uses that row.
Row 9 uses a +22 dBm power field and remains unverified.

**Cabled sensitivity and SNR thresholds, 2026-12-05.** A transmitted and B
scored unique numbered packets on each rung with the full ADR packet length
and PA row 8. Each full cell used 200 packets at 917.6 MHz. PER includes
missing packets and received packets with wrong content. SNR is the median
chip reading for correctly scored packets. Each observed cell below shows
LDA attenuation in dB / observed PER in percent / median SNR in dB.
The fixed 20 dB pad is additional to the LDA setting.

| Rung | Highest attenuation with zero errors | Cell nearest 1% | Cell below 10% | Cell above 10% | 1% threshold used (dB) | 10% fit (dB) |
|-----:|----------------------------------------:|----------------:|---------------:|---------------:|-----------------------:|-------------:|
| 0 | 8.0 / 0 / −1.5 | 8.5 / 1 / −1.75 | 9.5 / 7 / −2.5 | 10.0 / 32.5 / −2.75 | −1.75 | −2.53 |
| 1 | 11.0 / 0 / −4 | 11.5 / 0.5 / −4 | 12.5 / 6.5 / −5 | 13.0 / 21.5 / −5.5 | −4 | −5.12 |
| 2 | 13.5 / 0 / −6.5 | 14.0 / 1 / −6.75 | 15.5 / 5 / −7.75 | 16.0 / 23.5 / −8.5 | −7 | −7.95 |
| 3 | 17.5 / 0 / −10 | 18.0 / 1 / −10.25 | 18.5 / 8 / −10.75 | 19.0 / 29 / −11.25 | −10.25 | −10.80 |
| 4 | 20.0 / 0 / −12.75 | 20.2 / 0.5 / −13 | 20.5 / 2.5 / −13.25 | 21.0 / 14.5 / −13.75 | −13 | −13.56 |
| 5 | 23.0 / 0 / −15.5 | 23.5 / 1.5 / −16 | 24.0 / 7.5 / −16.5 | 24.5 / 36 / −17.25 | −15.75 | −16.57 |
| 6 | 25.5 / 0 / −18.5 | 26.5 / 1 / −19.25 | 26.5 / 1 / −19.25 | 27.0 / 15 / −19.75 | −19.25 | −19.57 |
| 7 | 28.0 / 0 / −20.75 | 29.0 / 1.5 / −21.5 | 29.0 / 1.5 / −21.5 | 29.5 / 10.5 / −22.25 | −21.25 | −22.21 |

The fit averages adjacent levels where observed PER drops as attenuation
increases, then interpolates between the two curve points around the
target. The firmware rounds the 1% fit toward stronger SNR to the nearest
quarter dB. The 10% fit indicates where the measured cells bracket that
error rate. The decimal places describe the interpolation. The [bench
CSV](docs/adr_phase3_cabled_per.csv) has the individual cells and scouting
bursts. Use PA row 8 and 0–32 dB on the LDA plus the fixed 20 dB pad for
the Phase 4 cabled bench.

**Paired-SF readings.** At LDA 8 and 9.5 dB with A on row 8, SF5 gave
median SNRs of −1.50 and −2.50 dB in its full cells. SF12 gave −2.25 and
−3.50 dB at those same settings and received all 37 packets in each of
its shorter comparison runs. SF12 read 0.75 to 1 dB lower in this range
around the SF5 cliff.

For the radiated-loss reference, the same cabled setup at nominal 80 dB
was measured again with SF12 / 125 kHz, 16-byte packets, and both radios
at default −5 dBm. The median signal RSSI was −90 dBm in both directions.
Each receiver scored all 13 transmitted packets.

With the cable removed and a 50 Ω terminator fitted directly to each
shield, the same profile and transmit power produced a median signal
RSSI of −128 dBm in both directions. A → B measured −11.25 dB median SNR
and B → A measured −10.75 dB. Each receiver scored all 13 transmitted
packets. The estimated radiated loss was 118 dB in both directions, based
on the nominal 80 dB conducted reference plus the measured 38 dB signal
difference. The cable range of 20–52 dB is 66 dB below that loss at maximum
attenuation. With the ports still terminated, each board sent 200 packets
on row 8 at rung 7. Neither receiver reported a completed packet. Both
boards were returned to default −5 dBm after the check.

**Audio gate at the cabled cliff.** One five-second numbered-frame over on
each rung used the full measurement cell nearest 10% PER. The measured
1% thresholds were active. No corrupt frames passed the gate in these
steady-level overs. Of the 1,083 frames sent, 24 passed the gate, 983
arrived intact and were gated, and 76 had corrupt or missing content.
The receiver saw the announce and end packet on all eight overs.

| Rung | LDA (dB) | Frames sent | Frames passed | Wrong frames passed | Intact frames gated |
|-----:|---------:|------------:|--------------:|-------------------:|-------------------:|
| 0 | 9.5 | 83 | 0 | 0 | 50 |
| 1 | 12.5 | 125 | 0 | 0 | 108 |
| 2 | 15.5 | 125 | 0 | 0 | 120 |
| 3 | 18.5 | 125 | 10 | 0 | 112 |
| 4 | 21 | 125 | 1 | 0 | 123 |
| 5 | 24 | 125 | 1 | 0 | 117 |
| 6 | 27 | 250 | 12 | 0 | 230 |
| 7 | 29.5 | 125 | 0 | 0 | 123 |

**SMBV tie points.** The SMBV100A replayed 200 identical 16-byte LoRa
packets per cell into Board B. The input estimates assume a 20 dB fixed
pad.
The measurements used 917.6 MHz and corrected the generator's RMS level
by 4.36 dB for SF8 / 1000 kHz and 4.07 dB for SF7 / 500 kHz to estimate
the level during each burst. Estimated input levels include the nominal
pad value. Cable loss and pad error remain part of the absolute uncertainty.
Both profiles first scored 200 of 200 packets at an estimated −90 dBm.

| Profile | Last zero-error cell | Cells bracketing 1% PER | 1% input estimate | Earlier 1% at 915 MHz |
|---------|----------------------|-------------------------|------------------:|----------------------:|
| SF8 / 1000 kHz | −119.0 dBm, 200/200 | −119.5 dBm, 199/200 and −120.0 dBm, 195/200 | −119.63 dBm | −118.6 dBm |
| SF7 / 500 kHz | −119.5 dBm, 200/200 | −119.5 dBm, 200/200 and −120.0 dBm, 196/200 | −119.75 dBm | −119.7 dBm |

SF8 observed 25% PER at −120.5 dBm. SF7 observed 13.5% at the same
estimated level. The 1% tie points are about 1.0 dB and 0.1 dB below the
earlier measurements, respectively. The eight-rung thresholds use the
full-length, two-board cabled measurements above.

**Board A cross-check.** The same SMBV files and 200-packet cells gave the
following Board A tie points, with the same 20 dB pad assumption. The 1%
estimates interpolate between the two observed cells shown.

| Profile | Board A cells bracketing 1% PER | Board A 1% input estimate | Board B 1% input estimate |
|---------|---------------------------------|--------------------------:|--------------------------:|
| SF8 / 1000 kHz | −119.0 dBm, 200/200 and −119.5 dBm, 194/200 | −119.17 dBm | −119.63 dBm |
| SF7 / 500 kHz | −119.0 dBm, 200/200 and −119.5 dBm, 197/200 | −119.33 dBm | −119.75 dBm |

With the same pad correction for both sweeps, Board A's tie points are
about 0.4–0.5 dB higher.
Both boards scored 200 of 200 at the −90 dBm reference. Board A observed
9.5% and 35.5% PER on SF8 at −120.0 and −120.5 dBm, and 6% and 15% on SF7
at the same levels. A separate SF8 cell at −121.5 dBm had one FIFO
overflow and was discarded.

The pad used for either SMBV sweep could not be confirmed afterward.
The absolute input estimates remain conditional on the nominal 20 dB
correction. If a sweep used a 30 dB pad, subtract 10 dB from each of its
published input estimates. The A/B difference applies if both sweeps
used the same pad value. Packet counts and PER are independent of the pad
correction. The ADR thresholds come from full-length two-board sweeps
and use the receiving chip's reported SNR.

Phase 3 is complete. The SNR table covers every rung. The bench uses PA
row 8 and a nominal 20–52 dB path, with 66 dB of separation from the
measured radiated loss at maximum attenuation. The terminated leak check
passed in both directions.

**Phase 4: close the loop.** Section 4.4, with a console command to pin the
rung. Simulation: scripted SNR per direction and a loss curve per SF taken
from the policy's own table (4.4); scenarios
static strong, static weak, slow ramp down and up, sudden 15 dB drop,
asymmetric link, lost announce, lost reply, both stations keying at once.
Bench: two stations joined by a cable, a fixed pad and a step attenuator, both
on the low transmit-power row fixed in phase 3, without shielding. Set that
row at boot, so that a station that resets does not transmit at the default
power into a low-loss cable. Rows 8 and 9 were about 3 dB apart on the board
measured, so one station on each gives an asymmetric link of about one rung.
*Exit:* the four points of section 1.

**Phase 4 implementation and bench checks.** `A` enters adaptive ADR
from fixed mode. Digits pin the transmitted rung. `U` returns to automatic
selection. The receiver requests the fastest rung with 3 dB of margin
against the over's minimum SNR. A faster request requires a complete
over with data and zero lost packets. Loss above 3% or an announce with
no following data before timeout requires a slower rung. A received
request can select the next transmit rung for 30 s and must come from
an over heard since the station last transmitted. Otherwise the next
over starts on rung 7. Without a recent over to assess, that fallback
over carries no request to the peer. The wire format stays as defined
in section 4.3.

With the 20 dB pad and both boards booting on PA row 8 at 917.6 MHz, the
continuous sweep used 0–26 dB on the LDA and exchanged 56 numbered
overs. All 1,376 transmitted frames were received. Both boards stepped
from rung 0 through every rung to Codec2 1600 and returned through
every rung to rung 0. The earlier sweep deliberately tested weaker
levels too. At LDA 27 dB it received 31 of 31 frames A → B and 25 of
32 B → A. At 28 dB the SNR gate passed zero of 31 A → B and 8 of 32
B → A. The verified continuous range uses 20–46 dB nominal cabled
loss. The weaker settings are available for fade tests.

After an intentional fade at LDA 60 dB and after overlapping key-ups,
the first isolated over in each direction on the restored link started
at rung 7 and received every frame. The fallback transmitted no stale
request. Later overs returned to rung 0. The simulation
also passed strong, weak, asymmetric, ramp, 15 dB drop, missing
announce, missing reply, lost end, early announce after a lost end,
and collision cases. The separate policy tests cover pinning, request
expiry, the margin, and the packet loss cutoff.

For the live speech check, Board B played all 167, 250 and 167 decoded
frames from three A → B clips, on Opus 64K, Codec2 1600, and Opus 64K,
respectively. The listener reported intelligible speech with no clicks
or gaps in all three. In future listening checks, collect the listener's
report after each clip before moving to the next. The
[bench CSV](docs/adr_phase4_bench.csv) records the individual overs.

With ADR disabled, all nine rates passed the host fixed-rate matrix
with `SIM_MATRIX_JOBS=2`, which avoids the host timing warnings seen
when running all nine pairs at once.
On the cabled boards, fixed 16K received all 31 A → B and 30 B → A
frames. A direct test with FreeRTOS on Board B exchanged valid frames
at all nine rates with zero reported drops, corrupt frames, or gaps.
At 16K, 24K, 32K, and 48K the FreeRTOS transmission ended with three,
two, one, and one repeated frames respectively. The same repeats were
reproduced with the Phase 3 Zephyr image in the receiver. The on-air
format and the legacy unkey behavior remain compatible with that
baseline.

Phase 4 is complete. The two boards park in fixed 16K on boot PA row 8.
The LDA was restored to 60 dB with the 20 dB pad in place.

**Audio gate and fixed-level follow-up.** With the gate 1.25 dB below
the measured rung threshold, six pinned rung 7 overs at LDA 28 dB
played 182 of 189 frames and concealed seven intact frames. No corrupt
frames played. The original gate played 8 of 63 frames across two overs
at the same attenuation setting. Short pinned A → B runs closer to
the cliff on rungs 0 and 3 played 8 and 6 corrupt frames, respectively.
At 29.5 and 30.2 dB LDA the rung 7 announce was lost. The
[bench CSV](docs/adr_gate_stability.csv) records each over. The gate
offset still needs characterization at controlled packet error rates
on every rung, as recommended by the advisor.

At fixed LDA settings of 5, 9, 13, 17, and 21 dB, both directions played
all 2,345 frames across ten exchanges per setting after excluding the
first two exchanges. At 5 and 21 dB, A briefly switched one rung and
returned. The other eight direction/level combinations held their
rung. The host test at the Codec2 boundary exceeded two changes
under seeded ±1 dB packet jitter. The advisor's
target is at most two changes during ten settled overs, with no
three consecutive changes. Sweep more fixed levels around the
transition before deciding whether faster-rung requests need extra
margin.

**Later, if wanted:** side detectors to drop the announce; a listen slot for
changing rung inside an over; the 500 kHz Codec2 700C rung; nets.

## 6. Phase 3 measurement plan (historical)

Section 5 records the Phase 3 results. The full-length cabled sweeps
covered all eight rungs on Board B, and section 9.4 repeated the
near-1% cells on Board A. The paired SF5 and SF12 readings were taken
around the SF5 cliff. The SMBV supplied 16-byte tie points on both
boards, with the absolute pad correction still conditional as
described in the Phase 3 results.

The original measurement plan follows.

The existing data is enough for phases 0 to 2 and to choose the ladder. The
signal generator is needed in phase 3, for:

1. **A tie-point on this hardware.** SF8 / 1000 kHz and SF7 / 500 kHz with a
   16-byte payload, on the Discovery board with its shield and this firmware.
   The difference from −118.6 and −119.7 dBm is the offset between the two
   rigs.
2. **The missing rungs:** SF9, SF10, SF11, SF12 at 1000 kHz.
3. **Every rung at its real packet length** (67 to 243 bytes), recording the
   chip's SNR at 0 %, 1 % and 10 % packet error. This is the table of 4.4.
4. **SNR reading against level** when receiving at SF12 and at SF5, to learn
   how many rungs away a reading can be trusted. The use of the announce's
   reading (4.4, 4.6) rests on this.

What ADR needs is the chip's own SNR at the cliff, so absolute level accuracy
matters only for item 1. A level that is stable and steps in 0.5 dB matters
for all four.

Method: the tools are in the measurement directory of 3.3 (`smbv.py`,
`lora_smbv_per.sh`, `lora_smbv_cell.sh`, `gen_lora_wv.py`, `burst_to_wv.py`,
`wv_upload.py`, `add_wv_gap.py`); read the traps in 3.3 first. Waveforms made by
capturing this firmware's own test-mode packets and replaying them avoid the
SF5 / SF6 synthesis problem and match the real packet format. Score by packet
content, not by CRC. Use at least 200 packets per level and step until the
error rate passes through 1 % and 10 %.

Logic analyzer: DreamSourceLab U3Pro through
`~/src/saleae-bitparser-hla/sigrok_hla.py --dslogic` (see
`sigrok_hla_readme.md` beside it).

## 7. Decisions for the owner

1. **Ladder:** 1000 kHz only, SF5 to SF12 (recommended), or add 500 kHz rungs
   for Codec2 700C now. Bandwidths below 500 kHz were left out; whether the
   band rules allow them without hopping is the owner's to confirm if wanted.
2. **Announce packet** (recommended: about 100 ms per over on fast rungs, no
   state to lose) or **side detectors** (no delay, two stations only, chip
   feature untested).
3. **Start rung** of a new conversation: slowest (recommended) or the last one
   used if recent.
4. **Two stations only** in the first version: acceptable?
5. **Hardware:** The cabled ADR bench used two Discovery boards with LR2021
   shields, a marked 20 dB fixed pad and the Vaunix LDA-802EH. The Phase 3
   isolation run used two 50 Ω terminations and passed in both directions
   (section 5). Keep transmit power at the default −5 dBm or lower when
   an RF cable is connected and ask the owner before changing RF connections.
   Disconnect USB power before exchanging a shield and power-cycle both
   boards after a hardware change before measuring. The design basis
   uses the newer LR2021 shield. Both boards now have that design.
6. **LoRa CRC:** left off as today (recommended; frames are played before the
   end of the packet, so it cannot protect audio), or on for a loss statistic
   at 2 bytes per packet.
7. **Commit** the Zephyr port and Opus update before ADR work starts? Done
   2026-12-04 on branch `zephyr-adr` (section 2).
8. **Frames from bad packets** (4.6): decided 2026-12-05, gate by SNR, at no
   cost in payload or delay; phase 3 measures how well it works. Not chosen,
   kept as fall-backs: a check byte per group of frames on the slow rungs, or
   holding each packet until it is complete.
9. **Check byte on the payload** (9.2): the owner approved one CRC-8 byte
   on every stream packet that carries audio. This updates decision 8
   after measuring the SNR gate. The new packet format lets the receiver
   mute damaged frames on rungs 0 to 2 and count damaged payloads in the
   rate policy. Earlier frames on rungs 3 to 7 still use the SNR gate.
10. **Ladder changes** (9.5): decided 2026-12-06. Automatic ADR uses rung 1
    (Opus 48K) as its fastest rung. Rung 0 (Opus 64K) stays in the ladder and
    is used only when pinned. No Opus 32K on rung 2 and no Codec2 700C rung.
    The owner's condition: with ADR off, every Opus rate stays available for
    manual operation, that is the nine fixed rates from 6K to 96K (point 3 of
    section 1).
11. **500 kHz for the slow rungs** (9.8), raised by the owner on
    2026-12-07. This reopens the Codec2 700C part of decision 10.
    **Announce format decided:** the owner chose two bytes for the
    500 kHz trial, with a rung ID and request byte followed by a CRC-8.
    At SF12 / 500 kHz this takes 166 ms on air, compared with the current
    104 ms at SF12 / 1000 kHz. **Ladder choice decided:** the owner chose
    option A. Add rung 8 only, using Codec2 700C at SF12 / 500 kHz.
    Rungs 0 to 7 stay at 1000 kHz, including Codec2 1600 at SF12 on
    rung 7. Item 1 of section 9.8 records the bench results.

## 8. Pre-Phase-0 risk register (historical)

See section 5 for the bench outcomes, section 9.2 for the payload check,
and section 9.4 for the long-over and receiver calibration results.
PA row 9 remains unverified. The optional asymmetric bench test in
section 9.4 remains open.

| risk | consequence | handled in |
|---|---|---|
| The port has faults that only show on hardware | Everything slips | Phase 0 |
| Real FIFO interrupt behaviour differs from the simulation | Streaming faults the simulation cannot see | Phase 0, logic analyzer |
| Receiver reconfiguration is slower than the guard time | First packet of every over lost on fast rungs | Phase 2, measured guard |
| Slow rungs have too little time to spare | Underruns on rungs 4 to 7 | 4.1, recompute with more margin |
| Opus at 48 kHz costs more CPU for the narrowband rungs than at 8 kHz | Encoder overruns | Phase 1 exit criterion |
| Codec2 does not fit the heap, the stack or the build | Bottom two rungs late | Phase 1; Opus 6 kbit/s at SF11 or SF12 does not fit on air, so there is no Opus fallback for them |
| Required SNR differs between the Pi rig and this board | Wrong switching points | Section 6, item 1 |
| Transmit rows 8 and 9 are off-label and were measured on one other board at 125 kHz | The two-board bench cannot reach the bottom rungs under attenuator control | Phase 3 bench checks. Row 6 or 7 with up to about 83 dB of cable loss still reaches about −120 dBm, enough for rungs 0 to 3 |
| On rungs 3 to 7 most of the first packet of a sudden fade is played before its SNR is known | A burst of noise, 40 ms on rung 3 up to 280 ms on rung 7 | 4.6: counted in phase 3; check bytes if it is too much |
| SF5 and SF6 behave differently from SF7 and up | Top rungs unreliable | Already used by today's 64K and 96K rates; confirm in phase 0 |

## 9. Follow-up after the first version

Written 2026-12-05 from a review of commit 960f65c, after phase 4. The review
rebuilt the LoRa and FSK firmware (no warnings; internal RAM is 90.6 % used in
the LoRa build) and ran the host tests from a fresh build: the policy test,
`adr_matrix.py` (24 cases), `adr_adaptive.py` (14 cases) and the nine fixed
rates all passed. It read the ADR sources and the three bench CSV files. It
repeated no bench measurement.

The four points of section 1 are met on the cabled bench. The work below is
what the review found, in the order to do it. The owner approved 9.2
(decision 9 in section 7) and decided the ladder options of 9.5
(decision 10).

### 9.1 Opus audio bandwidth per rung

The first ADR version used audio bandwidth caps left over from the time when
every mode had its own sample rate. `get_mode_sample_rate()` and
`get_bandwidth_for_rate()` in `opus_wrapper/opus_wrapper.c` make 6K to 12K
narrowband, 16K and 24K wideband and 32K and up fullband, and
`opus_wrapper_set_profile()` applies that. The encoder now always runs at
48 kHz, so the cap is a free choice per rung. `tests/adr/build/opus_bandwidth`
sets the encoder up as the firmware does (VOIP, voice, CBR, mono, the rung's
complexity) and compares the cap with no cap:

| rung | profile | firmware cap | libopus's choice without the cap | host CPU, uncapped / capped |
|---|---|---|---|---|
| 2 | Opus 24K | wideband (8 kHz), SILK | fullband (20 kHz), hybrid | 0.8 |
| 3 | Opus 16K | wideband, SILK | super-wideband (12 kHz), hybrid | 0.8 |
| 4 | Opus 12K | narrowband (4 kHz), SILK | wideband, SILK | 1.9 |

Rungs 0, 1 and 5 come out the same with and without the cap. Lifting the cap
costs nothing on the radio and needs no change to the packet format: the
decoder takes the bandwidth from the Opus frame.

What the experiment does not show:

- How the modes sound. Its input is 8 kHz speech interpolated to 48 kHz, with
  nothing above 4 kHz, and the fixed-point build has no bandwidth detection.
  The table is the encoder's choice from the bit rate alone.
- The cost on the board. Host times do not carry over: in phase 1 the board
  encoded 12K narrowband and 16K wideband in nearly the same time (18.4 and
  19.1 ms), where the host differs by much more.

Work:

1. Give each ADR rung its own maximum audio bandwidth (a field of
   `struct adr_rung`, applied in `adr_codec_open()`). Leave the fixed rates as
   they are, so that point 3 of section 1 is untouched.
2. Add the three wider variants to the loopback sequence and time them on the
   board as in phase 1: at least 175 frames of speech, worst encode plus
   decode at most 60 % of the frame duration. If a variant is over, lower its
   complexity and time it again.
3. The owner compares each variant with its capped form by ear in loopback, on
   speech from the microphone.

*Exit:* each of rungs 2, 3 and 4 either uses the wider bandwidth, within the
60 % budget and preferred by ear, or keeps its cap with the reason recorded
here. The host ADR tests and the fixed-rate matrix still pass.

**Board A loopback results.** The owner spoke into the microphone and compared
the original and wider profiles one at a time. Each run used 40 ms frames
and complexity 3, with a 24 ms peak encode-plus-decode budget.

| ADR profile | Original cap peak | Wider cap peak | Listening result | Selected cap |
|---|---:|---:|---|---|
| 24K | 20.925 ms (601 frames) | 22.372 ms (1,686 frames) | No audible difference | Wideband |
| 16K | 20.857 ms (1,319 frames) | 22.438 ms (1,345 frames) | No audible difference | Wideband |
| 12K | 19.619 ms (417 frames) | 20.074 ms (763 frames) | Preferred wideband, with no clicks or gaps | Wideband |

Frame counts cover the full run for each profile, including time between the
spoken clip and the next command. All six runs reported zero capture overruns,
speaker starves and discarded frames. The three wider profiles met the
timing budget at complexity 3. Only ADR rung 4 adopts a wider cap. Fixed
12K still uses narrowband. Both profiles for each pair remain available
in local loopback. A host speech spot check produced 250 wideband 60-byte
frames through ADR rung 4 and 250 narrowband 60-byte frames in fixed 12K,
both before ADR and after restoring the fixed profile.

### 9.2 A check byte on the payload

Two findings led to decision 9.

**The SNR gate does not separate good frames from bad near the limit**
(section 5, `docs/adr_gate_stability.csv`):

| version 1 gate | where | frames | corrupt frames played | intact frames muted |
|---|---|---:|---:|---:|
| at the 1 % threshold | all rungs, cells nearest 10 % error | 1,083 | 0 | 983 |
| 1.25 dB lower | rung 0, LDA 9.5 dB | 42 | 6 | 11 |
| 1.25 dB lower | rung 3, LDA 18.5 dB | 62 | 6 | 24 |
| 1.25 dB lower | rung 7, LDA 28 dB | 189 | 0 | 7 |

The error cliff is about 1 dB wide (phase 3 table), which is also about the
spread of the per-packet readings, so no offset fixes both columns. In
automatic use the 3 dB margin keeps a steady link away from this region; it
matters in a fade and when a rung is pinned.

**The version 1 rate policy did not see damaged payloads.** `rx_quality.lost`
counted missing packets, packets of the wrong length and failed header
checks. Damage to the audio payload could pass the header check, so it had
little effect on the "more than 3 % lost" and "no loss before a faster
request" rules.

The change adds one CRC-8 byte at the end of every stream packet that carries
frames, computed over the payload. `ladder` built with `-DHDR=4` gives the
same eight rungs, the same frames per packet and the same time on air to the
millisecond; a second byte would change rungs 4 and 7 (4.6). Give the header
check a new seed (format version 2), as 4.3 provides for.

1. Rungs 0 to 2: a packet holds one frame or half of one, and that frame
   already waits for RX_DONE (4.6). Mute it on the check byte, not on SNR.
   This is exact and adds no delay.
2. Rungs 3 to 7: the last frame of each packet likewise. The earlier frames
   are played before the check byte arrives and keep the SNR gate.
3. Policy: a packet that fails the check counts as lost.
4. Statistics: count early frames played from packets that failed the check.
   Without test mode this counts frames exposed to packet damage. Test mode
   determines which individual frames were corrupt.

CRC-8 detects single-bit errors. If errors produce uniformly distributed
check results, about one in 256 damaged packets passes by chance. Damage
to the check byte can also cause an intact audio frame to be concealed.

*Exit:* in test mode at the cells nearest 1 % and 10 % packet error on every
rung: rungs 0 to 2 play no corrupt frame and mute no intact one, apart from
the 1-in-256 residue; rungs 3 to 7 are counted and recorded per rung. Take a
reference reading at LDA 0 dB first: the held-level session suggests the
bench had moved by 1 to 2 dB. The simulator injects payload damage at
strong SNR and verifies a slower request when losses exceed 3 %.
The host ADR tests and the fixed-rate matrix must pass.

**Version 2 cabled bench results.** Board A sent numbered frames to Board B
at 917.6 MHz on PA row 8, through the marked 20 dB pad and LDA. Both
directions played every frame in each 0 dB LDA reference over, with
median signal RSSI of −101 dBm. Many Phase 3 settings had higher loss
than before, so the benchmark added stronger cells. The table uses the
measured settings nearest each target after pooling repeated overs at the
same attenuation. Packet error rate (PER) includes missing audio packets,
unusable headers and failed payload checks. It excludes the announce and
an empty end packet. See the [per-over CSV](docs/adr_payload_crc_bench.csv).

| Rung | Target PER | LDA | Observed PER | Frames sent | CRC failures | Early frames from failed packets | Corrupt played | Intact concealed |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 1% | 8 dB | 1.00% | 100 | 2 | 0 | 0 | 0 |
| 0 | 10% | 8.6 dB | 7.14% | 133 | 18 | 0 | 0 | 0 |
| 1 | 1% | 8 dB | 1.00% | 300 | 3 | 0 | 0 | 3 |
| 1 | 10% | 10.6 dB | 7.50% | 200 | 14 | 0 | 0 | 13 |
| 2 | 1% | 14 dB | 2.00% | 150 | 3 | 0 | 0 | 0 |
| 2 | 10% | 14.5 dB | 7.50% | 200 | 14 | 0 | 0 | 0 |
| 3 | 1% | 17.1 dB | 1.00% | 200 | 1 | 1 | 0 | 1 |
| 3 | 10% | 17.4 dB | 7.00% | 200 | 7 | 7 | 1 | 3 |
| 4 | 1% | 19.4 dB | 0.00% | 300 | 0 | 0 | 0 | 0 |
| 4 | 10% | 20.2 dB | 7.58% | 525 | 10 | 27 | 9 | 29 |
| 5 | 1% | 22.4 dB | 0.00% | 300 | 0 | 0 | 0 | 0 |
| 5 | 10% | 22.6 dB | 10.00% | 200 | 4 | 12 | 4 | 12 |
| 6 | 1% | 25 dB | 2.00% | 600 | 1 | 11 | 1 | 1 |
| 6 | 10% | 26 dB | 7.69% | 301 | 1 | 11 | 2 | 12 |
| 7 | 1% | 28.2 dB | 2.63% | 300 | 1 | 7 | 7 | 21 |
| 7 | 10% | 28.5 dB | 10.53% | 150 | 2 | 14 | 3 | 37 |

Across all test levels, rungs 0 to 2 played 2,730 of 3,266 frames with
zero corrupt frames played. They concealed 139 intact frames, including
three of 300 on rung 1 at 1% packet loss. All three frames matched their
expected content and failed their payload check. The zero-intact-mute
exit criterion was therefore missed. On packed rungs the early frames
still depend on the SNR gate and can pass before the checksum or be
concealed even when the packet passes it.

The rung 1 rows above predate the FIFO correction in `71cc619` (section 9.3).
They describe the original receive path.

One rung 6 over at LDA 25.6 dB failed every observed stream header check. The repeat
at that setting lost 4 of 51 audio packets. At LDA 20 dB the stronger rung 6
control played all 601 frames with zero CRC failures. The CSV retains
all three overs.

The simulator passed the header version and CRC reference checks, the
strong-SNR payload and end-packet corruption cases, and the request for a
slower rung when losses exceeded 3%. The ADR and nine fixed-rate host
regressions passed. Both boards were returned to fixed 16K on PA row 8,
with the LDA restored to 60 dB.

### 9.3 Steadier choice of rung

- The first policy used the same threshold for stepping up and staying.
  `adr_adaptive.py` at the Codec2 boundary, with ±1 dB of jitter per
  packet, changes rung 3 times in ten settled overs against a target of 2
  (seen again in the review). On the bench, five held levels gave two cases of
  one change and back.
- The first policy judged an over by its lowest SNR reading. The lowest of many
  readings is lower than the lowest of few, so a long over is judged more
  severely than a short one at the same level, most of all on the fast rungs:
  10 s is 333 packets on rung 0 and 31 on rung 7. The bench overs lasted about
  1 s before this comparison.

Work:

1. Measure first. At a held level, with the per-packet trace (`V`), run 1 s
   and 30 s overs on rungs 0, 3 and 7 and record the lowest reading, the
   median and the spread.
2. If the lowest reading of a 30 s over lies more than 1 dB under that of a
   1 s over, judge the over by a low percentile (4.4 allows the 10th). A
   histogram in quarter-dB steps is enough.
3. Ask for more before stepping up: the margin plus 1 dB (start value) for a
   rung faster than the one just received, the margin alone to stay.
   `adr_policy_request()` already has the received rung.

*Exit:* on the bench, at held levels 1 dB apart across each of the seven
boundaries and in both directions, at most two changes in ten settled overs
and never three in a row; the simulation's three boundary cases meet the same
target; at one level, 1 s and 30 s overs settle within one rung of each other.

**Baseline duration comparison.** Both cable directions played all 33
frames with the LDA at 0 dB and measured a median −101 dBm. Numbered 1 s
and 30 s overs used pinned rungs and the same LDA setting within each
pair. The table reports all valid packet SNR readings, including the
announce. Spread is the maximum minus the minimum. The
[per-over CSV](docs/adr_duration_snr.csv) also records the 10th percentile
and the minimum across stream packets.

| Rung | LDA | Direction | 1 s min / median / spread (dB) | 30 s min / median / spread (dB) | Minimum drop (dB) | Requested rung, 1 s / 30 s |
|---:|---:|---|---:|---:|---:|---:|
| 0 | 4 dB | A → B | 0.25 / 1.75 / 2.25 | 0 / 2 / 3.25 | 0.25 | 1 / 1 |
| 0 | 4 dB | B → A | 0.25 / 2 / 3.00 | −0.25 / 2 / 3.75 | 0.50 | 1 / 1 |
| 3 | 13 dB | A → B | −8.25 / −6.875 / 2.00 | −8.50 / −7 / 2.50 | 0.25 | 4 / 4 |
| 3 | 13 dB | B → A | −8.25 / −6.75 / 1.75 | −9.75 / −7 / 3.50 | 1.50 | 4 / 4 |
| 7 | 25 dB | A → B | −19.50 / −18.50 / 1.50 | −20.25 / −19 / 2.00 | 0.75 | 7 / 7 |
| 7 | 25 dB | B → A | −19.25 / −19 / 0.50 | −20 / −19 / 1.50 | 0.75 | 7 / 7 |

The rung 3 B → A comparison exceeded the 1 dB trigger. Its 10th
percentile was −7.5 dB at both durations. The new policy uses nearest-rank
10th percentile for valid packet readings and adds 1 dB only when
requesting a faster rung. The 3% loss cutoff and complete-over requirement
still apply.

**Rung 1 FIFO correction.** The first adaptive sweep alternated between
rungs 1 and 2 at LDA 4–6 dB. In pinned controls at 4 dB, all 96 failed
checks across 566 rung 1 frames had intact audio bytes. Rung 2 played all
72 control frames at the same setting. With the early FIFO threshold
interrupt disabled on rungs 0–2, the receiver drains the data at RX_DONE.
Repeating the same pinned tests on rung 1 then played all 566 frames
with zero failed checks. Both runs used the same cabled path and PA row 8.
See the [pinned control CSV](docs/adr_rung1_fifo_bench.csv).

**Stability exit.** The accepted results cover 17 held LDA settings and
340 settled overs, ten per direction at each setting after two warm-up
exchanges. The FIFO correction was retested on the three fastest
boundaries. The four slower boundaries use the original policy run,
whose packed rungs used the same FIFO threshold as the final firmware.
Each bracket below spans 1 dB, with the stated rungs most frequent on
the two sides. The CSV preserves both runs, including the initial
oscillation. [Held-level CSV](docs/adr_rate_stability.csv)

| Boundary | A → B LDA bracket (dB) | B → A LDA bracket (dB) |
|---:|---:|---:|
| 0/1 | 4–5 | 3–4 |
| 1/2 | 6–7 | 6–7 |
| 2/3 | 9–10 | 9–10 |
| 3/4 | 12–13 | 12–13 |
| 4/5 | 15–16 | 15–16 |
| 5/6 | 17–18 | 18–19 |
| 6/7 | 21–22 | 21–22 |

All 6,793 frames played. A → B changed once at 15 dB and once at 18 dB,
in separate holds. Every other direction and setting held one rung.
All three simulator boundary cases held one rung with seeded ±1 dB
packet jitter. At LDA 13 dB both directions used and requested rung 4
on settled 1 s and 30 s overs, including the 1 s exchange after the long
overs. The ADR regression tests and all nine host fixed rates passed.

At LDA 3–4 dB, the final held runs had twelve rung 0 end timeouts B → A,
with the older shield receiving, and two A → B, with the newer shield
receiving. All their frames played and the rung stayed steady.
The 3% loss rule counts each
over as sent, so one lost packet in an 18-packet over is already 5.6%.
Both boards were returned to fixed 16K on PA row 8, with the LDA at 60 dB.

### 9.4 Tests the first version has not had

1. **Long overs on the slow rungs.** Rungs 4 to 7 leave 11 to 14 ms per
   packet. The transmitter queues a whole packet before keying. If the time
   from TX done to the next TX start is longer than that, the queue
   (`tx_queue`, 2048 bytes) and the audio delay grow through the over, and no
   counter shows it until the queue overflows. Earlier overs generally lasted
   1 to 10 s, with selected 30 s runs in 9.3. Add the high-water mark of
   `tx_queued` to the `?` output, then run
   60 s overs on rungs 4 to 7. *Exit:* the mark is the same after 60 s as
   after 10 s and stays under two packets; `overflow=0`.
2. **Speech on every rung over the radio, both directions.** By ear so far:
   rungs 0 and 7, A to B. Include Opus 6K against Codec2 3200 on the same
   speech; the ladder assumes rung 5 sounds better than rung 6 and nobody has
   compared them.
3. **ADR over antennas with a changing path**: a board moved, or a hand over
   an antenna, during and between overs. All ADR evidence is from a steady
   cable, and the 3 dB margin has not met fading. Transmit row 0. Record
   rung, frames played, frames muted and the request for each over. Changing
   the RF connections needs the owner's approval, as in phase 0.
4. **Board A as receiver.** The thresholds were measured with A transmitting
   and B receiving. Repeat the cells nearest 1 % on rungs 0, 3 and 7 the other
   way. The SMBV tie points of the two boards differ by 0.4 to 0.5 dB in
   level. If the SNR at 1 % differs by more than 0.5 dB, measure all eight
   rungs on A and use the more cautious value.
5. Optional: an asymmetric link on the bench. Row 9 is still unverified.

**Long cabled overs.** The `?` output now includes `tx_queue_peak`, the
maximum queued audio bytes for the current or most recent over. At 0 dB LDA
and PA row 8, Board A sent a 10 s and a 60 s numbered over on each slow
rung. Every peak equalled one packet of audio at both durations. There
were zero transmit overflows and zero capture overruns. Board B played
all 8,750 frames. [Queue CSV](docs/adr_tx_queue_bench.csv)

| Rung | Peak at 10 s | Peak at 60 s | Queued audio in two packets |
|---:|---:|---:|---:|
| 4 | 240 B | 240 B | 480 B |
| 5 | 120 B | 120 B | 240 B |
| 6 | 96 B | 96 B | 192 B |
| 7 | 64 B | 64 B | 128 B |

**Cabled speech checks.** The owner listened to one cue at a time, with
all eight rungs pinned in each direction at 0 dB LDA and PA row 8.
All 3,558 transmitted frames reached playback. The owner reported
intelligible speech without clicks or gaps throughout. The owner judged
Opus 6K and Codec2 3200 close in perceived speech quality overall. The
A → B clip gave Opus a slight subjective edge, and the B → A clips
sounded about equally clear. Opus is a general-audio codec, while Codec2
is designed for speech. The clips establish no consistent speech
preference. [Listening CSV](docs/adr_rung_speech.csv)

**Board A as receiver.** Repeat measurements used the same 20 dB pad,
LDA and PA row 8 at 917.6 MHz with full v2 packet lengths. Both
directions received all 67 reference packets at 0 dB LDA with median
signal RSSI of −101 dBm. The SNR difference on rungs 0 and 3 exceeded
0.5 dB, so the reverse run covered all eight rungs. At the time the
firmware used the more cautious SNR from the near-1% measurements. The
newer-shield thresholds in section 9.7 supersede these values.
These are empirical operating thresholds. A 200-packet cell has a
wide confidence interval for a 1% error rate.

| Rung | Board A RX LDA | Errors / packets | PER | Board A median SNR | Earlier Board B threshold | Previous threshold |
|---:|---:|---:|---:|---:|---:|---:|
| 0 | 3.3 dB | 9 / 600 | 1.5% | +2.25 dB | −1.75 dB | +2.25 dB |
| 1 | 7.0 dB | 1 / 200 | 0.5% | −1.50 dB | −4.00 dB | −1.50 dB |
| 2 | 11.9 dB | 4 / 200 | 2.0% | −6.00 dB | −7.00 dB | −6.00 dB |
| 3 | 14.3 dB | 6 / 600 | 1.0% | −9.00 dB | −10.25 dB | −9.00 dB |
| 4 | 17.4 dB | 1 / 200 | 0.5% | −12.00 dB | −13.00 dB | −12.00 dB |
| 5 | 21.1 dB | 3 / 200 | 1.5% | −15.50 dB | −15.75 dB | −15.50 dB |
| 6 | 24.7 dB | 2 / 200 | 1.0% | −19.00 dB | −19.25 dB | −19.00 dB |
| 7 | 27.5 dB | 3 / 200 | 1.5% | −21.75 dB | −21.25 dB | −21.25 dB |

The same-session rung 0 control at 4.7 dB LDA measured 0.5% A → B
versus 6% B → A. The reverse repeat with packet tracing off gave 4%,
and the RX_DONE-only trial gave 4.5%. The trial used the same LDA
settings and gave comparable PER, so the standard measurement path
was restored. At rung 3 and LDA 15.3 dB, the matched results were
0% A → B and 3.5% B → A. Both directions also diverged from the
earlier sensitivity readings at some settings. The 95% Wilson
intervals are 0.79–2.83% for the selected rung 0 cell and 0.46–2.16%
for rung 3. The pooled entries use the median of the trial medians
for SNR. [Calibration CSV](docs/adr_board_a_per.csv)

**LR2021 shield swap follow-up.** The owner identified the original
Board A shield as the older LR2021 design. For this comparison, it
moved to Board B. The Discovery boards stayed in place and the 20 dB pad and
LDA remained in the same RF path. At 917.6 MHz on rung 0 and 5.4 dB
LDA, Board A's receive PER fell from 12.00% to 0.75% after the swap,
while Board B's rose from 0.00% to 2.00%. Board A's median SNR and
signal RSSI stayed at 0.0 dB and −107 dBm. Board A also improved on
rungs 1 and 3. The swap changed both the transmit and receive shields
and reseated both connections. The owner selected the newer shield
design as the calibration basis and later replaced the older shield
on Board B with another newer-design shield. The earlier Board A
receive results describe the older design and are historical.
[Shield swap results](../results/lr2021_shield_swap_sensitivity.md)

**Antenna path changes.** The owner fitted antennas on both shields and
the radios used PA row 0. The owner then added a nominal 30 dB pad at
Board B's antenna between overs. After that run, the owner moved Board B
and disconnected its logic analyzer. The two changes happened together.

| Path | A → B signal RSSI | B → A signal RSSI | Frames played / sent | Settled rung A → B / B → A |
|---|---:|---:|---:|---:|
| Stationary antennas | −35 to −33 dBm | −37 to −35 dBm | 162 / 162 | 0 / 0 |
| Board B with 30 dB pad | −61 to −59 dBm | −62 to −61 dBm | 159 / 162 | 0 / 0 |
| Board B moved, pad fitted | −80 to −78 dBm | −83 to −78 dBm | 186 / 186 | 0 / 1 |

A request for rung 1 followed the last padded B → A over, which
concealed two frames. At the new position, B acquired a request for
rung 2 and then rung 1, with every frame played. The first transmission
after a pause can start on rung 7 while the radios exchange requests.

The unshielded 28 s B → A control used rung 7 and played 700/700
frames. Packet SNR ranged from +2.25 to +6.5 dB, with a median of
+4.5 dB. A second 28 s over with hand-shielding cues played 700/700
at a packet SNR of −3.5 to +8.0 dB, with a median of +6.0 dB. The
operator confirmed shielding after the second run. Both overs ended
with a received end flag and a request for rung 1. The next three
pairs delivered 161/162 frames with one concealed frame in the first
B → A rung 0 over. Both directions ended on rung 0.

In a confirmed 60 s repeat, B started with the antenna shielded and
the owner cleared it while B was keyed. The first and last 16 data
packets had median SNR of +4.125 and +6.5 dB and median signal RSSI of
−78 and −72.5 dBm, respectively. Board A played all 1,500 frames, received
the end flag, and requested rung 1. The next B → A over used rung 1
and the following one used rung 0. The measured fade stayed well above
the rung 7 threshold, so this run verified continuity with margin.
The three follow-up pairs played 162/162 frames. Both boards returned
to idle fixed 16K on boot PA row 8, with antennas fitted and the 30 dB
pad still at Board B. [Antenna CSV](docs/adr_antenna_fade.csv)

### 9.5 Ladder options

The radio side of the ladder needs no change:

- At equal sensitivity the 1000 kHz setting carries more. SF8 / 1000 kHz and
  SF7 / 500 kHz measured −119.6 and −119.8 dBm on Board B and −119.2 and
  −119.3 dBm on Board A (section 5), and the first carries 8/7 as many bits.
- Rungs 4 to 7 fill 93 to 97 % of the air time. `ladder` finds nothing faster
  for them at margins of 10, 5 and 2 ms.
- The steps between rungs measured 2.2 to 4 dB and follow from the SF grid.

**Decided by the owner on 2026-12-06 (decision 10 of section 7).** The three
options and what was decided:

1. **Rung 0 (Opus 64K at SF5): automatic ADR stops at rung 1; rung 0 is used
   only when pinned.** The reasons, with the measurements of 9.1 to 9.4:
   - No gain for speech is on record. In the cabled speech check the owner
     described rungs 0 and 1 in the same words, and in 9.1 heard no
     difference between wideband and fullband at 24K. The two rungs have not
     been compared directly.
   - In the earlier calibration, rung 0 needed 3.75 dB more SNR than
     rung 1 (+2.25 against −1.5 dB in 9.4). The newer-shield thresholds
     differ by 3.5 dB (−1.25 against −4.75 dB in 9.7).
   - Rung 0 is the rung that depends most on the direction. Board A receives
     it 4 dB worse than Board B (+2.25 against −1.75 dB) in the original
     measurements. Rungs 5 to 7 agree within 0.5 dB. The later shield swap
     follow-up is recorded in section 9.4.
   - Over antennas with a strong signal, rung 0 from B to A played 180 of 184
     frames. Rung 0 from A to B played 253 of 253, and rungs 1 and 2 from B to
     A played 175 of 175 (`docs/adr_antenna_fade.csv`; a small sample).
   - A rung 0 frame travels as two packets and needs both, and its encoder
     runs at complexity 1 where rung 1 runs at 3.
2. **Opus 32K on rung 2: not adopted.** It fits SF7 at 33 of 40 ms on air,
   7 ms to spare where the ladder asks for 10, also with the check byte. The
   queue measurement of 9.4 covered rungs 4 to 7 only, and the listening of
   9.1 found nothing lacking at 24K.
3. **Codec2 700C at SF12 / 500 kHz: not adopted.** It gives about 3 dB more
   range. The announce has to reach as far as the slowest rung, so the
   rendezvous setting would move there too and every announce would last
   208 ms, not 104. A reading taken at 500 kHz is also 3 dB higher than one
   at 1000 kHz for the same signal, so the policy would have to convert. In
   the antenna tests of 9.4 no receiver asked for a rung slower than 2.

**The owner's condition: manual operation keeps every Opus rate.** With ADR
off the operator chooses among the nine fixed rates, 6K, 8K, 12K, 16K, 24K,
32K, 48K, 64K and 96K, on the start screen or with console keys `0` to `8`
(`select_rate()` and `rate_cfg` in `src/main.c`). They use the fixed-rate
radio settings, not the ladder's, and a different rate needs a restart (`R`),
as before ADR. This is point 3 of section 1. The change below must not remove
or alter any of them, and rates that are not ADR rungs (8K, 32K, 96K) stay
fixed rates only.

Work:

1. In `adr_policy.c`, make rung 1 the fastest rung of automatic operation,
   with one constant. `adr_policy_request()` never asks for rung 0, and
   `adr_policy_tx_rung()` answers a request for rung 0 with rung 1 unless a
   rung is pinned. Rung 0 stays in `adr_ladder`, a receiver still accepts
   it, and keys `0` to `7` still pin any rung. The packet format does not
   change.
2. Update the host tests that expect rung 0 on a strong link
   (`adr_policy_test.c`, `adr_adaptive.py`). Add two cases: a strong link
   settles on rung 1 in both directions; with rung 0 pinned on one station
   its audio is played and the other station still asks for rung 1.
3. Leave the fixed-rate path as it is (the owner's condition).
4. Say in `README.md` and in the console help that ADR chooses among rungs 1
   to 7 and that rung 0 is reached by pinning.

*Exit:* the host ADR tests pass with the new expectations, and the nine
fixed rates pass unchanged. On the cabled bench at LDA 0 dB, ten settled
overs in each direction all use rung 1. With rung 0 pinned on one board, its
overs are played in full. With ADR off, fixed 64K passes audio in both
directions.

The boundary table of 9.3 used the first-version thresholds. Section 9.7
records the checkpoints for the newer shields and their calibrated thresholds.

**Host results.** The policy unit test, all 15 adaptive scenarios,
all 31 manual ADR cases, and all nine fixed Opus rates passed.

**Bench results.** With a marked 20 dB pad, 0 dB LDA, and boot PA row 8,
all ten settled overs in each direction used rung 1. Both receivers
requested rung 1 and played all 350 frames per direction. When A pinned
rung 0, B played all 46 frames across the two pinned overs and kept
requesting rung 1. B's two adaptive replies stayed on rung 1 and A
played all 70 frames. There were no concealed frames or payload check
failures in these runs. [ADR bench CSV](docs/adr_fastest_rung_bench.csv)

With ADR off, numbered fixed 64K audio passed 50/50 frames A → B and
49/49 frames B → A, with zero drops, duplicates, corrupt frames, gaps,
or receive overflows. Both receivers also reached speaker playback
with the normal Opus codec path and zero speaker overruns. Real-codec
overs logged occasional `TX_SLOW` warnings for cycles of 63–67 ms
against the 60 ms frame period.

For the fixed 64K listening check, the owner used each board's blue
PTT in turn and heard clear speech on the other board. The LDA was at
0 dB. The last received packet showed +4.25 dB SNR on B for A → B and
+4.75 dB on A for B → A. Both receivers reported zero speaker overruns.

### 9.6 Housekeeping

The starting state, original measurement plan and risk register are
marked as historical. The ladder table gives the measured Phase 3
cabled levels and points to the active SNR thresholds. Decision 5
records the verified bench hardware and power limit.

The Phase 2 guard result links to the
[decoded trace excerpts](docs/adr_phase2_guard.txt). They preserve the capture
settings and the events behind the three reported timing intervals.

The SMBV pad value remains unconfirmed. The Phase 3 tables and report
give absolute input estimates conditional on 20 dB. A 30 dB pad
would shift the affected sweep by −10 dB. The cabled ADR SNR
thresholds remain valid. A generator rerun with a verified pad is
only needed if absolute input levels are required.

### 9.7 Calibration for newer LR2021 shields

Both Discovery boards now use the newer shield design. The owner
power-cycled both boards after replacing Board B's older shield.
Board B sent full-length v2 numbered packets at 917.6 MHz on boot
PA row 8 through the 20 dB fixed pad and LDA to Board A. The two-way
0 dB reference passed 200/200 packets per direction. Median signal
RSSI was −101 dBm A → B and −99 dBm B → A.

The sweep used 7,200 calibration packets in 200-packet cells,
in addition to four 200-packet reference bursts. The fit pools adjacent
attenuation cells when observed PER decreases as attenuation rises.
It interpolates the resulting PER curve and the corresponding median
SNR at 1% PER, then rounds the SNR toward stronger signal to 0.25 dB.
The policy keeps the 3 dB stay margin, the additional 1 dB step-up
margin, and automatic rungs 1 through 7. The early-frame gate remains
1.25 dB below the calibrated threshold. The calibration uses the
receiving chip’s SNR. [Calibration CSV](docs/adr_newer_shield_calibration.csv)

| Rung | LDA at fitted 1% PER | Fitted SNR | Active SNR threshold |
|---:|---:|---:|---:|
| 0 | 9.64 dB | −1.33 dB | −1.25 dB |
| 1 | 12.90 dB | −4.75 dB | −4.75 dB |
| 2 | 15.38 dB | −7.45 dB | −7.25 dB |
| 3 | 18.55 dB | −10.25 dB | −10.25 dB |
| 4 | 20.73 dB | −12.83 dB | −12.75 dB |
| 5 | 24.09 dB | −15.96 dB | −15.75 dB |
| 6 | 26.73 dB | −18.67 dB | −18.5 dB |
| 7 | 30.22 dB | −21.80 dB | −21.75 dB |

**Section 9.2 recheck.** Board A received numbered audio on rungs 0–2
with the corrected FIFO path. The selected cells played 1,499 of
1,600 frames with zero corrupt frames played and zero intact frames
concealed. One additional rung 0 stress over at 23.75% PER concealed
one intact frame. Across all sampled settings, zero corrupt frames
played. [Per-over CSV](docs/adr_newer_shield_gate.csv)

| Rung | Target PER | LDA | Observed PER | Frames played / sent |
|---:|---:|---:|---:|---:|
| 0 | 1% | 9.6 dB | 1.25% | 195 / 200 |
| 0 | 10% | 10.6 dB | 6.50% | 175 / 200 |
| 1 | 1% | 12.9 dB | 2.00% | 294 / 300 |
| 1 | 10% | 13.2 dB | 7.67% | 277 / 300 |
| 2 | 1% | 15.4 dB | 1.00% | 297 / 300 |
| 2 | 10% | 16.3 dB | 13.00% | 261 / 300 |

**Host regression.** The policy unit test, all 15 adaptive scenarios,
all 31 manual ADR cases and all nine fixed Opus rates passed. The
adaptive cases use the new boundary SNR values and a fade deep
enough to drop rung 1 data while still reaching rendezvous.

**Sections 9.3 and 9.5 cabled recheck.** The scout bracketed the 1/2
transition at 8–9 dB LDA A → B and 9–10 dB B → A. It bracketed 2/3
at 11–12 dB in both directions. The settled holds used ten overs per
direction per setting. They had zero rung changes at each fixed
setting and played all 1,979 frames. At 0 dB, all ten settled overs
per direction used rung 1 and played all 700 frames. Pinned rung 0
played all 46 frames across the two directions while each peer
requested rung 1. [Per-over CSV](docs/adr_newer_shield_overs.csv)

With ADR off, fixed 64K received 50/50 numbered frames A → B and
49/49 B → A, with zero drops, duplicates, corrupt frames, gaps or
receive overflows. Both boards returned to idle fixed 64K on boot
PA row 8 with the LDA at 0 dB. The SMBV stayed off.

### 9.8 500 kHz for the slow rungs, and a rung below Codec2 1600

Raised by the owner on 2026-12-07. It reopens the Codec2 700C part of
decision 10. Item 1 is complete. SF12 / 500 kHz gained 2.45 dB A → B
and 3.46 dB B → A against rung 7 at 1% PER. SF11 / 500 kHz measured
−0.35 and +0.71 dB in the same directions. The paired SF12 SNR offset
ranged from +2.25 to +3.50 dB at 500 kHz. At 120 dB LDA and PA row 8,
neither receiver completed any packet in a 60-packet burst per
direction. The owner chose a two-byte announce for the 500 kHz trial.
The owner chose option A in Decision 11 (section 7), adding only rung 8.
[Bench report](docs/adr_500khz_bench.md)

**Format v3 trial.** Rung 8 uses Codec2 700C with the equalizer and
post-filter enabled, 16 four-byte frames per full packet and SF12 /
500 kHz. Rungs 0 to 7 keep their v2 stream settings. The two-byte
announce uses SF12 / 500 kHz and a CRC-8 seed of `0xb3`. The stream
header uses seed `0xa3`, with bit 7 of byte 1 reserved. The receiver
subtracts 2.75 dB from all valid 500 kHz readings before updating the
gate and policy. The initial rung 8 threshold is −24.25 dB on the
1000 kHz scale, based on the mean raw 1% PER SNR of −21.50 dB.
The trace retains the raw SNR and bandwidth. The initial receive
deadline is at least 1 s and extends to 1.93 s on rung 8.

**Cabled v3 verification.** Both newer shields ran at 917.6 MHz on PA
row 8 through the marked 20 dB pad and LDA. At 0 dB LDA, the pinned
sweep played 767 of 767 numbered frames, including 100 of 100 each
way on rung 8. The transmit queue peaked at 1,440 bytes on rung 0
and 64 bytes on rung 8, with zero overflow. The adaptive sweep from
0 to 29 dB and back played 2,427 of 2,427 frames over 62 overs.
A → B began using rung 8 at 27 dB on the way up, and B → A at
28 dB. Both returned to rung 7 by 22 dB and to rung 1 at 0 dB.
The entire sweep had zero concealment and zero encoder overruns.
Both boards returned to idle fixed 64K on PA row 8 with the LDA at
0 dB. [Per-over results](docs/adr_rung8_cabled.csv)

**Live speech on v3.** The owner listened to one clip at a time on the
cabled bench at 917.6 MHz and PA row 8. The counts cover the entire
keyed interval. Every clip was intelligible with no clicks or gaps.

| Direction | LDA (dB) | Rung and codec | Frames played / sent | Peak TX queue |
|---|---:|---|---:|---:|
| A → B | 0 | 8, Codec2 700C, pinned | 654 / 654 | 64 B |
| B → A | 28 | 8, Codec2 700C, pinned | 474 / 474 | 64 B |
| B → A | 0 | 1, Opus 48K, adaptive | 617 / 617 | 960 B |

With both boards unpinned, both directions used rung 8 at 28 dB
and returned to rung 1 at 0 dB after exchanging fresh rate requests.
The listening clips reported zero concealment, bad frames, queue
overflows and mic overruns.

The host policy test, 39 manual cases, 16 adaptive scenarios and all
nine fixed rates passed. The manual cases verify reception after the
first rung 8 packet is dropped, recovery after malformed and short
announces, and the normalized first-frame gate on rung 3.

**Bandwidth-switch guard.** Four analyzer captures covered rung 1 and
pinned rung 0 in both directions. After the 500 kHz announce RX IRQ,
the receiver took at most 1.075 ms to complete SetRx at 1000 kHz.
The smallest margin before first data SetTx was 10.185 ms. All 57 frames
played, and the configured guard stays at 10 ms. Board B's CH9 MISO
probe was removed to restore radio initialization. Its capture timing
uses DIO8, BUSY and SPI MOSI. [Guard measurements](docs/adr_500khz_guard.md)

**Near-1% recheck.** Board B sent to Board A using the Section 9.7
calibration setup. The rounded thresholds for rungs 1–7 remained within
0.5 dB of their active values. On rungs 3–7 the gate passed early
frames with the normalized announce SNR at or above its limit and
muted all 25 early frames after the five controlled weak announces.
The held rung 5 over played two corrupt early frames from a packet
that later failed CRC, as covered in Section 9.2. Both boards returned
to idle fixed 64K on PA row 8 and the LDA returned to 0 dB.
[Threshold and gate measurements](docs/adr_500khz_near_limit.md)

A second reader checked this section's figures on
2026-12-07 against the datasheet PDF, the driver's time-on-air function and
the firmware, and added the points marked "review" below.

**What the datasheet shows.** LR20xx datasheet rev. 2.2, Table 3-17: LoRa
sub-GHz, 64-byte payload, CR 4/5, 1 % packet error, RX boost 7, which is the
gain setting this firmware uses (`radio_lr20xx.c`). Typical level in dBm:

| SF | 1000 kHz | 500 kHz | 400 kHz | 250 kHz |
|---:|---:|---:|---:|---:|
| 9 | −123 | −127.5 | −128.5 | −130 |
| 10 | −126 | −130 | −130.5 | −133 |
| 11 | −129 | −133 | −134 | −135.5 |
| 12 | −131 | −135.5 | −136.5 | −138.5 |

- At the same SF, 500 kHz is 4 to 4.5 dB more sensitive than 1000 kHz (3.5 dB
  at SF5 and SF6). Half the bandwidth accounts for 3 dB. The rest means that
  1000 kHz gives away about 1 dB.
- At about the same bit rate, SF n at 500 kHz against SF n+1 at 1000 kHz, the
  datasheet gives 500 kHz 1.5 dB at SF9, 1 dB at SF10 and 2 dB at SF11, for 8
  to 10 % fewer bits.

**Earlier measurements.** Only the pair SF7 / 500 kHz against SF8 /
1000 kHz, where the datasheet says 2 dB (−122 against −120 dBm): 0.1 to
0.2 dB on the two Discovery boards (section 5, 16-byte packets, before the
shield change) and 1.1 dB on the Raspberry Pi rig (3.3). At the same SF the
Pi rig measured 4.0 dB (SF7) and 3.9 dB (SF8) between the two bandwidths,
close to the datasheet. SF9 to SF12 at 500 kHz have not been measured on
these boards. Until they are, expect between 0 and 2 dB from moving an
existing rung to 500 kHz.

Review: the same shortfall applies to rung 8. On these boards the tie points
came out 2 dB less in favour of 500 kHz than the datasheet. Carried over to
SF12, rung 8 would be about 2.5 dB ahead of rung 7, not 4.5 dB. Expect 2.5
to 4.5 dB until item 1 has measured it.

**What fits.** Driver time-on-air function, 4 bytes of header and check per
packet, 10 ms to spare, computed on 2026-12-07 with a variant of `ladder.c`
that adds 812 and 406 kHz and allows packets longer than 640 ms. "Gain" is
the datasheet level against rung 7 today.

| setting | gain | codec | packet | on air / audio |
|---|---:|---|---:|---:|
| SF12 / 1000 kHz (rung 7 today) | 0 | Codec2 1600 | 68 B | 309 / 320 ms |
| SF11 / 500 kHz | 2 dB | Codec2 1600 | 100 B | 452 / 480 ms |
| SF11 / 500 kHz | 2 dB | Codec2 1300 | 56 B | 288 / 320 ms |
| SF11 / 500 kHz | 2 dB | Codec2 1200 | 40 B | 227 / 240 ms |
| SF12 / 500 kHz | 4.5 dB | Codec2 700C, 16 frames of 4 B | 68 B | 617 / 640 ms |
| SF12 / 500 kHz | 4.5 dB | Codec2 700C, 14 frames packed in pairs of 7 B | 53 B | 535 / 560 ms |
| SF12 / 406 kHz, SF12 / 250 kHz | 5.5 and 7.5 dB | nothing fits | | |

- Exactly one rung can be added below rung 7: Codec2 700C at SF12 / 500 kHz.
  It is the only Codec2 mode that fits there.
- The rates between 1600 and 700 (1400, 1300, 1200) reach no more sensitive
  setting than 1600 does. At SF11 / 500 kHz they only shorten the packet.
- Below 500 kHz: SF11 / 250 kHz carries 700C at the same datasheet level as
  SF12 / 500 kHz with a longer packet (781 / 800 ms), and nothing fits at
  SF12. Decision 1 also left those bandwidths out for the band rules.
- Rungs 5 and 6 at 500 kHz would be Opus 6K at SF9 (214 B, 267 / 280 ms;
  today 149 / 160 ms) and Codec2 3200 at SF10 (140 B, 329 / 340 ms; today
  226 / 240 ms).

**What a 500 kHz rung costs:**

1. The rendezvous setting. The announce must reach as far as the slowest
   rung. With the selected two-byte announce, SF12 / 500 kHz takes
   166 ms on air at the start of every over, up from 104 ms today.
2. The SNR scale. A reading taken at 500 kHz is about 3 dB higher than one
   at 1000 kHz for the same signal. Readings must be put on one scale before
   they are compared with the threshold of a rung at the other bandwidth.
   Measure the offset; do not assume 3 dB. Review: convert where the reading
   is recorded (`record_packet()`), not only in the policy. The announce's
   reading is also the one that gates the early frames of the first packet
   (`rx_previous`, used by `below_limit()` in `service_packet()`), so an
   unconverted 500 kHz announce would loosen that gate by about 3 dB on
   every 1000 kHz rung.
3. The guard time. The 10 ms guard was measured for a change of SF alone.
4. Delay. A rung 8 packet carries 640 ms of audio, twice rung 7.
5. Codec2 700C is not in the build. `cmake/codec2.cmake` enables 1600 and
   3200 only; 700C needs `newamp1.c`, its codebooks, heap and CPU time,
   none of them measured on the board.
6. Both stations need the new firmware: the rendezvous setting changes, so
   give the header check a new seed (format version 3). Rung ID 8 fits the
   4-bit field.
7. Review: the receiver gives up too soon on rung 8. After an announce it
   allows a fixed 1,000 ms for the first stream bytes (`rx_deadline` in
   `receive_announce()`); the deadline follows the rung only once bytes have
   arrived (`arm_receive_timeout()`). On rung 8 the first packet's bytes
   arrive about 710 ms after the announce. If that packet is lost, the next
   arrives at about 1,350 ms and the receiver has already returned to
   listening, so the whole over is lost. Rung 7 survives a lost first packet
   today, with arrivals at about 380 and 700 ms.
8. Review: pinned rung 0 queues more at the start. The stream cannot begin
   until the announce and the guard are over, 217 ms with a 3-byte announce.
   By then Opus 64K has filled up to about 1,700 of the 2,048 bytes of
   `tx_queue`. It fits, with little to spare.

**A shorter announce.** The announce is the 3-byte header of 4.3: rung ID
and request to the peer in byte 0, the announce flag in byte 1 (its sequence
number is always 0) and the CRC-8 in byte 2. On air it is 12.25 symbols of
preamble, the 8-symbol block every LoRa packet starts with, and one more
block of 5 symbols. At SF12 with an explicit header that first block has
room for 2 payload bytes, so the third byte alone costs the 5 symbols:

| rendezvous setting | 3 bytes (today) | 2 bytes |
|---|---:|---:|
| SF12 / 1000 kHz | 104 ms | 83 ms |
| SF12 / 500 kHz | 207 ms | 166 ms |

A 2-byte announce holds the rung ID and request in byte 0 and a CRC-8 in
byte 1. Byte 1 of today's announce carries no information: an announce is
then told from a stream or end packet by its length, and its check gets its
own seed. The saving exists because the LoRa CRC is off in ADR; with it on,
2 bytes would cost the same as 3.

Review: the shorter announce has a weaker check. Today
`adr_header_decode()` also requires byte 1 of an announce to read
"announce, not end, sequence 0", which adds 8 known bits to the CRC-8. A
damaged announce that passes the LoRa header is then accepted about once in
100,000; with 2 bytes it is about once in 450 (1 in 256 for the CRC, times
9 valid rung IDs of 16). Each one costs an over on the wrong rung.
The owner chose the two-byte format for the trial.
The checks for an announce inside a stream (`accept_header()` and
`service_packet()`) test the announce flag today and must test the length
too.

No payload change makes it shorter than that. An
implicit LoRa header gives the same time on air for up to 5 bytes, but the
receiver would have to change header mode between the rendezvous setting
and the rung. A preamble under 8 symbols is against the datasheet's advice
for SF12 (section 9.2.1 there).

The announce is keyed at the same moment as audio capture starts
(`begin_tx()`), so it runs while the first packet fills. It delays the
stream only on rungs whose first packet is ready before the announce and
the 10 ms guard are over: today rungs 1 and 2 (40 ms of audio per packet)
and, a little, rung 3 (80 ms). With the rendezvous setting at SF12 /
500 kHz, rungs 1 to 5 would wait. This is read from the code, not measured.

**Options, for decision 11:**

- **A. Add rung 8 only** (Codec2 700C at SF12 / 500 kHz) and leave rungs 0 to
  7 at 1000 kHz. Recommended if item 1 measures a gain worth the costs
  above: 2.5 to 4.5 dB is expected.
- **B. A, and move rung 7** (and then 6 and 5) to 500 kHz. Only if item 1 of
  the work shows 1 dB or more on these boards, because each moved rung gets
  a longer packet.
- **C. No change.**

Work:

1. Measure first. Add measurement profiles (`I`) for full-length packets at
   SF11 / 500 kHz (100 B) and SF12 / 500 kHz (68 B). On the cabled bench, in
   one session and in both directions, find the LDA setting and the median
   SNR at 1 % packet error for those two and for rung 7, in 200-packet
   cells as in 9.7. The LDA difference is the gain; it decides option A as
   well as option B. If option B is wanted, add SF9 / 500 kHz (214 B)
   against rung 5 and SF10 / 500 kHz (140 B) against rung 6.
   - Range: the rung 8 cells will lie at about 33 to 37 dB on the LDA, beyond
     the 0 to 32 dB that phase 3 fixed for the bench. The radiated loss of
     118 dB (section 5) still leaves about 60 dB over the cabled path.
     Record the new range.
   - SNR offset between the bandwidths: measure it at a weak level, not at
     the strong reference. Readings are compressed near the top (3.3,
     finding 2; in 9.7 the reading falls about 24.5 dB over 26.6 dB of
     attenuation from LDA 0 dB), and a 500 kHz reading sits higher still.
     Alternate SF12 / 1000 kHz and SF12 / 500 kHz at the same LDA setting,
     at several settings where SF12 / 1000 kHz reads −10 to −20 dB.
2. Codec2 700C: add it to the build and to the loopback sequence, and
   measure heap, stack and worst encode plus decode time as in phase 1. The
   owner listens to it against Codec2 1600 in loopback, with and without
   Codec2's 700C equaliser and post filter (`codec2_700c_eq()`,
   `codec2_700c_post_filter()`). Codec2 returns 4 bytes per 28-bit frame, so
   the 14-frame packet needs its own bit packing; start with 16 frames of
   4 bytes.
   Complete. Board A ran both local profiles under the 24 ms budget with
   a 72 KiB libc heap and the original 40 KiB main stack. The owner
   preferred 700C with both options enabled over 700C with both disabled.
   [Loopback results](docs/adr_700c_loopback.md)
3. Give each rung its bandwidth (a field of `struct adr_rung`; `ADR_BW_KHZ`
   goes), add rung 8, move the rendezvous setting and shorten the announce
   to 2 bytes. Put every SNR reading on the 1000 kHz scale in
   `record_packet()`, store the rung 8 threshold on that scale, and keep the
   raw reading and its bandwidth in the packet trace for calibration.
   Calibrate the rung 8 threshold as in 9.7.
4. Make the deadline after an announce follow the rung's packet length, as
   `arm_receive_timeout()` does, so that a lost first packet does not end
   the over on any rung.
5. Measure the guard time for a change of bandwidth with the logic analyzer,
   as in phase 2. Complete, with the 10 ms guard retained.
6. Host simulation: the radio model needs the bandwidth of each setting.
   Add a sweep that reaches rung 8 and returns, and a case that drops the
   first stream packet of a rung 8 over. Check that malformed and
   wrong-length announces leave the receiver listening for the next
   valid announce.

*Exit:* the measured gain of rung 8 over rung 7 is recorded per direction.
With the attenuator swept from strong to weak and back, the conversation
reaches rung 8 and returns with audio in every over. No frame is lost at
the start of an over on any rung with the new rendezvous setting, pinned
rung 0 included, and `tx_queue_peak` and `overflow` are recorded for it. A
rung 8 over whose first stream packet is lost plays the rest. The early-frame
gate on rungs 3 to 7 mutes and passes as in 9.2 at the cells nearest 1 %.
Rungs 1 to 7 keep their 9.7 thresholds within 0.5 dB. The host ADR tests and
the nine fixed rates pass.

**Later option, not for now.** If a 166 or 207 ms announce on every over
proves too long, the side detectors of decision 2 could let an idle
receiver listen at SF8, SF10 and SF12 on 500 kHz at once; the driver's
limits allow that combination (3.2). Fast rungs could then announce in 13
to 52 ms. It is untested on the chip.

### 9.9 Preamble length on rungs 0 and 1

Found on 2026-12-07 while reading the datasheet for 9.8; not tested. The
datasheet (section 9.2.1) advises a preamble of at least 12 symbols for SF5
and SF6 and 8 symbols for the other spreading factors. The firmware uses 8
symbols on every rung and fixed rate (`radio_lr20xx.c`), so rung 0 (SF5),
rung 1 (SF6) and the fixed 64K and 96K rates are below that advice. Four more
symbols cost 0.13 ms per packet at SF5 and 0.26 ms at SF6. No measured
fault is attributed to the short preamble: the rung 0 difference between
the directions in 9.4 shrank when the shields were exchanged
(`results/lr2021_shield_swap_sensitivity.md`). It is a cheap check, not a
known defect.

Work: set 12 symbols on rungs 0 and 1 on both stations and repeat the
rung 0 and rung 1 cells of 9.7 in both directions. Keep the change if the
level at 1 % packet error improves. The fixed rates must stay compatible
with the FreeRTOS firmware (point 3 of section 1), so leave them at 8
symbols unless the owner decides otherwise.

**Bench result.** The paired sweep and repeats used 8,400 numbered
packets at sensitivity settings. At 1% PER, the 12-symbol preamble
changed tolerable attenuation by +0.13 dB A → B and −0.02 dB B → A
on rung 0, and by −0.13 and −0.10 dB on rung 1. The measured changes
showed no consistent benefit, so the firmware keeps 8 symbols on
both rungs. [Preamble measurements](docs/adr_fast_rung_preamble.md)
