# Opus over LoRa transceiver on Zephyr

Zephyr port of `lora_transceiver` (STM32F746G-Discovery + LR2021 shield). The
FreeRTOS firmware in the rest of this repository is untouched and still builds.

In fixed-rate mode the air format matches the FreeRTOS firmware (917.6 MHz, sync
word 0x12, CR 4/5, 8-symbol preamble, explicit header, no CRC, constant-size
Opus frames packed into packets), so the two firmwares interoperate, with one
exception: a transmission now ends with a *short* packet holding the frames that
were left over, where the FreeRTOS firmware sent a full-length packet it could
not fill.

## Build and flash

    west build -b stm32f746g_disco zephyr_app                               # LoRa
    west build -b stm32f746g_disco zephyr_app -- -DCONFIG_APP_MODEM_FSK=y   # FSK
    west build -b stm32f746g_disco zephyr_app -- -DOPUS_DIR=$HOME/src/opus  # other Opus tree

Copy `build/zephyr/zephyr.bin` to the `DIS_F746NG` drive, or `west flash`
(`--runner openocd` if STM32CubeProgrammer is not installed). Console: ST-Link
virtual COM port, 115200 8N1.

Other options (`Kconfig`): `CONFIG_APP_RF_FREQ_HZ`, `CONFIG_APP_TX_DBM`,
`CONFIG_APP_OPUS_SPEED_OPTIMIZATIONS`, `CONFIG_APP_CODEC_STACK_SIZE`.

For a two-board bench, set `CONFIG_APP_BOARD_LABEL="Board A"` or
`CONFIG_APP_BOARD_LABEL="Board B"` in each image's Kconfig fragment. The
label appears on the rate menu, on the radio screen and in the boot banner.

libopus is built from the `opus/` submodule; the file lists are read from the
`*_sources.mk` files that ship with Opus, so a newer checkout needs no edits
here.

## Wiring (Arduino header, as before)

| LR2021 | pin       | LR2021 | pin       |
|--------|-----------|--------|-----------|
| SCK    | D13 / PI1 | NSS    | D7 / PI3  |
| MISO   | D12 / PB14| NRESET | A0 / PA0  |
| MOSI   | D11 / PB15| DIO8   | A1 / PF10 |
|        |           | BUSY   | D3 / PB4  |

## Use

Pick the Opus rate on the touch screen or send `0`..`8` on the console. PTT is
the blue button, or `t` / `r` on the console. The single-key console commands
are those of the FreeRTOS firmware (any other key lists them). `?` prints
test counts and the last packet's reception metrics. `K` prints thread stack
usage. The repository's `test_radio_link.sh` runs all nine fixed rates and
accepts `TX_DEV` and `RX_DEV` overrides for the ST-Link by-id paths.

### Startup spectral scan

Before selecting a rate, tap **SCAN** or send `X` on the console. This
receive-only scan shows signal and noise power in dBm on channels 0–23,
from 903.6 to 926.6 MHz in 1 MHz steps. Use the LR2021 shield's **sub-GHz**
RF port for an antenna or a conducted measurement in this band.

The radio takes 64 RSSI samples through a 1111 kHz receive filter at
each channel centre. Each bar averages the latest four sweeps in linear
power. The peak tick holds the highest single-sweep reading since the
scan opened or since **CLR** (`C`). A full sweep took about 69 ms on
the bench.

Bar colours show the rise above the quietest channel in the current
sweep display. Green means less than 1 dB above it, amber means 1–3 dB,
and red means more than 3 dB. The quietest channel can still contain
interference. The current operating channel is outlined. Select a bar
by tapping it or stepping with console `[` and `]` to see its frequency,
average, peak, and rise above the quietest bar.

**USE** (`U`) sets the selected channel for this session and returns to
the rate menu. **BACK** (`X`) returns with the current channel.
`CONFIG_APP_CHANNEL_SCAN` controls whether the startup scan is
available. [Bench measurements and CSVs](docs/channel_scan_bench.md)

### Operating channel

Use the channel UP/DOWN buttons on the radio screen, or `[` to step down
and `]` to step up on the console. Channels 0–23 span 903.6–926.6 MHz
in 1 MHz steps. Set both stations to the same channel while idle. The
setting works in fixed-rate and ADR modes and resets to
`CONFIG_APP_RF_FREQ_HZ` at boot (917.6 MHz, channel 14, by default).
From an off-grid boot frequency, the first step selects the nearest
channel in the chosen direction. Steps stop at the ends of the grid.

The optional `CONFIG_APP_CHANNEL_SCAN_BENCH` build adds diagnostic
captures (`D` for 1111 kHz and `d` for 111 kHz) and a conducted-test
carrier. On the cabled transmitting board, enter idle ADR at PA row 8
with `CONFIG_APP_TX_DBM` at −5 dBm or lower. `+` and `-` adjust the
carrier offset in 100 kHz steps. `=` resets it. `Y` toggles the carrier,
`r` stops it, and the carrier stops automatically after 15 seconds.

### Local codec loopback

Select any fixed rate to start the audio. With headphones attached, use
`L` to start local microphone-to-headphone loopback. Press `n` to advance
at the next frame boundary or `L` again to return to receive. The sequence
is Opus 64K, 48K, 24K, 16K, 12K, 6K, then Codec2 3200 and 1600.
The 24K, 16K and 12K entries each have a second, wider profile immediately
after them for a listening comparison.
The console reports peak encode, decode and combined times, along with
DMA capture overruns, empty playback blocks and discarded frames.

Build with `-DCONFIG_APP_CODEC2_700C_LOOPBACK=y` to append two local
Codec2 700C profiles after 1600. The entries switch the equalizer and
post-filter off and on together. Builds with ADR or 700C loopback use a
72 KiB libc heap for Codec2's extra FFT plans and working memory.

The audio hardware uses 48 kHz, 20 ms stereo DMA blocks. The loopback
and fixed-rate streams assemble codec frames from those blocks.

## Structure

| file | role |
|------|------|
| `src/main.c` | rate selection, radio and FIFO set-up |
| `src/stream.c` | transmit pipeline (encoder thread), receive pipeline, main loop |
| `src/console.c` | UART console and command set |
| `src/ui.c` | LVGL touch screen (own thread) |
| `src/audio.c`, `src/audio_io.c` | ST BSP audio (WM8994, SAI2, DMA) on Zephyr |
| `src/radio/lr20xx_hal_zephyr.c` | Semtech HAL on Zephyr SPI/GPIO, DIO8 interrupt, radio thread |
| `src/radio/radio*.c`, `lr20xx.c` | radio layer, forked from `lr20xx_hal/` and `lr20xx/` |

Threads: radio (priority 1) > main (4: commands, PTT, receive and decode) >
encoder (5) > UI (9). Everything that talks to the LR2021 holds the radio lock.

Memory: audio DMA buffers are in DTCM (not cached), the LTDC frame buffer and
the LVGL heap and draw buffer in the SDRAM, the rest in internal RAM.

## Host simulation

`tests/host_sim` runs the application sources unmodified on Linux: Zephyr
kernel calls are mapped to pthreads, the LR2021 is simulated behind the Semtech
HAL (FIFOs, threshold/overflow/underflow flags, IRQ line, time on air), and two
processes joined by pipes make a two-way link. It checks the streaming logic,
not the hardware drivers.

    cd tests/host_sim
    ./build.sh                # AddressSanitizer + UBSan
    ./matrix.sh 3 T all_      # all 9 rates: a talks, b answers, a talks again
    ./matrix.sh 3 TD dbl_     # same, with both stations keying up at once
    python3 frequency_test.py # off-grid boot, channel limits and busy rejection
    ./build/channel_scan_test # linear average, four-sweep history, peak and CLR
    python3 adr_start_test.py # startup ADR and 16K fallback

See the comments in `run.sh` for the options.

## Adaptive data rate

At the opening screen, tap **ADR** or press `A` to start in adaptive mode.
Choose a numbered rate to start in fixed mode. The radio screen title
shows **ADR** or the fixed Opus rate, alongside the microphone indicators.
Tap the ADR button or press `A` on the console to change modes while idle.
Turning ADR off restores the selected fixed rate, or 16K by default
if you started in ADR (`CONFIG_APP_ADR_FALLBACK_RATE`).
The idle ADR radio listens
on SF12 / 500 kHz. Use the blue button or `t` and `r` to transmit.
A station starts on rung 8 and uses a fresh request from the peer on its
next transmission. The other board follows the announce and returns to
rendezvous at the end of the over. Press `0` through `8` to pin your
transmitted rung, or `U` to return to adaptive selection. `?` prints
ADR counters. Automatic ADR uses rungs 1 through 8, with Opus 48K as its
fastest rate. Pin rung 0 to transmit ADR Opus 64K. With ADR off, all nine
fixed Opus rates remain available. ADR rung 4 uses wideband Opus at 12K.
The fixed-rate 12K mode uses narrowband.

`?` also shows the proposed request to the peer and the last request heard.
The display shows these with the selected transmit rung. Rung selection
can be pinned locally. Each packet carrying audio includes a CRC-8 byte.
The receiver checks it before playing the packet's last frame and
scores a failed check as packet loss. Early frames on packed rungs use the
preceding SNR reading with a gate 1.25 dB below the measured rung threshold.
`?` reports failed payload checks and early frames played from those packets.
`tx_queue_peak` is the peak number of audio bytes queued during the current
or most recent transmission. It resets at the start of each over.
`T` enables known test frames and counts corrupt frames played and intact
frames concealed. Use format v3 firmware on both ADR stations.

### Rate ladder

Rungs 0 to 7 use 1000 kHz. Rung 8 uses 500 kHz. All audio packets use
CR 4/5 and a 3-byte ADR header. Each over starts with a two-byte announce
at SF12 / 500 kHz. Its first byte holds the rung ID and request, followed
by a CRC-8. The receiver converts readings to
the 1000 kHz SNR scale and estimates the 10th percentile of packet SNR over
the over and requests the fastest eligible rung in its next reply. The
margin above the rung's threshold is 3 dB to stay or slow down and 4 dB
to step up. Faster requests also require a complete, loss-free over.

| Rung | SF | BW (kHz) | Codec | Frames per packet | Level at 1 % PER (dBm) | SNR threshold (dB) |
|-----:|---:|---------:|-------|------------------:|-----------------------:|-------------------:|
| 0 | 5 | 1000 | Opus 64 kbit/s | ½ (2 packets) | −108.6 | −1.25 |
| 1 | 6 | 1000 | Opus 48 kbit/s | 1 | −111.9 | −4.75 |
| 2 | 7 | 1000 | Opus 24 kbit/s | 1 | −114.4 | −7.25 |
| 3 | 8 | 1000 | Opus 16 kbit/s | 2 | −117.5 | −10.25 |
| 4 | 9 | 1000 | Opus 12 kbit/s | 4 | −119.7 | −12.75 |
| 5 | 10 | 1000 | Opus 6 kbit/s | 4 | −123.1 | −15.75 |
| 6 | 11 | 1000 | Codec2 3200 | 12 | −125.7 | −18.5 |
| 7 | 12 | 1000 | Codec2 1600 | 8 | −129.2 | −21.75 |
| 8 | 12 | 500 | Codec2 700C | 16 | ≈ −132.7 | −24.25 (provisional) |

The thresholds and levels come from the full-length cabled sweep on
the newer LR2021 shield design (Section 9.7): Board B sent and Board A
received, and the level is −99 dBm, Board A's reading at 0 dB LDA, minus
the LDA setting at 1 % PER. Rung 8 was measured against rung 7 in both
directions in section 9.8. Its level is rung 7's less the 3.46 dB measured
between them in the same direction. Its threshold is on the 1000 kHz SNR
scale: the mean raw 1 % reading at 500 kHz, −21.50 dB, less 2.75 dB.
See [ADR_PLAN.md](ADR_PLAN.md) for the measurements and the Phase 3
values.

[docs/adr_report.html](docs/adr_report.html) is a report on ADR: the ladder
chart, the codec and packet table, sensitivity and thresholds, the rate
policy and audio gate, the version 3 sweep to rung 8 and back, the
held-level and gate follow-up results, calibration notes and the open
items. Open it in a browser: GitHub shows only its source.

### ADR bench measurement

| Key | Action |
|-----|--------|
| `I` | Cycle packet measurement profiles. Profile 0 uses the selected rung. Profiles 1–3 use 16-byte packets at SF8 / 1000 kHz, SF7 / 500 kHz and SF12 / 125 kHz. Profiles 4 and 5 use 100-byte SF11 / 500 kHz and 68-byte SF12 / 500 kHz packets. Profiles 6–8 use SF7, SF8 and SF9 at 125 kHz, with 164, 84 and 44 bytes respectively. |
| `M` | Toggle receive-only packet scoring. Entering clears the counters. Read `?` before leaving. |
| `G` | Send 200 measurement packets, or stop an active burst after its current packet. |
| `J` | Use the same printable `ABC…ZABC…` payload for each packet. For generator replay, calculate loss against the generator's transmitted packet count. |
| `V` | Toggle per-packet trace. The log reports SNR in quarter dB and signal RSSI in half dBm. The trace uses sequence `-1` for an announce and `-2` for a bad ADR header. |
| `P` / `p` | Cycle the bench PA rows in plan section 3.4 or restore row 0. `CONFIG_APP_ADR_BENCH_TX_ROW` selects the boot row. |

For a two-board packet test, set the same profile and rung on both boards,
arm the receiver with `M`, start the burst with `G`, and read `?` at the
receiver after the transmitter reports 200 sent. Check the overflow count
before using the result in a sensitivity sweep.

For conducted CAD measurements, build with
`-DCONFIG_APP_FHSS_CAD_BENCH=y` and boot on PA row 8. While ADR
is idle, `H` enters or leaves the test. The 24 setting keys
`0`–`9` and `a`–`n` encode SF, symbol count, fast CAD and
preamble-only detection in that order. `M` runs 1,000 quiet
sweeps, `N` runs 200, and `S` scans for numbered sync bursts.
`G` and `J` send 100 or 20 bounded bursts on 917.8 MHz with
varying gaps. `?` reads the counters and `X` stops the run.

`tests/host_sim/adr_matrix.py` checks the manual-rung exchanges, PTT release
timing, recovery from lost or corrupt packets, and SNR gating for a sudden
fade. Run `./build.sh` and then `python3 adr_matrix.py` from that directory.
Run `ASAN_OPTIONS=detect_leaks=0 build/adr_policy_test` for the policy
tests and `python3 adr_adaptive.py` for the two-station adaptive scenarios.
See [ADR_PLAN.md](ADR_PLAN.md) for the wire format and later phases.
