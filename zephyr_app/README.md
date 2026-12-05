# Opus over LoRa transceiver on Zephyr

Zephyr port of `lora_transceiver` (STM32F746G-Discovery + LR2021 shield). The
FreeRTOS firmware in the rest of this repository is untouched and still builds.

What goes on the air is the same as with the FreeRTOS firmware (917.6 MHz, sync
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

### Local codec loopback

Select any fixed rate to start the audio. With headphones attached, use
`L` to start local microphone-to-headphone loopback. Press `n` to advance
at the next frame boundary or `L` again to return to receive. The sequence
is Opus 64K, 48K, 24K, 16K, 12K, 6K, then Codec2 3200 and 1600.
The console reports peak encode, decode and combined times, along with
DMA capture overruns, empty playback blocks and discarded frames.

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

See the comments in `run.sh` for the options.

## Manual ADR

The firmware boots in fixed-rate mode. After selecting a rate, press `A`
on both LoRa consoles to enter manual ADR. The idle radio listens on
SF12 / 1000 kHz. Press `0` through `7` to choose the next transmitted rung,
then use the blue button or `t` and `r` to transmit. The other board follows
the announce and returns to rendezvous at the end of the over. `?` prints
ADR counters, and `A` returns an idle station to its fixed rate.

`tests/host_sim/adr_matrix.py` checks the manual-rung exchanges, PTT release
timing, and recovery from lost announces, data packets, bad headers, and end
packets. Run `./build.sh` from that directory before running the matrix.
See [ADR_PLAN.md](ADR_PLAN.md) for the wire format and later phases.
