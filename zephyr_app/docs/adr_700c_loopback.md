# Codec2 700C loopback on STM32F746

Section 9.8 item 2, 2026-12-07. Board A ran microphone-to-headphone
loopback at 48 kHz, with the existing 48-to-8 kHz and 8-to-48 kHz
converters. Codec2 1600 and 700C both ran on 40 ms frames. The 700C
encoder produces 28 bits in four bytes. The two 700C profiles toggle
the encoder equalizer and decoder post-filter together.

## Timing and memory

The table uses the corresponding 275-frame console reports, before
the stack diagnostic. The combined peak is the largest encode plus
decode time measured on a single frame, including sample-rate conversion.
The timing budget is 24 ms, 60% of the frame period.

| Profile | Encode peak | Decode peak | Combined peak | Input overruns / playback underruns / discards |
|---|---:|---:|---:|---:|
| Codec2 1600 | 6.768 ms | 6.400 ms | 13.120 ms | 0 / 0 / 0 |
| Codec2 700C, EQ and post-filter off | 9.687 ms | 4.142 ms | 13.698 ms | 0 / 0 / 0 |
| Codec2 700C, EQ and post-filter on | 9.678 ms | 4.447 ms | 14.090 ms | 0 / 0 / 0 |

The main stack high-water mark was 29,304 of 40,960 bytes across the
sequence. The `K` stack diagnostic itself caused input overruns when
issued during capture. The timing rows were captured before that command.

Temporary Zephyr libc heap instrumentation measured 64,384 bytes
allocated during Codec2 1600 and 66,976 during either 700C profile.
The total heap allocation peaked at 67,232 bytes in the 700C run.
The 72 KiB arena had 6,656 bytes free between 700C frames. The initial
64 KiB arena had only 1,064 bytes free at 1600 and faulted on the first
700C frame. Raising only the stack to 56 KiB reproduced the fault.
The 72 KiB arena ran all three profiles with the original 40 KiB stack.

The opt-in build used 623,064 bytes of flash and 246,640 bytes of
internal RAM. The standard build used 535,028 bytes of flash and
238,448 bytes of internal RAM. Both builds succeeded, and all nine
fixed rates passed the two-station host simulation.
After flashing the opt-in image without instrumentation, Board A ran
50 frames of each profile with zero audio errors. It returned to
idle fixed 64K on PA row 8.

## Listening

The comparison uses Codec2 1600 as the reference, followed by 700C
with the equalizer and post-filter off and then on. The owner heard
clear speech with no clicks or gaps on the 1600 reference.
They described 700C with both options off as more compressed than
1600 and preferred 700C with both options on to the preceding clip.
Console capture overruns, playback underruns and discards stayed at
zero during all three clips. Across the timing and listening runs,
the highest combined peaks were 13.247 ms for 1600, 14.338 ms for
700C with both options off and 14.090 ms with both on.
