/*
 * Audio front end: WM8994 codec on SAI2, driven by ST's BSP on top of the
 * STM32 HAL, with circular DMA in both directions.
 *
 * Each direction has one DMA buffer of two 20 ms stereo blocks.
 * The DMA half/complete interrupts tell
 * which block has just been filled (microphone) or played (speaker).
 */
#ifndef AUDIO_H
#define AUDIO_H

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/kernel.h>

#define AUDIO_RATE_HZ 48000
#define AUDIO_BLOCK_MS 20
#define AUDIO_BLOCK_FRAMES (AUDIO_RATE_HZ * AUDIO_BLOCK_MS / 1000)
#define AUDIO_MAX_BLOCK_FRAMES AUDIO_BLOCK_FRAMES

/* Bring the codec output up muted, so the speaker does not float while the
 * rate is being selected. */
int audio_early_init(void);

/* Start capture and playback at rate_hz with blocks of block_frames stereo
 * frames.  Returns 0 on success. */
int audio_start(uint32_t rate_hz, unsigned block_frames);

unsigned audio_block_frames(void);
uint32_t audio_rate_hz(void);

/* Microphone: wait for the next captured block (stereo interleaved).
 * *overrun is set when a second block completed before this one was taken. */
const int16_t *audio_in_wait(k_timeout_t timeout, bool *overrun);
void audio_in_flush(void);

/* Speaker: wait for a block that has just been played and may be refilled.
 * audio_out_poll() is the non-blocking form. */
int16_t *audio_out_wait(k_timeout_t timeout);
int16_t *audio_out_poll(void);
void audio_out_flush(void);
/* Both blocks, for tones that have to start right away. */
int16_t *audio_out_buffer(void);
/* Speaker DMA events that found the previous one still unserviced. */
uint32_t audio_out_overruns(bool reset);

int audio_set_mic_gain(uint8_t gain);    /* 0..100 */
int audio_set_volume(uint8_t volume);    /* 0..100 */
uint8_t audio_get_mic_gain(void);
uint8_t audio_get_volume(void);

#endif /* AUDIO_H */
