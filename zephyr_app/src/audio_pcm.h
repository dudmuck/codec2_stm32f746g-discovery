#ifndef AUDIO_PCM_H
#define AUDIO_PCM_H

#include <stdbool.h>
#include <stdint.h>

#include "audio.h"

static inline void audio_downmix_block(int16_t *mono, const int16_t *stereo,
				       bool right, bool left)
{
	for (unsigned i = 0; i < AUDIO_BLOCK_FRAMES; i++) {
		int sample = (right ? stereo[2 * i] : 0) + (left ? stereo[2 * i + 1] : 0);

		mono[i] = right && left ? sample / 2 : sample;
	}
}

static inline void audio_play_mono_block(int16_t *stereo, const int16_t *mono)
{
	for (unsigned i = 0; i < AUDIO_BLOCK_FRAMES; i++) {
		stereo[2 * i] = mono[i];
		stereo[2 * i + 1] = mono[i];
	}
}

#endif
