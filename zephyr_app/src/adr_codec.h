#ifndef ADR_CODEC_H
#define ADR_CODEC_H

#include "adr_format.h"

struct OPUS_WRAPPER;
struct CODEC2;

#define ADR_INPUT_HISTORY 48
#define ADR_CODEC2_HISTORY 8
#define ADR_CODEC2_MAX_SAMPLES 320

/* Only the active half-duplex direction owns a codec context. The shared
 * Opus encoder and decoder still have independent internal state. */
struct adr_codec {
	struct OPUS_WRAPPER *opus;
	struct CODEC2 *codec2;
	const struct adr_rung *rung;
	int16_t narrow[ADR_CODEC2_HISTORY + ADR_CODEC2_MAX_SAMPLES];
};

bool adr_codec_open(struct adr_codec *codec, struct OPUS_WRAPPER *opus,
		    const struct adr_rung *rung, bool reset);
void adr_codec_close(struct adr_codec *codec);
/* pcm has ADR_INPUT_HISTORY preceding samples for the Codec2 resampler. */
int adr_codec_encode(struct adr_codec *codec, int16_t *pcm, uint8_t *bytes);
/* NULL input requests one frame of concealment. */
int adr_codec_decode(struct adr_codec *codec, const uint8_t *bytes, int16_t *pcm);

#endif
