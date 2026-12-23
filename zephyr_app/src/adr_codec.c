#include "adr_codec.h"

#include <string.h>

#include "audio.h"
#include "codec2.h"
#include "codec2_resample.h"
#include "opus_wrapper.h"

#if defined(__ZEPHYR__) && (defined(CONFIG_APP_ADR) || defined(CONFIG_APP_CODEC2_700C_LOOPBACK))
_Static_assert(CONFIG_COMMON_LIBC_MALLOC_ARENA_SIZE >= 73728,
	       "Codec2 700C requires at least a 72 KiB libc heap");
#endif

_Static_assert(ADR_INPUT_HISTORY == FDMDV_OS_TAPS_48K, "Codec2 input history");
_Static_assert(ADR_CODEC2_HISTORY == FDMDV_OS_TAPS_48_8K, "Codec2 output history");

bool adr_codec_open(struct adr_codec *codec, struct OPUS_WRAPPER *opus,
		    const struct adr_rung *rung, bool reset)
{
	bool from_codec2 = codec->codec2 != NULL;

	adr_codec_close(codec);
	codec->opus = opus;
	if (rung->codec2_mode == ADR_NO_CODEC2) {
		if (reset || from_codec2) {
			opus_wrapper_reset_encoder(opus);
			opus_wrapper_reset_decoder(opus);
		}
		if (opus_wrapper_set_profile(opus, rung->opus_mode, rung->frame_ms) != 0 ||
		    opus_wrapper_set_max_bandwidth(opus, rung->opus_max_bandwidth) != 0 ||
		    opus_wrapper_set_complexity(opus, rung->complexity) != 0) {
			return false;
		}
	} else {
		codec->codec2 = codec2_create(rung->codec2_mode);
		if (codec->codec2 == NULL) {
			return false;
		}
#if defined(CONFIG_APP_ADR) || defined(CONFIG_APP_CODEC2_700C_LOOPBACK)
		if (rung->codec2_mode == CODEC2_MODE_700C) {
			codec2_700c_eq(codec->codec2, true);
			codec2_700c_post_filter(codec->codec2, true);
		}
#endif
		memset(codec->narrow, 0, sizeof(codec->narrow));
	}
	codec->rung = rung;
	return true;
}

void adr_codec_close(struct adr_codec *codec)
{
	if (codec->codec2 != NULL) {
		codec2_destroy(codec->codec2);
		codec->codec2 = NULL;
	}
	codec->rung = NULL;
}

int adr_codec_encode(struct adr_codec *codec, int16_t *pcm, uint8_t *bytes)
{
	if (codec->codec2 == NULL) {
		return opus_wrapper_encode(codec->opus, pcm, bytes);
	}
	int samples = codec2_samples_per_frame(codec->codec2);
	int16_t *narrow = &codec->narrow[ADR_CODEC2_HISTORY];

	fdmdv_48_to_8_short(narrow, pcm, samples);
	codec2_encode(codec->codec2, bytes, narrow);
	return codec2_bytes_per_frame(codec->codec2);
}

int adr_codec_decode(struct adr_codec *codec, const uint8_t *bytes, int16_t *pcm)
{
	if (codec->codec2 == NULL) {
		return bytes ? opus_wrapper_decode(codec->opus, bytes, codec->rung->frame_bytes, pcm) :
			       opus_wrapper_decode_plc(codec->opus, pcm);
	}
	int samples = codec2_samples_per_frame(codec->codec2);
	int16_t *narrow = &codec->narrow[ADR_CODEC2_HISTORY];

	if (bytes != NULL) {
		codec2_decode(codec->codec2, narrow, bytes);
	} else {
		/* These Codec2 modes do not expose packet-loss concealment. */
		memset(narrow, 0, samples * sizeof(narrow[0]));
	}
	fdmdv_8_to_48_short(pcm, narrow, samples);
	return samples * FDMDV_OS_48;
}
