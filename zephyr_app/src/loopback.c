/* Local 48 kHz microphone → codec → headphones test. Runs on the main thread. */
#include <string.h>

#include "app.h"
#include "audio_pcm.h"
#include "codec2.h"
#include "codec2_fdmdv.h"
#include "loopback.h"

#define NO_CODEC2 (-1)
#define PLAYBACK_QUEUE_BLOCKS 8
#define START_BLOCKS 4
#define MAX_CODEC2_SAMPLES 320
#define TRANSITION_SAMPLES (AUDIO_RATE_HZ / 200)

static const struct loopback_profile {
	const char *name;
	int opus_mode;
	int codec2_mode;
	unsigned frame_ms;
	unsigned frame_bytes;
	int complexity;
} profiles[] = {
	{ "Opus 64K", OPUS_WRAPPER_MODE_64K, NO_CODEC2, 60, 480, 2 },
	{ "Opus 48K", OPUS_WRAPPER_MODE_48K, NO_CODEC2, 40, 240, 5 },
	{ "Opus 24K", OPUS_WRAPPER_MODE_24K, NO_CODEC2, 40, 120, 3 },
	{ "Opus 16K", OPUS_WRAPPER_MODE_16K, NO_CODEC2, 40, 80,  3 },
	{ "Opus 12K", OPUS_WRAPPER_MODE_12K, NO_CODEC2, 40, 60,  3 },
	{ "Opus 6K",  OPUS_WRAPPER_MODE_6K,  NO_CODEC2, 40, 30,  5 },
	{ "Codec2 3200", 0, CODEC2_MODE_3200, 20, 8, 0 },
	{ "Codec2 1600", 0, CODEC2_MODE_1600, 40, 8, 0 },
};

static struct {
	const struct loopback_profile *profile;
	struct OPUS_WRAPPER *opus;
	struct CODEC2 *codec2;
	int saved_mode;
	int saved_frame_ms;
	int saved_complexity;
	unsigned captured;
	unsigned read_block;
	unsigned queued_blocks;
	bool playing;
	bool next_pending;
	bool crossfade;
	int16_t last_sample;
	unsigned frames;
	unsigned encode_max_us;
	unsigned decode_max_us;
	unsigned total_max_us;
	unsigned input_overruns;
	unsigned output_starves;
	unsigned discarded_frames;
} state;

static int16_t input[FDMDV_OS_TAPS_48K + OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
static int16_t output[OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
static int16_t codec_pcm[FDMDV_OS_TAPS_48_8K + MAX_CODEC2_SAMPLES];
static int16_t audio_queue[PLAYBACK_QUEUE_BLOCKS][AUDIO_BLOCK_FRAMES];
static uint8_t packet[OPUS_WRAPPER_MAX_FRAME_BYTES];

struct loopback_report {
	const struct loopback_profile *profile;
	unsigned frames;
	unsigned encode_max_us;
	unsigned decode_max_us;
	unsigned total_max_us;
	unsigned input_overruns;
	unsigned output_starves;
	unsigned discarded_frames;
};

K_MSGQ_DEFINE(loopback_reports, sizeof(struct loopback_report), 4, sizeof(void *));

static void report_thread(void *p1, void *p2, void *p3)
{
	struct loopback_report report;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	for (;;) {
		k_msgq_get(&loopback_reports, &report, K_FOREVER);
		printf("Loopback %s: frames=%u encode_max=%u us decode_max=%u us total_max=%u/%u us input_overruns=%u speaker_starves=%u discarded=%u\r\n",
		       report.profile->name, report.frames, report.encode_max_us,
		       report.decode_max_us, report.total_max_us, report.profile->frame_ms * 600,
		       report.input_overruns, report.output_starves, report.discarded_frames);
	}
}

K_THREAD_DEFINE(loopback_report_thread, 1536, report_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(UI_THREAD_PRIO + 1), 0, 0);

static void print_stats(void)
{
	const struct loopback_report report = {
		.profile = state.profile,
		.frames = state.frames,
		.encode_max_us = state.encode_max_us,
		.decode_max_us = state.decode_max_us,
		.total_max_us = state.total_max_us,
		.input_overruns = state.input_overruns,
		.output_starves = state.output_starves,
		.discarded_frames = state.discarded_frames,
	};

	k_msgq_put(&loopback_reports, &report, K_NO_WAIT);
}

static bool select_profile(const struct loopback_profile *profile)
{
	bool from_codec2 = state.codec2 != NULL;

	if (from_codec2) {
		codec2_destroy(state.codec2);
		state.codec2 = NULL;
	}
	if (profile->codec2_mode == NO_CODEC2) {
		if (opus_wrapper_set_profile(state.opus, profile->opus_mode, profile->frame_ms) != 0) {
			return false;
		}
		opus_wrapper_set_complexity(state.opus, profile->complexity);
		if (state.profile == NULL || from_codec2) {
			opus_wrapper_reset_encoder(state.opus);
			opus_wrapper_reset_decoder(state.opus);
		}
	} else {
		state.codec2 = codec2_create(profile->codec2_mode);
		if (state.codec2 == NULL) {
			return false;
		}
		memset(input, 0, FDMDV_OS_TAPS_48K * sizeof(int16_t));
		memset(codec_pcm, 0, FDMDV_OS_TAPS_48_8K * sizeof(int16_t));
	}
	state.crossfade = state.profile != NULL;
	state.profile = profile;
	state.frames = 0;
	state.encode_max_us = 0;
	state.decode_max_us = 0;
	state.total_max_us = 0;
	state.input_overruns = 0;
	state.output_starves = 0;
	state.discarded_frames = 0;
	printf("Loopback profile %s, %u ms\r\n", profile->name, profile->frame_ms);
	return true;
}

bool loopback_start(struct OPUS_WRAPPER *opus)
{
	memset(&state, 0, sizeof(state));
	state.opus = opus;
	state.saved_mode = opus_wrapper_get_mode(opus);
	state.saved_frame_ms = opus_wrapper_get_frame_ms(opus);
	state.saved_complexity = opus_wrapper_get_complexity(opus);
	if (!select_profile(profiles)) {
		return false;
	}
	audio_in_flush();
	audio_out_flush();
	return true;
}

bool loopback_active(void)
{
	return state.profile != NULL;
}

void loopback_stop(void)
{
	print_stats();
	if (state.codec2 != NULL) {
		codec2_destroy(state.codec2);
		state.codec2 = NULL;
	}
	opus_wrapper_set_profile(state.opus, state.saved_mode, state.saved_frame_ms);
	opus_wrapper_set_complexity(state.opus, state.saved_complexity);
	state.profile = NULL;
	memset(audio_out_buffer(), 0, 2 * AUDIO_BLOCK_FRAMES * 2 * sizeof(int16_t));
	printf("Loopback off\r\n");
}

void loopback_next(void)
{
	if (loopback_active()) {
		state.next_pending = true;
	}
}

static int encode_frame(int16_t *pcm)
{
	if (state.codec2 == NULL) {
		return opus_wrapper_encode(state.opus, pcm, packet);
	}
	int samples = codec2_samples_per_frame(state.codec2);
	int16_t *narrowband = &codec_pcm[FDMDV_OS_TAPS_48_8K];

	fdmdv_48_to_8_short(narrowband, pcm, samples);
	codec2_encode(state.codec2, packet, narrowband);
	return codec2_bytes_per_frame(state.codec2);
}

static int decode_frame(int bytes)
{
	if (state.codec2 == NULL) {
		return opus_wrapper_decode(state.opus, packet, bytes, output);
	}
	int samples = codec2_samples_per_frame(state.codec2);
	int16_t *narrowband = &codec_pcm[FDMDV_OS_TAPS_48_8K];

	codec2_decode(state.codec2, narrowband, packet);
	fdmdv_8_to_48_short(output, narrowband, samples);
	return samples * FDMDV_OS_48;
}

static void queue_frame(unsigned samples, bool valid)
{
	unsigned blocks = samples / AUDIO_BLOCK_FRAMES;

	if (PLAYBACK_QUEUE_BLOCKS - state.queued_blocks < blocks) {
		state.discarded_frames++;
		return;
	}
	if (!valid) {
		memset(output, 0, samples * sizeof(output[0]));
		state.discarded_frames++;
	}
	if (state.crossfade) {
		for (int i = 0; i < TRANSITION_SAMPLES; i++) {
			output[i] = (state.last_sample * (TRANSITION_SAMPLES - i) +
				     output[i] * i) / TRANSITION_SAMPLES;
		}
		state.crossfade = false;
	}
	state.last_sample = output[samples - 1];
	for (unsigned b = 0; b < blocks; b++) {
		unsigned write_block = (state.read_block + state.queued_blocks) % PLAYBACK_QUEUE_BLOCKS;

		memcpy(audio_queue[write_block], &output[b * AUDIO_BLOCK_FRAMES],
		       sizeof(audio_queue[0]));
		state.queued_blocks++;
	}
}

static void service_speaker(void)
{
	int16_t *out = audio_out_poll();

	if (out == NULL) {
		return;
	}
	if (state.queued_blocks >= START_BLOCKS) {
		state.playing = true;
	}
	if (state.playing && state.queued_blocks > 0) {
		audio_play_mono_block(out, audio_queue[state.read_block]);
		state.read_block = (state.read_block + 1) % PLAYBACK_QUEUE_BLOCKS;
		state.queued_blocks--;
	} else {
		if (state.playing) {
			state.output_starves++;
			state.playing = false;
		}
		memset(out, 0, 2 * AUDIO_BLOCK_FRAMES * sizeof(int16_t));
	}
}

void loopback_service(void)
{
	bool overrun;
	const int16_t *in;
	int16_t *pcm = &input[FDMDV_OS_TAPS_48K];
	unsigned samples = AUDIO_RATE_HZ * state.profile->frame_ms / 1000;

	service_speaker();
	in = audio_in_wait(K_NO_WAIT, &overrun);
	if (in == NULL) {
		return;
	}
	state.input_overruns += overrun;
	audio_downmix_block(&pcm[state.captured], in, micRightEn, micLeftEn);
	state.captured += AUDIO_BLOCK_FRAMES;
	if (state.captured < samples) {
		return;
	}
	state.captured = 0;

	uint32_t start = k_cycle_get_32();
	int bytes = encode_frame(pcm);
	uint32_t encoded = k_cycle_get_32();
	int decoded = bytes == (int)state.profile->frame_bytes ? decode_frame(bytes) : -1;
	uint32_t end = k_cycle_get_32();

	state.encode_max_us = MAX(state.encode_max_us, k_cyc_to_us_ceil32(encoded - start));
	state.decode_max_us = MAX(state.decode_max_us, k_cyc_to_us_ceil32(end - encoded));
	state.total_max_us = MAX(state.total_max_us, k_cyc_to_us_ceil32(end - start));
	queue_frame(samples, decoded == (int)samples);
	service_speaker();

	state.frames++;
	if (state.next_pending || state.frames % (1000 / state.profile->frame_ms) == 0) {
		print_stats();
	}
	if (state.next_pending) {
		unsigned next = (state.profile - profiles + 1) % ARRAY_SIZE(profiles);

		state.next_pending = false;
		if (!select_profile(&profiles[next])) {
			printf("Loopback profile unavailable: %s\r\n", profiles[next].name);
			loopback_stop();
		}
	}
}
