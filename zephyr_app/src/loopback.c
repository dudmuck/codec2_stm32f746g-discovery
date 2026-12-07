/* Local 48 kHz microphone → codec → headphones test. Runs on the main thread. */
#include <string.h>

#include "adr_codec.h"
#include "app.h"
#include "audio_pcm.h"
#include "codec2.h"
#include "loopback.h"
#include "opus.h"

#define PLAYBACK_QUEUE_BLOCKS 8
#define START_BLOCKS 4
#define TRANSITION_SAMPLES (AUDIO_RATE_HZ / 200)

#ifdef CONFIG_APP_CODEC2_700C_LOOPBACK
BUILD_ASSERT(CONFIG_COMMON_LIBC_MALLOC_ARENA_SIZE >= 73728,
	     "Codec2 700C loopback requires at least a 72 KiB libc heap");

static const struct adr_rung codec2_700c = {
	.name = "Codec2 700C",
	.frame_ms = 40,
	.frame_bytes = 4,
	.codec2_mode = CODEC2_MODE_700C,
};
#endif

static const struct {
	const struct adr_rung *profile;
	const char *name;
	int bandwidth;
	int complexity;
	bool codec2_processing;
} sequence[] = {
	{ &adr_ladder[0] }, { &adr_ladder[1] },
	{ &adr_ladder[2], "Opus 24K wideband", OPUS_BANDWIDTH_WIDEBAND, 3 },
	{ &adr_ladder[2], "Opus 24K fullband", OPUS_BANDWIDTH_FULLBAND, 3 },
	{ &adr_ladder[3], "Opus 16K wideband", OPUS_BANDWIDTH_WIDEBAND, 3 },
	{ &adr_ladder[3], "Opus 16K super-wideband", OPUS_BANDWIDTH_SUPERWIDEBAND, 3 },
	{ &adr_ladder[4], "Opus 12K narrowband", OPUS_BANDWIDTH_NARROWBAND, 3 },
	{ &adr_ladder[4], "Opus 12K wideband", OPUS_BANDWIDTH_WIDEBAND, 3 },
	{ &adr_ladder[5] }, { &adr_ladder[6] }, { &adr_ladder[7] },
#ifdef CONFIG_APP_CODEC2_700C_LOOPBACK
	{ &codec2_700c, "Codec2 700C EQ/post-filter off" },
	{ .profile = &codec2_700c, .name = "Codec2 700C EQ/post-filter on",
	  .codec2_processing = true },
#endif
};

static struct {
	const struct adr_rung *profile;
	struct adr_rung variant;
	unsigned step;
	struct OPUS_WRAPPER *opus;
	struct adr_codec codec;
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

static int16_t input[ADR_INPUT_HISTORY + OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
static int16_t output[OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
static int16_t audio_queue[PLAYBACK_QUEUE_BLOCKS][AUDIO_BLOCK_FRAMES];
static uint8_t packet[OPUS_WRAPPER_MAX_FRAME_BYTES];

struct loopback_report {
	const char *name;
	unsigned budget_us;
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
		       report.name, report.frames, report.encode_max_us,
		       report.decode_max_us, report.total_max_us, report.budget_us,
		       report.input_overruns, report.output_starves, report.discarded_frames);
	}
}

K_THREAD_DEFINE(loopback_report_thread, 1536, report_thread, NULL, NULL, NULL,
		K_PRIO_PREEMPT(UI_THREAD_PRIO + 1), 0, 0);

static void print_stats(void)
{
	const struct loopback_report report = {
		.name = state.profile->name,
		.budget_us = state.profile->frame_ms * 600,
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

static bool select_profile(unsigned step)
{
	const struct adr_rung *profile = sequence[step].profile;

	if (sequence[step].name != NULL) {
		state.variant = *profile;
		state.variant.name = sequence[step].name;
		state.variant.opus_max_bandwidth = sequence[step].bandwidth;
		state.variant.complexity = sequence[step].complexity;
		profile = &state.variant;
	}
	if (!adr_codec_open(&state.codec, state.opus, profile, state.profile == NULL)) {
		printf("Loopback profile unavailable: %s\r\n", profile->name);
		return false;
	}
#ifdef CONFIG_APP_CODEC2_700C_LOOPBACK
	if (profile->codec2_mode == CODEC2_MODE_700C) {
		codec2_700c_eq(state.codec.codec2, sequence[step].codec2_processing);
		codec2_700c_post_filter(state.codec.codec2, sequence[step].codec2_processing);
	}
#endif
	memset(input, 0, ADR_INPUT_HISTORY * sizeof(int16_t));
	state.crossfade = state.profile != NULL;
	state.profile = profile;
	state.step = step;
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
	if (!select_profile(0)) {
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
	adr_codec_close(&state.codec);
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
	int16_t *pcm = &input[ADR_INPUT_HISTORY];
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
	int bytes = adr_codec_encode(&state.codec, pcm, packet);
	uint32_t encoded = k_cycle_get_32();
	int decoded = bytes == (int)state.profile->frame_bytes ?
		      adr_codec_decode(&state.codec, packet, output) : -1;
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
		unsigned next = (state.step + 1) % ARRAY_SIZE(sequence);

		state.next_pending = false;
		if (!select_profile(next)) {
			loopback_stop();
		}
	}
}
