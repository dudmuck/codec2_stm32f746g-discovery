/*
 * Simulated audio hardware (stands in for audio.c): a real-time block clock
 * that raises the half/complete events of both DMA streams, a synthetic
 * microphone signal, and an optional dump of what the speaker played.
 */
#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>

#include "app.h"
#include "audio.h"

#define EV_IN_HALF  1u
#define EV_IN_FULL  2u
#define EV_OUT_HALF 4u
#define EV_OUT_FULL 8u
#define EV_IN_ANY   (EV_IN_HALF | EV_IN_FULL)
#define EV_OUT_ANY  (EV_OUT_HALF | EV_OUT_FULL)
#define BUF_SAMPLES (2 * AUDIO_MAX_BLOCK_FRAMES * 2)

static int16_t in_buf[BUF_SAMPLES], out_buf[BUF_SAMPLES];
static pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static uint32_t events, in_last, out_last, out_overruns;
static unsigned block_frames, block_samples;
static uint32_t rate_hz;
static uint8_t mic_gain = 95, out_volume = 64;
static FILE *spk_file;
static double phase;

static void post(uint32_t ev)
{
	pthread_mutex_lock(&m);
	events |= ev;
	pthread_cond_broadcast(&cv);
	pthread_mutex_unlock(&m);
}

static void *clock_thread(void *arg)
{
	uint64_t t = sim_now_us();
	unsigned n = 0;

	(void)arg;
	for (;;) {
		int second = n & 1;     /* which block just completed */
		int16_t *in = &in_buf[second ? block_samples : 0];
		int16_t *out = &out_buf[second ? block_samples : 0];

		t += (uint64_t)block_frames * 1000000u / rate_hz;
		sim_sleep_until_us(t);

		/* microphone: 440 Hz tone, both channels */
		for (unsigned i = 0; i < block_frames; i++) {
			int16_t s = (int16_t)(8000.0 * sin(phase));

			phase += 2.0 * M_PI * 440.0 / rate_hz;
			in[2 * i] = s;
			in[2 * i + 1] = s;
		}
		if (phase > 2.0 * M_PI * 1000) {
			phase -= 2.0 * M_PI * 1000;
		}
		/* speaker: this block has just been played */
		if (spk_file != NULL) {
			for (unsigned i = 0; i < block_frames; i++) {
				fwrite(&out[2 * i], sizeof(int16_t), 1, spk_file);
			}
			fflush(spk_file);
		}

		pthread_mutex_lock(&m);
		if (events & EV_OUT_ANY) {
			out_overruns++;
		}
		in_last = second ? EV_IN_FULL : EV_IN_HALF;
		out_last = second ? EV_OUT_FULL : EV_OUT_HALF;
		events |= in_last | out_last;
		pthread_cond_broadcast(&cv);
		pthread_mutex_unlock(&m);
		app_wake();
		n++;
	}
	return NULL;
}

int audio_early_init(void) { return 0; }

int audio_start(uint32_t rate, unsigned frames)
{
	pthread_t t;
	const char *f = getenv("SIM_SPK_FILE");

	if (frames == 0 || frames > AUDIO_MAX_BLOCK_FRAMES) {
		return -EINVAL;
	}
	rate_hz = rate;
	block_frames = frames;
	block_samples = frames * 2;
	if (f != NULL) {
		spk_file = fopen(f, "wb");
	}
	pthread_create(&t, NULL, clock_thread, NULL);
	return 0;
}

unsigned audio_block_frames(void) { return block_frames; }
uint32_t audio_rate_hz(void) { return rate_hz; }

/* Wait for one of the events in mask; returns it cleared, older one first. */
static uint32_t wait_ev(uint32_t mask, uint32_t half, uint32_t full, const uint32_t *last,
			k_timeout_t timeout, bool *both)
{
	struct timespec ts;
	uint32_t pick = 0;

	if (timeout.ms > 0) {
		sim_abstime(&ts, timeout.ms);
	}
	pthread_mutex_lock(&m);
	while ((events & mask) == 0) {
		if (timeout.ms == 0) {
			break;
		} else if (timeout.ms < 0) {
			pthread_cond_wait(&cv, &m);
		} else if (pthread_cond_timedwait(&cv, &m, &ts) == ETIMEDOUT) {
			break;
		}
	}
	pick = events & mask;
	if (both != NULL) {
		*both = pick == mask;
	}
	if (pick == mask) {
		pick = (*last == half) ? full : half;
	}
	events &= ~pick;
	pthread_mutex_unlock(&m);
	return pick;
}

const int16_t *audio_in_wait(k_timeout_t timeout, bool *overrun)
{
	uint32_t ev = wait_ev(EV_IN_ANY, EV_IN_HALF, EV_IN_FULL, &in_last, timeout, overrun);

	if (ev == 0) {
		return NULL;
	}
	return (ev == EV_IN_HALF) ? in_buf : &in_buf[block_samples];
}

void audio_in_flush(void) { pthread_mutex_lock(&m); events &= ~EV_IN_ANY; pthread_mutex_unlock(&m); }

int16_t *audio_out_wait(k_timeout_t timeout)
{
	uint32_t ev = wait_ev(EV_OUT_ANY, EV_OUT_HALF, EV_OUT_FULL, &out_last, timeout, NULL);

	if (ev == 0) {
		return NULL;
	}
	return (ev == EV_OUT_HALF) ? out_buf : &out_buf[block_samples];
}

int16_t *audio_out_poll(void) { return audio_out_wait(K_NO_WAIT); }
void audio_out_flush(void) { pthread_mutex_lock(&m); events &= ~EV_OUT_ANY; pthread_mutex_unlock(&m); }
int16_t *audio_out_buffer(void) { return out_buf; }

uint32_t audio_out_overruns(bool reset)
{
	uint32_t n = out_overruns;

	if (reset) {
		out_overruns = 0;
	}
	return n;
}

int audio_set_mic_gain(uint8_t gain) { mic_gain = gain; return 0; }
int audio_set_volume(uint8_t volume) { out_volume = volume; return 0; }
uint8_t audio_get_mic_gain(void) { return mic_gain; }
uint8_t audio_get_volume(void) { return out_volume; }
