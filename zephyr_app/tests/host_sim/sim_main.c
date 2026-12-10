/*
 * Host run of the transceiver application: `sim a|b <fifo-out> <fifo-in> <rate 0..8>
 * <seconds> [flags]`.  Drives the console the way test_radio_link.sh does.
 *   flags: T = test mode (sequence-numbered frames), B = key with the PTT
 *          button instead of 't'/'r', D = node b doubles with node a
 */
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <zephyr/input/input.h>
#include <zephyr/kernel.h>

#include "app.h"
#include "adr_format.h"
#include "ui.h"

int app_main(void);
void sim_threads_start(void);
void sim_radio_setup(const char *out_path, const char *in_path);
extern void (*const sim_input_cb)(struct input_event *, void *);
extern unsigned sim_air_packets, sim_air_bytes, sim_tx_underflow_bytes, sim_rx_overflow_bytes;
extern unsigned sim_irq_edges, sim_rx_pkts, sim_rx_bytes, sim_tx_aborts;

static int is_a, rate, secs;
static const char *flags = "";

void ui_start(void) {}
void ui_show_message(const char *msg) { printf("UI message: %s\r\n", msg); }
void ui_show_radio(const char *title, bool audio_ok) { printf("UI radio screen: '%s' audio_ok=%d\r\n", title, audio_ok); }
void ui_show_adr_busy(void) { printf("UI ADR busy\r\n"); }
void ui_set_tx_duration(int dur, unsigned interval) { (void)dur; (void)interval; }
void ui_set_rssi_snr(float rssi, float snr) { (void)rssi; (void)snr; }
void ui_set_adr_requests(bool enabled, unsigned tx, unsigned to_peer, unsigned from_peer)
{
	(void)enabled;
	(void)tx;
	(void)to_peer;
	(void)from_peer;
}

static void ptt(int down)
{
	if (strchr(flags, 'B')) {
		struct input_event e = { .type = INPUT_EV_KEY, .code = INPUT_KEY_0, .value = down };

		sim_input_cb(&e, NULL);
	} else if (down) {
		app_post_cmd('t');
	} else {
		app_post_cmd('r');
		usleep(100000);
		app_post_cmd('r');      /* as test_radio_link.sh does */
	}
}

static uint64_t t_ref;

static void at(double sec)
{
	sim_sleep_until_us(t_ref + (uint64_t)(sec * 1e6));
}

static void adaptive_script(double duration)
{
	const char *count = getenv("SIM_ADR_TURNS");
	unsigned turns = count ? strtoul(count, NULL, 10) : 8;
	double start = 0.35;
	double slot = duration + 1.3;

	if (strchr(flags, 'E')) {
		/* Two consecutive slow overs exercise a new announce while the
		 * receiver is still waiting for the previous end packet. */
		double quick_slot = duration + 0.68;

		if (is_a) {
			for (unsigned i = 0; i < 2; i++) {
				at(start + i * quick_slot);
				ptt(1);
				at(start + i * quick_slot + duration);
				ptt(0);
			}
		}
		start += quick_slot + slot;
	}
	if (strchr(flags, 'C')) {
		at(start);
		ptt(1);
		at(start + duration);
		ptt(0);
		start += slot;
	}
	for (unsigned i = is_a ? 0 : 1; i < turns; i += 2) {
		at(start + i * slot);
		ptt(1);
		at(start + i * slot + duration);
		ptt(0);
	}
	at(start + turns * slot + 1);
}

static void touch_script(double duration)
{
	if (!is_a) {
		at(0.35);
		ptt(1);
		at(0.35 + duration);
		ptt(0);
		return;
	}

	at(1.2);
	app_post_cmd(CMD_ADR_ON);
	app_post_cmd(CMD_ADR_ON);
	at(1.6 + duration);
	app_post_cmd(CMD_ADR_ON);
	app_post_cmd(CMD_ADR_ON);
	at(2.1 + duration);
	ptt(1);
	at(2.5 + duration);
	app_post_cmd(CMD_ADR_OFF);
	at(3.1 + duration);
	ptt(0);
	at(4.6 + duration);
	app_post_cmd(CMD_ADR_OFF);
	app_post_cmd(CMD_ADR_OFF);
}

static void startup_adr_script(void)
{
	/* A transmits in ADR, then both return to fixed 16K and B transmits. */
	if (is_a) {
		app_post_cmd('1');
		at(0.3);
		ptt(1);
		at(2.3);
		ptt(0);
	}
	at(4.0);
	app_post_cmd(CMD_ADR_OFF);
	app_post_cmd('.');
	if (!is_a) {
		at(4.5);
		ptt(1);
		at(6.5);
		ptt(0);
	}
	at(8.0);
}

/* Node a talks, node b answers, node a talks again.  With flag D node b also
 * keys up for a second in the middle of a's first over. */
static void frequency_script(double duration, bool adr)
{
	/* The test image boots at 915.1 MHz, between channels 11 and 12. */
	app_post_cmd(is_a ? '[' : ']');
	for (unsigned i = 0; i < 13; i++) {
		app_post_cmd(is_a ? '[' : ']');
	}
	if (adr && !is_a) {
		at(0.1);
		app_post_cmd('M');
		app_post_cmd('[');
		app_post_cmd('M');
	}
	if (is_a) {
		at(0.4);
		app_post_cmd('t');
		at(1.2);
		app_post_cmd(']');
		at(0.4 + duration);
		app_post_cmd('r');
	} else {
		at(1.9);
		app_post_cmd('[');
	}
	at(duration + 2.0);
	app_post_cmd(is_a ? ']' : '[');
}

static void *script(void *arg)
{
	double extra = getenv("SIM_EXTRA_MS") ? atof(getenv("SIM_EXTRA_MS")) / 1000.0 : 0.0;
	double d = secs + extra;

	(void)arg;
	usleep(300000);
	bool manual_adr = strchr(flags, 'A') != NULL;
	bool adaptive = strchr(flags, 'N') != NULL;
	bool startup_adr = strchr(flags, 'Z') != NULL;
	if (startup_adr) {
		app_post_cmd(is_a ? CMD_START_ADR : 'A');
	} else {
		app_post_cmd(manual_adr || adaptive ? '3' : '0' + rate);
	}
	usleep(1500000);
	if (manual_adr || adaptive) {
		app_post_cmd('A');
	}
	if (manual_adr) {
		app_post_cmd('0' + (is_a ? rate : (rate + 1) % ADR_RUNG_COUNT));
	}
	if (adaptive && is_a && strchr(flags, 'P')) {
		app_post_cmd('0');
	}
	bool measure = manual_adr && strchr(flags, 'M') != NULL;

	if (measure) {
		app_post_cmd('0' + rate);
		if (strchr(flags, 'I')) {
			app_post_cmd('I');
		}
		if (strchr(flags, 'J')) {
			app_post_cmd('J');
		}
	}
	if (strchr(flags, 'T')) {
		app_post_cmd('T');
	}
	usleep(700000);
	t_ref = sim_now_us();
	if (measure) {
		at(is_a ? 0.4 : 0.1);
		app_post_cmd(is_a ? 'G' : 'M');
		at(d);
	} else if (adaptive) {
		adaptive_script(d);
	} else if (startup_adr) {
		startup_adr_script();
	} else if (strchr(flags, 'W')) {
		touch_script(d);
	} else if (strchr(flags, 'Y')) {
		frequency_script(d, manual_adr);
	} else if (is_a) {
		at(0.3); ptt(1);
		at(0.3 + d); ptt(0);
		at(2 * d + 3.2);
		if (manual_adr) {
			app_post_cmd('0' + (rate + 2) % ADR_RUNG_COUNT);
		}
		at(2 * d + 3.3); ptt(1);
		at(3 * d + 3.3); ptt(0);
	} else {
		if (strchr(flags, 'D')) {
			at(0.3 + d / 2); ptt(1);
			at(1.3 + d / 2); ptt(0);
		}
		at(d + 1.8); ptt(1);
		at(2 * d + 1.8); ptt(0);
	}
	if (!measure && !adaptive && !startup_adr && !strchr(flags, 'Y')) {
		at(3 * d + 6.0);
	}
	app_post_cmd('?');
	usleep(300000);
	printf("SIM %s: air_packets=%u air_bytes=%u tx_underflow_bytes=%u tx_aborts=%u rx_pkts=%u "
	       "rx_bytes=%u rx_fifo_overflow_bytes=%u irq_edges=%u\r\n", is_a ? "a" : "b",
	       sim_air_packets, sim_air_bytes, sim_tx_underflow_bytes, sim_tx_aborts, sim_rx_pkts,
	       sim_rx_bytes, sim_rx_overflow_bytes, sim_irq_edges);
	fflush(stdout);
	_exit(0);
	return NULL;
}

int main(int argc, char **argv)
{
	pthread_t t;

	if (argc < 6) {
		fprintf(stderr, "usage: sim a|b <fifo-out> <fifo-in> <rate 0..8> <seconds> [flags]\n");
		return 2;
	}
	is_a = strcmp(argv[1], "a") == 0;
	rate = atoi(argv[4]);
	secs = atoi(argv[5]);
	if (argc > 6) {
		flags = argv[6];
	}
	setvbuf(stdout, NULL, _IOLBF, 0);
	sim_radio_setup(argv[2], argv[3]);
	sim_threads_start();
	pthread_create(&t, NULL, script, NULL);
	return app_main();
}
