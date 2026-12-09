/* The startup menu owns the radio until a vocoder rate is selected. */
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>

#include "app.h"
#include "channel_scan.h"
#include "lr20xx.h"
#include "lr20xx_radio_common.h"
#include "lr20xx_radio_fsk.h"
#include "lr20xx_system.h"
#include "ui.h"

/* One slot is enough because the logger can drop an old view without
 * interrupting acquisition. Use a lower priority than the scanning thread. */
K_MSGQ_DEFINE(scan_logs, sizeof(struct scan_view), 1, 4);

static void scan_logger(void *a, void *b, void *c)
{
	struct scan_view view;

	for (;;) {
		k_msgq_get(&scan_logs, &view, K_FOREVER);
		char line[224];
		size_t n = snprintf(line, sizeof(line), "SCAN %u %u", view.sweep, view.elapsed_us);

		for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
			n += snprintf(line + n, sizeof(line) - n, " %d", view.bar[ch]);
		}
		printf("%s\r\n", line);
	}
}

K_THREAD_DEFINE(scan_log_thread, 2048, scan_logger, NULL, NULL, NULL,
		MAIN_THREAD_PRIO + 1, 0, 0);

static bool start_rx(bool narrow)
{
	const lr20xx_radio_fsk_mod_params_t modulation = {
		.br = 50000,
		.pulse_shape = LR20XX_RADIO_FSK_PULSE_SHAPE_GAUSSIAN_BT_1_0,
		.bw = narrow ? LR20XX_RADIO_FSK_COMMON_RX_BW_111_000_HZ :
			       LR20XX_RADIO_FSK_COMMON_RX_BW_1_111_000_HZ,
		.fdev_in_hz = 25000,
	};
	static const lr20xx_radio_fsk_pkt_params_t packet = {
		.pbl_length_in_bit = 40,
		.preamble_detector = LR20XX_RADIO_FSK_PREAMBLE_DETECTOR_16_BITS,
		.header_mode = LR20XX_RADIO_FSK_HEADER_IMPLICIT,
		.payload_length_unit = LR20XX_RADIO_FSK_PAYLOAD_LENGTH_IN_BYTE,
		.payload_length = 255,
	};
	static const uint8_t syncword[LR20XX_RADIO_FSK_SYNCWORD_LENGTH] = { 0x90, 0x4e, 0x6d, 0xb5 };

	lr20xx_init_frontend();
	return lr20xx_radio_common_set_pkt_type(NULL, LR20XX_RADIO_COMMON_PKT_TYPE_FSK) ==
		       LR20XX_STATUS_OK &&
	       lr20xx_radio_fsk_set_modulation_params(NULL, &modulation) == LR20XX_STATUS_OK &&
	       lr20xx_radio_fsk_set_packet_params(NULL, &packet) == LR20XX_STATUS_OK &&
	       lr20xx_radio_fsk_set_syncword(NULL, syncword, 32, LR20XX_RADIO_FSK_SYNCWORD_MSBF) ==
		       LR20XX_STATUS_OK &&
	       lr20xx_radio_common_set_rf_freq(NULL, radio_channel_hz(0)) == LR20XX_STATUS_OK &&
	       lr20xx_calibrate_band() == LR20XX_STATUS_OK &&
	       lr20xx_radio_common_set_rx_with_timeout_in_rtc_step(NULL, 0xffffff) == LR20XX_STATUS_OK;
}

static bool scan_sweep(const float *power, float result[RADIO_CHANNEL_COUNT],
		       int raw_channel, int16_t raw[SCAN_READS])
{
	for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
		float samples[SCAN_READS];

		if (lr20xx_radio_common_set_rf_freq(NULL, radio_channel_hz(ch)) != LR20XX_STATUS_OK) {
			return false;
		}
		for (unsigned i = 0; i < SCAN_READS; i++) {
			int16_t rssi;
			uint8_t half;

			if (lr20xx_radio_common_get_rssi_inst(NULL, &rssi, &half) != LR20XX_STATUS_OK) {
				return false;
			}
			int index = -2 * rssi + half;

			if (raw && (int)ch == raw_channel) {
				raw[i] = -index;
			}
			samples[i] = power[MIN(index, 320)];
		}
		result[ch] = scan_mean_power(samples, SCAN_READS);
	}
	return true;
}

#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
#define CAPTURE_SWEEPS 25
struct scan_capture {
	struct scan_view views[CAPTURE_SWEEPS];
	int16_t singles[CAPTURE_SWEEPS][RADIO_CHANNEL_COUNT];
	int16_t raw[CAPTURE_SWEEPS][SCAN_READS];
	unsigned channel;
	unsigned count;
	bool narrow;
	bool active;
};

static void print_capture(const struct scan_capture *capture)
{
	printf("SCAN capture %u %u %u\r\n", capture->narrow ? 111 : 1111,
	       capture->channel, capture->count);
	for (unsigned i = 0; i < capture->count; i++) {
		const struct scan_view *view = &capture->views[i];

		printf("SCAN row %u %u", i + 1, view->elapsed_us);
		for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
			printf(" %d", view->bar[ch]);
		}
		for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
			printf(" %d", view->peak[ch]);
		}
		for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
			printf(" %d", capture->singles[i][ch]);
		}
		for (unsigned n = 0; n < SCAN_READS; n++) {
			printf(" %d", capture->raw[i][n]);
		}
		printf("\r\n");
	}
	printf("SCAN capture done\r\n");
}
#endif

void channel_scan(void)
{
	struct scan_average average = { 0 };
	struct scan_view view = { .selected = -1 };
	float power[321];
	bool done = false;
#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
	struct scan_capture capture = { 0 };
#endif

	/* Lookup in mW by negative half-dBm so each sample needs no logarithm. */
	power[0] = 1.0f;
	for (unsigned i = 1; i < ARRAY_SIZE(power); i++) {
		power[i] = power[i - 1] * 0.891250938f; /* 10^(-0.5/10) */
	}
	scan_average_clear_peaks(&average, &view);
	if (!start_rx(false)) {
		goto radio_error;
	}
	ui_show_scan(true);
	printf("SCAN started: X back, C clear, [ ] select, U use\r\n");

	while (!done) {
		uint32_t begin = k_cycle_get_32();
		float sweep[RADIO_CHANNEL_COUNT];
		int raw_channel = -1;
		int16_t *raw = NULL;

#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
		if (capture.active) {
			raw_channel = capture.channel;
			raw = capture.raw[capture.count];
		}
#endif
		if (!scan_sweep(power, sweep, raw_channel, raw)) {
			goto radio_error;
		}
		view.elapsed_us = k_cyc_to_us_floor32(k_cycle_get_32() - begin);
		view.sweep++;
		scan_average_push(&average, sweep, &view);

#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
		if (capture.active) {
			for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
				capture.singles[capture.count][ch] = scan_power_db_tenths(sweep[ch]);
			}
			capture.views[capture.count++] = view;
			if (capture.count == CAPTURE_SWEEPS) {
				print_capture(&capture);
				capture.active = false;
				if (capture.narrow) {
					memset(&average, 0, sizeof(average));
					if (!start_rx(false)) {
						goto radio_error;
					}
				}
			}
		}
#endif
		int key;
		while ((key = console_getc()) >= 0) {
			if (key >= SCAN_SELECT && key < SCAN_SELECT + (int)RADIO_CHANNEL_COUNT) {
				view.selected = key - SCAN_SELECT;
			} else if (key == '[' || key == ']') {
				int ch = view.selected < 0 ? (int)radio_nearest_channel(
					radio_selected_frequency()) : view.selected;
				view.selected = CLAMP(ch + (key == ']' ? 1 : -1), 0,
						      (int)RADIO_CHANNEL_COUNT - 1);
				printf("SCAN selected %d\r\n", view.selected);
			} else if (key == SCAN_CLEAR) {
				scan_average_clear_peaks(&average, &view);
#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
			} else if ((key == 'D' || key == 'd') && !capture.active) {
				capture.narrow = key == 'd';
				capture.channel = view.selected < 0 ?
					radio_nearest_channel(radio_selected_frequency()) : view.selected;
				capture.count = 0;
				capture.active = true;
				memset(&average, 0, sizeof(average));
				if (capture.narrow && !start_rx(true)) {
					goto radio_error;
				}
#endif
			} else if (key == SCAN_USE && view.selected >= 0) {
				radio_select_startup_channel(view.selected);
				done = true;
				break;
			} else if (key == SCAN_BACK) {
				done = true;
				break;
			} else if (key == 'R') {
				lr20xx_system_set_standby_mode(NULL, LR20XX_SYSTEM_STANDBY_MODE_RC);
				sys_reboot(SYS_REBOOT_COLD);
			}
		}
		ui_update_scan(&view);
		if (view.sweep % 4 == 0
#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
		    && !capture.active
#endif
		   ) {
			k_msgq_put(&scan_logs, &view, K_NO_WAIT);
		}
		k_msleep(10);
	}
	lr20xx_system_set_standby_mode(NULL, LR20XX_SYSTEM_STANDBY_MODE_RC);
	ui_show_scan(false);
	return;

radio_error:
	lr20xx_system_set_standby_mode(NULL, LR20XX_SYSTEM_STANDBY_MODE_RC);
	ui_show_scan(false);
	ui_show_message("Radio scan failed");
	printf("SCAN radio error\r\n");
}
