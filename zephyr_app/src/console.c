/*
 * Serial console (USART1, the ST-Link virtual COM port, 115200 8N1) and the
 * single-key command set of the FreeRTOS firmware.  The touch screen posts
 * the same command codes, so everything that reconfigures the radio or the
 * codec runs on the main thread.
 */
#include <zephyr/debug/thread_analyzer.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>

#include "app.h"
#include "adr_format.h"
#include "adr_stream.h"
#include "audio.h"
#include "loopback.h"
#include "radio.h"
#include "stream.h"

static const struct device *const console_uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

K_MSGQ_DEFINE(cmd_q, sizeof(uint8_t), 32, 1);

static void console_uart_isr(const struct device *dev, void *user_data)
{
	uint8_t c;

	ARG_UNUSED(user_data);

	while (uart_irq_update(dev) && uart_irq_rx_ready(dev)) {
		while (uart_fifo_read(dev, &c, 1) == 1) {
			k_msgq_put(&cmd_q, &c, K_NO_WAIT);
		}
	}
	app_wake();
}

void console_init(void)
{
	if (!device_is_ready(console_uart)) {
		return;
	}
	uart_irq_callback_user_data_set(console_uart, console_uart_isr, NULL);
	uart_irq_rx_enable(console_uart);
}

void app_post_cmd(uint8_t c)
{
	k_msgq_put(&cmd_q, &c, K_NO_WAIT);
	app_wake();
}

int console_getc(void)
{
	uint8_t c;

	return (k_msgq_get(&cmd_q, &c, K_NO_WAIT) == 0) ? c : -1;
}

static void print_help(void)
{
	printf("Commands:\r\n");
	printf("  t: TX start    r: TX end (RX)\r\n");
	printf("  T: toggle test mode (seq nums)\r\n");
	printf("  S: toggle 1kHz sine on speaker\r\n");
#ifdef CONFIG_APP_CODEC_LOOPBACK
	printf("  L: local codec loopback on/off   n: next loopback codec\r\n");
#endif
	printf("  ?: test stats and last RX metrics  .: radio status\r\n");
	printf("  q/a: mic vol   w/s: spkr vol\r\n");
	printf("  b/B: BW down/up (SF auto-adjusted)\r\n");
	printf("  f/F: SF down/up (faster/slower)\r\n");
	printf("  [/]: RF channel down/up\r\n");
	printf("  c/C: Opus complexity down/up\r\n");
	printf("  K: thread stack usage\r\n");
#ifdef CONFIG_APP_ADR
	printf("  A: ADR on/off   0..%u: pin TX rung   U: adaptive TX\r\n", ADR_RUNG_COUNT - 1U);
	printf("    ADR auto: rungs 1..%u   rung 0: pin only\r\n", ADR_RUNG_COUNT - 1U);
	printf("  In ADR: V packet trace, M measure RX, G packet burst, I measurement profile\r\n");
	printf("  J: use repeating ABC... payload for capture and replay\r\n");
	printf("  P: next bench PA row   p: restore row 0\r\n");
#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
	printf("  Conducted bench only: Y carrier on/off, +/-/=: carrier offset\r\n");
#endif
#endif
	printf("  R: reset MCU\r\n");
}

static void run_command(uint8_t c)
{
	if (c < 0x80) {
		printf("rxchar '%c'\r\n", c);
	}

#ifdef CONFIG_APP_CODEC_LOOPBACK
	if (loopback_active()) {
		switch (c) {
		case 'L':
		case 'n':
		case 'q':
		case 'a':
		case 'w':
		case 's':
		case 'K':
		case 'R':
			break;
		default:
			return;
		}
	}
#endif

#ifdef CONFIG_APP_ADR
#ifdef CONFIG_APP_FHSS_CAD_BENCH
	if (adr_enabled() && adr_cad_bench_command(c)) {
		return;
	}
#endif
#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
	if (adr_enabled() && adr_carrier_command(c)) {
		return;
	}
#endif
	if (c == 'A' || c == CMD_ADR_ON || c == CMD_ADR_OFF) {
		if (c == 'A' || adr_enabled() != (c == CMD_ADR_ON)) {
			stream_cmd_toggle_adr();
		}
		return;
	}
	if (adr_enabled()) {
		if (c >= '0' && c < '0' + ADR_RUNG_COUNT) {
			adr_select_rung(c - '0');
			return;
		}
		switch (c) {
		case 'U':
			adr_unpin_rung();
			return;
		case 'M':
			adr_toggle_measure_rx();
			return;
		case 'G':
			adr_toggle_measure_tx();
			return;
		case 'I':
			adr_cycle_measure_profile();
			return;
		case 'J':
			adr_toggle_measure_replay();
			return;
		case 'P':
		case 'p':
			adr_set_bench_power(c == 'P');
			return;
		case 'V':
			adr_toggle_packet_trace();
			return;
		case '?':
			adr_print_stats();
			radio_print_last_rx();
			return;
		case 'T':
			if (adr_idle()) {
				stream_cmd_toggle_test_mode();
				adr_reset_stats();
			}
			return;
		case 'r':
			uart_tx_active = 0;
			return;
		case 'b': case 'B': case 'f': case 'F':
		case 'c': case 'C': case 'S': case 'L':
		case CMD_PKTLEN_UP: case CMD_PKTLEN_DOWN:
			return;
		}
	}
#endif

	switch (c) {
	case 'q':
	case 'a': {
		uint8_t vol = audio_get_mic_gain();

		if (c == 'q' && vol < 100) {
			vol++;
		} else if (c == 'a' && vol > 0) {
			vol--;
		}
		if (audio_set_mic_gain(vol) == 0) {
			printf("inVolOk%u\r\n", vol);
		} else {
			printf("inVolFail%u\r\n", vol);
		}
		break;
	}
	case 'w':
	case 's': {
		uint8_t vol = audio_get_volume();

		if (c == 'w' && vol < 100) {
			vol++;
		} else if (c == 's' && vol > 0) {
			vol--;
		}
		if (audio_set_volume(vol) == 0) {
			printf("outVolOk%u\r\n", vol);
		} else {
			printf("outVolFail%u\r\n", vol);
		}
		break;
	}
	case '.':
		radio_print_status();
		break;
	case 'R':
		printf("Resetting MCU...\r\n");
		k_msleep(10);   /* let the message out */
		sys_reboot(SYS_REBOOT_COLD);
		break;
	case 't':
		uart_tx_active = 1;
		printf("TX start\r\n");
		break;
	case 'r':
		stream_cmd_tx_end();
		break;
	case 'T':
		stream_cmd_toggle_test_mode();
		break;
	case 'S':
		stream_cmd_toggle_sine();
		break;
#ifdef CONFIG_APP_CODEC_LOOPBACK
	case 'L':
		stream_cmd_loopback_toggle();
		break;
	case 'n':
		loopback_next();
		break;
#endif
	case '?':
		stream_cmd_print_stats();
		break;
	case 'b':
	case 'B':
		/* Step bandwidth only; the SF is then set for streaming.
		 * 'b' = BW down, 'B' = BW up */
		stream_cmd_step_bw(c == 'B');
		break;
	case 'f':
	case 'F':
		/* 'f' = faster (SF down), 'F' = slower (SF up) */
		stream_cmd_step_sf(c == 'F');
		break;
	case '[':
	case ']':
		stream_cmd_step_channel(c == ']');
		break;
	case 'c':
	case 'C': {
		int current = opus_wrapper_get_complexity(ow);

		if (c == 'C' && current < 10) {
			opus_wrapper_set_complexity(ow, current + 1);
		} else if (c == 'c' && current > 0) {
			opus_wrapper_set_complexity(ow, current - 1);
		} else {
			printf("Complexity at limit\r\n");
		}
		printf("Opus complexity: %d\r\n", opus_wrapper_get_complexity(ow));
		break;
	}
	case 'K':
		thread_analyzer_print(0);
		break;
	case CMD_PKTLEN_UP:
		stream_cmd_step_pktlen(true);
		break;
	case CMD_PKTLEN_DOWN:
		stream_cmd_step_pktlen(false);
		break;
	default:
		print_help();
		break;
	}
}

void console_service(void)
{
	int c;

	while ((c = console_getc()) >= 0) {
		run_command((uint8_t)c);
	}
}
