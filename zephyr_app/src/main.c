/*
 * Opus audio over LoRa (LR2021) on the STM32F746G-Discovery: Zephyr port of
 * lora_transceiver/Src/main.c.
 *
 * Boot: pick the Opus rate (touch screen, or '0'..'8' on the console), set the
 * radio up for it, start audio, then run the streaming loop (stream.c).
 */
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/version.h>

#include "app.h"
#include "audio.h"
#include "lr20xx_board.h"
#include "lr20xx_radio_fifo.h"
#include "radio.h"
#include "ui.h"

struct OPUS_WRAPPER *ow;
int8_t selected_bitrate = -1;
unsigned nsamp;
uint8_t frames_per_sec;
uint16_t _bytes_per_frame;
uint8_t lora_payload_length;
uint8_t sf_at_500KHz;
uint16_t lora_bw_khz;
unsigned inter_pkt_timeout;
bool micRightEn = true;
bool micLeftEn = true;

const char *const modeStr[] = {
	/* 0 */ "6K",
	/* 1 */ "8K",
	/* 2 */ "12K",
	/* 3 */ "16K",
	/* 4 */ "24K",
	/* 5 */ "32K",
	/* 6 */ "48K",
	/* 7 */ "64K",
	/* 8 */ "96K",
	NULL
};

/*
 * Packet layout and starting point of the radio for each Opus rate.  Frames
 * are 40 ms (60 ms for 64K / 96K), so bytes per frame = bitrate * frame_ms / 8000.
 * The SF is the slowest one to try: adjust_sf_for_streaming() lowers it until a
 * packet takes less time on air than its audio takes to produce.
 */
static const struct {
	uint8_t payload;        /* LoRa payload bytes */
	uint8_t sf;             /* spreading factor to start from */
	uint16_t bw_khz;
} rate_cfg[] = {
	[OPUS_WRAPPER_MODE_6K]  = { 240, 10, 500 },     /* 8 frames of 30 bytes */
	[OPUS_WRAPPER_MODE_8K]  = { 240, 10, 500 },     /* 6 frames of 40 bytes */
	[OPUS_WRAPPER_MODE_12K] = { 240, 11, 500 },     /* 4 frames of 60 bytes */
	[OPUS_WRAPPER_MODE_16K] = { 240, 11, 500 },     /* 3 frames of 80 bytes */
	[OPUS_WRAPPER_MODE_24K] = { 240, 12, 500 },     /* 2 frames of 120 bytes */
	[OPUS_WRAPPER_MODE_32K] = { 160,  9, 500 },     /* 1 frame of 160 bytes */
	[OPUS_WRAPPER_MODE_48K] = { 240,  8, 812 },     /* 1 frame of 240 bytes */
	[OPUS_WRAPPER_MODE_64K] = { 240,  6, 1000 },    /* 480-byte frame in 2 packets */
	[OPUS_WRAPPER_MODE_96K] = { 240,  5, 1000 },    /* 720-byte frame in 3 packets */
};

/* PTT: the blue user button, through the gpio-keys input device */
static void button_input_cb(struct input_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (evt->type == INPUT_EV_KEY && evt->code == INPUT_KEY_0) {
		stream_set_ptt_button(evt->value != 0);
	}
}
INPUT_CALLBACK_DEFINE(DEVICE_DT_GET(DT_PATH(gpio_keys)), button_input_cb, NULL);

static void print_rate_menu(void)
{
	printf("Select Opus rate:\r\n");
	printf("  0: 6K   1: 8K   2: 12K  3: 16K  4: 24K\r\n");
	printf("  5: 32K  6: 48K  7: 64K  8: 96K\r\n");
}

/* Wait for a rate from the touch screen or the console and create the codec. */
static void select_rate(void)
{
	print_rate_menu();

	while (ow == NULL) {
		int rate = -1;
		int c = console_getc();

		if (c < 0) {
			k_msleep(10);
			continue;
		}

		if (c >= CMD_RATE_SELECT && c < CMD_RATE_SELECT + OPUS_WRAPPER_MODE_96K + 1) {
			rate = c - CMD_RATE_SELECT;
		} else if (c < 0x80) {
			printf("rxchar '%c'\r\n", c);
			if (c >= '0' && c <= '8') {
				rate = c - '0';
				printf("UART selected rate: %s\r\n", modeStr[rate]);
			} else {
				print_rate_menu();
			}
		}
		if (rate < 0) {
			continue;
		}

		/* 64K and 96K use 60 ms frames */
		if (rate == OPUS_WRAPPER_MODE_64K || rate == OPUS_WRAPPER_MODE_96K) {
			ow = opus_wrapper_create_ex(rate, 60);
		} else {
			ow = opus_wrapper_create(rate);
		}
		if (ow == NULL) {
			printf("ERROR: opus_wrapper_create(%d) failed\r\n", rate);
			ui_show_message("opus_wrapper_create() failed");
		} else {
			selected_bitrate = rate;
		}
	}
}

static void configure_radio(void)
{
	lora_payload_length = rate_cfg[selected_bitrate].payload;
	sf_at_500KHz = rate_cfg[selected_bitrate].sf;
	lora_bw_khz = rate_cfg[selected_bitrate].bw_khz;

	nsamp = opus_wrapper_samples_per_frame(ow);
	frames_per_sec = 1000 / opus_wrapper_get_frame_ms(ow);  /* 25 for 40 ms, 16 for 60 ms */
	{
		int bitrate = opus_wrapper_get_bitrate(ow);
		int frame_ms = opus_wrapper_get_frame_ms(ow);

		printf("DEBUG: mode=%d bitrate=%d frame_ms=%d\r\n",
		       opus_wrapper_get_mode(ow), bitrate, frame_ms);
		/* CBR: bytes per frame = bitrate * frame duration / 8 */
		_bytes_per_frame = (bitrate * frame_ms) / 8000;
	}

	start_radio();

	printf("nsamp:%u, _bytes_per_frame:%u\r\n", nsamp, _bytes_per_frame);

	radio_lock();

	print_streaming_timing_analysis();
	adjust_sf_for_streaming();
	calculate_streaming_config();

	/* Multi-packet modes (64K, 96K) leave less time per frame: encode faster */
	if (streaming_cfg.packets_per_frame > 1) {
		opus_wrapper_set_complexity(ow, 2);
		printf("Multi-packet mode: reduced Opus complexity to %d\r\n",
		       opus_wrapper_get_complexity(ow));
	}

	/* FIFO interrupts: TX asks for more data below tx_threshold, RX hands
	 * data over above rx_threshold (a frame at a time, so that decoding can
	 * start before the packet is complete). */
	{
		uint16_t rx_threshold, tx_threshold;

		if (streaming_cfg.packets_per_frame > 1) {
			rx_threshold = lora_payload_length;
			tx_threshold = 64;
		} else {
			rx_threshold = _bytes_per_frame;
			tx_threshold = _bytes_per_frame;
			if (rx_threshold > 200) {
				rx_threshold = 200;     /* leave headroom below 256 */
			}
			if (tx_threshold > 200) {
				tx_threshold = 200;
			}
		}
		lr20xx_radio_fifo_cfg_irq(NULL,
			LR20XX_RADIO_FIFO_FLAG_THRESHOLD_HIGH | LR20XX_RADIO_FIFO_FLAG_OVERFLOW,
			LR20XX_RADIO_FIFO_FLAG_THRESHOLD_LOW | LR20XX_RADIO_FIFO_FLAG_UNDERFLOW,
			rx_threshold,   /* rx_fifo_high_threshold */
			tx_threshold,   /* tx_fifo_low_threshold */
			0,              /* rx_fifo_low_threshold */
			0);             /* tx_fifo_high_threshold */
	}

	radio_unlock();
}

int main(void)
{
	char title[24];
	bool audio_ok;

	printf("\r\nOpus over LoRa transceiver, Zephyr %s, built %s %s\r\n",
	       KERNEL_VERSION_STRING, __DATE__, __TIME__);
#ifdef CONFIG_APP_BOARD_LABEL
	if (CONFIG_APP_BOARD_LABEL[0] != '\0') {
		printf("%s\r\n", CONFIG_APP_BOARD_LABEL);
	}
#endif

	console_init();

	/* Codec output up and muted, so the speaker is quiet during selection */
	if (audio_early_init() != 0) {
		printf("\e[31maudio codec not found\e[0m\r\n");
	}

	ui_start();

	select_rate();

	configure_radio();

	/* The audio hardware runs at the sample rate of the selected Opus mode */
	audio_ok = audio_start(opus_wrapper_get_sample_rate(ow), nsamp) == 0;
	if (!audio_ok) {
		printf("\e[31mAUDIO INIT FAIL\e[0m\r\n");
	}

	snprintf(title, sizeof(title), "%c  %s  %c", micLeftEn ? 'L' : ' ',
		 modeStr[selected_bitrate], micRightEn ? 'R' : ' ');
	ui_show_radio(title, audio_ok);

	stream_init();
	stream_run();

	return 0;
}
