/*
 * Shared application state for the Zephyr port of the Opus/LoRa transceiver.
 * Takes the place of lora_transceiver/Inc/main.h from the FreeRTOS firmware.
 */
#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include <zephyr/kernel.h>

#include "opus_wrapper.h"

/* ---- thread priorities (preemptible; lower number = higher priority) ----
 * Same ordering as the FreeRTOS tasks: radio service > main > encoder, with
 * the display below everything that touches audio or the radio. */
#define RADIO_THREAD_PRIO   1
#define MAIN_THREAD_PRIO    CONFIG_MAIN_THREAD_PRIORITY
#define ENCODER_THREAD_PRIO 5
#define UI_THREAD_PRIO      9

/* ---- codec / framing, fixed once the rate has been selected (main.c) ---- */
extern struct OPUS_WRAPPER *ow;
extern int8_t selected_bitrate;
extern unsigned nsamp;               /* samples per Opus frame */
extern uint8_t frames_per_sec;
extern uint16_t _bytes_per_frame;    /* CBR: every Opus frame has this size */
extern uint8_t lora_payload_length;
extern uint8_t sf_at_500KHz;
extern uint16_t lora_bw_khz;
extern unsigned inter_pkt_timeout;   /* ms, set by calculate_streaming_config() */
extern bool micRightEn;
extern bool micLeftEn;
extern const char *const modeStr[];

/* ---- radio events (radio.c) ---- */
extern volatile uint8_t txing;
extern volatile float rx_rssi;
extern volatile float rx_snr;
extern volatile uint32_t txStartAt;
extern volatile uint32_t cycleDur;
extern volatile unsigned tickAtIrq;
extern volatile uint16_t rx_fifo_read_idx;
extern volatile uint8_t fifo_rx_overflow;

void start_radio(void);
void radio_configure_fixed_fifo(void);
struct radio_rx_metrics {
	int16_t rssi_signal_half_dbm;
	int16_t snr_quarter_db;
	bool valid;
};

/* Queue of completed packets (radio lock taken inside). */
int radio_rx_done_peek(void);        /* oldest unconsumed packet, -1: none */
int radio_rx_done_peek_metrics(struct radio_rx_metrics *metrics);
void radio_rx_done_pop(void);
unsigned radio_rx_done_flush(void);  /* returns how many were pending */
void radio_print_status(void);
uint32_t get_fifo_rx_irq_count(void);
uint32_t get_fifo_rx_total_bytes(void);
uint16_t get_fifo_rx_max_idx(void);
void reset_fifo_rx_debug(void);

/* ---- stream.c ---- */
extern uint8_t test_mode;
extern uint8_t sine_playback_mode;
extern volatile uint8_t uart_tx_active;
extern volatile uint16_t tx_buf_idx;

void stream_init(void);
void stream_run(void);               /* main loop, never returns */
void stream_tx_done(void);           /* radio thread, radio lock held */
void lora_rx_begin(void);
void stream_set_ptt_button(bool pressed);
#ifdef CONFIG_APP_ADR
void stream_wake_encoder(void);
#endif

/* ---- console.c ---- */
/* Commands are single characters, from the UART or posted by the touch UI.
 * Codes from 0x80 up can only come from the touch UI. */
#define CMD_PKTLEN_UP   0x80
#define CMD_PKTLEN_DOWN 0x81
#define CMD_ADR_ON     0x82
#define CMD_ADR_OFF    0x83
#define CMD_START_ADR  0x84
#define CMD_RATE_SELECT 0x90    /* + rate index 0..8 */

void console_init(void);
int console_getc(void);              /* -1 if nothing is waiting */
void app_post_cmd(uint8_t c);
void console_service(void);          /* main thread: run the queued commands */

/* Wake the main loop (ISR safe). */
void app_wake(void);

/* Millisecond tick, the uwTick of the FreeRTOS firmware. */
static inline uint32_t app_ticks(void)
{
	return k_uptime_get_32();
}

static inline void delay_ticks(unsigned t)
{
	k_msleep(t);
}

#endif /* APP_H */
