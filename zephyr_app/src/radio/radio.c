/*
 * Radio events and start-up: the application side of the lorahal interface.
 * Zephyr port of lora_transceiver/Src/radio.c (LR2021 only).
 *
 * All callbacks except radio_irq_callback() run on the radio thread with the
 * radio lock held.
 */
#include <stdlib.h>
#include <zephyr/sys/atomic.h>

#include "app.h"
#include "adr_stream.h"
#include "radio.h"
#include "lr20xx.h"
#include "lr20xx_board.h"
#include "lr20xx_radio_fifo.h"
#include "ui.h"

lorahal_t lorahal;

#define CHANNEL_FIRST_HZ 903600000U
#define CHANNEL_STEP_HZ    1000000U
#define CHANNEL_LAST_HZ  (CHANNEL_FIRST_HZ + (RADIO_CHANNEL_COUNT - 1) * CHANNEL_STEP_HZ)

static atomic_t selected_frequency = CONFIG_APP_RF_FREQ_HZ;

unsigned radio_selected_frequency(void)
{
	return atomic_get(&selected_frequency);
}

unsigned radio_channel_hz(unsigned channel)
{
	return CHANNEL_FIRST_HZ + channel * CHANNEL_STEP_HZ;
}

unsigned radio_nearest_channel(unsigned hz)
{
	if (hz <= CHANNEL_FIRST_HZ) {
		return 0;
	}
	if (hz >= CHANNEL_LAST_HZ) {
		return RADIO_CHANNEL_COUNT - 1;
	}
	return (hz - CHANNEL_FIRST_HZ + CHANNEL_STEP_HZ / 2) / CHANNEL_STEP_HZ;
}

void radio_select_startup_channel(unsigned channel)
{
	if (channel < RADIO_CHANNEL_COUNT) {
		atomic_set(&selected_frequency, radio_channel_hz(channel));
	}
}

int radio_frequency_channel(unsigned hz)
{
	if (hz < CHANNEL_FIRST_HZ || hz > CHANNEL_LAST_HZ ||
	    (hz - CHANNEL_FIRST_HZ) % CHANNEL_STEP_HZ) {
		return -1;
	}
	return (hz - CHANNEL_FIRST_HZ) / CHANNEL_STEP_HZ;
}

void radio_print_frequency(void)
{
	unsigned hz = radio_selected_frequency();
	int channel = radio_frequency_channel(hz);

	if (channel >= 0) {
		printf("RF ch %d %u.%u MHz\r\n", channel, hz / 1000000, (hz / 100000) % 10);
	} else {
		printf("RF %u.%06u MHz\r\n", hz / 1000000, hz % 1000000);
	}
}

bool radio_step_frequency(bool up)
{
	unsigned hz = radio_selected_frequency();
	unsigned next;

	if ((up && hz >= CHANNEL_LAST_HZ) || (!up && hz <= CHANNEL_FIRST_HZ)) {
		printf("Channel at limit\r\n");
		return false;
	}
	if (hz < CHANNEL_FIRST_HZ) {
		next = CHANNEL_FIRST_HZ;
	} else if (hz > CHANNEL_LAST_HZ) {
		next = CHANNEL_LAST_HZ;
	} else {
		/* Round to the next grid point strictly in the requested direction. */
		unsigned offset = hz - CHANNEL_FIRST_HZ;
		unsigned step = up ? offset / CHANNEL_STEP_HZ + 1 : (offset - 1) / CHANNEL_STEP_HZ;

		next = radio_channel_hz(step);
	}
	lorahal.standby();
	lorahal.setChannel(next);
	atomic_set(&selected_frequency, next);
	return true;
}

volatile unsigned tickAtIrq;

volatile uint8_t txing;
volatile float rx_rssi;
volatile float rx_snr;
static float rx_rssi_signal;
static bool rx_status_valid;
volatile uint32_t txStartAt;
volatile uint32_t cycleDur;

/* DIO8 interrupt context */
static void radio_irq_callback(void)
{
	tickAtIrq = app_ticks();
}

static void txDoneCB(void)
{
	txing = 0;
#ifdef CONFIG_APP_ADR
	if (adr_enabled()) {
		adr_tx_done();
		return;
	}
#endif
	ui_set_tx_duration((int)(tickAtIrq - txStartAt), (unsigned)cycleDur);
	/* Starts the next packet, or goes back to receive once the PTT is released */
	stream_tx_done();
}

/* Status and length for packets the main loop has not dealt with yet, in
 * order of arrival.  The receiver plays audio in real time while packets
 * arrive faster than that, so a packet (or two: the short last packet of a
 * transmission comes right behind the one before it) can complete while the
 * frames of an earlier one are still being decoded.  Guarded by the radio
 * lock. */
#define RX_DONE_QUEUE_LEN 8
static struct {
	uint8_t length;
	struct radio_rx_metrics metrics;
} rx_done[RX_DONE_QUEUE_LEN];
static uint8_t rx_done_head;
static uint8_t rx_done_count;
static uint32_t rx_done_lost;

int radio_rx_done_peek_metrics(struct radio_rx_metrics *metrics)
{
	int len = -1;

	radio_lock();
	if (rx_done_count > 0) {
		len = rx_done[rx_done_head].length;
		if (metrics) {
			*metrics = rx_done[rx_done_head].metrics;
		}
	}
	radio_unlock();
	return len;
}

int radio_rx_done_peek(void)
{
	return radio_rx_done_peek_metrics(NULL);
}

void radio_rx_done_pop(void)
{
	radio_lock();
	if (rx_done_count > 0) {
		rx_done_head = (rx_done_head + 1) % RX_DONE_QUEUE_LEN;
		rx_done_count--;
	}
	radio_unlock();
}

unsigned radio_rx_done_flush(void)
{
	unsigned n;

	radio_lock();
	n = rx_done_count;
	rx_done_head = 0;
	rx_done_count = 0;
	radio_unlock();
	return n;
}

static void rxDoneCB(uint8_t size, float rssi, float snr, float rssi_signal, bool status_valid)
{
	if (rx_done_count < RX_DONE_QUEUE_LEN) {
		unsigned tail = (rx_done_head + rx_done_count) % RX_DONE_QUEUE_LEN;

		rx_done[tail].length = size;
		rx_done[tail].metrics = (struct radio_rx_metrics) {
			.rssi_signal_half_dbm = (int16_t)(rssi_signal * 2),
			.snr_quarter_db = (int16_t)(snr * 4),
			.valid = status_valid,
		};
		rx_done_count++;
	} else {
		rx_done_lost++;
	}
	rx_rssi = rssi;
	rx_snr = snr;
	rx_rssi_signal = rssi_signal;
	rx_status_valid = status_valid;
	ui_set_rssi_snr(rssi, snr);
	app_wake();
}

static void rxTimeoutCB(void)
{
}

volatile uint8_t fifo_tx_room;      /* flag: TX FIFO has room for more data */
volatile uint8_t fifo_tx_underflow; /* flag: TX FIFO underflow occurred */
volatile uint8_t fifo_rx_overflow;  /* flag: RX FIFO overflow occurred */
volatile uint16_t rx_fifo_read_idx; /* how much data read from RX FIFO so far */

static void fifoTxCB(lr20xx_radio_fifo_flag_t tx_fifo_flags)
{
	if (tx_fifo_flags & LR20XX_RADIO_FIFO_FLAG_UNDERFLOW) {
		fifo_tx_underflow = 1;
	}
	if (tx_fifo_flags & LR20XX_RADIO_FIFO_FLAG_THRESHOLD_LOW) {
		fifo_tx_room = 1;
		/* If streaming TX active, send more data to FIFO */
		if (streaming_tx_active) {
			Send_lr20xx_fifo_continue();
		}
	}
}

static uint32_t fifo_rx_irq_count;
static uint32_t fifo_rx_total_bytes;  /* Debug: total bytes read from RX FIFO */
static uint16_t fifo_rx_max_idx;      /* Debug: max rx_fifo_read_idx reached */
static uint32_t fifo_sw_full_count;   /* software buffer full events */

uint32_t get_fifo_sw_full_count(void) { return fifo_sw_full_count; }

static void fifoRxCB(lr20xx_radio_fifo_flag_t rx_fifo_flags)
{
	if (rx_fifo_flags & LR20XX_RADIO_FIFO_FLAG_OVERFLOW) {
		fifo_rx_overflow = 1;
		/* Clear FIFO to stop interrupt storm - data is corrupted anyway */
		lr20xx_radio_fifo_clear_rx(NULL);
		app_wake();
		return;  /* Don't try to read corrupted data */
	}
	if (rx_fifo_flags & LR20XX_RADIO_FIFO_FLAG_THRESHOLD_HIGH) {
		fifo_rx_irq_count++;
		/* RX FIFO threshold reached - read available data in ONE operation.
		 * At 95 kbps, looping to drain causes data to arrive faster than we read,
		 * leading to overflow. Single read per callback is more efficient. */
		uint16_t fifo_level;
		uint16_t max_read = (streaming_cfg.packets_per_frame > 1) ?
				    LR20XX_BUF_SIZE : (lora_payload_length * 2);
#ifdef CONFIG_APP_ADR
		if (adr_enabled()) {
			max_read = LR20XX_BUF_SIZE;
		}
#endif

		/* Check if software buffer is full - if so, clear hardware FIFO to prevent overflow.
		 * This loses data but maintains buffer consistency. The decode loop will handle
		 * resync via sequence number tracking. */
		if (rx_fifo_read_idx >= max_read) {
			lr20xx_radio_fifo_clear_rx(NULL);
			fifo_sw_full_count++;
#ifdef CONFIG_APP_ADR
			if (adr_enabled()) {
				fifo_rx_overflow = 1;
				app_wake();
			}
#endif
			return;  /* Buffer full - decoder severely behind */
		}

		if (lr20xx_radio_fifo_get_rx_level(NULL, &fifo_level) != LR20XX_STATUS_OK) {
			return;  /* FIFO query failed */
		}

		if (fifo_level == 0) {
			return;  /* FIFO empty */
		}

		uint16_t space_left = max_read - rx_fifo_read_idx;
		if (fifo_level > space_left) {
			fifo_level = space_left;  /* Limit to available space */
		}

		if (fifo_level > 0 && (rx_fifo_read_idx + fifo_level) <= LR20XX_BUF_SIZE) {
			lr20xx_radio_fifo_read_rx(NULL, &LR20xx_rx_buf[rx_fifo_read_idx], fifo_level);
			rx_fifo_read_idx += fifo_level;
			fifo_rx_total_bytes += fifo_level;
			if (rx_fifo_read_idx > fifo_rx_max_idx) {
				fifo_rx_max_idx = rx_fifo_read_idx;
			}
			app_wake();  /* frames may be ready to decode */
		}
	}
}

uint32_t get_fifo_rx_irq_count(void) { return fifo_rx_irq_count; }
uint32_t get_fifo_rx_total_bytes(void) { return fifo_rx_total_bytes; }
uint16_t get_fifo_rx_max_idx(void) { return fifo_rx_max_idx; }
void reset_fifo_rx_debug(void) { fifo_rx_total_bytes = 0; fifo_rx_max_idx = 0; }

static const RadioEvents_t rev = {
	/* DioPin_top_half */   radio_irq_callback,
	/* TxDone_topHalf */    NULL,
	/* TxDone_botHalf */    txDoneCB,
	/* TxTimeout  */        NULL,
	/* RxDone  */           rxDoneCB,
	/* RxTimeout  */        rxTimeoutCB,
	/* RxError  */          NULL,
	/* FhssChangeChannel  */NULL,
	/* CadDone  */          NULL
};

/* The chip reports half-dBm RSSI and quarter-dB SNR. */
static void print_rx_metric(const char *label, int hundredths, const char *unit)
{
	printf(" %s=%s%d.%02d %s", label, hundredths < 0 ? "-" : "",
	       abs(hundredths) / 100, abs(hundredths) % 100, unit);
}

void radio_print_last_rx(void)
{
	radio_lock();
	bool valid = rx_status_valid;
	int rssi = (int)(rx_rssi * 100.0f);
#ifndef MODEM_FSK
	int rssi_signal = (int)(rx_rssi_signal * 100.0f);
	int snr = (int)(rx_snr * 100.0f);
#endif
	radio_unlock();

	if (!valid) {
		printf("Last RX packet: metrics unavailable\r\n");
		return;
	}

	printf("Last RX packet:");
#ifdef MODEM_FSK
	print_rx_metric("rssi_avg", rssi, "dBm");
#else
	print_rx_metric("rssi_pkt", rssi, "dBm");
	print_rx_metric("rssi_signal_pkt", rssi_signal, "dBm");
	print_rx_metric("SNR", snr, "dB");
#endif
	printf("\r\n");
}

void radio_print_status(void)
{
	lorahal.printOpMode();
	printf("%uKHz SF%u ", get_bw_khz_lr20xx(), get_sf_lr20xx());
	printf("%luHz\r\n", (unsigned long)get_freq_hz_lr20xx());
	radio_print_frequency();
}

/* Caller holds the radio lock. */
void radio_configure_fixed_fifo(void)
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

void start_radio(void)
{
	radio_lock();

	sethal_lr20xx();
	LR20xx_fifoTx = fifoTxCB;
	LR20xx_fifoRx = fifoRxCB;

	lorahal.init(&rev);

	lorahal.standby();

#ifdef MODEM_FSK
	/* Calculate FSK bitrate based on Opus frame size and rate.
	 * FSK_bitrate = (payload_bits + overhead_bits) * frames_per_sec * margin
	 * Overhead: ~96 bits (40 preamble + 32 sync + 8 length + 16 CRC)
	 * Add 50% margin for timing tolerance (multi-frame modes need more headroom) */
	{
		uint32_t payload_bits = _bytes_per_frame * 8;
		uint32_t overhead_bits = 96;
		uint32_t bits_per_frame = payload_bits + overhead_bits;
		/* bitrate_bps = bits_per_frame * frames_per_sec * 1.5 (50% margin) */
		uint32_t fsk_bitrate_bps = (bits_per_frame * frames_per_sec * 15) / 10;
		uint32_t fsk_bitrate_kbps = (fsk_bitrate_bps + 999) / 1000;  /* round up */

		printf("FSK: %u bytes/frame * %u fps -> %u kbps\r\n",
		       _bytes_per_frame, frames_per_sec, fsk_bitrate_kbps);
		lorahal.loRaModemConfig(fsk_bitrate_kbps, 0, 0);
	}
#else
	lorahal.loRaModemConfig(lora_bw_khz, sf_at_500KHz, 1);
#endif

	lorahal.setChannel(radio_selected_frequency());
	radio_print_frequency();

	lorahal.set_tx_dbm(CONFIG_APP_TX_DBM);
#if defined(CONFIG_APP_ADR) && CONFIG_APP_ADR_BENCH_TX_ROW != 0
	_Static_assert(CONFIG_APP_ADR_BENCH_TX_ROW == 1 || CONFIG_APP_ADR_BENCH_TX_ROW == 3 ||
		       CONFIG_APP_ADR_BENCH_TX_ROW >= 5, "Undefined ADR bench PA row");
	if (!radio_bench_set_row(CONFIG_APP_ADR_BENCH_TX_ROW)) {
		printf("ADR boot PA row %d failed\r\n", CONFIG_APP_ADR_BENCH_TX_ROW);
		k_panic();
	}
	printf("ADR boot PA row %d\r\n", CONFIG_APP_ADR_BENCH_TX_ROW);
#endif

#ifdef MODEM_FSK
	/* FSK packet config: preamble in bits, variable length, CRC on */
	lorahal.loRaPacketConfig(40, false, true, false);
#else
	/*                     preambleLen, fixLen, crcOn, invIQ */
	lorahal.loRaPacketConfig(8, false, false, false);      /* crcOff */
#endif

	lorahal.postcfgreadback();

	radio_unlock();
}
