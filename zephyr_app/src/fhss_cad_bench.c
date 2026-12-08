/* Conducted CAD and single-channel acquisition measurements. */
#include "fhss_cad_bench.h"

#include <string.h>

#include "adr_format.h"
#include "app.h"
#include "lr20xx.h"
#include "lr20xx_board.h"
#include "lr20xx_radio_common.h"
#include "lr20xx_radio_fifo.h"
#include "lr20xx_radio_lora.h"
#include "lr20xx_system.h"
#include "radio.h"

#define CHANNELS 50
#define START_HZ 902200000U
#define STEP_HZ 520000U
#define SIGNAL_CHANNEL 30
#define TRIALS 100
#define SYNC_BYTES 5
#define SYNC_MARKER 0xc7
#define ACQUIRE_TIMEOUT_MS 420

enum bench_mode {
	BENCH_IDLE,
	BENCH_NOISE,
	BENCH_ACQUIRE,
	BENCH_TRANSMIT,
};

static const uint16_t preambles[] = { 363, 170, 79 };
static const uint8_t peaks[][2] = { { 60, 56 }, { 64, 58 }, { 64, 58 } };

static bool enabled, waiting_rx, waiting_tx, pending_end, sweep_detected;
static enum bench_mode mode;
static unsigned setting;
static uint32_t deadline, sweep_start;
static uint32_t operation_deadline;
static unsigned channel, target;
static uint64_t elapsed_cycles;
static uint32_t sweep_cycles_max;
static unsigned sweeps, detected_sweeps, detections, on_channel, off_channel;
static unsigned sent, received, wrong, stalled;
static bool seen[TRIALS];

static unsigned sf_index(void)
{
	return setting / 8;
}

static unsigned symbol_count(void)
{
	return 1 + (setting / 4) % 2;
}

static void flush_rx(void)
{
	ASSERT_LR20XX_RC(lr20xx_radio_fifo_clear_rx(NULL));
	rx_fifo_read_idx = 0;
	radio_rx_done_flush();
	fifo_rx_overflow = 0;
}

static void stop(void)
{
	mode = BENCH_IDLE;
	waiting_rx = false;
	waiting_tx = false;
	lorahal.standby();
	flush_rx();
	ASSERT_LR20XX_RC(lr20xx_system_clear_irq_status(NULL, LR20XX_SYSTEM_IRQ_ALL_MASK));
}

static void configure(void)
{
	lorahal.standby();
	flush_rx();
	lorahal.loRaModemConfig(125, 7 + sf_index(), 1);
	lorahal.loRaPacketConfig(preambles[sf_index()], false, false, false);
	ASSERT_LR20XX_RC(lr20xx_radio_common_set_rx_tx_fallback_mode(
		NULL, LR20XX_RADIO_FALLBACK_STDBY_XOSC));
	ASSERT_LR20XX_RC(lr20xx_system_clear_irq_status(NULL, LR20XX_SYSTEM_IRQ_ALL_MASK));
}

static void start_cad(void)
{
	if (channel == 0) {
		sweep_start = k_cycle_get_32();
	}
	unsigned hz = START_HZ + channel * STEP_HZ;
	operation_deadline = app_ticks() + 100;

	if (lr20xx_radio_common_set_rf_freq(NULL, hz) != LR20XX_STATUS_OK ||
	    lr20xx_radio_lora_set_cad(NULL) != LR20XX_STATUS_OK) {
		stalled++;
		pending_end = true;
		mode = BENCH_IDLE;
	}
}

static void advance_sweep(void)
{
	channel++;
	if (channel == CHANNELS) {
		uint32_t cycles = k_cycle_get_32() - sweep_start;

		sweeps++;
		detected_sweeps += sweep_detected;
		sweep_detected = false;
		elapsed_cycles += cycles;
		sweep_cycles_max = MAX(sweep_cycles_max, cycles);
		channel = 0;
		if (mode == BENCH_NOISE && sweeps >= target) {
			mode = BENCH_IDLE;
			pending_end = true;
			return;
		}
	}
	start_cad();
}

static void cad_done(bool detected)
{
	if (mode != BENCH_NOISE && mode != BENCH_ACQUIRE) {
		return;
	}
	if (detected) {
		detections++;
		sweep_detected = true;
		on_channel += channel == SIGNAL_CHANNEL;
		off_channel += channel != SIGNAL_CHANNEL;
		if (mode == BENCH_ACQUIRE) {
			flush_rx();
			waiting_rx = true;
			deadline = app_ticks() + ACQUIRE_TIMEOUT_MS + 15;
			return;
		}
	}
	advance_sweep();
}

static void start(enum bench_mode test, unsigned count)
{
	stop();
	configure();
	mode = test;
	target = count;
	channel = 0;
	sweeps = detected_sweeps = detections = on_channel = off_channel = 0;
	elapsed_cycles = sweep_cycles_max = 0;
	sent = received = wrong = stalled = 0;
	pending_end = sweep_detected = false;
	memset(seen, 0, sizeof(seen));
	if (test == BENCH_TRANSMIT) {
		lorahal.setChannel(START_HZ + SIGNAL_CHANNEL * STEP_HZ);
		deadline = app_ticks();
		return;
	}
	const lr20xx_radio_lora_cad_params_t params = {
		.cad_symb_nb = symbol_count(),
		.pnr_delta = (setting & 2 ? 8 : 0) | (setting & 1 ? 0x10 : 0),
		.cad_exit_mode = test == BENCH_ACQUIRE ? LR20XX_RADIO_LORA_CAD_EXIT_MODE_RX :
			LR20XX_RADIO_LORA_CAD_EXIT_MODE_STANDBYRC,
		.cad_timeout_in_pll_step = ACQUIRE_TIMEOUT_MS * 32,
		.cad_detect_peak = peaks[sf_index()][symbol_count() - 1],
	};

	ASSERT_LR20XX_RC(lr20xx_radio_lora_configure_cad_params(NULL, &params));
	LR20xx_setStandby(LR20XX_SYSTEM_STANDBY_MODE_XOSC);
}

static void report(const char *label)
{
	uint64_t total_us = k_cyc_to_us_floor64(elapsed_cycles);

	printf("FHSS CAD %s: index=%u sf=%u symbols=%u fast=%u preamble_only=%u "
	       "sweeps=%u hit_sweeps=%u hits=%u on=%u off=%u avg_us=%u max_us=%u "
	       "sent=%u received=%u wrong=%u stalled=%u\r\n",
	       label, setting, 7 + sf_index(), symbol_count(), !!(setting & 2), setting & 1,
	       sweeps, detected_sweeps, detections, on_channel, off_channel,
	       sweeps ? (unsigned)(total_us / sweeps) : 0,
	       (unsigned)k_cyc_to_us_floor64(sweep_cycles_max), sent, received, wrong, stalled);
}

bool fhss_cad_bench_enabled(void)
{
	return enabled;
}

void fhss_cad_bench_enter(void)
{
	radio_lock();
	stop();
	enabled = true;
	LR20xx_cadDone = cad_done;
	const lr20xx_radio_common_front_end_calibration_value_t calibration[] = {
		{ .frequency_in_hertz = 908000000, .rx_path = LR20XX_RADIO_COMMON_RX_PATH_LF },
		{ .frequency_in_hertz = 916000000, .rx_path = LR20XX_RADIO_COMMON_RX_PATH_LF },
		{ .frequency_in_hertz = 924000000, .rx_path = LR20XX_RADIO_COMMON_RX_PATH_LF },
	};

	ASSERT_LR20XX_RC(lr20xx_radio_common_calibrate_front_end_helper(
		NULL, calibration, ARRAY_SIZE(calibration)));
	ASSERT_LR20XX_RC(lr20xx_system_set_dio_irq_cfg(
		NULL, LR20XX_SYSTEM_DIO_8, LR20XX_APP_NORMAL_IRQS | LR20XX_SYSTEM_IRQ_CAD_DONE));
	radio_unlock();
	printf("FHSS CAD bench on, 0..9/a..n settings, M noise, S acquire, G/J burst, ? stats, X stop, H exit\r\n");
}

void fhss_cad_bench_leave(void)
{
	radio_lock();
	stop();
	enabled = false;
	pending_end = false;
	LR20xx_cadDone = NULL;
	lorahal.setChannel(CONFIG_APP_RF_FREQ_HZ);
	lorahal.loRaPacketConfig(8, false, false, false);
	ASSERT_LR20XX_RC(lr20xx_radio_common_set_rx_tx_fallback_mode(
		NULL, LR20XX_RADIO_FALLBACK_STDBY_RC));
	ASSERT_LR20XX_RC(lr20xx_system_set_dio_irq_cfg(
		NULL, LR20XX_SYSTEM_DIO_8, LR20XX_APP_NORMAL_IRQS));
	radio_unlock();
	printf("FHSS CAD bench off\r\n");
}

void fhss_cad_bench_command(uint8_t key)
{
	radio_lock();
	if (key == '?') {
		report("stats");
	} else if (key == 'X') {
		stop();
		report("stopped");
	} else if (mode == BENCH_IDLE) {
		switch (key) {
		case 'M':
			start(BENCH_NOISE, 1000);
			break;
		case 'N':
			start(BENCH_NOISE, 200);
			break;
		case 'S':
			start(BENCH_ACQUIRE, 0);
			break;
		case 'G':
			start(BENCH_TRANSMIT, TRIALS);
			break;
		case 'J':
			start(BENCH_TRANSMIT, 20);
			break;
		default:
			if (key >= '0' && key <= '9') {
				setting = key - '0';
			} else if (key >= 'a' && key <= 'n') {
				setting = 10 + key - 'a';
			}
			break;
		}
		report("started");
		if (mode == BENCH_NOISE || mode == BENCH_ACQUIRE) {
			start_cad();
		}
	}
	radio_unlock();
}

void fhss_cad_bench_tx_done(void)
{
	if (mode != BENCH_TRANSMIT || !waiting_tx) {
		return;
	}
	waiting_tx = false;
	/* Vary the burst start with respect to the receiver's channel sweep. */
	deadline = app_ticks() + 42 + ((sent * 137U + 53) % 211);
}

void fhss_cad_bench_service(void)
{
	radio_lock();
	if (((mode == BENCH_NOISE || (mode == BENCH_ACQUIRE && !waiting_rx)) ||
	     (mode == BENCH_TRANSMIT && waiting_tx)) &&
	    (int32_t)(app_ticks() - operation_deadline) >= 0) {
		stalled++;
		stop();
		pending_end = true;
	}
	if (pending_end) {
		pending_end = false;
		report("done");
	}
	if (waiting_rx) {
		int size = radio_rx_done_peek();

		if (size >= 0) {
			unsigned seq = (LR20xx_rx_buf[1] << 8) | LR20xx_rx_buf[2];
			bool valid = size == SYNC_BYTES && rx_fifo_read_idx >= SYNC_BYTES &&
				LR20xx_rx_buf[0] == SYNC_MARKER && seq < TRIALS &&
				LR20xx_rx_buf[3] == 7 + sf_index() &&
				LR20xx_rx_buf[4] == adr_payload_crc(LR20xx_rx_buf, SYNC_BYTES - 1);

			if (valid && channel == SIGNAL_CHANNEL && !seen[seq]) {
				received++;
				seen[seq] = true;
			} else {
				wrong++;
			}
		}
		if (size >= 0 || (int32_t)(app_ticks() - deadline) >= 0) {
			waiting_rx = false;
			LR20xx_setStandby(LR20XX_SYSTEM_STANDBY_MODE_XOSC);
			flush_rx();
			advance_sweep();
		}
	}
	if (mode == BENCH_TRANSMIT && !waiting_tx && (int32_t)(app_ticks() - deadline) >= 0) {
		if (sent == target) {
			stop();
			report("done");
		} else {
			LR20xx_tx_buf[0] = SYNC_MARKER;
			LR20xx_tx_buf[1] = sent >> 8;
			LR20xx_tx_buf[2] = sent;
			LR20xx_tx_buf[3] = 7 + sf_index();
			LR20xx_tx_buf[4] = adr_payload_crc(LR20xx_tx_buf, SYNC_BYTES - 1);
			if (lorahal.send(SYNC_BYTES) == 0) {
				waiting_tx = true;
				operation_deadline = app_ticks() + 450;
				sent++;
			} else {
				stalled++;
				stop();
				report("done");
			}
		}
	}
	radio_unlock();
}
