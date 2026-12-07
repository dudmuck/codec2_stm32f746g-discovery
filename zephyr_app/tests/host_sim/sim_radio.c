/*
 * Simulated LR2021 behind the Semtech HAL (stands in for lr20xx_hal_zephyr.c).
 *
 * Models: the 256-byte TX and RX FIFOs with their threshold / overflow /
 * underflow flags, the system IRQ status and the DIO8 line, LoRa time on air
 * (bytes leave the TX FIFO at the on-air byte rate), and continuous receive.
 * "The air" is a pipe from the transmitting process to the receiving one.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <zephyr/kernel.h>

#include "app.h"
#include "adr_format.h"
#include "lr20xx.h"
#include "lr20xx_board.h"
#include "lr20xx_hal.h"
#include "lr20xx_radio_fifo_types.h"
#include "lr20xx_radio_lora.h"
#include "lr20xx_system_types.h"

lr20xx_stat_t stat;
uint16_t bad_command;
volatile uint8_t dio8_irq_pending;

static pthread_mutex_t radio_mutex;
static K_SEM_DEFINE(radio_irq_sem, 0, 1);

static pthread_mutex_t chip = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t chip_cv = PTHREAD_COND_INITIALIZER;
static int mode = LR20XX_SYSTEM_CHIP_MODE_STBY_RC;
static uint32_t irq_status, dio8_mask;
static int dio8_level;
static uint8_t rxf[256], txf[256];
static unsigned rx_head, rx_level, tx_head, tx_level;
static uint8_t rx_flags, tx_flags, rx_en, tx_en;
static unsigned rx_hi_thr, tx_lo_thr;
static lr20xx_radio_lora_mod_params_t mod;
static lr20xx_radio_lora_pkt_params_t pkt;
static unsigned tx_gen;
static int tx_pending;
static unsigned rx_pkt_len, rx_cur_len;
static uint8_t rx_snr_quarter_db;
static int rx_receiving;
static uint64_t rx_ready_at;
static const char *adr_fault;
static unsigned fault_over, over_number;
static const char *snr_script;
static bool model_loss;
static int over_snr = 40;
static unsigned snr_jitter;
static uint32_t snr_seed = 7;
static uint32_t loss_seed = 1;
static bool injected;
static int level_irq;           /* SIM_LEVEL_IRQ=1: threshold flags are level, not edge */
static const char *air_out_path, *air_in_path;
static int air_fd = -1;         /* to the other node */

unsigned sim_air_packets, sim_air_bytes, sim_tx_underflow_bytes, sim_rx_overflow_bytes;
unsigned sim_irq_edges, sim_rx_pkts, sim_rx_bytes, sim_tx_aborts;

void sim_radio_setup(const char *out_path, const char *in_path)
{
	pthread_mutexattr_t a;

	pthread_mutexattr_init(&a);
	pthread_mutexattr_settype(&a, PTHREAD_MUTEX_RECURSIVE);
	pthread_mutex_init(&radio_mutex, &a);
	air_out_path = out_path;
	air_in_path = in_path;
	level_irq = getenv("SIM_LEVEL_IRQ") != NULL;
	adr_fault = getenv("SIM_DROP_ADR");
	const char *fault_at = getenv("SIM_DROP_ADR_OVER");

	fault_over = fault_at ? strtoul(fault_at, NULL, 10) : 0;
	snr_script = getenv("SIM_ADR_SNR");
	model_loss = snr_script != NULL && *snr_script != '\0';
	const char *jitter = getenv("SIM_ADR_JITTER_QDB");

	if (jitter) {
		char *end;
		unsigned long value = strtoul(jitter, &end, 10);

		if (end == jitter || *end || value > 32) {
			fprintf(stderr, "SIM: invalid quarter-dB SNR jitter: %s\n", jitter);
			exit(2);
		}
		snr_jitter = value;
	}
}

/* ---- IRQ line (chip mutex held) ---- */

static void update_dio8(void)
{
	int lvl = (irq_status & dio8_mask) != 0;

	if (lvl && !dio8_level) {
		dio8_level = 1;
		sim_irq_edges++;
		/* what dio8_isr() does on the target */
		if (LR20xx_dio8_topHalf != NULL) {
			LR20xx_dio8_topHalf();
		} else {
			dio8_irq_pending = 1;
		}
		k_sem_give(&radio_irq_sem);
	} else {
		dio8_level = lvl;
	}
}

static void raise_irq(uint32_t bits)
{
	irq_status |= bits;
	update_dio8();
}

static void rx_flag(uint8_t f)
{
	rx_flags |= f;
	if (f & rx_en) {
		raise_irq(LR20XX_SYSTEM_IRQ_FIFO_RX);
	}
}

static void tx_flag(uint8_t f)
{
	tx_flags |= f;
	if (f & tx_en) {
		raise_irq(LR20XX_SYSTEM_IRQ_FIFO_TX);
	}
}

static void rx_push(uint8_t b)
{
	unsigned before = rx_level;

	if (rx_level == sizeof(rxf)) {
		sim_rx_overflow_bytes++;
		rx_flag(LR20XX_RADIO_FIFO_FLAG_OVERFLOW);
		return;
	}
	rxf[(rx_head + rx_level) % sizeof(rxf)] = b;
	rx_level++;
	if (rx_hi_thr && rx_level >= rx_hi_thr && (level_irq || before < rx_hi_thr)) {
		rx_flag(LR20XX_RADIO_FIFO_FLAG_THRESHOLD_HIGH);
	}
}

static void tx_pop(uint8_t *b)
{
	unsigned before = tx_level;

	if (tx_level == 0) {
		sim_tx_underflow_bytes++;
		tx_flag(LR20XX_RADIO_FIFO_FLAG_UNDERFLOW);
		*b = 0xee;
		return;
	}
	*b = txf[tx_head];
	tx_head = (tx_head + 1) % sizeof(txf);
	tx_level--;
	if (tx_level <= tx_lo_thr && (level_irq || before > tx_lo_thr)) {
		tx_flag(LR20XX_RADIO_FIFO_FLAG_THRESHOLD_LOW);
	}
}

/* ---- the air ---- */

static void air_send(uint8_t type, uint8_t val, uint8_t modulation)
{
	uint8_t m[3] = { type, val, modulation };

	if (air_fd >= 0 && write(air_fd, m, sizeof(m)) != sizeof(m)) {
		air_fd = -1;
	}
}

static unsigned bw_hz(void)
{
	switch (mod.bw) {
	case LR20XX_RADIO_LORA_BW_125: return 125000;
	case LR20XX_RADIO_LORA_BW_203: return 203125;
	case LR20XX_RADIO_LORA_BW_250: return 250000;
	case LR20XX_RADIO_LORA_BW_406: return 406250;
	case LR20XX_RADIO_LORA_BW_500: return 500000;
	case LR20XX_RADIO_LORA_BW_812: return 812500;
	case LR20XX_RADIO_LORA_BW_1000: return 1000000;
	default: return 62500;
	}
}

static bool peek_adr_header(unsigned len, struct adr_header *header)
{
	uint8_t wire_header[ADR_HEADER_BYTES];

	unsigned header_bytes = len == ADR_ANNOUNCE_BYTES ? ADR_ANNOUNCE_BYTES : ADR_HEADER_BYTES;

	if (len < header_bytes || tx_level < header_bytes) {
		return false;
	}
	for (unsigned i = 0; i < header_bytes; i++) {
		wire_header[i] = txf[(tx_head + i) % sizeof(txf)];
	}
	return len == ADR_ANNOUNCE_BYTES ? adr_announce_decode(header, wire_header) :
		adr_header_decode(header, wire_header);
}

static void sim_adr_begin_over(void)
{
	over_number++;
	if (model_loss && *snr_script) {
		char *end;
		long value = strtol(snr_script, &end, 10);

		if (end == snr_script || value < -128 || value > 127 || (*end && *end != ',')) {
			fprintf(stderr, "SIM: invalid SNR script at %s\n", snr_script);
			exit(2);
		}
		over_snr = value;
		snr_script = *end == ',' ? end + 1 : end;
	}
}

/* A repeatable packet loss curve referenced to the measured 1% thresholds.
 * The SF12 threshold applies to the announce, regardless of its voice rung. */
static int sim_packet_snr(void)
{
	if (!snr_jitter) {
		return over_snr;
	}
	snr_seed = snr_seed * 1664525u + 1013904223u;
	int offset = (int)((snr_seed >> 16) % (2 * snr_jitter + 1)) - (int)snr_jitter;

	return CLAMP(over_snr + offset, -128, 127);
}

static bool sim_adr_drop(const struct adr_header *header, int snr)
{
	static const unsigned loss_percent[] = { 1, 3, 10, 18, 30, 42, 55, 70, 85, 95, 100 };

	unsigned rung = header->announce ? ADR_RUNG_COUNT - 1 : header->rung_id;
	if (rung >= ADR_RUNG_COUNT) {
		return false;
	}
	int margin = snr - adr_required_snr(rung);

	if (margin > 0) {
		return false;
	}
	if ((unsigned)-margin >= sizeof(loss_percent) / sizeof(loss_percent[0])) {
		return true;
	}
	loss_seed = loss_seed * 1664525u + 1013904223u;
	return (loss_seed >> 16) % 100 < loss_percent[-margin];
}

/* Inject one named fault without changing the transmitter's timeline. */
static bool inject_adr_fault(const struct adr_header *header, unsigned *air_len,
			    int *corrupt_at, int *snr)
{
	if (adr_fault == NULL || injected || (fault_over && fault_over != over_number)) {
		return false;
	}
	if (header->announce && strcmp(adr_fault, "announce_crc") == 0) {
		*corrupt_at = ADR_ANNOUNCE_BYTES - 1;
		injected = true;
	} else if (header->announce && strcmp(adr_fault, "announce_short") == 0) {
		*air_len = ADR_ANNOUNCE_BYTES - 1;
		injected = true;
	} else if (header->announce &&
		   (strcmp(adr_fault, "announce_gate_at") == 0 ||
		    strcmp(adr_fault, "announce_gate_below") == 0)) {
		*snr = adr_gate_snr(header->rung_id) - (strcmp(adr_fault, "announce_gate_below") == 0);
		injected = true;
	} else if (!header->announce && !header->end && strcmp(adr_fault, "header") == 0) {
		*corrupt_at = ADR_HEADER_BYTES - 1;
		injected = true;
	} else if (!header->announce && !header->end &&
		   (strcmp(adr_fault, "payload") == 0 ||
		    (strcmp(adr_fault, "payload_right") == 0 && (header->seq & 1)) ||
		    strcmp(adr_fault, "fade") == 0)) {
		*corrupt_at = ADR_HEADER_BYTES + 2;
		if (strcmp(adr_fault, "fade") == 0) {
			*snr = -120;
		}
		injected = true;
	} else if (!header->announce && *air_len > ADR_HEADER_BYTES &&
		   (strcmp(adr_fault, "check_byte") == 0 ||
		    (header->end && strcmp(adr_fault, "check_end") == 0))) {
		*corrupt_at = *air_len - ADR_PAYLOAD_CHECK_BYTES;
		injected = true;
	} else if (!header->announce && !header->end && header->rung_id < ADR_RUNG_COUNT &&
		   (strcmp(adr_fault, "gate_at") == 0 || strcmp(adr_fault, "gate_below") == 0)) {
		/* Keep the content intact to distinguish gate concealment from loss. */
		*snr = adr_required_snr(header->rung_id) - 5 - (strcmp(adr_fault, "gate_below") == 0);
		injected = true;
	} else if ((header->announce && strcmp(adr_fault, "announce") == 0) ||
		   (header->end && strcmp(adr_fault, "end") == 0) ||
		   (!header->announce && !header->end && strcmp(adr_fault, "stream") == 0)) {
		injected = true;
		return true;
	}
	return false;
}

static void *chip_tx_thread(void *arg)
{
	(void)arg;
	air_fd = open(air_out_path, O_WRONLY);

	for (;;) {
		unsigned gen, len, air_len;
		uint64_t t0, toa_us, hdr_us;
		bool aborted = false, drop = false;
		int corrupt_at = -1, snr = 40;
		uint8_t modulation;
		struct adr_header header;

		pthread_mutex_lock(&chip);
		while (!tx_pending) {
			pthread_cond_wait(&chip_cv, &chip);
		}
		tx_pending = 0;
		gen = tx_gen;
		len = pkt.pld_len_in_bytes;
		air_len = len;
		modulation = (mod.sf << 4) | mod.bw;
		if ((model_loss || adr_fault) && peek_adr_header(len, &header)) {
			if (header.announce) {
				sim_adr_begin_over();
			}
			if (model_loss) {
				snr = sim_packet_snr();
				drop = sim_adr_drop(&header, snr);
			}
			drop |= inject_adr_fault(&header, &air_len, &corrupt_at, &snr);
		}
		if (mod.bw == LR20XX_RADIO_LORA_BW_500) {
			snr = MIN(INT8_MAX, snr + ADR_500_KHZ_SNR_OFFSET_QDB);
		}
		toa_us = (uint64_t)lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &mod) * 1000u;
		/* preamble + sync (4.25 symbols) + header block (8 symbols) */
		hdr_us = (uint64_t)((pkt.preamble_len_in_symb + 12.25) * (1u << mod.sf) * 1e6 / bw_hz());
		if (hdr_us > toa_us * 9 / 10) {
			hdr_us = toa_us / 2;
		}
		pthread_mutex_unlock(&chip);

		t0 = sim_now_us();
		if (!drop) {
			air_send('S', air_len, modulation);
		}
		sim_air_packets++;
		for (unsigned i = 0; i < len && !aborted; i++) {
			uint8_t b;

			sim_sleep_until_us(t0 + hdr_us + (toa_us - hdr_us) * i / len);
			pthread_mutex_lock(&chip);
			if (gen != tx_gen) {
				aborted = true;
			} else {
				tx_pop(&b);
			}
			pthread_mutex_unlock(&chip);
			if (!aborted) {
				if (!drop && i < air_len) {
					air_send('B', b ^ (i == (unsigned)corrupt_at ? 1 : 0), 0);
				}
				sim_air_bytes++;
			}
		}
		if (!aborted) {
			sim_sleep_until_us(t0 + toa_us);
			pthread_mutex_lock(&chip);
			if (gen == tx_gen) {
				mode = LR20XX_SYSTEM_CHIP_MODE_STBY_RC;     /* fallback mode */
				raise_irq(LR20XX_SYSTEM_IRQ_TX_DONE);
			} else {
				aborted = true;
			}
			pthread_mutex_unlock(&chip);
		}
		if (aborted) {
			sim_tx_aborts++;
			if (!drop) {
				air_send('A', 0, 0);
			}
		} else if (!drop) {
			air_send('E', (uint8_t)snr, 0);
		}
	}
	return NULL;
}

static void *chip_rx_thread(void *arg)
{
	uint8_t m[3];
	int fd;

	(void)arg;
	fd = open(air_in_path, O_RDONLY);

	while (read(fd, m, sizeof(m)) == sizeof(m)) {
		pthread_mutex_lock(&chip);
		switch (m[0]) {
		case 'S':
			/* The LR2021 rejects an explicit header above the nonzero
			 * payload limit left in its shared TX/RX packet settings. */
			rx_receiving = 0;
			if (mode == LR20XX_SYSTEM_CHIP_MODE_RX && sim_now_us() >= rx_ready_at &&
			    m[2] == ((mod.sf << 4) | mod.bw) &&
			    (pkt.pld_len_in_bytes == 0 || m[1] <= pkt.pld_len_in_bytes)) {
				rx_receiving = 1;
				rx_cur_len = m[1];
			}
			break;
		case 'B':
			if (rx_receiving && mode == LR20XX_SYSTEM_CHIP_MODE_RX) {
				rx_push(m[1]);
				sim_rx_bytes++;
			}
			break;
		case 'E':
			if (rx_receiving && mode == LR20XX_SYSTEM_CHIP_MODE_RX) {
				rx_receiving = 0;
				rx_pkt_len = rx_cur_len;
				rx_snr_quarter_db = m[1];
				sim_rx_pkts++;
				raise_irq(LR20XX_SYSTEM_IRQ_RX_DONE);   /* continuous RX: stays in RX */
			}
			break;
		default:
			rx_receiving = 0;
			break;
		}
		pthread_mutex_unlock(&chip);
	}
	return NULL;
}

/* ---- board glue (same shape as lr20xx_hal_zephyr.c) ---- */

void radio_lock(void) { pthread_mutex_lock(&radio_mutex); }
void radio_unlock(void) { pthread_mutex_unlock(&radio_mutex); }
bool lr20xx_board_busy(void) { return false; }
bool lr20xx_board_dio8(void) { return dio8_level != 0; }
void lr20xx_board_set_nreset(bool asserted) { (void)asserted; }

static void *radio_thread_fn(void *arg)
{
	(void)arg;
	for (;;) {
		k_sem_take(&radio_irq_sem, K_MSEC(50));
		radio_lock();
		if (LR20xx_service()) {
			k_sem_give(&radio_irq_sem);
			radio_unlock();
			k_msleep(1);
			continue;
		}
		radio_unlock();
	}
	return NULL;
}

void init_lr20xx(void)
{
}

void lr20xx_board_irq_start(void)
{
	static bool started;

	if (!started) {
		pthread_t t;

		started = true;
		pthread_create(&t, NULL, radio_thread_fn, NULL);
		pthread_create(&t, NULL, chip_tx_thread, NULL);
		pthread_create(&t, NULL, chip_rx_thread, NULL);
	}
	k_sem_give(&radio_irq_sem);
}

/* ---- Semtech HAL ---- */

static uint32_t be32(const uint8_t *p)
{
	return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void set_stat(void)
{
	stat.word = 0;
	stat.bits.chip_mode = mode;
	stat.bits.command_status = LR20XX_SYSTEM_CMD_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_write(const void *context, const uint8_t *cmd, const uint16_t clen,
				     const uint8_t *data, const uint16_t dlen)
{
	uint16_t op = (cmd[0] << 8) | cmd[1];

	(void)context;
	(void)clen;
	radio_lock();
	pthread_mutex_lock(&chip);
	set_stat();
	switch (op) {
	case 0x0002:    /* write TX FIFO */
		for (unsigned i = 0; i < dlen; i++) {
			if (tx_level == sizeof(txf)) {
				tx_flag(LR20XX_RADIO_FIFO_FLAG_OVERFLOW);
				printf("SIM: TX FIFO OVERFLOW\r\n");
				break;
			}
			txf[(tx_head + tx_level) % sizeof(txf)] = data[i];
			tx_level++;
		}
		break;
	case 0x011E: rx_head = rx_level = 0; break;
	case 0x011F: tx_head = tx_level = 0; break;
	case 0x011A:
		rx_en = cmd[2];
		tx_en = cmd[3];
		rx_hi_thr = (cmd[4] << 8) | cmd[5];
		tx_lo_thr = (cmd[6] << 8) | cmd[7];
		break;
	case 0x0114: rx_flags &= ~cmd[2]; tx_flags &= ~cmd[3]; break;
	case 0x0115:
		if (cmd[2] == LR20XX_SYSTEM_DIO_8) {
			dio8_mask = be32(&cmd[3]);
			update_dio8();
		}
		break;
	case 0x0116: irq_status &= ~be32(&cmd[2]); update_dio8(); break;
	case 0x0128:    /* standby */
		if (mode == LR20XX_SYSTEM_CHIP_MODE_TX) {
			tx_gen++;
		}
		mode = LR20XX_SYSTEM_CHIP_MODE_STBY_RC;
		rx_receiving = 0;
		break;
	case 0x020C:
		mode = LR20XX_SYSTEM_CHIP_MODE_RX;
		rx_ready_at = sim_now_us() + 500; /* reconfiguration and RX startup */
		break;
	case 0x020D:
		mode = LR20XX_SYSTEM_CHIP_MODE_TX;
		tx_gen++;
		tx_pending = 1;
		pthread_cond_signal(&chip_cv);
		break;
	case 0x0220:
		mod.sf = cmd[2] >> 4;
		mod.bw = cmd[2] & 0x0f;
		mod.cr = cmd[3] >> 4;
		mod.ppm = cmd[3] & 0x0f;
		break;
	case 0x0221:
		pkt.preamble_len_in_symb = (cmd[2] << 8) | cmd[3];
		pkt.pld_len_in_bytes = cmd[4];
		pkt.pkt_mode = (cmd[5] >> 2) & 1;
		pkt.crc = (cmd[5] >> 1) & 1;
		pkt.iq = cmd[5] & 1;
		break;
	default:
		break;
	}
	pthread_mutex_unlock(&chip);
	radio_unlock();
	return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_read(const void *context, const uint8_t *cmd, const uint16_t clen,
				    uint8_t *data, const uint16_t dlen)
{
	uint16_t op = (cmd[0] << 8) | cmd[1];

	(void)context;
	(void)clen;
	radio_lock();
	pthread_mutex_lock(&chip);
	set_stat();
	memset(data, 0, dlen);
	switch (op) {
	case 0x0101: data[0] = 1; data[1] = 2; break;
	case 0x0117:
		data[0] = irq_status >> 24; data[1] = irq_status >> 16;
		data[2] = irq_status >> 8; data[3] = irq_status;
		irq_status = 0;
		update_dio8();
		break;
	case 0x012E: data[0] = rx_flags; data[1] = tx_flags; rx_flags = tx_flags = 0; break;
	case 0x011C: data[0] = rx_level >> 8; data[1] = rx_level; break;
	case 0x011D: data[0] = tx_level >> 8; data[1] = tx_level; break;
	case 0x0212: data[0] = rx_pkt_len >> 8; data[1] = rx_pkt_len; break;
	case 0x022A: data[1] = rx_pkt_len; data[2] = rx_snr_quarter_db; data[3] = 60; data[4] = 60; break;
	default: break;
	}
	pthread_mutex_unlock(&chip);
	radio_unlock();
	return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_direct_read_fifo(const void *context, const uint8_t *cmd,
						const uint16_t clen, uint8_t *data, const uint16_t dlen)
{
	(void)context;
	(void)cmd;
	(void)clen;
	radio_lock();
	pthread_mutex_lock(&chip);
	set_stat();
	for (unsigned i = 0; i < dlen; i++) {
		if (rx_level == 0) {
			printf("SIM: RX FIFO read past end\r\n");
			data[i] = 0xdd;
			continue;
		}
		data[i] = rxf[rx_head];
		rx_head = (rx_head + 1) % sizeof(rxf);
		rx_level--;
	}
	pthread_mutex_unlock(&chip);
	radio_unlock();
	return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_direct_read(const void *context, uint8_t *data, const uint16_t dlen)
{
	(void)context;
	memset(data, 0, dlen);
	return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_reset(const void *context)
{
	(void)context;
	pthread_mutex_lock(&chip);
	mode = LR20XX_SYSTEM_CHIP_MODE_STBY_RC;
	irq_status = 0;
	dio8_mask = 0;
	dio8_level = 0;
	rx_head = rx_level = tx_head = tx_level = 0;
	rx_flags = tx_flags = rx_en = tx_en = 0;
	pthread_mutex_unlock(&chip);
	return LR20XX_HAL_STATUS_OK;
}

lr20xx_hal_status_t lr20xx_hal_wakeup(const void *context)
{
	(void)context;
	return LR20XX_HAL_STATUS_OK;
}
