/* ADR overs. The main thread owns the receive and packet state; the
 * encoder only adds complete frames. Shared radio and TX state use radio_lock. */
#include <string.h>

#include <zephyr/sys/atomic.h>
#ifdef CONFIG_DT_HAS_ARM_DTCM_ENABLED
#include <zephyr/linker/section_tags.h>
#else
#define __dtcm_noinit_section
#endif

#include "adr_codec.h"
#include "adr_policy.h"
#include "adr_stream.h"
#include "app.h"
#include "audio_pcm.h"
#ifdef CONFIG_APP_FHSS_CAD_BENCH
#include "fhss_cad_bench.h"
#endif
#include "lr20xx.h"
#include "lr20xx_board.h"
#include "lr20xx_radio_common.h"
#include "lr20xx_radio_fifo.h"
#include "lr20xx_system.h"
#include "radio.h"
#include "ui.h"

#define TX_QUEUE_BYTES 2048
#define PLAYBACK_BLOCKS 8
#define MEASURE_PACKETS 200
#define MEASURE_GAP_MS 20

enum adr_state {
	ADR_LISTEN,
	ADR_RECEIVE,
	ADR_TX_ANNOUNCE,
	ADR_TX_GUARD,
	ADR_TX_STREAM,
	ADR_TX_END,
};

enum packet_check {
	PACKET_PENDING,
	PACKET_WRONG_LENGTH,
	PACKET_BAD_CRC,
	PACKET_VALID,
};

static atomic_t enabled;
static atomic_t capturing;
static bool encoder_running;
static bool tx_busy;
static uint32_t tx_done_at;
static enum adr_state state;
static bool ptt_previous;
static unsigned selected_rung = ADR_START_RUNG;
static unsigned tx_pin = ADR_REQUEST_NONE;
static bool heard_since_tx;
static uint32_t request_at;
static const struct adr_rung *tx_rung, *rx_rung;
static struct adr_codec voice;
static int saved_mode, saved_ms, saved_complexity;

static uint8_t tx_queue[TX_QUEUE_BYTES];
static unsigned tx_queued, tx_over_frames;
static uint8_t tx_seq;
static uint8_t tx_half;
static int16_t __dtcm_noinit_section tx_pcm[ADR_INPUT_HISTORY + OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];

static uint32_t rx_deadline;
static unsigned rx_last_available;
static unsigned rx_frame_offset;
static unsigned rx_packet_played;
static enum packet_check rx_packet_check;
static unsigned rx_conceal;
static uint8_t rx_expected;
static bool rx_header_seen, rx_header_valid, rx_have_left;
static bool rx_left_crc_ok;
static struct adr_header rx_header;
static uint8_t rx_frame[OPUS_WRAPPER_MAX_FRAME_BYTES];
static struct radio_rx_metrics rx_previous;
static unsigned request_to_peer = ADR_REQUEST_NONE, request_from_peer = ADR_REQUEST_NONE;
static unsigned tx_request;
static struct adr_over_quality rx_quality;
static unsigned rx_frames_at_announce;
static bool trace_packets;
static bool measure_rx, measure_tx;
#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
static bool carrier_on;
static int carrier_offset;
static uint32_t carrier_deadline;
#endif
static bool measure_stop, measure_replay;
static unsigned measure_profile;
static uint16_t measure_sent;
static unsigned pa_row = CONFIG_APP_ADR_BENCH_TX_ROW;

static const struct {
	unsigned bw;
	unsigned sf;
	unsigned bytes;
} measure_profiles[] = {
	{ 0, 0, 0 }, /* Bandwidth, SF and length come from the selected rung. */
	{ 1000, 8, 16 },
	{ 500, 7, 16 },
	{ 125, 12, 16 }, /* Receive the terminated-port reference at default power. */
	{ 500, 11, 100 },
	{ 500, 12, 68 },
	{ 125, 7, 164 },
	{ 125, 8, 84 },
	{ 125, 9, 44 },
};

struct measure_samples {
	unsigned count;
	int min, max;
	int64_t sum;
};

static struct {
	unsigned good, wrong, duplicate, overflow;
	struct measure_samples snr, signal;
	bool received[MEASURE_PACKETS];
} measurement;

static int16_t decoded[OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
static int16_t __dtcm_noinit_section playback[PLAYBACK_BLOCKS][AUDIO_BLOCK_FRAMES];
static unsigned playback_head, playback_count;
static bool playback_started;
static unsigned rx_test_seq;

static struct {
	unsigned tx_frames, rx_frames, concealed, bad_frames, bad_headers;
	unsigned announces, end_flags, timeouts, tx_overflow, mic_overruns;
	unsigned tx_queue_peak;
	unsigned gated, wrong_played, good_concealed;
	unsigned payload_crc_fail, failed_packet_played;
} stats;

static unsigned next_tx_rung(void)
{
	return adr_policy_tx_rung(tx_pin, request_from_peer, heard_since_tx, app_ticks() - request_at);
}

static void show_requests(void)
{
	unsigned tx = state >= ADR_TX_ANNOUNCE ? tx_rung->id : next_tx_rung();

	ui_set_adr_requests(adr_enabled(), tx, request_to_peer, request_from_peer);
}

static bool deadline_passed(uint32_t deadline)
{
	return (int32_t)(app_ticks() - deadline) >= 0;
}

bool adr_enabled(void)
{
	return atomic_get(&enabled) != 0;
}

bool adr_idle(void)
{
	return state == ADR_LISTEN && !measure_tx;
}

bool adr_can_retune(void)
{
#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
	if (carrier_on) {
		return false;
	}
#endif
	return adr_idle() && !measure_rx;
}

static void clear_rx(void)
{
	lr20xx_radio_fifo_clear_rx(NULL);
	rx_fifo_read_idx = 0;
	radio_rx_done_flush();
}

static void configure_modem(unsigned bw, unsigned sf, unsigned threshold, bool receive)
{
	lr20xx_radio_fifo_flag_t rx_flags, tx_flags;
	lr20xx_radio_fifo_flag_t rx_irqs = LR20XX_RADIO_FIFO_FLAG_OVERFLOW;

	if (threshold != 0) {
		rx_irqs |= LR20XX_RADIO_FIFO_FLAG_THRESHOLD_HIGH;
	}

	radio_lock();
	lorahal.standby();
	clear_rx();
	lr20xx_radio_fifo_get_and_clear_irq_flags(NULL, &rx_flags, &tx_flags);
	lr20xx_system_clear_irq_status(NULL, LR20XX_SYSTEM_IRQ_ALL_MASK);
	fifo_rx_overflow = 0;
	lorahal.loRaModemConfig(bw, sf, 1);
	lr20xx_radio_fifo_cfg_irq(NULL, rx_irqs,
		LR20XX_RADIO_FIFO_FLAG_UNDERFLOW, threshold, 0, 0, 0);
	if (receive) {
		lorahal.rx(0);
	}
	radio_unlock();
}

static void configure_rendezvous(bool receive)
{
	configure_modem(ADR_RENDEZVOUS_BW_KHZ, ADR_RENDEZVOUS_SF, ADR_ANNOUNCE_BYTES, receive);
}

static void enter_listen(void)
{
	adr_codec_close(&voice);
	configure_rendezvous(true);
	state = ADR_LISTEN;
	rx_header_seen = false;
	rx_have_left = false;
	rx_conceal = 0;
}

#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
static void stop_carrier(void)
{
	radio_lock();
	lorahal.standby();
	lorahal.setChannel(radio_selected_frequency());
	radio_unlock();
	carrier_on = false;
	enter_listen();
	printf("SCAN carrier off\r\n");
}

bool adr_carrier_command(uint8_t key)
{
	if (carrier_on) {
		if (key == 'Y' || key == 'r' || key == 'R') {
			stop_carrier();
		}
		return key != 'R';
	}
	if (key != 'Y' && key != '+' && key != '-' && key != '=') {
		return false;
	}
	if (!adr_can_retune() || pa_row != 8 || CONFIG_APP_TX_DBM > -5) {
		printf("SCAN carrier requires idle ADR at PA row 8\r\n");
		return true;
	}
	if (key != 'Y') {
		carrier_offset = key == '=' ? 0 :
			CLAMP(carrier_offset + (key == '+' ? 100000 : -100000), -600000, 600000);
		printf("SCAN carrier offset %d Hz\r\n", carrier_offset);
		return true;
	}
	int32_t hz = (int32_t)radio_selected_frequency() + carrier_offset;
	if (hz < 903000000 || hz > 927000000) {
		printf("SCAN carrier outside centre frequency range\r\n");
		return true;
	}
	radio_lock();
	lorahal.standby();
	lorahal.setChannel(hz);
	carrier_on = lr20xx_radio_common_set_tx_test_mode(
		NULL, LR20XX_RADIO_COMMON_TX_TEST_MODE_CONTINUOUS_WAVE) == LR20XX_STATUS_OK;
	carrier_deadline = app_ticks() + 15000;
	radio_unlock();
	if (carrier_on) {
		printf("SCAN carrier on %ld Hz\r\n", (long)hz);
	} else {
		stop_carrier();
	}
	return true;
}
#endif

#ifdef CONFIG_APP_FHSS_CAD_BENCH
bool adr_cad_bench_command(uint8_t key)
{
	if (key == 'H' && !fhss_cad_bench_enabled()) {
		if (adr_can_retune() && pa_row == 8) {
			fhss_cad_bench_enter();
		}
		return true;
	}
	if (!fhss_cad_bench_enabled()) {
		return false;
	}
	if (key == 'H') {
		fhss_cad_bench_leave();
		enter_listen();
	} else if (key != 'R') {
		fhss_cad_bench_command(key);
	} else {
		return false;
	}
	return true;
}
#endif

void adr_enable(bool on)
{
	if (on) {
		saved_mode = opus_wrapper_get_mode(ow);
		saved_ms = opus_wrapper_get_frame_ms(ow);
		saved_complexity = opus_wrapper_get_complexity(ow);
		atomic_set(&enabled, 1);
		playback_count = 0;
		playback_started = false;
		ptt_previous = false;
		request_to_peer = ADR_REQUEST_NONE;
		request_from_peer = ADR_REQUEST_NONE;
		heard_since_tx = false;
		tx_pin = ADR_REQUEST_NONE;
		measure_rx = false;
		measure_tx = false;
		adr_reset_stats();
		enter_listen();
		printf("Adaptive ADR listening, starting TX rung %u\r\n", next_tx_rung());
	} else {
		adr_codec_close(&voice);
		opus_wrapper_set_profile(ow, saved_mode, saved_ms);
		opus_wrapper_set_complexity(ow, saved_complexity);
		playback_count = 0;
		playback_started = false;
		measure_rx = false;
		atomic_set(&enabled, 0);
		printf("Fixed radio mode\r\n");
	}
	show_requests();
}

void adr_select_rung(unsigned index)
{
	if (measure_tx || measure_rx) {
		return;
	}
	if (index < ADR_RUNG_COUNT) {
		selected_rung = index;
		tx_pin = index;
		printf("ADR TX rung %u (%s)\r\n", index, adr_ladder[index].name);
		show_requests();
	}
}

void adr_unpin_rung(void)
{
	if (adr_idle() && !measure_rx) {
		tx_pin = ADR_REQUEST_NONE;
		printf("ADR TX adaptive, next rung %u\r\n", next_tx_rung());
		show_requests();
	}
}

static unsigned measure_length(void)
{
	unsigned bytes = measure_profiles[measure_profile].bytes;

	return bytes ? bytes : adr_packet_bytes(&adr_ladder[selected_rung]);
}

static void configure_measurement(bool receive)
{
	unsigned bw = measure_profiles[measure_profile].bw;
	unsigned sf = measure_profiles[measure_profile].sf;

	if (sf == 0) {
		sf = adr_ladder[selected_rung].sf;
		bw = adr_ladder[selected_rung].bw_khz;
	}

	configure_modem(bw, sf, measure_length(), receive);
	printf("ADR measure profile: %u kHz SF%u, %u bytes\r\n", bw, sf, measure_length());
}

void adr_cycle_measure_profile(void)
{
	if (adr_idle() && !measure_rx && !measure_tx) {
		measure_profile = (measure_profile + 1) %
				  (sizeof(measure_profiles) / sizeof(measure_profiles[0]));
		printf("ADR measure profile %u", measure_profile);
		if (measure_profile) {
			printf(" (SF%u/%u kHz, %u bytes)\r\n", measure_profiles[measure_profile].sf,
			       measure_profiles[measure_profile].bw, measure_length());
		} else {
			printf(" (selected ladder rung)\r\n");
		}
	}
}

void adr_toggle_measure_replay(void)
{
	if (adr_idle() && !measure_rx) {
		measure_replay = !measure_replay;
		printf("ADR measure replay %s\r\n", measure_replay ? "on" : "off");
	}
}

void adr_toggle_measure_rx(void)
{
	if (!adr_idle() || measure_tx) {
		return;
	}
	measure_rx = !measure_rx;
	if (measure_rx) {
		memset(&measurement, 0, sizeof(measurement));
		configure_measurement(true);
	} else {
		enter_listen();
	}
	printf("ADR measure RX %s\r\n", measure_rx ? "on" : "off");
}

void adr_toggle_measure_tx(void)
{
	if (measure_tx) {
		measure_stop = true;
		return;
	}
	if (!adr_idle() || measure_rx) {
		return;
	}
	configure_measurement(false);
	radio_lock();
	tx_busy = false;
	tx_done_at = app_ticks() - MEASURE_GAP_MS;
	measure_sent = 0;
	measure_stop = false;
	measure_tx = true;
	radio_unlock();
}

void adr_set_bench_power(bool next)
{
	if (!adr_idle() || measure_rx) {
		return;
	}
	unsigned row = next ? radio_bench_next_row(pa_row) : 0;

	radio_lock();
	lorahal.standby();
	bool changed = radio_bench_set_row(row);
	configure_rendezvous(true);
	radio_unlock();
	if (changed) {
		pa_row = row;
		printf("ADR PA row %u\r\n", pa_row);
	} else {
		printf("ADR PA row %u failed\r\n", row);
	}
}

void adr_reset_stats(void)
{
	radio_lock();
	memset(&stats, 0, sizeof(stats));
	radio_unlock();
}

void adr_print_stats(void)
{
	radio_lock();
	unsigned tx_frames = stats.tx_frames;
	unsigned tx_overflow = stats.tx_overflow;
	unsigned mic_overruns = stats.mic_overruns;
	unsigned tx_queue_peak = stats.tx_queue_peak;
	radio_unlock();
	printf("ADR stats: tx=%u rx=%u concealed=%u bad=%u headers=%u announce=%u end=%u timeout=%u overflow=%u mic_overruns=%u tx_queue_peak=%u\r\n",
	       tx_frames, stats.rx_frames, stats.concealed, stats.bad_frames, stats.bad_headers,
	       stats.announces, stats.end_flags, stats.timeouts, tx_overflow, mic_overruns, tx_queue_peak);
	printf("ADR quality: tx_rung=%u request_to_peer=%u request_from_peer=%u gated=%u wrong_played=%u good_concealed=%u pa_row=%u pinned=%u payload_crc_fail=%u failed_packet_played=%u (15=no request)\r\n",
	       state >= ADR_TX_ANNOUNCE ? tx_rung->id : next_tx_rung(), request_to_peer,
	       request_from_peer, stats.gated, stats.wrong_played, stats.good_concealed,
	       pa_row, tx_pin != ADR_REQUEST_NONE, stats.payload_crc_fail, stats.failed_packet_played);
	if (measure_rx) {
		const struct measure_samples *snr = &measurement.snr;
		const struct measure_samples *signal = &measurement.signal;

		printf("ADR measure RX: good=%u wrong=%u duplicate=%u overflow=%u samples=%u",
		       measurement.good, measurement.wrong, measurement.duplicate,
		       measurement.overflow, snr->count);
		if (measure_replay) {
			printf(" replay=1\r\n");
		} else {
			printf(" missing=%u\r\n", MEASURE_PACKETS - measurement.good);
		}
		if (snr->count) {
			printf("ADR measure min/mean/max: snr_qdb=%d/%d/%d signal_half_dbm=%d/%d/%d\r\n",
			       snr->min, (int)(snr->sum / snr->count), snr->max,
			       signal->min, (int)(signal->sum / signal->count), signal->max);
		}
	}
}

void adr_toggle_packet_trace(void)
{
	trace_packets = !trace_packets;
	printf("ADR packet trace %s\r\n", trace_packets ? "on" : "off");
}

static void test_encode(uint8_t *frame, unsigned bytes, unsigned seq)
{
	frame[0] = seq;
	frame[1] = seq >> 8;
	for (unsigned i = 2; i < bytes; i++) {
		frame[i] = (uint8_t)(seq + i);
	}
}

static bool test_decode(const uint8_t *frame, unsigned bytes, unsigned seq)
{
	if ((frame[0] | (frame[1] << 8)) != (seq & 0xffff)) {
		return false;
	}
	for (unsigned i = 2; i < bytes; i++) {
		if (frame[i] != (uint8_t)(seq + i)) {
			return false;
		}
	}
	return true;
}

void adr_encode_over(void)
{
	uint8_t bytes[OPUS_WRAPPER_MAX_FRAME_BYTES];
	int16_t *pcm = &tx_pcm[ADR_INPUT_HISTORY];

	radio_lock();
	bool running = encoder_running;
	radio_unlock();
	if (!running) {
		return;
	}
	unsigned samples = AUDIO_RATE_HZ * tx_rung->frame_ms / 1000;
	unsigned captured = 0;

	while (atomic_get(&capturing)) {
		bool overrun;
		const int16_t *in = audio_in_wait(K_MSEC(10), &overrun);

		if (in == NULL) {
			continue;
		}
		if (overrun) {
			radio_lock();
			stats.mic_overruns++;
			radio_unlock();
		}
		audio_downmix_block(&pcm[captured], in, micRightEn, micLeftEn);
		captured += AUDIO_BLOCK_FRAMES;
		if (captured < samples) {
			continue;
		}
		captured = 0;
		int count = adr_codec_encode(&voice, pcm, bytes);

		radio_lock();
		if (count == tx_rung->frame_bytes && tx_queued + count <= sizeof(tx_queue)) {
			if (test_mode) {
				test_encode(bytes, count, tx_over_frames);
			}
			memcpy(&tx_queue[tx_queued], bytes, count);
			tx_queued += count;
			stats.tx_queue_peak = MAX(stats.tx_queue_peak, tx_queued);
			tx_over_frames++;
			stats.tx_frames++;
		} else {
			stats.tx_overflow++;
		}
		radio_unlock();
		app_wake();
	}
	radio_lock();
	encoder_running = false;
	radio_unlock();
	app_wake();
}

static bool send_packet(bool announce, bool end, unsigned bytes)
{
	struct adr_header header = {
		.rung_id = tx_rung->id,
		.request = tx_request,
		.seq = announce ? 0 : tx_seq,
		.end = end,
	};

	unsigned length;

	if (announce) {
		adr_announce_encode(LR20xx_tx_buf, &header);
		length = ADR_ANNOUNCE_BYTES;
	} else {
		adr_header_encode(LR20xx_tx_buf, &header);
		length = ADR_HEADER_BYTES;
	}

	if (bytes != 0) {
		memcpy(&LR20xx_tx_buf[ADR_HEADER_BYTES], tx_queue, bytes);
		LR20xx_tx_buf[length + bytes] = adr_payload_crc(tx_queue, bytes);
		length += bytes + ADR_PAYLOAD_CHECK_BYTES;
	}
	if (lorahal.send(length) != 0) {
		printf("ADR TX start failed\r\n");
		atomic_set(&capturing, 0);
		state = ADR_TX_END;
		return false;
	}
	tx_busy = true;
	if (!announce) {
		tx_seq = (tx_seq + 1) & ADR_SEQ_MASK;
	}
	if (bytes != 0) {
		tx_queued -= bytes;
		memmove(tx_queue, &tx_queue[bytes], tx_queued);
	}
	return true;
}

void adr_tx_done(void)
{
#ifdef CONFIG_APP_FHSS_CAD_BENCH
	fhss_cad_bench_tx_done();
#endif
	tx_busy = false;
	tx_done_at = app_ticks();
	app_wake();
}

static void begin_tx(void)
{
	tx_rung = &adr_ladder[next_tx_rung()];
	/* A fallback over must not tell the peer to speed up based on an
	 * observation made before our previous transmission. */
	tx_request = heard_since_tx ? request_to_peer : ADR_REQUEST_NONE;
	if (!adr_codec_open(&voice, ow, tx_rung, true)) {
		printf("ADR codec unavailable\r\n");
		enter_listen();
		return;
	}
	playback_count = 0;
	playback_started = false;
	memset(audio_out_buffer(), 0, 2 * AUDIO_BLOCK_FRAMES * 2 * sizeof(int16_t));
	memset(tx_pcm, 0, ADR_INPUT_HISTORY * sizeof(tx_pcm[0]));
	audio_in_flush();
	configure_rendezvous(false);
	radio_lock();
	tx_busy = false;
	tx_queued = 0;
	stats.tx_queue_peak = 0;
	tx_over_frames = 0;
	tx_seq = 0;
	tx_half = 0;
	encoder_running = true;
	atomic_set(&capturing, 1);
	state = ADR_TX_ANNOUNCE;
	if (send_packet(true, false, 0)) {
		heard_since_tx = false;
	}
	radio_unlock();
	show_requests();
	printf("ADR TX start rung=%u request=%u pinned=%u\r\n", tx_rung->id, tx_request,
	       tx_pin != ADR_REQUEST_NONE);
	stream_wake_encoder();
}

static void service_tx(void)
{
	radio_lock();
	if (tx_busy) {
		radio_unlock();
		return;
	}

	switch (state) {
	case ADR_TX_ANNOUNCE:
		configure_modem(tx_rung->bw_khz, tx_rung->sf, ADR_HEADER_BYTES, false);
		state = ADR_TX_GUARD;
		break;
	case ADR_TX_GUARD:
		if (deadline_passed(tx_done_at + ADR_GUARD_MS)) {
			state = ADR_TX_STREAM;
		}
		break;
	case ADR_TX_STREAM: {
		unsigned payload = adr_payload_bytes(tx_rung);
		unsigned need = !tx_rung->frames_per_packet && !tx_half ? 2 * payload : payload;

		if (tx_queued >= need) {
			if (send_packet(false, false, payload) && !tx_rung->frames_per_packet) {
				tx_half ^= 1;
			}
		} else if (!encoder_running) {
			/* A split frame is always sent as a complete pair first. */
			unsigned tail = tx_rung->frames_per_packet ? tx_queued : 0;

			state = ADR_TX_END;
			send_packet(false, true, tail);
		}
		break;
	}
	case ADR_TX_END:
		if (!encoder_running) {
			enter_listen();
			radio_unlock();
			show_requests();
			printf("ADR TX end rung=%u frames=%u\r\n", tx_rung->id, tx_over_frames);
			return;
		}
		break;
	default:
		break;
	}
	radio_unlock();
}

static unsigned frame_blocks(void)
{
	return rx_rung->frame_ms / AUDIO_BLOCK_MS;
}

enum frame_mute {
	FRAME_PLAY,
	FRAME_MUTE_SNR,
	FRAME_MUTE_CRC,
};

static bool play_frame(const uint8_t *bytes, enum frame_mute mute)
{
	unsigned blocks = frame_blocks();

	if (PLAYBACK_BLOCKS - playback_count < blocks) {
		return false;
	}
	if (test_mode) {
		bool wrong = bytes && !test_decode(bytes, rx_rung->frame_bytes, rx_test_seq);

		if (wrong) {
			stats.bad_frames++;
		}
		stats.wrong_played += wrong && mute == FRAME_PLAY;
		stats.good_concealed += bytes && !wrong && mute != FRAME_PLAY;
		memset(decoded, 0, blocks * AUDIO_BLOCK_FRAMES * sizeof(decoded[0]));
	} else if (adr_codec_decode(&voice, mute == FRAME_PLAY ? bytes : NULL, decoded) !=
		   (int)(blocks * AUDIO_BLOCK_FRAMES)) {
		memset(decoded, 0, blocks * AUDIO_BLOCK_FRAMES * sizeof(decoded[0]));
		stats.bad_frames++;
	}

	if (mute == FRAME_MUTE_SNR) {
		stats.gated++;
	}
	if (bytes == NULL || mute != FRAME_PLAY) {
		stats.concealed++;
	} else {
		stats.rx_frames++;
	}
	rx_test_seq++;
	for (unsigned b = 0; b < blocks; b++) {
		unsigned index = (playback_head + playback_count) % PLAYBACK_BLOCKS;

		memcpy(playback[index], &decoded[b * AUDIO_BLOCK_FRAMES], sizeof(playback[index]));
		playback_count++;
	}
	return true;
}

static void service_playback(void)
{
	int16_t *out = audio_out_poll();

	if (out == NULL) {
		return;
	}
	if (playback_count >= 2 || (state == ADR_LISTEN && playback_count != 0)) {
		playback_started = true;
	}
	if (playback_started && playback_count != 0) {
		audio_play_mono_block(out, playback[playback_head]);
		playback_head = (playback_head + 1) % PLAYBACK_BLOCKS;
		playback_count--;
	} else {
		playback_started = false;
		memset(out, 0, 2 * AUDIO_BLOCK_FRAMES * sizeof(int16_t));
	}
}

static void note_missing(unsigned packets)
{
	rx_quality.lost += packets;
	while (packets-- != 0) {
		if (rx_rung->frames_per_packet) {
			rx_conceal += rx_rung->frames_per_packet;
		} else {
			rx_have_left = false;
			if (rx_expected & 1) {
				rx_conceal++;
			}
		}
		rx_expected = (rx_expected + 1) & ADR_SEQ_MASK;
	}
}

static bool below_limit(struct radio_rx_metrics metrics)
{
	return metrics.valid && metrics.snr_quarter_db < adr_gate_snr(rx_rung->id);
}

static void trace_packet(int rung, int seq, struct radio_rx_metrics metrics,
			 unsigned bw_khz, int raw_snr)
{
	if (trace_packets) {
		printf("ADR packet rung=%d seq=%d valid=%u snr_qdb=%d signal_half_dbm=%d raw_snr_qdb=%d bw_khz=%u\r\n",
		       rung, seq, metrics.valid, metrics.snr_quarter_db,
		       metrics.rssi_signal_half_dbm, raw_snr, bw_khz);
	}
}

static void record_packet(struct radio_rx_metrics metrics, int seq, bool payload)
{
	unsigned bw = seq == -1 ? ADR_RENDEZVOUS_BW_KHZ : rx_rung->bw_khz;
	int raw_snr = metrics.snr_quarter_db;

	rx_quality.packets += payload;
	if (metrics.valid) {
		if (bw == 500) {
			metrics.snr_quarter_db = MAX(INT8_MIN, raw_snr - ADR_500_KHZ_SNR_OFFSET_QDB);
		}
		adr_policy_record_snr(&rx_quality, metrics.snr_quarter_db);
		rx_previous = metrics;
	}
	trace_packet(rx_rung->id, seq, metrics, bw, raw_snr);
}

static void read_peer_request(const struct adr_header *header)
{
	request_from_peer = adr_rung_from_id(header->request) ? header->request : ADR_REQUEST_NONE;
	heard_since_tx = true;
	request_at = app_ticks();
	show_requests();
}

/* Consume one completed packet and retain any bytes already received from the next. */
static void remove_packet(unsigned bytes)
{
	radio_lock();
	radio_rx_done_pop();
	if (bytes <= rx_fifo_read_idx) {
		rx_fifo_read_idx -= bytes;
		memmove(LR20xx_rx_buf, &LR20xx_rx_buf[bytes], rx_fifo_read_idx);
	}
	radio_unlock();
	rx_header_seen = false;
	rx_frame_offset = 0;
	rx_packet_played = 0;
	rx_packet_check = PACKET_PENDING;
	rx_last_available = 0;
}

static void measure_sample(struct measure_samples *samples, int value)
{
	if (samples->count == 0) {
		samples->min = value;
		samples->max = value;
	}
	samples->min = MIN(samples->min, value);
	samples->max = MAX(samples->max, value);
	samples->sum += value;
	samples->count++;
}

static uint8_t replay_byte(unsigned offset)
{
	return 'A' + offset % 26;
}

static bool replay_matches(const uint8_t *payload, unsigned length)
{
	for (unsigned i = 0; i < length; i++) {
		if (payload[i] != replay_byte(i)) {
			return false;
		}
	}
	return true;
}

static void service_measure_rx(void)
{
	struct radio_rx_metrics metrics;
	int length;
	unsigned seq = MEASURE_PACKETS;
	bool good = false;

	radio_lock();
	if (fifo_rx_overflow) {
		measurement.overflow++;
		fifo_rx_overflow = 0;
		clear_rx();
	}
	length = radio_rx_done_peek_metrics(&metrics);
	if (length == (int)measure_length() && rx_fifo_read_idx >= length) {
		if (measure_replay) {
			seq = 0;
			good = replay_matches(LR20xx_rx_buf, length);
		} else {
			seq = LR20xx_rx_buf[0] | (LR20xx_rx_buf[1] << 8);
			good = seq < MEASURE_PACKETS && test_decode(LR20xx_rx_buf, length, seq);
		}
	}
	if (length >= 0) {
		remove_packet(length);
	}
	radio_unlock();

	if (length < 0) {
		return;
	}
	if (!good) {
		measurement.wrong++;
	} else if (!measure_replay && measurement.received[seq]) {
		measurement.duplicate++;
	} else {
		if (!measure_replay) {
			measurement.received[seq] = true;
		}
		measurement.good++;
	}
	if (metrics.valid) {
		measure_sample(&measurement.snr, metrics.snr_quarter_db);
		measure_sample(&measurement.signal, metrics.rssi_signal_half_dbm);
	}
	if (trace_packets) {
		printf("ADR measure packet: seq=%u bytes=%d good=%u valid=%u snr_qdb=%d signal_half_dbm=%d\r\n",
		       seq, length, good, metrics.valid, metrics.snr_quarter_db,
		       metrics.rssi_signal_half_dbm);
	}
}

static void service_measure_tx(void)
{
	radio_lock();
	if (tx_busy || !deadline_passed(tx_done_at + MEASURE_GAP_MS)) {
		radio_unlock();
		return;
	}
	if (measure_stop || measure_sent == MEASURE_PACKETS) {
		measure_tx = false;
		enter_listen();
		radio_unlock();
		printf("ADR measure TX ended: sent=%u\r\n", measure_sent);
		return;
	}
	unsigned length = measure_length();

	if (measure_replay) {
		for (unsigned i = 0; i < length; i++) {
			LR20xx_tx_buf[i] = replay_byte(i);
		}
	} else {
		test_encode(LR20xx_tx_buf, length, measure_sent);
	}
	if (lorahal.send(length) == 0) {
		tx_busy = true;
		measure_sent++;
	} else {
		measure_stop = true;
		printf("ADR measure TX failed\r\n");
	}
	radio_unlock();
}

static void finish_receive(bool flag)
{
	rx_quality.ended = flag;
	request_to_peer = adr_policy_request(rx_rung->id, &rx_quality);
	if (flag) {
		stats.end_flags++;
	} else {
		stats.timeouts++;
	}
}

static void report_receive_end(bool flag, unsigned rung, unsigned frames)
{
	printf("ADR RX end %s rung=%u frames=%u request=%u\r\n", flag ? "flag" : "timeout",
	       rung, frames, request_to_peer);
}

static unsigned receive_timeout_ms(const struct adr_rung *rung)
{
	unsigned packet_ms = rung->frame_ms *
		(rung->frames_per_packet ? rung->frames_per_packet : 1);

	return 3 * packet_ms + ADR_GUARD_MS;
}

static void receive_announce(void)
{
	struct adr_header header;
	struct radio_rx_metrics metrics;
	int length;
	bool valid = false;

	radio_lock();
	length = radio_rx_done_peek_metrics(&metrics);
	if (length == ADR_ANNOUNCE_BYTES && rx_fifo_read_idx >= ADR_ANNOUNCE_BYTES) {
		valid = adr_announce_decode(&header, LR20xx_rx_buf);
	}
	radio_unlock();
	if (length < 0) {
		return;
	}
	const struct adr_rung *rung = valid ? adr_rung_from_id(header.rung_id) : NULL;

	if (rung == NULL) {
		trace_packet(-1, -2, metrics, ADR_RENDEZVOUS_BW_KHZ, metrics.snr_quarter_db);
		remove_packet(length);
		return;
	}
	/* A single frame or half frame cannot be decoded until RX_DONE and
	 * the payload CRC. Drain those packets once, including the trailer. */
	unsigned threshold = rung->frames_per_packet > 1 ? ADR_HEADER_BYTES + rung->frame_bytes : 0;
	bool interrupted = state == ADR_RECEIVE;
	unsigned old_rung = 0, old_frames = 0;

	if (interrupted) {
		old_rung = rx_rung->id;
		old_frames = stats.rx_frames - rx_frames_at_announce;
		finish_receive(false);
		adr_codec_close(&voice);
	}
	/* Re-arm before allocating the receive codec or printing to the console. */
	configure_modem(rung->bw_khz, rung->sf, threshold, true);
	if (interrupted) {
		report_receive_end(false, old_rung, old_frames);
	}
	if (!adr_codec_open(&voice, ow, rung, true)) {
		enter_listen();
		return;
	}
	rx_rung = rung;
	memset(&rx_quality, 0, sizeof(rx_quality));
	rx_frames_at_announce = stats.rx_frames;
	rx_previous = (struct radio_rx_metrics){0};
	record_packet(metrics, -1, false);
	read_peer_request(&header);
	rx_test_seq = 0;
	rx_expected = 0;
	rx_frame_offset = 0;
	rx_packet_played = 0;
	rx_packet_check = PACKET_PENDING;
	rx_header_seen = false;
	rx_have_left = false;
	rx_conceal = 0;
	rx_last_available = 0;
	rx_deadline = app_ticks() + MAX(1000U, receive_timeout_ms(rung));
	state = ADR_RECEIVE;
	stats.announces++;
	printf("ADR RX announce rung=%u\r\n", rung->id);
}

static void arm_receive_timeout(void)
{
	rx_deadline = app_ticks() + receive_timeout_ms(rx_rung);
}

static void end_receive(bool flag)
{
	finish_receive(flag);
	enter_listen();
	show_requests();
	report_receive_end(flag, rx_rung->id, stats.rx_frames - rx_frames_at_announce);
}

static bool accept_header(void)
{
	unsigned gap;

	if (rx_header.rung_id != rx_rung->id) {
		end_receive(false);
		return false;
	}
	gap = (rx_header.seq - rx_expected) & ADR_SEQ_MASK;
	if (gap > ADR_SEQ_MASK / 2) {
		end_receive(false);
		return false;
	}
	note_missing(gap);
	rx_expected = (rx_header.seq + 1) & ADR_SEQ_MASK;
	read_peer_request(&rx_header);
	return true;
}

static enum packet_check check_packet(unsigned length, unsigned wire_limit)
{
	if (rx_header.end && length == ADR_HEADER_BYTES) {
		return PACKET_VALID;
	}
	if (length > wire_limit || length <= ADR_HEADER_BYTES + ADR_PAYLOAD_CHECK_BYTES) {
		return PACKET_WRONG_LENGTH;
	}
	unsigned payload = length - ADR_HEADER_BYTES - ADR_PAYLOAD_CHECK_BYTES;

	if ((!rx_header.end && length != wire_limit) ||
	    (rx_header.end && (!rx_rung->frames_per_packet || payload % rx_rung->frame_bytes))) {
		return PACKET_WRONG_LENGTH;
	}
	return adr_payload_crc(&LR20xx_rx_buf[ADR_HEADER_BYTES], payload) ==
		LR20xx_rx_buf[length - ADR_PAYLOAD_CHECK_BYTES] ? PACKET_VALID : PACKET_BAD_CRC;
}

static bool play_split_frame(void)
{
	unsigned half = rx_rung->frame_bytes / 2;
	bool has_bytes = rx_packet_check != PACKET_WRONG_LENGTH;
	bool crc_ok = rx_packet_check == PACKET_VALID;

	if ((rx_header.seq & 1) == 0) {
		rx_have_left = has_bytes;
		rx_left_crc_ok = crc_ok;
		if (has_bytes) {
			memcpy(rx_frame, &LR20xx_rx_buf[ADR_HEADER_BYTES], half);
		}
		return true;
	}
	if (has_bytes && rx_have_left) {
		memcpy(&rx_frame[half], &LR20xx_rx_buf[ADR_HEADER_BYTES], half);
		if (!play_frame(rx_frame, rx_left_crc_ok && crc_ok ? FRAME_PLAY : FRAME_MUTE_CRC)) {
			return false;
		}
	} else if (!play_frame(NULL, FRAME_PLAY)) {
		return false;
	}
	rx_have_left = false;
	return true;
}

/* Take a snapshot of the first packet. The radio appends bytes under the same
 * lock and the main thread is the only reader that removes them. */
static bool service_packet(void)
{
	unsigned available, wire_limit = adr_packet_bytes(rx_rung);
	struct radio_rx_metrics metrics = {0};
	int length;
	bool newly_seen = false;

	if (rx_conceal != 0) {
		if (!play_frame(NULL, FRAME_PLAY)) {
			return false;
		}
		rx_conceal--;
		return true;
	}

	radio_lock();
	length = radio_rx_done_peek_metrics(&metrics);
	if (length == ADR_ANNOUNCE_BYTES && rx_rung->bw_khz == ADR_RENDEZVOUS_BW_KHZ &&
	    rx_rung->sf == ADR_RENDEZVOUS_SF) {
		radio_unlock();
		receive_announce();
		return state == ADR_RECEIVE;
	}
	available = rx_fifo_read_idx;
	if (length >= 0 && available > (unsigned)length) {
		available = length;
	}
	if (available > wire_limit) {
		available = wire_limit;
	}
	if (!rx_header_seen && (available >= ADR_HEADER_BYTES || length >= 0)) {
		rx_header_seen = true;
		newly_seen = true;
		rx_header_valid = available >= ADR_HEADER_BYTES &&
				  adr_header_decode(&rx_header, LR20xx_rx_buf);
		rx_frame_offset = ADR_HEADER_BYTES;
	}
	radio_unlock();

	if (available != rx_last_available) {
		rx_last_available = available;
		arm_receive_timeout();
	}
	if (newly_seen && rx_header_valid) {
		if (!accept_header()) {
			return false;
		}
		if (rx_conceal != 0) {
			return true;
		}
	}
	if (!rx_header_seen) {
		return false;
	}
	if (!rx_header_valid) {
		if (length < 0) {
			return false;
		}
		stats.bad_headers++;
		note_missing(1);
		record_packet(metrics, -2, false);
		remove_packet(length);
		return true;
	}

	if (length >= 0 && rx_packet_check == PACKET_PENDING) {
		if (available < MIN((unsigned)length, wire_limit)) {
			return false;
		}
		rx_packet_check = check_packet(length, wire_limit);
	}
	unsigned full_payload_end = wire_limit - ADR_PAYLOAD_CHECK_BYTES;
	unsigned next = rx_frame_offset + rx_rung->frame_bytes;

	if (rx_rung->frames_per_packet && rx_packet_check != PACKET_WRONG_LENGTH) {
		/* Hold the last frame for RX_DONE and its check byte. On an end
		 * packet, seeing only one more byte could be the check itself. */
		bool complete = length >= 0;
		unsigned payload_end = complete ? available - ADR_PAYLOAD_CHECK_BYTES : full_payload_end;
		bool early = next < payload_end &&
			(!rx_header.end || complete || available > next + ADR_PAYLOAD_CHECK_BYTES);

		if (next <= available && (early || (complete && next == payload_end))) {
			enum frame_mute mute = FRAME_PLAY;

			if (early && below_limit(rx_previous)) {
				mute = FRAME_MUTE_SNR;
			} else if (!early && rx_packet_check == PACKET_BAD_CRC) {
				mute = FRAME_MUTE_CRC;
			}
			if (!play_frame(&LR20xx_rx_buf[rx_frame_offset], mute)) {
				return false;
			}
			rx_packet_played += mute == FRAME_PLAY;
			rx_frame_offset = next;
			return true;
		}
	}
	if (length < 0) {
		return false;
	}

	if (!rx_rung->frames_per_packet && !rx_header.end) {
		if (!play_split_frame()) {
			return false;
		}
	} else if (rx_rung->frames_per_packet && !rx_header.end &&
		   rx_frame_offset < full_payload_end) {
		rx_conceal += (full_payload_end - rx_frame_offset) / rx_rung->frame_bytes;
	}

	bool payload_good = rx_packet_check == PACKET_VALID;

	if (rx_packet_check == PACKET_BAD_CRC) {
		stats.payload_crc_fail++;
		stats.failed_packet_played += rx_packet_played;
	}
	rx_quality.lost += !payload_good;
	record_packet(metrics, rx_header.seq, payload_good && length > ADR_HEADER_BYTES);
	remove_packet(length);
	if (rx_header.end) {
		end_receive(true);
		return false;
	}
	return true;
}

void adr_service(bool ptt)
{
#ifdef CONFIG_APP_CHANNEL_SCAN_BENCH
	if (carrier_on) {
		if (deadline_passed(carrier_deadline)) {
			stop_carrier();
		}
		ptt_previous = ptt;
		return;
	}
#endif
#ifdef CONFIG_APP_FHSS_CAD_BENCH
	if (fhss_cad_bench_enabled()) {
		fhss_cad_bench_service();
		ptt_previous = ptt;
		return;
	}
#endif
	if (heard_since_tx && app_ticks() - request_at > ADR_REQUEST_MAX_AGE_MS) {
		heard_since_tx = false;
		show_requests();
	}
	if (measure_rx || measure_tx) {
		ptt_previous = ptt;
		if (measure_rx) {
			service_measure_rx();
		} else {
			service_measure_tx();
		}
		return;
	}
	if (ptt && !ptt_previous && (state == ADR_LISTEN || state == ADR_RECEIVE)) {
		if (state == ADR_RECEIVE) {
			end_receive(false);
		}
		begin_tx();
	} else if (!ptt && ptt_previous) {
		atomic_set(&capturing, 0);
	}
	ptt_previous = ptt;

	if (state >= ADR_TX_ANNOUNCE) {
		service_tx();
		return;
	}

	service_playback();
	if (fifo_rx_overflow) {
		fifo_rx_overflow = 0;
		if (state == ADR_RECEIVE) {
			end_receive(false);
		} else {
			enter_listen();
		}
	}
	if (state == ADR_LISTEN) {
		receive_announce();
	}
	if (state == ADR_RECEIVE) {
		while (service_packet()) {
			/* Drain frames until the next bytes or playback slots are available. */
		}
		if (state == ADR_RECEIVE && deadline_passed(rx_deadline)) {
			end_receive(false);
		}
	}
}
