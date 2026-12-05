/* Manual ADR overs. The main thread owns the receive and packet state; the
 * encoder only adds complete frames. Shared radio and TX state use radio_lock. */
#include <string.h>

#include <zephyr/sys/atomic.h>
#ifdef CONFIG_DT_HAS_ARM_DTCM_ENABLED
#include <zephyr/linker/section_tags.h>
#else
#define __dtcm_noinit_section
#endif

#include "adr_codec.h"
#include "adr_stream.h"
#include "app.h"
#include "audio_pcm.h"
#include "lr20xx.h"
#include "lr20xx_board.h"
#include "lr20xx_radio_fifo.h"
#include "lr20xx_system.h"
#include "radio.h"

#define TX_QUEUE_BYTES 2048
#define PLAYBACK_BLOCKS 8

enum adr_state {
	ADR_LISTEN,
	ADR_RECEIVE,
	ADR_TX_ANNOUNCE,
	ADR_TX_GUARD,
	ADR_TX_STREAM,
	ADR_TX_END,
};

static atomic_t enabled;
static atomic_t capturing;
static bool encoder_running;
static bool tx_busy;
static uint32_t tx_done_at;
static enum adr_state state;
static bool ptt_previous;
static unsigned selected_rung = ADR_RUNG_COUNT - 1;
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
static unsigned rx_conceal;
static uint8_t rx_expected;
static bool rx_header_seen, rx_header_valid, rx_have_left;
static struct adr_header rx_header;
static uint8_t rx_frame[OPUS_WRAPPER_MAX_FRAME_BYTES];

static int16_t decoded[OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
static int16_t __dtcm_noinit_section playback[PLAYBACK_BLOCKS][AUDIO_BLOCK_FRAMES];
static unsigned playback_head, playback_count;
static bool playback_started;
static unsigned rx_test_seq;

static struct {
	unsigned tx_frames, rx_frames, concealed, bad_frames, bad_headers;
	unsigned announces, end_flags, timeouts, tx_overflow, mic_overruns;
} stats;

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
	return state == ADR_LISTEN;
}

static void clear_rx(void)
{
	lr20xx_radio_fifo_clear_rx(NULL);
	rx_fifo_read_idx = 0;
	radio_rx_done_flush();
}

static void configure_radio(unsigned sf, unsigned threshold, bool receive)
{
	lr20xx_radio_fifo_flag_t rx_flags, tx_flags;

	radio_lock();
	lorahal.standby();
	clear_rx();
	lr20xx_radio_fifo_get_and_clear_irq_flags(NULL, &rx_flags, &tx_flags);
	lr20xx_system_clear_irq_status(NULL, LR20XX_SYSTEM_IRQ_ALL_MASK);
	fifo_rx_overflow = 0;
	lorahal.loRaModemConfig(ADR_BW_KHZ, sf, 1);
	lr20xx_radio_fifo_cfg_irq(NULL,
		LR20XX_RADIO_FIFO_FLAG_THRESHOLD_HIGH | LR20XX_RADIO_FIFO_FLAG_OVERFLOW,
		LR20XX_RADIO_FIFO_FLAG_UNDERFLOW, threshold, 0, 0, 0);
	if (receive) {
		lorahal.rx(0);
	}
	radio_unlock();
}

static void configure_rendezvous(bool receive)
{
	configure_radio(ADR_RENDEZVOUS_SF, ADR_HEADER_BYTES, receive);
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
		adr_reset_stats();
		enter_listen();
		printf("Manual ADR listening, TX rung %u\r\n", selected_rung);
	} else {
		adr_codec_close(&voice);
		opus_wrapper_set_profile(ow, saved_mode, saved_ms);
		opus_wrapper_set_complexity(ow, saved_complexity);
		playback_count = 0;
		playback_started = false;
		atomic_set(&enabled, 0);
		printf("Fixed radio mode\r\n");
	}
}

void adr_select_rung(unsigned index)
{
	if (index < ADR_RUNG_COUNT) {
		selected_rung = index;
		printf("ADR TX rung %u (%s)\r\n", index, adr_ladder[index].name);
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
	radio_unlock();
	printf("ADR stats: tx=%u rx=%u concealed=%u bad=%u headers=%u announce=%u end=%u timeout=%u overflow=%u mic_overruns=%u\r\n",
	       tx_frames, stats.rx_frames, stats.concealed, stats.bad_frames, stats.bad_headers,
	       stats.announces, stats.end_flags, stats.timeouts, tx_overflow, mic_overruns);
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
		.request = ADR_REQUEST_NONE,
		.seq = announce ? 0 : tx_seq,
		.announce = announce,
		.end = end,
	};

	adr_header_encode(LR20xx_tx_buf, &header);
	if (bytes != 0) {
		memcpy(&LR20xx_tx_buf[ADR_HEADER_BYTES], tx_queue, bytes);
	}
	if (lorahal.send(ADR_HEADER_BYTES + bytes) != 0) {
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
	tx_busy = false;
	tx_done_at = app_ticks();
	app_wake();
}

static void begin_tx(void)
{
	tx_rung = &adr_ladder[selected_rung];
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
	tx_over_frames = 0;
	tx_seq = 0;
	tx_half = 0;
	encoder_running = true;
	atomic_set(&capturing, 1);
	state = ADR_TX_ANNOUNCE;
	send_packet(true, false, 0);
	radio_unlock();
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
		configure_radio(tx_rung->sf, ADR_HEADER_BYTES, false);
		state = ADR_TX_GUARD;
		break;
	case ADR_TX_GUARD:
		if (deadline_passed(tx_done_at + ADR_GUARD_MS)) {
			state = ADR_TX_STREAM;
		}
		break;
	case ADR_TX_STREAM: {
		unsigned payload = adr_packet_bytes(tx_rung) - ADR_HEADER_BYTES;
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

static bool play_frame(const uint8_t *bytes)
{
	unsigned blocks = frame_blocks();

	if (PLAYBACK_BLOCKS - playback_count < blocks) {
		return false;
	}
	if (test_mode) {
		if (bytes && !test_decode(bytes, rx_rung->frame_bytes, rx_test_seq)) {
			stats.bad_frames++;
		}
		memset(decoded, 0, blocks * AUDIO_BLOCK_FRAMES * sizeof(decoded[0]));
	} else if (adr_codec_decode(&voice, bytes, decoded) != (int)(blocks * AUDIO_BLOCK_FRAMES)) {
		memset(decoded, 0, blocks * AUDIO_BLOCK_FRAMES * sizeof(decoded[0]));
		stats.bad_frames++;
	}

	if (bytes == NULL) {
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
	rx_last_available = 0;
}

static void receive_announce(void)
{
	struct adr_header header;
	int length;
	bool valid = false;

	radio_lock();
	length = radio_rx_done_peek();
	if (length == ADR_HEADER_BYTES && rx_fifo_read_idx >= ADR_HEADER_BYTES) {
		valid = adr_header_decode(&header, LR20xx_rx_buf) && header.announce;
	}
	radio_unlock();
	if (length < 0) {
		return;
	}
	const struct adr_rung *rung = valid ? adr_rung_from_id(header.rung_id) : NULL;

	if (rung == NULL) {
		remove_packet(length);
		return;
	}
	unsigned threshold = ADR_HEADER_BYTES +
		(rung->frames_per_packet ? rung->frame_bytes : rung->frame_bytes / 2);

	/* Re-arm before allocating the receive codec or printing to the console. */
	configure_radio(rung->sf, threshold, true);
	if (!adr_codec_open(&voice, ow, rung, true)) {
		enter_listen();
		return;
	}
	rx_rung = rung;
	rx_test_seq = 0;
	rx_expected = 0;
	rx_frame_offset = 0;
	rx_header_seen = false;
	rx_have_left = false;
	rx_conceal = 0;
	rx_last_available = 0;
	rx_deadline = app_ticks() + 1000;
	state = ADR_RECEIVE;
	stats.announces++;
	printf("ADR RX announce rung=%u\r\n", rung->id);
}

static void arm_receive_timeout(void)
{
	unsigned packet_ms = rx_rung->frame_ms *
		(rx_rung->frames_per_packet ? rx_rung->frames_per_packet : 1);

	rx_deadline = app_ticks() + 3 * packet_ms + ADR_GUARD_MS;
}

static void end_receive(bool flag)
{
	if (flag) {
		stats.end_flags++;
	} else {
		stats.timeouts++;
	}
	enter_listen();
	printf("ADR RX end %s rung=%u\r\n", flag ? "flag" : "timeout", rx_rung->id);
}

static bool accept_header(void)
{
	unsigned gap;

	if (rx_header.announce || rx_header.rung_id != rx_rung->id) {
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
	return true;
}

/* Take a snapshot of the first packet. The radio appends bytes under the same
 * lock and the main thread is the only reader that removes them. */
static bool service_packet(void)
{
	unsigned available, payload_limit = adr_packet_bytes(rx_rung);
	int length;
	bool newly_seen = false;

	if (rx_conceal != 0) {
		if (!play_frame(NULL)) {
			return false;
		}
		rx_conceal--;
		return true;
	}

	radio_lock();
	length = radio_rx_done_peek();
	available = rx_fifo_read_idx;
	if (length >= 0 && available > (unsigned)length) {
		available = length;
	}
	if (available > payload_limit) {
		available = payload_limit;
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
		remove_packet(length);
		return true;
	}

	if (rx_rung->frames_per_packet && rx_frame_offset + rx_rung->frame_bytes <= available) {
		const uint8_t *bytes = &LR20xx_rx_buf[rx_frame_offset];

		if (!play_frame(bytes)) {
			return false;
		}
		rx_frame_offset += rx_rung->frame_bytes;
		return true;
	}
	if (length < 0) {
		return false;
	}

	if (!rx_rung->frames_per_packet && !rx_header.end) {
		unsigned half = rx_rung->frame_bytes / 2;

		if ((rx_header.seq & 1) == 0) {
			rx_have_left = (unsigned)length == ADR_HEADER_BYTES + half;
			if (rx_have_left) {
				memcpy(rx_frame, &LR20xx_rx_buf[ADR_HEADER_BYTES], half);
			}
		} else {
			bool good = rx_have_left && (unsigned)length == ADR_HEADER_BYTES + half;

			if (good) {
				memcpy(&rx_frame[half], &LR20xx_rx_buf[ADR_HEADER_BYTES], half);
			}
			if (!play_frame(good ? rx_frame : NULL)) {
				return false;
			}
			rx_have_left = false;
		}
	} else if (rx_rung->frames_per_packet && !rx_header.end &&
		   rx_frame_offset < payload_limit) {
		rx_conceal += (payload_limit - rx_frame_offset) / rx_rung->frame_bytes;
	}

	remove_packet(length);
	if (rx_header.end) {
		end_receive(true);
		return false;
	}
	return true;
}

void adr_service(bool ptt)
{
	if (ptt && !ptt_previous && (state == ADR_LISTEN || state == ADR_RECEIVE)) {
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
		enter_listen();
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
