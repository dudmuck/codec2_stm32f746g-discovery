/*
 * Audio streaming over the radio: the transmit pipeline (microphone -> Opus
 * -> packets), the receive pipeline (FIFO bytes -> Opus -> speaker) and the
 * main loop.  Zephyr port of lora_transceiver/Src/lora_xcvr.c and
 * freertos_tasks.c.
 *
 * What goes on the air is the same as with the FreeRTOS firmware: packets of
 * lora_payload_length bytes holding whole constant-size Opus frames with no
 * framing of their own, or (64K/96K) one Opus frame spread over consecutive
 * packets.  The structure around it is different:
 *
 *   encoder thread   waits for a microphone block, encodes it and appends the
 *                    frame to the transmit buffer (stream_tx_put_frame)
 *   radio thread     Tx done -> stream_tx_done() moves on to the next packet
 *   main thread      PTT, commands, and the whole receive side
 *
 * The transmitter is therefore driven by two events (frame produced, Tx done)
 * rather than by a polled state machine; both run with the radio lock held.
 */
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include "app.h"
#include "adr_stream.h"
#include "audio.h"
#include "audio_pcm.h"
#include "loopback.h"
#include "lr20xx.h"
#include "lr20xx_board.h"
#include "lr20xx_radio_fifo.h"
#include "radio.h"
#include "sine_table.h"
#include "ui.h"

#define MAIN_POLL_MS 10

/* ---- shared state ---------------------------------------------------------- */

uint8_t test_mode;                    /* sequence-number test frames instead of Opus data */
uint8_t sine_playback_mode;           /* 1 kHz reference tone straight to the speaker */
volatile uint8_t uart_tx_active;      /* PTT held from the console ('t' / 'r') */
volatile uint16_t tx_buf_idx;         /* write position in LR20xx_tx_buf */
volatile uint16_t rx_decode_idx;      /* bytes of LR20xx_rx_buf already decoded */

static K_SEM_DEFINE(main_wake, 0, 1);
static K_SEM_DEFINE(tx_session_sem, 0, 1);
static K_SEM_DEFINE(opus_config_sem, 1, 1);
static atomic_t tx_session_active;    /* PTT is down: encoder thread runs */
static volatile bool ptt_button;
static volatile uint32_t rx_generation;  /* bumped whenever the receive buffer restarts */


/* transmit statistics */
static uint32_t enc_time_max;         /* longest Opus encode, ms */
static uint32_t tx_cycle_max;         /* longest time between two encoded frames, ms */
static uint32_t tx_cycle_overrun_count;
static uint32_t mic_overrun_count;    /* microphone blocks that arrived while encoding */
static uint32_t cycleStartAt;

/* test mode */
static uint16_t tx_seq_num;
static uint16_t expected_rx_seq;
static uint32_t rx_frame_count;
static uint32_t rx_dropped_count;
static uint32_t rx_duplicate_count;
static uint32_t rx_corrupt_count;
static uint32_t rx_gap_count;         /* never counted on the LR2021 streaming path */
static uint32_t rx_overflow_count;    /* packets followed by bytes of the next one */
static uint32_t rx_overflow_bytes;

/* receive / speaker */
static int16_t from_decoderA[OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
static int16_t from_decoderB[OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
static const int16_t *last_decoded_frame;
static uint8_t fdb;
static uint8_t currently_decoding;
static uint32_t terminate_spkr_at_tick;  /* 0: not armed */
static uint32_t put_spkr_half_count;
static uint32_t put_spkr_full_count;
static uint8_t frameCnt;
static uint32_t tickAtFrameSecond;
static uint16_t sine_play_idx;
static uint16_t sine_step;

void app_wake(void)
{
	k_sem_give(&main_wake);
}

void stream_set_ptt_button(bool pressed)
{
	ptt_button = pressed;
	app_wake();
}

static bool multi_packet_mode(void)
{
	return streaming_cfg.packets_per_frame > 1;
}

/* ---- test mode ------------------------------------------------------------- */

/* Fill frame with sequence number for test mode */
static void test_mode_encode(uint8_t *out, uint16_t frame_size)
{
	unsigned i;

	/* Put 16-bit sequence number at start of frame */
	out[0] = tx_seq_num & 0xff;
	out[1] = (tx_seq_num >> 8) & 0xff;
	/* Fill rest with pattern based on seq num for verification */
	for (i = 2; i < frame_size; i++) {
		out[i] = (uint8_t)(tx_seq_num + i);
	}
	tx_seq_num++;
}

/* Check sequence number in received frame for test mode */
static void test_mode_decode(const uint8_t *in)
{
	static uint32_t test_frame_cnt;
	static uint32_t test_tick_at_second;
	static uint32_t dropped_this_period;
	static uint32_t dup_this_period;
	static uint32_t corrupt_this_period;
	uint16_t rx_seq = in[0] | (in[1] << 8);

	rx_frame_count++;
	test_frame_cnt++;

	if (rx_seq == expected_rx_seq) {
		/* Frame received in order - verify full frame pattern */
		unsigned i;
		int corrupt = 0;

		for (i = 2; i < _bytes_per_frame; i++) {
			uint8_t expected = (uint8_t)(rx_seq + i);

			if (in[i] != expected) {
				if (!corrupt) {
					printf("\e[35mCORRUPT seq=%u byte[%u]=%02x expect=%02x\e[0m\r\n",
					       rx_seq, i, in[i], expected);
				}
				corrupt = 1;
			}
		}
		if (corrupt) {
			rx_corrupt_count++;
			corrupt_this_period++;
		}
		expected_rx_seq++;
	} else if (rx_seq > expected_rx_seq) {
		/* Check for garbage - if jump is too large, it's likely noise/BUSY bytes */
		uint16_t gap = rx_seq - expected_rx_seq;

		if (gap > 1000) {
			/* Garbage frame (e.g., 0xF4F4 BUSY pattern) - ignore completely */
			rx_frame_count--;
			test_frame_cnt--;
			return;
		}
		/* Frames were dropped */
		rx_dropped_count += gap;
		dropped_this_period += gap;
		printf("\e[31mDROP %u frames (got %u, expected %u)\e[0m\r\n",
		       gap, rx_seq, expected_rx_seq);
		expected_rx_seq = rx_seq + 1;
	} else {
		/* Duplicate or out-of-order frame */
		rx_duplicate_count++;
		dup_this_period++;
		printf("\e[33mDUP/OOO frame (got %u, expected %u)\e[0m\r\n",
		       rx_seq, expected_rx_seq);
	}

	/* Periodic status every frames_per_sec frames */
	if (test_frame_cnt >= frames_per_sec) {
		uint32_t now = app_ticks();
		uint32_t elapsed = now - test_tick_at_second;

		if (dropped_this_period || dup_this_period || corrupt_this_period) {
			printf("%ums for %u frames (\e[31m%u dropped\e[0m, \e[33m%u dup\e[0m, "
			       "\e[35m%u corrupt\e[0m)\r\n",
			       elapsed, test_frame_cnt, dropped_this_period, dup_this_period,
			       corrupt_this_period);
		} else {
			printf("%ums for %u frames OK\r\n", elapsed, test_frame_cnt);
		}
		test_tick_at_second = now;
		test_frame_cnt = 0;
		dropped_this_period = 0;
		dup_this_period = 0;
		corrupt_this_period = 0;
	}
}

/* ---- transmit -------------------------------------------------------------- */

/* Bytes handed to the radio per transmission: one packet, or in multi-packet
 * mode (64K, 96K) one Opus frame that spans several packets. */
static uint16_t tx_unit_size(void)
{
	return multi_packet_mode() ? _bytes_per_frame : lora_payload_length;
}

/* Radio lock held.  Starts transmitting tx_size bytes from the start of the
 * transmit buffer; bytes not yet produced follow through the FIFO. */
static void stream_tx_start(uint16_t tx_size)
{
	uint32_t now = app_ticks();
	uint16_t initial_bytes;

	if (txing) {
		printf("\e[31mstillTxing\e[0m\r\n");
		ui_set_tx_duration(0, (unsigned)cycleDur);
	}
	txing = 1;
	txStartAt = now;
	cycleDur = now - cycleStartAt;
	cycleStartAt = now;

	/* Send what has been produced, rounded down to a frame boundary */
	initial_bytes = (tx_buf_produced / _bytes_per_frame) * _bytes_per_frame;
	if (initial_bytes < _bytes_per_frame) {
		initial_bytes = _bytes_per_frame;
	}

	if (Send_lr20xx_streaming(tx_size, initial_bytes) != 0) {
		printf("\e[31mTX start failed\e[0m\r\n");
		txing = 0;
		stream_state = STREAM_IDLE;
		return;
	}
	stream_state = (tx_buf_idx >= tx_size) ? STREAM_WAIT_TX : STREAM_TX_ACTIVE;
}

/* Radio lock held, at least one frame buffered, nothing on air: send the tail
 * of a transmission after the PTT was released. */
static void stream_tx_flush(void)
{
	uint16_t size = tx_unit_size();

	if (tx_buf_idx < size) {
		size = tx_buf_idx;      /* short last packet */
	}
	stream_tx_start(size);
}

/* The length of a packet is in its header, which is on air before the last
 * frames of the packet are encoded.  If the PTT is released at that point the
 * encoder keeps going until the packet is complete. */
static bool tx_tail_pending(void)
{
	return stream_state == STREAM_TX_ACTIVE;
}

/* Encoder thread: one more frame for the transmitter. */
static void stream_tx_put_frame(const uint8_t *frame)
{
	radio_lock();

	if (!atomic_get(&tx_session_active) && !tx_tail_pending()) {
		goto out;       /* PTT released while this frame was being encoded */
	}

	/* Frames for the following packets queue up behind the one on air.  If
	 * the encoder gets too far ahead of the radio, drop the frame. */
	if (tx_buf_idx + _bytes_per_frame > LR20XX_BUF_SIZE) {
		static uint8_t overflow_warn_cnt;

		if (overflow_warn_cnt < 5) {
			printf("\e[31mTX_BUF overflow prevented: idx=%u + bpf=%u > %u\e[0m\r\n",
			       tx_buf_idx, _bytes_per_frame, LR20XX_BUF_SIZE);
			overflow_warn_cnt++;
		}
		goto out;
	}

	if (test_mode) {
		/* Numbered here rather than in the encoder, so that the sequence
		 * on air has no holes when a frame is discarded above */
		test_mode_encode(&LR20xx_tx_buf[tx_buf_idx], _bytes_per_frame);
	} else {
		memcpy(&LR20xx_tx_buf[tx_buf_idx], frame, _bytes_per_frame);
	}
	tx_buf_idx += _bytes_per_frame;
	tx_buf_produced = tx_buf_idx;

	if (stream_state == STREAM_IDLE) {
		if (tx_buf_idx >= get_streaming_initial_bytes()) {
			stream_tx_start(tx_unit_size());
		}
	} else {
		if (stream_state == STREAM_TX_ACTIVE && tx_buf_idx >= tx_total_size) {
			stream_state = STREAM_WAIT_TX;
		}
		/* Top up the FIFO if the packet on air is still missing bytes */
		if (streaming_tx_active) {
			Send_lr20xx_fifo_continue();
		}
	}
out:
	radio_unlock();
}

/* Radio thread, radio lock held: a transmission (all of its packets) is over. */
void stream_tx_done(void)
{
	uint16_t sent = tx_total_size;
	uint16_t remaining = 0;

	/* Frames encoded while the packet was on air belong to the next one:
	 * move them to the start of the buffer.  After an underflow (fewer
	 * bytes produced than announced) there is nothing to keep. */
	if (tx_buf_idx > sent) {
		remaining = tx_buf_idx - sent;
		memmove(LR20xx_tx_buf, &LR20xx_tx_buf[sent], remaining);
	}
	tx_buf_idx = remaining;
	tx_buf_produced = remaining;

	if (atomic_get(&tx_session_active)) {
		/* Enough for the next packet already: start it with no gap */
		if (remaining >= get_streaming_initial_bytes()) {
			stream_tx_start(tx_unit_size());
		}
		return;
	}

	/* PTT released: send what is left, then listen */
	if (remaining >= _bytes_per_frame) {
		stream_tx_flush();
	} else {
		tx_buf_idx = 0;
		tx_buf_produced = 0;
		lora_rx_begin();
	}
}

static void ptt_begin(void)
{
	printf("keyup\r\n");

	radio_lock();
	/* rx -> tx mode switch */
	lorahal.standby();
	txing = 0;
	streaming_tx_active = 0;
	stream_state = STREAM_IDLE;
	tx_buf_idx = 0;
	tx_buf_produced = 0;
	cycleStartAt = app_ticks();
	tx_cycle_overrun_count = 0;
	tx_cycle_max = 0;
	if (multi_packet_mode()) {
		printf("keyup multi-pkt: bpf=%u, init=%u\r\n",
		       _bytes_per_frame, get_streaming_initial_bytes());
	}
	/* Nothing more will arrive of a packet that was being received.  If it
	 * was being played, the main loop ends it (noise burst, silence) on its
	 * next pass instead of leaving the last audio blocks looping. */
	rx_fifo_read_idx = 0;
	rx_decode_idx = 0;
	rx_generation++;
	radio_rx_done_flush();
	if (currently_decoding) {
		terminate_spkr_at_tick = app_ticks() | 1;
	}
	audio_in_flush();
	printf("TX_SESSION_START\r\n");
	atomic_set(&tx_session_active, 1);
	radio_unlock();

	k_sem_give(&tx_session_sem);
}

static void ptt_end(void)
{
	radio_lock();
	/* tx -> rx mode switch */
	printf("unkey %s tx_buf_idx:%u\r\n", txing ? "txing" : "-", tx_buf_idx);
	atomic_set(&tx_session_active, 0);
	if (!txing) {
		if (tx_buf_idx >= _bytes_per_frame) {
			stream_tx_flush();
		} else {
			tx_buf_idx = 0;
			tx_buf_produced = 0;
			lora_rx_begin();
		}
	}
	/* else: stream_tx_done() finishes the job when the packet on air ends */
	radio_unlock();
}

static void encoder_thread_fn(void *p1, void *p2, void *p3)
{
	static int16_t mono[OPUS_WRAPPER_SAMPLES_PER_FRAME_MAX];
	static uint8_t frame[OPUS_WRAPPER_MAX_FRAME_BYTES];

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	printf("ENC_TASK: started\r\n");

	for (;;) {
		uint32_t last_frame_tick = 0;
		unsigned captured = 0;
		bool first = true;

		k_sem_take(&tx_session_sem, K_FOREVER);
#ifdef CONFIG_APP_ADR
		if (adr_enabled()) {
			adr_encode_over();
			continue;
		}
#endif
		k_sem_take(&opus_config_sem, K_FOREVER);
		if (atomic_get(&tx_session_active) || tx_tail_pending()) {
			opus_wrapper_reset_encoder(ow);
		}
		k_sem_give(&opus_config_sem);

		while (atomic_get(&tx_session_active) || tx_tail_pending()) {
			bool overrun = false;
			const int16_t *in = audio_in_wait(K_MSEC(10), &overrun);
			uint32_t t0, dt, now;
			int enc_len;

			if (in == NULL) {
				continue;
			}
			if (first) {
				printf("ENC_TASK: got first audio\r\n");
				first = false;
			}
			if (overrun) {
				mic_overrun_count++;
			}

			audio_downmix_block(&mono[captured], in, micRightEn, micLeftEn);
			captured += AUDIO_BLOCK_FRAMES;
			if (captured < nsamp) {
				continue;
			}
			captured = 0;

			k_sem_take(&opus_config_sem, K_FOREVER);
			if (!atomic_get(&tx_session_active) && !tx_tail_pending()) {
				k_sem_give(&opus_config_sem);
				break;
			}
			t0 = app_ticks();
			enc_len = opus_wrapper_encode(ow, mono, frame);
			now = app_ticks();
			k_sem_give(&opus_config_sem);
			dt = now - t0;
			if (dt > enc_time_max) {
				enc_time_max = dt;
			}

			/* The encoder runs in CBR, so every frame must be exactly
			 * _bytes_per_frame long: the receiver has no other way to
			 * find the frame boundaries. */
			if (enc_len < 0) {
				static uint32_t enc_error_count;

				memset(frame, 0, _bytes_per_frame);
				if (++enc_error_count <= 5) {
					printf("\e[31mEncode error %d\e[0m\r\n", enc_len);
				}
			} else if ((uint16_t)enc_len < _bytes_per_frame) {
				static uint32_t enc_short_count;

				memset(&frame[enc_len], 0, _bytes_per_frame - enc_len);
				if (++enc_short_count <= 5) {
					printf("\e[33mEncode short: %d < %u\e[0m\r\n",
					       enc_len, _bytes_per_frame);
				}
			} else if ((uint16_t)enc_len > _bytes_per_frame) {
				static uint32_t enc_long_count;

				if (++enc_long_count <= 5) {
					printf("\e[31mEncode LONG: %d > %u (TRUNCATED!)\e[0m\r\n",
					       enc_len, _bytes_per_frame);
				}
			}

			/* In test mode the frame is replaced by a numbered pattern
			 * when it is queued; Opus still ran, for realistic timing. */

			/* Frame pacing: falling behind real time shows up here */
			if (last_frame_tick != 0) {
				uint32_t cycle_time = now - last_frame_tick;
				uint32_t frame_period = opus_wrapper_get_frame_ms(ow);

				if (cycle_time > tx_cycle_max) {
					tx_cycle_max = cycle_time;
				}
				if (cycle_time > frame_period + 2) {
					tx_cycle_overrun_count++;
					printf("\e[31mTX_SLOW: cycle=%ums > frame=%ums\e[0m\r\n",
					       cycle_time, frame_period);
				}
			}
			last_frame_tick = now;

			stream_tx_put_frame(frame);
		}
	}
}

K_THREAD_DEFINE(encoder_thread, CONFIG_APP_CODEC_STACK_SIZE, encoder_thread_fn, NULL, NULL, NULL,
		K_PRIO_PREEMPT(ENCODER_THREAD_PRIO), K_FP_REGS, 0);

/* ---- speaker --------------------------------------------------------------- */

#define LFSR_INIT 0x1ff
static unsigned noise_lfsr = LFSR_INIT;

static uint8_t get_pn9_byte(unsigned *lfsr)
{
	uint8_t ret = 0;
	int xor_out;

	xor_out = ((*lfsr >> 5) & 0xf) ^ (*lfsr & 0xf);   /* four bits at a time */
	*lfsr = (*lfsr >> 4) | (xor_out << 5);
	ret |= (*lfsr >> 5) & 0x0f;

	xor_out = ((*lfsr >> 5) & 0xf) ^ (*lfsr & 0xf);
	*lfsr = (*lfsr >> 4) | (xor_out << 5);
	ret |= ((*lfsr >> 1) & 0xf0);

	return ret;
}

/* Fill one 20 ms speaker block. */
static void fill_audio_buffer(int16_t *out, const int16_t *frame)
{
	if (sine_playback_mode) {
		for (unsigned i = 0; i < AUDIO_BLOCK_FRAMES; i++) {
			int16_t sample = (int16_t)(sine_table[sine_play_idx] - 0x8000);

			*out++ = sample / 4;
			*out++ = sample / 4;
			sine_play_idx = (sine_play_idx + sine_step) % SINE_TABLE_LENGTH;
		}
	} else if (frame != NULL) {
		audio_play_mono_block(out, frame);
	}
}

/* Start-of-reception beep: fills the whole speaker buffer right away.  The
 * pitch follows signal quality (RSSI and SNR of the first packet). */
static void start_tone(void)
{
	int16_t *out = audio_out_buffer();
	int v = (int)(rx_rssi + (rx_snr * 4)) + 170;
	unsigned skipcnt = (v > 2) ? (unsigned)v / 2 : 1;
	unsigned table_idx = 0;

	for (unsigned i = 0; i < 2 * audio_block_frames(); i++) {
		int16_t s = (int16_t)(sine_table[table_idx] - 0x8000);

		s /= 4;
		*out++ = s;
		*out++ = s;
		table_idx = (table_idx + skipcnt) % SINE_TABLE_LENGTH;
	}
}

/* End-of-reception: a burst of noise (squelch tail), then silence */
static void end_rx_tone(void)
{
	const k_timeout_t block_wait = K_MSEC(250);
	int16_t *out;

	currently_decoding = 0;

	if (audio_out_wait(block_wait) != NULL) {
		out = audio_out_buffer();
		for (unsigned i = 0; i < 2 * audio_block_frames(); i++) {
			int16_t s;

			s = get_pn9_byte(&noise_lfsr);
			s ^= get_pn9_byte(&noise_lfsr);
			s <<= 8;
			s += get_pn9_byte(&noise_lfsr);
			s &= 0x1fff;    /* reduce volume */
			*out++ = s;
			*out++ = s;
		}
	}

	/* Each block is silenced once it has been played */
	for (int n = 0; n < 2; n++) {
		out = audio_out_wait(block_wait);
		if (out != NULL) {
			memset(out, 0, audio_block_frames() * 2 * sizeof(int16_t));
		}
	}

	ui_set_rssi_snr(0, 0);
}

/* Hand one decoded frame to the speaker.  Blocks until the DMA has finished
 * playing a block, which is what paces the decoder to real time. */
static void put_spkr(const int16_t *frame)
{
	for (unsigned offset = 0; offset < nsamp; offset += AUDIO_BLOCK_FRAMES) {
		int16_t *out = audio_out_wait(K_MSEC(500));

		if (out == NULL) {
			return;         /* audio is not running */
		}
		if (out == audio_out_buffer()) {
			put_spkr_half_count++;
		} else {
			put_spkr_full_count++;
		}
		fill_audio_buffer(out, &frame[offset]);
	}

	fdb ^= 1;

	if (++frameCnt == frames_per_sec) {
		uint32_t now = app_ticks();

		printf("%ums for %u frames\r\n", now - tickAtFrameSecond, frames_per_sec);
		tickAtFrameSecond = now;
		frameCnt = 0;
	}
}

/* Non-blocking: if a block has been played and no new frame is being decoded,
 * repeat the last one rather than let the DMA loop over stale audio.  Used in
 * multi-packet mode while waiting for packets, and for the sine test. */
static void service_audio_output(void)
{
	int16_t *out;

	if (!sine_playback_mode) {
		if (!currently_decoding || last_decoded_frame == NULL) {
			return;
		}
	}

	out = audio_out_poll();
	if (out != NULL) {
		if (out == audio_out_buffer()) {
			put_spkr_half_count++;
		} else {
			put_spkr_full_count++;
		}
		const int16_t *last_block = last_decoded_frame == NULL ? NULL :
			&last_decoded_frame[nsamp - AUDIO_BLOCK_FRAMES];

		fill_audio_buffer(out, last_block);
	}
}

/* ---- receive --------------------------------------------------------------- */

static void arm_terminate_timer(void)
{
	terminate_spkr_at_tick = app_ticks() + inter_pkt_timeout;
	if (terminate_spkr_at_tick == 0) {
		terminate_spkr_at_tick = 1;
	}
}

void lora_rx_begin(void)
{
	radio_lock();
	rx_fifo_read_idx = 0;
	rx_decode_idx = 0;
	rx_generation++;
	radio_rx_done_flush();
	lorahal.rx(0);
	radio_unlock();
	frameCnt = 0;
}

/* How far into the receive buffer frames may be decoded.  In normal mode the
 * buffer starts at a packet boundary and frames never straddle packets, so
 * decoding stops at the end of the oldest packet: its length once it has been
 * received completely, the configured payload length until then. */
static uint16_t rx_decode_limit(void)
{
	int pkt;

	if (multi_packet_mode()) {
		return UINT16_MAX;
	}
	pkt = radio_rx_done_peek();
	return (pkt >= 0) ? (uint16_t)pkt : lora_payload_length;
}

/* Decode the complete frames the radio thread has read from the FIFO so far.
 * Each frame is handed to the speaker, which paces this loop to real time;
 * packets keep arriving (faster than real time) while it runs. */
static void stream_rx_decode(void)
{
	bool multi = multi_packet_mode();

	for (;;) {
		uint32_t gen;
		uint16_t avail, limit, idx;
		int16_t *decBuf;
		int dec_samples;

		radio_lock();
		gen = rx_generation;
		limit = rx_decode_limit();
		avail = rx_fifo_read_idx;
		idx = rx_decode_idx;
		radio_unlock();

		if (avail > limit) {
			avail = limit;
		}
		if (idx + _bytes_per_frame > avail) {
			break;
		}

		/* In test mode, check sequence numbers but still decode for timing */
		if (test_mode) {
			test_mode_decode(&LR20xx_rx_buf[idx]);
		}

		if (currently_decoding == 0) {
			opus_wrapper_reset_decoder(ow);
			fdb = 0;
			memset(from_decoderA, 0, sizeof(from_decoderA));
			memset(from_decoderB, 0, sizeof(from_decoderB));
			last_decoded_frame = from_decoderA;
			audio_out_flush();      /* drop stale speaker events */
			audio_out_overruns(true);   /* count from here, not while idle */
			start_tone();
			currently_decoding = 1;
			if (!test_mode) {
				printf("stream_start idx=%u\r\n", idx);
			}
		}

		/* We have data: the end-of-stream timeout starts over at Rx done */
		terminate_spkr_at_tick = 0;

		decBuf = fdb ? from_decoderB : from_decoderA;
		dec_samples = opus_wrapper_decode(ow, &LR20xx_rx_buf[idx], _bytes_per_frame, decBuf);
		if (dec_samples < 0) {
			/* Decoder error - fill with silence */
			memset(decBuf, 0, nsamp * sizeof(int16_t));
		}
		last_decoded_frame = decBuf;

		radio_lock();
		if (gen == rx_generation) {
			uint16_t decoded = idx + _bytes_per_frame;

			if (multi) {
				/* Reclaim the decoded frame before waiting for playback.
				 * More packets can arrive throughout that wait. */
				uint16_t remaining = rx_fifo_read_idx - decoded;

				memmove(LR20xx_rx_buf, &LR20xx_rx_buf[decoded], remaining);
				rx_fifo_read_idx = remaining;
				rx_decode_idx = 0;
				rx_generation++;
			} else {
				rx_decode_idx = decoded;
			}
		}
		radio_unlock();
		put_spkr(decBuf);
	}
}

/* Normal mode: the oldest packet in the receive buffer is complete and its
 * frames have been decoded.  Drop it; what was read after it (the start of
 * the next packet) moves to the beginning of the buffer.  gen is the buffer
 * generation in which the packet was found complete. */
static void rx_packet_finish(uint16_t pkt_size, uint32_t gen)
{
	uint16_t fifo_idx, decoded, rest;

	radio_lock();
	if (gen != rx_generation) {
		radio_unlock();
		return;         /* the buffer was restarted meanwhile */
	}
	radio_rx_done_pop();
	fifo_idx = rx_fifo_read_idx;
	decoded = rx_decode_idx;
	rest = (fifo_idx > pkt_size) ? (fifo_idx - pkt_size) : 0;
	if (rest > 0) {
		memmove(LR20xx_rx_buf, &LR20xx_rx_buf[pkt_size], rest);
		rx_overflow_count++;
		rx_overflow_bytes += rest;
	}
	if (rest < pkt_size) {
		memset(&LR20xx_rx_buf[rest], 0, pkt_size - rest);
	}
	rx_fifo_read_idx = rest;
	/* Frames already decoded past the end of this packet stay decoded */
	rx_decode_idx = (decoded > pkt_size && (pkt_size % _bytes_per_frame) == 0) ?
			(decoded - pkt_size) : 0;
	rx_generation++;
	radio_unlock();

	if (pkt_size < lora_payload_length) {
		/* A short packet is the end of the transmission */
		if (!test_mode) {
			printf("short_pkt %u\r\n", pkt_size);
		}
		terminate_spkr_at_tick = 0;
		end_rx_tone();
	} else if (currently_decoding) {
		if (!test_mode) {
			static uint32_t pkt_done_cnt;

			if (++pkt_done_cnt <= 10 || (pkt_done_cnt % 25) == 0) {
				printf("pkt_done pkt=%u fifo=%u dec=%u\r\n", pkt_size, fifo_idx, decoded);
			}
		}
		arm_terminate_timer();
	}
}

/* Normal mode: decode, and step from packet to packet.  More than one packet
 * can be waiting: the receiver plays in real time while packets arrive in
 * bursts, and the short last packet of a transmission follows the one before
 * it without a pause. */
static void rx_service_single(void)
{
	for (;;) {
		uint32_t gen;
		int pkt;

		radio_lock();
		pkt = radio_rx_done_peek();
		gen = rx_generation;
		radio_unlock();

		stream_rx_decode();

		if (pkt < 0) {
			break;          /* the packet being decoded is still arriving */
		}
		/* It was complete before this decode pass, so all of it is decoded */
		rx_packet_finish((uint16_t)pkt, gen);
	}
}

static void rx_buffer_reset(void)
{
	uint16_t clear_size = multi_packet_mode() ? _bytes_per_frame : lora_payload_length;

	radio_lock();
	lr20xx_radio_fifo_clear_rx(NULL);
	memset(LR20xx_rx_buf, 0, clear_size);
	rx_fifo_read_idx = 0;
	rx_decode_idx = 0;
	rx_generation++;
	radio_rx_done_flush();
	radio_unlock();
}

static void stream_rx_service(void)
{
	bool multi = multi_packet_mode();

	/* Service audio output for:
	 * - Multi-packet mode: handle callbacks while waiting for packets
	 * - Sine playback mode: standalone sine wave output for testing */
	if (multi || sine_playback_mode) {
		service_audio_output();
	}

	/* Decode frames as they arrive from the FIFO.  Do this BEFORE checking
	 * overflow, so that valid data read before the overflow is decoded. */
	if (multi) {
		stream_rx_decode();
	} else {
		rx_service_single();
	}

	/* FIFO overflow means bytes were lost and frame alignment with them:
	 * start over with empty buffers. */
	if (fifo_rx_overflow) {
		static uint32_t overflow_print_cnt;

		fifo_rx_overflow = 0;
		rx_buffer_reset();
		if (++overflow_print_cnt <= 5) {
			printf("\e[31mRX FIFO overflow (reset)\e[0m\r\n");
		}
	}

	if (multi && radio_rx_done_flush() > 0) {
		stream_rx_decode();
		arm_terminate_timer();
	}

	/* No packet for inter_pkt_timeout: the transmission ended on a
	 * full-length packet (or was lost) */
	if (terminate_spkr_at_tick != 0 &&
	    (int32_t)(app_ticks() - terminate_spkr_at_tick) >= 0) {
		terminate_spkr_at_tick = 0;

		printf("terminate: fifo=%u dec=%u overrun=%u half=%u full=%u\r\n",
		       rx_fifo_read_idx, rx_decode_idx, audio_out_overruns(true),
		       put_spkr_half_count, put_spkr_full_count);
		put_spkr_half_count = 0;
		put_spkr_full_count = 0;

		/* Clear hardware FIFO and indices so that nothing stale is decoded
		 * when the next transmission starts */
		rx_buffer_reset();
		end_rx_tone();
	}
}

/* ---- commands (main thread) ------------------------------------------------ */

void stream_cmd_tx_end(void)
{
	uart_tx_active = 0;
	printf("TX end enc_max=%u cycle_max=%u overruns=%u\r\n",
	       enc_time_max, tx_cycle_max, tx_cycle_overrun_count);
	enc_time_max = 0;       /* Reset for next TX session */
	tx_cycle_max = 0;
	tx_cycle_overrun_count = 0;
}

void stream_cmd_toggle_test_mode(void)
{
	test_mode ^= 1;
	tx_seq_num = 0;
	expected_rx_seq = 0;
	rx_frame_count = 0;
	rx_dropped_count = 0;
	rx_duplicate_count = 0;
	rx_corrupt_count = 0;
	rx_gap_count = 0;
	rx_overflow_count = 0;
	rx_overflow_bytes = 0;
	reset_fifo_rx_debug();
	printf("Test mode %s\r\n", test_mode ? "ON" : "OFF");
}

void stream_cmd_print_stats(void)
{
	radio_lock();
	unsigned tx_frames = tx_seq_num;
	radio_unlock();
	printf("Test TX frames: %u\r\n", tx_frames);
	radio_print_last_rx();
	printf("Test stats: frames=%u dropped=%u dup=%u corrupt=%u gaps=%u overflow=%u/%u\r\n",
	       rx_frame_count, rx_dropped_count, rx_duplicate_count, rx_corrupt_count,
	       rx_gap_count, rx_overflow_count, rx_overflow_bytes);
	printf("enc_max:%u ms overruns:%u (budget %dms)\r\n",
	       enc_time_max, mic_overrun_count, 1000 / frames_per_sec);
	printf("  fifo_rx_irqs=%u total_bytes=%u max_idx=%u\r\n",
	       get_fifo_rx_irq_count(), get_fifo_rx_total_bytes(), get_fifo_rx_max_idx());
}

void stream_cmd_toggle_sine(void)
{
	sine_playback_mode ^= 1;
	sine_play_idx = 0;
	if (!sine_playback_mode) {
		/* Stop the DMA from replaying old sine data */
		memset(audio_out_buffer(), 0, 2 * audio_block_frames() * 2 * sizeof(int16_t));
	}
	printf("Sine playback %s (direct to speaker)\r\n", sine_playback_mode ? "ON" : "OFF");
}

static bool radio_cfg_allowed(void)
{
	if (atomic_get(&tx_session_active) || txing) {
		printf("busy: transmitting\r\n");
		return false;
	}
	return true;
}

void stream_cmd_step_channel(bool up)
{
	bool adr = false;
	bool receiving = currently_decoding || terminate_spkr_at_tick;

#ifdef CONFIG_APP_ADR
	adr = adr_enabled();
	if (adr) {
		receiving = !adr_can_retune();
	}
#endif
	radio_lock();
	if (ptt_button || uart_tx_active || !radio_cfg_allowed() || receiving ||
	    rx_fifo_read_idx || radio_rx_done_peek() >= 0) {
		printf("Wait for idle before changing channel\r\n");
	} else if (radio_step_frequency(up)) {
		lr20xx_radio_fifo_clear_rx(NULL);
		if (adr) {
			lorahal.rx(0);
		} else {
			lora_rx_begin();
		}
		radio_print_frequency();
	}
	radio_unlock();
}

/* Recompute SF / buffering for the current BW, SF and packet length, and go
 * back to receive.  Radio lock held, chip in standby. */
static void radio_cfg_apply(void)
{
	adjust_sf_for_streaming();
	calculate_streaming_config();
	printf("BW=%ukHz SF%u\r\n", get_bw_khz_lr20xx(), get_sf_lr20xx());
	lora_rx_begin();
}

void stream_cmd_step_bw(bool up)
{
	if (!radio_cfg_allowed()) {
		return;
	}
	radio_lock();
	/* Must be in standby to change modulation params (per datasheet) */
	lorahal.standby();
	if (up && !lorahal.bw_at_highest()) {
		step_bw_lr20xx(true);
	} else if (!up && !lorahal.bw_at_lowest()) {
		step_bw_lr20xx(false);
	} else {
		printf("BW at limit\r\n");
	}
	radio_cfg_apply();
	radio_unlock();
}

void stream_cmd_step_sf(bool slower)
{
	if (!radio_cfg_allowed()) {
		return;
	}
	radio_lock();
	lorahal.standby();
	if (slower && !lorahal.sf_at_slowest()) {
		step_sf_lr20xx(true);
	} else if (!slower && !lorahal.sf_at_fastest()) {
		step_sf_lr20xx(false);
	} else {
		printf("SF at limit\r\n");
	}
	radio_cfg_apply();
	radio_unlock();
}

void stream_cmd_step_pktlen(bool up)
{
	if (!radio_cfg_allowed()) {
		return;
	}
	radio_lock();
	lorahal.standby();
	if (up) {
		if (lora_payload_length < 256 - _bytes_per_frame) {
			lora_payload_length += _bytes_per_frame;
		}
		printf("pktLenUp %u\r\n", lora_payload_length);
	} else {
		if (lora_payload_length > _bytes_per_frame) {
			lora_payload_length -= _bytes_per_frame;
		}
		printf("pktLenDown %u\r\n", lora_payload_length);
	}
	radio_cfg_apply();
	radio_unlock();
}

/* ---- main loop ------------------------------------------------------------- */

#ifdef CONFIG_APP_ADR
void stream_wake_encoder(void)
{
	k_sem_give(&tx_session_sem);
}

void stream_cmd_toggle_adr(void)
{
	static unsigned fixed_bw;
	static uint8_t fixed_sf;

	bool adr = adr_enabled();
	bool receiving = adr ? !adr_idle() : currently_decoding || terminate_spkr_at_tick;

	if (ptt_button || uart_tx_active || !radio_cfg_allowed() || receiving) {
		printf("Wait for idle before switching radio modes\r\n");
		ui_show_adr_busy();
		return;
	}

	k_sem_take(&opus_config_sem, K_FOREVER);
	if (adr_enabled()) {
		adr_enable(false);
		radio_lock();
		lorahal.standby();
		lorahal.loRaModemConfig(fixed_bw, fixed_sf, 1);
		radio_configure_fixed_fifo();
		radio_unlock();
		lora_rx_begin();
	} else {
		fixed_bw = get_bw_khz_lr20xx();
		fixed_sf = get_sf_lr20xx();
		currently_decoding = 0;
		terminate_spkr_at_tick = 0;
		adr_enable(true);
	}
	k_sem_give(&opus_config_sem);
}
#endif

#ifdef CONFIG_APP_CODEC_LOOPBACK
void stream_cmd_loopback_toggle(void)
{
	if (loopback_active()) {
		if (ptt_button) {
			printf("Release PTT before leaving loopback\r\n");
			return;
		}
		loopback_stop();
		uart_tx_active = 0;
		lora_rx_begin();
		return;
	}
	if (ptt_button || uart_tx_active || !radio_cfg_allowed()) {
		printf("Release PTT before starting loopback\r\n");
		return;
	}

	/* The encoder may have just finished an over. Wait for any last encode
	 * before reusing its Opus state for local loopback. */
	k_sem_take(&opus_config_sem, K_FOREVER);
	if (loopback_start(ow)) {
		radio_lock();
		lorahal.standby();
		rx_buffer_reset();
		radio_unlock();
		currently_decoding = 0;
		terminate_spkr_at_tick = 0;
	}
	k_sem_give(&opus_config_sem);
}
#endif

void stream_init(void)
{
	uint32_t audio_rate = audio_rate_hz();

	/* Table step for 1 kHz: 1024 * 1000 / rate */
	sine_step = (256 * 1000 * 4) / audio_rate;
	if (sine_step < 1) {
		sine_step = 1;
	}

	printf("audioRate=%u, opus_sr=%d, nsamp=%u, block=%u, complexity=%d, sine_step=%u\r\n",
	       audio_rate, opus_wrapper_get_sample_rate(ow), nsamp, AUDIO_BLOCK_FRAMES * 4,
	       opus_wrapper_get_complexity(ow), sine_step);
}

void stream_run(void)
{
	bool ptt_active = false;

	currently_decoding = 0;
	lora_rx_begin();

	for (;;) {
		bool ptt;

		k_sem_take(&main_wake, K_MSEC(MAIN_POLL_MS));

		console_service();

#ifdef CONFIG_APP_CODEC_LOOPBACK
		if (loopback_active()) {
			loopback_service();
			if (!loopback_active()) {
				lora_rx_begin();
			}
			continue;
		}
#endif

		ptt = ptt_button || uart_tx_active;
#ifdef CONFIG_APP_ADR
		if (adr_enabled()) {
			adr_service(ptt);
			continue;
		}
#endif
		if (ptt && !ptt_active) {
			ptt_active = true;
			ptt_begin();
		} else if (!ptt && ptt_active) {
			ptt_active = false;
			ptt_end();
		}

		stream_rx_service();
	}
}
