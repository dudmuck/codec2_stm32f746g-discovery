#include "adr_format.h"

#include <stddef.h>

#include "codec2.h"
#include "opus.h"
#include "opus_wrapper.h"

/* Order is the quality ladder. The explicit IDs are part of the wire format. */
const struct adr_rung adr_ladder[ADR_RUNG_COUNT] = {
	/* Name, ID, SF, frame ms, frame bytes, frames/packet, codec, complexity, Opus cap, RF kHz */
	{ "Opus 64K", 0,  5, 60, 480,  0, OPUS_WRAPPER_MODE_64K, ADR_NO_CODEC2, 1, OPUS_BANDWIDTH_FULLBAND, 1000 },
	{ "Opus 48K", 1,  6, 40, 240,  1, OPUS_WRAPPER_MODE_48K, ADR_NO_CODEC2, 3, OPUS_BANDWIDTH_FULLBAND, 1000 },
	{ "Opus 24K", 2,  7, 40, 120,  1, OPUS_WRAPPER_MODE_24K, ADR_NO_CODEC2, 3, OPUS_BANDWIDTH_WIDEBAND, 1000 },
	{ "Opus 16K", 3,  8, 40,  80,  2, OPUS_WRAPPER_MODE_16K, ADR_NO_CODEC2, 3, OPUS_BANDWIDTH_WIDEBAND, 1000 },
	{ "Opus 12K", 4,  9, 40,  60,  4, OPUS_WRAPPER_MODE_12K, ADR_NO_CODEC2, 3, OPUS_BANDWIDTH_WIDEBAND, 1000 },
	{ "Opus 6K",  5, 10, 40,  30,  4, OPUS_WRAPPER_MODE_6K,  ADR_NO_CODEC2, 5, OPUS_BANDWIDTH_NARROWBAND, 1000 },
	{ "Codec2 3200", 6, 11, 20, 8, 12, 0, CODEC2_MODE_3200, 0, 0, 1000 },
	{ "Codec2 1600", 7, 12, 40, 8,  8, 0, CODEC2_MODE_1600, 0, 0, 1000 },
	{ "Codec2 700C", 8, 12, 40, 4, 16, 0, CODEC2_MODE_700C, 0, 0, 500 },
};

const struct adr_rung *adr_rung_from_id(uint8_t id)
{
	for (unsigned i = 0; i < ADR_RUNG_COUNT; i++) {
		if (adr_ladder[i].id == id) {
			return &adr_ladder[i];
		}
	}
	return NULL;
}

int adr_required_snr(unsigned rung_id)
{
	/* Quarter dB on the 1000 kHz scale. Rung 8 is provisional (§9.8). */
	static const int8_t limits[ADR_RUNG_COUNT] = { -5, -19, -29, -41, -51, -63, -74, -87, -97 };

	return limits[rung_id];
}

int adr_gate_snr(unsigned rung_id)
{
	/* The measured 1% PER point remains the reference for rate selection.
	 * Give a valid audio frame 1.25 dB more headroom before concealment. */
	return adr_required_snr(rung_id) - 5;
}

unsigned adr_payload_bytes(const struct adr_rung *rung)
{
	return rung->frames_per_packet ?
		rung->frame_bytes * rung->frames_per_packet : rung->frame_bytes / 2;
}

unsigned adr_packet_bytes(const struct adr_rung *rung)
{
	return ADR_HEADER_BYTES + adr_payload_bytes(rung) + ADR_PAYLOAD_CHECK_BYTES;
}

/* CRC-8/ATM, processed MSB first with no final XOR. */
static uint8_t crc8(const uint8_t *bytes, unsigned len, uint8_t crc)
{
	for (unsigned i = 0; i < len; i++) {
		crc ^= bytes[i];
		for (unsigned bit = 0; bit < 8; bit++) {
			crc = (crc << 1) ^ ((crc & 0x80) ? 0x07 : 0);
		}
	}
	return crc;
}

uint8_t adr_payload_crc(const uint8_t *bytes, unsigned len)
{
	return crc8(bytes, len, 0);
}

static uint8_t header_crc(const uint8_t *bytes)
{
	return crc8(bytes, ADR_HEADER_BYTES - 1, 0xa3); /* Format version 3. */
}

#define ADR_ANNOUNCE_CRC_SEED 0xb3

void adr_announce_encode(uint8_t *out, const struct adr_header *header)
{
	out[0] = (header->rung_id << 4) | header->request;
	out[1] = crc8(out, 1, ADR_ANNOUNCE_CRC_SEED);
}

bool adr_announce_decode(struct adr_header *header, const uint8_t *in)
{
	if (in[1] != crc8(in, 1, ADR_ANNOUNCE_CRC_SEED) || adr_rung_from_id(in[0] >> 4) == NULL) {
		return false;
	}
	*header = (struct adr_header) {
		.rung_id = in[0] >> 4,
		.request = in[0] & 0x0f,
		.announce = true,
	};
	return true;
}

void adr_header_encode(uint8_t *out, const struct adr_header *header)
{
	out[0] = (header->rung_id << 4) | header->request;
	out[1] = header->seq | (header->end ? 0x40 : 0);
	out[2] = header_crc(out);
}

bool adr_header_decode(struct adr_header *header, const uint8_t *in)
{
	if ((in[1] & 0x80) || in[2] != header_crc(in)) {
		return false;
	}
	*header = (struct adr_header) {
		.rung_id = in[0] >> 4,
		.request = in[0] & 0x0f,
		.seq = in[1] & ADR_SEQ_MASK,
		.end = (in[1] & 0x40) != 0,
	};
	return true;
}
