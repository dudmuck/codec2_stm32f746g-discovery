#ifndef ADR_FORMAT_H
#define ADR_FORMAT_H

#include <stdbool.h>
#include <stdint.h>

#define ADR_HEADER_BYTES 3
#define ADR_ANNOUNCE_BYTES 2
#define ADR_PAYLOAD_CHECK_BYTES 1
#define ADR_RUNG_COUNT 9
#define ADR_SEQ_MASK 63
#define ADR_REQUEST_NONE 15
#define ADR_NO_CODEC2 (-1)
#define ADR_RENDEZVOUS_BW_KHZ 500
#define ADR_RENDEZVOUS_SF 12
#define ADR_GUARD_MS 10
#define ADR_500_KHZ_SNR_OFFSET_QDB 11

struct adr_rung {
	const char *name;
	uint8_t id;
	uint8_t sf;
	uint8_t frame_ms;
	uint16_t frame_bytes;
	uint8_t frames_per_packet; /* zero means two half-frame packets */
	int opus_mode;
	int codec2_mode;
	int complexity;
	int opus_max_bandwidth;
	uint16_t bw_khz;
};

struct adr_header {
	uint8_t rung_id;
	uint8_t request;
	uint8_t seq;
	bool announce;
	bool end;
};

extern const struct adr_rung adr_ladder[ADR_RUNG_COUNT];
const struct adr_rung *adr_rung_from_id(uint8_t id);
int adr_required_snr(unsigned rung_id); /* quarter dB */
int adr_gate_snr(unsigned rung_id);     /* quarter dB */
unsigned adr_packet_bytes(const struct adr_rung *rung);
unsigned adr_payload_bytes(const struct adr_rung *rung);
uint8_t adr_payload_crc(const uint8_t *bytes, unsigned len);
void adr_announce_encode(uint8_t *out, const struct adr_header *header);
bool adr_announce_decode(struct adr_header *header, const uint8_t *in);
void adr_header_encode(uint8_t *out, const struct adr_header *header);
bool adr_header_decode(struct adr_header *header, const uint8_t *in);

#endif
