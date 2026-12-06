#ifndef ADR_POLICY_H
#define ADR_POLICY_H

#include "adr_format.h"

#define ADR_START_RUNG (ADR_RUNG_COUNT - 1)
#define ADR_REQUEST_MAX_AGE_MS 30000

struct adr_over_quality {
	unsigned snr_histogram[UINT8_MAX + 1]; /* signed quarter-dB readings, offset by 128 */
	unsigned snr_samples;
	unsigned packets;
	unsigned lost;
	bool ended;
};

/* Rungs are ordered fastest to slowest. ADR_REQUEST_NONE is an unpinned TX. */
unsigned adr_policy_tx_rung(unsigned pin, unsigned request, bool heard, uint32_t age_ms);
void adr_policy_record_snr(struct adr_over_quality *quality, int8_t snr);
unsigned adr_policy_request(unsigned received_rung, const struct adr_over_quality *quality);

#endif
