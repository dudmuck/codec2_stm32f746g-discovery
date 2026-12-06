#ifndef ADR_POLICY_H
#define ADR_POLICY_H

#include "adr_format.h"

#define ADR_START_RUNG (ADR_RUNG_COUNT - 1)
#define ADR_REQUEST_MAX_AGE_MS 30000

struct adr_over_quality {
	int min_snr; /* quarter dB */
	unsigned packets;
	unsigned lost;
	bool have_snr;
	bool ended;
};

/* Rungs are ordered fastest to slowest. ADR_REQUEST_NONE is an unpinned TX. */
unsigned adr_policy_tx_rung(unsigned pin, unsigned request, bool heard, uint32_t age_ms);
unsigned adr_policy_request(unsigned received_rung, const struct adr_over_quality *quality);

#endif
