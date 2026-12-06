#include "adr_policy.h"

#define SNR_MARGIN_QDB 12
#define MAX_PACKET_LOSS_PERCENT 3

unsigned adr_policy_tx_rung(unsigned pin, unsigned request, bool heard, uint32_t age_ms)
{
	if (pin < ADR_RUNG_COUNT) {
		return pin;
	}
	if (heard && request < ADR_RUNG_COUNT && age_ms <= ADR_REQUEST_MAX_AGE_MS) {
		return request;
	}
	return ADR_START_RUNG;
}

unsigned adr_policy_request(unsigned received_rung, const struct adr_over_quality *quality)
{
	unsigned candidate = ADR_START_RUNG;
	uint64_t total = (uint64_t)quality->packets + quality->lost;
	bool excessive_loss = (uint64_t)quality->lost * 100 > total * MAX_PACKET_LOSS_PERCENT;

	if (!quality->have_snr) {
		return ADR_REQUEST_NONE;
	}
	for (unsigned i = 0; i < ADR_RUNG_COUNT; i++) {
		if (quality->min_snr >= adr_required_snr(i) + SNR_MARGIN_QDB) {
			candidate = i;
			break;
		}
	}

	if (excessive_loss || (!quality->ended && quality->packets == 0)) {
		unsigned slower = received_rung < ADR_START_RUNG ? received_rung + 1 : ADR_START_RUNG;

		return candidate < slower ? slower : candidate;
	}
	if (candidate < received_rung && (!quality->ended || !quality->packets || quality->lost)) {
		return received_rung;
	}
	return candidate;
}
