#include "adr_policy.h"

#define ADR_FASTEST_AUTO_RUNG 1U
#define SNR_MARGIN_QDB 12
#define STEP_UP_MARGIN_QDB 4
#define MAX_PACKET_LOSS_PERCENT 3

unsigned adr_policy_tx_rung(unsigned pin, unsigned request, bool heard, uint32_t age_ms)
{
	if (pin < ADR_RUNG_COUNT) {
		return pin;
	}
	if (heard && request < ADR_RUNG_COUNT && age_ms <= ADR_REQUEST_MAX_AGE_MS) {
		return request < ADR_FASTEST_AUTO_RUNG ? ADR_FASTEST_AUTO_RUNG : request;
	}
	return ADR_START_RUNG;
}

void adr_policy_record_snr(struct adr_over_quality *quality, int8_t snr)
{
	quality->snr_histogram[snr - INT8_MIN]++;
	quality->snr_samples++;
}

static int tenth_percentile_snr(const struct adr_over_quality *quality)
{
	unsigned rank = (quality->snr_samples - 1) / 10;

	for (int snr = INT8_MIN; snr <= INT8_MAX; snr++) {
		unsigned count = quality->snr_histogram[snr - INT8_MIN];

		if (rank < count) {
			return snr;
		}
		rank -= count;
	}
	return INT8_MIN;
}

unsigned adr_policy_request(unsigned received_rung, const struct adr_over_quality *quality)
{
	unsigned candidate = ADR_START_RUNG;
	uint64_t total = (uint64_t)quality->packets + quality->lost;
	bool excessive_loss = (uint64_t)quality->lost * 100 > total * MAX_PACKET_LOSS_PERCENT;

	if (!quality->snr_samples) {
		return ADR_REQUEST_NONE;
	}
	int snr = tenth_percentile_snr(quality);

	for (unsigned i = ADR_FASTEST_AUTO_RUNG; i < ADR_RUNG_COUNT; i++) {
		int margin = SNR_MARGIN_QDB + (i < received_rung ? STEP_UP_MARGIN_QDB : 0);

		if (snr >= adr_required_snr(i) + margin) {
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
