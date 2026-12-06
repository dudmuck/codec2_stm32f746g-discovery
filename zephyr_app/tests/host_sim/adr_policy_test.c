#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "adr_policy.h"

static void set_snr(struct adr_over_quality *quality, int8_t snr)
{
	memset(quality->snr_histogram, 0, sizeof(quality->snr_histogram));
	quality->snr_samples = 0;
	adr_policy_record_snr(quality, snr);
}

int main(void)
{
	const uint8_t vector[] = "123456789";
	const uint8_t v1_announce[] = { 0x7f, 0x80, 0xe5 };
	const uint8_t v2_announce[] = { 0x7f, 0x80, 0xda };
	struct adr_header header;

	assert(adr_payload_crc(vector, sizeof(vector) - 1) == 0xf4);
	assert(!adr_header_decode(&header, v1_announce));
	assert(adr_header_decode(&header, v2_announce) && header.announce);

	for (unsigned rung = 0; rung < ADR_RUNG_COUNT; rung++) {
		assert(adr_gate_snr(rung) == adr_required_snr(rung) - 5);
	}

	assert(adr_policy_tx_rung(3, 0, true, 1) == 3);
	assert(adr_policy_tx_rung(3, 0, false, 30001) == 3);
	assert(adr_policy_tx_rung(0, 1, true, 1) == 0);
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, 0, true, 30000) == 1);
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, 2, true, 1) == 2);
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, 0, true, 30001) == ADR_START_RUNG);
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, 0, false, 1) == ADR_START_RUNG);
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, ADR_REQUEST_NONE, true, 1) == ADR_START_RUNG);

	struct adr_over_quality over = {
		.packets = 100,
		.ended = true,
	};

	set_snr(&over, adr_required_snr(0) + 12);
	assert(adr_policy_request(0, &over) == 1);
	assert(adr_policy_request(1, &over) == 1);
	set_snr(&over, adr_required_snr(1) + 16);
	assert(adr_policy_request(5, &over) == 1);
	over.ended = false;
	assert(adr_policy_request(0, &over) == 1);
	assert(adr_policy_request(5, &over) == 5);
	set_snr(&over, adr_required_snr(1) + 15);
	over.ended = true;
	assert(adr_policy_request(5, &over) == 2);
	set_snr(&over, adr_required_snr(6) + 12);
	assert(adr_policy_request(5, &over) == 6);

	set_snr(&over, 40);
	over.ended = true;
	over.packets = 97;
	over.lost = 3;
	assert(adr_policy_request(3, &over) == 3);
	over.packets--;
	over.lost++;
	assert(adr_policy_request(3, &over) == 4);

	over.packets = 0;
	over.lost = 0;
	assert(adr_policy_request(3, &over) == 3);
	over.ended = false;
	assert(adr_policy_request(3, &over) == 4);
	assert(adr_policy_request(ADR_START_RUNG, &over) == ADR_START_RUNG);

	struct adr_over_quality noisy = { .ended = true, .packets = 11 };
	int step_up = adr_required_snr(1) + 16;

	assert(adr_policy_request(2, &noisy) == ADR_REQUEST_NONE);
	adr_policy_record_snr(&noisy, step_up - 5);
	for (int i = 0; i < 9; i++) {
		adr_policy_record_snr(&noisy, step_up + 3);
	}
	assert(adr_policy_request(2, &noisy) == 2);
	adr_policy_record_snr(&noisy, step_up + 3);
	assert(adr_policy_request(2, &noisy) == 1);
	adr_policy_record_snr(&noisy, step_up - 5);
	assert(adr_policy_request(2, &noisy) == 2);

	puts("PASS ADR policy");
	return 0;
}
