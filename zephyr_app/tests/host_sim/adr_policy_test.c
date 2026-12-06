#include <assert.h>
#include <stdio.h>

#include "adr_policy.h"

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
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, 0, true, 30000) == 0);
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, 0, true, 30001) == ADR_START_RUNG);
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, 0, false, 1) == ADR_START_RUNG);
	assert(adr_policy_tx_rung(ADR_REQUEST_NONE, ADR_REQUEST_NONE, true, 1) == ADR_START_RUNG);

	struct adr_over_quality over = {
		.min_snr = adr_required_snr(0) + 12,
		.packets = 100,
		.have_snr = true,
		.ended = true,
	};

	assert(adr_policy_request(5, &over) == 0);
	over.min_snr--;
	assert(adr_policy_request(5, &over) == 1);
	over.ended = false;
	assert(adr_policy_request(5, &over) == 5);
	over.min_snr = adr_required_snr(6) + 12;
	assert(adr_policy_request(5, &over) == 6);

	over.min_snr = 40;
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
	over.have_snr = false;
	assert(adr_policy_request(3, &over) == ADR_REQUEST_NONE);

	puts("PASS ADR policy");
	return 0;
}
