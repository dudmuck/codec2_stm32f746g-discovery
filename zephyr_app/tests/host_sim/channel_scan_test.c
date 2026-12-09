#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "channel_scan.h"

int main(void)
{
	struct scan_average average = { 0 };
	struct scan_view view = { 0 };
	float sweep[RADIO_CHANNEL_COUNT];
	const float input[] = { 1.0e-11f, 1.0e-10f, 1.0e-11f, 1.0e-11f, 1.0e-10f, 1.0e-11f };
	const int16_t means[] = { -1100, -1026, -1040, -1049, -1026, -1049 };

	assert(scan_power_db_tenths(scan_mean_power(input, 2)) == -1026);
	for (unsigned i = 0; i < sizeof(input) / sizeof(input[0]); i++) {
		for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
			sweep[ch] = input[i];
		}
		scan_average_push(&average, sweep, &view);
		assert(view.bar[0] == means[i] && view.bar[23] == means[i]);
		assert(view.peak[0] == (i ? -1000 : -1100));
	}
	scan_average_clear_peaks(&average, &view);
	assert(view.peak[0] == INT16_MIN && view.peak[23] == INT16_MIN);
	assert(view.bar[0] == -1049);
	scan_average_push(&average, sweep, &view);
	assert(view.peak[0] == -1100);
	assert(view.bar[0] == -1049);
	puts("Scan linear average, history, peak hold and CLR passed.");
}
