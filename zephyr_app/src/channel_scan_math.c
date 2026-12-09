#include <math.h>
#include <string.h>

#include "channel_scan.h"

float scan_mean_power(const float *samples, unsigned count)
{
	float sum = 0;

	for (unsigned i = 0; i < count; i++) {
		sum += samples[i];
	}
	return sum / count;
}

int16_t scan_power_db_tenths(float power)
{
	return (int16_t)lroundf(100.0f * log10f(power));
}

void scan_average_push(struct scan_average *average, const float sweep[RADIO_CHANNEL_COUNT],
		       struct scan_view *view)
{
	if (average->count < SCAN_HISTORY) {
		average->count++;
	}
	for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
		float *history = average->history[ch];

		history[average->slot] = sweep[ch];
		if (sweep[ch] > average->peak[ch]) {
			average->peak[ch] = sweep[ch];
		}
		view->bar[ch] = scan_power_db_tenths(scan_mean_power(history, average->count));
		view->peak[ch] = scan_power_db_tenths(average->peak[ch]);
	}
	average->slot = (average->slot + 1) % SCAN_HISTORY;
}

void scan_average_clear_peaks(struct scan_average *average, struct scan_view *view)
{
	memset(average->peak, 0, sizeof(average->peak));
	for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
		view->peak[ch] = INT16_MIN;
	}
}
