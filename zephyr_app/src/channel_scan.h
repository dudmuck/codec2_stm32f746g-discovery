#ifndef CHANNEL_SCAN_H
#define CHANNEL_SCAN_H

#include <stdint.h>

#include "radio.h"

#define SCAN_READS 64
#define SCAN_HISTORY 4
#define SCAN_BACK 'X'
#define SCAN_CLEAR 'C'
#define SCAN_USE 'U'
#define SCAN_SELECT 0xa0

struct scan_average {
	float history[RADIO_CHANNEL_COUNT][SCAN_HISTORY];
	float peak[RADIO_CHANNEL_COUNT];
	unsigned slot;
	unsigned count;
};

struct scan_view {
	unsigned sweep;
	unsigned elapsed_us;
	int selected;
	int16_t bar[RADIO_CHANNEL_COUNT];  /* tenths of dBm */
	int16_t peak[RADIO_CHANNEL_COUNT];
};

float scan_mean_power(const float *samples, unsigned count);
int16_t scan_power_db_tenths(float power);
void scan_average_push(struct scan_average *average, const float sweep[RADIO_CHANNEL_COUNT],
		       struct scan_view *view);
void scan_average_clear_peaks(struct scan_average *average, struct scan_view *view);
void channel_scan(void);

#endif
