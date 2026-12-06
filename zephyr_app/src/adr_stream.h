#ifndef ADR_STREAM_H
#define ADR_STREAM_H

#include <stdbool.h>

#ifdef CONFIG_APP_ADR
bool adr_enabled(void);
bool adr_idle(void);
void adr_enable(bool enabled);
void adr_select_rung(unsigned index);
void adr_unpin_rung(void);
void adr_service(bool ptt);
void adr_encode_over(void);
void adr_tx_done(void);
void adr_print_stats(void);
void adr_toggle_packet_trace(void);
void adr_toggle_measure_rx(void);
void adr_toggle_measure_tx(void);
void adr_cycle_measure_profile(void);
void adr_toggle_measure_replay(void);
void adr_set_bench_power(bool next);
void adr_reset_stats(void);
#endif

#endif
