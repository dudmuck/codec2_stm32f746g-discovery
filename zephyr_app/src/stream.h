/* Console / touch commands implemented by stream.c (main thread only). */
#ifndef STREAM_H
#define STREAM_H

#include <stdbool.h>

void stream_cmd_tx_end(void);
void stream_cmd_toggle_test_mode(void);
void stream_cmd_print_stats(void);
void stream_cmd_toggle_sine(void);
void stream_cmd_step_bw(bool up);
void stream_cmd_step_sf(bool slower);
void stream_cmd_step_pktlen(bool up);
void stream_cmd_step_channel(bool up);
#ifdef CONFIG_APP_ADR
void stream_cmd_toggle_adr(void);
#endif

#ifdef CONFIG_APP_CODEC_LOOPBACK
void stream_cmd_loopback_toggle(void);
#endif

#endif
