/*
 * Touch-screen user interface (LVGL): rate selection at boot, then the radio
 * screen.  LVGL is only ever called from the UI thread; the functions below
 * may be called from any thread and just leave a request for it.
 */
#ifndef UI_H
#define UI_H

#include <stdbool.h>

/* Start the UI thread; it comes up with the rate selection screen. */
void ui_start(void);

/* Error text on the rate selection screen. */
void ui_show_message(const char *msg);

#ifdef CONFIG_APP_CHANNEL_SCAN
struct scan_view;
void ui_show_scan(bool show);
void ui_update_scan(const struct scan_view *view);
#endif

/* Switch to the radio screen.  title is e.g. "L  24K  R". */
void ui_show_radio(const char *title, bool audio_ok);

/* Status line: duration of the last packet and the packet cycle, in ms.
 * dur <= 0 flags a transmitter overrun. */
void ui_set_tx_duration(int dur, unsigned interval);

/* Status line: signal report of the last packet; (0, 0) clears it. */
void ui_set_rssi_snr(float rssi, float snr);
void ui_set_adr_requests(bool enabled, unsigned tx, unsigned to_peer, unsigned from_peer);
void ui_show_adr_busy(void);

#endif
