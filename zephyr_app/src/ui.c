/*
 * Touch-screen user interface on LVGL: the rate selection screen shown at
 * boot, then the radio screen (bandwidth, spreading factor, microphone gain,
 * packet length, link status).  Replaces the BSP_LCD / BSP_TS drawing code of
 * the FreeRTOS firmware.
 *
 * Buttons do not act on the radio themselves: they post the same single-key
 * commands as the serial console, which the main thread executes.  LVGL is
 * not thread safe, so every lv_* call is made from the UI thread; the ui_*()
 * functions called by other threads only store what should be shown.
 */
#include <stdint.h>
#include <stdlib.h>

#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>

#include <lvgl.h>

#include "app.h"
#include "adr_format.h"
#include "audio.h"
#include "channel_scan.h"
#include "lr20xx.h"
#include "radio.h"
#include "ui.h"

#define UI_STACK_SIZE   12288
#define UI_REFRESH_MS   100

#define COLOR_BLUE      lv_color_hex(0x0000c0)
#define COLOR_WHITE     lv_color_hex(0xffffff)
#define COLOR_BLACK     lv_color_hex(0x000000)
#define COLOR_RED       lv_color_hex(0xe00000)
#define COLOR_GREEN     lv_color_hex(0x00c000)

/* requests from other threads */
enum {
	REQ_MESSAGE,
	REQ_RADIO_SCREEN,
	REQ_STATUS,
#ifdef CONFIG_APP_ADR
	REQ_ADR_BUSY,
#endif
};
static atomic_t requests;
#ifdef CONFIG_APP_ADR
static atomic_t adr_requests;
#endif

enum status_kind {
	STATUS_NONE,
	STATUS_TX,
	STATUS_RSSI,
};

static struct k_spinlock status_lock;
static struct {
	enum status_kind kind;
	int tx_dur;
	unsigned tx_interval;
	float rssi;
	float snr;
} status;

static const char *message_text;
static char radio_title[24];
static bool radio_audio_ok;

/* rate selection screen */
static lv_obj_t *msg_label;
static lv_obj_t *rate_screen;
static lv_obj_t *rate_frequency;

#ifdef CONFIG_APP_CHANNEL_SCAN
static struct k_spinlock scan_lock;
static struct scan_view scan_snapshot;
static atomic_t scan_visible;
static lv_obj_t *scan_screen;
static lv_obj_t *scan_bars[RADIO_CHANNEL_COUNT];
static lv_obj_t *scan_peaks[RADIO_CHANNEL_COUNT];
static lv_obj_t *scan_marks[RADIO_CHANNEL_COUNT];
static lv_obj_t *scan_readout;
static lv_obj_t *scan_use;
#endif

/* radio screen */
static lv_obj_t *bw_label;
static lv_obj_t *sf_label;
static lv_obj_t *mic_label;
static lv_obj_t *channel_label;
static lv_obj_t *pktlen_label;
static lv_obj_t *status_label;
static lv_obj_t *opmode_label;
static lv_obj_t *fixed_radio_buttons[6];
#ifdef CONFIG_APP_ADR
static lv_obj_t *adr_label;
static lv_obj_t *adr_button;
static lv_obj_t *radio_title_label;
#endif
static bool radio_screen_shown;

/* ---- widgets --------------------------------------------------------------- */

static lv_obj_t *make_label(lv_obj_t *parent, const char *text, const lv_font_t *font,
			    int x, int y)
{
	lv_obj_t *label = lv_label_create(parent);

	lv_label_set_text(label, text);
	lv_obj_set_style_text_font(label, font, 0);
	lv_obj_set_pos(label, x, y);
	return label;
}

static lv_obj_t *make_button(lv_obj_t *parent, const char *text, const lv_font_t *font,
			     int x, int y, int w, int h, lv_event_cb_t cb, intptr_t arg)
{
	lv_obj_t *btn = lv_button_create(parent);
	lv_obj_t *label = lv_label_create(btn);

	lv_obj_set_pos(btn, x, y);
	lv_obj_set_size(btn, w, h);
	lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, (void *)arg);

	lv_label_set_text(label, text);
	lv_obj_set_style_text_font(label, font, 0);
	lv_obj_center(label);
	return btn;
}

static lv_obj_t *make_screen(void)
{
	lv_obj_t *scr = lv_obj_create(NULL);

	lv_obj_set_style_bg_color(scr, COLOR_WHITE, 0);
	lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
	lv_obj_set_style_text_color(scr, COLOR_BLUE, 0);
	lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
	return scr;
}

/* ---- rate selection screen ------------------------------------------------- */

static void rate_btn_cb(lv_event_t *e)
{
	app_post_cmd(CMD_RATE_SELECT + (uint8_t)(intptr_t)lv_event_get_user_data(e));
}

static void mic_btn_cb(lv_event_t *e)
{
	lv_obj_t *btn = lv_event_get_target_obj(e);
	bool on = lv_obj_has_state(btn, LV_STATE_CHECKED);

	if ((intptr_t)lv_event_get_user_data(e) == 0) {
		micRightEn = on;
		printf("micRightEn:%d\r\n", micRightEn);
	} else {
		micLeftEn = on;
		printf("micLeftEn:%d\r\n", micLeftEn);
	}
}

static void cmd_btn_cb(lv_event_t *e)
{
	app_post_cmd((uint8_t)(intptr_t)lv_event_get_user_data(e));
}

static void refresh_frequency(lv_obj_t *label)
{
	unsigned hz = radio_selected_frequency();
	int channel = radio_frequency_channel(hz);

	if (channel >= 0) {
		lv_label_set_text_fmt(label, "ch %d  %u.%u MHz", channel,
				      hz / 1000000, (hz / 100000) % 10);
	} else {
		lv_label_set_text_fmt(label, "%u.%06u MHz", hz / 1000000, hz % 1000000);
	}
}

static void build_rate_screen(void)
{
	lv_obj_t *scr = make_screen();
	lv_obj_t *bar = lv_obj_create(scr);
	lv_obj_t *title;
	lv_obj_t *btn;

	/* title bar */
	lv_obj_remove_style_all(bar);
	lv_obj_set_pos(bar, 0, 0);
	lv_obj_set_size(bar, lv_pct(100), 30);
	lv_obj_set_style_bg_color(bar, COLOR_BLUE, 0);
	lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
	title = lv_label_create(bar);
	lv_label_set_text(title, "select vocoder rate");
	lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
	lv_obj_set_style_text_color(title, COLOR_WHITE, 0);
	lv_obj_center(title);

	if (CONFIG_APP_BOARD_LABEL[0] != '\0') {
		title = make_label(bar, CONFIG_APP_BOARD_LABEL, &lv_font_montserrat_24, 10, 2);
		lv_obj_set_style_text_color(title, COLOR_WHITE, 0);
	}

	/* rates, in two columns: 6K..24K and 32K..96K */
	for (int i = 0; modeStr[i] != NULL; i++) {
		int col = (i < 5) ? 0 : 1;
		int row = (i < 5) ? i : i - 5;

		make_button(scr, modeStr[i], &lv_font_montserrat_24,
			    20 + col * 120, 42 + row * 45, 100, 38, rate_btn_cb, i);
	}
#ifdef CONFIG_APP_ADR
	make_button(scr, "ADR", &lv_font_montserrat_24, 140, 222, 100, 38,
		    cmd_btn_cb, CMD_START_ADR);
#endif

	/* microphone enables, both on by default */
	btn = make_button(scr, "micRight", &lv_font_montserrat_14, 360, 80, 100, 44, mic_btn_cb, 0);
	lv_obj_add_flag(btn, LV_OBJ_FLAG_CHECKABLE);
	lv_obj_add_state(btn, LV_STATE_CHECKED);
	lv_obj_set_style_bg_color(btn, lv_color_hex(0x808080), 0);
	lv_obj_set_style_bg_color(btn, COLOR_BLUE, LV_STATE_CHECKED);

	btn = make_button(scr, "micLeft", &lv_font_montserrat_14, 360, 160, 100, 44, mic_btn_cb, 1);
	lv_obj_add_flag(btn, LV_OBJ_FLAG_CHECKABLE);
	lv_obj_add_state(btn, LV_STATE_CHECKED);
	lv_obj_set_style_bg_color(btn, lv_color_hex(0x808080), 0);
	lv_obj_set_style_bg_color(btn, COLOR_BLUE, LV_STATE_CHECKED);

	msg_label = make_label(scr, "", &lv_font_montserrat_14, 260, 240);
	lv_obj_set_style_text_color(msg_label, COLOR_RED, 0);
	rate_screen = scr;
	rate_frequency = make_label(scr, "", &lv_font_montserrat_14, 264, 48);
	refresh_frequency(rate_frequency);
#ifdef CONFIG_APP_CHANNEL_SCAN
	make_button(scr, "SCAN", &lv_font_montserrat_14, 264, 126, 84, 40,
		    cmd_btn_cb, SCAN_BACK);
#endif

	lv_screen_load(scr);
}

#ifdef CONFIG_APP_CHANNEL_SCAN
#define PLOT_X 46
#define PLOT_TOP 31
#define PLOT_BOTTOM 217
#define BAR_STEP 18
#define DBM_BOTTOM (-1150)
#define DBM_TOP (-350)

static int scan_y(int dbm_tenths)
{
	int level = CLAMP(dbm_tenths, DBM_BOTTOM, DBM_TOP) - DBM_BOTTOM;

	return PLOT_BOTTOM - level * (PLOT_BOTTOM - PLOT_TOP) / (DBM_TOP - DBM_BOTTOM);
}

static lv_obj_t *scan_rect(lv_obj_t *parent, int x, int y, int width, int height, lv_color_t color)
{
	lv_obj_t *rect = lv_obj_create(parent);

	lv_obj_remove_style_all(rect);
	lv_obj_remove_flag(rect, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
	lv_obj_set_pos(rect, x, y);
	lv_obj_set_size(rect, width, height);
	lv_obj_set_style_bg_color(rect, color, 0);
	lv_obj_set_style_bg_opa(rect, LV_OPA_COVER, 0);
	return rect;
}

static void build_scan_screen(void)
{
	lv_obj_t *title;
	lv_obj_t *header;

	scan_screen = make_screen();
	header = scan_rect(scan_screen, 0, 0, 480, 27, COLOR_BLUE);
	title = make_label(header, CONFIG_APP_BOARD_LABEL, &lv_font_montserrat_14, 8, 5);
	lv_obj_set_style_text_color(title, COLOR_WHITE, 0);
	title = make_label(header, "Channel scan (dBm)", &lv_font_montserrat_14, 174, 5);
	lv_obj_set_style_text_color(title, COLOR_WHITE, 0);
	for (int dbm = -115; dbm <= -35; dbm += 10) {
		int y = scan_y(dbm * 10);
		lv_obj_t *label = make_label(scan_screen, "", &lv_font_montserrat_14, 3, y - 7);

		lv_label_set_text_fmt(label, "%d", dbm);
		scan_rect(scan_screen, PLOT_X, y, 432, 1, lv_color_hex(0xd6d6d6));
	}
	for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
		int x = PLOT_X + ch * BAR_STEP;

		scan_bars[ch] = scan_rect(scan_screen, x + 3, PLOT_BOTTOM, 12, 1, COLOR_GREEN);
		scan_peaks[ch] = scan_rect(scan_screen, x + 2, PLOT_BOTTOM, 14, 2, COLOR_BLACK);
		scan_marks[ch] = scan_rect(scan_screen, x + 3, PLOT_BOTTOM + 2, 12, 3, COLOR_BLUE);
		lv_obj_t *target = scan_rect(scan_screen, x, PLOT_TOP, BAR_STEP,
					     PLOT_BOTTOM - PLOT_TOP + 6, COLOR_WHITE);

		lv_obj_set_style_bg_opa(target, LV_OPA_TRANSP, 0);
		lv_obj_add_flag(target, LV_OBJ_FLAG_CLICKABLE);
		lv_obj_add_event_cb(target, cmd_btn_cb, LV_EVENT_CLICKED,
				    (void *)(intptr_t)(SCAN_SELECT + ch));
	}
	scan_readout = make_label(scan_screen, "", &lv_font_montserrat_14, 46, 223);
	make_button(scan_screen, "BACK", &lv_font_montserrat_14, 10, 243, 90, 28, cmd_btn_cb, SCAN_BACK);
	make_button(scan_screen, "CLR", &lv_font_montserrat_14, 195, 243, 90, 28, cmd_btn_cb, SCAN_CLEAR);
	scan_use = make_button(scan_screen, "USE", &lv_font_montserrat_14, 380, 243, 90, 28,
			       cmd_btn_cb, SCAN_USE);
}

static void refresh_scan_screen(void)
{
	struct scan_view view;
	k_spinlock_key_t key = k_spin_lock(&scan_lock);

	view = scan_snapshot;
	k_spin_unlock(&scan_lock, key);
	unsigned quiet = 0;
	int session = radio_frequency_channel(radio_selected_frequency());

	for (unsigned ch = 1; ch < RADIO_CHANNEL_COUNT; ch++) {
		if (view.bar[ch] < view.bar[quiet]) {
			quiet = ch;
		}
	}
	for (unsigned ch = 0; ch < RADIO_CHANNEL_COUNT; ch++) {
		int rise = view.bar[ch] - view.bar[quiet];
		int y = scan_y(view.bar[ch]);
		lv_color_t color = rise < 10 ? lv_color_hex(0x228247) :
				   rise <= 30 ? lv_color_hex(0xd38412) : COLOR_RED;

		lv_obj_set_y(scan_bars[ch], y);
		lv_obj_set_height(scan_bars[ch], MAX(1, PLOT_BOTTOM - y));
		lv_obj_set_style_bg_color(scan_bars[ch], color, 0);
		lv_obj_set_style_outline_width(scan_bars[ch], ch == session ? 1 : 0, 0);
		lv_obj_set_style_outline_color(scan_bars[ch], COLOR_BLACK, 0);
		lv_obj_set_y(scan_peaks[ch], scan_y(view.peak[ch]));
		lv_obj_set_flag(scan_peaks[ch], LV_OBJ_FLAG_HIDDEN, view.peak[ch] == INT16_MIN);
		lv_obj_set_flag(scan_marks[ch], LV_OBJ_FLAG_HIDDEN, ch != quiet && ch != view.selected);
		lv_obj_set_style_bg_color(scan_marks[ch], ch == view.selected ? COLOR_BLUE : COLOR_GREEN, 0);
	}
	lv_obj_set_state(scan_use, LV_STATE_DISABLED, view.selected < 0);
	int ch = view.selected < 0 ? (int)quiet : view.selected;
	unsigned hz = radio_channel_hz(ch);
	int avg = -view.bar[ch];
	int peak = -view.peak[ch];
	int rise = view.bar[ch] - view.bar[quiet];
	char peak_text[20] = "";

	if (view.peak[ch] != INT16_MIN) {
		snprintf(peak_text, sizeof(peak_text), "  -%d.%d peak", peak / 10, peak % 10);
	}
	lv_label_set_text_fmt(scan_readout, "%sch %d  %u.%u MHz  -%d.%d dBm avg%s  +%d.%d dB",
			      view.selected < 0 ? "Quietest  " : "", ch, hz / 1000000,
			      (hz / 100000) % 10, avg / 10, avg % 10, peak_text, rise / 10, rise % 10);
}
#endif

/* ---- radio screen ---------------------------------------------------------- */

#ifdef CONFIG_APP_ADR
static void adr_btn_cb(lv_event_t *e)
{
	lv_obj_t *btn = lv_event_get_target_obj(e);

	/* Use the displayed state so multiple taps queued before refresh ask
	 * for the same mode. The main thread accepts or rejects the request. */
	app_post_cmd(lv_obj_has_state(btn, LV_STATE_CHECKED) ? CMD_ADR_OFF : CMD_ADR_ON);
}
#endif

/* An UP button, a value, a DOWN button, stacked */
static lv_obj_t *make_updown(lv_obj_t *scr, int x, int y, uint8_t up_cmd, uint8_t down_cmd,
			     lv_obj_t **buttons)
{
	lv_obj_t *up = make_button(scr, "UP", &lv_font_montserrat_14, x, y, 84, 30,
				   cmd_btn_cb, up_cmd);
	lv_obj_t *value = make_label(scr, "", &lv_font_montserrat_24, x, y + 33);
	lv_obj_t *down = make_button(scr, "DOWN", &lv_font_montserrat_14, x, y + 64, 84, 30,
				     cmd_btn_cb, down_cmd);

	if (buttons) {
		buttons[0] = up;
		buttons[1] = down;
	}
	return value;
}

static void build_radio_screen(void)
{
	lv_obj_t *scr = make_screen();
	lv_obj_t *label;

	/* which microphones, which rate */
	label = lv_label_create(scr);
	lv_label_set_text(label, radio_title);
#ifdef CONFIG_APP_ADR
	radio_title_label = label;
#endif
	lv_obj_set_style_text_font(label, &lv_font_montserrat_24, 0);
	lv_obj_align(label, LV_ALIGN_TOP_MID, 0, 2);

	if (CONFIG_APP_BOARD_LABEL[0] != '\0') {
		make_label(scr, CONFIG_APP_BOARD_LABEL, &lv_font_montserrat_24, 10, 2);
	}

	label = lv_label_create(scr);
	lv_label_set_text(label, radio_audio_ok ? "AUDIO INIT OK" : "AUDIO INIT FAIL - try to reset board");
	lv_obj_set_style_text_font(label, &lv_font_montserrat_14, 0);
	lv_obj_set_style_text_color(label, radio_audio_ok ? COLOR_GREEN : COLOR_RED, 0);
	lv_obj_align(label, LV_ALIGN_TOP_MID, 0, 30);

	/* Post the same commands as the console. */
	bw_label = make_updown(scr, 10, 50, 'B', 'b', &fixed_radio_buttons[0]);
	sf_label = make_updown(scr, 126, 50, 'F', 'f', &fixed_radio_buttons[2]);
	channel_label = make_updown(scr, 230, 50, ']', '[', NULL);
	lv_obj_set_style_text_font(channel_label, &lv_font_montserrat_14, 0);
	mic_label = make_updown(scr, 370, 50, 'q', 'a', NULL);

	fixed_radio_buttons[4] = make_button(scr, "UP", &lv_font_montserrat_14, 10, 152, 84, 30,
					    cmd_btn_cb, CMD_PKTLEN_UP);
	fixed_radio_buttons[5] = make_button(scr, "DOWN", &lv_font_montserrat_14, 10, 188, 84, 30,
					    cmd_btn_cb, CMD_PKTLEN_DOWN);
	pktlen_label = make_label(scr, "", &lv_font_montserrat_24, 104, 170);
#ifdef CONFIG_APP_ADR
	adr_button = make_button(scr, "ADR OFF", &lv_font_montserrat_14,
				 370, 170, 100, 34, adr_btn_cb, 0);
	lv_obj_set_style_bg_color(adr_button, COLOR_BLUE, LV_STATE_CHECKED);
	adr_label = make_label(scr, "", &lv_font_montserrat_14, 104, 206);
#endif

	/* bottom line: link status on the left, radio state on the right */
	status_label = make_label(scr, "", &lv_font_montserrat_24, 6, 240);
	lv_obj_set_style_bg_color(status_label, COLOR_RED, 0);

	opmode_label = lv_label_create(scr);
	lv_label_set_text(opmode_label, "");
	lv_obj_set_style_text_font(opmode_label, &lv_font_montserrat_24, 0);
	lv_obj_set_style_text_color(opmode_label, COLOR_BLACK, 0);
	lv_obj_set_style_pad_hor(opmode_label, 8, 0);
	lv_obj_align(opmode_label, LV_ALIGN_BOTTOM_RIGHT, -6, -6);

	lv_screen_load(scr);
	lv_obj_delete(rate_screen);
#ifdef CONFIG_APP_CHANNEL_SCAN
	if (scan_screen) {
		lv_obj_delete(scan_screen);
	}
#endif
	radio_screen_shown = true;
}

static void refresh_status_line(void)
{
	enum status_kind kind;
	int tx_dur;
	unsigned tx_interval;
	float rssi, snr;
	k_spinlock_key_t key = k_spin_lock(&status_lock);

	kind = status.kind;
	tx_dur = status.tx_dur;
	tx_interval = status.tx_interval;
	rssi = status.rssi;
	snr = status.snr;
	k_spin_unlock(&status_lock, key);

	lv_obj_set_style_bg_opa(status_label, LV_OPA_TRANSP, 0);
	lv_obj_set_style_text_color(status_label, COLOR_BLUE, 0);

	switch (kind) {
	case STATUS_TX: {
		/* airtime of the last packet / packet cycle: the transmit duty */
		unsigned duty = (tx_interval > 0 && tx_dur > 0) ? (unsigned)(tx_dur * 100) / tx_interval : 0;

		if (tx_dur <= 0) {
			lv_obj_set_style_bg_opa(status_label, LV_OPA_COVER, 0);
			lv_obj_set_style_text_color(status_label, COLOR_BLACK, 0);
		}
		lv_label_set_text_fmt(status_label, "%02u%%  %3d / %u", duty, tx_dur, tx_interval);
		break;
	}
	case STATUS_RSSI: {
		int rssi_x10 = (int)(rssi * 10.0f);
		int snr_x10 = (int)(snr * 10.0f);

		lv_label_set_text_fmt(status_label, "%s%d.%ddBm %s%d.%ddB",
				      (rssi_x10 < 0) ? "-" : "", abs(rssi_x10) / 10, abs(rssi_x10) % 10,
				      (snr_x10 < 0) ? "-" : "", abs(snr_x10) / 10, abs(snr_x10) % 10);
		break;
	}
	default:
		lv_label_set_text(status_label, "");
		break;
	}
}

static void refresh_radio_screen(void)
{
	static unsigned shown_bw = UINT32_MAX;
	static unsigned shown_sf = UINT32_MAX;
	static unsigned shown_mic = UINT32_MAX;
	static unsigned shown_frequency = UINT32_MAX;
	static unsigned shown_pktlen = UINT32_MAX;
	static unsigned shown_mode = UINT32_MAX;
	unsigned v;

	v = get_bw_khz_lr20xx();
	if (v != shown_bw) {
		shown_bw = v;
		lv_label_set_text_fmt(bw_label, "%uKHz", v);
	}
	v = get_sf_lr20xx();
	if (v != shown_sf) {
		shown_sf = v;
		lv_label_set_text_fmt(sf_label, "SF%u", v);
	}
	v = audio_get_mic_gain();
	if (v != shown_mic) {
		shown_mic = v;
		lv_label_set_text_fmt(mic_label, "mic:%u", v);
	}
	v = radio_selected_frequency();
	if (v != shown_frequency) {
		shown_frequency = v;
		refresh_frequency(channel_label);
	}
	v = lora_payload_length;
	if (v != shown_pktlen) {
		shown_pktlen = v;
		lv_label_set_text_fmt(pktlen_label, "%u pktLength", v);
	}

	/* the mode the driver last commanded (the status word read back from the
	 * chip lags one command behind) */
	v = LR20xx_chipMode;
	if (v != shown_mode) {
		shown_mode = v;
		switch (v) {
		case LR20XX_SYSTEM_CHIP_MODE_RX:
			lv_label_set_text(opmode_label, "RX");
			lv_obj_set_style_bg_color(opmode_label, COLOR_GREEN, 0);
			lv_obj_set_style_bg_opa(opmode_label, LV_OPA_COVER, 0);
			break;
		case LR20XX_SYSTEM_CHIP_MODE_TX:
			lv_label_set_text(opmode_label, "TX");
			lv_obj_set_style_bg_color(opmode_label, COLOR_RED, 0);
			lv_obj_set_style_bg_opa(opmode_label, LV_OPA_COVER, 0);
			break;
		default: /* sleep, standby, FS */
			lv_label_set_text(opmode_label, "");
			lv_obj_set_style_bg_opa(opmode_label, LV_OPA_TRANSP, 0);
			break;
		}
	}

	if (atomic_test_and_clear_bit(&requests, REQ_STATUS)) {
		refresh_status_line();
	}
#ifdef CONFIG_APP_ADR
	static atomic_val_t shown_adr = -1;
	static bool showing_busy;
	static uint32_t busy_until;
	atomic_val_t adr = atomic_get(&adr_requests);

	if (atomic_test_and_clear_bit(&requests, REQ_ADR_BUSY)) {
		busy_until = k_uptime_get_32() + 2000;
		showing_busy = true;
		lv_label_set_text(adr_label, "Wait for idle");
	}
	bool busy = showing_busy && (int32_t)(busy_until - k_uptime_get_32()) > 0;
	bool adr_changed = adr != shown_adr;

	if (adr_changed && (shown_adr < 0 || (adr != 0) != (shown_adr != 0))) {
		lv_label_set_text(lv_obj_get_child(adr_button, 0), adr ? "ADR ON" : "ADR OFF");
		if (adr) {
			lv_label_set_text_fmt(radio_title_label, "%c  ADR  %c",
					      micLeftEn ? 'L' : ' ', micRightEn ? 'R' : ' ');
			lv_obj_add_state(adr_button, LV_STATE_CHECKED);
			lv_obj_add_flag(pktlen_label, LV_OBJ_FLAG_HIDDEN);
		} else {
			lv_label_set_text(radio_title_label, radio_title);
			lv_obj_remove_state(adr_button, LV_STATE_CHECKED);
			lv_obj_remove_flag(pktlen_label, LV_OBJ_FLAG_HIDDEN);
		}
		for (unsigned i = 0; i < ARRAY_SIZE(fixed_radio_buttons); i++) {
			if (adr) {
				lv_obj_add_state(fixed_radio_buttons[i], LV_STATE_DISABLED);
			} else {
				lv_obj_remove_state(fixed_radio_buttons[i], LV_STATE_DISABLED);
			}
		}
	}
	shown_adr = adr;
	if (!busy && (adr_changed || showing_busy)) {
		showing_busy = false;
		if (adr) {
			unsigned to_peer = (adr >> 4) & 0xf;
			unsigned from_peer = adr & 0xf;

			lv_label_set_text_fmt(adr_label, "TX rung %u   Request to peer %c   Heard %c",
					      (unsigned)((adr >> 8) & 0xf),
					      to_peer == ADR_REQUEST_NONE ? '-' : (int)('0' + to_peer),
					      from_peer == ADR_REQUEST_NONE ? '-' : (int)('0' + from_peer));
		} else {
			lv_label_set_text(adr_label, "");
		}
	}
#endif
}

static void refresh_timer_cb(lv_timer_t *timer)
{
	ARG_UNUSED(timer);

	if (atomic_test_and_clear_bit(&requests, REQ_MESSAGE) && !radio_screen_shown) {
		lv_label_set_text(msg_label, message_text);
	}
	if (atomic_test_and_clear_bit(&requests, REQ_RADIO_SCREEN)) {
		build_radio_screen();
	}
#ifdef CONFIG_APP_CHANNEL_SCAN
	if (!radio_screen_shown && atomic_get(&scan_visible)) {
		if (!scan_screen) {
			build_scan_screen();
		}
		if (lv_screen_active() != scan_screen) {
			lv_screen_load(scan_screen);
			lv_timer_set_period(timer, 20);
		}
		if (atomic_test_and_clear_bit(&scan_visible, 1)) {
			refresh_scan_screen();
		}
	} else if (!radio_screen_shown && lv_screen_active() != rate_screen) {
		refresh_frequency(rate_frequency);
		lv_screen_load(rate_screen);
		lv_timer_set_period(timer, UI_REFRESH_MS);
	}
#endif
	if (radio_screen_shown) {
		refresh_radio_screen();
	}
}

/* ---- thread ---------------------------------------------------------------- */

static void ui_thread_fn(void *p1, void *p2, void *p3)
{
	const struct device *display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	if (!device_is_ready(display)) {
		printf("\e[31mdisplay not ready\e[0m\r\n");
		return;
	}

	build_rate_screen();
	lv_timer_create(refresh_timer_cb, UI_REFRESH_MS, NULL);
	lv_timer_handler();
	display_blanking_off(display);

	for (;;) {
		uint32_t wait_ms = lv_timer_handler();

		k_msleep(CLAMP(wait_ms, 5, 30));
	}
}

static K_THREAD_STACK_DEFINE(ui_stack, UI_STACK_SIZE);
static struct k_thread ui_thread;

void ui_start(void)
{
	k_thread_create(&ui_thread, ui_stack, K_THREAD_STACK_SIZEOF(ui_stack), ui_thread_fn,
			NULL, NULL, NULL, K_PRIO_PREEMPT(UI_THREAD_PRIO), 0, K_NO_WAIT);
	k_thread_name_set(&ui_thread, "ui");
}

/* ---- called from other threads --------------------------------------------- */

void ui_show_message(const char *msg)
{
	message_text = msg;
	atomic_set_bit(&requests, REQ_MESSAGE);
}

#ifdef CONFIG_APP_CHANNEL_SCAN
void ui_show_scan(bool show)
{
	atomic_set(&scan_visible, show);
}

void ui_update_scan(const struct scan_view *view)
{
	k_spinlock_key_t key = k_spin_lock(&scan_lock);

	scan_snapshot = *view;
	k_spin_unlock(&scan_lock, key);
	atomic_set_bit(&scan_visible, 1);
}
#endif

void ui_show_radio(const char *title, bool audio_ok)
{
	snprintf(radio_title, sizeof(radio_title), "%s", title);
	radio_audio_ok = audio_ok;
	atomic_set_bit(&requests, REQ_RADIO_SCREEN);
}

void ui_set_tx_duration(int dur, unsigned interval)
{
	k_spinlock_key_t key = k_spin_lock(&status_lock);

	status.kind = STATUS_TX;
	status.tx_dur = dur;
	status.tx_interval = interval;
	k_spin_unlock(&status_lock, key);
	atomic_set_bit(&requests, REQ_STATUS);
}

void ui_set_rssi_snr(float rssi, float snr)
{
	k_spinlock_key_t key = k_spin_lock(&status_lock);

	status.kind = (rssi == 0 && snr == 0) ? STATUS_NONE : STATUS_RSSI;
	status.rssi = rssi;
	status.snr = snr;
	k_spin_unlock(&status_lock, key);
	atomic_set_bit(&requests, REQ_STATUS);
}

#ifdef CONFIG_APP_ADR
void ui_set_adr_requests(bool enabled, unsigned tx, unsigned to_peer, unsigned from_peer)
{
	atomic_set(&adr_requests, enabled ? 0x1000 | (tx << 8) | (to_peer << 4) | from_peer : 0);
}

void ui_show_adr_busy(void)
{
	atomic_set_bit(&requests, REQ_ADR_BUSY);
}
#endif
