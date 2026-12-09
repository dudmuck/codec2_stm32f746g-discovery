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

	lv_screen_load(scr);
}

/* ---- radio screen ---------------------------------------------------------- */

static void cmd_btn_cb(lv_event_t *e)
{
	app_post_cmd((uint8_t)(intptr_t)lv_event_get_user_data(e));
}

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

	lv_screen_load_anim(scr, LV_SCR_LOAD_ANIM_NONE, 0, 0, true);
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
		int channel = radio_frequency_channel(v);

		shown_frequency = v;
		if (channel >= 0) {
			lv_label_set_text_fmt(channel_label, "ch %d  %u.%u MHz", channel,
					      v / 1000000, (v / 100000) % 10);
		} else {
			lv_label_set_text_fmt(channel_label, "%u.%06u MHz", v / 1000000, v % 1000000);
		}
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
			lv_obj_add_state(adr_button, LV_STATE_CHECKED);
			lv_obj_add_flag(pktlen_label, LV_OBJ_FLAG_HIDDEN);
		} else {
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
