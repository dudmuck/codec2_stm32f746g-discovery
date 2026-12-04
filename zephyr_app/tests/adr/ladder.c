/* Host experiment: for each LoRa (BW, SF), what is the fastest codec mode that can be
 * streamed continuously (time-on-air <= audio duration carried, with margin)?
 * Uses the LR20xx driver's own time-on-air function. */
#include <stdio.h>
#include <string.h>
#include "lr20xx_radio_lora.h"
#include "lr20xx_hal.h"
lr20xx_hal_status_t lr20xx_hal_write(const void *c, const uint8_t *cmd, const uint16_t cl, const uint8_t *d, const uint16_t dl) { return 0; }
lr20xx_hal_status_t lr20xx_hal_read(const void *c, const uint8_t *cmd, const uint16_t cl, uint8_t *d, const uint16_t dl) { return 0; }
lr20xx_hal_status_t lr20xx_hal_direct_read(const void *c, uint8_t *d, const uint16_t dl) { return 0; }
lr20xx_hal_status_t lr20xx_hal_direct_read_fifo(const void *c, const uint8_t *cmd, const uint16_t cl, uint8_t *d, const uint16_t dl) { return 0; }
lr20xx_hal_status_t lr20xx_hal_reset(const void *c) { return 0; }
lr20xx_hal_status_t lr20xx_hal_wakeup(const void *c) { return 0; }
int lr20xx_workarounds_dcdc_configure() { return 0; }

struct mode { const char *name; int bps; int frame_ms; int bytes; };
static const struct mode modes[] = {            /* fastest first */
    {"Opus 96K", 96000, 60, 720}, {"Opus 64K", 64000, 60, 480}, {"Opus 48K", 48000, 40, 240},
    {"Opus 32K", 32000, 40, 160}, {"Opus 24K", 24000, 40, 120}, {"Opus 16K", 16000, 40, 80},
    {"Opus 12K", 12000, 40, 60},  {"Opus 8K",   8000, 40, 40},  {"Opus 6K",   6000, 40, 30},
    {"C2 3200",   3200, 20, 8},   {"C2 2400",   2400, 20, 6},   {"C2 1600",   1600, 40, 8},
    {"C2 1300",   1300, 40, 7},   {"C2 1200",   1200, 40, 6},   {"C2 700C",    700, 40, 4},
};
#define NM ((int)(sizeof(modes)/sizeof(modes[0])))
#ifndef HDR
#define HDR 3          /* ADR header bytes per LoRa packet */
#endif
#ifndef MARGIN_MS
#define MARGIN_MS 10   /* same minimum margin the firmware uses */
#endif
#ifndef CRC_ON
#define CRC_ON 0
#endif
#define MAX_PKT_AUDIO_MS 640

int main(void)
{
    static const struct { lr20xx_radio_lora_bw_t bw; int khz; } bws[] = {
        {LR20XX_RADIO_LORA_BW_1000, 1000}, {LR20XX_RADIO_LORA_BW_500, 500},
        {LR20XX_RADIO_LORA_BW_250, 250},   {LR20XX_RADIO_LORA_BW_125, 125} };
    lr20xx_radio_lora_pkt_params_t pkt = { .preamble_len_in_symb = 8, .pkt_mode = LR20XX_RADIO_LORA_PKT_EXPLICIT,
        .crc = CRC_ON ? LR20XX_RADIO_LORA_CRC_ENABLED : LR20XX_RADIO_LORA_CRC_DISABLED, .iq = LR20XX_RADIO_LORA_IQ_STANDARD };
    for (unsigned b = 0; b < sizeof(bws)/sizeof(bws[0]); b++) {
        printf("BW %4d kHz\n", bws[b].khz);
        for (int sf = 5; sf <= 12; sf++) {
            lr20xx_radio_lora_mod_params_t mod = { .sf = sf, .bw = bws[b].bw, .cr = LR20XX_RADIO_LORA_CR_4_5 };
            mod.ppm = lr20xx_radio_lora_get_recommended_ppm_offset(mod.sf, mod.bw);
            double raw_bps = sf * (bws[b].khz * 1000.0) / (1 << sf) * 4.0 / 5.0;
            int found = 0;
            for (int m = 0; m < NM && !found; m++) {
                const struct mode *md = &modes[m];
                if (md->bytes + HDR > 255) {                       /* multi-packet per codec frame */
                    int npk = (md->bytes + 239) / 240; pkt.pld_len_in_bytes = 240 + HDR;
                    int toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &mod) * npk;
                    if (toa + MARGIN_MS <= md->frame_ms) {
                        printf("  SF%-2d raw %7.0f bps -> %-8s %d pkts/frame          TOA %4d ms per %3d ms audio (duty %2d%%)\n",
                               sf, raw_bps, md->name, npk, toa, md->frame_ms, 100 * toa / md->frame_ms);
                        found = 1;
                    }
                    continue;
                }
                for (int n = 1; n * md->bytes + HDR <= 255 && n * md->frame_ms <= MAX_PKT_AUDIO_MS; n++) {
                    pkt.pld_len_in_bytes = n * md->bytes + HDR;
                    int toa = lr20xx_radio_lora_get_time_on_air_in_ms(&pkt, &mod);
                    if (toa + MARGIN_MS <= n * md->frame_ms) {
                        printf("  SF%-2d raw %7.0f bps -> %-8s %2d frames/pkt (%3d B) TOA %4d ms per %3d ms audio (duty %2d%%)\n",
                               sf, raw_bps, md->name, n, pkt.pld_len_in_bytes, toa, n * md->frame_ms, 100 * toa / (n * md->frame_ms));
                        found = 1; break;
                    }
                }
            }
            if (!found) printf("  SF%-2d raw %7.0f bps -> nothing fits (even Codec2 700C)\n", sf, raw_bps);
        }
    }
    return 0;
}
