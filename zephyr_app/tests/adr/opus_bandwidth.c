/* Host experiment: which audio bandwidth does libopus choose at each ladder
 * bit rate when the firmware's cap is lifted, and what does that cost in CPU
 * on the host?
 *
 * The encoder is set up as in opus_wrapper.c: 48 kHz mono, VOIP application,
 * voice signal, CBR, the rung's complexity. "capped" applies the maximum
 * bandwidth the firmware sets for that mode (get_mode_sample_rate() in
 * opus_wrapper.c); "uncapped" allows fullband and lets libopus decide.
 *
 * Limits: the input is 8 kHz speech interpolated to 48 kHz, so it holds no
 * speech above 4 kHz, and this fixed-point build has no bandwidth detection.
 * The result is the encoder's choice from the bit rate alone. It says nothing
 * about how the modes sound. Host times do not carry over to the Cortex-M7;
 * only the board's loopback timing counts.
 *
 *   build/opus_bandwidth <8kHz-mono-s16.raw>
 */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include "opus.h"

struct profile {
    const char *name;
    int bps, frame_ms, complexity, firmware_cap;
};

static const struct profile profiles[] = {   /* the Opus rungs of adr_format.c */
    { "Opus 64K", 64000, 60, 1, OPUS_BANDWIDTH_FULLBAND },
    { "Opus 48K", 48000, 40, 3, OPUS_BANDWIDTH_FULLBAND },
    { "Opus 24K", 24000, 40, 3, OPUS_BANDWIDTH_WIDEBAND },
    { "Opus 16K", 16000, 40, 3, OPUS_BANDWIDTH_WIDEBAND },
    { "Opus 12K", 12000, 40, 3, OPUS_BANDWIDTH_NARROWBAND },
    { "Opus 6K",   6000, 40, 5, OPUS_BANDWIDTH_NARROWBAND },
};

struct result {
    int bandwidth[5];   /* frames per bandwidth, narrowband first */
    int mode[3];        /* frames per mode: SILK, hybrid, CELT */
    int frames;
    double seconds;     /* encode + decode */
};

static const char *const bandwidth_name[5] = {
    "narrowband", "mediumband", "wideband", "super-wideband", "fullband"
};
static const char *const mode_name[3] = { "SILK", "hybrid", "CELT" };

static double cpu_seconds(void)
{
    struct timespec t;

    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

static int most_frequent(const int *count, int n)
{
    int best = 0;

    for (int i = 1; i < n; i++) {
        if (count[i] > count[best]) {
            best = i;
        }
    }
    return best;
}

static int run(const struct profile *p, int max_bandwidth, const short *pcm, long samples,
               struct result *r)
{
    enum { REPEATS = 20 };
    static short out[48 * 60];
    unsigned char packet[1500];
    int frame = 48 * p->frame_ms, bytes = p->bps / 8 * p->frame_ms / 1000, err;
    OpusEncoder *enc = opus_encoder_create(48000, 1, OPUS_APPLICATION_VOIP, &err);
    OpusDecoder *dec = opus_decoder_create(48000, 1, &err);

    if (enc == NULL || dec == NULL) {
        return -1;
    }
    opus_encoder_ctl(enc, OPUS_SET_BITRATE(p->bps));
    opus_encoder_ctl(enc, OPUS_SET_VBR(0));
    opus_encoder_ctl(enc, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE));
    opus_encoder_ctl(enc, OPUS_SET_DTX(0));
    opus_encoder_ctl(enc, OPUS_SET_COMPLEXITY(p->complexity));
    opus_encoder_ctl(enc, OPUS_SET_MAX_BANDWIDTH(max_bandwidth));

    *r = (struct result){ 0 };
    double start = cpu_seconds();

    for (int repeat = 0; repeat < REPEATS; repeat++) {
        for (long at = 0; at + frame <= samples; at += frame) {
            int len = opus_encode(enc, pcm + at, frame, packet, bytes);

            if (len != bytes || opus_decode(dec, packet, len, out, frame, 0) != frame) {
                return -1;
            }
            if (repeat == 0) {
                int config = packet[0] >> 3;   /* RFC 6716 section 3.1 */

                r->bandwidth[opus_packet_get_bandwidth(packet) - OPUS_BANDWIDTH_NARROWBAND]++;
                r->mode[config < 12 ? 0 : config < 16 ? 1 : 2]++;
                r->frames++;
            }
        }
    }
    r->seconds = cpu_seconds() - start;
    opus_encoder_destroy(enc);
    opus_decoder_destroy(dec);
    return 0;
}

int main(int argc, char **argv)
{
    static short in8[1 << 20];
    FILE *f = argc > 1 ? fopen(argv[1], "rb") : NULL;

    if (f == NULL) {
        fprintf(stderr, "usage: %s <8kHz-mono-s16.raw>\n", argv[0]);
        return 2;
    }
    long n8 = fread(in8, sizeof(in8[0]), sizeof(in8) / sizeof(in8[0]), f);
    fclose(f);
    long n48 = n8 * 6;
    short *pcm = malloc(n48 * sizeof(pcm[0]));

    if (n8 == 0 || pcm == NULL) {
        return 2;
    }
    for (long i = 0; i < n48; i++) {            /* linear interpolation by 6 */
        long a = in8[i / 6], b = in8[i / 6 + 1 < n8 ? i / 6 + 1 : i / 6];

        pcm[i] = (short)(a + (b - a) * (i % 6) / 6);
    }

    printf("%-9s | %-21s | %-23s | %s\n", "profile", "firmware cap", "uncapped: libopus picks",
           "host CPU, uncapped / capped");
    for (unsigned k = 0; k < sizeof(profiles) / sizeof(profiles[0]); k++) {
        const struct profile *p = &profiles[k];
        struct result capped, uncapped;

        if (run(p, p->firmware_cap, pcm, n48, &capped) != 0 ||
            run(p, OPUS_BANDWIDTH_FULLBAND, pcm, n48, &uncapped) != 0) {
            printf("%-9s | failed\n", p->name);
            return 1;
        }
        int cb = most_frequent(capped.bandwidth, 5), cm = most_frequent(capped.mode, 3);
        int ub = most_frequent(uncapped.bandwidth, 5), um = most_frequent(uncapped.mode, 3);
        char capped_text[40], uncapped_text[40];

        snprintf(capped_text, sizeof(capped_text), "%s, %s", bandwidth_name[cb], mode_name[cm]);
        snprintf(uncapped_text, sizeof(uncapped_text), "%s, %s", bandwidth_name[ub], mode_name[um]);
        bool steady = capped.bandwidth[cb] == capped.frames &&
                      uncapped.bandwidth[ub] == uncapped.frames;

        printf("%-9s | %-21s | %-23s | x%.2f%s\n", p->name, capped_text, uncapped_text,
               uncapped.seconds / capped.seconds, steady ? "" : "  (choice varied by frame)");
    }
    return 0;
}
