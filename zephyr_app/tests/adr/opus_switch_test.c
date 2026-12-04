/* Host experiment: can ONE Opus encoder + ONE decoder (fixed 48 kHz API rate)
 * change bitrate / audio bandwidth / frame duration every packet with CBR,
 * with the decoder needing no out-of-band information?
 *
 * Optional 4th argument, letters:
 *   f  add noise above 4 kHz, so that the wideband and fullband modes have
 *      something to carry (the input file is 8 kHz speech)
 *   r  reset encoder and decoder (OPUS_RESET_STATE) at every mode change, as
 *      at the start of an over, and check that the settings survive it */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <opus.h>

#define FS 48000
struct step { int bitrate; int bw; int frame_ms; const char *name; };
static const struct step ladder[] = {
    { 6000, OPUS_BANDWIDTH_NARROWBAND, 40, "6K"  }, { 8000, OPUS_BANDWIDTH_NARROWBAND, 40, "8K" },
    {12000, OPUS_BANDWIDTH_NARROWBAND, 40, "12K" }, {16000, OPUS_BANDWIDTH_WIDEBAND,   40, "16K" },
    {24000, OPUS_BANDWIDTH_WIDEBAND,   40, "24K" }, {32000, OPUS_BANDWIDTH_FULLBAND,   40, "32K" },
    {48000, OPUS_BANDWIDTH_FULLBAND,   40, "48K" }, {64000, OPUS_BANDWIDTH_FULLBAND,   60, "64K" },
    {96000, OPUS_BANDWIDTH_FULLBAND,   60, "96K" },
};
#define NLAD ((int)(sizeof(ladder)/sizeof(ladder[0])))
static const char *bwname(int bw) {
    switch (bw) { case OPUS_BANDWIDTH_NARROWBAND: return "NB"; case OPUS_BANDWIDTH_MEDIUMBAND: return "MB";
    case OPUS_BANDWIDTH_WIDEBAND: return "WB"; case OPUS_BANDWIDTH_SUPERWIDEBAND: return "SWB";
    case OPUS_BANDWIDTH_FULLBAND: return "FB"; default: return "?"; }
}
static const char *tocmode(unsigned char toc) {
    if (toc & 0x80) return "CELT"; if ((toc & 0x60) == 0x60) return "HYBRID"; return "SILK";
}
int main(int argc, char **argv)
{
    FILE *f = fopen(argv[1], "rb"); if (!f) { perror("in"); return 1; }
    fseek(f, 0, SEEK_END); long n8 = ftell(f) / 2; fseek(f, 0, SEEK_SET);
    short *in8 = malloc(n8 * 2); if (fread(in8, 2, n8, f) != (size_t)n8) return 1; fclose(f);
    long n48 = n8 * 6; short *in = malloc(n48 * 2), *out = calloc(n48 + 48000, 2);
    for (long i = 0; i < n48; i++) {            /* linear-interpolate 8k -> 48k */
        long k = i / 6; int fr = i % 6; int a = in8[k], b = in8[k + 1 < n8 ? k + 1 : k];
        in[i] = (short)(a + (b - a) * fr / 6);
    }
    const char *opt = argc > 4 ? argv[4] : "";
    int fullband = strchr(opt, 'f') != NULL, reset = strchr(opt, 'r') != NULL, bad_cfg = 0;
    if (fullband) {                             /* noise that follows the speech level */
        unsigned lfsr = 1; long env = 0;
        for (long i = 0; i < n48; i++) {
            long mag = labs((long)in[i]) * 256;
            env += (mag - env) / 480;           /* about 10 ms */
            lfsr = lfsr * 1664525u + 1013904223u;
            long v = in[i] + ((long)(short)(lfsr >> 16) * (env / 256) / 32768) / 3;
            in[i] = (short)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
        }
    }
    int err; OpusEncoder *enc = opus_encoder_create(FS, 1, OPUS_APPLICATION_VOIP, &err);
    OpusDecoder *dec = opus_decoder_create(FS, 1, &err);
    opus_encoder_ctl(enc, OPUS_SET_VBR(0)); opus_encoder_ctl(enc, OPUS_SET_COMPLEXITY(5));
    opus_encoder_ctl(enc, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE)); opus_encoder_ctl(enc, OPUS_SET_DTX(0));
    printf("state sizes (host fixed-point build): encoder %d bytes, decoder %d bytes\n",
           opus_encoder_get_size(1), opus_decoder_get_size(1));

    int switch_every_ms = atoi(argv[2]);      /* how often the mode changes */
    long pos = 0, opos = 0, t_ms = 0; int idx = 0, dir = 1, nswitch = 0, bad_len = 0, bad_dec = 0;
    long seg_frames = 0; int seg_bytes = 0; unsigned char seg_toc = 0; int seg_bw = 0; long next_switch = switch_every_ms;
    long *switch_pos = calloc(100000, sizeof(long));
    unsigned char pkt[1500];
    for (;;) {
        const struct step *s = &ladder[idx];
        int fsz = FS * s->frame_ms / 1000;
        if (pos + fsz > n48) break;
        opus_encoder_ctl(enc, OPUS_SET_BITRATE(s->bitrate));
        opus_encoder_ctl(enc, OPUS_SET_MAX_BANDWIDTH(s->bw));
        int len = opus_encode(enc, in + pos, fsz, pkt, sizeof(pkt));
        int expect = s->bitrate * s->frame_ms / 8000;
        if (len != expect) bad_len++;
        /* decoder gets ONLY the packet bytes: no mode, no rate, no frame duration */
        int ns = opus_decode(dec, pkt, len, out + opos, 5760, 0);
        if (ns != fsz) bad_dec++;
        seg_frames++; seg_bytes = len; seg_toc = pkt[0]; seg_bw = opus_packet_get_bandwidth(pkt);
        pos += fsz; opos += ns > 0 ? ns : fsz; t_ms += s->frame_ms;
        if (t_ms >= next_switch) {
            if (nswitch < 2 * NLAD)
                printf("  %-4s %2dms frames: %3d bytes/frame  TOC=%-6s %-3s nb_frames_in_pkt=%d\n", s->name, s->frame_ms,
                       seg_bytes, tocmode(seg_toc), bwname(seg_bw), opus_packet_get_nb_frames(pkt, len));
            switch_pos[nswitch++] = opos;
            idx += dir; if (idx == NLAD - 1 || idx == 0) dir = -dir;
            if (reset) {
                opus_int32 vbr = -1, cx = -1, dtx = -1;
                opus_encoder_ctl(enc, OPUS_RESET_STATE); opus_decoder_ctl(dec, OPUS_RESET_STATE);
                opus_encoder_ctl(enc, OPUS_GET_VBR(&vbr)); opus_encoder_ctl(enc, OPUS_GET_COMPLEXITY(&cx));
                opus_encoder_ctl(enc, OPUS_GET_DTX(&dtx));
                if (vbr != 0 || cx != 5 || dtx != 0) bad_cfg++;
            }
            next_switch += switch_every_ms; seg_frames = 0;
        }
    }
    /* click detector: peak first-difference near switch points vs. everywhere else */
    double sum2 = 0; long cnt = 0; int peak_all = 0, peak_sw = 0;
    for (long i = 1; i < opos; i++) { int d = abs(out[i] - out[i - 1]); sum2 += (double)d * d; cnt++; if (d > peak_all) peak_all = d; }
    for (int k = 0; k < nswitch; k++)
        for (long i = switch_pos[k] - 480; i < switch_pos[k] + 480; i++)
            if (i > 0 && i < opos) { int d = abs(out[i] - out[i - 1]); if (d > peak_sw) peak_sw = d; }
    double e_in = 0, e_out = 0; for (long i = 0; i < pos; i++) e_in += (double)in[i] * in[i];
    for (long i = 0; i < opos; i++) e_out += (double)out[i] * out[i];
    printf("switch every %d ms: %d mode switches over %.1f s; wrong-size packets=%d decode errors=%d\n",
           switch_every_ms, nswitch, pos / (double)FS, bad_len, bad_dec);
    if (fullband) printf("  input: noise added above 4 kHz\n");
    if (reset) printf("  reset at every switch: settings lost after a reset=%d\n", bad_cfg);
    printf("  first-difference: rms=%.0f  peak anywhere=%d  peak within +/-10ms of a switch=%d\n",
           sqrt(sum2 / cnt), peak_all, peak_sw);
    printf("  output/input energy ratio: %.2f dB\n", 10 * log10(e_out / e_in));
    if (argc > 3) { FILE *o = fopen(argv[3], "wb"); fwrite(out, 2, opos, o); fclose(o); }
    return 0;
}
