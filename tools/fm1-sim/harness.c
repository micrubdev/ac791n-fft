/* Headless FM-1 UI regression test for the SPECTRUM page.
 *
 * Links fm1_open's browser-simulator sources (FM1_HOST_TEST) natively with the
 * host build of fm1-spectrum. Real engine audio goes through the real Rust
 * analyzer and the real app/screen.c draws into the simulator framebuffer.
 * Screenshots are written as PPM; the process exits non-zero on failure. */
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "instrument.h" /* fm1_open app/: groove_get_view, groove_tempo_current */

void sim_boot(unsigned clear);
void sim_control(unsigned kind, unsigned index, int value);
const float *sim_render(void);
const uint16_t *sim_pixels(void);
int spectrum_init(void);
void spectrum_tap_q23(const int32_t *block, size_t words);

enum { WORDS = 256, W = 240, H = 240 };
enum { BUTTON = 0, KEY = 1, ENCODER = 2 };
enum { EDIT = 6, HOME = 8, SAVE = 9, SEQ = 11 };
/* screen.c: ACCENT bars, AMBER near full scale, inside SPEC_X/SPEC_TOP area. */
enum { ACCENT = 0x07ff, AMBER = 0xfd20, BAR_X0 = 8, BAR_X1 = 232, BAR_Y0 = 56, BAR_Y1 = 208 };

static const char *out_dir = ".";
static int failures;

static void run(unsigned blocks)
{
    static int32_t q23[WORDS];
    for (unsigned b = 0; b < blocks; ++b) {
        const float *out = sim_render();
        /* Output is the previous block's Q23 samples / 2^23: convert back exactly. */
        for (unsigned i = 0; i < WORDS; ++i) q23[i] = (int32_t)lrintf(out[i] * 8388608.0f);
        spectrum_tap_q23(q23, WORDS);
    }
}
static void press(unsigned button)
{
    sim_control(BUTTON, button, 1); run(2);
    sim_control(BUTTON, button, 0); run(2);
}
static void shot(const char *name, uint16_t copy[W * H])
{
    char path[1024];
    snprintf(path, sizeof path, "%s/%s.ppm", out_dir, name);
    const uint16_t *p = sim_pixels();
    if (copy) memcpy(copy, p, sizeof(uint16_t) * W * H);
    FILE *f = fopen(path, "wb");
    if (!f) { fprintf(stderr, "cannot write %s\n", path); ++failures; return; }
    fprintf(f, "P6\n%d %d\n255\n", W, H);
    for (unsigned i = 0; i < W * H; ++i) {
        unsigned c = p[i];
        fputc((int)((c >> 11) * 255 / 31), f);
        fputc((int)(((c >> 5) & 63) * 255 / 63), f);
        fputc((int)((c & 31) * 255 / 31), f);
    }
    fclose(f);
}
static unsigned bar_pixels(void)
{
    const uint16_t *p = sim_pixels();
    unsigned n = 0;
    for (unsigned y = BAR_Y0; y < BAR_Y1; ++y)
        for (unsigned x = BAR_X0; x < BAR_X1; ++x)
            n += p[y * W + x] == ACCENT || p[y * W + x] == AMBER;
    return n;
}
static void check(int ok, const char *what, unsigned value)
{
    printf("%s %-44s (%u)\n", ok ? "PASS" : "FAIL", what, value);
    failures += !ok;
}
/* Song state the non-track encoders would edit on other pages. */
struct song { uint8_t program[8], volume[8], modified[8]; uint16_t tempo[8]; unsigned bpm; };
static struct song song_state(void)
{
    struct song s;
    memset(&s, 0, sizeof s);
    for (unsigned t = 0; t < 8; ++t) {
        struct groove_view v;
        memset(&v, 0, sizeof v);
        groove_get_view(t, 0, &v);
        s.program[t] = v.program; s.volume[t] = v.volume;
        s.modified[t] = v.modified; s.tempo[t] = v.tempo;
    }
    s.bpm = groove_tempo_current();
    return s;
}
static void hold_keys(const unsigned *keys, unsigned n, int down)
{
    for (unsigned i = 0; i < n; ++i) sim_control(KEY, keys[i], down);
}

int main(int argc, char **argv)
{
    static uint16_t home_before[W * H], home_after[W * H];
    static const unsigned chord[] = {12, 16, 19}, single[] = {12};
    if (argc > 1) out_dir = argv[1];
    if (spectrum_init() != 0) { puts("FAIL spectrum_init"); return 1; }

    sim_boot(1);
    run(40);
    shot("0_home", home_before);
    check(bar_pixels() == 0, "HOME shows no spectrum bars", bar_pixels());

    /* SEQ+EDIT opens ACTIONS; SPECTRUM is the last entry. */
    sim_control(BUTTON, SEQ, 1); run(4);
    sim_control(BUTTON, EDIT, 1); run(4);
    sim_control(BUTTON, EDIT, 0); sim_control(BUTTON, SEQ, 0); run(4);
    sim_control(ENCODER, 0, 60); run(8);
    shot("1_actions", NULL);
    press(SAVE); run(20);
    shot("2_spectrum_idle", NULL);
    check(bar_pixels() == 0, "silent SPECTRUM page draws empty bars", bar_pixels());

    /* View-only page: encoders 2..7 must not edit the song. */
    struct song before = song_state();
    for (unsigned e = 1; e < 7; ++e) { sim_control(ENCODER, e, 3); run(4); }
    struct song after = song_state();
    check(!memcmp(&before, &after, sizeof before), "other encoders leave the song untouched", after.bpm);

    hold_keys(chord, 3, 1); run(120);
    shot("3_spectrum_chord", NULL);
    unsigned lit = bar_pixels();
    check(lit > 2000, "chord on track 1 lights the bars", lit);

    hold_keys(chord, 3, 0); run(1000); /* ~2.9 s: release tail plus bar decay */
    shot("4_spectrum_release", NULL);
    check(bar_pixels() < lit / 4, "bars decay after release", bar_pixels());

    sim_control(ENCODER, 0, 1); run(12); /* encoder 1: next track */
    hold_keys(single, 1, 1); run(120);
    shot("5_spectrum_track2", NULL);
    check(bar_pixels() > 2000, "note on track 2 lights the bars", bar_pixels());
    hold_keys(single, 1, 0); run(60);
    sim_control(ENCODER, 0, -1); run(12);

    press(HOME); run(20);
    shot("6_back_home", home_after);
    check(!memcmp(home_before, home_after, sizeof home_before), "HOME pixel-identical after visiting page", 0);

    printf("%s: %d failure(s)\n", failures ? "FAILED" : "OK", failures);
    return failures != 0;
}
