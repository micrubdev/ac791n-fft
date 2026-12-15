/* C interface to libfm1_spectrum.a (Rust crate fm1-spectrum). */
#ifndef FM1_SPECTRUM_H
#define FM1_SPECTRUM_H

#include <stddef.h>
#include <stdint.h>

#define SPECTRUM_BARS 16U

/* Boot only, before the audio interrupt is enabled. Enables capture.
 * Returns 0 on success, -1 if already initialized. */
int spectrum_init(void);

/* Audio ISR only. `block` holds `words` interleaved stereo Q23 samples,
 * e.g. spectrum_tap_q23(rendered, FM1_BLOCK_WORDS) after fm1_output_mix().
 * Only downmixes into one of two 256-sample windows (no FFT); a leaf in
 * .volatile_ram_code. Never blocks: drops samples while both windows wait. */
void spectrum_tap_q23(const int32_t *block, size_t words);

/* Control task only. Decays `bars` by 8, then runs the FFT on each window
 * the ISR has completed and merges it in by peak. Each bar is 0..255 (the
 * default range covers about -72..0 dBFS). Returns windows analyzed (0..2). */
uint32_t spectrum_poll(uint8_t bars[SPECTRUM_BARS]);

#endif
