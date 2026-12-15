/* C interface to libfm1_spectrum.a (Rust crate fm1-spectrum). */
#ifndef FM1_SPECTRUM_H
#define FM1_SPECTRUM_H

#include <stddef.h>
#include <stdint.h>

#define SPECTRUM_BARS 16U

/* Boot only, before the audio interrupt is enabled.
 * Returns 0 on success, -1 if already initialized. */
int spectrum_init(void);

/* Audio ISR only. `block` holds `words` interleaved stereo Q23 samples,
 * e.g. spectrum_tap_q23(rendered, FM1_BLOCK_WORDS) after fm1_output_mix().
 * Never blocks; emits one frame per 256 mono samples (every 2nd FM-1 block).
 * Linked into .volatile_ram_code. */
void spectrum_tap_q23(const int32_t *block, size_t words);

/* Control task only. Decays `bars` by 8, then merges (by peak) every frame
 * queued since the last call. Each bar is 0..255 (default range covers
 * about -72..0 dBFS). Returns the number of frames consumed. */
uint32_t spectrum_poll(uint8_t bars[SPECTRUM_BARS]);

#endif
