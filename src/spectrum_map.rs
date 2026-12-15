//! Logarithmic band grouping and perceptual (dB) amplitude mapping.

use crate::fft256::N;
use crate::shared_ipc::{SpectrumFrame, NUM_BARS};

/// Half-open FFT bin ranges `[start, end)` per bar, covering bins `1..128`
/// (DC bin 0 is skipped). Single bins at the bottom, then roughly
/// logarithmic (each band ~1.3x the previous) toward Nyquist.
///
/// At `Fs = 48 kHz` one bin is 187.5 Hz: bar 0 is ~188 Hz, bar 8 spans
/// ~2.8–3.4 kHz, bar 15 spans ~17.3–24 kHz.
pub const BAR_RANGES_16: [(u8, u8); NUM_BARS] = [
    (1, 2),
    (2, 3),
    (3, 4),
    (4, 5),
    (5, 7),
    (7, 9),
    (9, 12),
    (12, 15),
    (15, 19),
    (19, 24),
    (24, 31),
    (31, 40),
    (40, 52),
    (52, 68),
    (68, 92),
    (92, 128),
];

// Compile-time check: contiguous, non-empty, exactly covering 1..N/2.
const _: () = {
    assert!(BAR_RANGES_16[0].0 == 1);
    assert!(BAR_RANGES_16[NUM_BARS - 1].1 as usize == N / 2);
    let mut i = 0;
    while i < NUM_BARS {
        assert!(BAR_RANGES_16[i].0 < BAR_RANGES_16[i].1);
        if i > 0 {
            assert!(BAR_RANGES_16[i].0 == BAR_RANGES_16[i - 1].1);
        }
        i += 1;
    }
};

/// Runtime copy of [`BAR_RANGES_16`]. A `static` (unlike a `const`) can be
/// placed by `sram-sections`; otherwise the compiler emits the table as a
/// `.rodata` constant pool in flash, which the audio ISR would read.
#[cfg_attr(feature = "sram-sections", link_section = ".data")]
static BAR_RANGES_RT: [(u8, u8); NUM_BARS] = BAR_RANGES_16;

/// Magnitudes at or below this are treated as silence.
pub const NOISE_FLOOR_MAG: u32 = 256;

/// `round(256 * log2(1 + i/8))` for the 3 mantissa bits after the leading one.
#[cfg_attr(feature = "sram-sections", link_section = ".data")]
static LOG2_FRAC_8: [u16; 8] = [0, 44, 82, 117, 150, 180, 208, 233];

/// Default bottom of the displayed range, Q8.8 log2 (`2^17` → 0).
///
/// Calibrated for 16-bit PCM: a full-scale `i16` sine produces a bin
/// magnitude of about `2^29` (windowed, `1/N`-scaled FFT), so the default
/// range maps roughly `-72 dBFS ..= 0 dBFS` onto `0..=255`.
pub const FLOOR_Q8: i32 = 17 << 8;
/// Default displayed span, Q8.8 log2 (12 bits ≈ 72 dB).
pub const SPAN_Q8: i32 = 12 << 8;

/// Approximate `log2(mag)` in Q8.8 (≈ 6.02 dB per integer step). `mag` must be > 0.
#[inline]
#[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
fn log2_q8(mag: u32) -> i32 {
    let octave = 31 - mag.leading_zeros();
    let frac = if octave >= 3 {
        (mag >> (octave - 3)) & 7
    } else {
        (mag << (3 - octave)) & 7
    };
    ((octave as i32) << 8) + LOG2_FRAC_8[frac as usize] as i32
}

/// Map a linear magnitude onto `0..=255` across
/// `[floor_q8, floor_q8 + span_q8]` (Q8.8 log2). `span_q8` must be > 0.
#[inline]
#[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
pub fn mag_to_db_u8_range(mag: u32, floor_q8: i32, span_q8: i32) -> u8 {
    if mag <= NOISE_FLOOR_MAG {
        return 0;
    }
    let v = log2_q8(mag) - floor_q8;
    if v <= 0 {
        0
    } else if v >= span_q8 {
        255
    } else {
        (v * 255 / span_q8) as u8
    }
}

/// Map a linear magnitude onto `0..=255` with the default
/// [`FLOOR_Q8`]/[`SPAN_Q8`] range (~`-72 ..= 0` dBFS for 16-bit PCM).
#[inline]
pub fn mag_to_db_u8(mag: u32) -> u8 {
    mag_to_db_u8_range(mag, FLOOR_Q8, SPAN_Q8)
}

/// Peak-hold each band and convert to bar heights over a custom dB range.
#[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
pub fn map_magnitudes_to_bars_range(
    mags: &[u32; N / 2],
    floor_q8: i32,
    span_q8: i32,
) -> SpectrumFrame {
    let mut frame = [0u8; NUM_BARS];
    for (bar, &(lo, hi)) in frame.iter_mut().zip(BAR_RANGES_RT.iter()) {
        let peak = mags[lo as usize..hi as usize]
            .iter()
            .copied()
            .max()
            .unwrap_or(0);
        *bar = mag_to_db_u8_range(peak, floor_q8, span_q8);
    }
    frame
}

/// Peak-hold each band and convert to bar heights (default dB range).
#[inline]
pub fn map_magnitudes_to_bars(mags: &[u32; N / 2]) -> SpectrumFrame {
    map_magnitudes_to_bars_range(mags, FLOOR_Q8, SPAN_Q8)
}
