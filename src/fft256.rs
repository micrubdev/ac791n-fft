//! Compile-time tables and a 256-point Q1.31 radix-2 decimation-in-time FFT.
//!
//! All floating-point math lives in `const fn` table generators and is fully
//! evaluated by rustc at compile time: the runtime paths only use integer
//! (`i32` / `i64` / `u32`) arithmetic, so no `f32`/`f64` code is emitted for
//! `pi32v2`.

/// FFT length.
pub const N: usize = 256;
/// `log2(N)`: number of radix-2 butterfly stages.
const LOG2_N: u32 = 8;

const _: () = assert!(1 << LOG2_N == N);

/// Complex sample in Q1.31.
#[repr(C)]
#[derive(Copy, Clone, Default, Debug, PartialEq, Eq)]
pub struct Cplx32 {
    pub re: i32,
    pub im: i32,
}

impl Cplx32 {
    /// Zero, usable in `const` contexts (`Default::default` is not `const`).
    pub const ZERO: Self = Self { re: 0, im: 0 };
}

// ---------------------------------------------------------------------------
// Compile-time generators (never called at runtime)
//
// All are `#[inline]` so rustc only codegens them where called at runtime,
// which is nowhere: no f64 instructions/libcalls reach the pi32v2 backend.
// ---------------------------------------------------------------------------

const PI: f64 = core::f64::consts::PI;
const TAU: f64 = 2.0 * PI;
/// 2^31 as `f64`.
const Q31_ONE: f64 = 2_147_483_648.0;

/// Reduce `x` into `[-PI, PI]`.
#[inline]
const fn wrap_pi(mut x: f64) -> f64 {
    while x > PI {
        x -= TAU;
    }
    while x < -PI {
        x += TAU;
    }
    x
}

/// Fold `x` in `[-PI, PI]` onto `[-PI/2, PI/2]`, returning the folded angle
/// and whether cosine changes sign (`cos(PI - x) = -cos(x)`; sine is unchanged).
#[inline]
const fn fold_half_pi(x: f64) -> (f64, bool) {
    if x > PI / 2.0 {
        (PI - x, true)
    } else if x < -PI / 2.0 {
        (-PI - x, true)
    } else {
        (x, false)
    }
}

/// `sin(x)` via `[-PI, PI]` range reduction (plus a quadrant fold to
/// `[-PI/2, PI/2]`) and a 9-term Taylor series `x - x^3/3! + ... + x^17/17!`.
/// Truncation error < 1e-12, well under 1 LSB of Q1.31.
#[inline]
pub const fn sin_const(x: f64) -> f64 {
    let (x, _) = fold_half_pi(wrap_pi(x));
    let x2 = x * x;
    let mut term = x;
    let mut sum = x;
    let mut k = 1;
    while k < 9 {
        let n = (2 * k) as f64;
        term = -term * x2 / (n * (n + 1.0));
        sum += term;
        k += 1;
    }
    sum
}

/// `cos(x)` via `[-PI, PI]` range reduction (plus a quadrant fold to
/// `[-PI/2, PI/2]`) and a 9-term Taylor series `1 - x^2/2! + ... + x^16/16!`.
#[inline]
pub const fn cos_const(x: f64) -> f64 {
    let (x, negate) = fold_half_pi(wrap_pi(x));
    let x2 = x * x;
    let mut term = 1.0;
    let mut sum = 1.0;
    let mut k = 1;
    while k < 9 {
        let n = (2 * k) as f64;
        term = -term * x2 / ((n - 1.0) * n);
        sum += term;
        k += 1;
    }
    if negate {
        -sum
    } else {
        sum
    }
}

/// Round-to-nearest `f64` in `[-1, 1]` to saturated Q1.31.
#[inline]
const fn to_q31(v: f64) -> i32 {
    let scaled = v * Q31_ONE;
    let rounded = if scaled >= 0.0 {
        scaled + 0.5
    } else {
        scaled - 0.5
    };
    // `as` saturates, so +1.0 becomes i32::MAX.
    rounded as i32
}

#[inline]
const fn gen_twiddles() -> [Cplx32; N / 2] {
    let mut t = [Cplx32::ZERO; N / 2];
    let mut k = 0;
    while k < N / 2 {
        let a = TAU * k as f64 / N as f64;
        // W_N^k = exp(-j*2*pi*k/N)
        t[k] = Cplx32 {
            re: to_q31(cos_const(a)),
            im: to_q31(-sin_const(a)),
        };
        k += 1;
    }
    t
}

/// Periodic Hann window `0.5 - 0.5*cos(2*pi*n/N)`, built from the first half
/// and mirrored so `w[N/2 - k] == w[N/2 + k]` holds bit-exactly.
#[inline]
const fn gen_hann() -> [i32; N] {
    let mut w = [0i32; N];
    let mut n = 0;
    while n <= N / 2 {
        let v = to_q31(0.5 - 0.5 * cos_const(TAU * n as f64 / N as f64));
        w[n] = v;
        if n > 0 && n < N / 2 {
            w[N - n] = v;
        }
        n += 1;
    }
    w
}

/// Twiddle factors `W_N^k = exp(-j*2*pi*k/N)`, `k = 0..N/2`, in Q1.31.
#[cfg_attr(feature = "sram-sections", link_section = ".data")]
pub static TWIDDLES: [Cplx32; N / 2] = gen_twiddles();

/// Periodic Hann window in Q1.31 (`w[0] == 0`, `w[N/2] == i32::MAX`).
#[cfg_attr(feature = "sram-sections", link_section = ".data")]
pub static HANN_WINDOW: [i32; N] = gen_hann();

// ---------------------------------------------------------------------------
// Runtime (integer-only)
// ---------------------------------------------------------------------------

/// Q1.31 multiply: `(a * b) >> 31` through a 64-bit register pair.
#[inline]
#[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
pub fn mul_q31(a: i32, b: i32) -> i32 {
    ((a as i64 * b as i64) >> 31) as i32
}

/// Convert `i16` PCM to Q1.31 (`<< 16`) and apply the Hann window.
/// Imaginary parts are cleared.
#[inline]
#[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
pub fn load_pcm_windowed(pcm: &[i16; N], buf: &mut [Cplx32; N]) {
    for ((out, &s), &w) in buf.iter_mut().zip(pcm.iter()).zip(HANN_WINDOW.iter()) {
        *out = Cplx32 {
            re: mul_q31((s as i32) << 16, w),
            im: 0,
        };
    }
}

/// In-place 256-point radix-2 DIT FFT in Q1.31.
///
/// Each of the 8 stages halves its outputs (`>> 1`), so the result is
/// `DFT(x) / N`. Since `|(a ± W·b) / 2| <= max(|a|, |b|)`, any input whose
/// complex magnitude is `<= 1.0` can never overflow.
#[inline]
#[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
pub fn fft_in_place(buf: &mut [Cplx32; N]) {
    // Bit-reversal permutation.
    for i in 0..N {
        let j = ((i as u32).reverse_bits() >> (32 - LOG2_N)) as usize;
        if j > i {
            buf.swap(i, j);
        }
    }

    // Butterflies.
    // Explicit shifts (not `N / (2 * half)`): avoids LLVM lowering the
    // division through a count-trailing-zeros lookup table in `.rodata`.
    for stage in 0..LOG2_N {
        let half = 1usize << stage;
        let tw_step = N >> (stage + 1);
        let mut start = 0;
        while start < N {
            for k in 0..half {
                let w = TWIDDLES[k * tw_step];
                let a = buf[start + k];
                let b = buf[start + k + half];

                // t = W * b, kept at full 64-bit precision until the final shift.
                let t_re = (b.re as i64 * w.re as i64 - b.im as i64 * w.im as i64) >> 31;
                let t_im = (b.re as i64 * w.im as i64 + b.im as i64 * w.re as i64) >> 31;

                buf[start + k] = Cplx32 {
                    re: ((a.re as i64 + t_re) >> 1) as i32,
                    im: ((a.im as i64 + t_im) >> 1) as i32,
                };
                buf[start + k + half] = Cplx32 {
                    re: ((a.re as i64 - t_re) >> 1) as i32,
                    im: ((a.im as i64 - t_im) >> 1) as i32,
                };
            }
            start += 2 * half;
        }
    }
}

/// Alpha-max + beta-min magnitude, `max + 3/8 * min`, for bins `0..N/2`.
/// Peak error is about +6.8% / -0% relative to the true magnitude.
#[inline]
#[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
pub fn compute_magnitudes(buf: &[Cplx32; N], mags: &mut [u32; N / 2]) {
    for (m, c) in mags.iter_mut().zip(buf.iter()) {
        let re = c.re.unsigned_abs();
        let im = c.im.unsigned_abs();
        let (hi, lo) = if re >= im { (re, im) } else { (im, re) };
        // `3 * lo` can exceed u32 when lo > 2^30; widen. The sum is
        // <= 2^31 * 11/8 < 2^32, so the narrowing is lossless.
        *m = hi + ((3 * lo as u64) >> 3) as u32;
    }
}
