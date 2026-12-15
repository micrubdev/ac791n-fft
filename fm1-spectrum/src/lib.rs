//! C FFI wrapper exposing [`ac791n_fft`] to the FM-1 (`fm1_open`) C firmware.
//!
//! Built as a `staticlib`; see `include/spectrum.h` and the repository README
//! ("Wiring into FM-1 firmware") for the C side and linker requirements.
//!
//! `no_std` (with its own panic handler) on bare-metal targets; on hosted
//! targets it links `std` so it can be unit-tested and linted on the host.
#![cfg_attr(target_os = "none", no_std)]

use ac791n_fft::{
    split_spectrum_queue, SpectrumConsumer, SpectrumProducer, SynthAnalyzer, NUM_BARS,
};
use core::cell::UnsafeCell;

/// Interior-mutable static. Each instance must only ever be touched from one
/// execution context (audio ISR *or* control task), which the C side guarantees.
struct Ctx<T>(UnsafeCell<T>);
unsafe impl<T> Sync for Ctx<T> {}

// Audio-ISR-owned state. PCM is static so the ISR never calls memset.
static ANALYZER: Ctx<SynthAnalyzer> = Ctx(UnsafeCell::new(SynthAnalyzer::new()));
static TX: Ctx<Option<SpectrumProducer>> = Ctx(UnsafeCell::new(None));
static PCM: Ctx<[i16; 64]> = Ctx(UnsafeCell::new([0; 64]));
// Control-task-owned state.
static RX: Ctx<Option<SpectrumConsumer>> = Ctx(UnsafeCell::new(None));

/// Boot, before the audio interrupt is enabled. Returns 0 on success.
#[no_mangle]
pub extern "C" fn spectrum_init() -> i32 {
    match split_spectrum_queue() {
        Some((tx, rx)) => {
            // SAFETY: audio ISR not running yet; nothing else holds these.
            unsafe {
                *TX.0.get() = Some(tx);
                *RX.0.get() = Some(rx);
            }
            0
        }
        None => -1,
    }
}

/// Audio ISR: `block` holds `words` interleaved stereo Q23 samples
/// (FM1_BLOCK_WORDS after fm1_output_mix).
///
/// # Safety
/// `block` must be valid for `words` reads; audio ISR context only.
#[no_mangle]
#[link_section = ".volatile_ram_code"]
pub unsafe extern "C" fn spectrum_tap_q23(block: *const i32, words: usize) {
    // SAFETY: caller contract; TX/ANALYZER/PCM are only touched from this ISR.
    let (block, tx, an, pcm) = unsafe {
        (
            core::slice::from_raw_parts(block, words),
            &mut *TX.0.get(),
            &mut *ANALYZER.0.get(),
            &mut *PCM.0.get(),
        )
    };
    let Some(tx) = tx.as_mut() else { return };
    for chunk in block.chunks(pcm.len()) {
        // Chunk length is even, so L/R pairs never straddle two chunks.
        for (d, &s) in pcm.iter_mut().zip(chunk) {
            *d = (s >> 8).clamp(i16::MIN as i32, i16::MAX as i32) as i16; // Q23 -> i16
        }
        an.push_stereo_interleaved(&pcm[..chunk.len()], tx);
    }
}

/// Control task: decay `bars` (NUM_BARS bytes) and merge any new frames.
/// Returns the number of frames consumed.
///
/// # Safety
/// `bars` must point to NUM_BARS writable bytes; control task only.
#[no_mangle]
pub unsafe extern "C" fn spectrum_poll(bars: *mut u8) -> u32 {
    // SAFETY: caller contract; RX is only touched from the control task.
    let (bars, rx) = unsafe {
        (
            core::slice::from_raw_parts_mut(bars, NUM_BARS),
            &mut *RX.0.get(),
        )
    };
    for b in bars.iter_mut() {
        *b = b.saturating_sub(8);
    }
    let Some(rx) = rx.as_mut() else { return 0 };
    let mut n = 0;
    while let Some(frame) = rx.dequeue() {
        for (b, &f) in bars.iter_mut().zip(frame.iter()) {
            *b = (*b).max(f);
        }
        n += 1;
    }
    n
}

#[cfg(target_os = "none")]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One FM-1 block: 128 interleaved stereo Q23 frames.
    const BLOCK_WORDS: usize = 256;

    // Single test: the FFI state is process-global and split only once.
    #[test]
    fn init_tap_poll_end_to_end() {
        let mut bars = [0u8; NUM_BARS];
        // SAFETY: valid NUM_BARS buffer; nothing initialized yet.
        assert_eq!(unsafe { spectrum_poll(bars.as_mut_ptr()) }, 0);

        assert_eq!(spectrum_init(), 0);
        assert_eq!(spectrum_init(), -1, "queue can only be split once");

        // Half-scale Q23 sine at FFT bin 16 (period 16 samples), both channels.
        let amp = f64::from(1 << 22);
        let block: Vec<i32> = (0..BLOCK_WORDS / 2)
            .flat_map(|n| {
                let s = (amp * (core::f64::consts::TAU * n as f64 / 16.0).sin()) as i32;
                [s, s]
            })
            .collect();

        // One block = 128 mono samples: no frame yet.
        // SAFETY: `block` is valid for BLOCK_WORDS reads; `bars` for NUM_BARS writes.
        unsafe { spectrum_tap_q23(block.as_ptr(), block.len()) };
        assert_eq!(unsafe { spectrum_poll(bars.as_mut_ptr()) }, 0);

        // Second block completes a 256-sample frame.
        unsafe { spectrum_tap_q23(block.as_ptr(), block.len()) };
        assert_eq!(unsafe { spectrum_poll(bars.as_mut_ptr()) }, 1);
        let peak = bars[8];
        assert!(peak > 200, "{bars:?}");
        for (i, &b) in bars.iter().enumerate() {
            assert!(i == 8 || b + 128 <= peak, "bar {i}: {bars:?}");
        }

        // No new frame: bars decay by 8 per poll.
        assert_eq!(unsafe { spectrum_poll(bars.as_mut_ptr()) }, 0);
        assert_eq!(bars[8], peak - 8);

        // Out-of-range Q23 input saturates instead of wrapping: a period-4
        // square wave (bin 64 → bar 13) of i32::MAX/MIN would become ~-1/0
        // (silence) if `>> 8` were truncated to i16 without clamping.
        let hot = [
            i32::MAX,
            i32::MAX,
            i32::MAX,
            i32::MAX,
            i32::MIN,
            i32::MIN,
            i32::MIN,
            i32::MIN,
        ]
        .repeat(BLOCK_WORDS / 4); // 2 blocks = 256 stereo frames = 1 FFT frame
        unsafe { spectrum_tap_q23(hot.as_ptr(), hot.len()) };
        assert_eq!(unsafe { spectrum_poll(bars.as_mut_ptr()) }, 1);
        assert!(bars[13] > 240, "{bars:?}");
    }
}
