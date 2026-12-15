//! C FFI wrapper exposing [`ac791n_fft`] to the FM-1 (`fm1_open`) C firmware.
//!
//! Built as a `staticlib`; see `include/spectrum.h` and the repository README
//! ("Wiring into FM-1 firmware") for the C side and linker requirements.
//!
//! `no_std` (with its own panic handler) on bare-metal targets; on hosted
//! targets it links `std` so it can be unit-tested and linted on the host.
#![cfg_attr(target_os = "none", no_std)]

use ac791n_fft::{SynthAnalyzer, N, NUM_BARS};
use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

/// Interior-mutable static. Each instance must only ever be touched from one
/// execution context (audio ISR *or* control task), which the C side guarantees.
struct Ctx<T>(UnsafeCell<T>);
unsafe impl<T> Sync for Ctx<T> {}

/// Audio-ISR-owned capture state: the slot being filled and the fill index.
struct Capture {
    slot: usize,
    fill: usize,
}

// Two 256-sample mono windows. FULL[i] hands window i over:
//   false: the ISR owns it and may write it;
//   true:  it is complete and the control task owns it until it clears FULL[i].
// Load/store only (no compare-and-swap), Release on hand-over, Acquire on take.
static WINDOWS: Ctx<[[i16; N]; 2]> = Ctx(UnsafeCell::new([[0; N]; 2]));
static FULL: [AtomicBool; 2] = [AtomicBool::new(false), AtomicBool::new(false)];
static CAPTURE: Ctx<Capture> = Ctx(UnsafeCell::new(Capture { slot: 0, fill: 0 }));
static ENABLED: AtomicBool = AtomicBool::new(false);
// Control-task-owned state: the FFT runs here, outside the audio interrupt.
static ANALYZER: Ctx<SynthAnalyzer> = Ctx(UnsafeCell::new(SynthAnalyzer::new()));

/// Boot, before the audio interrupt is enabled. Returns 0 on success,
/// -1 if already initialized.
#[no_mangle]
pub extern "C" fn spectrum_init() -> i32 {
    // Boot is single-context, so load-then-store cannot race.
    if ENABLED.load(Ordering::Relaxed) {
        return -1;
    }
    ENABLED.store(true, Ordering::Release);
    0
}

/// Audio ISR: `block` holds `words` interleaved stereo Q23 samples
/// (FM1_BLOCK_WORDS after fm1_output_mix).
///
/// Only downmixes and copies (no FFT, ~a few cycles per frame), so it cannot
/// eat into the next block's budget. Written as a leaf without panic paths:
/// fm1_open's Test-Firmware rejects the image if it calls anything, because
/// a callee could live in Flash and the audio IRQ runs during Flash writes.
/// While both windows wait for the control task, new samples are dropped.
///
/// # Safety
/// `block` must be valid for `words` reads; audio ISR context only.
#[no_mangle]
#[link_section = ".volatile_ram_code"]
pub unsafe extern "C" fn spectrum_tap_q23(block: *const i32, words: usize) {
    if !ENABLED.load(Ordering::Acquire) {
        return;
    }
    // SAFETY: CAPTURE is only touched from this ISR. A window is only
    // written while its FULL flag is false, i.e. while the ISR owns it.
    let cap = unsafe { &mut *CAPTURE.0.get() };
    let windows = WINDOWS.0.get();
    let mut i = 0;
    while i + 1 < words {
        let slot = cap.slot & 1;
        if FULL[slot].load(Ordering::Acquire) {
            return; // control task is behind: drop the rest of this block
        }
        // SAFETY: i + 1 < words; caller contract.
        let (l, r) = unsafe { (*block.add(i), *block.add(i + 1)) };
        // (L + R) / 2, Q23 -> i16 (>> 9 each, so the sum cannot overflow),
        // saturated. max/min instead of clamp: no assertion path.
        let mono = ((l >> 9) + (r >> 9))
            .max(i16::MIN as i32)
            .min(i16::MAX as i32);
        // SAFETY: slot < 2 and fill & (N - 1) < N; the ISR owns this window.
        unsafe { (*windows)[slot][cap.fill & (N - 1)] = mono as i16 };
        cap.fill += 1;
        if cap.fill >= N {
            cap.fill = 0;
            cap.slot = slot ^ 1;
            FULL[slot].store(true, Ordering::Release); // hand over to spectrum_poll
        }
        i += 2;
    }
}

/// Control task: decay `bars` (NUM_BARS bytes), then run the FFT on every
/// window the ISR has completed and merge it in by peak. Returns the number
/// of windows analyzed (0..=2).
///
/// # Safety
/// `bars` must point to NUM_BARS writable bytes; control task only.
#[no_mangle]
pub unsafe extern "C" fn spectrum_poll(bars: *mut u8) -> u32 {
    // SAFETY: caller contract; ANALYZER is only touched from the control task.
    let (bars, an) = unsafe {
        (
            core::slice::from_raw_parts_mut(bars, NUM_BARS),
            &mut *ANALYZER.0.get(),
        )
    };
    for b in bars.iter_mut() {
        *b = b.saturating_sub(8);
    }
    let mut n = 0;
    for (slot, full) in FULL.iter().enumerate() {
        if !full.load(Ordering::Acquire) {
            continue;
        }
        // SAFETY: FULL[slot] is set, so the ISR no longer writes this window.
        let window = unsafe { &(*WINDOWS.0.get())[slot] };
        let frame = an.analyze(window);
        full.store(false, Ordering::Release); // hand back to the ISR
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

        // Taps before init are ignored.
        let silence = vec![0i32; BLOCK_WORDS * 4];
        unsafe { spectrum_tap_q23(silence.as_ptr(), silence.len()) };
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

        // Back-pressure: with both windows full the ISR drops samples instead
        // of overwriting a window the control task may be reading; one poll
        // analyzes both, after which capture resumes.
        unsafe { spectrum_tap_q23(silence.as_ptr(), silence.len()) }; // 4 blocks = 2 windows
        unsafe { spectrum_tap_q23(hot.as_ptr(), hot.len()) }; // dropped
        bars = [0; NUM_BARS];
        assert_eq!(unsafe { spectrum_poll(bars.as_mut_ptr()) }, 2);
        assert_eq!(bars, [0; NUM_BARS], "dropped window leaked into the bars");
        unsafe { spectrum_tap_q23(hot.as_ptr(), hot.len()) };
        assert_eq!(unsafe { spectrum_poll(bars.as_mut_ptr()) }, 1);
        assert!(bars[13] > 240, "{bars:?}");
    }
}
