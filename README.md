# ac791n-fft

Zero-allocation `no_std` 256-point fixed-point (Q1.31) FFT spectrum analyzer
for the JieLi AC791N (`pi32v2-unknown-none`), e.g. the M-VAVE FM-1.

The audio context feeds synth output into a `SynthAnalyzer`. Every 256 samples
it runs a Hann-windowed FFT and turns the result into 16 log-spaced bars
(`[u8; 16]`). Those frames go through a lock-free single-producer
single-consumer (SPSC) queue to the UI context, which draws them.

```
 audio context (ISR / CPU1)                         UI context (task / CPU0)
 ┌───────────────────────────────────────────┐      ┌────────────────────────┐
 │ synth block ─► SynthAnalyzer              │      │ rx.dequeue()           │
 │   accumulate 256 ─► Hann ─► FFT ─► |X[k]| │ SPSC │   ─► peak-merge + decay│
 │   ─► 16 log bands ─► dB ─► [u8; 16] ──────┼─────►│   ─► draw 16 bars      │
 └───────────────────────────────────────────┘ (3)  └────────────────────────┘
```

* **Integer-only at runtime.** The twiddle and window tables are computed by
  `const fn` at compile time, so no `f32`/`f64` code is emitted for `pi32v2`.
* **No heap.** About 3.1 KiB of state per analyzer and 2 KiB of tables.
* **Never blocks.** If the UI falls behind, new frames are dropped.

## Contents

- [Requirements](#requirements)
- [Adding the crate](#adding-the-crate)
- [Rust usage](#rust-usage)
- [Wiring into FM-1 firmware](#wiring-into-fm-1-firmware-c-sdk)
- [Cargo features](#cargo-features)
- [Calibration](#calibration)
- [Signal-chain details](#signal-chain-details)
- [Development](#development)

## Requirements

| What | Why |
| --- | --- |
| Rust ≥ 1.82 | `f64` arithmetic inside `const fn` |
| `pi32v2-rust` + `pi32v2-llvm` toolchain | provides the `pi32v2-unknown-none` target |
| `heapless` 0.8 | SPSC queue (pulled in automatically) |

`.cargo/config.toml` makes `pi32v2-unknown-none` the default build target. It
also passes `-C llvm-args=-inline-minsize-hint-threshold=50`, which is an
option of the `pi32v2-llvm` fork, not upstream LLVM.

## Adding the crate

```toml
[dependencies]
ac791n-fft = { path = "../ac791n-fft", features = ["sram-sections"] }
```

## Rust usage

```rust
use ac791n_fft::{split_spectrum_queue, SpectrumConsumer, SpectrumFrame,
                 SpectrumProducer, SynthAnalyzer, NUM_BARS};

// Boot, before the audio interrupt / CPU1 starts. Returns Some exactly once.
let (mut tx, mut rx) = split_spectrum_queue().expect("queue already split");
let mut analyzer = SynthAnalyzer::new(); // `const fn`: can live in a `static`

// Audio context: any block size, mono or interleaved stereo.
analyzer.push_synth_block(&mono_block, &mut tx);
analyzer.push_stereo_interleaved(&lr_block, &mut tx); // (L + R) >> 1

// UI context: decay 8 units per tick, merge new frames by peak.
let mut bars: SpectrumFrame = [0; NUM_BARS];
for b in bars.iter_mut() { *b = b.saturating_sub(8); }
while let Some(frame) = rx.dequeue() {
    for (b, &f) in bars.iter_mut().zip(frame.iter()) { *b = (*b).max(f); }
}
```

**Ownership rules:**
* `tx` and the `SynthAnalyzer` must only be used from the audio context.
* `rx` must only be used from the UI context.
* The queue holds 3 frames. At 44.1 kHz a frame arrives every 5.8 ms, so a UI
  running at 30 Hz or faster sees nearly every frame.

Lower-level building blocks are public too: `fft256::{load_pcm_windowed,
fft_in_place, compute_magnitudes}`, `spectrum_map::{mag_to_db_u8,
map_magnitudes_to_bars, BAR_RANGES_16}`.

## Wiring into FM-1 firmware (C SDK)

The FM-1 firmware is a C SDK (`fm1_open`). It renders audio in a single audio
interrupt, `fm1_audio_irq` in `app/board/audio.c`. Each block is 128
interleaved stereo frames of Q23 audio in `int32_t` (`FM1_BLOCK_WORDS = 256`)
at 44.1 kHz. The screen, `fm1_screen_*` at 240 × 240, may only be driven from
the control task. On this firmware the SPSC queue therefore connects
ISR → task, not CPU1 → CPU0. The queue works the same way either way.

### 1. Small FFI staticlib

Build a wrapper crate as a `staticlib` with the same `pi32v2` toolchain. This
exact code was compile-checked with `cargo build` and clippy
(`-D warnings`) on a bare-metal 32-bit RISC-V stand-in target.

`Cargo.toml`:

```toml
[package]
name = "fm1-spectrum"
version = "0.1.0"
edition = "2021"

[lib]
crate-type = ["staticlib"]

[dependencies]
ac791n-fft = { path = "../ac791n-fft", features = ["sram-sections"] }

[profile.release]
opt-level = "z"
lto = "fat"
codegen-units = 1
panic = "abort"
```

`src/lib.rs`:

```rust
#![no_std]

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

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}
```

Build it with:

```sh
cargo build --release --target pi32v2-unknown-none   # → target/.../libfm1_spectrum.a
```

### 2. C side

```c
/* spectrum.h */
#include <stddef.h>
#include <stdint.h>
int      spectrum_init(void);
void     spectrum_tap_q23(const int32_t *block, size_t words);  /* audio ISR only */
uint32_t spectrum_poll(uint8_t bars[16]);                      /* control task only */
```

**Boot.** Call `spectrum_init()` once, before the audio interrupt is enabled.

**Audio ISR.** In `app/board/audio.c`, call the tap right after the block is
finished:

```c
    fm1_output_mix(rendered);
    spectrum_tap_q23(rendered, FM1_BLOCK_WORDS);   /* <- add */
    uint32_t flags = fm1_audio_irq_save();
```

At that point `rendered` is already master-gained and clipped to 24 bits, so
`>> 8` maps it exactly onto `i16`.

**Control task.** Call this from wherever your app refreshes the screen. It
only redraws bars whose height changed:

```c
#include "fm1.h"
#include "spectrum.h"

#define BAR_W   (FM1_SCREEN_WIDTH / 16U)          /* 15 px */
#define BAR_H   100U
#define BAR_Y   (FM1_SCREEN_HEIGHT - BAR_H)

void spectrum_draw(void)
{
    static uint8_t bars[16];
    static uint8_t drawn[16];
    spectrum_poll(bars);
    for (unsigned i = 0; i < 16; ++i) {
        unsigned h = (unsigned)bars[i] * BAR_H / 255U;
        if (h == drawn[i]) continue;
        fm1_screen_fill(i * BAR_W, BAR_Y, BAR_W - 1, BAR_H - h, 0x0000);  /* background */
        fm1_screen_fill(i * BAR_W, BAR_Y + BAR_H - h, BAR_W - 1, h, 0x07E0); /* bar */
        drawn[i] = (uint8_t)h;
    }
}
```

`fm1_screen_fill` with a zero height is assumed to be a no-op. Guard it if
the SDK doesn't treat it that way.

### 3. Linker script: keep ISR code in RAM

`fm1.h` requires that audio code and *everything it calls* is safe during
Flash programming, which means it must run from RAM. With `sram-sections`:

| Section | Contents | FM-1 `sdk/config/linker.ld.in` |
| --- | --- | --- |
| `.data` | `TWIDDLES`, `HANN_WINDOW`, band and log tables | already in `.ram0_data` via `*(.data .data.*)` ✅ |
| `.volatile_ram_code` | the FFI entry `spectrum_tap_q23` | already in `.ram0_data` ✅ |
| `.ram_code` | crate functions that were not inlined | **not matched** ❌ |

Without a rule for `.ram_code`, the linker treats it as an orphan section and
will most likely put it in flash next to `.text`. Add one line next to the
existing rule:

```diff
         *(.volatile_ram_code .volatile_ram_code.*)
+        *(.ram_code .ram_code.*)
```

With `lto = "fat"`, the whole pipeline currently gets inlined into
`spectrum_tap_q23` (about 1.4 KiB of code on the RISC-V stand-in), so `.ram_code` ends up empty. The
rule is a safety net in case that ever changes.

**Check after linking** in `build/sdk.map`, or with `llvm-objdump -t sdk.elf`:
* `spectrum_tap_q23`, `TWIDDLES` and `HANN_WINDOW` must sit in the RAM range
  (`0x1c0xxxx`).
* The ISR must not call into flash, with one known exception: the
  `core::panicking` handlers, which only run if there is a bug.
* Watch for `memcpy`, `memset` and 64-bit helpers such as `__muldi3` coming
  from `libc.a`/`libcompiler_rt.a`. Whether `pi32v2` does `i64` multiply
  natively hasn't been checked; if it doesn't, those helpers must also live
  in RAM.

### 4. Build script and timing

**Linking.** In `sdk/Build.ps1`, add the archive to `$link` next to
`../../sdk/lib/libc.a` (inside the `--start-group/--end-group` pair). The Rust
archive carries its own `compiler_builtins`. If `pi32v2-ld` reports duplicate
symbols against `libcompiler_rt.a`, that's the cause.

**Timing.** The FFT runs on every second block, since 256 mono samples equal
2 × 128 frames. The ISR drops its output if it runs past 7/8 of a block
(about 2.5 ms). Compare `fm1_audio_stats_read()` (`peak_ticks`, `overruns`)
before and after adding the tap.

## Cargo features

| Feature | Effect |
| --- | --- |
| `sram-sections` | Hot functions → `#[link_section = ".ram_code"]`; `TWIDDLES`, `HANN_WINDOW` and the band/log tables → `.data`. Small lookup tables are real `static`s so they can't fall back into `.rodata` constant pools. |
| `portable-atomic` | Use when the `pi32v2` target spec lacks native atomic compare-and-swap. heapless 0.8 then hides `spsc`, and `AtomicBool::swap` is missing. Also enable a backend, e.g. `portable-atomic/critical-section` with a `critical-section` implementation that works across cores. **Do not** use `unsafe-assume-single-core` on this dual-core part. |

**Cache coherence.** The queue relies on acquire/release ordering between
producer and consumer. If the two contexts run on different cores with
non-coherent data caches, put the queue in uncached RAM or flush around it.

## Calibration

The default range (`FLOOR_Q8 = 17 << 8`, `SPAN_Q8 = 12 << 8`) maps about
**−72 … 0 dBFS of 16-bit audio** onto `0..=255`. A full-scale `i16` sine gives
a bin magnitude of about 2²⁹ and reads just under 255. Each Q8.8 unit
(`1 << 8`) is about 6.02 dB.

```rust
// e.g. show −60 … −6 dBFS: floor at log2 = 19, 9 bits of span (top at 28)
let analyzer = SynthAnalyzer::with_db_range(19 << 8, 9 << 8); // also `const`
```

`mag_to_db_u8_range` / `map_magnitudes_to_bars_range` take the same two
parameters for manual use.

## Signal-chain details

* **Input:** `i16 << 16` → Q1.31, multiplied by a periodic Hann window
  (`w[0] = 0`, `w[128] = i32::MAX`, exactly symmetric).
* **FFT:** in-place radix-2 decimation in time. Bit reversal uses
  `reverse_bits() >> 24`. Each of the 8 stages scales by ½, so the output is
  `DFT / 256` and can't overflow for inputs with magnitude ≤ 1.0. Accuracy is
  within 16 LSB of an `f64` DFT (tested).
* **Tables:** `sin_const`/`cos_const` reduce the angle to [−π, π], fold it to
  [−π/2, π/2], then run a 9-term Taylor series (error < 1e-12).
* **Magnitude:** alpha-max + beta-min, `max + (3·min >> 3)`, which errs high by
  at most about 6.8%. Bins 0..128 are computed and the DC bin is skipped.
* **Bands (`BAR_RANGES_16`):** half-open bin ranges `1,2,3,4,5,7,9,12,15,19,
  24,31,40,52,68,92,128` with peak-hold per band. At 44.1 kHz one bin is
  172 Hz, so bar 0 is about 172 Hz and bar 8 (bins 15–18) is about 2.6–3.3 kHz.
* **dB:** `log2` in Q8.8, taken from the leading-one position plus 3 mantissa
  bits looked up in `[0, 44, 82, 117, 150, 180, 208, 233]`. Magnitudes ≤ 256
  map to 0.

## Development

`build.target` points at `pi32v2-unknown-none`, so host commands must name the
host target explicitly:

```sh
HOST=$(rustc -vV | awk '/host:/ {print $2}')
cargo test   --target $HOST                         # 14 unit tests + doctest
cargo test   --target $HOST --features sram-sections
cargo clippy --target $HOST --all-targets -- -D warnings
cargo fmt --check
cargo build --release                               # needs the pi32v2 toolchain
```

A useful `no_std` smoke test without the `pi32v2` toolchain:
`cargo build --release --target riscv32imac-unknown-none-elf`.
