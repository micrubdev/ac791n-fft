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

If the audio context can't afford the FFT (for example a tight audio
interrupt), capture 256 mono samples there and call
`SynthAnalyzer::analyze(&window)` from the UI context instead; it returns the
`SpectrumFrame` directly. `fm1-spectrum` does exactly this.

Lower-level building blocks are public too: `fft256::{load_pcm_windowed,
fft_in_place, compute_magnitudes}`, `spectrum_map::{mag_to_db_u8,
map_magnitudes_to_bars, BAR_RANGES_16}`.

## Wiring into FM-1 firmware (C SDK)

The FM-1 firmware is a C SDK (`fm1_open`). It renders audio in a single audio
interrupt, `fm1_audio_irq` in `app/board/audio.c`. Each block is 128
interleaved stereo frames of Q23 audio in `int32_t` (`FM1_BLOCK_WORDS = 256`)
at 44.1 kHz. The screen, `fm1_screen_*` at 240 × 240, may only be driven from
the control task. The interrupt has no time budget for an FFT, so on this
firmware the work is split differently from the generic CPU1 → CPU0 design:
the ISR only captures samples, and the FFT runs in the control task (see
[`SynthAnalyzer::analyze`](src/analyzer.rs)). The SPSC queue isn't used.

### 1. FFI wrapper crate (`fm1-spectrum/`)

The workspace member [`fm1-spectrum`](fm1-spectrum/) wraps the analyzer in a
`staticlib` with three C functions. Their prototypes are in
[`fm1-spectrum/include/spectrum.h`](fm1-spectrum/include/spectrum.h):

| Function | Context | What it does |
| --- | --- | --- |
| `spectrum_init()` | boot, before the audio IRQ is enabled | enables capture; 0 = OK, -1 = already done |
| `spectrum_tap_q23(block, words)` | audio ISR | downmixes Q23 stereo to saturated `i16` into one of two 256-sample windows; no FFT; placed in `.volatile_ram_code` |
| `spectrum_poll(bars)` | control task | decays 16 bars by 8, runs the FFT on each completed window and merges it by peak; returns windows analyzed (0–2) |

The two windows are handed over with one atomic flag each (load/store only,
Release/Acquire, so no compare-and-swap is needed). The ISR writes a window
only while its flag is clear; `spectrum_poll` reads it only while the flag is
set. If both windows are waiting, the ISR drops samples instead of blocking.

`spectrum_tap_q23` is written as a leaf without panic paths: a few dozen
instructions and no calls (47 instructions on the RISC-V stand-in). The FFT,
its tables and the 3 KiB analyzer state stay out of the interrupt, so the
crate does **not** enable `sram-sections`: that code runs in the control task,
from Flash like the rest of the UI.

It builds with the workspace's release profile
(`opt-level = "z"`, fat LTO, `panic = "abort"`). On `target_os = "none"` it is
`no_std` and brings its own panic handler. On a hosted target it links `std`,
so its end-to-end test runs on the host.

```sh
cargo build --release -p fm1-spectrum   # → target/pi32v2-unknown-none/release/libfm1_spectrum.a
```

If your `pi32v2` target spec doesn't set `target_os = "none"`, change the two
`cfg(target_os = "none")` attributes in `fm1-spectrum/src/lib.rs` to match.

### 2. Enable it in the firmware build

`fm1_open` has an opt-in hook, in `app/board/audio.c` and `sdk/Build.ps1`.
Build the Rust library, then point the firmware build at this checkout:

```sh
cargo build --release -p fm1-spectrum                 # in this repo

# Windows (cmd), from fm1_open:
set FM1_SPECTRUM_DIR=C:\path\to\ac791n-fft
build.bat

# Linux (PowerShell 7 + JieLi toolchain via Wine), from fm1_open:
FM1_SPECTRUM_DIR=/path/to/ac791n-fft FM1_PI32_TOOLCHAIN=~/JL/pi32 \
    pwsh -NoProfile -File sdk/Build.ps1               # or: -Spectrum <dir>
```

When `FM1_SPECTRUM_DIR` is unset, the firmware build is unchanged. When it is
set, `Build.ps1` does the following:

* stops with an error if `target/pi32v2-unknown-none/release/libfm1_spectrum.a`
  or `fm1-spectrum/include/spectrum.h` is missing;
* compiles with `-DFM1_SPECTRUM` and adds the header directory to the include
  path;
* links the archive inside the `--start-group` pair, before `libc.a`;
* adds `spectrum_tap_q23` to the `$extra` list, so `Test-Firmware` fails the
  build if it isn't in SRAM;
* has `Test-Firmware` disassemble `spectrum_tap_q23` and fail the build if it
  contains any `call`, an indirect `goto rN`, or a `goto` that leaves the
  function (see [section 4](#4-why-the-ram-placement-matters));
* folds the archive's SHA-256 into the firmware build identity.

`audio.c` then calls the two functions under `#ifdef FM1_SPECTRUM`:

* **Boot:** `spectrum_init()` in `fm1_audio_start()`, just before the audio IRQ
  is attached.
* **Audio ISR:** `spectrum_tap_q23(rendered, FM1_BLOCK_WORDS)` in
  `fm1_audio_irq()`, *after* the DMA commit. It only copies 128 frames, so it
  can't delay this block or push the IRQ into the next one. `rendered` is
  already master-gained and clipped to 24 bits; `(L >> 9) + (R >> 9)` maps the
  stereo pair onto `i16`.

### 3. The SPECTRUM page (`app/screen.c`)

With `FM1_SPECTRUM` defined, the firmware adds a full-screen **SPECTRUM** page:

* **Open it** from the last entry of the ACTIONS menu (SEQ+EDIT, or hold SEQ),
  then press SAVE.
* **While it's open:** encoder 1 selects the track and the keys play it, so
  you can watch what you play. The other encoders do nothing on this page,
  since it shows no controls. HOME returns to the overview.
* **Layout:** 16 bars of 12 × 152 px with 0.2K / 3K / 16K+ axis labels. A bar
  turns amber at ≥ 240 of 255, which is near full scale.

How it fits the screen code:

* It uses the screen's existing banded compositor. `draw()` calls
  `spectrum_poll()` once per ~33 ms animation frame and captures one snapshot.
  `spectrum_draw()` keeps each bar's last height in `tile_cache` and marks
  only the rows between the old and new bar top as dirty (the whole bar when
  it changes colour), so usually only one or two LCD bands per bar are sent.
* A `_Static_assert` requires `SPECTRUM_BARS == 16`, which the layout,
  labels and `tile_cache` assume.
* With `FM1_SPECTRUM` undefined (the default), none of this is compiled, and
  the device and browser-simulator builds are unchanged.

It was checked end to end by compiling the browser-simulator sources natively
(`FM1_HOST_TEST`) together with the host build of `fm1-spectrum`. A headless
run fed the real engine output through `spectrum_tap_q23`, navigated
HOME → ACTIONS → SPECTRUM, played chords on tracks 1 and 2, and captured the
framebuffer. HOME was pixel-identical before and after visiting the page.

### 4. Why the RAM placement matters

`fm1.h` requires that audio code and *everything it calls* is safe during
Flash programming, because `fm1_audio_irq` keeps running while Flash is
written. Anything the ISR touches must therefore be in SRAM:

| What the ISR touches | Where |
| --- | --- |
| `spectrum_tap_q23` (code) | `.volatile_ram_code` → `.ram0_data` ✅ |
| the two windows, flags and fill state | `.bss` / `.data` (RAM) ✅ |
| the FFT, tables, analyzer state | **not touched by the ISR** (control task only) |

Placement alone isn't enough: a Flash-resident callee, such as a compiler
helper, `memcpy` or a panic path, would break the guarantee while the entry
point still passes the SRAM check. So `Test-Firmware` also proves the tap is a
leaf by disassembling it. A direct call from SRAM into Flash doesn't even link
on this toolchain (it's out of direct-call range); the disassembly check
catches the rest, such as calls through a function pointer.

This was verified with the JieLi toolchain using C stand-in archives: a leaf
tap passes all firmware checks, and a tap that calls through a function
pointer fails with `spectrum_tap_q23 must not call other code`.

### 5. Building the real archive

Verified with the prebuilt
[`pi32v2-rust` 1.100.0-1](https://github.com/jvitkauskas/pi32v2-rust/releases/tag/pi32v2-1.100.0-1)
release (rustc 1.100.0-nightly, pi32v2-llvm 23.1.6). It has no `cargo`; use any
recent one with `RUSTC` pointing at the release. A static library needs no
linker, so the separate `pi32v2-llvm` toolchain isn't required for this step.
The Linux build needs glibc 2.39 or newer; on an older host, run it in a
container:

```sh
TC=/path/to/pi32v2-rust-1.100.0-1-linux-x64
docker run --rm -v "$TC:/pi32v2:ro" -v "$(rustup which cargo):/usr/local/bin/cargo:ro" \
    -v "$PWD:/src" -w /src -e RUSTC=/pi32v2/bin/rustc ubuntu:24.04 bash -c \
    'apt-get update -qq && apt-get install -y -qq gcc >/dev/null &&
     cargo build --release -p fm1-spectrum --target pi32v2-unknown-none'
```

(`rustup which cargo` gives the real binary, not the rustup proxy; build scripts need the
container's `gcc`.)

Results with the FM-1 firmware (`fm1_open`, JieLi toolchain 2.5.3):

* `Test-Firmware` passes, including the leaf check. `spectrum_tap_q23` is 39
  instructions (114 bytes) in SRAM with no calls, and reads only `ENABLED`,
  the window flags and `WINDOWS`, all in SRAM. `spectrum_poll` (848 bytes) and
  the tables are in Flash, `ANALYZER` (3 KiB) in SRAM.
* The app image grows by 6720 bytes (451776 → 458496).
* **`compiler_builtins`.** Every Rust staticlib bundles it, and the prebuilt
  one embeds LLVM 23 bitcode that JieLi's LLVM 4 linker plugin can't read
  (`Producer: 'LLVM23.1.6' Reader: 'LLVM 4.0.1'`). Placed before `libc.a`, it
  would also replace JieLi's helpers for the whole firmware. So `Build.ps1`
  extracts the archive and links only the crate's own objects; JieLi's
  `compiler-rt` serves any helper the crate needs. The crate currently needs
  none: its object has no undefined symbols.

### 6. Still to check on hardware

* **Timing.** The ISR cost should be a small copy; compare
  `fm1_audio_stats_read()` (`peak_ticks`, `overruns`) with and without
  `FM1_SPECTRUM_DIR`. Each FFT now costs control-task time in
  `spectrum_poll` (at most two per ~33 ms frame).
* **RAM.** About 3.1 KiB of analyzer state plus 1 KiB of capture windows. The
  tables and FFT code live in Flash. The build checks that at least 48 KiB of
  heap remains; it is about 233 KiB today.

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

The repository is a Cargo workspace: the root package `ac791n-fft` (the
default member) plus `fm1-spectrum/`. `build.target` points at
`pi32v2-unknown-none`, so host commands must name the host target explicitly:

```sh
HOST=$(rustc -vV | awk '/host:/ {print $2}')
cargo test   --workspace --target $HOST             # 14 unit + doctest + FFI end-to-end
cargo test   --target $HOST --features sram-sections
cargo clippy --workspace --all-targets --target $HOST -- -D warnings
cargo fmt --all --check
cargo build --release --workspace                   # needs the pi32v2 toolchain
```

A useful `no_std` smoke test without the `pi32v2` toolchain:
`cargo build --release --workspace --target riscv32imac-unknown-none-elf`.

### FM-1 UI regression test (`tools/fm1-sim/`)

```sh
tools/fm1-sim/run.sh /path/to/fm1_open        # Linux, needs gcc; ~4 s
```

This builds `fm1-spectrum` for the host and compiles fm1_open's
browser-simulator sources natively with `-DFM1_HOST_TEST -DFM1_SPECTRUM`. It
then drives the real UI headlessly. Real engine audio goes through
`spectrum_tap_q23`, and the run navigates HOME → ACTIONS → SPECTRUM, plays a
chord on track 1 and a note on track 2, then returns HOME. It checks that:

* the bars are empty when silent;
* they light up while notes play and decay after release;
* HOME is pixel-identical after visiting the page.

The script exits non-zero on any failure. Screenshots go to `target/fm1-sim/`
(PNGs too if Pillow is installed). It doesn't need the JieLi or `pi32v2`
toolchains.

## License

Licensed under either of

* Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or
  <https://www.apache.org/licenses/LICENSE-2.0>)
* MIT license ([LICENSE-MIT](LICENSE-MIT) or <https://opensource.org/licenses/MIT>)

at your option.

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in this work by you, as defined in the Apache-2.0 license, shall
be dual licensed as above, without any additional terms or conditions.
