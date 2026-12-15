//! Synth output tap: accumulates CPU1 audio blocks into 256-sample FFT frames.

use crate::fft256::{compute_magnitudes, fft_in_place, load_pcm_windowed, Cplx32, N};
use crate::shared_ipc::{Producer, SpectrumFrame, QUEUE_LEN};
use crate::spectrum_map::{map_magnitudes_to_bars_range, FLOOR_Q8, SPAN_Q8};

/// Zero-allocation spectrum analyzer (~3.1 KiB of state, place it in a
/// `static` on CPU1). Frames do not overlap: one spectrum is produced every
/// 256 samples (187.5 Hz at 48 kHz).
#[derive(Debug)]
pub struct SynthAnalyzer {
    pcm_accum: [i16; N],
    write_idx: usize,
    fft_buf: [Cplx32; N],
    mags: [u32; N / 2],
    floor_q8: i32,
    span_q8: i32,
}

impl Default for SynthAnalyzer {
    fn default() -> Self {
        Self::new()
    }
}

impl SynthAnalyzer {
    /// Analyzer with the default 16-bit-calibrated dB range
    /// ([`FLOOR_Q8`], [`SPAN_Q8`]: about `-72 ..= 0` dBFS).
    pub const fn new() -> Self {
        Self::with_db_range(FLOOR_Q8, SPAN_Q8)
    }

    /// Analyzer whose bars span `[floor_q8, floor_q8 + span_q8]` in Q8.8
    /// log2 magnitude (1.0 ≈ 6.02 dB). A full-scale `i16` sine yields a
    /// bin magnitude of about `2^29` (`29 << 8`).
    ///
    /// # Panics
    /// If `span_q8 <= 0` (at compile time when used in a `static`).
    pub const fn with_db_range(floor_q8: i32, span_q8: i32) -> Self {
        assert!(span_q8 > 0);
        Self {
            pcm_accum: [0; N],
            write_idx: 0,
            fft_buf: [Cplx32::ZERO; N],
            mags: [0; N / 2],
            floor_q8,
            span_q8,
        }
    }

    /// Feed a mono block of any length (e.g. 32/64 samples) from the synth
    /// callback. Every time 256 samples have accumulated, a spectrum frame is
    /// computed and enqueued without blocking; if CPU0 has fallen behind and
    /// the queue is full, the frame is dropped.
    #[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
    pub fn push_synth_block(
        &mut self,
        mut samples: &[i16],
        tx: &mut Producer<'static, SpectrumFrame, QUEUE_LEN>,
    ) {
        while !samples.is_empty() {
            let n = (N - self.write_idx).min(samples.len());
            let (head, tail) = samples.split_at(n);
            self.pcm_accum[self.write_idx..self.write_idx + n].copy_from_slice(head);
            self.write_idx += n;
            samples = tail;
            if self.write_idx == N {
                self.write_idx = 0;
                let _ = tx.enqueue(self.process_frame());
            }
        }
    }

    /// Feed an interleaved stereo block `[L0, R0, L1, R1, ...]`, downmixed
    /// to mono as `(L + R) >> 1`. A trailing odd sample is ignored.
    #[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
    pub fn push_stereo_interleaved(
        &mut self,
        stereo: &[i16],
        tx: &mut Producer<'static, SpectrumFrame, QUEUE_LEN>,
    ) {
        for lr in stereo.chunks_exact(2) {
            self.pcm_accum[self.write_idx] = ((lr[0] as i32 + lr[1] as i32) >> 1) as i16;
            self.write_idx += 1;
            if self.write_idx == N {
                self.write_idx = 0;
                let _ = tx.enqueue(self.process_frame());
            }
        }
    }

    /// Analyze one caller-supplied 256-sample mono frame (window → FFT →
    /// magnitudes → bars), bypassing the internal accumulator.
    ///
    /// Use this when samples are captured in one context (e.g. an audio
    /// interrupt that only copies them) and the FFT runs in another.
    #[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
    pub fn analyze(&mut self, pcm: &[i16; N]) -> SpectrumFrame {
        analyze_frame(
            pcm,
            &mut self.fft_buf,
            &mut self.mags,
            self.floor_q8,
            self.span_q8,
        )
    }

    /// Analyze the accumulated frame.
    #[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
    fn process_frame(&mut self) -> SpectrumFrame {
        analyze_frame(
            &self.pcm_accum,
            &mut self.fft_buf,
            &mut self.mags,
            self.floor_q8,
            self.span_q8,
        )
    }
}

/// Window → FFT → magnitudes → bars.
#[cfg_attr(feature = "sram-sections", link_section = ".ram_code")]
fn analyze_frame(
    pcm: &[i16; N],
    fft_buf: &mut [Cplx32; N],
    mags: &mut [u32; N / 2],
    floor_q8: i32,
    span_q8: i32,
) -> SpectrumFrame {
    load_pcm_windowed(pcm, fft_buf);
    fft_in_place(fft_buf);
    // Only bins 0..N/2 are kept (real input → conjugate-symmetric output).
    compute_magnitudes(fft_buf, mags);
    map_magnitudes_to_bars_range(mags, floor_q8, span_q8)
}
