//! Lock-free CPU1 → CPU0 spectrum frame channel.
//!
//! A single statically allocated `heapless::spsc::Queue` carries 16-bar frames
//! from the audio core (producer) to the UI core (consumer). `heapless` SPSC
//! queues only need atomic loads/stores with acquire/release ordering, which
//! is safe between the AC791N's two cores sharing coherent SRAM.

use core::cell::UnsafeCell;
#[cfg(not(feature = "portable-atomic"))]
use core::sync::atomic::{AtomicBool, Ordering};
#[cfg(feature = "portable-atomic")]
use portable_atomic::{AtomicBool, Ordering};

pub use heapless::spsc::{Consumer, Producer, Queue};

/// Number of spectrum bars per frame.
pub const NUM_BARS: usize = 16;

/// One frame of bar heights, `0..=255` each.
pub type SpectrumFrame = [u8; NUM_BARS];

/// `heapless` 0.8 queue length; holds `QUEUE_LEN - 1 = 3` frames.
pub const QUEUE_LEN: usize = 4;

/// Producer end handed to CPU1.
pub type SpectrumProducer = Producer<'static, SpectrumFrame, QUEUE_LEN>;
/// Consumer end handed to CPU0.
pub type SpectrumConsumer = Consumer<'static, SpectrumFrame, QUEUE_LEN>;

struct QueueCell(UnsafeCell<Queue<SpectrumFrame, QUEUE_LEN>>);

// SAFETY: the inner queue is only reached through `split_spectrum_queue`,
// which hands out a single `&mut` (guarded by `SPLIT_TAKEN`). The resulting
// Producer/Consumer pair is designed for concurrent use from two contexts.
unsafe impl Sync for QueueCell {}

static SPECTRUM_QUEUE: QueueCell = QueueCell(UnsafeCell::new(Queue::new()));
static SPLIT_TAKEN: AtomicBool = AtomicBool::new(false);

/// Split the global spectrum queue into its producer/consumer halves.
///
/// Returns `Some` exactly once for the lifetime of the program; every later
/// call (from either core) returns `None`. Call it during boot, then move the
/// `Producer` to CPU1 and the `Consumer` to CPU0.
pub fn split_spectrum_queue() -> Option<(SpectrumProducer, SpectrumConsumer)> {
    if SPLIT_TAKEN.swap(true, Ordering::AcqRel) {
        return None;
    }
    // SAFETY: the `swap` above guarantees this branch runs at most once, so
    // this is the only `&mut` to the queue that ever exists.
    let q: &'static mut Queue<SpectrumFrame, QUEUE_LEN> = unsafe { &mut *SPECTRUM_QUEUE.0.get() };
    Some(q.split())
}
