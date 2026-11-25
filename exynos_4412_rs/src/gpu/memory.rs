//! The memory `Gpu` draws with: one fixed pool, in `.bss`, that the GPU's MMUs map. Nothing is
//! allocated from a heap.
//!
//! What the CPU writes and the GPU reads is cleaned from the CPU's caches before the GPU runs;
//! what the GPU writes, the CPU does not read, but for the screen, which is uncached.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use super::Error;
use crate::drivers::mali;

/// The most tiles a frame takes: one polygon list block each (`mali::PLB_MAX_BLOCKS`). 512 x
/// 512 pixels, or 352 x 352 square... any area of up to 512 tiles.
pub const MAX_TILES: usize = mali::PLB_MAX_BLOCKS;
/// The most draws in one frame.
pub const MAX_DRAWS: usize = 256;
/// Page tables of the GPU's MMUs, 4 MiB of memory each: the pool, the targets and whatever
/// [`Gpu::map`](super::Gpu::map) adds (a 512 MiB heap takes 128). 256 cover all of DRAM
/// (1 GiB), whatever the application's heap.
pub const MAP_TABLES: usize = 256;
/// Bytes for meshes, textures and shaders, kept until restart: about 260 000 vertices of the
/// `lit` shader (32 bytes each).
pub const LASTING_BYTES: usize = 8 << 20;
/// Bytes for a frame's own: each draw's uniforms, render state and the GP's output.
pub const FRAME_BYTES: usize = 4 << 20;
/// How many frames have memory of their own: one may be with the PPs while the next is made
/// and goes through the GP ([`Frame::start`](super::Frame::start)).
pub(crate) const SETS: usize = 2;

const BLOCK_WORDS: usize = mali::PLB_BLOCK / 4;
const HEAP_WORDS: usize = 256 * 1024;
/// The most tiles a frame takes when they share blocks (`mali::Blocking`): 64 x 64, the
/// whole 1280 x 800 screen (80 x 50).
pub const MAX_FRAME_TILES: usize = 4096;
/// A PP's stream: 4 words a tile for its share of the tiles, and the end.
pub(crate) const STREAM_WORDS: usize = MAX_FRAME_TILES.div_ceil(mali::PP_COUNT) * 4 + 8;
/// A draw's vertex commands: 12 of two words (`mali::Commands`, the `vs_` ones).
pub(crate) const VS_DRAW_WORDS: usize = 24;
/// The PLBU's head and end, and a draw's commands: 5 and 1, and 13, of two words.
pub(crate) const PLBU_HEAD_WORDS: usize = 12;
pub(crate) const PLBU_DRAW_WORDS: usize = 26;

#[derive(Clone, Copy)]
#[repr(C, align(64))]
pub(crate) struct Lines<T>(pub T);

#[repr(C, align(4096))]
pub(crate) struct Page<T>(pub T);

/// What a frame's GP writes and its PPs read, and the PPs' streams, which point into it.
#[derive(Clone, Copy)]
#[repr(C, align(4096))]
pub(crate) struct Set {
    /// The polygon list blocks, one a tile, row after row of the frame's tiles.
    pub plb: [u32; MAX_TILES * BLOCK_WORDS],
    pub heap: [u32; HEAP_WORDS],
    pub streams: [Lines<[u32; STREAM_WORDS]>; mali::PP_COUNT],
    pub block_addresses: Lines<[u32; MAX_TILES]>,
}

impl Set {
    const fn new() -> Self {
        Self {
            plb: [0; MAX_TILES * BLOCK_WORDS],
            heap: [0; HEAP_WORDS],
            streams: [Lines([0; STREAM_WORDS]); mali::PP_COUNT],
            block_addresses: Lines([0; MAX_TILES]),
        }
    }
}

/// What every frame shares, and the frames' sets.
#[repr(C, align(4096))]
pub(crate) struct Fixed {
    pub sets: [Set; SETS],
    /// The frame's own render state, for tiles without polygons: zeros.
    pub frame_state: Lines<[u32; 16]>,
    pub vs_list: Lines<[u32; MAX_DRAWS * VS_DRAW_WORDS]>,
    pub plbu_list: Lines<[u32; PLBU_HEAD_WORDS + MAX_DRAWS * PLBU_DRAW_WORDS]>,
}

pub(crate) struct Pool {
    pub fixed: Fixed,
    pub lasting: Page<[u8; LASTING_BYTES]>,
    /// A frame arena for each set, one after the other.
    pub frame: Page<[u8; SETS * FRAME_BYTES]>,
    pub tables: mali::IdentityMap<MAP_TABLES>,
}

pub(crate) struct Store(UnsafeCell<Pool>);

// SAFETY: `take` hands out the one reference, once.
unsafe impl Sync for Store {}

static STORE: Store = Store(UnsafeCell::new(Pool {
    fixed: Fixed {
        sets: [Set::new(), Set::new()],
        frame_state: Lines([0; 16]),
        vs_list: Lines([0; MAX_DRAWS * VS_DRAW_WORDS]),
        plbu_list: Lines([0; PLBU_HEAD_WORDS + MAX_DRAWS * PLBU_DRAW_WORDS]),
    },
    lasting: Page([0; LASTING_BYTES]),
    frame: Page([0; SETS * FRAME_BYTES]),
    tables: mali::IdentityMap::new(),
}));

static TAKEN: AtomicBool = AtomicBool::new(false);

/// The pool, the first time; `Error::AlreadyStarted` after.
pub(crate) fn take() -> Result<&'static mut Pool, Error> {
    if TAKEN.swap(true, Ordering::AcqRel) {
        return Err(Error::AlreadyStarted);
    }
    // SAFETY: the flag lets this run once: the only reference.
    Ok(unsafe { &mut *STORE.0.get() })
}

/// The frame arenas' range and the offset from it to its uncached alias, 0 = written through
/// the cache ([`Gpu::set_frame_uncached`](super::Gpu::set_frame_uncached)).
static FRAME_START: AtomicUsize = AtomicUsize::new(0);
static FRAME_END: AtomicUsize = AtomicUsize::new(0);
static FRAME_CPU_OFFSET: AtomicUsize = AtomicUsize::new(0);

/// From now on the CPU writes `start .. start + len` (the frame arena) at `address + offset`
/// (its uncached alias); offset 0 = at `address`.
pub(crate) fn set_frame_alias(start: usize, len: usize, offset: usize) {
    FRAME_START.store(start, Ordering::Relaxed);
    FRAME_END.store(start + len, Ordering::Relaxed);
    FRAME_CPU_OFFSET.store(offset, Ordering::Release);
}

/// Where the CPU writes the arena memory at `address` (the GPU's address).
pub(crate) fn cpu(address: usize) -> usize {
    let offset = FRAME_CPU_OFFSET.load(Ordering::Acquire);
    if offset != 0 && address >= FRAME_START.load(Ordering::Relaxed) && address < FRAME_END.load(Ordering::Relaxed) {
        address + offset
    } else {
        address
    }
}

/// A bump allocator over a byte array: addresses out, never freed but all at once. What the
/// CPU writes grows from the start; what only the GPU writes ([`alloc_gpu`](Self::alloc_gpu))
/// from the end, outside [`used`](Self::used), so it is neither zeroed nor cleaned.
pub(crate) struct Arena {
    base: usize,
    size: usize,
    used: usize,
    /// Where the GPU-only allocations start, from `base`; `size` when there are none.
    gpu_from: usize,
}

impl Arena {
    pub fn new(bytes: &mut [u8]) -> Self {
        let size = bytes.len();
        Self { base: bytes.as_mut_ptr() as usize, size, used: 0, gpu_from: size }
    }

    /// `bytes` at a multiple of `align`, a power of two, left as they are.
    pub(crate) fn alloc_raw(&mut self, bytes: usize, align: usize) -> Result<usize, Error> {
        let start = (self.base + self.used).next_multiple_of(align) - self.base;
        if start + bytes > self.gpu_from {
            return Err(Error::OutOfMemory);
        }
        self.used = start + bytes;
        Ok(self.base + start)
    }

    /// `bytes`, zeroed, at a multiple of `align`, a power of two.
    pub fn alloc(&mut self, bytes: usize, align: usize) -> Result<usize, Error> {
        let address = self.alloc_raw(bytes, align)?;
        // SAFETY: inside the arena's array, which only this arena hands out (or its alias).
        unsafe { core::ptr::write_bytes(cpu(address) as *mut u8, 0, bytes) };
        Ok(address)
    }

    /// `bytes` at a multiple of `align` that only the GPU writes and reads: not zeroed, and
    /// outside [`used`](Self::used). The CPU must not touch them: they then hold no dirty
    /// line that could be written back over the GPU's data. (Lines the CPU wrote there for
    /// an earlier frame were cleaned when that frame ran.)
    pub fn alloc_gpu(&mut self, bytes: usize, align: usize) -> Result<usize, Error> {
        let end = self.base + self.gpu_from.checked_sub(bytes).ok_or(Error::OutOfMemory)?;
        let start = (end & !(align - 1)) - self.base;
        if start < self.used {
            return Err(Error::OutOfMemory);
        }
        self.gpu_from = start;
        Ok(self.base + start)
    }

    /// `values` copied in, at a multiple of `align`.
    pub fn copy<T: Copy>(&mut self, values: &[T], align: usize) -> Result<usize, Error> {
        let address = self.alloc_raw(size_of_val(values), align.max(align_of::<T>()))?;
        // SAFETY: just allocated, of this size and alignment.
        unsafe { core::ptr::copy_nonoverlapping(values.as_ptr(), cpu(address) as *mut T, values.len()) };
        Ok(address)
    }

    /// Forgets everything allocated.
    pub fn reset(&mut self) {
        self.used = 0;
        self.gpu_from = self.size;
    }

    /// The start and length of what is allocated, to clean from the caches.
    pub fn used(&self) -> (usize, usize) {
        (self.base, self.used)
    }

    /// The start and length of the whole arena.
    pub fn range(&self) -> (usize, usize) {
        (self.base, self.size)
    }
}

/// `count` words at `address`, which an arena handed out for them.
///
/// # Safety
///
/// `address` is from [`Arena::alloc`], with room for `count` words, and nothing else refers to
/// them meanwhile.
pub(crate) unsafe fn words<'a>(address: usize, count: usize) -> &'a mut [u32] {
    // SAFETY: as the caller promises.
    unsafe { core::slice::from_raw_parts_mut(cpu(address) as *mut u32, count) }
}

/// The same for floats.
///
/// # Safety
///
/// As for [`words`].
pub(crate) unsafe fn floats<'a>(address: usize, count: usize) -> &'a mut [f32] {
    // SAFETY: as the caller promises.
    unsafe { core::slice::from_raw_parts_mut(cpu(address) as *mut f32, count) }
}
