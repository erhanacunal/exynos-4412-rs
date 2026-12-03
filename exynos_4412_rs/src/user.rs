//! User mode: code that runs unprivileged, in an address space of its own, and comes back to
//! the kernel by an exception.
//!
//! # Running user code
//!
//! [`enter`] loads a [`Context`] (r0-r15, CPSR, the VFP's d0-d31 and FPSCR) and returns to user
//! mode. Whatever takes the core from it then (an `svc`, an interrupt, an abort, an undefined
//! instruction) saves its registers back into the context and returns from [`enter`] with
//! the reason, an [`Exit`], on the caller's own stack, as if [`enter`] were a call that ran the
//! user code. An interrupt is still handled first by the application's `handle_irq`, as one in
//! privileged code is; the caller then decides whether to [`enter`] again. Nothing in the
//! user code can stop that: `cpsid` is ignored in user mode, every privileged instruction is
//! undefined there.
//!
//! The banked `SP` and `LR` of the exception modes and of SVC are the kernel's, so user code
//! needs nothing of them; `startup.s` keeps, per core, the kernel's stack, CPSR and FPSCR while
//! user code runs (`__exynos_user_slots`).
//!
//! # Memory
//!
//! The kernel's sections are privileged only ([`mmu`]), so user mode reaches nothing but the
//! pages an [`AddressSpace`] maps in the user window, [`mmu::USER_START`]..[`mmu::USER_END`]: a
//! table per process, a copy of the kernel's with its own 4 KiB pages there (non-global, tagged
//! with its ASID), domain [`mmu::USER_DOMAIN`]. The kernel itself can't touch that domain
//! ([`mmu::DACR_KERNEL`]): it reaches a process's memory at the physical address
//! [`AddressSpace::translate`] gives, which the identity mapping covers.
//!
//! A process runs on one core at a time: its TLB entries are invalidated on every core when
//! its map changes, and an address space must not be active on another core when it is
//! dropped (that panics).

extern crate alloc;

use alloc::alloc::{Layout, alloc_zeroed, handle_alloc_error};
use alloc::boxed::Box;
use alloc::vec::Vec;
use core::arch::asm;
use core::mem::offset_of;
use core::num::NonZeroU8;
use core::sync::atomic::{AtomicUsize, Ordering};

use crate::cpu::{self, Mode};
use crate::mmu::{self, SECTION_SIZE, TABLE_ENTRIES, USER_DOMAIN, USER_END, USER_START};
use crate::soc;

/// A page of the user window.
pub const PAGE_SIZE: usize = 4096;

const MODE_USR: u32 = 0x10;
const PSR_MODE: u32 = 0x1F;
const PSR_T: u32 = 1 << 5;
const PSR_F: u32 = 1 << 6;
const PSR_I: u32 = 1 << 7;
const PSR_A: u32 = 1 << 8;
const PSR_J: u32 = 1 << 24;

/// A process's registers while it doesn't run: what [`enter`] loads and an exception saves.
#[repr(C)]
#[derive(Clone, Debug)]
pub struct Context {
    /// `r0-r12`.
    pub r: [u32; 13],
    /// The user mode's `SP`.
    pub sp: u32,
    /// The user mode's `LR`.
    pub lr: u32,
    /// Where it resumes: after an `svc` or an undefined instruction, the next instruction;
    /// after an interrupt, the one it was about to run; after an abort, the one that aborted.
    pub pc: u32,
    /// Its CPSR. Only the flags, `GE`, `E`, the Thumb state and `IT` are its own: [`enter`]
    /// puts back user mode and IRQ unmasked (FIQ too where the secure world lets the Non-secure
    /// one change `F`, `SCR.FW`: on the board it stays masked).
    pub cpsr: u32,
    /// The VFP's status and control register.
    pub fpscr: u32,
    /// After an abort: the fault's status (`DFSR` or `IFSR`). Else 0.
    pub fsr: u32,
    /// After an abort: the address (`DFAR` or `IFAR`). Else 0.
    pub far: u32,
    /// `d0-d31`.
    pub d: [u64; 32],
}

// startup.s's CTX_* offsets.
const _: () = assert!(offset_of!(Context, sp) == 52);
const _: () = assert!(offset_of!(Context, pc) == 60);
const _: () = assert!(offset_of!(Context, cpsr) == 64);
const _: () = assert!(offset_of!(Context, fpscr) == 68);
const _: () = assert!(offset_of!(Context, fsr) == 72);
const _: () = assert!(offset_of!(Context, d) == 80);

impl Context {
    /// A process about to run its first instruction at `entry` (Thumb if bit 0 is set) with
    /// its stack pointer at `stack`, every other register 0.
    pub fn new(entry: u32, stack: u32) -> Self {
        let thumb = entry & 1 != 0;
        Self {
            r: [0; 13],
            sp: stack,
            lr: 0,
            pc: entry & !1,
            cpsr: MODE_USR | if thumb { PSR_T } else { 0 },
            fpscr: 0,
            fsr: 0,
            far: 0,
            d: [0; 32],
        }
    }

    fn thumb(&self) -> bool {
        self.cpsr & PSR_T != 0
    }
}

/// Why [`enter`] returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Exit {
    /// An `svc`: the call's number and arguments are in the context's registers (the caller's
    /// convention), and so are its results when it enters again.
    Call,
    /// An interrupt, handled already by `handle_irq` (or `handle_fiq`).
    Interrupt,
    /// The user code can't go on as it is.
    Fault(Fault),
}

/// What went wrong in user code: [`Exit::Fault`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fault {
    /// Which exception.
    pub kind: FaultKind,
    /// The instruction that faulted.
    pub pc: u32,
    /// For an abort, the address it was for (`DFAR` / `IFAR`).
    pub address: u32,
    /// For an abort, its status (`DFSR` / `IFSR`): `fault_status` decodes the kind.
    pub status: u32,
}

impl Fault {
    /// An abort's status field (`FS[4]:FS[3:0]`): 0x05 / 0x07 translation (nothing mapped),
    /// 0x09 / 0x0B domain, 0x0D / 0x0F permission, 0x01 alignment (ARMv7-A ARM, B3.13.3).
    pub fn fault_status(&self) -> u32 {
        (self.status & 0xF) | ((self.status >> 6) & 0x10)
    }

    /// For a data abort, whether it was a write (`DFSR.WnR`).
    pub fn write(&self) -> bool {
        self.kind == FaultKind::Data && self.status & (1 << 11) != 0
    }
}

/// The exception of a [`Fault`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaultKind {
    /// An undefined instruction, or a privileged one.
    Undefined,
    /// A prefetch abort: an instruction fetched from where it may not run.
    Prefetch,
    /// A data abort: a load or store it may not do.
    Data,
}

unsafe extern "C" {
    fn __exynos_enter_user(context: *mut Context) -> u32;
}

// startup.s's EXIT_*.
const EXIT_SVC: u32 = 0;
const EXIT_UNDEF: u32 = 1;
const EXIT_PREFETCH: u32 = 2;
const EXIT_DATA: u32 = 3;
const EXIT_IRQ: u32 = 4;
const EXIT_FIQ: u32 = 5;

/// Runs `context` in user mode, on this core's active address space ([`AddressSpace::activate`];
/// with none, the kernel's table maps nothing user mode may touch, and its first instruction
/// aborts), until an exception takes the core from it: then its registers are in `context`
/// again and this says why. Interrupts are unmasked while it runs, whatever the caller had;
/// the caller's mask is back when this returns.
///
/// # Panics
///
/// If not called in SVC mode (an interrupt handler can't run user code).
pub fn enter(context: &mut Context) -> Exit {
    assert_eq!(Mode::from_psr(cpu::read_cpsr()), Mode::Supervisor, "user::enter outside SVC mode");
    context.cpsr = (context.cpsr & !(PSR_MODE | PSR_F | PSR_I | PSR_A | PSR_J)) | MODE_USR;
    // SAFETY: user mode reaches only what the active table lets it: the kernel's sections are
    // privileged only, and a process's pages are those its `AddressSpace::map` was trusted
    // with. Everything of the kernel's that the routine changes (callee-saved registers, the
    // stack, CPSR, FPSCR) is as it was when it returns; the caller-saved ones are clobbered,
    // as for any call.
    let reason = unsafe { __exynos_enter_user(context) };
    let fault = |kind, pc| Exit::Fault(Fault { kind, pc, address: context.far, status: context.fsr });
    match reason {
        EXIT_SVC => Exit::Call,
        EXIT_IRQ | EXIT_FIQ => Exit::Interrupt,
        EXIT_UNDEF => {
            let pc = context.pc.wrapping_sub(if context.thumb() { 2 } else { 4 });
            fault(FaultKind::Undefined, pc)
        }
        EXIT_PREFETCH => fault(FaultKind::Prefetch, context.pc),
        EXIT_DATA => fault(FaultKind::Data, context.pc),
        other => unreachable!("user exit reason {}", other),
    }
}

/// After instructions were written into memory a process will run (at its physical address):
/// they reach the point of coherency, and every core's instruction cache and branch predictor
/// forget what they held. The A9's instruction cache is VIPT and aliasing, so all of it.
pub fn sync_code(address: usize, len: usize) {
    mmu::clean_dcache_range(address, len);
    // SAFETY: invalidating instruction caches and branch predictors loses nothing: they hold
    // only copies. ICIALLUIS and BPIALLIS, inner shareable: every core.
    unsafe {
        asm!(
            "mcr p15, 0, {z}, c7, c1, 0",
            "mcr p15, 0, {z}, c7, c1, 6",
            "dsb",
            "isb",
            z = in(reg) 0u32,
            options(nostack, preserves_flags),
        );
    }
}

/// What a process may do with a page: read always, then write or run, never both.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// It may write the page.
    pub write: bool,
    /// It may run code from the page.
    pub exec: bool,
}

impl Access {
    /// Read only.
    pub const READ: Self = Self { write: false, exec: false };
    /// Read and write.
    pub const WRITE: Self = Self { write: true, exec: false };
    /// Read and run.
    pub const EXEC: Self = Self { write: false, exec: true };
}

/// Why [`AddressSpace::map`] or [`AddressSpace::protect`] refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapError {
    /// The address isn't a page of the user window, or the physical one isn't a page.
    BadAddress,
    /// A page is mapped there already ([`map`](AddressSpace::map)), or none is
    /// ([`protect`](AddressSpace::protect)).
    Mapped,
    /// Writable and executable at once.
    WriteAndExec,
}

// Short-descriptor small page (ARMv7-A ARM, B3.5.1; `SCTLR.AFE` 0, TEX remap off).
const SP_XN: u32 = 1 << 0;
const SP_SMALL: u32 = 1 << 1;
const SP_B: u32 = 1 << 2;
const SP_C: u32 = 1 << 3;
const SP_AP0: u32 = 1 << 4;
const SP_AP1: u32 = 1 << 5;
const SP_TEX0: u32 = 1 << 6;
const SP_AP2: u32 = 1 << 9;
const SP_S: u32 = 1 << 10;
const SP_NG: u32 = 1 << 11;
/// Normal memory, write-back write-allocate (TEX 001, C, B), shareable, this ASID's only.
const SP_NORMAL: u32 = SP_SMALL | SP_TEX0 | SP_C | SP_B | SP_S | SP_NG;
/// A page table's first-level descriptor (B3.5.1), in the user window's domain.
const L1_PAGE_TABLE: u32 = 0b01 | (USER_DOMAIN << 5);

const L2_ENTRIES: usize = 256;
const WINDOW_SECTIONS: usize = (USER_END - USER_START) / SECTION_SIZE;
const FIRST_SECTION: usize = USER_START / SECTION_SIZE;

fn descriptor(pa: usize, access: Access) -> u32 {
    let ap = if access.write { SP_AP1 | SP_AP0 } else { SP_AP2 | SP_AP1 | SP_AP0 };
    let xn = if access.exec { 0 } else { SP_XN };
    pa as u32 | SP_NORMAL | ap | xn
}

fn access_of(entry: u32) -> Access {
    Access { write: entry & SP_AP2 == 0, exec: entry & SP_XN == 0 }
}

#[repr(C, align(16384))]
struct L1([u32; TABLE_ENTRIES]);

#[repr(C, align(1024))]
struct L2([u32; L2_ENTRIES]);

/// A zeroed `T` on the heap, never on the stack (an `L1` is 16 KiB).
fn zeroed<T>() -> Box<T> {
    let layout = Layout::new::<T>();
    // SAFETY: only used for the tables above, arrays of `u32`, for which zero is valid; the
    // block has `T`'s layout, so `Box` may own and free it.
    unsafe {
        let p = alloc_zeroed(layout) as *mut T;
        if p.is_null() {
            handle_alloc_error(layout);
        }
        Box::from_raw(p)
    }
}

/// A process's table walks: cacheable, write-back write-allocate, shareable (`TTBR0`'s
/// IRGN, S, NOS, RGN: Linux's `TTB_FLAGS_SMP`). The Cortex-A9's walker reads through the L2
/// (PL310), not the L1: a 4 KiB page's miss then costs two L2 hits, not two reads of DRAM
/// (the kernel's own table, of 1 MiB sections, keeps the uncached walks `__exynos_mmu_on` set).
/// The tables are Normal WBWA memory as these say; [`publish`] cleans a change past the L1
/// (and the L2, to DRAM), where the walker sees it either way.
const WALK_CACHED: usize = 1 << 6 | 1 << 5 | 1 << 3 | 1 << 1;

/// Writes a table's change out to DRAM, where the table walks see it (the kernel's,
/// non-cacheable: `TTBR0` attributes 0, as `__exynos_mmu_on` sets them; a process's through
/// the L2, [`WALK_CACHED`]).
fn publish<T>(entry: &T) {
    mmu::clean_dcache_range(entry as *const T as usize, size_of::<T>());
}

/// Per core: the first-level table its `TTBR0` holds (0: the kernel's).
static ACTIVE: [AtomicUsize; soc::CPU_COUNT] = [const { AtomicUsize::new(0) }; soc::CPU_COUNT];

/// A process's address space: a first-level table (the kernel's sections and its own pages
/// in the user window) and an ASID.
pub struct AddressSpace {
    l1: Box<L1>,
    l2: Vec<Option<Box<L2>>>,
    asid: u8,
}

impl AddressSpace {
    /// An empty one, with ASID `asid`: no other live address space may have the same (they
    /// would see each other's TLB entries). ASID 0 is the kernel's, never a process's.
    pub fn new(asid: NonZeroU8) -> Self {
        let mut l1 = zeroed::<L1>();
        l1.0.copy_from_slice(mmu::kernel_table());
        publish(&*l1);
        let mut l2 = Vec::with_capacity(WINDOW_SECTIONS);
        l2.resize_with(WINDOW_SECTIONS, || None);
        let space = Self { l1, l2, asid: asid.get() };
        tlb_forget_asid(space.asid);
        space
    }

    /// Its ASID.
    pub fn asid(&self) -> u8 {
        self.asid
    }

    fn slot(&self, va: usize) -> Option<(usize, usize)> {
        if !(USER_START..USER_END).contains(&va) || !va.is_multiple_of(PAGE_SIZE) {
            return None;
        }
        let section = va / SECTION_SIZE - FIRST_SECTION;
        Some((section, (va / PAGE_SIZE) % L2_ENTRIES))
    }

    /// Maps the page at `va` (in the user window) to the physical page `pa` with `access`.
    ///
    /// # Safety
    ///
    /// The page at `pa` is the process's from now until it is unmapped (or this is dropped):
    /// nothing else of the kernel's lives there, since the process may read it, and write it if
    /// `access` says so. The identity mapping covers it (DRAM).
    pub unsafe fn map(&mut self, va: usize, pa: usize, access: Access) -> Result<(), MapError> {
        let (section, page) = self.slot(va).ok_or(MapError::BadAddress)?;
        if !pa.is_multiple_of(PAGE_SIZE) {
            return Err(MapError::BadAddress);
        }
        if access.write && access.exec {
            return Err(MapError::WriteAndExec);
        }
        if self.l2[section].is_none() {
            let table = zeroed::<L2>();
            publish(&*table);
            let entry = &mut self.l1.0[FIRST_SECTION + section];
            *entry = &*table as *const L2 as u32 | L1_PAGE_TABLE;
            publish(entry);
            self.l2[section] = Some(table);
        }
        let table = self.l2[section].as_mut().expect("made above");
        if table.0[page] != 0 {
            return Err(MapError::Mapped);
        }
        // An invalid entry is never in a TLB (B3.10.1): nothing to forget.
        table.0[page] = descriptor(pa, access);
        publish(&table.0[page]);
        Ok(())
    }

    /// Changes what the process may do with its page at `va`.
    pub fn protect(&mut self, va: usize, access: Access) -> Result<(), MapError> {
        if access.write && access.exec {
            return Err(MapError::WriteAndExec);
        }
        let entry = self.entry_mut(va)?;
        let pa = *entry as usize & !(PAGE_SIZE - 1);
        *entry = descriptor(pa, access);
        publish(entry);
        tlb_forget_page(va, self.asid);
        Ok(())
    }

    /// Unmaps the page at `va`: its physical address, if one was mapped. The process can't
    /// reach it any more on any core when this returns.
    pub fn unmap(&mut self, va: usize) -> Option<usize> {
        let entry = self.entry_mut(va).ok()?;
        let pa = *entry as usize & !(PAGE_SIZE - 1);
        *entry = 0;
        publish(entry);
        tlb_forget_page(va, self.asid);
        Some(pa)
    }

    fn entry_mut(&mut self, va: usize) -> Result<&mut u32, MapError> {
        let (section, page) = self.slot(va).ok_or(MapError::BadAddress)?;
        let table = self.l2[section].as_mut().ok_or(MapError::Mapped)?;
        match &mut table.0[page] {
            0 => Err(MapError::Mapped),
            entry => Ok(entry),
        }
    }

    /// The physical address `va` reaches and what the process may do there, if a page is
    /// mapped (`va` anywhere in the page).
    pub fn translate(&self, va: usize) -> Option<(usize, Access)> {
        let (section, page) = self.slot(va & !(PAGE_SIZE - 1))?;
        let entry = self.l2[section].as_ref()?.0[page];
        (entry != 0).then(|| ((entry as usize & !(PAGE_SIZE - 1)) | (va % PAGE_SIZE), access_of(entry)))
    }

    /// Makes this the address space of this core's user code (the kernel's sections are the
    /// same in every table, so the kernel goes on as it was).
    pub fn activate(&self) {
        let table = &*self.l1 as *const L1 as usize;
        switch(table | WALK_CACHED, self.asid);
        ACTIVE[cpu::id()].store(table, Ordering::Relaxed);
    }
}

impl Drop for AddressSpace {
    fn drop(&mut self) {
        let table = &*self.l1 as *const L1 as usize;
        let here = cpu::id();
        for (core, active) in ACTIVE.iter().enumerate() {
            if active.load(Ordering::Relaxed) == table {
                assert!(core == here, "address space dropped while active on CPU{}", core);
                deactivate();
            }
        }
        tlb_forget_asid(self.asid);
    }
}

/// Puts the kernel's table back on this core: no user pages at all.
pub fn deactivate() {
    switch(mmu::kernel_table() as *const _ as usize, 0);
    ACTIVE[cpu::id()].store(0, Ordering::Relaxed);
}

/// `TTBR0` and `CONTEXTIDR`, through the reserved ASID 0 so that no walk of the new table is
/// tagged with the old ASID nor the reverse (Linux before 3.x, `cpu_v7_switch_mm`), a `dsb`
/// before each `CONTEXTIDR` write for Cortex-A9 erratum 754322 (`CONFIG_ARM_ERRATA_754322`).
fn switch(table: usize, asid: u8) {
    let masked = cpu::mask_irq();
    // SAFETY: the kernel's sections are the same in every table and global, so every address
    // the kernel uses means the same before and after; only the user window changes.
    unsafe {
        asm!(
            "dsb",
            "mcr p15, 0, {zero}, c13, c0, 1",
            "isb",
            "mcr p15, 0, {table}, c2, c0, 0",
            "isb",
            "dsb",
            "mcr p15, 0, {asid}, c13, c0, 1",
            "isb",
            zero = in(reg) 0u32,
            table = in(reg) table as u32,
            asid = in(reg) asid as u32,
            options(nostack, preserves_flags),
        );
    }
    cpu::restore_irq(masked);
}

/// Every core's TLB entry for page `va` of ASID `asid` gone: TLBIMVAIS, then BPIALLIS.
fn tlb_forget_page(va: usize, asid: u8) {
    // SAFETY: dropping TLB entries and branch predictions only makes the next access walk the
    // table again; the table's change was written out (`publish`) before.
    unsafe {
        asm!(
            "dsb",
            "mcr p15, 0, {mva}, c8, c3, 1",
            "mcr p15, 0, {zero}, c7, c1, 6",
            "dsb",
            "isb",
            mva = in(reg) (va as u32 & !(PAGE_SIZE as u32 - 1)) | asid as u32,
            zero = in(reg) 0u32,
            options(nostack, preserves_flags),
        );
    }
}

/// Every core's TLB entries of ASID `asid` gone: TLBIASIDIS, then BPIALLIS.
fn tlb_forget_asid(asid: u8) {
    // SAFETY: as in `tlb_forget_page`.
    unsafe {
        asm!(
            "dsb",
            "mcr p15, 0, {asid}, c8, c3, 2",
            "mcr p15, 0, {zero}, c7, c1, 6",
            "dsb",
            "isb",
            asid = in(reg) asid as u32,
            zero = in(reg) 0u32,
            options(nostack, preserves_flags),
        );
    }
}
