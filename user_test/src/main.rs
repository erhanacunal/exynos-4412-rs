//! User mode test (`user`): small programs in assembly copied into a process's pages and run
//! unprivileged on CPU0, with the core's MCT local timer interrupting them every millisecond.
//!
//! 1. Registers: two processes in one address space set every register (r1-r12 but the one a
//!    call uses, SP, LR, d0-d31, FPSCR) to patterns of their own and check them while being
//!    interrupted, making calls and taking turns; the kernel answers each call and runs VFP
//!    code in between.
//! 2. A loop that never calls: the timer takes the core from it, and it goes on.
//! 3. Faults: loads, stores and jumps to the kernel's memory, the SoC's registers, null, a page
//!    not mapped, the code page (written), the data page (run), a privileged instruction;
//!    `cpsid` and `msr cpsr_c` don't stop the timer.
//! 4. Two address spaces with the same address for different pages (ASIDs), then a page
//!    unmapped and one made not executable while their TLB entries are live, then one dropped.
//! 5. The kernel can't read the user window by mistake (DACR): a domain fault it skips.
//! 6. The cost of a call: `svc` to the kernel and back.
//!
//! Prints `user_test: PASS` or `FAIL` and the failures; then `r` restarts the board.

#![no_std]
#![no_main]

extern crate alloc;

use alloc::alloc::{Layout, alloc_zeroed};
use core::arch::{asm, global_asm};
use core::hint::black_box;
use core::num::NonZeroU8;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use exynos_4412_rs::drivers::gic::Gic;
use exynos_4412_rs::drivers::l2c::L2c;
use exynos_4412_rs::drivers::power::{self, BootMode};
use exynos_4412_rs::drivers::timer::{LocalTimer, Mct};
use exynos_4412_rs::exceptions::ExceptionFrame;
use exynos_4412_rs::user::{self, Access, AddressSpace, Context, Exit, FaultKind, PAGE_SIZE};
use exynos_4412_rs::{BootArgs, console, cpu, heap, mmu, println, soc};

exynos_4412_rs::entry!(main);
exynos_4412_rs::global_heap!();

/// Where the programs' code is mapped, executable.
const CODE_VA: usize = 0x2000_0000;
/// A page they may write (startup of `user_spin`'s counter, `user_asid`'s value at +64).
const DATA_VA: usize = 0x2010_0000;
/// Their stack's page; its top is the stack pointer they start with.
const STACK_VA: usize = 0x2020_0000;
/// A section of the window with no page table: nothing mapped near it.
const HOLE_VA: usize = 0x2030_0000;

/// The calls (r7).
const CALL_REPORT: u32 = 1;
const CALL_FAIL: u32 = 2;
const CALL_EXIT: u32 = 3;
const CALL_NOP: u32 = 4;

// The programs. Position independent, ARM state. A call: r7 the number, `svc #0`.
global_asm!(
    r#"
.fpu neon
.equ DATA_VA, 0x20100000

.pushsection .text.user_programs, "ax", %progbits
.p2align 2
.global user_programs_start
user_programs_start:

@ r0 the only scratch register, r4 the process's base (from the kernel), r7 the call or the
@ spin count; everything else a pattern of r4: r1-r12 at (n << 8), LR (14 << 8), SP (15 << 8),
@ d0-d31 (32 + n) << 8 and (64 + n) << 8 in their halves, FPSCR rounding toward zero.
.macro CHECK
    .irp n, 1,2,3,5,6,8,9,10,11,12
    sub     r0, r\n, r4
    cmp     r0, #(\n << 8)
    movne   r0, #\n
    bne     user_fail
    .endr
    sub     r0, lr, r4
    cmp     r0, #(14 << 8)
    movne   r0, #14
    bne     user_fail
    sub     r0, sp, r4
    cmp     r0, #(15 << 8)
    movne   r0, #13
    bne     user_fail
    .irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    vmov.32 r0, d\n[0]
    sub     r0, r0, r4
    cmp     r0, #((32 + \n) << 8)
    movne   r0, #(32 + \n)
    bne     user_fail
    vmov.32 r0, d\n[1]
    sub     r0, r0, r4
    cmp     r0, #((64 + \n) << 8)
    movne   r0, #(64 + \n)
    bne     user_fail
    .endr
    vmrs    r0, fpscr
    bic     r0, r0, #0xF0000000
    cmp     r0, #0x00C00000
    movne   r0, #96
    bne     user_fail
.endm

.global user_regs
user_regs:
    .irp n, 1,2,3,5,6,8,9,10,11,12
    add     r\n, r4, #(\n << 8)
    .endr
    add     lr, r4, #(14 << 8)
    add     sp, r4, #(15 << 8)
    .irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    add     r0, r4, #((32 + \n) << 8)
    vmov.32 d\n[0], r0
    add     r0, r4, #((64 + \n) << 8)
    vmov.32 d\n[1], r0
    .endr
    mov     r0, #0x00C00000
    vmsr    fpscr, r0
1:  mov     r7, #200
2:  CHECK
    subs    r7, r7, #1
    bne     2b
    add     r0, r4, #0x10000
    mov     r7, #1
    svc     #0
    eor     r0, r0, #0x5A00
    eor     r0, r0, #0x5A
    sub     r0, r0, r4
    cmp     r0, #0x10000
    movne   r0, #97
    bne     user_fail
    cmp     r7, #1
    movne   r0, #98
    bne     user_fail
    CHECK
    b       1b

user_fail:
    mov     r7, #2
    svc     #0
    b       user_fail

.global user_spin
user_spin:
    movw    r1, #:lower16:DATA_VA
    movt    r1, #:upper16:DATA_VA
1:  ldr     r0, [r1]
    add     r0, r0, #1
    str     r0, [r1]
    b       1b

.global user_load
user_load:
    ldr     r0, [r1]
    mov     r7, #3
    svc     #0

.global user_store
user_store:
    str     r0, [r1]
    mov     r7, #3
    svc     #0

.global user_jump
user_jump:
    bx      r1

.global user_mrc
user_mrc:
    mrc     p15, 0, r0, c1, c0, 0
    mov     r7, #3
    svc     #0

.global user_cps
user_cps:
    cpsid   if
    msr     cpsr_c, #0xD3
    mrs     r0, cpsr
    mov     r7, #1
    svc     #0
1:  b       1b

.global user_asid
user_asid:
    ldr     r0, [r1]
    mov     r7, #1
    svc     #0
    b       user_asid

.global user_nop
user_nop:
    mov     r7, #4
    svc     #0
    b       user_nop

.global user_programs_end
user_programs_end:
.popsection
"#
);

unsafe extern "C" {
    static user_programs_start: u8;
    static user_programs_end: u8;
    static user_regs: u8;
    static user_spin: u8;
    static user_load: u8;
    static user_store: u8;
    static user_jump: u8;
    static user_mrc: u8;
    static user_cps: u8;
    static user_asid: u8;
    static user_nop: u8;
}

/// A program's address in the user window.
fn entry(program: *const u8) -> u32 {
    let start = &raw const user_programs_start as usize;
    (CODE_VA + (program as usize - start)) as u32
}

static TICKS: AtomicU32 = AtomicU32::new(0);
/// The kernel expects a data abort it caused (test 5): `handle_data_abort` skips it.
static EXPECT_ABORT: AtomicBool = AtomicBool::new(false);
static KERNEL_DFSR: AtomicU32 = AtomicU32::new(0);

#[unsafe(no_mangle)]
extern "C" fn handle_irq(_frame: &mut ExceptionFrame) {
    let gic = Gic::new();
    let Some(irq) = gic.acknowledge() else {
        return;
    };
    if irq.id() == soc::MCT_LOCAL_IRQ {
        LocalTimer::this_cpu().clear_interrupt();
        TICKS.fetch_add(1, Ordering::Relaxed);
    } else {
        println!("unexpected interrupt: {}", irq.id());
    }
    gic.end_of_interrupt(irq);
}

#[unsafe(no_mangle)]
extern "C" fn handle_data_abort(frame: &mut ExceptionFrame) {
    if EXPECT_ABORT.swap(false, Ordering::Relaxed) {
        KERNEL_DFSR.store(cpu::read_dfsr(), Ordering::Relaxed);
        frame.return_addr += 4;
        return;
    }
    println!(
        "\n*** kernel data abort at {:#010x}: DFAR {:#010x} DFSR {:#x}",
        frame.return_addr,
        cpu::read_dfar(),
        cpu::read_dfsr()
    );
    console::flush();
    cpu::halt();
}

/// A zeroed page of the heap, never freed.
fn page() -> usize {
    // SAFETY: a non-zero size.
    let p = unsafe { alloc_zeroed(Layout::from_size_align(PAGE_SIZE, PAGE_SIZE).unwrap()) };
    assert!(!p.is_null(), "out of memory");
    p as usize
}

struct Test {
    failures: u32,
}

impl Test {
    fn check(&mut self, ok: bool, what: core::fmt::Arguments<'_>) {
        if ok {
            println!("  ok    {}", what);
        } else {
            println!("  FAIL  {}", what);
            self.failures += 1;
        }
    }
}

// The kernel's caller-saved VFP registers all changed (d0-d7, d16-d31: the AAPCS lets a
// function do that; d8-d15 the kernel keeps).
global_asm!(
    r#"
.fpu neon
.pushsection .text.clobber_vfp, "ax", %progbits
.global clobber_vfp
.type clobber_vfp, %function
clobber_vfp:
    vmov.i32 q0, #0xA5
    vmov.i32 q1, #0xA5
    vmov.i32 q2, #0xA5
    vmov.i32 q3, #0xA5
    vmov.i32 q8, #0xA5
    vmov.i32 q9, #0xA5
    vmov.i32 q10, #0xA5
    vmov.i32 q11, #0xA5
    vmov.i32 q12, #0xA5
    vmov.i32 q13, #0xA5
    vmov.i32 q14, #0xA5
    vmov.i32 q15, #0xA5
    bx      lr
.size clobber_vfp, . - clobber_vfp
.popsection
"#
);

unsafe extern "C" {
    fn clobber_vfp();
}

/// Runs `context` until it calls or faults (interrupts: on again).
fn run(context: &mut Context) -> Exit {
    loop {
        match user::enter(context) {
            Exit::Interrupt => continue,
            exit => return exit,
        }
    }
}

fn main(_args: BootArgs) -> ! {
    println!("\nUser mode test");
    let mct = Mct::new();
    mct.start();
    mmu::enable();
    L2c::new().enable();
    let gic = Gic::new();
    gic.init();
    heap::init().expect("heap");

    let mut t = Test { failures: 0 };

    // The programs: code pages (shared by both address spaces), a data page and a stack each.
    let start = &raw const user_programs_start as usize;
    let len = &raw const user_programs_end as usize - start;
    let code_pages = len.div_ceil(PAGE_SIZE);
    println!("programs: {} bytes, {} page(s)", len, code_pages);
    let code: alloc::vec::Vec<usize> = (0..code_pages).map(|_| page()).collect();
    for (i, &p) in code.iter().enumerate() {
        let from = start + i * PAGE_SIZE;
        let n = PAGE_SIZE.min(start + len - from);
        // SAFETY: both ranges are ours and disjoint: the image's text, a fresh page.
        unsafe { core::ptr::copy_nonoverlapping(from as *const u8, p as *mut u8, n) };
        user::sync_code(p, PAGE_SIZE);
    }
    let make_space = |asid: u8| {
        let mut space = AddressSpace::new(NonZeroU8::new(asid).unwrap());
        let data = page();
        // SAFETY: the pages are fresh and only these processes' (the code pages, read only).
        unsafe {
            for (i, &p) in code.iter().enumerate() {
                space.map(CODE_VA + i * PAGE_SIZE, p, Access::EXEC).unwrap();
            }
            space.map(DATA_VA, data, Access::WRITE).unwrap();
            space.map(STACK_VA - PAGE_SIZE, page(), Access::WRITE).unwrap();
        }
        (space, data)
    };
    let (mut space, data) = make_space(1);
    space.activate();

    gic.enable(soc::MCT_LOCAL_IRQ);
    LocalTimer::this_cpu().start_periodic(soc::MCT_CLOCK_HZ / 1000);
    cpu::enable_irq();

    // 1. Registers.
    println!("1. registers, two processes taking turns");
    {
        let regs = entry(&raw const user_regs);
        let mut a = Context::new(regs, STACK_VA as u32);
        let mut b = Context::new(regs, STACK_VA as u32);
        a.r[4] = 0;
        b.r[4] = 0x0100_0000;
        let (mut calls, mut interrupts) = ([0u32; 2], 0u32);
        let mut failed: Option<(usize, u32, u32)> = None;
        let ticks = TICKS.load(Ordering::Relaxed);
        let mut turn = 0;
        while calls.iter().any(|&c| c < 2000) && failed.is_none() {
            let context = if turn == 0 { &mut a } else { &mut b };
            match user::enter(context) {
                Exit::Interrupt => interrupts += 1,
                Exit::Call if context.r[7] == CALL_REPORT => {
                    let expect = context.r[4].wrapping_add(0x10000);
                    if context.r[0] != expect {
                        failed = Some((turn, 200, context.r[0]));
                    }
                    context.r[0] ^= 0x5A5A;
                    calls[turn] += 1;
                }
                Exit::Call if context.r[7] == CALL_FAIL => failed = Some((turn, context.r[0], context.pc)),
                other => {
                    println!("  process {} stopped: {:?} at {:#x}", turn, other, context.pc);
                    failed = Some((turn, 300, context.r[7]));
                }
            }
            // The kernel's own VFP work between turns.
            // SAFETY: an AAPCS function that changes only caller-saved registers.
            unsafe { clobber_vfp() };
            let x = black_box(1.5f64) * black_box(calls[0] as f64) + black_box(0.25f64);
            black_box(x / black_box(3.0f64));
            turn ^= 1;
        }
        let ticks = TICKS.load(Ordering::Relaxed) - ticks;
        t.check(
            failed.is_none(),
            format_args!("{} + {} calls, {} interrupts in user mode, {} timer ticks; failure: {:?}", calls[0], calls[1], interrupts, ticks, failed),
        );
        t.check(interrupts > 0, format_args!("the timer interrupted the programs"));
    }

    // 2. A loop that never calls.
    println!("2. an endless loop");
    {
        let mut c = Context::new(entry(&raw const user_spin), STACK_VA as u32);
        let counter = data as *const u32;
        let mut interrupts = 0;
        let mut last = 0;
        let mut grew = true;
        while interrupts < 50 {
            match user::enter(&mut c) {
                Exit::Interrupt => {
                    interrupts += 1;
                    // SAFETY: the data page, the process's, read by its physical address.
                    let now = unsafe { core::ptr::read_volatile(counter) };
                    grew &= now > last;
                    last = now;
                }
                other => {
                    t.check(false, format_args!("spin ended: {:?}", other));
                    break;
                }
            }
        }
        t.check(grew && last > 0, format_args!("preempted {} times, counted to {}, pc {:#x}", interrupts, last, c.pc));
    }

    // 3. Faults.
    println!("3. faults");
    {
        let cases: [(&str, *const u8, u32, FaultKind, u32, u32); 11] = [
            ("load kernel DRAM", &raw const user_load, 0x4000_8000, FaultKind::Data, 0x0D, 0x4000_8000),
            ("load UART2", &raw const user_load, 0x1382_0000, FaultKind::Data, 0x0D, 0x1382_0000),
            ("load uncached alias", &raw const user_load, 0xC000_0000, FaultKind::Data, 0x0D, 0xC000_0000),
            ("load null", &raw const user_load, 0, FaultKind::Data, 0x05, 0),
            ("load a hole", &raw const user_load, HOLE_VA as u32, FaultKind::Data, 0x05, HOLE_VA as u32),
            ("store to code", &raw const user_store, CODE_VA as u32, FaultKind::Data, 0x0F, CODE_VA as u32),
            ("store kernel DRAM", &raw const user_store, 0x4000_8000, FaultKind::Data, 0x0D, 0x4000_8000),
            ("jump to kernel", &raw const user_jump, 0x4000_8000, FaultKind::Prefetch, 0x0D, 0x4000_8000),
            ("jump to data", &raw const user_jump, DATA_VA as u32, FaultKind::Prefetch, 0x0F, DATA_VA as u32),
            ("jump to a hole", &raw const user_jump, HOLE_VA as u32, FaultKind::Prefetch, 0x05, HOLE_VA as u32),
            ("mrc SCTLR", &raw const user_mrc, 0, FaultKind::Undefined, 0, 0),
        ];
        for (what, program, r1, kind, status, address) in cases {
            let pc = entry(program);
            let mut c = Context::new(pc, STACK_VA as u32);
            c.r[1] = r1;
            let exit = run(&mut c);
            let ok = match exit {
                Exit::Fault(f) if kind == FaultKind::Undefined => f.kind == kind && f.pc == pc,
                Exit::Fault(f) => {
                    let at = if kind == FaultKind::Prefetch { address } else { pc };
                    f.kind == kind && f.fault_status() == status && f.address == address && f.pc == at
                }
                _ => false,
            };
            t.check(ok, format_args!("{}: {:?}", what, exit));
        }
        let mut c = Context::new(entry(&raw const user_load), STACK_VA as u32);
        c.r[1] = CODE_VA as u32;
        let exit = run(&mut c);
        t.check(exit == Exit::Call && c.r[7] == CALL_EXIT, format_args!("load own code: {:?}", exit));

        let mut c = Context::new(entry(&raw const user_cps), STACK_VA as u32);
        let exit = run(&mut c);
        let cpsr = c.r[0];
        t.check(
            // F stays as the secure world has it (Non-secure, SCR.FW): only the mode and I count.
            exit == Exit::Call && cpsr & 0x1F == 0x10 && cpsr & 0x80 == 0,
            format_args!("cpsid / msr cpsr_c ignored: cpsr {:#x}", cpsr),
        );
        let exit = user::enter(&mut c);
        t.check(exit == Exit::Interrupt, format_args!("then interrupted all the same: {:?}", exit));
    }

    // 4. ASIDs.
    println!("4. two address spaces");
    {
        let (mut other, other_data) = make_space(2);
        let at = |d: usize| (d + 64) as *mut u32;
        let mut c1 = Context::new(entry(&raw const user_asid), STACK_VA as u32);
        let mut c2 = c1.clone();
        c1.r[1] = (DATA_VA + 64) as u32;
        c2.r[1] = (DATA_VA + 64) as u32;
        let mut wrong = 0;
        for round in 0..1000u32 {
            // SAFETY: the data pages, the processes', written by their physical addresses.
            unsafe {
                core::ptr::write_volatile(at(data), 0x10000 + round);
                core::ptr::write_volatile(at(other_data), 0x20000 + round);
            }
            space.activate();
            wrong += (run(&mut c1) != Exit::Call || c1.r[0] != 0x10000 + round) as u32;
            other.activate();
            wrong += (run(&mut c2) != Exit::Call || c2.r[0] != 0x20000 + round) as u32;
        }
        t.check(wrong == 0, format_args!("1000 rounds, each its own page at the same address: {} wrong", wrong));

        let pa = other.unmap(DATA_VA);
        let exit = run(&mut c2);
        let ok = matches!(exit, Exit::Fault(f) if f.kind == FaultKind::Data && f.fault_status() == 0x07);
        t.check(ok && pa == Some(other_data), format_args!("a live page unmapped: {:?}", exit));

        space.activate();
        let nop = entry(&raw const user_nop);
        let nop_page = nop as usize & !(PAGE_SIZE - 1);
        space.protect(nop_page, Access::READ).unwrap();
        let mut c = Context::new(nop, STACK_VA as u32);
        let exit = run(&mut c);
        let ok = matches!(exit, Exit::Fault(f) if f.kind == FaultKind::Prefetch && f.fault_status() == 0x0F);
        t.check(ok, format_args!("a live code page made not executable: {:?}", exit));
        space.protect(nop_page, Access::EXEC).unwrap();
        let exit = run(&mut c);
        t.check(exit == Exit::Call, format_args!("and executable again: {:?}", exit));

        other.activate();
        drop(other);
        let exit = run(&mut c2);
        let ok = matches!(exit, Exit::Fault(f) if f.kind == FaultKind::Prefetch);
        t.check(ok, format_args!("dropped while active: the kernel's table again: {:?}", exit));
        space.activate();
    }

    // 5. The kernel and the user window.
    println!("5. the kernel can't touch the user window");
    {
        EXPECT_ABORT.store(true, Ordering::Relaxed);
        let value: u32;
        // SAFETY: the load aborts (the domain is closed): `handle_data_abort` skips it.
        unsafe { asm!("mov {v}, #0", "ldr {v}, [{a}]", a = in(reg) DATA_VA, v = out(reg) value, options(nostack)) };
        let fs = KERNEL_DFSR.load(Ordering::Relaxed);
        let fs = (fs & 0xF) | ((fs >> 6) & 0x10);
        t.check(
            !EXPECT_ABORT.load(Ordering::Relaxed) && (fs == 0x09 || fs == 0x0B) && value == 0,
            format_args!("domain fault {:#x}", fs),
        );
    }

    // 6. A call's cost.
    println!("6. svc to the kernel and back");
    {
        let mut c = Context::new(entry(&raw const user_nop), STACK_VA as u32);
        const CALLS: u32 = 100_000;
        let (mut n, mut other) = (0, 0);
        let begin = mct.count();
        while n < CALLS {
            match user::enter(&mut c) {
                Exit::Call if c.r[7] == CALL_NOP => n += 1,
                Exit::Interrupt => {}
                _ => other += 1,
            }
        }
        let counts = mct.count() - begin;
        let ns = counts * 1_000_000_000 / soc::MCT_CLOCK_HZ as u64 / CALLS as u64;
        t.check(other == 0, format_args!("{} calls: {} ns each, there and back", CALLS, ns));
    }

    LocalTimer::this_cpu().stop();
    if t.failures == 0 {
        println!("\nuser_test: PASS");
    } else {
        println!("\nuser_test: FAIL ({} failures)", t.failures);
    }
    println!("r: restart");
    let uart = console::uart();
    loop {
        if uart.try_read_byte() == Some(b'r') {
            power::restart(BootMode::Normal);
        }
    }
}
