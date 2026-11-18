//! Exact-mode fast path for the XP4 boot ROM's PMU delay loop.
//!
//! The ROM's delay routine (0xfff03038) spins on PMCCNTR:
//!
//! ```text
//! fff03044: bl   fff008b4        ebfff61a
//! fff008b4: mrc  p15,0,r0,c9,c13,0  ee190f1d   (PMCCNTR, a board instruction)
//! fff008b8: bx   lr              e12fff1e
//! fff03048: cmp  r0, r4          e1500004
//! fff0304c: bls  fff03044        9afffffc
//! ```
//!
//! On the per-instruction hook every PMCCNTR read is performed by the board
//! (`special` -> PMU profile), which redirects past it and stops the engine,
//! so each 5-instruction iteration is one scheduler slice and one engine run
//! (~20M of them for the card power wait). Here, at the scheduler, each such
//! slice is credited in closed form instead: the same five instruction
//! entries (instruction and tick accounting, per-core trace), the same
//! PMCCNTR value (the profile's counter at the MRC's entry tick), the same
//! registers and flags. A slice is only credited when the hook would do
//! nothing else in it: one runnable core, every word verified, no device or
//! timer deadline before the slice's last tick, no deliverable IRQ, no
//! observer, recorder, guard, discovery, pending maintenance or dirty code.
//! Anything else runs the engine as before. `FUJIMOD_XP4_EXACT_LOOPS=0`
//! disables it.
use super::*;

const MRC: u64 = 0xfff0_08b4;
const BX: u64 = 0xfff0_08b8;
const CMP: u64 = 0xfff0_3048;
const BLS: u64 = 0xfff0_304c;
const BL: u64 = 0xfff0_3044;
/// One slice from the PC after a performed PMCCNTR read: bx, cmp, bls
/// (taken), bl, mrc.
const SLICE: [(u64, u32); 5] = [
    (BX, 0xe12f_ff1e),
    (CMP, 0xe150_0004),
    (BLS, 0x9aff_fffc),
    (BL, 0xebff_f61a),
    (MRC, 0xee19_0f1d),
];

pub(super) fn enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("FUJIMOD_XP4_EXACT_LOOPS").is_none_or(|v| v != "0"))
}

impl Session {
    /// Credits whole PMU-delay slices of `core` (the only runnable core) up
    /// to the window's `target` / `until`. Returns whether any was credited;
    /// the scheduler then re-checks its window as after any slice.
    pub(super) fn exact_rom_loops(
        &self,
        core: usize,
        quantum: usize,
        target: u64,
        until: Option<u64>,
    ) -> Result<bool, String> {
        let c = &*self.inner;
        if c.counted.get() || !enabled() || c.reg(core, arm::PC)? as u64 != BX {
            return Ok(false);
        }
        let state = unsafe { &*c.state.get() };
        if state.failure.is_some() || state.discovery.enabled || state.driver_guard.is_some()
            || state.recorder.is_some() || state.memory_watch.is_some() || state.pc_trace.is_some()
            || !state.callee_stubs.is_empty() || state.cache_dirty || state.remap_pending
            || state.redirected.is_some() || state.counted_core.is_some()
            || state.waiting.iter().enumerate().any(|(other, w)| other != core && *w == 0)
            || quantum < SLICE.len()
        {
            return Ok(false);
        }
        let Some(pmu) = state.pmu.get(core).and_then(Option::as_ref) else {
            return Ok(false);
        };
        let cpsr = c.reg(core, arm::CPSR)?;
        if cpsr & 0x20 != 0 || c.reg(core, arm::CORE[14])? as u64 != CMP {
            return Ok(false);
        }
        if state.gic.next_irq(core).is_some() && cpsr & 0x80 == 0 {
            return Ok(false);
        }
        for &(address, word) in &SLICE {
            let key = (address as u32 >> 2) & 0xffff;
            if state.observe_filter[(key >> 6) as usize] & (1 << (key & 63)) != 0
                || c.word(core, address)? != word
            {
                return Ok(false);
            }
        }
        if c.maintenance.ready(&c.cpus[..]).is_err() {
            return Ok(false);
        }
        let r4 = c.reg(core, arm::CORE[4])?;
        let mut r0 = c.reg(core, arm::CORE[0])?;
        let rate = c.instruction_rate.get();
        let mut ticks = state.ticks;
        let mut phase = state.tick_phase;
        let mut instructions = state.instructions;
        let mut slices = 0u64;
        let mut last_cmp = None;
        loop {
            // The bls must be taken (r0 <= r4), as the slice's fifth entry is the next MRC.
            if r0 > r4 || instructions >= target || until.is_some_and(|at| ticks >= at) {
                break;
            }
            let mut room = target - instructions;
            if let Some(at) = until {
                room = room.min(rate.budget(ticks, phase, at)?);
            }
            if room.min(quantum as u64) < SLICE.len() as u64 {
                break;
            }
            // `due()` runs before each entry and after the run: the slice's
            // last tick must precede every device and timer deadline.
            let device = (state.devices.is_some()).then_some(state.device_scan_at);
            let timer = state.timer.as_ref().and_then(|t| t.next_event_tick(ticks));
            let bound = device.into_iter().chain(timer).min().unwrap_or(u64::MAX);
            let (mut t, mut p) = (ticks, phase);
            for _ in 0..SLICE.len() {
                let (dt, np) = rate.advance_phase(p, 1)?;
                t = t.checked_add(dt as u64).ok_or("A7 guest time overflow")?;
                p = np;
            }
            if t >= bound {
                break;
            }
            last_cmp = Some(r0);
            r0 = pmu.counter_at(t);
            ticks = t;
            phase = p;
            instructions += SLICE.len() as u64;
            slices += 1;
        }
        if slices == 0 {
            return Ok(false);
        }
        let n = SLICE.len() as u64 * slices;
        let state = unsafe { &mut *c.state.get() };
        state.instructions = instructions;
        state.ticks = ticks;
        state.tick_phase = phase;
        state.per_core[core] += n;
        state.waiting[core] = 0;
        let trace = &mut state.recent[core];
        let keep = (n as usize).min(32);
        for index in (n as usize - keep)..n as usize {
            if trace.len() == 32 {
                trace.pop_front();
            }
            let (address, word) = SLICE[index % SLICE.len()];
            trace.push_back((address as u32, word));
        }
        let before = last_cmp.expect("a credited slice compares");
        let result = before.wrapping_sub(r4);
        let flags = (result & 0x8000_0000)
            | u32::from(result == 0) << 30
            | u32::from(before >= r4) << 29
            | (((before ^ r4) & (before ^ result)) >> 31) << 28;
        c.write_reg(core, arm::CPSR, (cpsr & 0x0fff_ffff) | flags)?;
        c.write_reg(core, arm::CORE[0], r0)?;
        self.next_core.set((core + 1) % c.cpus.len());
        crate::perfstat::add(&crate::perfstat::EXACT_LOOP_SLICES, slices);
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// Exact-mode SD status polls of the ROM start (boot ROM 0xfff02c0c, the
// card's ffinit 0xfff120a0). These do not stop the engine; each slice runs
// its whole budget through the per-instruction hook, ~3 us per 6-instruction
// iteration. `exact_poll_slice` runs one scheduler slice of such a loop
// itself: every MMIO read goes through the board's own `access` (the device
// model, deadlines, flash/SD log exactly as the engine's callback), every
// other instruction is credited as the hook credits it when it has nothing
// else to do (the loop's words are verified, none is observed, special or
// guarded). Before each entry where the hook could act (a device or timer
// deadline reached, a deliverable IRQ) or once the loop exits, the slice's
// remaining budget goes to the engine as before; the split is invisible
// because `due()` is idempotent at one tick and no code is dirty at it (a
// dirty cache ends the slice exactly as the hook's redirect would).

#[derive(Clone, Copy)]
enum Op {
    /// ldr rd, [rn, #imm] from an MMIO page.
    LdrMmio { rd: usize, rn: usize, imm: u32 },
    /// tst/ands rn, #imm (rotation 0: C kept), optional destination.
    TstImm { rn: usize, imm: u32, rd: Option<usize> },
    /// tst rn, rm (LSL #0: C kept).
    TstReg { rn: usize, rm: usize },
    /// and rd, rn, #imm (no flags).
    AndImm { rd: usize, rn: usize, imm: u32 },
    /// cmp rn, #imm.
    CmpImm { rn: usize, imm: u32 },
    /// subs rd, rn, #imm.
    SubsImm { rd: usize, rn: usize, imm: u32 },
    /// b<cond> target (cond 0 eq, 1 ne).
    Branch { ne: bool, target: u32 },
}

struct PollLoop {
    name: &'static str,
    body: &'static [(u32, u32, Op)],
}

const POLLS: [PollLoop; 2] = [
    PollLoop {
        name: "rom-sd-status",
        body: &[
            (0xfff0_2c0c, 0xe596_4030, Op::LdrMmio { rd: 4, rn: 6, imm: 0x30 }),
            (0xfff0_2c10, 0xe314_0902, Op::TstImm { rn: 4, imm: 0x8000, rd: None }),
            (0xfff0_2c14, 0x0a00_000a, Op::Branch { ne: false, target: 0xfff0_2c44 }),
            (0xfff0_2c44, 0xe204_4001, Op::AndImm { rd: 4, rn: 4, imm: 1 }),
            (0xfff0_2c48, 0xe354_0000, Op::CmpImm { rn: 4, imm: 0 }),
            (0xfff0_2c4c, 0x0aff_ffee, Op::Branch { ne: false, target: 0xfff0_2c0c }),
        ],
    },
    PollLoop {
        name: "ffinit-sd-status",
        body: &[
            (0xfff1_20a0, 0xe591_c000, Op::LdrMmio { rd: 12, rn: 1, imm: 0 }),
            (0xfff1_20a4, 0xe21c_3902, Op::TstImm { rn: 12, imm: 0x8000, rd: Some(3) }),
            (0xfff1_20a8, 0x1a00_0005, Op::Branch { ne: true, target: 0xfff1_20c4 }),
            (0xfff1_20ac, 0xe11c_0000, Op::TstReg { rn: 12, rm: 0 }),
            (0xfff1_20b0, 0x1a00_0005, Op::Branch { ne: true, target: 0xfff1_20cc }),
            (0xfff1_20b4, 0xe252_2001, Op::SubsImm { rd: 2, rn: 2, imm: 1 }),
            (0xfff1_20b8, 0x1aff_fff8, Op::Branch { ne: true, target: 0xfff1_20a0 }),
        ],
    },
];

const N: u32 = 1 << 31;
const Z: u32 = 1 << 30;
const C: u32 = 1 << 29;
const V: u32 = 1 << 28;

impl Session {
    /// Runs one exact scheduler slice of `budget` entries for `core` when its
    /// PC is in a known SD poll loop. Returns false (nothing done) otherwise.
    pub(super) fn exact_poll_slice(&self, core: usize, budget: usize) -> Result<bool, String> {
        let c = &*self.inner;
        if c.counted.get() || !enabled() || budget == 0 {
            return Ok(false);
        }
        let pc = c.reg(core, arm::PC)?;
        let Some(poll) = POLLS.iter().find(|p| p.body.iter().any(|(a, _, _)| *a == pc)) else {
            return Ok(false);
        };
        let state = unsafe { &*c.state.get() };
        if state.failure.is_some() || state.discovery.enabled || state.driver_guard.is_some()
            || state.recorder.is_some() || state.memory_watch.is_some() || state.pc_trace.is_some()
            || !state.callee_stubs.is_empty() || state.cache_dirty || state.remap_pending
            || state.redirected.is_some() || state.counted_core.is_some()
        {
            return Ok(false);
        }
        let mut cpsr = c.reg(core, arm::CPSR)?;
        if cpsr & 0x20 != 0 {
            return Ok(false);
        }
        for &(address, word, _) in poll.body {
            let key = (address >> 2) & 0xffff;
            if state.observe_filter[(key >> 6) as usize] & (1 << (key & 63)) != 0
                || c.word(core, u64::from(address))? != word
            {
                return Ok(false);
            }
        }
        // The polled register's page must already be an MMIO page.
        let mut regs = [0u32; 16];
        for (index, &(_, _, op)) in poll.body.iter().enumerate() {
            if let Op::LdrMmio { rn, imm, .. } = op {
                let base = c.reg(core, arm::CORE[rn])?;
                let page = u64::from(base.wrapping_add(imm)) & !0xfff;
                if !state.pages.contains_key(&page) || state.xip.contains_key(&page) {
                    return Ok(false);
                }
                let _ = index;
            }
        }
        if c.maintenance.ready(&c.cpus[..]).is_err() {
            return Ok(false);
        }
        for (r, value) in regs.iter_mut().enumerate().take(15) {
            *value = c.reg(core, arm::CORE[r])?;
        }
        let used: u32 = poll.body.iter().fold(0, |m, &(_, _, op)| m | match op {
            Op::LdrMmio { rd, rn, .. } => 1 << rd | 1 << rn,
            Op::TstImm { rn, rd, .. } => 1 << rn | rd.map_or(0, |d| 1 << d),
            Op::TstReg { rn, rm } => 1 << rn | 1 << rm,
            Op::AndImm { rd, rn, .. } | Op::SubsImm { rd, rn, .. } => 1 << rd | 1 << rn,
            Op::CmpImm { rn, .. } => 1 << rn,
            Op::Branch { .. } => 0,
        });
        // Pre-run steps of `run_inner`.
        c.flush_dma()?;
        c.refresh_xip()?;
        let rate = c.instruction_rate.get();
        let mut position = poll.body.iter().position(|(a, _, _)| *a == pc).unwrap();
        let mut left = budget as u64;
        let irq_masked = cpsr & 0x80 != 0;
        let mut credited = 0u64;
        let sync = |regs: &[u32; 16], cpsr: u32, pc: u32| -> Result<(), String> {
            for r in 0..15 {
                if used & (1 << r) != 0 {
                    c.write_reg(core, arm::CORE[r], regs[r])?;
                }
            }
            c.write_reg(core, arm::CPSR, cpsr)?;
            c.write_reg(core, arm::PC, pc)
        };
        let mut check_irq = true;
        let mut next_pc;
        loop {
            let (address, word, op) = poll.body[position];
            // The hook's prologue would act here: hand over.
            let state = unsafe { &mut *c.state.get() };
            let device = state.devices.is_some().then_some(state.device_scan_at);
            let timer = state.timer.as_ref().and_then(|t| t.next_event_tick(state.ticks));
            let due = device.into_iter().chain(timer).any(|at| at <= state.ticks);
            let irq = check_irq && !irq_masked && state.gic.next_irq(core).is_some();
            check_irq = false;
            if due || irq || state.remap_pending || state.cache_dirty {
                next_pc = address;
                break;
            }
            // Entry accounting, as the hook does it.
            state.instructions += 1;
            let (ticks, phase) = rate.advance_phase(state.tick_phase, 1)?;
            state.ticks = state.ticks.checked_add(ticks as u64).ok_or("A7 guest time overflow")?;
            state.tick_phase = phase;
            state.per_core[core] += 1;
            state.waiting[core] = 0;
            let trace = &mut state.recent[core];
            if trace.len() == 32 {
                trace.pop_front();
            }
            trace.push_back((address, word));
            credited += 1;
            left -= 1;
            next_pc = address.wrapping_add(4);
            match op {
                Op::LdrMmio { rd, rn, imm } => {
                    let target = u64::from(regs[rn].wrapping_add(imm));
                    let page = target & !0xfff;
                    let hook = {
                        let state = unsafe { &*c.state.get() };
                        let Some(hooks) = state.pages.get(&page) else {
                            return Err(format!("Poll fast path lost MMIO page {page:#x}"));
                        };
                        (&*hooks[core] as *const MmioHook).cast_mut().cast::<c_void>()
                    };
                    // The callback reads PC and LR (flash/SD log, hot sites): the engine's view.
                    c.write_reg(core, arm::PC, address)?;
                    let value = access(target - page, 4, false, 0, hook);
                    c.healthy()?;
                    regs[rd] = value as u32;
                    check_irq = true;
                }
                Op::TstImm { rn, imm, rd } => {
                    let result = regs[rn] & imm;
                    if let Some(rd) = rd {
                        regs[rd] = result;
                    }
                    cpsr = (cpsr & !(N | Z)) | (result & N) | u32::from(result == 0) << 30;
                }
                Op::TstReg { rn, rm } => {
                    let result = regs[rn] & regs[rm];
                    cpsr = (cpsr & !(N | Z)) | (result & N) | u32::from(result == 0) << 30;
                }
                Op::AndImm { rd, rn, imm } => regs[rd] = regs[rn] & imm,
                Op::CmpImm { rn, imm } | Op::SubsImm { rn, imm, .. } => {
                    let a = regs[rn];
                    let result = a.wrapping_sub(imm);
                    let overflow = ((a ^ imm) & (a ^ result)) >> 31;
                    cpsr = (cpsr & !(N | Z | C | V)) | (result & N) | u32::from(result == 0) << 30
                        | u32::from(a >= imm) << 29 | overflow << 28;
                    if let Op::SubsImm { rd, .. } = op {
                        regs[rd] = result;
                    }
                }
                Op::Branch { ne, target } => {
                    if (cpsr & Z == 0) == ne {
                        next_pc = target;
                    }
                }
            }
            match poll.body.iter().position(|(a, _, _)| *a == next_pc) {
                Some(p) if left > 0 => position = p,
                _ => break,
            }
        }
        if credited == 0 {
            return Ok(false);
        }
        sync(&regs, cpsr, next_pc)?;
        crate::perfstat::add(&crate::perfstat::EXACT_LOOP_SLICES, 1);
        let _ = poll.name;
        if left > 0 {
            // Hand the rest of the slice to the engine, at a boundary where
            // the hook's own prologue runs next (its `due()` repeats ours).
            c.due();
            c.healthy()?;
            let state = unsafe { &*c.state.get() };
            if !state.cache_dirty {
                return self.run(core, left as usize).map(|()| true);
            }
            // A dirty cache: the hook redirects here and the slice ends.
            unsafe { (*c.state.get()).redirected = None };
        }
        // Post-run steps of `run_inner`.
        c.due();
        c.healthy()?;
        c.flush_dma()?;
        let state = unsafe { &mut *c.state.get() };
        state.discovery.settle_trials(core, state.per_core[core]);
        Ok(true)
    }
}
