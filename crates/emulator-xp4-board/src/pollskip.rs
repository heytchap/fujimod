//! Exact poll fast-forward for counted runs (`FUJIMOD_XP4_POLLSKIP=0` turns it
//! off; it is never active on the per-instruction hook).
//!
//! A poll loop re-reads one device register until the device changes it. When
//! the device model can state that the register reads the same value, with no
//! side effect, until a known tick (`Device::stable_read`), every iteration
//! before that tick repeats the last one exactly, and the board may account
//! them in closed form instead of running them. The proof is built at run time
//! from what the engine executed, with no firmware addresses:
//! 1. detect: two consecutive device accesses of a core are the same modeled
//!    read (address, width, value) from the same PC, 1..=256 instructions
//!    apart; the run is cut right after the second (an internal run boundary,
//!    invisible to the scheduler, see `counted.rs`);
//! 2. verify: snapshot r0-r15 and CPSR, run exactly one period (in pieces of at
//!    most 31 instructions, so the per-core trace holds each), and require the
//!    same registers and exactly one device access (the same read). Then
//!    replay the next iteration in `pollsim` from those registers over current
//!    memory: it must follow the same instruction path, end in the same
//!    registers, load the device once, and every store must write the value
//!    already in memory (only a small A32 subset is accepted; no coprocessor,
//!    exclusive, board instruction, SVC or exception return; ARM state). The
//!    next iteration then changes neither registers nor memory: a fixed point,
//!    so every further iteration is identical while its read is;
//! 3. skip: advance m whole periods, where every skipped read falls before the
//!    stable tick (and any scheduled device event), and the last skipped
//!    instruction stays strictly before the run limit the engine would use
//!    (slice budget, next device scan, private-timer event). No IRQ is pending
//!    for the core and no other core is waking, so nothing that could act
//!    between instructions is skipped. Guest time, instruction and per-core
//!    counts, the per-core trace and the device scan tick are left exactly as
//!    the m iterations would leave them; the registers already are.
//! The remaining instructions up to the limit, and the read that sees the
//! change, run normally.
use super::*;
use std::collections::HashMap;

pub(super) fn requested() -> bool {
    std::env::var_os("FUJIMOD_XP4_POLLSKIP").is_none_or(|v| v != "0")
}
fn logging() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("FUJIMOD_XP4_POLLSKIP_LOG").is_some_and(|v| v != "0"))
}

/// Longest period proven.
const MAX_PERIOD: u64 = 256;
/// Verifying runs are cut into pieces the 32-entry per-core trace holds.
const PIECE: u64 = 31;
/// A candidate is armed only with this many periods left in its slice (one
/// verifies, the rest can be skipped).
const MIN_SLICE_PERIODS: u64 = 6;
/// Candidates of a (PC, period) that failed verification are ignored for
/// 2^fails occurrences, at most 2^12.
const MAX_BACKOFF: u32 = 12;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) struct DeviceRead {
    address: u64,
    size: u32,
    value: u64,
}
struct Verify {
    pc: u32,
    instructions: u64,
    accesses: u64,
    period: u64,
    read: DeviceRead,
    registers: [u32; 17],
    seen: u64,
    body: Vec<(u32, u32)>,
}
#[derive(Default)]
struct CorePoll {
    accesses: u64,
    last: Option<DeviceRead>,
    prev: Option<(u32, u64, u64, DeviceRead)>,
    armed: Option<(u32, u64, u64, DeviceRead)>,
    verify: Option<Verify>,
    quiet_until: u64,
    /// Instruction count at which the current scheduler slice ends.
    slice_end: u64,
    /// Whole quanta the scheduler would hand this core after the current
    /// slice if nothing changes (it is the only runnable core), and the
    /// quantum: a proven window may span them (`Cluster::set_poll_extension`).
    extension: u64,
    quantum: u64,
    backoff: HashMap<(u32, u64, u64), (u32, u64)>,
    /// The last proven loop state (PC of the read, registers right after it,
    /// period, read): a later boundary at exactly this state re-verifies it
    /// directly (one period) instead of detecting it again.
    proven: Option<(u32, [u32; 17], u64, DeviceRead)>,
}
#[derive(Default)]
pub(super) struct Polls {
    on: bool,
    cores: Vec<CorePoll>,
    armed: u64,
    failed: u64,
    skips: u64,
    skipped: u64,
    reentries: u64,
    spanned: u64,
    logged: BTreeSet<(u32, u64, u32)>,
    notes: BTreeMap<&'static str, u64>,
}
/// Diagnostics (`FUJIMOD_XP4_POLLSKIP_LOG=1`): why candidates stop.
fn note(polls: &mut Polls, why: &'static str, detail: impl FnOnce() -> String) {
    if !logging() {
        return;
    }
    let count = polls.notes.entry(why).or_insert(0);
    *count += 1;
    if *count <= 3 || count.is_power_of_two() {
        eprintln!("POLLSKIP note {why} #{count} {}", detail());
    }
}
impl Polls {
    /// Active in counted runs only: its hooks are called from counted
    /// execution alone (a boot-ROM start switches to counted at the handoff).
    pub(super) fn new(cores: usize) -> Self {
        Self {
            on: requested(),
            cores: (0..cores).map(|_| CorePoll::default()).collect(),
            ..Self::default()
        }
    }
    pub(super) fn line(&self) -> String {
        format!(
            "pollskip(on={} armed={} reentries={} failed={} skips={} skipped_instructions={} spanned_slices={} notes={:?})",
            self.on, self.armed, self.reentries, self.failed, self.skips, self.skipped, self.spanned, self.notes
        )
    }
    /// Every MMIO access reaches `Cluster::device_access` first: count it per
    /// core and keep it when it was a modeled read.
    pub(super) fn accessed(
        &mut self,
        core: usize,
        address: u64,
        size: u32,
        write: bool,
        result: &Result<Option<(u64, bool)>, String>,
    ) {
        if !self.on {
            return;
        }
        let p = &mut self.cores[core];
        p.accesses += 1;
        p.last = match result {
            Ok(Some((value, false))) if !write => Some(DeviceRead {
                address,
                size,
                value: *value,
            }),
            _ => None,
        };
    }
    fn fail(&mut self, core: usize, pc: u32, period: u64, read: u64) {
        self.failed += 1;
        self.cores[core].proven = None;
        let entry = self.cores[core].backoff.entry((pc, period, read)).or_insert((0, 0));
        entry.0 = (entry.0 + 1).min(MAX_BACKOFF);
        entry.1 = 1 << entry.0;
    }
}

/// Board instructions and exclusives never belong to a proven body.
fn plain(word: u32) -> bool {
    !(fujimod_emulator_cpu::armv7a::framework_instruction(word)
        || word & 0x0f90_0fff == 0x0190_0f9f
        || word & 0x0f90_0ff0 == 0x0180_0f90)
}

/// `pollsim` memory: DRAM through the core's current translation, plus the one
/// polled device read.
struct PollMemory<'a> {
    c: &'a Cluster,
    core: usize,
    read: DeviceRead,
    device_reads: u32,
}
impl pollsim::Memory for PollMemory<'_> {
    fn load(&mut self, address: u32, size: u32) -> Option<u32> {
        let physical = self.c.cpus[self.core].translate(u64::from(address), Access::Read).ok()?;
        if let Some(value) = self.c.poll_ram(physical, size) {
            return Some(value);
        }
        if physical == self.read.address && size == self.read.size {
            self.device_reads += 1;
            return Some(self.read.value as u32);
        }
        None
    }
    fn store_same(&mut self, address: u32, size: u32, value: u32) -> bool {
        self.c.cpus[self.core]
            .translate(u64::from(address), Access::Write)
            .is_ok_and(|physical| self.c.poll_ram(physical, size) == Some(value))
    }
}

impl Cluster {
    /// After a counted device access: `true` cuts the run right after this
    /// instruction to verify a poll candidate.
    pub(super) fn poll_after_access(&self, core: usize) -> Result<bool, String> {
        let state = unsafe { &mut *self.state.get() };
        let polls = &mut state.poll;
        if !polls.on {
            return Ok(false);
        }
        let p = &mut polls.cores[core];
        let Some(read) = p.last.take() else {
            p.prev = None;
            return Ok(false);
        };
        let pc = self.reg(core, arm::PC)?;
        let instructions = state.instructions;
        let Some((prev_pc, prev_instructions, prev_accesses, prev_read)) =
            p.prev.replace((pc, instructions, p.accesses, read))
        else {
            return Ok(false);
        };
        if prev_read != read
            || prev_accesses + 1 != p.accesses
            || instructions < p.quiet_until
            || p.armed.is_some()
            || p.verify.is_some()
        {
            return Ok(false);
        }
        let period = instructions.wrapping_sub(prev_instructions);
        if prev_pc != pc {
            note(polls, "repeat-read-other-pc", || {
                format!("read={:#x} pc={prev_pc:#x}->{pc:#x} period={period}", read.address)
            });
            return Ok(false);
        }
        if !(1..=MAX_PERIOD).contains(&period) {
            note(polls, "repeat-read-long-period", || {
                format!("read={:#x} pc={pc:#x} period={period}", read.address)
            });
            return Ok(false);
        }
        let p = &mut polls.cores[core];
        // Too little of the slice left to verify and still skip some periods.
        if (p.slice_end + p.extension).saturating_sub(instructions) < MIN_SLICE_PERIODS * period {
            return Ok(false);
        }
        if let Some(entry) = p.backoff.get_mut(&(pc, period, read.address))
            && entry.1 > 0
        {
            entry.1 -= 1;
            return Ok(false);
        }
        p.armed = Some((pc, instructions, period, read));
        polls.armed += 1;
        note(polls, "armed", || format!("read={:#x} pc={pc:#x} period={period}", read.address));
        Ok(true)
    }
    /// A counted slice starts: candidates never span slices.
    pub(super) fn poll_reset(&self, core: usize, budget: u64) {
        let state = unsafe { &mut *self.state.get() };
        let end = state.instructions.saturating_add(budget);
        if let Some(p) = state.poll.cores.get_mut(core) {
            p.armed = None;
            p.verify = None;
            p.slice_end = end;
        }
    }
    /// The scheduler (`run_slices`): `extra` instructions in whole `quantum`s
    /// would follow the next slice of `core` unchanged, because it is the only
    /// runnable core; zero after the slice.
    pub(crate) fn set_poll_extension(&self, core: usize, extra: u64, quantum: u64) {
        let state = unsafe { &mut *self.state.get() };
        if let Some(p) = state.poll.cores.get_mut(core) {
            p.extension = extra;
            p.quantum = quantum;
        }
    }
    /// `size` bytes of DRAM at a physical address (the low boot window and
    /// other windows excluded), little-endian.
    fn poll_ram(&self, physical: u64, size: u32) -> Option<u32> {
        let low = unsafe { (*self.state.get()).low_alias }
            .map_or(0, |index| self.memory[index].data.len() as u64);
        let length = self.ram.len() as u64;
        let offset = if physical >= low && physical + u64::from(size) <= length {
            physical
        } else {
            let alias = self.dram_alias?;
            let offset = physical.checked_sub(alias)?;
            (offset + u64::from(size) <= length).then_some(offset)?
        };
        let mut bytes = [0u8; 4];
        unsafe {
            std::ptr::copy_nonoverlapping(
                self.ram.as_ptr().add(offset as usize),
                bytes.as_mut_ptr(),
                size.min(4) as usize,
            );
        }
        Some(u32::from_le_bytes(bytes))
    }
    fn poll_registers(&self, core: usize) -> Result<[u32; 17], String> {
        let mut registers = [0; 17];
        for (r, value) in registers.iter_mut().take(16).enumerate() {
            *value = self.reg(core, arm::CORE[r])?;
        }
        registers[16] = self.reg(core, arm::CPSR)?;
        Ok(registers)
    }
    /// Observers or tools that must see every instruction or access.
    fn poll_observed(&self, core: usize, read: DeviceRead) -> bool {
        let state = unsafe { &*self.state.get() };
        state.driver_guard.is_some()
            || state.recorder.is_some()
            || state.memory_watch.is_some()
            || state.pc_trace.is_some()
            || !state.return_requests[core].is_empty()
            || (flashlog::enabled() && flashlog::covers(read.address))
    }
    /// At a counted boundary, before the next engine run: `Some(n)` caps that
    /// run at `n` instructions (the verifying period). May advance the core
    /// over proven iterations, reducing `remaining`.
    pub(super) fn poll_boundary(&self, core: usize, remaining: &mut u64) -> Result<Option<u64>, String> {
        let state = unsafe { &mut *self.state.get() };
        if !state.poll.on {
            return Ok(None);
        }
        let instructions = state.instructions;
        let p = &state.poll.cores[core];
        if p.armed.is_none()
            && p.verify.is_none()
            && let Some((pc, registers, period, read)) = p.proven
            && MIN_SLICE_PERIODS * period <= *remaining + p.extension
            && self.reg(core, arm::PC)? == registers[15]
            && self.poll_registers(core)? == registers
        {
            state.poll.cores[core].armed = Some((pc, instructions, period, read));
            state.poll.reentries += 1;
        }
        if let Some((pc, at, period, read)) = state.poll.cores[core].armed.take() {
            if at != instructions || period > *remaining {
                note(&mut state.poll, "armed-moved", || format!("pc={pc:#x} at={at} now={instructions}"));
                return Ok(None);
            }
            if self.poll_observed(core, read) {
                let flags = (
                    state.driver_guard.is_some(),
                    state.recorder.is_some(),
                    state.memory_watch.is_some(),
                    state.pc_trace.is_some(),
                    !state.return_requests[core].is_empty(),
                );
                note(&mut state.poll, "armed-observed", || format!("pc={pc:#x} guard,recorder,watch,trace,returns={flags:?}"));
                return Ok(None);
            }
            let registers = self.poll_registers(core)?;
            // ARM state, little-endian, not Jazelle.
            if registers[16] & ((1 << 5) | (1 << 9) | (1 << 24)) != 0 {
                note(&mut state.poll, "armed-cpsr", || format!("pc={pc:#x} cpsr={:#x}", registers[16]));
                return Ok(None);
            }
            let p = &mut state.poll.cores[core];
            p.verify = Some(Verify {
                pc,
                instructions,
                accesses: p.accesses,
                period,
                read,
                registers,
                seen: instructions,
                body: Vec::with_capacity(period as usize),
            });
            return Ok(Some(period.min(PIECE)));
        }
        let Some(mut v) = state.poll.cores[core].verify.take() else {
            return Ok(None);
        };
        // The verifying runs enter one period in pieces of at most PIECE
        // instructions (the trace keeps 32), ending in the same read and with no
        // other device access; anything else (a yield, an exception) drops it.
        let end = v.instructions + v.period;
        let delta = instructions.wrapping_sub(v.seen);
        let p = &state.poll.cores[core];
        let accesses = p.accesses - v.accesses;
        let done = instructions == end;
        if instructions <= v.seen
            || instructions > end
            || delta > 32
            || state.recent[core].len() < delta as usize
            || accesses != u64::from(done)
            || (done && p.prev != Some((v.pc, instructions, p.accesses, v.read)))
        {
            let detail = format!(
                "pc={:#x} period={} entered={} accesses={accesses} prev={:x?}",
                v.pc, v.period, instructions.wrapping_sub(v.instructions), p.prev
            );
            note(&mut state.poll, "verify-run-differs", || detail);
            return Ok(None);
        }
        let trace = &state.recent[core];
        let piece = trace.iter().skip(trace.len() - delta as usize).copied();
        v.body.extend(piece);
        v.seen = instructions;
        let structural = |body: &[(u32, u32)]| {
            body.iter().all(|&(address, word)| {
                address & 3 == 0
                    && plain(word)
                    && !state.observed[core].contains(&address)
                    && !state.pc_observers[core].contains(&u64::from(address))
            })
        };
        if !done {
            if !structural(&v.body) {
                let body = v.body.clone();
                note(&mut state.poll, "verify-body", || format!("pc={:#x} body={body:x?}", v.pc));
                state.poll.fail(core, v.pc, v.period, v.read.address);
                return Ok(None);
            }
            let cap = (end - instructions).min(PIECE);
            if cap > *remaining {
                return Ok(None);
            }
            state.poll.cores[core].verify = Some(v);
            return Ok(Some(cap));
        }
        let body = std::mem::take(&mut v.body);
        if body.last().map(|e| e.0) != Some(v.pc) || !structural(&body) {
            note(&mut state.poll, "verify-body", || format!("pc={:#x} body={body:x?}", v.pc));
            state.poll.fail(core, v.pc, v.period, v.read.address);
            return Ok(None);
        }
        let registers = self.poll_registers(core)?;
        if registers != v.registers {
            note(&mut state.poll, "verify-registers", || {
                let changed: Vec<_> = (0..17)
                    .filter(|&r| registers[r] != v.registers[r])
                    .map(|r| (r, v.registers[r], registers[r]))
                    .collect();
                format!("pc={:#x} read={:#x} changed={changed:x?}", v.pc, v.read.address)
            });
            state.poll.fail(core, v.pc, v.period, v.read.address);
            return Ok(None);
        }
        // Replay the next iteration over current memory: the same path, the
        // same registers, one device load (the polled one), every store a no-op.
        let mut memory = PollMemory { c: self, core, read: v.read, device_reads: 0 };
        let mut sim = pollsim::Sim { r: [0; 16], cpsr: registers[16] };
        sim.r.copy_from_slice(&registers[..16]);
        let failed_at = body
            .iter()
            .position(|&(address, word)| sim.step(address, word, &mut memory).is_none());
        let replayed = failed_at.is_none();
        if !replayed || sim.r[..] != registers[..16] || sim.cpsr != registers[16] || memory.device_reads != 1 {
            let reads = memory.device_reads;
            note(&mut state.poll, "verify-replay", || {
                format!(
                    "pc={:#x} read={:#x} failed_at={:x?} device_reads={reads}",
                    v.pc, v.read.address, failed_at.map(|i| body[i])
                )
            });
            state.poll.fail(core, v.pc, v.period, v.read.address);
            return Ok(None);
        }
        // Nothing may act between the instructions skipped: no unmasked IRQ
        // for this core, no other core waking, no failure or flush owed. A
        // masked pending IRQ stops neither the engine nor `after_access`, and
        // the proven body cannot unmask it (CPSR is part of the fixed point and
        // the replay accepts no instruction that writes it).
        let wakes = (0..self.cpus.len())
            .any(|c| c != core && state.waiting[c] != 0 && state.gic.next_irq(c).is_some());
        let unmasked = state.gic.next_irq(core).is_some() && registers[16] & 0x80 == 0;
        if wakes || unmasked || state.cache_dirty || state.failure.is_some() {
            note(&mut state.poll, "verify-pending-work", || format!("pc={:#x} wakes={wakes}", v.pc));
            return Ok(None);
        }
        let now = state.ticks;
        let phase = state.tick_phase;
        let Some((value, until)) = state
            .devices
            .as_ref()
            .and_then(|d| d.stable_read(v.read.address, v.read.size, now))
        else {
            let owner = state.devices.as_ref().and_then(|d| d.owner_name(v.read.address, v.read.size));
            note(&mut state.poll, "verify-unstable-device", || {
                format!("pc={:#x} read={:#x} owner={owner:?} body={:x?}", v.pc, v.read.address,
                    body.iter().map(|e| e.0).collect::<Vec<_>>())
            });
            state.poll.fail(core, v.pc, v.period, v.read.address);
            return Ok(None);
        };
        if value != v.read.value {
            note(&mut state.poll, "verify-value-moved", || format!("pc={:#x}", v.pc));
            return Ok(None);
        }
        // Past the slice end only into whole quanta this core would run next
        // anyway; discovery settles poll trials per slice, so not with it.
        // The scheduler granted the following quanta when this core was alone;
        // another core made runnable since (by `due()` at a boundary of this
        // slice) takes the next slice, so then stay inside this one.
        let alone = state.waiting.iter().enumerate().all(|(c, w)| c == core || *w != 0);
        let p = &state.poll.cores[core];
        let extension = if state.discovery.enabled || p.quantum == 0 || !alone { 0 } else { p.extension };
        let quantum = p.quantum;
        let limit = (*remaining + extension).min(self.room()?.max(1));
        let rate = self.instruction_rate.get();
        // Skipped read j sits at entry j*k from here; it must be accounted
        // before `until`, and the last skipped entry before the run limit.
        let before_until = rate.budget(now, phase, until)?.saturating_sub(1);
        let mut m = (limit - 1).min(before_until) / v.period;
        while m > 0 {
            let (ticks, _) = rate.advance_phase(phase, m * v.period)?;
            if (now as u128) + ticks < until as u128 {
                break;
            }
            m -= 1;
        }
        let p = &mut state.poll.cores[core];
        p.proven = Some((v.pc, v.registers, v.period, v.read));
        if m == 0 {
            p.quiet_until = instructions + limit;
            note(&mut state.poll, "window-too-short", || format!("pc={:#x} limit={limit} until-now={}", v.pc, until.saturating_sub(now)));
            return Ok(None);
        }
        let skipped = m * v.period;
        self.advance(core, skipped)?;
        let repeats = m.min(32 / v.period + 1);
        for _ in 0..repeats {
            for &(address, word) in &body {
                self.record(core, address, word);
            }
        }
        let state = unsafe { &mut *self.state.get() };
        let after = state.ticks;
        if let Some(at) = state
            .devices
            .as_ref()
            .and_then(|d| d.access_deadline(v.read.address, v.read.size, after))
        {
            state.device_scan_at = state.device_scan_at.min(at);
        }
        if perfstat::enabled() {
            perfstat::add(&perfstat::DEVICE_ACCESSES, m);
        }
        let p = &mut state.poll.cores[core];
        p.accesses += m;
        p.prev = Some((v.pc, state.instructions, p.accesses, v.read));
        p.quiet_until = instructions + limit;
        if skipped < *remaining {
            *remaining -= skipped;
        } else {
            // Continue to the end of the scheduler slice that holds the new
            // position: every later slice starts where it would have.
            let slices = (skipped - *remaining) / quantum + 1;
            p.extension -= slices * quantum;
            p.slice_end += slices * quantum;
            *remaining = *remaining + slices * quantum - skipped;
            state.poll.spanned += slices;
        }
        let runnable = state.waiting.iter().filter(|w| **w == 0).count();
        let polls = &mut state.poll;
        polls.skips += 1;
        polls.skipped += skipped;
        if logging() {
            let key = if runnable == 1 { "skip-runnable-1" } else { "skip-runnable-2+" };
            *polls.notes.entry(key).or_insert(0) += 1;
            *polls.notes.entry("skip-limit-is-slice").or_insert(0) += u64::from(limit == *remaining + skipped);
            *polls.notes.entry("skip-with-extension").or_insert(0) += u64::from(extension > 0);
        }
        if logging() {
            let key = (v.pc, v.period, v.registers[14]);
            if polls.logged.insert(key) {
                eprintln!(
                    "POLLSKIP loop core={core} read={:#x}/{} value={:#x} pc={:#x} lr={:#x} period={} body={:x?}",
                    v.read.address, v.read.size, v.read.value, v.pc, v.registers[14], v.period,
                    body.iter().map(|e| e.0).collect::<Vec<_>>()
                );
            }
            if polls.skips.is_power_of_two() || polls.skips % 100_000 == 0 {
                eprintln!("POLLSKIP {}", polls.line());
            }
        }
        Ok(None)
    }
}
