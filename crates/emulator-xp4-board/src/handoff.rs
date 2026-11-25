//! Boot ROM handoff (`FUJIMOD_XP4_COUNTED=1` on an XP4 ROM start): the boot
//! ROM's Thumb code and its PMU clock need the per-instruction hook, but only
//! while the ROM runs. Once every core has left the ROM window in ARM state,
//! at a whole-board window boundary (every core stopped), the board replaces
//! its exact engines with counted ones and continues there. The switch
//! carries the complete architectural state of each processor (the portable
//! translation-owner snapshot that host checkpoints use), the board's mapped
//! memory, MMIO pages, execute-in-place pages, armed exclusive monitors and
//! PC observers; guest RAM, devices, time and every board counter are the
//! board's own and do not move. Counted execution is the same execution law
//! as the hook (`counted.rs`), so the run continues exactly as an all-exact
//! run would. `FUJIMOD_XP4_COUNTED_AFTER_ROM=0` keeps the whole session
//! exact.
use super::*;
use fujimod_emulator_cpu_unicorn::aprofile;

/// The XP4 boot ROM window (`boot_rom` in `Session::new`).
const ROM: std::ops::Range<u32> = 0xfff0_0000..0xfff0_8000;

pub(super) fn after_rom_requested() -> bool {
    std::env::var_os("FUJIMOD_XP4_COUNTED_AFTER_ROM").is_none_or(|v| v != "0")
}

/// The boot ROM's secondary-core holding pen (XP4 ROM ff80, same image on
/// X-E4 and X-Pro3): `wfi` at 0xfff00294, then ARM code that reads MPIDR,
/// stores the core's release words and leaves with `ldr pc, [pc, #0x80]`
/// (0xfff002f8), or parks core 0's path in `wfi; b .` (0xfff00324). No Thumb
/// code and no PMU read, so counted execution runs it exactly as the hook
/// does. A secondary core halted in that `wfi` (PC = 0xfff00298, waiting = 1)
/// therefore does not hold the board in exact mode while core 0 runs the
/// card's ffinit (on X-Pro3 2.00 its ffboot CRC is ~250M instructions).
/// Every pen word is verified; `FUJIMOD_XP4_HANDOFF_PEN=0` disables.
const PEN: (u32, [u32; 28]) = (0xfff0_0294, [
    0xe320f003, 0xee100fb0, 0xe2100003, 0xe3500001, 0x0a000004, 0xe3500002, 0x0a000006,
    0xe3500003, 0x0a000008, 0xea000013, 0xe59f10a0, 0xe59f00a0, 0xe5810000, 0xea000007,
    0xe59f1098, 0xe59f0098, 0xe5810000, 0xea000003, 0xe59f1090, 0xe59f0090, 0xe5810000,
    0xeaffffff, 0xe59f1088, 0xe5910000, 0xe5810000, 0xe59ff080, 0xe320f000, 0xe320f000,
]);
const PEN_TAIL: (u32, [u32; 8]) = (0xfff0_030c, [
    0xe59f1034, 0xe3a00000, 0xe5810000, 0xe59f1030, 0xe3000bad, 0xe5810000, 0xe320f003, 0xeafffffe,
]);
fn parked_in_pen(c: &Cluster, core: usize, pc: u32, waiting: u8) -> Result<bool, String> {
    if pc != PEN.0 + 4 || waiting != 1
        || std::env::var_os("FUJIMOD_XP4_HANDOFF_PEN").is_some_and(|v| v == "0")
    {
        return Ok(false);
    }
    for (base, words) in [(PEN.0, &PEN.1[..]), (PEN_TAIL.0, &PEN_TAIL.1[..])] {
        for (i, &want) in words.iter().enumerate() {
            if c.word(core, u64::from(base) + 4 * i as u64)? != want {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// A board-owned value replaced only by the handoff, at a boundary where no
/// reference into it is live (every processor stopped, no callback running).
pub(super) struct Swap<T>(UnsafeCell<T>);
impl<T> Swap<T> {
    pub(super) fn new(value: T) -> Self {
        Self(UnsafeCell::new(value))
    }
    /// # Safety
    /// No reference obtained through `Deref` may be live.
    unsafe fn replace(&self, value: T) -> T {
        std::mem::replace(unsafe { &mut *self.0.get() }, value)
    }
}
impl<T> std::ops::Deref for Swap<T> {
    type Target = T;
    fn deref(&self) -> &T {
        unsafe { &*self.0.get() }
    }
}
impl<'a, T> IntoIterator for &'a Swap<Vec<T>> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        (**self).iter()
    }
}

impl Session {
    /// At a board window boundary: switch to counted engines once the boot
    /// ROM has handed off. A no-op unless armed.
    pub(super) fn handoff_after_rom(&self) -> Result<(), String> {
        let c = &*self.inner;
        if !c.counted_after_rom.get() || c.counted.get() || c.running.get() {
            return Ok(());
        }
        c.healthy()?;
        let state = unsafe { &*c.state.get() };
        for core in 0..c.cpus.len() {
            let pc = c.reg(core, arm::PC)?;
            if c.reg(core, arm::CPSR)? & 0x20 != 0
                || ROM.contains(&pc) && !parked_in_pen(c, core, pc, state.waiting[core])?
            {
                return Ok(());
            }
        }
        if state.discovery.enabled || state.driver_guard.is_some() || state.recorder.is_some()
            || state.memory_watch.is_some()
            || state.redirected.is_some() || state.counted_core.is_some() || state.low_alias.is_some()
            || c.frozen_nor.is_some()
        {
            // Observers that need the per-instruction hook stay exact.
            c.counted_after_rom.set(false);
            eprintln!("FUJIMOD_XP4_COUNTED: boot ROM handoff kept exact (an exact-only observer is attached)");
            return Ok(());
        }
        c.counted_after_rom.set(false);
        c.switch_to_counted().map_err(|error| c.retain_failure(format!("Counted handoff after the boot ROM: {error}")))
    }
}

impl Cluster {
    fn switch_to_counted(&self) -> Result<(), String> {
        self.maintenance.ready(&self.cpus[..]).map_err(|e| format!("ready: {e}"))?;
        let portable: Vec<std::sync::Arc<[u8]>> =
            self.maintenance.portable(&self.cpus[..]).map_err(|e| format!("portable: {e}"))?.into_iter().map(std::sync::Arc::from).collect();
        let cores = self.cpus.len();
        let translation_cache_size_bytes =
            fujimod_emulator::board::factory::translation_cache_size_bytes(cores).map_err(|e| format!("tc size: {e}"))?;
        let library = Library::linked().map_err(|e| format!("library: {e}"))?;
        let cpus = (0..cores)
            .map(|_| -> Result<counted::Processor, String> {
                let raw = library.open(cpu::Model::CortexA7, translation_cache_size_bytes).map_err(|e| format!("open counted engine (tc {translation_cache_size_bytes}): {e}"))?;
                let core = aprofile::Core::new(raw, fujimod_emulator_cpu_unicorn::memory::Memory::default()).map_err(|e| format!("aprofile core: {e}"))?;
                core.set_owner_exclusives(true)?;
                core.set_owner_interrupts(true)?;
                core.set_owner_aborts(true)?;
                core.set_entry_trace(32)?;
                Ok(counted::Processor::Counted(core))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let maintenance = maintenance::Maintenance::new(&cpus[..]).map_err(|e| format!("maintenance new: {e}"))?;
        for core in 0..cores {
            self.attach_counted(&cpus[core], core).map_err(|e| format!("attach core{core}: {e}"))?;
        }
        let processors = maintenance.import_portable(&cpus[..], &portable).map_err(|e| format!("import: {e}"))?;
        maintenance.restore_portable(&cpus[..], &processors).map_err(|e| format!("restore: {e}"))?;
        let state = unsafe { &mut *self.state.get() };
        for &(physical, size) in state.exclusive.iter().flatten() {
            for cpu in &cpus {
                cpu.watch_stores(physical, size as u64)?;
            }
        }
        // Every check passed: retire the exact engines (processors before
        // their maintenance owner, as the field order drops them).
        let old_cpus = unsafe { self.cpus.replace(cpus) };
        let old_maintenance = unsafe { self.maintenance.replace(maintenance) };
        drop(old_cpus);
        drop(old_maintenance);
        self.counted.set(true);
        let labels: BTreeSet<u32> = self.labels.iter().copied().collect();
        for core in 0..cores {
            let state = unsafe { &mut *self.state.get() };
            state.observed[core] = labels.clone();
            state.return_requests[core].clear();
            let mut addresses: Vec<u32> = state.pc_observers[core].iter().map(|&a| a as u32).collect();
            addresses.extend(state.pending_calls[core].keys().copied());
            self.observe_addresses(core, &addresses)?;
        }
        if std::env::var_os("FUJIMOD_XP4_PERF").is_some_and(|v| v != "0") {
            let state = unsafe { &*self.state.get() };
            eprintln!("FUJIMOD_XP4_COUNTED: switched to counted at {} instructions, tick {}", state.instructions, state.ticks);
        }
        Ok(())
    }

    /// The counted half of `Session::new`'s per-core wiring, on a new engine:
    /// the same memory, the MMIO and execute-in-place pages mapped so far,
    /// and the counted hook set, all addressing this board's hook contexts.
    fn attach_counted(&self, cpu: &counted::Processor, core: usize) -> Result<(), String> {
        let ram_size = self.ram.len();
        let ram = NonNull::new(self.ram.as_ptr()).unwrap();
        unsafe { cpu.map_backing(0, ram_size, 7, ram) }.map_err(|e| format!("map ram {ram_size:#x}: {e}"))?;
        if let Some(alias) = self.dram_alias {
            unsafe { cpu.map_physical(alias, 0, ram_size, 7, ram) }.map_err(|e| format!("map alias {alias:#x}: {e}"))?;
        }
        for window in &self.memory {
            unsafe {
                cpu.map_backing(window.base, window.data.len(), window.permissions,
                    NonNull::new(window.data.as_ptr()).unwrap())
            }.map_err(|e| format!("map window {:#x}+{:#x}: {e}", window.base, window.data.len()))?;
        }
        let data = (&*self.hooks[core] as *const Hook).cast_mut().cast();
        for &label in &self.labels {
            unsafe {
                cpu.install_hook(CpuHook::Instruction {
                    callback: counted::counted_observer,
                    data,
                    range: HookRange::Inclusive { begin: u64::from(label), end: u64::from(label) },
                })
            }?;
        }
        for hook in [
            CpuHook::Fault { callback: invalid, data },
            CpuHook::Exception { callback: interrupt, data },
            CpuHook::Memory {
                callback: store, data, read: false, write: true,
                range: HookRange::Inclusive { begin: 0, end: ram_size as u64 - 1 },
            },
        ] {
            let id = unsafe { cpu.install_hook(hook) }?;
            if matches!(hook, CpuHook::Memory { .. }) {
                cpu.hook_watched(id, true)?;
            }
        }
        for window in &self.memory {
            if window.permissions & 2 != 0 {
                let id = unsafe {
                    cpu.install_hook(CpuHook::Memory {
                        callback: store, data, read: false, write: true,
                        range: HookRange::Inclusive { begin: window.base, end: window.base + window.data.len() as u64 - 1 },
                    })
                }?;
                cpu.hook_watched(id, true)?;
            }
        }
        let backings: Vec<_> = std::iter::once((0, ram_size as u64))
            .chain(self.dram_alias.map(|a| (a, a + ram_size as u64)))
            .chain(self.memory.iter().map(|w| (w.base, w.base + w.data.len() as u64)))
            .collect();
        for (begin, end) in counted::device_space(&backings) {
            unsafe {
                cpu.install_hook(CpuHook::Memory {
                    callback: counted::device_marker, data, read: true, write: true,
                    range: HookRange::Inclusive { begin, end },
                })
            }.map_err(|e| format!("device hook {begin:#x}..{end:#x}: {e}"))?;
        }
        let state = unsafe { &*self.state.get() };
        for (&page, hooks) in &state.pages {
            if state.xip.contains_key(&page) {
                continue;
            }
            let ptr = (&*hooks[core] as *const MmioHook).cast_mut().cast();
            unsafe { cpu.map_mmio(page, 4096, cpu::Mmio { read: mmio_read, write: mmio_write, data: ptr }) }
                .map_err(|e| format!("Map discovered page {page:#x} core{core}: {e}"))?;
        }
        for (&page, xip) in &state.xip {
            unsafe { cpu.map_backing(page, 4096, 5, NonNull::new(xip.data.as_ptr().cast_mut()).unwrap()) }
                .map_err(|e| format!("Map execute-in-place page {page:#x}: {e}"))?;
        }
        Ok(())
    }
}
