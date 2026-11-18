//! Whole-board host orchestration over the existing XP4 execution law.
use super::*;

impl Session {
    /// `FUJIMOD_XP4_PERF`: cost counters and the engines' translation
    /// counters, at most every five wall seconds.
    fn perf_report(&self) {
        use std::sync::Mutex;
        use std::time::Instant;
        static LAST: Mutex<Option<Instant>> = Mutex::new(None);
        let mut last = LAST.lock().unwrap();
        if last.is_some_and(|at| at.elapsed().as_secs() < 5) {
            return;
        }
        *last = Some(Instant::now());
        let mut engine = std::collections::BTreeMap::<&'static str, u64>::new();
        for cpu in &self.inner.cpus {
            if let Ok(counters) = cpu.exit_counters() {
                for (name, value) in counters {
                    *engine.entry(name).or_default() += value;
                }
            }
        }
        let engine: Vec<String> = engine
            .iter()
            .filter(|(_, value)| **value != 0)
            .map(|(name, value)| format!("{name}={value}"))
            .collect();
        let state = unsafe { &*self.inner.state.get() };
        eprintln!(
            "XP4PERF instr={} ticks={} {} {}",
            state.instructions,
            state.ticks,
            crate::perfstat::line(),
            engine.join(" ")
        );
    }
    pub fn instructions(&self) -> Vec<u64> {
        unsafe { (*self.inner.state.get()).per_core.clone() }
    }
    pub fn now(&self) -> u64 {
        unsafe { (*self.inner.state.get()).ticks }
    }
    pub fn quiescent(&self) -> bool {
        self.quiescent.get()
    }
    pub fn read_register(&self, core: usize, register: Register) -> Result<u64, String> {
        self.inner.cpu(core)?;
        self.inner.reg(core, register).map(u64::from)
    }
    pub fn write_register(
        &self,
        core: usize,
        register: Register,
        value: u64,
    ) -> Result<(), String> {
        // The instruction observer may change registers while its core is live.
        // A failed board never accepts a host repair through that capability.
        self.inner.host_register_mutation(core)?;
        let value = u32::try_from(value)
            .map_err(|_| "ARMv7-A scalar register exceeds 32 bits".to_owned())?;
        self.inner.write_reg(core, register, value)
    }
    pub fn coprocessor(
        &self,
        core: usize,
        selector: arm::Coprocessor,
        value: Option<u64>,
    ) -> Result<u64, String> {
        if value.is_some() {
            self.inner.host_register_mutation(core)?;
        }
        self.inner.cpu(core)?;
        if selector.cp == 15 && !selector.wide && selector.secure == 0 && value.is_none() {
            self.inner.cp(
                core,
                selector.crn,
                selector.crm,
                selector.opc1,
                selector.opc2,
            )
        } else {
            self.inner.cpus[core].coprocessor(selector, value)
        }
    }
    pub fn run_board(&self, limit: u64, quantum: usize) -> Result<(), String> {
        self.inner.host_mutation()?;
        if crate::perfstat::enabled() {
            self.perf_report();
        }
        if quantum == 0 {
            return Err("Board quantum must be positive".to_owned());
        }
        self.handoff_after_rom()?;
        let target = unsafe { (*self.inner.state.get()).instructions }
            .checked_add(limit)
            .ok_or_else(|| "Instruction budget overflows".to_owned())?;
        let result = self.run_slices(target, quantum);
        // Direct single-core runs outside the scheduler keep the base rate.
        self.inner.set_runnable(1)?;
        result
    }
    fn run_slices(&self, target: u64, quantum: usize) -> Result<(), String> {
        loop {
            self.inner.healthy()?;
            let state = unsafe { &*self.inner.state.get() };
            if state.instructions >= target {
                return Ok(());
            }
            let remaining = target - state.instructions;
            let runnable: Vec<_> = state
                .waiting
                .iter()
                .enumerate()
                .filter_map(|(core, waiting)| (*waiting == 0).then_some(core))
                .collect();
            if runnable.is_empty() {
                if self.idle() {
                    continue;
                }
                self.inner.healthy()?;
                self.quiescent.set(true);
                return Ok(());
            }
            let core = runnable
                .iter()
                .copied()
                .find(|core| *core >= self.next_core.get())
                .unwrap_or(runnable[0]);
            self.next_core.set((core + 1) % self.inner.cpus.len());
            self.inner.set_runnable(runnable.len())?;
            if runnable.len() == 1 && self.exact_rom_loops(core, quantum, target, until)? {
                continue;
            }
            let budget = quantum.min(usize::try_from(remaining).unwrap_or(usize::MAX));
            if self.exact_poll_slice(core, budget)? {
                continue;
            }
            self.run(core, budget)?;
        }
    }
}
