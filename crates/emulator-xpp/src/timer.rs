//! X-Processor Pro tick timer: 16 decrementing channels.
//!
//! Control word +0: bit `16 + n` clear selects channel `n`, bit `n` then
//! starts or stops it. Per-channel configuration words sit at `+0x10 + n*4`
//! and retain writes; bit 4 selects one-shot counting, which stops the channel
//! at its expiry (X-T20 2.11 kernel 0x59710 sets it for mode 1, and 0x5a1b4
//! then writes reload 0). Channel blocks at `+0x100 + n*0x10` hold the count,
//! the reload and two retained words. The counting law is the XP4 one.
//!
//! Configuration bits 0-3 select a mode the model does not count on the tick
//! clock. Only X100F 2.12 writes them: at REC start-up its driver sets
//! channel 0 to 0x100c and channel 9 to 0xd (kernel setters 0x59a80/0x599fc
//! for bits 0-1 and 0x5992c, which ORs 0xc into bits 2-3), both with bit 16
//! clear, count 0, reload 0 and the retained words 0x80000000 / 0xffffffff.
//! Every interval, one-shot and PWM channel of X-T20 2.11 and X100F 2.12 has
//! bits 0-3 clear. Counted on the tick clock with reload 0 such a channel
//! would expire on every tick, and it is never serviced: the cores keep
//! executing four instructions per tick through it. The model holds the
//! channel count (an input-clocked mode with no declared input) and raises
//! no expiries; reads return the held count, which for reload 0 is also the
//! count the tick law gives.
//!
//! A held channel can count a declared input instead
//! ([`TickTimers::with_inputs`]): while it runs, each input pulse adds one
//! to its count. X100F 2.12 counts the focus driver's step output on
//! channel 9 that way: it starts the channel from count 0 (reload
//! 0xffffffff) and reads the count as a 16-bit magnitude, negating it itself
//! for the reverse direction (0xd21660), so the count goes up. Pulses while
//! the channel is stopped are not counted.
//!
//! A channel can also drive a declared external interrupt line with its PWM
//! output ([`TickTimers::with_outputs`]): every expiry of the running channel
//! is one pulse on line `151 + line`. X100F 2.12 counts its iris steps that
//! way: the iris drive 0xd2d6a8 registers handler 0xd2d80c on interrupt
//! source 22 (row 0x65, GIC 154 = external line 3, edge triggered), clears
//! its step count +0x1d4 and starts PWM id 0xe, which is channel 13
//! (configuration 0x15000, count 900, reload 899, duty words 450); the
//! handler's message 0x16c3 makes 0xd2e23c add one step per edge and change
//! the period at its thresholds. Such a channel is never quiet: each period
//! is one counted step.
use fujimod_emulator_xp4_io::interval_timers::Counter;

/// Register window size in bytes.
pub const WINDOW: u32 = 0x200;
const CHANNELS: usize = 16;
/// Configuration bit selecting one-shot counting.
const ONE_SHOT: u32 = 1 << 4;
/// Configuration bits selecting a mode that is not counted on the tick clock.
const HELD_MODE: u32 = 0xf;

#[derive(Clone, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TickTimers {
    counters: Vec<Counter>,
    irqs: Vec<Option<usize>>,
    configuration: Vec<u32>,
    retained: Vec<[u32; 2]>,
    /// Interrupt of the external line each channel's PWM output drives.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    outputs: Vec<(usize, usize)>,
    /// Channels counting a declared input, with the input total they saw last.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    inputs: Vec<(usize, u64)>,
}

impl TickTimers {
    pub fn new(routes: &[(usize, usize)]) -> Result<Self, String> {
        let mut irqs = vec![None; CHANNELS];
        for &(channel, irq) in routes {
            if channel >= CHANNELS || irqs[channel].replace(irq).is_some() {
                return Err("Invalid X-Processor Pro timer route".into());
            }
        }
        Ok(Self {
            counters: vec![Counter::default(); CHANNELS],
            irqs,
            configuration: vec![0; CHANNELS],
            retained: vec![[0; 2]; CHANNELS],
            outputs: Vec::new(),
            inputs: Vec::new(),
        })
    }
    /// Count a declared pulse input on these channels while they are held.
    pub fn with_inputs(mut self, channels: &[usize]) -> Result<Self, String> {
        let mut inputs: Vec<(usize, u64)> = Vec::new();
        for &channel in channels {
            if channel >= CHANNELS || inputs.iter().any(|&(c, _)| c == channel) {
                return Err("Invalid X-Processor Pro timer input".into());
            }
            inputs.push((channel, 0));
        }
        inputs.sort_unstable();
        self.inputs = inputs;
        Ok(self)
    }
    /// Bring the input channels up to `total` pulses of their input: a held,
    /// running channel counts the pulses since it last saw the input.
    pub fn count_inputs(&mut self, total: u64) {
        for (channel, seen) in &mut self.inputs {
            let delta = total.wrapping_sub(*seen);
            *seen = total;
            let c = &mut self.counters[*channel];
            if self.configuration[*channel] & HELD_MODE != 0 && c.enabled {
                c.value = c.value.wrapping_add(delta as u32);
            }
        }
    }
    /// Wire PWM outputs to external interrupt lines, as channel and line.
    pub fn with_outputs(mut self, outputs: &[(usize, usize)]) -> Result<Self, String> {
        let mut wired = Vec::new();
        for &(channel, line) in outputs {
            if channel >= CHANNELS
                || line >= crate::resets::LINES
                || wired.iter().any(|&(c, _)| c == channel)
            {
                return Err("Invalid X-Processor Pro timer output".into());
            }
            wired.push((channel, crate::resets::FIRST_LINE_IRQ as usize + line));
        }
        wired.sort_unstable();
        self.outputs = wired;
        Ok(self)
    }
    fn output(&self, channel: usize) -> Option<usize> {
        self.outputs
            .iter()
            .find(|&&(c, _)| c == channel)
            .map(|&(_, irq)| irq)
    }
    pub fn save(&self) -> serde_json::Value {
        serde_json::to_value(self).unwrap()
    }
    pub fn restore(&mut self, value: &serde_json::Value) -> Result<(), String> {
        let state: Self = serde_json::from_value(value.clone()).map_err(|e| e.to_string())?;
        self.check(&state)?;
        *self = state;
        Ok(())
    }
    /// Whether `state` is a possible state of these timers: same interrupt
    /// wiring, channel shape and enable/deadline agreement.
    pub fn check(&self, state: &Self) -> Result<(), String> {
        if state.irqs != self.irqs
            || state.outputs != self.outputs
            || state.inputs.len() != self.inputs.len()
            || state.inputs.iter().zip(&self.inputs).any(|(a, b)| a.0 != b.0)
            || state.counters.len() != CHANNELS
            || state.configuration.len() != CHANNELS
            || state.retained.len() != CHANNELS
            || state.counters.iter().any(|c| c.enabled != c.next.is_some())
        {
            return Err("Invalid X-Processor Pro timer checkpoint".into());
        }
        Ok(())
    }
    /// Whether channel `n` counts on the tick clock.
    fn ticking(&self, n: usize) -> bool {
        self.configuration[n] & HELD_MODE == 0
    }
    pub fn next_event_tick(&self, _now: u64) -> Option<u64> {
        self.counters
            .iter()
            .enumerate()
            .filter(|&(n, _)| self.ticking(n))
            .filter_map(|(_, c)| c.next)
            .min()
    }
    /// Channels whose expiry only pulses an interrupt line that is disabled
    /// at the interrupt controller (`enabled(irq) == Some(false)`): periodic,
    /// counting on the tick clock, routed. One-shot channels change their own
    /// state at expiry and are never quiet.
    pub fn quiet_channels(&self, mut enabled: impl FnMut(usize) -> Option<bool>) -> u16 {
        (0..CHANNELS)
            .filter(|&n| {
                self.counters[n].next.is_some()
                    && self.ticking(n)
                    && self.configuration[n] & ONE_SHOT == 0
                    && self.output(n).is_none()
                    && self.irqs[n].is_some_and(|irq| enabled(irq) == Some(false))
            })
            .fold(0, |bits, n| bits | 1 << n)
    }
    /// The next tick at which the timers must be advanced: the next expiry of
    /// a channel outside `quiet`, or `recheck` while a quiet channel runs.
    /// Advancing late is exact for a quiet channel: its missed expiries
    /// collapse into one pulse ([`Self::tick`]), and a disabled line only
    /// latches pending, which one pulse sets as well as many.
    pub fn next_event_tick_quiet(&self, quiet: u16, recheck: u64) -> Option<u64> {
        let loud = self
            .counters
            .iter()
            .enumerate()
            .filter(|&(n, _)| self.ticking(n) && quiet & (1 << n) == 0)
            .filter_map(|(_, c)| c.next)
            .min();
        let quiet_running = (0..CHANNELS)
            .any(|n| quiet & (1 << n) != 0 && self.ticking(n) && self.counters[n].next.is_some());
        loud.into_iter()
            .chain(quiet_running.then_some(recheck))
            .min()
    }
    pub fn count_at(&self, channel: usize, now: u64) -> Option<u32> {
        self.counters.get(channel).map(|counter| counter.value(now))
    }
    pub fn next_interrupt_tick(&self, mut admits: impl FnMut(usize) -> bool) -> Option<u64> {
        self.counters
            .iter()
            .enumerate()
            .filter(|&(n, _)| self.ticking(n))
            .filter_map(|(n, c)| c.next.filter(|_| self.irqs[n].is_some_and(&mut admits)))
            .min()
    }
    pub fn tick(&mut self, now: u64) -> Vec<usize> {
        let mut fired = Vec::new();
        for (channel, c) in self.counters.iter_mut().enumerate() {
            if self.configuration[channel] & HELD_MODE != 0 || !c.expire(now) {
                continue;
            }
            if self.configuration[channel] & ONE_SHOT != 0 {
                c.value = 0;
                c.enabled = false;
                c.next = None;
            }
            if let Some(irq) = self.irqs[channel] {
                fired.push(irq);
            }
            if let Some(&(_, irq)) = self.outputs.iter().find(|&&(c, _)| c == channel) {
                fired.push(irq);
            }
        }
        fired
    }
    pub fn access(
        &mut self,
        now: u64,
        offset: u32,
        size: u32,
        write: bool,
        value: u32,
    ) -> Result<u32, String> {
        if size != 4 || offset & 3 != 0 {
            return Err("X-Processor Pro timer needs aligned words".into());
        }
        match offset {
            0 => {
                if write {
                    let select = !(value >> 16) & 0xffff;
                    for (channel, c) in self.counters.iter_mut().enumerate() {
                        if select & (1 << channel) != 0 {
                            let on = value & (1 << channel) != 0;
                            if self.configuration[channel] & HELD_MODE == 0 {
                                c.enable(now, on);
                            } else {
                                // A held count stays as it is.
                                c.enabled = on;
                                c.next = on.then_some(now + u64::from(c.value) + 1);
                            }
                        }
                    }
                }
                Ok(self
                    .counters
                    .iter()
                    .enumerate()
                    .fold(0, |bits, (i, c)| bits | (u32::from(c.enabled) << i)))
            }
            0x10..0x50 => {
                let channel = ((offset - 0x10) / 4) as usize;
                if write {
                    let was = self.ticking(channel);
                    let now_ticking = value & HELD_MODE == 0;
                    self.configuration[channel] = value;
                    let c = &mut self.counters[channel];
                    if was {
                        // Entering a held mode keeps the count reached so far.
                        c.value = c.value(now);
                    }
                    if !was && now_ticking && c.enabled {
                        // Leaving it counts on from the held count.
                        c.next = Some(now + u64::from(c.value) + 1);
                    }
                }
                Ok(self.configuration[channel])
            }
            0x100..WINDOW => {
                let channel = ((offset - 0x100) / 0x10) as usize;
                let c = &mut self.counters[channel];
                match offset & 0xc {
                    0 => {
                        let ticking = self.configuration[channel] & HELD_MODE == 0;
                        if write {
                            c.load(now, value);
                        }
                        Ok(if ticking { c.value(now) } else { c.value })
                    }
                    4 => {
                        if write {
                            c.reload = value;
                        }
                        Ok(c.reload)
                    }
                    slot => {
                        let word = &mut self.retained[channel][((slot - 8) / 4) as usize];
                        if write {
                            *word = value;
                        }
                        Ok(*word)
                    }
                }
            }
            _ => Err(format!(
                "Unsupported X-Processor Pro timer offset {offset:#x}"
            )),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cleared_high_bit_selects_a_channel_and_its_route_fires() {
        let mut t = TickTimers::new(&[(15, 63)]).unwrap();
        t.access(100, 0x1f0, 4, true, 9).unwrap();
        t.access(100, 0x1f4, 4, true, 9).unwrap();
        t.access(100, 0x4c, 4, true, 0x10000).unwrap();
        t.access(100, 0, 4, true, 0x7fff8000).unwrap();
        assert_eq!(t.access(100, 0x4c, 4, false, 0).unwrap(), 0x10000);
        assert_eq!(t.next_event_tick(100), Some(110));
        assert_eq!(t.access(105, 0x1f0, 4, false, 0).unwrap(), 4);
        assert_eq!(t.tick(110), vec![63]);
        // 0xfeff0100 selects only channel 8, leaving channel 15 running.
        t.access(110, 0, 4, true, 0xfeff0100).unwrap();
        assert_eq!(t.access(110, 0, 4, false, 0).unwrap(), 0x8100);
        t.access(110, 0, 4, true, 0x7fff0000).unwrap();
        assert_eq!(t.access(110, 0, 4, false, 0).unwrap(), 0x0100);
        t.access(110, 0x1f8, 4, true, 5).unwrap();
        assert_eq!(t.access(110, 0x1f8, 4, false, 0).unwrap(), 5);
        let mut resumed = TickTimers::new(&[(15, 63)]).unwrap();
        resumed.restore(&t.save()).unwrap();
        assert_eq!(resumed.save(), t.save());
        assert!(
            TickTimers::new(&[(15, 64)])
                .unwrap()
                .restore(&t.save())
                .is_err()
        );
        assert!(t.access(110, WINDOW, 4, false, 0).is_err());
        assert!(TickTimers::new(&[(16, 63)]).is_err());
    }

    #[test]
    fn an_input_channel_counts_pulses_up_only_while_it_runs() {
        let mut t = TickTimers::new(&[]).unwrap().with_inputs(&[9]).unwrap();
        t.access(0, 0x34, 4, true, 0xd).unwrap();
        t.count_inputs(5);
        t.access(0, 0x190, 4, true, 0).unwrap();
        t.access(0, 0x194, 4, true, 0xffff_ffff).unwrap();
        t.count_inputs(9);
        assert_eq!(t.access(0, 0x190, 4, false, 0).unwrap(), 0);
        t.access(0, 0, 4, true, 0xfdff_0200).unwrap();
        t.count_inputs(12);
        assert_eq!(t.access(10, 0x190, 4, false, 0).unwrap(), 3);
        assert_eq!(t.next_event_tick(10), None);
        let mut resumed = TickTimers::new(&[]).unwrap().with_inputs(&[9]).unwrap();
        resumed.restore(&t.save()).unwrap();
        resumed.count_inputs(14);
        assert_eq!(resumed.access(10, 0x190, 4, false, 0).unwrap(), 5);
        assert!(TickTimers::new(&[]).unwrap().restore(&t.save()).is_err());
        t.access(20, 0, 4, true, 0xfdff_0000).unwrap();
        t.count_inputs(20);
        assert_eq!(t.access(20, 0x190, 4, false, 0).unwrap(), 3);
        assert!(TickTimers::new(&[]).unwrap().with_inputs(&[16]).is_err());
    }

    #[test]
    fn input_mode_channel_holds_and_never_expires() {
        // X100F 2.12 REC start-up: channel 0 to 0x100c, count 0, reload 0, start.
        let mut t = TickTimers::new(&[(0, 48), (15, 63)]).unwrap();
        t.access(0, 0x10, 4, true, 0x100c).unwrap();
        t.access(0, 0x100, 4, true, 0).unwrap();
        t.access(0, 0x104, 4, true, 0).unwrap();
        t.access(0, 0, 4, true, 0xfffe0001).unwrap();
        assert_eq!(t.next_event_tick(0), None);
        assert_eq!(t.next_interrupt_tick(|_| true), None);
        assert_eq!(t.tick(1000), Vec::<usize>::new());
        assert_eq!(t.access(1000, 0x100, 4, false, 0).unwrap(), 0);
        assert_eq!(t.access(1000, 0, 4, false, 0).unwrap(), 1);
        // Stopping and restarting a held channel keeps its count.
        t.access(1000, 0x100, 4, true, 7).unwrap();
        t.access(1500, 0, 4, true, 0xfffe0000).unwrap();
        t.access(1600, 0, 4, true, 0xfffe0001).unwrap();
        assert_eq!(t.access(1900, 0x100, 4, false, 0).unwrap(), 7);
        t.access(1900, 0x100, 4, true, 0).unwrap();
        // A plain interval mode counts on from the held count.
        t.access(1000, 0x104, 4, true, 9).unwrap();
        t.access(1000, 0x10, 4, true, 0x10000).unwrap();
        assert_eq!(t.next_event_tick(1000), Some(1001));
        assert_eq!(t.tick(1001), vec![48]);
        assert_eq!(t.next_event_tick(1001), Some(1011));
        // Re-entering the held mode keeps the count reached.
        assert_eq!(t.access(1005, 0x100, 4, false, 0).unwrap(), 5);
        t.access(1005, 0x10, 4, true, 0xd).unwrap();
        assert_eq!(t.access(2000, 0x100, 4, false, 0).unwrap(), 5);
        assert_eq!(t.next_event_tick(2000), None);
    }

    #[test]
    fn quiet_channels_wait_for_the_recheck_and_pulse_once() {
        // X100F 2.12: PWM channel 6 (0x15000), period 12 ticks, line 54 disabled.
        let mut t = TickTimers::new(&[(6, 54), (15, 63)]).unwrap();
        t.access(0, 0x28, 4, true, 0x15000).unwrap();
        t.access(0, 0x160, 4, true, 0xc).unwrap();
        t.access(0, 0x164, 4, true, 0xb).unwrap();
        t.access(0, 0x4c, 4, true, 0x10000).unwrap();
        t.access(0, 0x1f0, 4, true, 999).unwrap();
        t.access(0, 0x1f4, 4, true, 999).unwrap();
        t.access(0, 0, 4, true, 0x7fbf8040).unwrap();
        let quiet = t.quiet_channels(|irq| Some(irq != 54));
        assert_eq!(quiet, 1 << 6);
        assert_eq!(t.quiet_channels(|_| None), 0);
        assert_eq!(t.next_event_tick(0), Some(13));
        assert_eq!(t.next_event_tick_quiet(quiet, 500), Some(500));
        assert_eq!(t.next_event_tick_quiet(quiet, 5000), Some(1000));
        // Advanced late, the quiet channel pulses once and keeps its phase.
        assert_eq!(t.tick(500), vec![54]);
        assert_eq!(t.next_event_tick(500), Some(505));
        assert_eq!(t.access(500, 0x160, 4, false, 0).unwrap(), 4);
        assert_eq!(t.tick(1000), vec![54, 63]);
    }

    #[test]
    fn pwm_output_pulses_its_line_every_period_and_is_never_quiet() {
        // X100F 2.12 iris drive: channel 13 PWM (0x15000), count 900, reload
        // 899, its own line 61 disabled; the output reaches external line 3.
        let mut t = TickTimers::new(&[(13, 61), (15, 63)])
            .unwrap()
            .with_outputs(&[(13, 3)])
            .unwrap();
        t.access(0, 0x44, 4, true, 0x15000).unwrap();
        t.access(0, 0x1d0, 4, true, 0x384).unwrap();
        t.access(0, 0x1d4, 4, true, 0x383).unwrap();
        t.access(0, 0, 4, true, 0xdfff2000).unwrap();
        assert_eq!(t.quiet_channels(|irq| Some(irq != 61)), 0);
        assert_eq!(t.next_event_tick(0), Some(901));
        assert_eq!(t.tick(901), vec![61, 154]);
        assert_eq!(t.next_event_tick(901), Some(1801));
        assert_eq!(t.tick(1801), vec![61, 154]);
        let mut resumed = TickTimers::new(&[(13, 61), (15, 63)])
            .unwrap()
            .with_outputs(&[(13, 3)])
            .unwrap();
        resumed.restore(&t.save()).unwrap();
        assert_eq!(resumed.save(), t.save());
        // A checkpoint of differently wired timers is refused.
        assert!(TickTimers::new(&[(13, 61), (15, 63)]).unwrap().restore(&t.save()).is_err());
        assert!(TickTimers::new(&[]).unwrap().with_outputs(&[(13, 16)]).is_err());
        assert!(TickTimers::new(&[]).unwrap().with_outputs(&[(13, 3), (13, 4)]).is_err());
    }

    #[test]
    fn one_shot_channel_fires_once_and_stops() {
        let mut t = TickTimers::new(&[(12, 60)]).unwrap();
        // Kernel 0x5a1b4 for mode 1: one-shot bit, count, reload 0, start.
        t.access(0, 0x40, 4, true, 0x10010).unwrap();
        t.access(0, 0x1c0, 4, true, 9).unwrap();
        t.access(0, 0x1c4, 4, true, 0).unwrap();
        t.access(0, 0, 4, true, 0xefff1000).unwrap();
        assert_eq!(t.next_event_tick(0), Some(10));
        assert_eq!(t.tick(12), vec![60]);
        assert_eq!(t.next_event_tick(12), None);
        assert_eq!(t.tick(20), Vec::<usize>::new());
        assert_eq!(t.access(20, 0, 4, false, 0).unwrap(), 0);
        assert_eq!(t.access(20, 0x1c0, 4, false, 0).unwrap(), 0);
        let mut resumed = TickTimers::new(&[(12, 60)]).unwrap();
        resumed.restore(&t.save()).unwrap();
        // A periodic channel (bit 4 clear) keeps its reload period.
        t.access(20, 0x40, 4, true, 0x10000).unwrap();
        t.access(20, 0x1c0, 4, true, 4).unwrap();
        t.access(20, 0x1c4, 4, true, 4).unwrap();
        t.access(20, 0, 4, true, 0xefff1000).unwrap();
        assert_eq!(t.tick(25), vec![60]);
        assert_eq!(t.next_event_tick(25), Some(30));
    }
}
