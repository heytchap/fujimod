//! Optional SD card timing model (diagnostic). Without it every command
//! completes `transfer_ticks` after it starts. With it each command takes a
//! seeded, randomized time built from published SD card behavior:
//! - a non-data command answers after `command_us`;
//! - a read waits an access time (`read_access_us`, the card's Nac) before
//!   its first block, then `read_block_us` per 512-byte block;
//! - a write moves `write_block_us` per block and then holds the data line
//!   busy while it programs (`write_busy_us`); with `write_stall_permille`
//!   that busy period is a long one (`write_stall_us`, flash erase / block
//!   merge). Transfer complete (the interrupt) comes when the busy ends, as
//!   on an SDHCI host;
//! - after a write the card may start internal garbage collection
//!   (`gc_permille`, `gc_us`): the next data command waits until it ends.
//! Ranges are inclusive [min, max] microseconds, drawn uniformly. The model
//! state (random stream, busy deadline, card initialization deadline,
//! statistics) is part of the host's checkpoint, so a restored run continues
//! the same stream.
//!
//! `bus` (opt-in; absent = the original model, unchanged) adds the card-side
//! behaviour that boot paths depend on, from the SD Physical Layer spec and
//! the host's own clock registers:
//! - every command costs its bits on the CMD line at the current SDCLK
//!   (SDHCI clock control +0x2c: SDCLK = base / 2N, N = 0 gives base), so
//!   identification at ~400 kHz costs ~0.3 ms a command and 25/50 MHz a few us;
//! - every data block costs at least its bus time (512 bytes + CRC on 1 or 4
//!   lines, host control +0x28 bit 1), so 25 MHz default speed and the CMD6
//!   switch to 50 MHz high speed move data at their real rates;
//! - a single-block PIO read (CMD17, the boot ROM's path) waits the access
//!   time (Nac), as multi-block reads already did;
//! - the CMD6 status block waits an access time plus its 64 bytes;
//! - ACMD41 reports the card busy (OCR bit 31 clear) until `init_busy_us`
//!   after the first initializing ACMD41 since bus power came on;
//! - R1b commands (CMD7 select, CMD12 stop, CMD38 erase) hold DAT0 busy for
//!   `r1b_busy_us`.
//!
//! Presets (`Spec::Preset`): `instant` (no model), `typ`, `slow`, `brief`,
//! `xslow` with the X100F harness values (storage-29), plus a seed.
//!
use serde::{Deserialize, Serialize};

fn d48() -> u64 {
    48
}
/// Card-side bus and initialization timing (see the module notes).
#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Bus {
    /// The host's SD base clock, which the clock-control divider divides.
    pub base_clock_hz: u64,
    /// ACMD41 busy after the first initializing ACMD41 (spec: at most 1 s).
    pub init_busy_us: [u64; 2],
    /// DAT0 busy after an R1b response (CMD7 select, CMD12, CMD38).
    #[serde(default)]
    pub r1b_busy_us: [u64; 2],
}
/// A latency option as a body declares it: a named preset with a seed, or a
/// full model. `{"preset": "instant"}` declares no model.
#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(untagged)]
pub enum Spec {
    Preset(PresetSpec),
    Full(Latency),
}
#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct PresetSpec {
    pub preset: String,
    #[serde(default)]
    pub seed: u64,
    #[serde(default)]
    pub ticks_per_us: Option<u64>,
    #[serde(default)]
    pub bus: Option<Bus>,
    #[serde(default)]
    pub trace_us: u64,
}
/// Preset names `Latency::preset` knows, in order of growing latency.
pub const PRESETS: [&str; 5] = ["instant", "typ", "slow", "brief", "xslow"];
impl Spec {
    /// The model this option declares, or None for `instant`.
    pub fn resolve(&self) -> Result<Option<Latency>, String> {
        match self {
            Spec::Full(l) => Ok(Some(l.clone())),
            Spec::Preset(p) => {
                let Some(mut l) = Latency::preset(&p.preset, p.seed)? else {
                    return Ok(None);
                };
                if let Some(t) = p.ticks_per_us {
                    l.ticks_per_us = t;
                }
                l.bus = p.bus.clone();
                l.trace_us = p.trace_us;
                Ok(Some(l))
            }
        }
    }
}
#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Latency {
    pub seed: u64,
    #[serde(default = "d48")]
    pub ticks_per_us: u64,
    pub command_us: [u64; 2],
    pub read_access_us: [u64; 2],
    pub read_block_us: [u64; 2],
    pub write_block_us: [u64; 2],
    pub write_busy_us: [u64; 2],
    #[serde(default)]
    pub write_stall_permille: u32,
    #[serde(default)]
    pub write_stall_us: [u64; 2],
    #[serde(default)]
    pub gc_permille: u32,
    #[serde(default)]
    pub gc_us: [u64; 2],
    /// Report (stderr) any command whose total time reaches this many us; 0 = never.
    #[serde(default)]
    pub trace_us: u64,
    /// Card bus and initialization timing; None keeps the original model.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bus: Option<Bus>,
}
impl Latency {
    /// The X100F harness presets (dzexp `h/presets.py`, storage-29), 48
    /// ticks per us; `instant` is no model.
    pub fn preset(name: &str, seed: u64) -> Result<Option<Self>, String> {
        let p = |c: [u64; 2], ra: [u64; 2], rb: [u64; 2], wb: [u64; 2], wbusy: [u64; 2], sp: u32, s: [u64; 2], gp: u32, g: [u64; 2]| Latency {
            seed,
            ticks_per_us: 48,
            command_us: c,
            read_access_us: ra,
            read_block_us: rb,
            write_block_us: wb,
            write_busy_us: wbusy,
            write_stall_permille: sp,
            write_stall_us: s,
            gc_permille: gp,
            gc_us: g,
            trace_us: 0,
            bus: None,
        };
        Ok(Some(match name {
            "instant" => return Ok(None),
            "typ" => p([20, 60], [200, 1500], [20, 40], [20, 40], [2000, 20000], 30, [100000, 250000], 20, [50000, 250000]),
            "slow" => p([50, 200], [1000, 5000], [100, 500], [50, 200], [10000, 250000], 100, [250000, 500000], 50, [100000, 500000]),
            "brief" => p([50, 200], [1000, 5000], [1000, 5000], [100, 500], [10000, 250000], 100, [250000, 500000], 50, [100000, 500000]),
            "xslow" => p([100, 500], [5000, 20000], [2000, 8000], [200, 1000], [50000, 400000], 200, [500000, 1500000], 100, [300000, 1500000]),
            _ => return Err(format!("Unknown SD latency preset {name:?} (known: {PRESETS:?})")),
        }))
    }
}
/// Checkpointed model state.
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
pub struct Saved {
    pub state: u64,
    pub busy_until: u64,
    #[serde(default)]
    pub init_ready_at: Option<u64>,
    pub stats: Stats,
}
#[derive(Clone, Debug, Default, PartialEq, Eq, Deserialize, Serialize)]
pub struct Stats {
    pub commands: u64,
    pub reads: u64,
    pub writes: u64,
    pub read_blocks: u64,
    pub write_blocks: u64,
    pub stalls: u64,
    pub gcs: u64,
    pub gc_waits: u64,
    pub busy_ticks: u64,
    pub max_ticks: u64,
    /// ACMD41 answers that reported the card busy (`bus`).
    #[serde(default)]
    pub init_busy_replies: u64,
}
pub struct Model {
    pub cfg: Latency,
    state: u64,
    /// The card is busy (internal GC) until this tick.
    pub busy_until: u64,
    pub stats: Stats,
    /// `bus`: the card finishes initialization at this tick (set by the
    /// first initializing ACMD41 after power-up).
    pub init_ready_at: Option<u64>,
    /// `bus`: the current SDCLK and data width, set by the host per step.
    pub sdclk_hz: u64,
    pub wide: bool,
    /// `bus`: bytes of a fixed-length status block (CMD6) this step reads.
    pub meta_bytes: u64,
}
impl Model {
    pub fn new(cfg: Latency) -> Result<Self, String> {
        for (name, r) in [
            ("command_us", cfg.command_us),
            ("read_access_us", cfg.read_access_us),
            ("read_block_us", cfg.read_block_us),
            ("write_block_us", cfg.write_block_us),
            ("write_busy_us", cfg.write_busy_us),
            ("write_stall_us", cfg.write_stall_us),
            ("gc_us", cfg.gc_us),
        ] {
            if r[0] > r[1] || r[1] > 10_000_000 {
                return Err(format!("SD latency {name} range invalid"));
            }
        }
        if let Some(b) = &cfg.bus {
            for (name, r) in [("init_busy_us", b.init_busy_us), ("r1b_busy_us", b.r1b_busy_us)] {
                if r[0] > r[1] || r[1] > 10_000_000 {
                    return Err(format!("SD latency bus {name} range invalid"));
                }
            }
            if b.base_clock_hz == 0 {
                return Err("SD latency bus base clock invalid".into());
            }
        }
        if cfg.ticks_per_us == 0 || cfg.write_stall_permille > 1000 || cfg.gc_permille > 1000 {
            return Err("SD latency rate/probability invalid".into());
        }
        let state = cfg.seed ^ 0x9e37_79b9_7f4a_7c15;
        Ok(Self {
            state: if state == 0 { 1 } else { state },
            cfg,
            busy_until: 0,
            stats: Stats::default(),
            init_ready_at: None,
            sdclk_hz: 0,
            wide: false,
            meta_bytes: 0,
        })
    }
    pub fn save(&self) -> Saved {
        Saved {
            state: self.state,
            busy_until: self.busy_until,
            init_ready_at: self.init_ready_at,
            stats: self.stats.clone(),
        }
    }
    pub fn restore(&mut self, saved: &Saved) {
        self.state = saved.state;
        self.busy_until = saved.busy_until;
        self.init_ready_at = saved.init_ready_at;
        self.stats = saved.stats.clone();
    }
    /// `bus`: bus power went off; the card starts over at the next ACMD41.
    pub fn power_off(&mut self) {
        self.init_ready_at = None;
    }
    /// `bus`: whether an initializing ACMD41 at `now` finds the card still
    /// busy. The first one after power-up starts the card's busy period.
    pub fn init_busy(&mut self, now: u64) -> bool {
        let Some(range) = self.cfg.bus.as_ref().map(|b| b.init_busy_us) else {
            return false;
        };
        let ready = match self.init_ready_at {
            Some(at) => at,
            None => {
                let at = now + self.draw(range);
                self.init_ready_at = Some(at);
                at
            }
        };
        let busy = now < ready;
        if busy {
            self.stats.init_busy_replies += 1;
        }
        busy
    }
    /// Ticks for `clocks` SDCLK periods at the current clock (`bus`).
    fn clocks(&self, clocks: u64) -> u64 {
        let hz = self.sdclk_hz.max(1);
        (u128::from(clocks) * u128::from(self.cfg.ticks_per_us) * 1_000_000).div_ceil(u128::from(hz)) as u64
    }
    /// Bus time of one data block of `bytes` (start bit, data, CRC16 per
    /// line, end bit) at the current clock and width.
    fn block_clocks(&self, bytes: u64) -> u64 {
        if self.wide { bytes * 2 + 18 } else { bytes * 8 + 18 }
    }
    fn next(&mut self) -> u64 {
        // xorshift64*
        let mut x = self.state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.state = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }
    fn draw(&mut self, r: [u64; 2]) -> u64 {
        let v = if r[1] > r[0] {
            r[0] + self.next() % (r[1] - r[0] + 1)
        } else {
            r[0]
        };
        v * self.cfg.ticks_per_us
    }
    fn chance(&mut self, permille: u32) -> bool {
        permille != 0 && self.next() % 1000 < u64::from(permille)
    }
    /// Ticks from `now` until a request's next event.
    /// `phase`: 0 = the command starts; 1 = a PIO command's response is
    /// in (its data phase begins); 2 = a later data step. `pio`: the host
    /// moves data by PIO, so the command answers at once and the card's
    /// access time / busy show up in the data phase. `blocks`: blocks this
    /// step moves; `last_write`: the step ends a write (program busy).
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        now: u64,
        command: u8,
        write: Option<bool>,
        blocks: u64,
        phase: u8,
        pio: bool,
        last_write: bool,
    ) -> u64 {
        let mut t = 0;
        if phase == 0 {
            self.stats.commands += 1;
            match write {
                Some(false) => self.stats.reads += 1,
                Some(true) => self.stats.writes += 1,
                None => {}
            }
        }
        // GC holds the card busy: a DMA write waits before it starts, a PIO
        // write before its final transfer complete.
        let gc_wait = |m: &mut Self, at: u64| -> u64 {
            if m.busy_until > at {
                m.stats.gc_waits += 1;
                m.busy_until - at
            } else {
                0
            }
        };
        let bus = self.cfg.bus.clone();
        if let Some(b) = &bus {
            if phase == 0 {
                // Command (48 bits), Ncr (8), response (136 for R2: CMD2, CMD9,
                // CMD10; none for CMD0; else 48) and Nrc (8) on the CMD line.
                let response = match command {
                    0 => 0,
                    2 | 9 | 10 => 136,
                    _ => 48,
                };
                t += self.clocks(48 + 8 + response + 8);
                if matches!(command, 7 | 12 | 38) {
                    t += self.draw(b.r1b_busy_us);
                }
            }
            if self.meta_bytes != 0 && (phase == 1 || (phase == 0 && !pio)) {
                // The CMD6 status block: an access time, then its bytes.
                t += self.draw(self.cfg.read_access_us);
                t += self.clocks(self.block_clocks(self.meta_bytes));
            }
            if write == Some(false) && pio && phase == 0 && command == 17 {
                // A single-block PIO read has no separate response step: the
                // access time comes before the block.
                t += self.draw(self.cfg.read_access_us);
            }
        }
        let block_bus = if bus.is_some() { self.clocks(self.block_clocks(512)) } else { 0 };
        if write.is_none() || (pio && phase == 0) {
            t += self.draw(self.cfg.command_us);
        } else if write == Some(false) {
            if phase == 0 || phase == 1 {
                t += self.draw(self.cfg.read_access_us);
                if phase == 0 {
                    t += self.draw(self.cfg.command_us);
                }
            }
            for _ in 0..blocks {
                t += self.draw(self.cfg.read_block_us).max(block_bus);
            }
            self.stats.read_blocks += blocks;
        } else {
            if phase == 0 {
                t += self.draw(self.cfg.command_us);
                t += gc_wait(self, now);
            }
            for _ in 0..blocks {
                t += self.draw(self.cfg.write_block_us).max(block_bus);
            }
            self.stats.write_blocks += blocks;
            if last_write {
                if pio {
                    t += gc_wait(self, now + t);
                }
                if self.chance(self.cfg.write_stall_permille) {
                    self.stats.stalls += 1;
                    t += self.draw(self.cfg.write_stall_us);
                } else {
                    t += self.draw(self.cfg.write_busy_us);
                }
                if self.chance(self.cfg.gc_permille) {
                    self.stats.gcs += 1;
                    let gc = self.draw(self.cfg.gc_us);
                    self.busy_until = now + t + gc;
                }
            }
        }
        let t = t.max(1);
        self.stats.busy_ticks += t;
        self.stats.max_ticks = self.stats.max_ticks.max(t);
        if self.cfg.trace_us != 0 && t >= self.cfg.trace_us * self.cfg.ticks_per_us {
            eprintln!(
                "sdlat t={:.3}s CMD{command} {} blocks {blocks} took {:.1} ms",
                now as f64 / (self.cfg.ticks_per_us as f64 * 1e6),
                match write {
                    None => "cmd",
                    Some(false) => "read",
                    Some(true) => "write",
                },
                t as f64 / (self.cfg.ticks_per_us as f64 * 1e3)
            );
        }
        t
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn latency(seed: u64) -> Latency {
        Latency {
            seed,
            ticks_per_us: 1,
            command_us: [10, 20],
            read_access_us: [100, 200],
            read_block_us: [30, 40],
            write_block_us: [50, 60],
            write_busy_us: [300, 400],
            write_stall_permille: 0,
            write_stall_us: [0, 0],
            gc_permille: 0,
            gc_us: [0, 0],
            trace_us: 0,
            bus: None,
        }
    }

    fn bus(seed: u64) -> Model {
        let mut cfg = latency(seed);
        cfg.bus = Some(Bus { base_clock_hz: 50_000_000, init_busy_us: [1000, 1000], r1b_busy_us: [0, 0] });
        let mut m = Model::new(cfg).unwrap();
        m.sdclk_hz = 400_000;
        m
    }

    #[test]
    fn bus_commands_cost_their_bits_at_the_clock() {
        // 112 clocks at 400 kHz = 280 us, plus command_us 10..20.
        let mut m = bus(5);
        let t = m.step(0, 8, None, 0, 0, false, false);
        assert!((290..=300).contains(&t), "{t}");
        m.sdclk_hz = 25_000_000;
        let t = m.step(0, 8, None, 0, 0, false, false);
        assert!((14..=25).contains(&t), "{t}");
    }

    #[test]
    fn bus_blocks_take_at_least_their_bus_time() {
        let mut m = bus(6);
        m.sdclk_hz = 25_000_000;
        m.wide = true;
        // 1042 clocks at 25 MHz = 42 us > read_block_us 30..40.
        let t = m.step(0, 18, Some(false), 0, 2, false, false);
        assert_eq!(t, 1);
        let t = m.step(0, 18, Some(false), 2, 2, false, false);
        assert_eq!(t, 2 * 42);
        m.sdclk_hz = 50_000_000;
        let t = m.step(0, 18, Some(false), 2, 2, false, false);
        assert!((60..=80).contains(&t), "{t}");
    }

    #[test]
    fn bus_single_block_pio_read_waits_access() {
        let mut m = bus(7);
        m.sdclk_hz = 25_000_000;
        let t = m.step(0, 17, Some(false), 0, 0, true, false);
        assert!(t >= 100 + 10, "{t}");
        let mut legacy = Model::new(latency(7)).unwrap();
        let t = legacy.step(0, 17, Some(false), 0, 0, true, false);
        assert!(t <= 20, "{t}");
    }

    #[test]
    fn bus_init_busy_until_deadline_and_power_cycle() {
        let mut m = bus(8);
        assert!(m.init_busy(0));
        assert!(m.init_busy(999));
        assert!(!m.init_busy(1000));
        m.power_off();
        assert!(m.init_busy(5000));
        assert_eq!(m.stats.init_busy_replies, 3);
        let mut legacy = Model::new(latency(8)).unwrap();
        assert!(!legacy.init_busy(0));
    }

    #[test]
    fn saved_state_continues_the_stream() {
        let mut a = bus(9);
        a.step(0, 17, Some(false), 1, 0, false, false);
        a.init_busy(10);
        let saved = a.save();
        let mut b = bus(9);
        b.restore(&saved);
        let json = serde_json::to_string(&saved).unwrap();
        assert_eq!(serde_json::from_str::<Saved>(&json).unwrap(), saved);
        for i in 0..16 {
            assert_eq!(a.step(i, 18, Some(false), 3, 0, false, false), b.step(i, 18, Some(false), 3, 0, false, false));
        }
        assert_eq!(a.init_ready_at, b.init_ready_at);
    }

    #[test]
    fn presets_resolve_and_instant_is_none() {
        let spec: Spec = serde_json::from_str(r#"{"preset":"typ","seed":3,"ticks_per_us":54}"#).unwrap();
        let l = spec.resolve().unwrap().unwrap();
        assert_eq!((l.seed, l.ticks_per_us, l.read_access_us, l.write_stall_permille), (3, 54, [200, 1500], 30));
        let spec: Spec = serde_json::from_str(r#"{"preset":"instant"}"#).unwrap();
        assert_eq!(spec.resolve().unwrap(), None);
        let spec: Spec = serde_json::from_str(r#"{"preset":"nope"}"#).unwrap();
        assert!(spec.resolve().is_err());
        let full = serde_json::to_string(&latency(1)).unwrap();
        assert!(matches!(serde_json::from_str::<Spec>(&full).unwrap(), Spec::Full(_)));
        // The original (X100F) option form still parses as a full model.
        let x100f = r#"{"ticks_per_us":48,"trace_us":100000,"seed":1,"command_us":[20,60],"read_access_us":[200,1500],"read_block_us":[20,40],"write_block_us":[20,40],"write_busy_us":[2000,20000],"write_stall_permille":30,"write_stall_us":[100000,250000],"gc_permille":20,"gc_us":[50000,250000]}"#;
        let l: Latency = serde_json::from_str(x100f).unwrap();
        assert_eq!(Some(l), Spec::Preset(PresetSpec { preset: "typ".into(), seed: 1, ticks_per_us: None, bus: None, trace_us: 100000 }).resolve().unwrap());
    }

    #[test]
    fn one_seed_gives_one_sequence() {
        let mut a = Model::new(latency(7)).unwrap();
        let mut b = Model::new(latency(7)).unwrap();
        let mut c = Model::new(latency(8)).unwrap();
        let steps = |m: &mut Model| (0..32).map(|i| m.step(i * 1000, 17, Some(false), 4, 0, false, false)).collect::<Vec<_>>();
        let first = steps(&mut a);
        assert_eq!(first, steps(&mut b));
        assert_ne!(first, steps(&mut c));
    }

    #[test]
    fn a_dma_read_is_access_command_and_blocks() {
        let mut m = Model::new(latency(1)).unwrap();
        for _ in 0..64 {
            let t = m.step(0, 18, Some(false), 8, 0, false, false);
            assert!((100 + 10 + 8 * 30..=200 + 20 + 8 * 40).contains(&t), "{t}");
        }
        assert_eq!((m.stats.reads, m.stats.read_blocks), (64, 512));
    }

    #[test]
    fn a_write_ends_with_program_busy() {
        let mut m = Model::new(latency(2)).unwrap();
        let t = m.step(0, 25, Some(true), 2, 0, false, true);
        assert!((10 + 2 * 50 + 300..=20 + 2 * 60 + 400).contains(&t), "{t}");
    }

    #[test]
    fn garbage_collection_delays_the_next_write() {
        let mut cfg = latency(3);
        cfg.gc_permille = 1000;
        cfg.gc_us = [5000, 5000];
        let mut m = Model::new(cfg).unwrap();
        let first = m.step(0, 25, Some(true), 1, 0, false, true);
        assert_eq!(m.busy_until, first + 5000);
        let second = m.step(first, 25, Some(true), 1, 0, false, false);
        assert!(second >= 5000, "{second}");
        assert_eq!(m.stats.gc_waits, 1);
    }

    #[test]
    fn invalid_ranges_are_refused() {
        let mut cfg = latency(4);
        cfg.read_block_us = [40, 30];
        assert!(Model::new(cfg).is_err());
        let mut cfg = latency(4);
        cfg.ticks_per_us = 0;
        assert!(Model::new(cfg).is_err());
    }
}
