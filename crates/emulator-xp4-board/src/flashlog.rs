//! Serial-flash access log (diagnostic, off by default).
//!
//! `FUJIMOD_XP4_FLASH_LOG=<path>` records every CPU MMIO access to the serial-flash controller
//! (`0xfffd8000..0xfffd9000`) and the pad register `0xfff4108c` (reads and writes: core, per-core and
//! board instruction counts, PC, offset, width, value), every store to the mapped NOR aperture
//! (`0xf0000000..0xf4000000`), and a count of aperture reads per controller state (the last values written
//! to control `+0x0`, clock `+0x4`, sample `+0x10`, mode `+0x14` and the pad register). Unset, the only cost
//! is one cached flag test per MMIO access. The file is flushed at every controller write, every aperture
//! store and at process exit. `FUJIMOD_XP4_SD_LOG=<base>[,<base>...]` (hex) adds every CPU store to the
//! 0x100-byte SD host register window at each base as `D` lines (command and block-count registers), so
//! SD commands and sectors can be counted. `X` lines are execute-in-place page fills (1024 gated aperture word reads each,
//! not counted as CPU reads).
use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::sync::{Mutex, OnceLock};

const CONTROLLER: u64 = 0xfffd_8000;
const CONTROLLER_END: u64 = 0xfffd_9000;
const PAD: u64 = 0xfff4_108c;
const APERTURE: u64 = 0xf000_0000;
const APERTURE_END: u64 = 0xf400_0000;

struct Log {
    out: BufWriter<File>,
    // control, clock, sample, mode, pad
    regs: [u32; 5],
    reads: BTreeMap<[u32; 5], u64>,
    first: BTreeMap<[u32; 5], (u64, u32)>,
    stores: u64,
}

static LOG: OnceLock<Option<Mutex<Log>>> = OnceLock::new();

unsafe extern "C" {
    fn atexit(callback: extern "C" fn()) -> i32;
}

extern "C" fn finish() {
    if let Some(Some(log)) = LOG.get()
        && let Ok(mut log) = log.lock()
    {
        log.summary();
    }
}

fn log() -> Option<&'static Mutex<Log>> {
    LOG.get_or_init(|| {
        let path = std::env::var_os("FUJIMOD_XP4_FLASH_LOG").filter(|v| !v.is_empty() && v != "0")?;
        let file = File::create(&path).ok()?;
        let mut out = BufWriter::with_capacity(1 << 20, file);
        let _ = writeln!(out, "# kind core core_instructions board_instructions pc lr address size value");
        unsafe { atexit(finish) };
        Some(Mutex::new(Log { out, regs: [0; 5], reads: BTreeMap::new(), first: BTreeMap::new(), stores: 0 }))
    })
    .as_ref()
}

#[inline]
pub(super) fn enabled() -> bool {
    log().is_some()
}

fn sd_bases() -> &'static [u64] {
    static BASES: OnceLock<Vec<u64>> = OnceLock::new();
    BASES.get_or_init(|| {
        std::env::var("FUJIMOD_XP4_SD_LOG")
            .unwrap_or_default()
            .split(',')
            .filter_map(|v| u64::from_str_radix(v.trim().trim_start_matches("0x"), 16).ok())
            .collect()
    })
}

fn sd(address: u64) -> bool {
    sd_bases().iter().any(|&base| (base..base + 0x100).contains(&address))
}

#[inline]
pub(super) fn covers(address: u64) -> bool {
    (CONTROLLER..CONTROLLER_END).contains(&address) || address == PAD || (APERTURE..APERTURE_END).contains(&address)
        || sd(address)
}

impl Log {
    fn summary(&mut self) {
        let _ = writeln!(self.out, "# aperture stores {}", self.stores);
        for (state, count) in &self.reads {
            let (instructions, pc) = self.first[state];
            let _ = writeln!(
                self.out,
                "# aperture reads control={:#010x} clock={:#010x} sample={:#x} mode={:#010x} pad={:#010x} count={} first_board_instructions={} first_pc={:#010x}",
                state[0], state[1], state[2], state[3], state[4], count, instructions, pc
            );
        }
        let _ = self.out.flush();
    }
}

/// One CPU access the caller already decided `covers`; `value` is the stored value or the read reply.
pub(super) fn record(core: usize, core_instructions: u64, board_instructions: u64, pc: u32, lr: u32, address: u64, size: u32,
                     write: bool, value: u64) {
    let Some(log) = log() else { return };
    let Ok(mut log) = log.lock() else { return };
    if sd(address) {
        if write {
            let _ = writeln!(log.out, "D {core} {core_instructions} {board_instructions} {pc:#010x} {lr:#010x} {address:#010x} {size} {value:#x}");
        }
        return;
    }
    if (APERTURE..APERTURE_END).contains(&address) {
        if !write {
            let state = log.regs;
            *log.reads.entry(state).or_default() += 1;
            log.first.entry(state).or_insert((board_instructions, pc));
            return;
        }
        log.stores += 1;
    }
    if write && address != PAD && (CONTROLLER..CONTROLLER_END).contains(&address) {
        let slot = match address - CONTROLLER {
            0x0 => Some(0),
            0x4 => Some(1),
            0x10 => Some(2),
            0x14 => Some(3),
            _ => None,
        };
        if let Some(slot) = slot {
            log.regs[slot] = value as u32;
        }
    } else if write && address == PAD {
        log.regs[4] = value as u32;
    }
    let kind = match (write, (APERTURE..APERTURE_END).contains(&address)) {
        (true, true) => "S",
        (true, false) => "W",
        (false, _) => "R",
    };
    let _ = writeln!(
        log.out,
        "{kind} {core} {core_instructions} {board_instructions} {pc:#010x} {lr:#010x} {address:#010x} {size} {value:#x}"
    );
    if write {
        let _ = log.out.flush();
    }
}

/// An execute-in-place page fill: the board read the 4 KiB aperture page at `page` through the gate for a fetch.
pub(super) fn execute_page(core: usize, core_instructions: u64, board_instructions: u64, pc: u32, lr: u32, page: u64) {
    let Some(log) = log() else { return };
    let Ok(mut log) = log.lock() else { return };
    let _ = writeln!(log.out, "X {core} {core_instructions} {board_instructions} {pc:#010x} {lr:#010x} {page:#010x} 4096 0x0");
    let _ = log.out.flush();
}
