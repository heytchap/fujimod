//! Host-side cost counters (`FUJIMOD_XP4_PERF=1` prints them to stderr from
//! the whole-board scheduler about every five wall seconds). Diagnostics only:
//! nothing here participates in modeled state or guest decisions.
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

pub(super) static DEVICE_SCANS: AtomicU64 = AtomicU64::new(0);
pub(super) static DEVICE_ACCESSES: AtomicU64 = AtomicU64::new(0);
pub(super) static FULL_FLUSHES: AtomicU64 = AtomicU64::new(0);
pub(super) static RANGED_FLUSHES: AtomicU64 = AtomicU64::new(0);
pub(super) static RANGED_BYTES: AtomicU64 = AtomicU64::new(0);
pub(super) static ENGINE_RUNS: AtomicU64 = AtomicU64::new(0);
pub(super) static IDLE_SKIPS: AtomicU64 = AtomicU64::new(0);
pub(super) static EXACT_LOOP_SLICES: AtomicU64 = AtomicU64::new(0);
pub(super) static FLUSH_FULL_FLAG: AtomicU64 = AtomicU64::new(0);
pub(super) static FLUSH_BYTES: AtomicU64 = AtomicU64::new(0);
pub(super) static FLUSH_REFUSED: AtomicU64 = AtomicU64::new(0);
pub(super) static FLUSH_EMPTY: AtomicU64 = AtomicU64::new(0);
/// Deadline work per device model name (advance or event).
pub(super) static FIRED: std::sync::Mutex<std::collections::BTreeMap<&'static str, u64>> =
    std::sync::Mutex::new(std::collections::BTreeMap::new());
pub(super) static ACCESSED: std::sync::Mutex<std::collections::BTreeMap<&'static str, u64>> =
    std::sync::Mutex::new(std::collections::BTreeMap::new());
pub(super) static HOT: std::sync::Mutex<std::collections::BTreeMap<(u64, u64), u64>> =
    std::sync::Mutex::new(std::collections::BTreeMap::new());
/// MMIO access by owner name, and by (address, pc) for the hottest sites.
pub(super) fn accessed(name: &'static str, address: u64, pc: u64) {
    if enabled() {
        *ACCESSED.lock().unwrap().entry(name).or_default() += 1;
        let mut hot = HOT.lock().unwrap();
        if hot.len() < 4096 || hot.contains_key(&(address, pc)) {
            *hot.entry((address, pc)).or_default() += 1;
        }
    }
}
pub(super) fn fired(name: &'static str) {
    if enabled() {
        *FIRED.lock().unwrap().entry(name).or_default() += 1;
    }
}

#[inline]
pub(super) fn add(counter: &AtomicU64, n: u64) {
    counter.fetch_add(n, Relaxed);
}
pub(super) fn enabled() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var_os("FUJIMOD_XP4_PERF").is_some_and(|v| v != "0"))
}
pub(super) fn line() -> String {
    format!(
        "scans={} accesses={} full_flushes={} ranged_flushes={} ranged_bytes={} engine_runs={} idle_skips={} exact_loop_slices={}",
        DEVICE_SCANS.load(Relaxed),
        DEVICE_ACCESSES.load(Relaxed),
        FULL_FLUSHES.load(Relaxed),
        RANGED_FLUSHES.load(Relaxed),
        RANGED_BYTES.load(Relaxed),
        ENGINE_RUNS.load(Relaxed),
        IDLE_SKIPS.load(Relaxed),
        EXACT_LOOP_SLICES.load(Relaxed),
    ) + &format!(
        " flush_reasons(full_flag={} bytes={} refused={} empty={}) fired={:?}",
        FLUSH_FULL_FLAG.load(Relaxed),
        FLUSH_BYTES.load(Relaxed),
        FLUSH_REFUSED.load(Relaxed),
        FLUSH_EMPTY.load(Relaxed),
        FIRED.lock().unwrap()
    ) + &format!(" accessed={:?} hot={}", ACCESSED.lock().unwrap(), {
        let hot = HOT.lock().unwrap();
        let mut top: Vec<_> = hot.iter().map(|(&(a, p), &n)| (n, a, p)).collect();
        top.sort_unstable_by(|x, y| y.cmp(x));
        top.iter().take(12).map(|(n, a, p)| format!("{a:#x}@{p:#x}:{n}")).collect::<Vec<_>>().join(",")
    })
}
