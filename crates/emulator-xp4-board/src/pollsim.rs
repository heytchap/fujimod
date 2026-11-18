//! A32 single-iteration interpreter for the poll fast-forward proof
//! (`pollskip.rs`). It replays one loop iteration on a register file over the
//! current memory, along the instruction path the engine just executed, and
//! refuses (None) anything outside a small, auditable subset:
//! - data processing (immediate, register shifted by immediate or register),
//!   MOVW/MOVT, MUL/MLA, UXTB/UXTH/SXTB/SXTH, UBFX/SBFX;
//! - LDR/LDRB/STR/STRB (immediate or register offset, any index mode except
//!   the user-mode T forms), LDRH/LDRSB/LDRSH/STRH/LDRD/STRD, LDM/STM without
//!   the ^ forms;
//! - B, BL, BX and loads or moves to the PC with an even (ARM) target;
//! - NOP, YIELD, DMB, DSB, ISB; every instruction may be conditional.
//! Memory goes through `Memory`: a load returns the current value (or the
//! polled device value), a store must write exactly the value already there,
//! so the replayed iteration leaves memory unchanged by construction.

pub(super) trait Memory {
    /// The value a load of `size` bytes at virtual `address` returns now.
    fn load(&mut self, address: u32, size: u32) -> Option<u32>;
    /// True only when memory at virtual `address` already holds `value`.
    fn store_same(&mut self, address: u32, size: u32, value: u32) -> bool;
}

const N: u32 = 1 << 31;
const Z: u32 = 1 << 30;
const C: u32 = 1 << 29;
const V: u32 = 1 << 28;

pub(super) struct Sim {
    pub r: [u32; 16],
    pub cpsr: u32,
}

fn condition(cond: u32, cpsr: u32) -> bool {
    let (n, z, c, v) = (cpsr & N != 0, cpsr & Z != 0, cpsr & C != 0, cpsr & V != 0);
    match cond {
        0 => z,
        1 => !z,
        2 => c,
        3 => !c,
        4 => n,
        5 => !n,
        6 => v,
        7 => !v,
        8 => c && !z,
        9 => !c || z,
        10 => n == v,
        11 => n != v,
        12 => !z && n == v,
        13 => z || n != v,
        _ => true,
    }
}
fn add_with_carry(x: u32, y: u32, carry: bool) -> (u32, bool, bool) {
    let wide = u64::from(x) + u64::from(y) + u64::from(carry);
    let result = wide as u32;
    let overflow = (!(x ^ y) & (x ^ result)) >> 31 != 0;
    (result, wide >> 32 != 0, overflow)
}
/// Shift by an immediate (the encoding's 0 means 32 for LSR/ASR, RRX for ROR).
fn shift_immediate(value: u32, kind: u32, amount: u32, carry: bool) -> (u32, bool) {
    match (kind, amount) {
        (0, 0) => (value, carry),
        (0, n) => (value << n, value & (1 << (32 - n)) != 0),
        (1, 0) => (0, value >> 31 != 0),
        (1, n) => (value >> n, value & (1 << (n - 1)) != 0),
        (2, 0) => (((value as i32) >> 31) as u32, value >> 31 != 0),
        (2, n) => (((value as i32) >> n) as u32, value & (1 << (n - 1)) != 0),
        (3, 0) => ((u32::from(carry) << 31) | (value >> 1), value & 1 != 0),
        (_, n) => (value.rotate_right(n), value & (1 << (n - 1)) != 0),
    }
}
/// Shift by a register's bottom byte.
fn shift_register(value: u32, kind: u32, amount: u32, carry: bool) -> (u32, bool) {
    let n = amount & 0xff;
    if n == 0 {
        return (value, carry);
    }
    match kind {
        0 if n < 32 => (value << n, value & (1 << (32 - n)) != 0),
        0 if n == 32 => (0, value & 1 != 0),
        0 => (0, false),
        1 if n < 32 => (value >> n, value & (1 << (n - 1)) != 0),
        1 if n == 32 => (0, value >> 31 != 0),
        1 => (0, false),
        2 if n < 32 => (((value as i32) >> n) as u32, value & (1 << (n - 1)) != 0),
        2 => (((value as i32) >> 31) as u32, value >> 31 != 0),
        _ => {
            let m = n & 31;
            if m == 0 {
                (value, value >> 31 != 0)
            } else {
                (value.rotate_right(m), value & (1 << (m - 1)) != 0)
            }
        }
    }
}

impl Sim {
    /// A register read by the instruction at `pc` (the PC reads as pc + 8).
    fn get(&self, r: u32, pc: u32) -> u32 {
        if r == 15 { pc.wrapping_add(8) } else { self.r[r as usize] }
    }
    /// A branch or PC write: ARM state only.
    fn jump(&mut self, target: u32) -> Option<()> {
        if target & 3 != 0 {
            return None;
        }
        self.r[15] = target;
        Some(())
    }
    /// Executes the instruction `word` at `pc` (which must equal r15) and
    /// leaves r15 at the next instruction.
    pub fn step(&mut self, pc: u32, word: u32, memory: &mut dyn Memory) -> Option<()> {
        if self.r[15] != pc || pc & 3 != 0 {
            return None;
        }
        let cond = word >> 28;
        if cond == 15 {
            // DSB, DMB, ISB only.
            if word & 0xffff_ffc0 != 0xf57f_f040 || (word >> 4) & 15 > 6 {
                return None;
            }
            self.r[15] = pc.wrapping_add(4);
            return Some(());
        }
        let known = self.decode_known(word);
        if !known {
            return None;
        }
        if !condition(cond, self.cpsr) {
            self.r[15] = pc.wrapping_add(4);
            return Some(());
        }
        self.r[15] = pc.wrapping_add(4);
        self.execute(pc, word, memory)
    }
    /// Classes this interpreter executes (checked even when the condition fails,
    /// so an unsupported instruction is never accepted on a skipped path).
    fn decode_known(&self, word: u32) -> bool {
        let class = (word >> 25) & 7;
        match class {
            0 | 1 => true,
            2 | 3 => true,
            4 | 5 => true,
            _ => false,
        }
    }
    fn execute(&mut self, pc: u32, word: u32, memory: &mut dyn Memory) -> Option<()> {
        let rd = (word >> 12) & 15;
        let rn = (word >> 16) & 15;
        let rm = word & 15;
        let carry = self.cpsr & C != 0;
        match (word >> 25) & 7 {
            5 => {
                let offset = ((word << 8) as i32 >> 6) as u32;
                if word & (1 << 24) != 0 {
                    self.r[14] = pc.wrapping_add(4);
                }
                self.jump(pc.wrapping_add(8).wrapping_add(offset))
            }
            4 => self.block(pc, word, memory),
            2 | 3 => {
                if (word >> 25) & 7 == 3 && word & 0x10 != 0 {
                    return self.media(word);
                }
                let offset = if word & (1 << 25) == 0 {
                    word & 0xfff
                } else {
                    if rm == 15 {
                        return None;
                    }
                    shift_immediate(self.r[rm as usize], (word >> 5) & 3, (word >> 7) & 31, carry).0
                };
                let size = if word & (1 << 22) != 0 { 1 } else { 4 };
                self.transfer(pc, word, offset, size, false)
                    .and_then(|plan| self.finish_transfer(pc, plan, memory))
            }
            1 => {
                let opcode = (word >> 21) & 15;
                let flags = word & (1 << 20) != 0;
                if (8..=11).contains(&opcode) && !flags {
                    let imm16 = ((word >> 4) & 0xf000) | (word & 0xfff);
                    return match word & 0x0ff0_0000 {
                        0x0300_0000 if rd != 15 => {
                            self.r[rd as usize] = imm16;
                            Some(())
                        }
                        0x0340_0000 if rd != 15 => {
                            self.r[rd as usize] = (self.r[rd as usize] & 0xffff) | (imm16 << 16);
                            Some(())
                        }
                        // NOP, YIELD.
                        0x0320_0000 if word & 0x0fff_fffe == 0x0320_f000 => Some(()),
                        _ => None,
                    };
                }
                let rotate = ((word >> 8) & 15) * 2;
                let value = (word & 0xff).rotate_right(rotate);
                let shifter_carry = if rotate == 0 { carry } else { value >> 31 != 0 };
                self.data(pc, word, value, shifter_carry)
            }
            _ => {
                // Class 0: multiplies, extra loads/stores, miscellaneous, data processing.
                if word & 0x90 == 0x90 {
                    if (word >> 5) & 3 == 0 {
                        return self.multiply(word);
                    }
                    return self.extra(pc, word, memory);
                }
                let opcode = (word >> 21) & 15;
                let flags = word & (1 << 20) != 0;
                if (8..=11).contains(&opcode) && !flags {
                    // Miscellaneous: BX Rm only.
                    if word & 0x0fff_fff0 == 0x012f_ff10 && rm != 15 {
                        return self.jump(self.r[rm as usize]);
                    }
                    return None;
                }
                let (value, shifter_carry) = if word & 0x10 == 0 {
                    shift_immediate(self.get(rm, pc), (word >> 5) & 3, (word >> 7) & 31, carry)
                } else {
                    let rs = (word >> 8) & 15;
                    if rm == 15 || rs == 15 || rn == 15 || rd == 15 {
                        return None;
                    }
                    shift_register(self.r[rm as usize], (word >> 5) & 3, self.r[rs as usize], carry)
                };
                self.data(pc, word, value, shifter_carry)
            }
        }
    }
    fn data(&mut self, pc: u32, word: u32, b: u32, shifter_carry: bool) -> Option<()> {
        let opcode = (word >> 21) & 15;
        let flags = word & (1 << 20) != 0;
        let rd = (word >> 12) & 15;
        let a = self.get((word >> 16) & 15, pc);
        let carry = self.cpsr & C != 0;
        let logical = |result: u32| (result, shifter_carry, None);
        let (result, c, v) = match opcode {
            0 | 8 => logical(a & b),
            1 | 9 => logical(a ^ b),
            2 | 10 => {
                let (r, c, v) = add_with_carry(a, !b, true);
                (r, c, Some(v))
            }
            3 => {
                let (r, c, v) = add_with_carry(b, !a, true);
                (r, c, Some(v))
            }
            4 | 11 => {
                let (r, c, v) = add_with_carry(a, b, false);
                (r, c, Some(v))
            }
            5 => {
                let (r, c, v) = add_with_carry(a, b, carry);
                (r, c, Some(v))
            }
            6 => {
                let (r, c, v) = add_with_carry(a, !b, carry);
                (r, c, Some(v))
            }
            7 => {
                let (r, c, v) = add_with_carry(b, !a, carry);
                (r, c, Some(v))
            }
            12 => logical(a | b),
            13 => logical(b),
            14 => logical(a & !b),
            _ => logical(!b),
        };
        let test = (8..=11).contains(&opcode);
        if rd == 15 && !test {
            // MOV PC, LR style returns; the flag-setting form restores CPSR.
            if flags {
                return None;
            }
            return self.jump(result);
        }
        if !test {
            self.r[rd as usize] = result;
        }
        if flags {
            let mut cpsr = self.cpsr & !(N | Z | C);
            cpsr |= result & N;
            if result == 0 {
                cpsr |= Z;
            }
            if c {
                cpsr |= C;
            }
            if let Some(v) = v {
                cpsr = (cpsr & !V) | if v { V } else { 0 };
            }
            self.cpsr = cpsr;
        }
        Some(())
    }
    fn multiply(&mut self, word: u32) -> Option<()> {
        let rd = (word >> 16) & 15;
        let ra = (word >> 12) & 15;
        let rs = (word >> 8) & 15;
        let rm = word & 15;
        if [rd, rs, rm].contains(&15) {
            return None;
        }
        let product = self.r[rm as usize].wrapping_mul(self.r[rs as usize]);
        let result = match word & 0x0fe0_00f0 {
            0x0000_0090 => product,
            0x0020_0090 if ra != 15 => product.wrapping_add(self.r[ra as usize]),
            _ => return None,
        };
        self.r[rd as usize] = result;
        if word & (1 << 20) != 0 {
            self.cpsr = (self.cpsr & !(N | Z)) | (result & N) | if result == 0 { Z } else { 0 };
        }
        Some(())
    }
    fn media(&mut self, word: u32) -> Option<()> {
        let rd = (word >> 12) & 15;
        let rm = word & 15;
        if rd == 15 || rm == 15 {
            return None;
        }
        let value = self.r[rm as usize];
        let result = match word & 0x0fff_03f0 {
            0x06ef_0070 => (value.rotate_right(((word >> 10) & 3) * 8)) & 0xff,
            0x06ff_0070 => (value.rotate_right(((word >> 10) & 3) * 8)) & 0xffff,
            0x06af_0070 => (value.rotate_right(((word >> 10) & 3) * 8)) as u8 as i8 as i32 as u32,
            0x06bf_0070 => (value.rotate_right(((word >> 10) & 3) * 8)) as u16 as i16 as i32 as u32,
            _ => {
                let width = ((word >> 16) & 31) + 1;
                let lsb = (word >> 7) & 31;
                if lsb + width > 32 {
                    return None;
                }
                let field = (value >> lsb) & (u32::MAX >> (32 - width));
                match word & 0x0fe0_0070 {
                    0x07e0_0050 => field,
                    0x07a0_0050 => ((field << (32 - width)) as i32 >> (32 - width)) as u32,
                    _ => return None,
                }
            }
        };
        self.r[rd as usize] = result;
        Some(())
    }
    /// Address and writeback of a single transfer: (address, writeback base,
    /// transfer register, load, size, signed).
    fn transfer(&self, pc: u32, word: u32, offset: u32, size: u32, signed: bool) -> Option<Transfer> {
        let p = word & (1 << 24) != 0;
        let u = word & (1 << 23) != 0;
        let w = word & (1 << 21) != 0;
        let load = word & (1 << 20) != 0;
        let rn = (word >> 16) & 15;
        let rt = (word >> 12) & 15;
        if !p && w {
            return None; // user-mode (T) forms
        }
        let writeback = !p || w;
        if writeback && (rn == 15 || (rn == rt && load)) {
            return None;
        }
        let base = self.get(rn, pc);
        let moved = if u { base.wrapping_add(offset) } else { base.wrapping_sub(offset) };
        Some(Transfer {
            address: if p { moved } else { base },
            writeback: writeback.then_some((rn, moved)),
            rt,
            load,
            size,
            signed,
        })
    }
    fn finish_transfer(&mut self, pc: u32, t: Transfer, memory: &mut dyn Memory) -> Option<()> {
        if t.address & (t.size.min(4) - 1) != 0 {
            return None;
        }
        if t.size == 8 {
            // LDRD/STRD: an even register pair below r14.
            if t.rt & 1 != 0 || t.rt >= 14 {
                return None;
            }
            if t.load {
                if t.writeback.is_some_and(|(rn, _)| rn == t.rt || rn == t.rt + 1) {
                    return None;
                }
                let low = memory.load(t.address, 4)?;
                let high = memory.load(t.address.wrapping_add(4), 4)?;
                self.r[t.rt as usize] = low;
                self.r[t.rt as usize + 1] = high;
            } else if !memory.store_same(t.address, 4, self.r[t.rt as usize])
                || !memory.store_same(t.address.wrapping_add(4), 4, self.r[t.rt as usize + 1])
            {
                return None;
            }
        } else if t.load {
            let mut value = memory.load(t.address, t.size)?;
            if t.signed {
                value = match t.size {
                    1 => value as u8 as i8 as i32 as u32,
                    _ => value as u16 as i16 as i32 as u32,
                };
            }
            if let Some((rn, moved)) = t.writeback {
                self.r[rn as usize] = moved;
            }
            if t.rt == 15 {
                if t.size != 4 {
                    return None;
                }
                return self.jump(value);
            }
            self.r[t.rt as usize] = value;
            return Some(());
        } else {
            if t.rt == 15 {
                return None;
            }
            let value = self.get(t.rt, pc);
            let mask = if t.size == 4 { u32::MAX } else { (1 << (t.size * 8)) - 1 };
            if !memory.store_same(t.address, t.size, value & mask) {
                return None;
            }
        }
        if let Some((rn, moved)) = t.writeback {
            self.r[rn as usize] = moved;
        }
        Some(())
    }
    fn extra(&mut self, pc: u32, word: u32, memory: &mut dyn Memory) -> Option<()> {
        let load = word & (1 << 20) != 0;
        let offset = if word & (1 << 22) != 0 {
            ((word >> 4) & 0xf0) | (word & 0xf)
        } else {
            let rm = word & 15;
            if rm == 15 {
                return None;
            }
            self.r[rm as usize]
        };
        let (size, signed, as_load) = match ((word >> 5) & 3, load) {
            (1, true) => (2, false, true),
            (2, true) => (1, true, true),
            (3, true) => (2, true, true),
            (1, false) => (2, false, false),
            (2, false) => (8, false, true),  // LDRD
            (3, false) => (8, false, false), // STRD
            _ => return None,
        };
        // LDRD has L clear in the encoding: present it to `transfer` as a load.
        let word = if as_load { word | (1 << 20) } else { word & !(1 << 20) };
        let t = self.transfer(pc, word, offset, size, signed)?;
        self.finish_transfer(pc, t, memory)
    }
    fn block(&mut self, _pc: u32, word: u32, memory: &mut dyn Memory) -> Option<()> {
        let p = word & (1 << 24) != 0;
        let u = word & (1 << 23) != 0;
        let s = word & (1 << 22) != 0;
        let w = word & (1 << 21) != 0;
        let load = word & (1 << 20) != 0;
        let rn = (word >> 16) & 15;
        let list = word & 0xffff;
        if s || rn == 15 || list == 0 {
            return None;
        }
        let count = list.count_ones();
        let base = self.r[rn as usize];
        let lowest = match (u, p) {
            (true, false) => base,
            (true, true) => base.wrapping_add(4),
            (false, false) => base.wrapping_sub(4 * count).wrapping_add(4),
            (false, true) => base.wrapping_sub(4 * count),
        };
        if lowest & 3 != 0 {
            return None;
        }
        let moved = if u { base.wrapping_add(4 * count) } else { base.wrapping_sub(4 * count) };
        let in_list = list & (1 << rn) != 0;
        if load {
            if w && in_list {
                return None;
            }
            let mut address = lowest;
            let mut values = [0u32; 16];
            for r in 0..16 {
                if list & (1 << r) != 0 {
                    values[r] = memory.load(address, 4)?;
                    address = address.wrapping_add(4);
                }
            }
            if w {
                self.r[rn as usize] = moved;
            }
            for r in 0..15 {
                if list & (1 << r) != 0 {
                    self.r[r] = values[r];
                }
            }
            if list & (1 << 15) != 0 {
                return self.jump(values[15]);
            }
        } else {
            if list & (1 << 15) != 0 || (w && in_list && list & ((1 << rn) - 1) != 0) {
                return None;
            }
            let mut address = lowest;
            for r in 0..15 {
                if list & (1 << r) != 0 {
                    if !memory.store_same(address, 4, self.r[r]) {
                        return None;
                    }
                    address = address.wrapping_add(4);
                }
            }
            if w {
                self.r[rn as usize] = moved;
            }
        }
        Some(())
    }
}
struct Transfer {
    address: u32,
    writeback: Option<(u32, u32)>,
    rt: u32,
    load: bool,
    size: u32,
    signed: bool,
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeMap;
    /// Word-granular test memory with one device word.
    struct Ram {
        words: BTreeMap<u32, u32>,
        device: (u32, u32),
        device_reads: u32,
    }
    impl Memory for Ram {
        fn load(&mut self, address: u32, size: u32) -> Option<u32> {
            if address == self.device.0 {
                self.device_reads += 1;
                return Some(self.device.1);
            }
            let word = *self.words.get(&(address & !3))?;
            let shift = (address & 3) * 8;
            Some(match size {
                4 => word,
                2 => (word >> shift) & 0xffff,
                _ => (word >> shift) & 0xff,
            })
        }
        fn store_same(&mut self, address: u32, size: u32, value: u32) -> bool {
            self.load(address, size) == Some(value) && address != self.device.0
        }
    }
    fn run(sim: &mut Sim, path: &[(u32, u32)], ram: &mut Ram) -> Option<()> {
        for &(pc, word) in path {
            sim.step(pc, word, ram)?;
        }
        Some(())
    }
    /// The X-E4 shape: a frame-keeping read helper called from a poll loop that
    /// spills the value to a local and reloads it.
    fn helper_loop() -> Vec<(u32, u32)> {
        vec![
            (0x5ac6c, 0xe28bd000), // add sp, fp, #0
            (0x5ac70, 0xe49db004), // pop {fp}
            (0x5ac74, 0xe12fff1e), // bx lr
            (0x11e02a4, 0xe50b0010), // str r0, [fp, #-16]
            (0x11e02a8, 0xe51b3010), // ldr r3, [fp, #-16]
            (0x11e02ac, 0xe3130007), // tst r3, #7
            (0x11e02b0, 0x1afffff9), // bne 0x11e029c
            (0x11e029c, 0xe1a00004), // mov r0, r4
            (0x11e02a0, 0xebb9ea6e), // bl 0x5ac60
            (0x5ac60, 0xe52db004), // push {fp}
            (0x5ac64, 0xe28db000), // add fp, sp, #0
            (0x5ac68, 0xe5900000), // ldr r0, [r0]
        ]
    }
    fn helper_state() -> (Sim, Ram) {
        let mut r = [0u32; 16];
        let (sp, caller_fp, device) = (0x2000_1000u32, 0x2000_1100u32, 0xfff6_c204u32);
        r[0] = 1; // the value the read returned
        r[3] = 1;
        r[4] = device;
        r[11] = sp - 4; // fp = sp after the push
        r[13] = sp - 4;
        r[14] = 0x11e02a4;
        r[15] = 0x5ac6c;
        let mut words = BTreeMap::new();
        words.insert(sp - 4, caller_fp); // pushed caller fp
        words.insert(caller_fp - 16, 1); // the spilled value
        (Sim { r, cpsr: 0x6000_01d3 & !Z }, Ram { words, device: (device, 1), device_reads: 0 })
    }
    #[test]
    fn helper_poll_is_a_fixed_point() {
        let (mut sim, mut ram) = helper_state();
        let start = (sim.r, sim.cpsr);
        run(&mut sim, &helper_loop(), &mut ram).expect("replays");
        assert_eq!((sim.r, sim.cpsr), start);
        assert_eq!(ram.device_reads, 1);
    }
    #[test]
    fn a_changing_store_or_wrong_path_refuses() {
        let (mut sim, mut ram) = helper_state();
        let sp = 0x2000_1000u32;
        // The spilled local holds an older value: the store would change memory.
        ram.words.insert(0x2000_1100 - 16, 0);
        assert!(run(&mut sim, &helper_loop(), &mut ram).is_none());
        // The branch would not be taken (device reads 0): the path differs.
        let (mut sim, mut ram) = helper_state();
        ram.device.1 = 0;
        sim.r[0] = 0;
        sim.r[3] = 0;
        ram.words.insert(0x2000_1100 - 16, 0);
        assert!(run(&mut sim, &helper_loop(), &mut ram).is_none());
        let _ = sp;
    }
    #[test]
    fn arithmetic_flags_and_shifts() {
        let mut ram = Ram { words: BTreeMap::new(), device: (0, 0), device_reads: 0 };
        let mut sim = Sim { r: [0; 16], cpsr: 0x1d3 };
        sim.r[1] = 5;
        sim.r[15] = 0x1000;
        // subs r0, r1, #5 -> 0, Z and C set
        sim.step(0x1000, 0xe2510005, &mut ram).unwrap();
        assert_eq!((sim.r[0], sim.cpsr & (N | Z | C | V)), (0, Z | C));
        // cmp r1, #6 -> negative, borrow (C clear)
        sim.step(0x1004, 0xe3510006, &mut ram).unwrap();
        assert_eq!(sim.cpsr & (N | Z | C | V), N);
        // mov r2, r1, lsl #3
        sim.step(0x1008, 0xe1a02181, &mut ram).unwrap();
        assert_eq!(sim.r[2], 40);
        // ubfx r3, r2, #3, #2 -> (40 >> 3) & 3 = 1
        sim.step(0x100c, 0xe7e131d2, &mut ram).unwrap();
        assert_eq!(sim.r[3], 1);
        // movw r4, #0xc204 ; movt r4, #0xfff6
        sim.step(0x1010, 0xe30c4204, &mut ram).unwrap();
        sim.step(0x1014, 0xe34f4ff6, &mut ram).unwrap();
        assert_eq!(sim.r[4], 0xfff6_c204);
        // a failed condition only moves the PC: moveq r5, #1 with Z clear
        sim.step(0x1018, 0x03a05001, &mut ram).unwrap();
        assert_eq!((sim.r[5], sim.r[15]), (0, 0x101c));
        // unsupported classes refuse even when their condition fails
        assert!(sim.step(0x101c, 0x0e110f10, &mut ram).is_none()); // mrceq
        let mut sim2 = Sim { r: [0; 16], cpsr: 0x1d3 };
        sim2.r[15] = 0x2000;
        assert!(sim2.step(0x2000, 0xef000000, &mut ram).is_none()); // svc
    }
    #[test]
    fn push_pop_round_trip_only_when_memory_already_holds_it() {
        let mut words = BTreeMap::new();
        words.insert(0x3000 - 8, 7);
        words.insert(0x3000 - 4, 0x1234);
        let mut ram = Ram { words, device: (0, 0), device_reads: 0 };
        let mut sim = Sim { r: [0; 16], cpsr: 0x1d3 };
        sim.r[4] = 7;
        sim.r[14] = 0x1234;
        sim.r[13] = 0x3000;
        sim.r[15] = 0x100;
        sim.step(0x100, 0xe92d4010, &mut ram).unwrap(); // push {r4, lr}
        assert_eq!(sim.r[13], 0x3000 - 8);
        sim.step(0x104, 0xe8bd8010, &mut ram).unwrap(); // pop {r4, pc}
        assert_eq!((sim.r[13], sim.r[15], sim.r[4]), (0x3000, 0x1234, 7));
        sim.r[4] = 8;
        sim.r[15] = 0x100;
        assert!(sim.step(0x100, 0xe92d4010, &mut ram).is_none()); // would write 8 over 7
    }
}
