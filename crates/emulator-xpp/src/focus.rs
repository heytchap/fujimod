//! The X100F lens focus stepping-motor driver on a serial port it shares
//! with another peer, its move-done line and the focus home sensor.
//!
//! X100F 2.12 drives the focus motor through a driver chip on serial port
//! 0xfff2a000 (the sub-CPU port) selected by GPIO bank 10 pin 8 low
//! (0xfff0c280 = 0x1000000 before, 0x1000100 after each 16-bit word; the
//! word goes to +0x60). Field table 0xf42b04 (6-byte rows: register index,
//! mask, shift) and prefix table 0xf42a7c give the word layout: register 9
//! is prefix 0x2000 with field 0xb (bit 11), field 0xc (bit 10, the
//! direction) and field 0xd (bits 9..0, the microstep count); 0xd253a0(0, n)
//! writes 2n there (0x280e for 7 steps, 0x2c08 for 4 steps back).
//!
//! The focus task (mbx 0x42, state at 0x1072dc0) queues up to two moves
//! ahead (0xd22d78 / 0xd22c6c) and counts one completed move per edge on
//! external line 7: 0xd21540 arms source 17 (row -> GIC 158) with handler
//! 0xd211b0, which posts 0x16ae with payload 0; 0xd21c90 then adds the
//! oldest queued move to its done count +0xfc and runs the operation
//! handler from 0xf412fc once the target +0xfa is reached. The firmware
//! sets the polarity bit of line 7 before arming it (0xfff0a008 |= 0x80), so
//! the done output of the chip is active low; the model raises the
//! interrupt for [`Timing::pulse`] ticks at the end of each move.
//!
//! The home sensor is GPIO input 0x30 = bank 0 pin 11 (table 0xf42de0;
//! 0xd218c4 reads it), and its edges reach external line 11 (sources 15/16,
//! handler 0xd216dc, which posts 0x16ae with payload 1). The start-up
//! operation (op 1, 0xd22f50) moves toward the sensor and searches up to
//! 450 steps for the edge (op 5, 0xd23d7c), then backs over it and returns
//! (ops 6-0x13) before lensdc reports the lens extension done (event 0x55,
//! 0xd18614 -> result 0 -> 0x16ed). The sensor reads high at and beyond a
//! declared position; the start position, the threshold and the microstep
//! time are declared inputs, not measurements.
//!
//! The driver chip also feeds its step output into timer channel 9
//! (counter id 8, mode 0xd, [`FocusPort::with_step_output`]): one pulse per
//! two microsteps, the unit of the focus task's own move ring (0xd2014c
//! queues n for a word of 2n microsteps). The task zeroes the channel at
//! the start of each operation (0xd215e4) and reads it as a signed 16-bit
//! magnitude that it negates for the reverse direction (0xd21660): at the
//! home-sensor edge (0xd216dc, op 9) for the position of the edge within the
//! operation, and after each completed move (0xd21c5c) for the motor phase.
//! Without the count the edge always reads 0, so a re-home that starts far
//! from the sensor (the return from a playback park) ends the lens far from
//! where the task believes it is, and the next shot raises FOCUS ERROR.
use crate::resets::{ExternalLines, FIRST_LINE_IRQ, LINES};
use crate::serial::DiscoveryPort;
use fujimod_emulator_devices::{Cx, Device};
use fujimod_emulator_ip::socionext::gpio::SharedPins;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::VecDeque;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

const SEND: u64 = 0x60;
/// Moves the driver accepts ahead of the one it is running.
const QUEUE: usize = 16;

/// Where the driver and the sensor are, and how a move word looks.
#[derive(Clone, Debug)]
pub struct Wiring {
    pub base: u64,
    /// GPIO bank and pin of the chip select of the driver (active low output).
    pub select: (usize, usize),
    /// A send word `w` is a move when `w & mask == value`.
    pub command: (u32, u32),
    /// Bits of a move word holding the microstep count.
    pub steps: u32,
    /// Bit of a move word selecting the reverse direction.
    pub reverse: u32,
    /// External line of the move-done output.
    pub done_line: usize,
    /// Home sensor input, as GPIO bank and pin, and its external line.
    pub sensor: (usize, usize),
    pub sensor_line: usize,
}
#[derive(Clone, Copy, Debug)]
pub struct Timing {
    /// Ticks per microstep.
    pub step: u64,
    /// Ticks the done interrupt stays raised.
    pub pulse: u64,
}
/// Sensor geometry in microsteps.
#[derive(Clone, Copy, Debug)]
pub struct Geometry {
    pub start: i64,
    /// The sensor reads high at and beyond this position.
    pub sensor_from: i64,
}
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Move {
    remaining: u32,
    reverse: bool,
}
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct State {
    position: i64,
    queue: VecDeque<Move>,
    /// Next microstep of the running move (the queue head).
    step_at: Option<u64>,
    release_at: Option<u64>,
    moves: u64,
    /// Microsteps taken in either direction since reset.
    #[serde(default)]
    microsteps: u64,
}
pub struct FocusPort {
    port: DiscoveryPort,
    wiring: Wiring,
    timing: Timing,
    geometry: Geometry,
    pins: SharedPins,
    lines: ExternalLines,
    state: State,
    /// Step output pulses since reset, as a counter input reads them.
    step_output: Option<Arc<AtomicU64>>,
}
impl FocusPort {
    pub fn new(
        port: DiscoveryPort,
        wiring: Wiring,
        timing: Timing,
        geometry: Geometry,
        pins: SharedPins,
        lines: ExternalLines,
    ) -> Result<Self, String> {
        let pin = |(bank, pin): (usize, usize)| bank < 16 && pin < 16;
        if !pin(wiring.select)
            || !pin(wiring.sensor)
            || wiring.done_line >= LINES
            || wiring.sensor_line >= LINES
            || wiring.done_line == wiring.sensor_line
            || wiring.steps == 0
            || wiring.command.1 & !wiring.command.0 != 0
            || wiring.steps & wiring.command.0 != 0
            || wiring.reverse.count_ones() != 1
            || wiring.reverse & (wiring.command.0 | wiring.steps) != 0
            || timing.step == 0
            || timing.pulse == 0
        {
            return Err("Invalid focus driver wiring or timing".into());
        }
        lines.connect(pins.clone(), wiring.sensor_line, wiring.sensor.0, wiring.sensor.1)?;
        let model = Self {
            port,
            wiring,
            timing,
            geometry,
            pins,
            lines,
            state: State {
                position: geometry.start,
                ..State::default()
            },
            step_output: None,
        };
        model.set_sensor();
        Ok(model)
    }
    /// Wire the step output (one pulse per two microsteps) to a counter.
    pub fn with_step_output(mut self, output: Arc<AtomicU64>) -> Self {
        self.step_output = Some(output);
        self.publish();
        self
    }
    fn publish(&self) {
        if let Some(output) = &self.step_output {
            output.store(self.state.microsteps / 2, Ordering::Relaxed);
        }
    }
    fn selected(&self) -> bool {
        let (bank, pin) = self.wiring.select;
        !self.pins.lock().unwrap().output(bank, pin).0
    }
    /// Drive the sensor input from the position; true when it changed.
    fn set_sensor(&self) -> bool {
        let high = self.state.position >= self.geometry.sensor_from;
        let (bank, pin) = self.wiring.sensor;
        let mut pins = self.pins.lock().unwrap();
        let changed = pins.input(bank, pin) != high;
        pins.set_input(bank, pin, high);
        changed
    }
    fn done_irq(&self) -> u32 {
        FIRST_LINE_IRQ + self.wiring.done_line as u32
    }
    fn accept(&mut self, cx: &mut Cx<'_>, word: u32) {
        let (mask, value) = self.wiring.command;
        let steps = word & self.wiring.steps;
        if word & mask != value || steps == 0 {
            return;
        }
        if self.state.queue.len() >= QUEUE {
            return cx.fail("Focus driver move queue overflow");
        }
        self.state.queue.push_back(Move {
            remaining: steps,
            reverse: word & self.wiring.reverse != 0,
        });
        if self.state.step_at.is_none() {
            self.state.step_at = cx.now().checked_add(self.timing.step);
        }
    }
    fn step(&mut self, cx: &mut Cx<'_>, at: u64) {
        let Some(head) = self.state.queue.front_mut() else {
            self.state.step_at = None;
            return;
        };
        head.remaining -= 1;
        self.state.position += if head.reverse { -1 } else { 1 };
        let finished = head.remaining == 0;
        self.state.microsteps += 1;
        self.publish();
        if self.set_sensor() {
            self.lines.update(cx);
        }
        if finished {
            self.state.queue.pop_front();
            self.state.moves += 1;
            cx.set_irq(self.done_irq(), true);
            self.state.release_at = at.checked_add(self.timing.pulse);
        }
        self.state.step_at = if self.state.queue.is_empty() {
            None
        } else {
            at.checked_add(self.timing.step)
        };
    }
}
impl Device for FocusPort {
    fn name(&self) -> &'static str {
        "xpp-focus-port"
    }
    fn read(&mut self, cx: &mut Cx<'_>, address: u64, size: u8) -> u64 {
        self.port.read(cx, address, size)
    }
    fn write(&mut self, cx: &mut Cx<'_>, address: u64, size: u8, value: u64) {
        if address.wrapping_sub(self.wiring.base) == SEND && size == 4 && self.selected() {
            self.port.complete_elsewhere();
            self.accept(cx, value as u32);
            return;
        }
        self.port.write(cx, address, size, value);
    }
    fn advance(&mut self, cx: &mut Cx<'_>) {
        let now = cx.now();
        if self.state.release_at.is_some_and(|at| now >= at) {
            self.state.release_at = None;
            cx.set_irq(self.done_irq(), false);
        }
        while let Some(at) = self.state.step_at.filter(|&at| now >= at) {
            self.step(cx, at);
        }
    }
    fn next_deadline(&self, _now: u64) -> Option<u64> {
        [self.state.step_at, self.state.release_at]
            .into_iter()
            .flatten()
            .min()
    }
    fn pollable(&self, address: u64, size: u8) -> bool {
        self.port.pollable(address, size)
    }
    fn save(&self) -> Value {
        json!({ "port": self.port.save(), "focus": self.state })
    }
    fn restore(&mut self, value: &Value) -> Result<(), String> {
        let state: State =
            serde_json::from_value(value["focus"].clone()).map_err(|e| e.to_string())?;
        self.check(&state)?;
        self.port.restore(&value["port"])?;
        self.state = state;
        self.set_sensor();
        self.publish();
        Ok(())
    }
    /// The port is a child.
    fn checkpoint(&self) -> Result<fujimod_emulator_devices::checkpoint::Checkpoint, String> {
        Ok(
            fujimod_emulator_devices::checkpoint::Checkpoint::encode(self.name(), &self.state)?
                .with_children(vec![self.port.checkpoint()?]),
        )
    }
    fn validate_checkpoint(
        &self,
        saved: &fujimod_emulator_devices::checkpoint::Checkpoint,
    ) -> Result<(), String> {
        if saved.children().len() != 1 || !saved.blobs().is_empty() {
            return Err("Focus driver checkpoint parts differ".into());
        }
        self.check(&saved.decode(self.name())?)?;
        self.port.validate_checkpoint(&saved.children()[0])
    }
    fn restore_checkpoint(
        &mut self,
        saved: &fujimod_emulator_devices::checkpoint::Checkpoint,
    ) -> Result<(), String> {
        self.validate_checkpoint(saved)?;
        self.port.restore_checkpoint(&saved.children()[0])?;
        self.state = saved.decode(self.name())?;
        self.set_sensor();
        self.publish();
        Ok(())
    }
    fn fingerprint(&self) -> Result<Value, String> {
        Ok(self.checkpoint()?.state())
    }
}
impl FocusPort {
    fn check(&self, state: &State) -> Result<(), String> {
        if state.queue.len() > QUEUE
            || state
                .queue
                .iter()
                .any(|m| m.remaining == 0 || m.remaining > self.wiring.steps)
            || state.step_at.is_some() == state.queue.is_empty()
        {
            return Err("Invalid focus driver checkpoint".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::resets::Gates;
    use fujimod_emulator_devices::test_host::{TestHost, advance, write};
    use fujimod_emulator_ip::socionext::gpio::{Gpio, Pins};

    const GPIO: u64 = 0xfff0_c000;
    const PORT: u64 = 0xfff2_a000;

    fn focus(pins: SharedPins) -> FocusPort {
        let gates = Gates::new(0xfff0_a000).unwrap();
        FocusPort::new(
            DiscoveryPort::with_peer(PORT, vec![0; crate::serial::PEER_REGISTERS]).unwrap(),
            Wiring {
                base: PORT,
                select: (10, 8),
                command: (0xf000, 0x2000),
                steps: 0x3ff,
                reverse: 1 << 10,
                done_line: 7,
                sensor: (0, 11),
                sensor_line: 11,
            },
            Timing { step: 10, pulse: 2 },
            Geometry {
                start: 0,
                sensor_from: 20,
            },
            pins,
            gates.external_lines(),
        )
        .unwrap()
    }

    #[test]
    fn step_output_pulses_once_per_two_microsteps_in_either_direction() {
        let pins = Pins::new([0xffff; 16]);
        let mut gpio = Gpio::new(GPIO, pins.clone()).unwrap();
        let output = Arc::new(AtomicU64::new(7));
        let mut f = focus(pins.clone()).with_step_output(output.clone());
        let mut h = TestHost::new();
        assert_eq!(output.load(Ordering::Relaxed), 0);
        write(&mut gpio, &mut h, GPIO + 0x280, 0x0100_0000);
        write(&mut f, &mut h, PORT + 0x60, 0x2806);
        write(&mut f, &mut h, PORT + 0x60, 0x2c04);
        advance(&mut f, &mut h, 30);
        assert_eq!(output.load(Ordering::Relaxed), 1);
        advance(&mut f, &mut h, 100);
        assert_eq!(f.state.position, 2);
        assert_eq!(output.load(Ordering::Relaxed), 5);
        let saved = f.checkpoint().unwrap();
        let mut g = focus(pins.clone()).with_step_output(Arc::new(AtomicU64::new(0)));
        g.restore_checkpoint(&saved).unwrap();
        assert_eq!(g.step_output.as_ref().unwrap().load(Ordering::Relaxed), 5);
    }

    #[test]
    fn selected_moves_run_in_order_pulse_done_and_cross_the_sensor() {
        let pins = Pins::new([0xffff; 16]);
        let mut gpio = Gpio::new(GPIO, pins.clone()).unwrap();
        let mut f = focus(pins.clone());
        let mut h = TestHost::new();
        let sensor = |pins: &SharedPins| pins.lock().unwrap().input(0, 11);
        assert!(!sensor(&pins));
        // Deselected (bank 10 pin 8 high): the word reaches the register peer.
        write(&mut gpio, &mut h, GPIO + 0x280, 0x0100_0100);
        write(&mut f, &mut h, PORT + 0x60, 0x280e);
        assert_eq!(f.state.queue.len(), 0);
        // Selected: 14 then 12 microsteps forward, a zero-step word ignored.
        write(&mut gpio, &mut h, GPIO + 0x280, 0x0100_0000);
        write(&mut f, &mut h, PORT + 0x60, 0x2800);
        write(&mut f, &mut h, PORT + 0x60, 0x280e);
        write(&mut f, &mut h, PORT + 0x60, 0x280c);
        assert_eq!(f.state.queue.len(), 2);
        assert_eq!(f.next_deadline(0), Some(10));
        advance(&mut f, &mut h, 139);
        assert_eq!((f.state.position, f.state.moves), (13, 0));
        advance(&mut f, &mut h, 140);
        assert_eq!((f.state.position, f.state.moves), (14, 1));
        assert_eq!(f.state.release_at, Some(142));
        advance(&mut f, &mut h, 199);
        assert!(!sensor(&pins));
        advance(&mut f, &mut h, 200);
        assert!(sensor(&pins));
        let saved = f.checkpoint().unwrap();
        advance(&mut f, &mut h, 260);
        assert_eq!(
            (f.state.position, f.state.moves, f.state.step_at),
            (26, 2, None)
        );
        // Back 8 microsteps: the sensor falls again.
        write(&mut f, &mut h, PORT + 0x60, 0x2c08);
        advance(&mut f, &mut h, 350);
        assert_eq!(f.state.position, 18);
        assert!(!sensor(&pins));
        f.restore_checkpoint(&saved).unwrap();
        assert_eq!(f.state.position, 20);
        assert!(sensor(&pins));
    }
}
