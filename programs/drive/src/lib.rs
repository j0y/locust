//! Motor control: applies the planner's wheel speeds, stops if they go stale,
//! publishes odometry, and works out from the accelerometer how fast the
//! robot can change speed.
#![no_std]

use fleet_msgs::{CmdVel, Limits, Odometry};
use robot_sdk::dev::{accelerometer, encoder, locator, motor, Encoder};
use robot_sdk::{bus, sys, Fault, State};

const MAX_SPEED: i32 = 2000; // mm/s
const CMD_TIMEOUT_MS: u64 = 300;
/// A wheel this far from its commanded speed, mm/s, is still being pushed
/// towards it as hard as the motor can.
const SHORT: i32 = 100;
/// Readings outside this range, mm/s², are not the motors' doing: below it
/// is noise or a dead sensor, above it the robot hit something.
const BELIEVABLE: core::ops::RangeInclusive<i32> = 200..=12_000;
/// Share of each new reading in the running average.
const BLEND: f32 = 0.2;

struct Drive {
    last: Encoder,
    primed: bool,
    /// Wheel speeds the motors were given on the previous tick, mm/s.
    sent: (i32, i32),
    limits: Limits,
}
static S: State<Drive> =
    State::new(Drive { last: Encoder { left: 0, right: 0 }, primed: false, sent: (0, 0), limits: Limits { accel: 0.0, samples: 0 } });

impl Drive {
    /// `short_*`: how far each wheel still is from the speed it was told to
    /// reach, mm/s. `forward`: what the accelerometer read meanwhile, mm/s².
    /// If both motors were flat out pushing the same way, that reading is
    /// the most the robot can do in a straight line with what it carries.
    fn learn(&mut self, short_left: i32, short_right: i32, forward: i32) {
        let same_way = (short_left > SHORT && short_right > SHORT) || (short_left < -SHORT && short_right < -SHORT);
        // Motors that also have to turn the robot push it along less hard.
        let straight = (short_left - short_right).abs() * 4 <= (short_left + short_right).abs();
        let with_the_motors = (forward > 0) == (short_left > 0);
        if !(same_way && straight && with_the_motors && BELIEVABLE.contains(&forward.abs())) {
            return;
        }
        let a = forward.abs() as f32 * 1e-3;
        let l = &mut self.limits;
        l.accel = if l.samples == 0 { a } else { l.accel + BLEND * (a - l.accel) };
        l.samples = l.samples.saturating_add(1);
    }
}

fn init() {}

fn tick() -> Result<(), Fault> {
    let s = S.get();
    let tick_ms = sys::tick_ms() as u64;

    // A missing or stale command stops the wheels.
    let cmd = bus::fresh::<CmdVel>(CMD_TIMEOUT_MS / tick_ms).unwrap_or_default();
    let (left, right) = (cmd.left.clamp(-MAX_SPEED, MAX_SPEED), cmd.right.clamp(-MAX_SPEED, MAX_SPEED));
    motor::set(left, right)?;

    let pose = locator::read()?;
    let enc = encoder::read()?;
    let v = if s.primed {
        // 0.1 mm steps per tick -> mm/s
        let speed = |steps: i32| steps * 100 / tick_ms as i32;
        let (wheel_left, wheel_right) = (speed(enc.left.wrapping_sub(s.last.left)), speed(enc.right.wrapping_sub(s.last.right)));
        // The robot drives on without an accelerometer; it just learns nothing.
        if let Ok(acc) = accelerometer::read() {
            s.learn(s.sent.0 - wheel_left, s.sent.1 - wheel_right, acc.forward);
        }
        (wheel_left + wheel_right) as f32 * 0.5e-3
    } else {
        0.0
    };
    s.last = enc;
    s.primed = true;
    s.sent = (left, right);

    bus::publish(&Odometry {
        x: pose.x_mm as f32 * 1e-3,
        y: pose.y_mm as f32 * 1e-3,
        theta: pose.theta_mrad as f32 * 1e-3,
        v,
    });
    bus::publish(&s.limits);
    Ok(())
}

robot_sdk::program!(init: init, tick: tick);
