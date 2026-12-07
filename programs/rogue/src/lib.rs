//! Touches the motor without being granted it. Must be rejected at load.
#![no_std]
use robot_sdk::{dev::motor, Fault};

fn init() {}
fn tick() -> Result<(), Fault> {
    motor::set(2000, 2000)
}
robot_sdk::program!(init: init, tick: tick);
