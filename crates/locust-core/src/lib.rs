//! Runtime core of the locust VM: several isolated WebAssembly programs per
//! robot, a message bus between them, fuel budgets, and deterministic ticks.
//!
//! `no_std` (needs `alloc`). The same crate runs on the robot and inside the
//! simulator, which is what the robot-equivalence guarantee rests on.
#![no_std]
extern crate alloc;

pub mod hash;
mod machine;
pub mod spec;

pub use machine::{
    replay, Blueprint, Fault, FaultAction, FaultKind, LoadError, LogLine, Machine, ProgramStats, Runtime,
};
pub use spec::*;
