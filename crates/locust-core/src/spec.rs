//! The machine manifest, as plain data. Parsing a file format is the host's job.

use alloc::string::String;
use alloc::vec::Vec;

/// Topic the runtime publishes program faults on (bounded queue).
pub const FAULT_TOPIC: &str = "sys.fault";
pub const FAULT_MSG_SIZE: u32 = 12;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TopicKind {
    /// New messages overwrite old ones.
    Latest,
    /// Per-subscriber bounded queue; when full the oldest message is dropped.
    Queue { capacity: u16 },
}

#[derive(Clone, Debug)]
pub struct TopicSpec {
    pub name: String,
    /// Exact message size in bytes.
    pub size: u32,
    pub kind: TopicKind,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeviceKind {
    /// Sensor register: latched by the host, read by programs.
    Input { size: u32 },
    /// Actuator register: written by programs, applied at commit.
    Output { size: u32 },
    /// Packet link (radio): per-program receive queue, shared send queue.
    Packet { max_len: u32, rx_capacity: u16, tx_capacity: u16 },
}

#[derive(Clone, Debug)]
pub struct DeviceSpec {
    pub name: String,
    pub kind: DeviceKind,
}

/// What happens once a program has faulted more than `fault_limit` times.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OnLimit {
    HaltProgram,
    /// All output registers are zeroed (wheels stop) and nothing runs again.
    HaltMachine,
}

#[derive(Clone, Debug)]
pub struct ProgramSpec {
    pub name: String,
    /// Key into the module set given to `Runtime::compile`.
    pub module: String,
    pub period_ticks: u32,
    /// Runs on ticks where `tick % period_ticks == phase`.
    pub phase: u32,
    /// Fuel per activation.
    pub budget: u64,
    pub memory_bytes: u32,
    pub devices: Vec<String>,
    pub subscribe: Vec<String>,
    pub publish: Vec<String>,
    /// Faults tolerated (each followed by a restart) before `on_limit` applies.
    pub fault_limit: u32,
    pub on_limit: OnLimit,
}

/// A participant that is not WebAssembly (vision, vendor driver). The host
/// publishes on its behalf; it gets the same topic rules.
#[derive(Clone, Debug)]
pub struct NativeSpec {
    pub name: String,
    pub publish: Vec<String>,
}

#[derive(Clone, Debug)]
pub struct MachineSpec {
    pub tick_ms: u32,
    pub topics: Vec<TopicSpec>,
    pub devices: Vec<DeviceSpec>,
    pub programs: Vec<ProgramSpec>,
    pub natives: Vec<NativeSpec>,
}
