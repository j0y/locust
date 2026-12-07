//! Machine manifest and scenario files (TOML).

use fleet_msgs::{CmdVel, Limits, Obstacles, Odometry, Status, Task};
use crate::sensors::{Mode, Source};
use crate::world::Physics;
use locust_core::*;
use robot_sdk::dev::{Accel, Encoder, LidarScan, MotorCmd, Pose, SiteMap, RADIO_MAX_PACKET};
use robot_sdk::{Message, SysFault};
use serde::Deserialize;
use std::collections::BTreeMap;
use std::mem::size_of;
use std::path::{Path, PathBuf};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ManifestFile {
    tick_ms: u32,
    #[serde(default)]
    topic: BTreeMap<String, TopicEntry>,
    program: BTreeMap<String, ProgramEntry>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TopicEntry {
    /// Needed only for message types the simulator does not know.
    size: Option<u32>,
    /// Bounded queue of this capacity instead of latest-value.
    queue: Option<u16>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ProgramEntry {
    #[serde(default)]
    native: bool,
    module: Option<String>,
    #[serde(default = "one")]
    period_ticks: u32,
    #[serde(default)]
    phase: u32,
    budget: Option<u64>,
    memory_kb: Option<u32>,
    #[serde(default)]
    devices: Vec<String>,
    #[serde(default)]
    subscribe: Vec<String>,
    #[serde(default)]
    publish: Vec<String>,
    #[serde(default = "default_fault_limit")]
    fault_limit: u32,
    /// "halt_program" (default) or "halt_machine".
    on_fault_limit: Option<String>,
}

fn one() -> u32 {
    1
}
fn default_fault_limit() -> u32 {
    5
}

/// Message types whose size the simulator knows from the shared crates.
fn known_size(topic: &str) -> Option<u32> {
    fn entry<M: Message>() -> (&'static str, u32) {
        (M::TOPIC, size_of::<M>() as u32)
    }
    [entry::<CmdVel>(), entry::<Odometry>(), entry::<Limits>(), entry::<Task>(), entry::<Obstacles>(), entry::<Status>(), entry::<SysFault>()]
        .into_iter()
        .find(|(name, _)| *name == topic)
        .map(|(_, size)| size)
}

/// Devices of the simulated robot.
pub fn robot_devices() -> Vec<DeviceSpec> {
    let dev = |name: &str, kind| DeviceSpec { name: name.into(), kind };
    vec![
        dev("motor", DeviceKind::Output { size: size_of::<MotorCmd>() as u32 }),
        dev("encoder", DeviceKind::Input { size: size_of::<Encoder>() as u32 }),
        dev("locator", DeviceKind::Input { size: size_of::<Pose>() as u32 }),
        dev("accelerometer", DeviceKind::Input { size: size_of::<Accel>() as u32 }),
        dev("lidar", DeviceKind::Input { size: size_of::<LidarScan>() as u32 }),
        dev("map", DeviceKind::Input { size: size_of::<SiteMap>() as u32 }),
        dev("radio", DeviceKind::Packet { max_len: RADIO_MAX_PACKET as u32, rx_capacity: 16, tx_capacity: 8 }),
    ]
}

/// Parse a manifest. Programs are ordered by name; that order is the commit
/// order and the program index in fault reports.
pub fn parse_manifest(text: &str) -> Result<MachineSpec, String> {
    let file: ManifestFile = toml::from_str(text).map_err(|e| e.to_string())?;
    let mut programs = Vec::new();
    let mut natives = Vec::new();
    let mut used: Vec<&String> = Vec::new();
    for (name, p) in &file.program {
        used.extend(p.subscribe.iter().chain(&p.publish));
        if p.native {
            natives.push(NativeSpec { name: name.clone(), publish: p.publish.clone() });
            continue;
        }
        let need = |v: Option<u64>, what: &str| v.ok_or(format!("program `{name}`: `{what}` is required"));
        programs.push(ProgramSpec {
            name: name.clone(),
            module: p.module.clone().ok_or(format!("program `{name}`: `module` is required"))?,
            period_ticks: p.period_ticks,
            phase: p.phase,
            budget: need(p.budget, "budget")?,
            memory_bytes: need(p.memory_kb.map(u64::from), "memory_kb")? as u32 * 1024,
            devices: p.devices.clone(),
            subscribe: p.subscribe.clone(),
            publish: p.publish.clone(),
            fault_limit: p.fault_limit,
            on_limit: match p.on_fault_limit.as_deref() {
                None | Some("halt_program") => OnLimit::HaltProgram,
                Some("halt_machine") => OnLimit::HaltMachine,
                Some(other) => return Err(format!("program `{name}`: unknown on_fault_limit `{other}`")),
            },
        });
    }
    used.sort();
    used.dedup();
    let mut topics = Vec::new();
    for name in used.into_iter().chain(file.topic.keys()) {
        if topics.iter().any(|t: &TopicSpec| &t.name == name) {
            continue;
        }
        let entry = file.topic.get(name);
        let size = entry
            .and_then(|e| e.size)
            .or_else(|| known_size(name))
            .ok_or(format!("topic `{name}`: unknown message type; give `size` under [topic.{name}]"))?;
        let kind = match entry.and_then(|e| e.queue) {
            Some(capacity) => TopicKind::Queue { capacity },
            None if name == FAULT_TOPIC => TopicKind::Queue { capacity: 16 },
            None => TopicKind::Latest,
        };
        topics.push(TopicSpec { name: name.clone(), size, kind });
    }
    Ok(MachineSpec { tick_ms: file.tick_ms, topics, devices: robot_devices(), programs, natives })
}

#[derive(Deserialize, Clone, Debug)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    pub seed: u64,
    pub robots: u32,
    /// Machine manifest, relative to the scenario file.
    pub machine: PathBuf,
    /// Directory holding the program modules, relative to the scenario file.
    pub modules: PathBuf,
    pub world: WorldCfg,
    #[serde(default)]
    pub radio: RadioCfg,
    /// How imperfect each source of readings is, for every robot. Keys:
    /// `locator`, `encoder`, `lidar`, `obstacles`, `accelerometer`.
    #[serde(default)]
    pub sensor: BTreeMap<String, SensorCfg>,
    /// Robot weight, motor force and floor grip. A scenario gives only what
    /// differs from the reference robot on a dry floor.
    #[serde(default)]
    pub physics: PhysicsCfg,
    /// The loads the robots carry. Tasks alternate between a pick-up and a
    /// drop-off, and a loaded robot is heavier.
    #[serde(default)]
    pub payload: PayloadCfg,
    /// The input script.
    #[serde(default)]
    pub event: Vec<Event>,
}

#[derive(Deserialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields, default)]
pub struct PayloadCfg {
    /// Each load weighs a whole number of kg in this range, inclusive.
    pub kg: [u32; 2],
}

impl Default for PayloadCfg {
    fn default() -> Self {
        PayloadCfg { kg: [20, 80] }
    }
}

#[derive(Deserialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields, default)]
pub struct PhysicsCfg {
    /// Robot without a load.
    pub mass_kg: u32,
    /// Push of both motors together. Divided by the total mass, it is the
    /// fastest the robot can speed up or slow down in a straight line.
    pub motor_force_n: u32,
    /// Tyre-to-floor friction coefficient; the floor can accelerate a robot
    /// by at most this times g.
    pub friction: f64,
}

impl Default for PhysicsCfg {
    fn default() -> Self {
        let p = Physics::default();
        PhysicsCfg { mass_kg: p.mass as u32, motor_force_n: p.motor_force as u32, friction: p.friction }
    }
}

impl PhysicsCfg {
    pub fn physics(&self) -> Physics {
        Physics { mass: self.mass_kg as f64, motor_force: self.motor_force_n as f64, friction: self.friction }
    }
}

#[derive(Deserialize, Clone, Debug)]
#[serde(deny_unknown_fields)]
pub struct WorldCfg {
    pub width: usize,
    pub height: usize,
}

#[derive(Deserialize, Clone, Debug)]
#[serde(deny_unknown_fields)]
pub struct RadioCfg {
    /// Delivery delay range in milliseconds, inclusive.
    pub delay_ms: [u32; 2],
    /// Probability that a packet is lost, 0..1.
    pub loss: f64,
}

impl Default for RadioCfg {
    fn default() -> Self {
        RadioCfg { delay_ms: [20, 80], loss: 0.02 }
    }
}

/// Imperfections of one source. Everything defaults to none.
#[derive(Deserialize, Clone, Debug, Default, PartialEq)]
#[serde(deny_unknown_fields, default)]
pub struct SensorCfg {
    /// Standard deviation of position (locator, obstacles) or range (lidar) noise.
    pub noise_mm: u32,
    /// Standard deviation of heading noise (locator).
    pub noise_mrad: u32,
    /// Standard deviation of velocity noise (obstacles).
    pub noise_mm_s: u32,
    /// Standard deviation of count jitter (encoder), in 0.1 mm steps.
    pub noise_steps: u32,
    /// Each robot gets a fixed position offset of up to this much per axis (locator).
    pub bias_mm: u32,
    /// Each robot gets a fixed heading offset of up to this much (locator).
    pub bias_mrad: u32,
    /// Standard deviation of acceleration noise (accelerometer), per axis.
    pub noise_mm_s2: u32,
    /// Each robot gets a fixed acceleration offset of up to this much per axis (accelerometer).
    pub bias_mm_s2: u32,
    /// Probability that a lidar beam returns nothing, or that an obstacle is not seen.
    pub miss: f64,
    /// Probability that a whole reading is lost; the previous one stays.
    pub dropout: f64,
    /// Readings arrive this much later.
    pub delay_ms: u32,
}

#[derive(Deserialize, Clone, Debug)]
#[serde(deny_unknown_fields)]
pub struct Event {
    pub tick: u64,
    pub robot: u32,
    /// "radio_off", "radio_on", or with `sensor`: "sensor_off",
    /// "sensor_freeze", "sensor_ok".
    pub action: String,
    /// The source a sensor action applies to.
    #[serde(default)]
    pub sensor: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EventKind {
    Radio { on: bool },
    Sensor(Source, Mode),
}

impl Event {
    pub fn kind(&self) -> Result<EventKind, String> {
        let source = match &self.sensor {
            Some(name) => Some(Source::parse(name).ok_or(format!("unknown sensor `{name}`"))?),
            None => None,
        };
        let mode = match (self.action.as_str(), source) {
            ("radio_off", None) => return Ok(EventKind::Radio { on: false }),
            ("radio_on", None) => return Ok(EventKind::Radio { on: true }),
            ("sensor_off", Some(_)) => Mode::Off,
            ("sensor_freeze", Some(_)) => Mode::Frozen,
            ("sensor_ok", Some(_)) => Mode::Ok,
            ("sensor_off" | "sensor_freeze" | "sensor_ok", None) => return Err(format!("`{}` needs `sensor`", self.action)),
            ("radio_off" | "radio_on", Some(_)) => return Err(format!("`{}` does not take `sensor`", self.action)),
            (other, _) => return Err(format!("unknown action `{other}`")),
        };
        Ok(EventKind::Sensor(source.expect("checked above"), mode))
    }
}

impl Scenario {
    /// Checks the parts of a scenario that do not depend on any other file.
    pub fn check(&self) -> Result<(), String> {
        for (name, cfg) in &self.sensor {
            let source = Source::parse(name).ok_or(format!("[sensor.{name}]: unknown sensor"))?;
            if let Some(setting) = source.unsupported(cfg) {
                return Err(format!("[sensor.{name}]: `{setting}` does not apply to this sensor"));
            }
            if !(0.0..=1.0).contains(&cfg.miss) || !(0.0..=1.0).contains(&cfg.dropout) {
                return Err(format!("[sensor.{name}]: probabilities must be between 0 and 1"));
            }
        }
        let p = &self.physics;
        if p.mass_kg == 0 || p.motor_force_n == 0 {
            return Err("[physics]: `mass_kg` and `motor_force_n` must be above 0".into());
        }
        if !(p.friction > 0.0 && p.friction <= 10.0) {
            return Err("[physics]: `friction` must be above 0 and at most 10".into());
        }
        let kg = self.payload.kg;
        if kg[0] == 0 || kg[0] > kg[1] || kg[1] > 10_000 {
            return Err("[payload]: `kg` must be a range [least, most] from 1 to 10000".into());
        }
        for e in &self.event {
            let bad = |why: String| format!("bad event at tick {}, robot {}: {why}", e.tick, e.robot);
            e.kind().map_err(bad)?;
            if e.robot >= self.robots {
                return Err(bad("no such robot".into()));
            }
        }
        Ok(())
    }
}

pub struct Loaded {
    pub scenario: Scenario,
    pub spec: MachineSpec,
    pub modules: BTreeMap<String, Vec<u8>>,
}

pub fn load_scenario(path: &Path) -> Result<Loaded, String> {
    let read = |p: &Path| std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()));
    let scenario: Scenario = toml::from_str(&read(path)?).map_err(|e| format!("{}: {e}", path.display()))?;
    let base = path.parent().unwrap_or(Path::new("."));
    let manifest_path = base.join(&scenario.machine);
    let spec = parse_manifest(&read(&manifest_path)?).map_err(|e| format!("{}: {e}", manifest_path.display()))?;
    let mut modules = BTreeMap::new();
    for p in &spec.programs {
        let file = base.join(&scenario.modules).join(&p.module);
        let bytes = std::fs::read(&file).map_err(|e| format!("{}: {e} (run `mise run programs`)", file.display()))?;
        modules.insert(p.module.clone(), bytes);
    }
    scenario.check().map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(Loaded { scenario, spec, modules })
}
