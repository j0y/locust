//! `locust-sim view`: runs a scenario at a chosen pace and serves a web page
//! that shows it.
//!
//! One thread owns the simulation. After every tick it appends a compact
//! binary frame (every robot's pose, goal and state) to a shared history,
//! which the page polls and keeps, so it can scrub back through the run.
//! Everything else the page wants (pause, speed, one robot's details) is a
//! command sent to that thread. Nothing here feeds back into the simulation:
//! a run looks the same, hash for hash, whether or not anyone is watching.

use fleet_msgs::{Limits, Odometry, Status, Task};
use locust_core::Blueprint;
use locust_sim::fleet::{Options, Sim};
use locust_sim::manifest::{load_scenario, Loaded};
use locust_sim::sensors::{Mode, Source};
use locust_sim::world::{GRAVITY, HANDOVER_REACH, RADIUS};
use robot_sdk::dev::{MotorCmd, LIDAR_MAX_MM};
use robot_sdk::{Message, Pod};
use serde_json::{json, Value};
use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const PAGE: &str = include_str!("../viewer/index.html");
const SCRIPT: &str = include_str!("../viewer/viewer.js");
const STYLE: &str = include_str!("../viewer/viewer.css");

/// Layout of a frame; `viewer.js` reads the same offsets.
const FRAME_HEADER: usize = 40;
const ROBOT_RECORD: usize = 44;
const REPLY_HEADER: usize = 32;
/// Frames kept for scrubbing. The oldest are dropped beyond this.
const HISTORY_BYTES: usize = 256 << 20;
const REPLY_BYTES: usize = 4 << 20;
const LOG_LINES: usize = 200;

const FLAG_HALTED: u8 = 1;
const FLAG_RADIO_OFF: u8 = 2;
const FLAG_BUMPED: u8 = 4;
const FLAG_SLIPPING: u8 = 8;

/// What the page polls. Frames are for consecutive ticks, oldest first.
struct History {
    /// Goes up whenever a scenario is (re)started, so a page can tell that
    /// the frames it holds are from another run.
    generation: u32,
    robots: u32,
    first_tick: u32,
    frames: VecDeque<Vec<u8>>,
    paused: bool,
    /// Simulated seconds per wall second; 0 means as fast as possible.
    speed: f32,
    /// Ticks per wall second actually managed.
    rate: f32,
    /// `/info` for the current run.
    info: String,
}

enum Command {
    Pause(bool),
    Speed(f32),
    Step(u32),
    /// Start a scenario from the same directory, by file stem.
    Restart(String, Sender<Result<(), String>>),
    /// Fleet totals and, if asked, one robot's details.
    State(Option<u32>, Sender<String>),
}

pub struct ViewArgs {
    pub scenario: PathBuf,
    pub port: u16,
    pub threads: usize,
    pub paused: bool,
}

pub fn serve(a: ViewArgs) -> Result<(), String> {
    let dir = a.scenario.parent().filter(|p| !p.as_os_str().is_empty()).unwrap_or(Path::new(".")).to_path_buf();
    let name = a.scenario.file_stem().and_then(|s| s.to_str()).ok_or("scenario: not a file")?.to_string();
    let history = Arc::new(Mutex::new(History { generation: 0, robots: 0, first_tick: 0, frames: VecDeque::new(), paused: a.paused, speed: 1.0, rate: 0.0, info: String::new() }));
    let mut runner = Runner { dir, threads: a.threads, history: history.clone(), run: None };
    runner.start(&name)?;

    let listener = TcpListener::bind(("127.0.0.1", a.port)).map_err(|e| format!("port {}: {e}", a.port))?;
    println!("viewing {} at http://127.0.0.1:{}  (Ctrl-C to stop)", a.scenario.display(), a.port);
    let (tx, rx) = channel();
    std::thread::Builder::new().name("sim".into()).stack_size(16 << 20).spawn(move || runner.run(rx)).map_err(|e| e.to_string())?;
    for stream in listener.incoming().flatten() {
        let (history, tx) = (history.clone(), tx.clone());
        std::thread::spawn(move || {
            let _ = connection(stream, &history, &tx);
        });
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// The simulation thread
// ---------------------------------------------------------------------------

struct Run {
    name: String,
    sim: Sim,
    /// Last tick's values, to tell what happened during this one.
    bumps: Vec<u32>,
    slipped: Vec<f64>,
    /// The robot whose log is being kept, and its last lines.
    watched: Option<u32>,
    log: VecDeque<(u64, u32, String)>,
}

struct Runner {
    dir: PathBuf,
    threads: usize,
    history: Arc<Mutex<History>>,
    run: Option<Run>,
}

impl Runner {
    fn scenarios(&self) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(&self.dir)
            .into_iter()
            .flatten()
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x == "toml"))
            .filter_map(|p| Some(p.file_stem()?.to_str()?.to_string()))
            .collect();
        names.sort();
        names
    }

    fn start(&mut self, name: &str) -> Result<(), String> {
        if !self.scenarios().iter().any(|s| s == name) {
            return Err(format!("no scenario `{name}` in {}", self.dir.display()));
        }
        let loaded = load_scenario(&self.dir.join(format!("{name}.toml")))?;
        let opt = Options { threads: self.threads, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
        let sim = Sim::new(&loaded, &opt)?;
        let n = sim.machines.len();
        let info = info(name, &self.scenarios(), &loaded, &sim).to_string();
        let mut run = Run { name: name.to_string(), sim, bumps: vec![0; n], slipped: vec![0.0; n], watched: None, log: VecDeque::new() };
        let first = run.frame(0);
        let mut h = self.history.lock().unwrap();
        h.generation += 1;
        h.robots = n as u32;
        h.first_tick = 0;
        h.frames.clear();
        h.frames.push_back(first);
        h.rate = 0.0;
        h.info = info;
        self.run = Some(run);
        Ok(())
    }

    fn run(mut self, rx: Receiver<Command>) {
        // Ticks owed to the clock, and steps asked for while paused.
        let (mut owed, mut steps) = (0.0f64, 0u32);
        let mut last = Instant::now();
        let (mut rate_since, mut rate_ticks) = (Instant::now(), 0u32);
        loop {
            let (paused, speed) = {
                let h = self.history.lock().unwrap();
                (h.paused, h.speed as f64)
            };
            let idle = paused && steps == 0;
            let command = if idle {
                match rx.recv_timeout(Duration::from_millis(100)) {
                    Ok(c) => Some(c),
                    Err(RecvTimeoutError::Timeout) => None,
                    Err(RecvTimeoutError::Disconnected) => return,
                }
            } else {
                match rx.try_recv() {
                    Ok(c) => Some(c),
                    Err(TryRecvError::Empty) => None,
                    Err(TryRecvError::Disconnected) => return,
                }
            };
            if let Some(command) = command {
                match command {
                    Command::Pause(on) => self.history.lock().unwrap().paused = on,
                    Command::Speed(s) => self.history.lock().unwrap().speed = s,
                    Command::Step(n) => steps = steps.saturating_add(n),
                    Command::Restart(name, reply) => {
                        let _ = reply.send(self.start(&name));
                        (owed, steps) = (0.0, 0);
                    }
                    Command::State(robot, reply) => {
                        let _ = reply.send(self.run.as_mut().unwrap().state(robot).to_string());
                    }
                }
                last = last.max(Instant::now() - Duration::from_millis(50));
                continue;
            }
            let now = Instant::now();
            if idle {
                (last, owed) = (now, 0.0);
                self.history.lock().unwrap().rate = 0.0;
                (rate_since, rate_ticks) = (now, 0);
                continue;
            }

            let run = self.run.as_mut().unwrap();
            let tick_s = run.sim.tick_ms as f64 * 1e-3;
            // Work in slices of a few milliseconds, so commands are answered
            // promptly however fast the simulation is asked to go.
            let slice = Duration::from_millis(5);
            let due = if paused {
                owed = 0.0;
                std::mem::take(&mut steps) as f64
            } else if speed == 0.0 {
                f64::INFINITY
            } else {
                // A host that cannot keep up falls behind rather than
                // piling up ticks to catch up on.
                owed = (owed + (now - last).as_secs_f64() * speed / tick_s).min(0.1 * speed / tick_s + 1.0);
                owed.floor()
            };
            last = now;
            let mut done = 0u32;
            while (done as f64) < due && (done == 0 || paused || now.elapsed() < slice) {
                run.sim.step();
                let frame = run.frame(run.sim.tick);
                run.keep_log();
                let mut h = self.history.lock().unwrap();
                h.frames.push_back(frame);
                while h.frames.len() > 2 && h.frames.len() * h.frames[0].len() > HISTORY_BYTES {
                    h.frames.pop_front();
                    h.first_tick += 1;
                }
                done += 1;
            }
            rate_ticks += done;
            if due.is_finite() && !paused {
                owed -= done as f64;
                if owed < 1.0 {
                    let wait = (1.0 - owed) * tick_s / speed;
                    std::thread::sleep(Duration::from_secs_f64(wait.min(0.005)));
                }
            }
            let window = rate_since.elapsed().as_secs_f32();
            if window >= 0.5 {
                self.history.lock().unwrap().rate = rate_ticks as f32 / window;
                (rate_since, rate_ticks) = (Instant::now(), 0);
            }
        }
    }
}

/// The parts of a scenario that do not change during a run.
fn info(name: &str, scenarios: &[String], loaded: &Loaded, sim: &Sim) -> Value {
    let sc = &loaded.scenario;
    let spec = sim.blueprint.spec();
    let walls: String = sim.world.walls.iter().map(|&w| if w { '1' } else { '0' }).collect();
    json!({
        "scenario": name,
        "scenarios": scenarios,
        "seed": sc.seed,
        "robots": sc.robots,
        "tick_ms": sim.tick_ms,
        "width": sim.world.width,
        "height": sim.world.height,
        "walls": walls,
        "radius": RADIUS,
        "handover_reach": HANDOVER_REACH,
        "lidar_max_mm": LIDAR_MAX_MM,
        "physics": {
            "mass_kg": sc.physics.mass_kg, "motor_force_n": sc.physics.motor_force_n, "friction": sc.physics.friction, "grip_m_s2": sc.physics.friction * GRAVITY,
        },
        "payload_kg": sc.payload.kg,
        "radio": { "delay_ms": sc.radio.delay_ms, "loss": sc.radio.loss },
        "sensors": sc.sensor.keys().collect::<Vec<_>>(),
        "sources": Source::ALL.map(Source::name),
        "events": sc.event.iter().map(|e| json!({ "tick": e.tick, "robot": e.robot, "action": e.action, "sensor": e.sensor })).collect::<Vec<_>>(),
        "programs": spec.programs.iter().map(|p| json!({ "name": p.name, "period_ticks": p.period_ticks, "budget": p.budget })).collect::<Vec<_>>(),
    })
}

fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Ok => "ok",
        Mode::Frozen => "frozen",
        Mode::Off => "off",
    }
}

impl Run {
    fn modes(&self, robot: u32) -> [Mode; 5] {
        let s = self.sim.sensors(robot);
        [s.locator.mode, s.encoder.mode, s.lidar.mode, s.obstacles.mode, s.accelerometer.mode]
    }

    /// The state of the floor after `tick` ticks.
    fn frame(&mut self, tick: u64) -> Vec<u8> {
        let sim = &self.sim;
        let mut f = Vec::with_capacity(FRAME_HEADER + ROBOT_RECORD * sim.machines.len());
        let (sent, lost) = sim.radio_stats();
        f.extend_from_slice(&(tick as u32).to_le_bytes());
        f.extend_from_slice(&(sim.machines.iter().filter(|m| m.halted()).count() as u32).to_le_bytes());
        f.extend_from_slice(&sim.hash().to_le_bytes());
        for v in [sim.tasks_completed(), sim.fault_count, sim.world.delivered, sim.world.missed_handovers, sent, lost] {
            f.extend_from_slice(&(v as u32).to_le_bytes());
        }
        let motor = sim.blueprint.device("motor").expect("checked by Sim::new");
        for (id, b) in sim.world.robots.iter().enumerate() {
            let goal = sim.goal_of(id as u32);
            let cmd = MotorCmd::from_bytes(sim.machines[id].output(motor)).unwrap_or_default();
            let mut flags = 0;
            if sim.machines[id].halted() {
                flags |= FLAG_HALTED;
            }
            if !sim.radio_enabled(id as u32) {
                flags |= FLAG_RADIO_OFF;
            }
            if b.bumps != self.bumps[id] {
                flags |= FLAG_BUMPED;
            }
            if b.slipped != self.slipped[id] {
                flags |= FLAG_SLIPPING;
            }
            let modes = self.modes(id as u32).iter().enumerate().fold(0u16, |bits, (i, &m)| bits | (m as u16) << (2 * i));
            let speed = (b.vx * b.vx + b.vy * b.vy).sqrt();
            for v in [b.x, b.y, b.theta, speed, goal.x_mm as f64 * 1e-3, goal.y_mm as f64 * 1e-3] {
                f.extend_from_slice(&(v as f32).to_le_bytes());
            }
            for v in [cmd.left, cmd.right] {
                f.extend_from_slice(&(v.clamp(i16::MIN as i32, i16::MAX as i32) as i16).to_le_bytes());
            }
            f.extend_from_slice(&(b.load as u16).to_le_bytes());
            f.extend_from_slice(&modes.to_le_bytes());
            f.extend_from_slice(&goal.id.to_le_bytes());
            f.extend_from_slice(&b.bumps.to_le_bytes());
            f.extend_from_slice(&[flags, 0, 0, 0]);
        }
        for (id, b) in sim.world.robots.iter().enumerate() {
            (self.bumps[id], self.slipped[id]) = (b.bumps, b.slipped);
        }
        f
    }

    fn keep_log(&mut self) {
        let Some(robot) = self.watched else { return };
        for l in self.sim.machines[robot as usize].logs() {
            if self.log.len() == LOG_LINES {
                self.log.pop_front();
            }
            self.log.push_back((l.tick, l.program, l.text.clone()));
        }
    }

    /// Program logging is switched on for one robot at a time: the one last
    /// asked about. Log lines are not part of the state hash.
    fn watch(&mut self, robot: Option<u32>) {
        if robot == self.watched {
            return;
        }
        if let Some(old) = self.watched {
            self.sim.machines[old as usize].set_logging(false);
        }
        if let Some(new) = robot {
            self.sim.machines[new as usize].set_logging(true);
        }
        self.watched = robot;
        self.log.clear();
    }

    fn state(&mut self, robot: Option<u32>) -> Value {
        let robot = robot.filter(|&r| (r as usize) < self.sim.machines.len());
        self.watch(robot);
        let sim = &self.sim;
        let bp: &Blueprint = &sim.blueprint;
        let spec = bp.spec();
        let programs: Vec<Value> = spec
            .programs
            .iter()
            .enumerate()
            .map(|(pi, p)| {
                let (mut act, mut fuel, mut max, mut faults, mut mem) = (0u64, 0u64, 0u64, 0u64, 0u32);
                for m in &sim.machines {
                    let s = m.stats(pi);
                    act += s.activations;
                    fuel += s.fuel_total;
                    max = max.max(s.fuel_max);
                    faults += s.faults as u64;
                    mem = mem.max(s.memory_bytes);
                }
                json!({ "name": p.name, "activations": act, "fuel_avg": fuel / act.max(1), "fuel_max": max, "budget": p.budget, "faults": faults, "memory_bytes": mem })
            })
            .collect();
        let fault = |f: &locust_core::Fault| {
            json!({
                "tick": f.tick, "robot": f.machine, "program": spec.programs[f.program as usize].name,
                "kind": format!("{:?}", f.kind), "action": format!("{:?}", f.action), "detail": f.detail,
            })
        };
        let travelled: f64 = sim.world.robots.iter().map(|b| b.travelled).sum();
        let slipped: f64 = sim.world.robots.iter().map(|b| b.slipped).sum();
        let bumps: u64 = sim.world.robots.iter().map(|b| b.bumps as u64).sum();
        json!({
            "scenario": self.name,
            "tick": sim.tick,
            "travelled_m": travelled,
            "slipped_m": slipped,
            "refused_moves": bumps,
            "delivered_kg": sim.world.delivered_kg,
            "readings_dropped": sim.readings_dropped(),
            "programs": programs,
            // The simulator keeps the first 200 faults of a run.
            "faults": sim.faults.iter().map(fault).collect::<Vec<_>>(),
            "robot": robot.map(|id| self.robot(id)),
        })
    }

    fn robot(&self, id: u32) -> Value {
        let sim = &self.sim;
        let bp: &Blueprint = &sim.blueprint;
        let spec = bp.spec();
        let m = &sim.machines[id as usize];
        let b = &sim.world.robots[id as usize];
        fn latest<M: Message>(m: &locust_core::Machine, bp: &Blueprint) -> Option<(u64, M)> {
            let (stamp, bytes) = m.latest(bp.topic(M::TOPIC)?)?;
            Some((stamp, M::from_bytes(bytes)?))
        }
        let (forward, left) = sim.world.acceleration(id);
        let sensors = sim.sensors(id);
        let dropped = [sensors.locator.dropped, sensors.encoder.dropped, sensors.lidar.dropped, sensors.obstacles.dropped, sensors.accelerometer.dropped];
        json!({
            "id": id,
            "tick": sim.tick,
            "halted": m.halted(),
            "x": b.x, "y": b.y, "theta": b.theta,
            "wheel_left": b.wheel_left, "wheel_right": b.wheel_right,
            "accel_forward": forward, "accel_left": left,
            "travelled_m": b.travelled, "slipped_m": b.slipped, "refused_moves": b.bumps,
            "load_kg": b.load,
            "handover": b.handover.map(|h| json!({ "x": h.x, "y": h.y, "load_kg": h.load })),
            "lidar_mm": sim.world.lidar(id).to_vec(),
            "sensors": Source::ALL.iter().zip(self.modes(id)).zip(dropped).map(|((s, mode), dropped)| {
                json!({ "name": s.name(), "mode": mode_name(mode), "dropped": dropped })
            }).collect::<Vec<_>>(),
            "programs": spec.programs.iter().enumerate().map(|(pi, p)| {
                let s = m.stats(pi);
                json!({
                    "name": p.name, "running": s.running, "activations": s.activations,
                    "fuel_avg": s.fuel_total / s.activations.max(1), "fuel_max": s.fuel_max, "budget": p.budget,
                    "faults": s.faults, "fault_limit": p.fault_limit, "memory_bytes": s.memory_bytes,
                })
            }).collect::<Vec<_>>(),
            // What the robot's own programs believe, from its bus.
            "odometry": latest::<Odometry>(m, bp).map(|(t, o)| json!({ "tick": t, "x": o.x, "y": o.y, "theta": o.theta, "v": o.v })),
            "limits": latest::<Limits>(m, bp).map(|(t, l)| json!({ "tick": t, "accel": l.accel, "samples": l.samples })),
            "task": latest::<Task>(m, bp).map(|(t, k)| json!({ "tick": t, "id": k.id, "x": k.x_mm as f64 * 1e-3, "y": k.y_mm as f64 * 1e-3, "load_kg": k.load_kg })),
            "status": latest::<Status>(m, bp).map(|(t, s)| json!({ "tick": t, "faults_seen": s.faults_seen, "travelled_mm": s.travelled_mm, "ticks_alive": s.ticks_alive })),
            "log": self.log.iter().map(|(tick, program, text)| json!({ "tick": tick, "program": spec.programs[*program as usize].name, "text": text })).collect::<Vec<_>>(),
        })
    }
}

// ---------------------------------------------------------------------------
// HTTP
// ---------------------------------------------------------------------------

fn respond(stream: &mut TcpStream, status: &str, kind: &str, body: &[u8]) -> std::io::Result<()> {
    write!(stream, "HTTP/1.1 {status}\r\nContent-Type: {kind}\r\nContent-Length: {}\r\nCache-Control: no-store\r\n\r\n", body.len())?;
    stream.write_all(body)?;
    stream.flush()
}

fn connection(stream: TcpStream, history: &Mutex<History>, tx: &Sender<Command>) -> std::io::Result<()> {
    stream.set_nodelay(true)?;
    stream.set_read_timeout(Some(Duration::from_secs(60)))?;
    let mut reader = BufReader::new(stream.try_clone()?);
    let mut stream = stream;
    loop {
        let mut line = String::new();
        if reader.read_line(&mut line)? == 0 {
            return Ok(());
        }
        let mut parts = line.split_whitespace();
        let (method, target) = (parts.next().unwrap_or("").to_string(), parts.next().unwrap_or("").to_string());
        let mut body = 0u64;
        loop {
            let mut header = String::new();
            if reader.read_line(&mut header)? == 0 || header.trim().is_empty() {
                break;
            }
            if let Some((name, value)) = header.split_once(':') {
                if name.eq_ignore_ascii_case("content-length") {
                    body = value.trim().parse().unwrap_or(0);
                }
            }
        }
        std::io::copy(&mut reader.by_ref().take(body), &mut std::io::sink())?;

        let (path, query) = target.split_once('?').unwrap_or((&target, ""));
        let arg = |name: &str| query.split('&').filter_map(|kv| kv.split_once('=')).find(|(k, _)| *k == name).map(|(_, v)| v.to_string());
        let ask = |make: &dyn Fn(Sender<String>) -> Command| {
            let (reply, answer) = channel();
            tx.send(make(reply)).ok()?;
            answer.recv().ok()
        };
        match (method.as_str(), path) {
            ("GET", "/") => respond(&mut stream, "200 OK", "text/html; charset=utf-8", PAGE.as_bytes())?,
            ("GET", "/viewer.js") => respond(&mut stream, "200 OK", "text/javascript; charset=utf-8", SCRIPT.as_bytes())?,
            ("GET", "/viewer.css") => respond(&mut stream, "200 OK", "text/css; charset=utf-8", STYLE.as_bytes())?,
            ("GET", "/info") => {
                let info = history.lock().unwrap().info.clone();
                respond(&mut stream, "200 OK", "application/json", info.as_bytes())?
            }
            ("GET", "/frames") => {
                let generation = arg("gen").and_then(|v| v.parse().ok()).unwrap_or(0);
                let after = arg("after").and_then(|v| v.parse::<i64>().ok()).unwrap_or(-1);
                let body = frames(&history.lock().unwrap(), generation, after);
                respond(&mut stream, "200 OK", "application/octet-stream", &body)?
            }
            ("GET", "/state") => {
                let robot = arg("robot").and_then(|v| v.parse().ok());
                match ask(&|reply| Command::State(robot, reply)) {
                    Some(state) => respond(&mut stream, "200 OK", "application/json", state.as_bytes())?,
                    None => respond(&mut stream, "503 Service Unavailable", "text/plain", b"the simulation has stopped")?,
                }
            }
            ("POST", "/control") => {
                let mut result = Ok(());
                if let Some(v) = arg("paused") {
                    let _ = tx.send(Command::Pause(v == "1"));
                }
                if let Some(v) = arg("speed").and_then(|v| v.parse::<f32>().ok()) {
                    let _ = tx.send(Command::Speed(if v > 0.0 { v.clamp(0.01, 1000.0) } else { 0.0 }));
                }
                if let Some(n) = arg("step").and_then(|v| v.parse::<u32>().ok()) {
                    let _ = tx.send(Command::Step(n.min(100_000)));
                }
                if let Some(name) = arg("restart") {
                    let (reply, answer) = channel();
                    let _ = tx.send(Command::Restart(name, reply));
                    result = answer.recv().unwrap_or(Err("the simulation has stopped".into()));
                }
                match result {
                    Ok(()) => respond(&mut stream, "200 OK", "text/plain", b"ok")?,
                    Err(e) => respond(&mut stream, "400 Bad Request", "text/plain; charset=utf-8", e.as_bytes())?,
                }
            }
            _ => respond(&mut stream, "404 Not Found", "text/plain", b"not found")?,
        }
    }
}

/// Frames after tick `after` of run `generation`, as many as fit a reply.
/// A page holding another run's frames gets none, and the new generation.
fn frames(h: &History, generation: u32, after: i64) -> Vec<u8> {
    let head = h.first_tick + h.frames.len() as u32 - 1;
    let len = h.frames[0].len();
    let from = (after + 1).max(h.first_tick as i64) as u64;
    let count = if generation != h.generation { 0 } else { ((head as u64 + 1).saturating_sub(from) as usize).min((REPLY_BYTES / len).max(1)) };
    let mut out = Vec::with_capacity(REPLY_HEADER + count * len);
    for v in [h.generation, h.robots, h.first_tick, head, count as u32, h.paused as u32] {
        out.extend_from_slice(&v.to_le_bytes());
    }
    out.extend_from_slice(&h.speed.to_le_bytes());
    out.extend_from_slice(&h.rate.to_le_bytes());
    let start = (from - h.first_tick as u64) as usize;
    for frame in h.frames.iter().skip(start).take(count) {
        out.extend_from_slice(frame);
    }
    out
}
