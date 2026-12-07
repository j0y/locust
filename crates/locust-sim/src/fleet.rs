//! The fleet simulation: N machines in one world, a lossy radio, and a
//! native fleet server handing out tasks.

use crate::manifest::{EventKind, Loaded, RadioCfg};
use crate::sensors::{Model, Reading, RobotSensors, Sensed};
use crate::world::{Handover, World};
use fleet_msgs::{Obstacle, Obstacles, TaskAssign, TaskReport, MAX_OBSTACLES};
use locust_core::hash::Hasher;
use locust_core::*;
use rayon::prelude::*;
use robot_sdk::dev::{Accel, Encoder, LidarScan, MotorCmd, Pose, SiteMap, ACCEL_MAX_MM_S2, MAP_MAX_CELLS};
use robot_sdk::{Message, Pod};
use std::collections::BTreeMap;
use std::sync::Arc;

const SENSOR_PERIOD_MS: u64 = 100; // lidar and vision update at 10 Hz
const VISION_REACH_CELLS: i64 = 3;

fn splitmix(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

struct Packet {
    robot: u32,
    data: Vec<u8>,
}

/// Seeded delay and loss. Packets are keyed by (due tick, sequence number),
/// so delivery order is fixed by the order they were sent in.
struct Radio {
    rng: u64,
    delay_ticks: [u64; 2],
    loss_ppm: u64,
    seq: u64,
    to_server: BTreeMap<(u64, u64), Packet>,
    to_robot: BTreeMap<(u64, u64), Packet>,
    enabled: Vec<bool>,
    pub sent: u64,
    pub lost: u64,
}

impl Radio {
    fn new(cfg: &RadioCfg, tick_ms: u64, robots: usize, seed: u64) -> Self {
        Radio {
            rng: seed ^ 0x5241_4449_4f,
            delay_ticks: [(cfg.delay_ms[0] as u64).div_ceil(tick_ms).max(1), (cfg.delay_ms[1] as u64).div_ceil(tick_ms).max(1)],
            loss_ppm: (cfg.loss.clamp(0.0, 1.0) * 1e6) as u64,
            seq: 0,
            to_server: BTreeMap::new(),
            to_robot: BTreeMap::new(),
            enabled: vec![true; robots],
            sent: 0,
            lost: 0,
        }
    }

    fn send(&mut self, now: u64, up: bool, robot: u32, data: &[u8]) {
        self.sent += 1;
        // Always draw both numbers, so one packet's fate never shifts another's.
        let lost = splitmix(&mut self.rng) % 1_000_000 < self.loss_ppm;
        let span = self.delay_ticks[1].saturating_sub(self.delay_ticks[0]) + 1;
        let due = now + self.delay_ticks[0] + splitmix(&mut self.rng) % span;
        if lost || !self.enabled[robot as usize] {
            self.lost += 1;
            return;
        }
        self.seq += 1;
        let queue = if up { &mut self.to_server } else { &mut self.to_robot };
        queue.insert((due, self.seq), Packet { robot, data: data.to_vec() });
    }

    fn due(queue: &mut BTreeMap<(u64, u64), Packet>, now: u64) -> Vec<Packet> {
        let later = queue.split_off(&(now + 1, 0));
        std::mem::replace(queue, later).into_values().collect()
    }
}

/// The fleet server. Native code: it stands outside the VM guarantees but is
/// itself written deterministically.
struct Dispatcher {
    rng: u64,
    /// Cells a goal can be in: free floor outside the crossings.
    task_cells: Vec<u32>,
    goal_taken: Vec<bool>,
    /// Per robot: current task and its goal cell.
    current: Vec<(TaskAssign, u32)>,
    pub completed: u64,
    /// Weight range of a load, kg. A robot's tasks alternate between going
    /// to a pick-up and going to the drop-off. The server hands out the
    /// tasks and tells the robot what it should be carrying; the load itself
    /// changes hands on the floor.
    payload: [u32; 2],
    /// Per robot: the current task is a drop-off.
    dropping: Vec<bool>,
    /// Per robot: weight of the load its current job is about, kg.
    cargo_kg: Vec<u32>,
}

impl Dispatcher {
    fn new(world: &World, seed: u64, payload: [u32; 2]) -> Self {
        Dispatcher {
            payload,
            dropping: Vec::new(),
            cargo_kg: Vec::new(),
            rng: seed ^ 0x4449_5350,
            task_cells: world.task_cells(),
            goal_taken: vec![false; world.walls.len()],
            current: Vec::new(),
            completed: 0,
        }
    }

    /// `load_kg`: what the robot should have on board on the way there.
    fn new_task(&mut self, world: &World, id: u32, load_kg: u32) -> (TaskAssign, u32) {
        loop {
            let cell = self.task_cells[(splitmix(&mut self.rng) % self.task_cells.len() as u64) as usize];
            if !self.goal_taken[cell as usize] {
                self.goal_taken[cell as usize] = true;
                let (x, y) = world.cell_centre(cell);
                return (TaskAssign { id, x_mm: (x * 1000.0) as i32, y_mm: (y * 1000.0) as i32, load_kg }, cell);
            }
        }
    }

    /// Give a robot its first task.
    fn enrol(&mut self, world: &World) -> TaskAssign {
        let first = self.new_task(world, 1, 0);
        self.current.push(first);
        self.dropping.push(false);
        let kg = self.new_cargo();
        self.cargo_kg.push(kg);
        first.0
    }

    /// Weight of the next load to fetch. Never 0, so that "loaded" can be
    /// read off the weight.
    fn new_cargo(&mut self) -> u32 {
        let [least, most] = self.payload;
        least + (splitmix(&mut self.rng) % (most - least + 1) as u64) as u32
    }

    /// What is to happen at the goal of a robot's current task.
    fn handover(&self, robot: u32) -> Handover {
        let task = self.current[robot as usize].0;
        let load = if self.dropping[robot as usize] { 0.0 } else { self.cargo_kg[robot as usize] as f64 };
        Handover { x: task.x_mm as f64 * 1e-3, y: task.y_mm as f64 * 1e-3, load }
    }

    /// Handle a robot's report; returns the assignment to (re)send, if any.
    fn on_report(&mut self, world: &World, robot: u32, report: TaskReport) -> Option<TaskAssign> {
        let (task, cell) = self.current[robot as usize];
        if report.id != task.id {
            return Some(task); // the robot missed the assignment
        }
        if report.done == 0 {
            return None;
        }
        self.completed += 1;
        self.goal_taken[cell as usize] = false;
        let dropping = &mut self.dropping[robot as usize];
        *dropping = !*dropping;
        if !*dropping {
            self.cargo_kg[robot as usize] = self.new_cargo();
        }
        let on_board = if self.dropping[robot as usize] { self.cargo_kg[robot as usize] } else { 0 };
        let next = self.new_task(world, task.id + 1, on_board);
        self.current[robot as usize] = next;
        Some(next.0)
    }
}

struct Devices {
    motor: usize,
    encoder: usize,
    locator: usize,
    accelerometer: usize,
    lidar: usize,
    map: usize,
    radio: usize,
}

pub struct Options {
    pub threads: usize,
    /// Hash every program's whole memory each tick (slower, strictest).
    pub deep_hash: bool,
    /// Run programs in reverse order within each machine (must not matter).
    pub reverse_run_order: bool,
    pub record_robot: Option<u32>,
    pub log_robot: Option<u32>,
}

pub struct Sim {
    pub world: World,
    pub machines: Vec<Machine>,
    pub blueprint: Arc<Blueprint>,
    pub seed: u64,
    pub tick: u64,
    pub tick_ms: u64,
    pub faults: Vec<Fault>,
    pub fault_count: u64,
    machine_hash: Vec<u64>,
    dev: Devices,
    obstacles_topic: Option<usize>,
    site_map: Vec<u8>,
    radio: Radio,
    dispatcher: Dispatcher,
    events: Vec<(u64, u32, EventKind)>,
    sensor_model: Model,
    sensors: Vec<RobotSensors>,
    /// Sensor state is part of the hash only when sensors can misbehave.
    sensors_exact: bool,
    deep_hash: bool,
    log_robot: Option<u32>,
    pool: Option<rayon::ThreadPool>,
}

impl Sim {
    pub fn new(loaded: &Loaded, opt: &Options) -> Result<Sim, String> {
        let sc = &loaded.scenario;
        sc.check()?;
        let mut events = Vec::new();
        for e in &sc.event {
            events.push((e.tick, e.robot, e.kind()?));
        }
        let bp = Runtime::new().compile(loaded.spec.clone(), &loaded.modules).map_err(|e| e.to_string())?;
        let tick_ms = bp.spec().tick_ms as u64;
        if sc.world.width * sc.world.height > MAP_MAX_CELLS {
            return Err(format!("world larger than {MAP_MAX_CELLS} cells"));
        }
        let mut world = World::warehouse(sc.world.width, sc.world.height);
        world.physics = sc.physics.physics();

        // Seeded placement: shuffle the free cells, one robot per cell.
        let mut cells = world.free_cells();
        if sc.robots as usize * 4 > cells.len() {
            return Err(format!("{} robots do not fit {} free cells (need 4 cells per robot)", sc.robots, cells.len()));
        }
        // Every robot holds one goal cell at a time, and none is in a crossing.
        let task_cells = world.task_cells().len();
        if sc.robots as usize * 2 > task_cells {
            return Err(format!("{} robots are too many for {task_cells} cells outside the crossings (need 2 per robot)", sc.robots));
        }
        let mut rng = sc.seed ^ 0x504c_4143_45;
        for i in (1..cells.len()).rev() {
            cells.swap(i, (splitmix(&mut rng) % (i as u64 + 1)) as usize);
        }
        for &cell in &cells[..sc.robots as usize] {
            let (x, y) = world.cell_centre(cell);
            let quarter = (splitmix(&mut rng) % 4) as f64;
            world.add_robot(x, y, quarter * core::f64::consts::FRAC_PI_2);
        }

        let mut map = SiteMap::zeroed();
        map.width = world.width as u32;
        map.height = world.height as u32;
        map.cell_mm = (crate::world::CELL * 1000.0) as u32;
        for (i, &wall) in world.walls.iter().enumerate() {
            map.bits[i / 8] |= (wall as u8) << (i % 8);
        }

        let dev_of = |name: &str| bp.device(name).ok_or(format!("machine has no `{name}` device"));
        let dev = Devices {
            motor: dev_of("motor")?,
            encoder: dev_of("encoder")?,
            locator: dev_of("locator")?,
            accelerometer: dev_of("accelerometer")?,
            lidar: dev_of("lidar")?,
            map: dev_of("map")?,
            radio: dev_of("radio")?,
        };

        let mut radio = Radio::new(&sc.radio, tick_ms, sc.robots as usize, sc.seed);
        let mut dispatcher = Dispatcher::new(&world, sc.seed, sc.payload.kg);
        let mut machines = Vec::with_capacity(sc.robots as usize);
        for id in 0..sc.robots {
            let mut m = Machine::new(&bp, id, sc.seed);
            m.reverse_run_order = opt.reverse_run_order;
            m.set_logging(opt.log_robot == Some(id));
            if opt.record_robot == Some(id) {
                m.start_recording();
            }
            machines.push(m);
            let first = dispatcher.enrol(&world);
            world.expect_handover(id, dispatcher.handover(id));
            radio.send(0, false, id, first.as_bytes());
        }

        let sensor_model = Model::new(sc.seed, tick_ms, |s| sc.sensor.get(s.name()).cloned().unwrap_or_default());
        let sensors_exact = sensor_model.exact() && !events.iter().any(|e| matches!(e.2, EventKind::Sensor(..)));
        let pool = match opt.threads {
            0 | 1 => None,
            n => Some(rayon::ThreadPoolBuilder::new().num_threads(n).stack_size(16 << 20).build().map_err(|e| e.to_string())?),
        };
        Ok(Sim {
            machine_hash: vec![0; machines.len()],
            faults: Vec::new(),
            fault_count: 0,
            world,
            machines,
            obstacles_topic: bp.topic(Obstacles::TOPIC),
            blueprint: bp,
            seed: sc.seed,
            tick: 0,
            tick_ms,
            dev,
            site_map: map.as_bytes().to_vec(),
            radio,
            dispatcher,
            events,
            sensors: (0..sc.robots).map(|_| RobotSensors::default()).collect(),
            sensor_model,
            sensors_exact,
            deep_hash: opt.deep_hash,
            log_robot: opt.log_robot,
            pool,
        })
    }

    /// One tick: latch, run, commit. Returns the world state hash.
    pub fn step(&mut self) -> u64 {
        let now = self.tick;

        // --- latch (the part that touches shared state, in fixed order) ---
        for &(_, robot, kind) in self.events.iter().filter(|e| e.0 == now) {
            match kind {
                EventKind::Radio { on } => self.radio.enabled[robot as usize] = on,
                EventKind::Sensor(source, mode) => self.sensors[robot as usize].set_mode(source, mode),
            }
        }
        for p in Radio::due(&mut self.radio.to_server, now) {
            if let Some(report) = TaskReport::from_bytes(&p.data) {
                let before = self.dispatcher.current[p.robot as usize].0.id;
                if let Some(assign) = self.dispatcher.on_report(&self.world, p.robot, report) {
                    // A new task (not one sent again): the pick-up or
                    // drop-off point is told what to expect.
                    if assign.id != before {
                        self.world.expect_handover(p.robot, self.dispatcher.handover(p.robot));
                    }
                    self.radio.send(now, false, p.robot, assign.as_bytes());
                }
            }
        }
        for p in Radio::due(&mut self.radio.to_robot, now) {
            if self.radio.enabled[p.robot as usize] {
                self.machines[p.robot as usize].push_rx(self.dev.radio, &p.data);
            }
        }

        // --- latch sensors + run: per robot, reads the frozen world only.
        // Every reading goes through the sensor model on its way in. ---
        let sensors_due = now % (SENSOR_PERIOD_MS / self.tick_ms).max(1) == 0;
        let (world, dev, site_map) = (&self.world, &self.dev, &self.site_map);
        let (obstacles_topic, deep, model) = (self.obstacles_topic, self.deep_hash, &self.sensor_model);
        fn latch<T: Sensed>(m: &mut Machine, device: usize, reading: Reading<T>) {
            match reading {
                Reading::Value(v) => m.set_input(device, v.as_bytes()),
                // An empty register: the program's read reports a device error.
                Reading::Offline => m.set_input(device, &[]),
                Reading::Hold => {}
            }
        }
        let run = |(id, ((m, hash), s)): (usize, ((&mut Machine, &mut u64), &mut RobotSensors))| {
            let robot = id as u32;
            let b = &world.robots[id];
            let pose = Pose { x_mm: (b.x * 1000.0) as i32, y_mm: (b.y * 1000.0) as i32, theta_mrad: (b.theta * 1000.0) as i32 };
            latch(m, dev.locator, model.pass(&mut s.locator, robot, now, Some(pose)));
            let enc = Encoder { left: b.enc_left as i64 as i32, right: b.enc_right as i64 as i32 };
            latch(m, dev.encoder, model.pass(&mut s.encoder, robot, now, Some(enc)));
            let (forward, left) = world.acceleration(robot);
            let mm_s2 = |a: f64| (a * 1000.0).clamp(-ACCEL_MAX_MM_S2 as f64, ACCEL_MAX_MM_S2 as f64) as i32;
            let accel = Accel { forward: mm_s2(forward), left: mm_s2(left) };
            latch(m, dev.accelerometer, model.pass(&mut s.accelerometer, robot, now, Some(accel)));
            if now == 0 {
                m.set_input(dev.map, site_map);
            }
            let scan = sensors_due.then(|| LidarScan { range_mm: world.lidar(robot) });
            latch(m, dev.lidar, model.pass(&mut s.lidar, robot, now, scan));
            if let Some(topic) = obstacles_topic {
                // The stand-in for the native vision participant.
                let seen = sensors_due.then(|| {
                    let mut obs = Obstacles::zeroed();
                    let mut ids = [0u32; MAX_OBSTACLES];
                    obs.count = world.nearest(robot, VISION_REACH_CELLS, &mut ids) as u32;
                    for (item, other) in obs.items.iter_mut().zip(ids).take(obs.count as usize) {
                        let o = &world.robots[other as usize];
                        let mm = |v: f64| (v * 1000.0) as i32;
                        *item = Obstacle { x_mm: mm(o.x), y_mm: mm(o.y), vx_mm_s: mm(o.vx), vy_mm_s: mm(o.vy) };
                    }
                    obs
                });
                // Lost, frozen or switched off: nothing is published and the topic goes stale.
                if let Reading::Value(obs) = model.pass(&mut s.obstacles, robot, now, seen) {
                    m.native_publish(topic, obs.as_bytes());
                }
            }
            m.step();
            *hash = m.hash(deep);
        };
        match &self.pool {
            None => self.machines.iter_mut().zip(self.machine_hash.iter_mut()).zip(self.sensors.iter_mut()).enumerate().for_each(run),
            Some(pool) => pool.install(|| {
                self.machines
                    .par_iter_mut()
                    .zip(self.machine_hash.par_iter_mut())
                    .zip(self.sensors.par_iter_mut())
                    .enumerate()
                    .for_each(run)
            }),
        }

        // --- commit to the world, in robot id order ---
        let dt = self.tick_ms as f64 * 1e-3;
        for id in 0..self.machines.len() {
            let m = &mut self.machines[id];
            let cmd = MotorCmd::from_bytes(m.output(self.dev.motor)).unwrap_or_default();
            self.world.drive(id as u32, cmd.left as f64 * 1e-3, cmd.right as f64 * 1e-3, dt);
            self.world.hand_over(id as u32);
            for packet in m.sent(self.dev.radio) {
                self.radio.send(now, true, id as u32, packet);
            }
            if self.log_robot == Some(id as u32) {
                for l in m.logs() {
                    println!("[tick {:>6}] robot {id} {}: {}", l.tick, self.blueprint.spec().programs[l.program as usize].name, l.text);
                }
            }
            if !m.faults().is_empty() {
                self.fault_count += m.faults().len() as u64;
                let room = 200usize.saturating_sub(self.faults.len());
                self.faults.extend(m.drain_faults().take(room));
            }
        }
        self.tick += 1;
        self.hash()
    }

    pub fn hash(&self) -> u64 {
        let mut h = Hasher::new();
        h.u64(self.tick);
        self.world.hash_into(&mut h);
        for mh in &self.machine_hash {
            h.u64(*mh);
        }
        if !self.sensors_exact {
            for s in &self.sensors {
                s.hash_into(&mut h);
            }
        }
        h.u64(self.radio.rng);
        h.u64(self.radio.seq);
        for queue in [&self.radio.to_server, &self.radio.to_robot] {
            for ((due, seq), p) in queue {
                h.u64(*due);
                h.u64(*seq);
                h.u64(p.robot as u64);
                h.bytes(&p.data);
            }
        }
        h.u64(self.dispatcher.rng);
        h.u64(self.dispatcher.completed);
        for (dropping, kg) in self.dispatcher.dropping.iter().zip(&self.dispatcher.cargo_kg) {
            h.u64(*dropping as u64);
            h.u64(*kg as u64);
        }
        for (task, cell) in &self.dispatcher.current {
            h.bytes(task.as_bytes());
            h.u64(*cell as u64);
        }
        h.finish()
    }

    pub fn tasks_completed(&self) -> u64 {
        self.dispatcher.completed
    }
    /// Loads delivered and their total weight in kg.
    pub fn loads_delivered(&self) -> (u64, u64) {
        (self.world.delivered, self.world.delivered_kg)
    }
    /// Readings lost to dropout, or `None` if the sensors are exact.
    pub fn readings_dropped(&self) -> Option<u64> {
        (!self.sensors_exact).then(|| self.sensors.iter().map(RobotSensors::dropped).sum())
    }
    /// Scripted state of one robot's sensors.
    pub fn sensors(&self, robot: u32) -> &RobotSensors {
        &self.sensors[robot as usize]
    }
    /// Whether the input script has this robot's radio switched on.
    pub fn radio_enabled(&self, robot: u32) -> bool {
        self.radio.enabled[robot as usize]
    }
    pub fn radio_stats(&self) -> (u64, u64) {
        (self.radio.sent, self.radio.lost)
    }
    pub fn goal_of(&self, robot: u32) -> TaskAssign {
        self.dispatcher.current[robot as usize].0
    }
}
