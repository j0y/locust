//! Whole-fleet determinism. Needs `mise run programs` first.

use locust_core::{replay, Machine, Runtime};
use locust_sim::fleet::{Options, Sim};
use locust_sim::manifest::{load_scenario, Event, Loaded, PayloadCfg, PhysicsCfg, SensorCfg};
use std::path::Path;

fn load(name: &str) -> Loaded {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios").join(name);
    load_scenario(&path).unwrap()
}

fn scenario() -> Loaded {
    load("small.toml")
}

/// Noisy, late and lost readings, plus three scripted sensor failures.
fn degraded() -> Loaded {
    load("degraded.toml")
}

fn sensor_event(tick: u64, robot: u32, action: &str, sensor: &str) -> Event {
    Event { tick, robot, action: action.into(), sensor: Some(sensor.into()) }
}

fn hashes(loaded: &Loaded, threads: usize, reverse: bool, ticks: u64) -> Vec<u64> {
    let opt = Options { threads, deep_hash: true, reverse_run_order: reverse, record_robot: None, log_robot: None };
    let mut sim = Sim::new(loaded, &opt).unwrap();
    (0..ticks).map(|_| sim.step()).collect()
}

#[test]
fn same_hashes_for_any_thread_count_and_program_order() {
    let loaded = scenario();
    let reference = hashes(&loaded, 1, false, 800);
    assert_eq!(reference, hashes(&loaded, 1, false, 800), "repeat run");
    assert_eq!(reference, hashes(&loaded, 2, false, 800), "2 threads");
    assert_eq!(reference, hashes(&loaded, 7, false, 800), "7 threads");
    assert_eq!(reference, hashes(&loaded, 4, true, 800), "reverse program order");
}

#[test]
fn seed_and_input_script_change_the_run() {
    let loaded = scenario();
    let reference = hashes(&loaded, 4, false, 700);
    let mut other = scenario();
    other.scenario.seed += 1;
    assert_ne!(reference[0], hashes(&other, 4, false, 1)[0], "seed must matter from the first tick");

    // Dropping the scripted radio outage (tick 500) changes nothing before it
    // and something after it.
    let mut no_events = scenario();
    no_events.scenario.event.clear();
    let h = hashes(&no_events, 4, false, 700);
    assert_eq!(reference[..500], h[..500]);
    assert_ne!(reference[699], h[699]);
}

#[test]
fn robots_do_useful_work_without_faults() {
    let loaded = scenario();
    let opt = Options { threads: 4, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    for _ in 0..6000 {
        sim.step();
    }
    assert_eq!(sim.fault_count, 0, "{:?}", sim.faults);
    assert!(sim.tasks_completed() >= 20, "only {} tasks completed", sim.tasks_completed());
}

/// At this density robots used to meet at crossings, stop touching with
/// each in the other's way, and lock the floor up queue by queue.
#[test]
fn a_thousand_robots_keep_apart_and_keep_moving() {
    let loaded = load("fleet-1000.toml");
    let opt = Options { threads: 0, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let opt = Options { threads: std::thread::available_parallelism().map_or(1, |n| n.get()), ..opt };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    let mut closest = f64::MAX;
    for _ in 0..6000 {
        sim.step();
        for (id, a) in sim.world.robots.iter().enumerate() {
            let mut other = [0u32; 1];
            if sim.world.nearest(id as u32, 1, &mut other) == 1 {
                let b = &sim.world.robots[other[0] as usize];
                closest = closest.min(((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt());
            }
        }
    }
    let bumps: u64 = sim.world.robots.iter().map(|b| b.bumps as u64).sum();
    // Two robots touch at 0.44 m between centres.
    assert!(closest > 0.48, "two robots came within {closest:.3} m of each other");
    assert_eq!(bumps, 0, "moves refused");
    assert!(sim.tasks_completed() >= 600, "only {} tasks completed", sim.tasks_completed());
}

/// Two robots used to end up each on the other's goal in the short stretch
/// of aisle between two crossings, facing opposite ways. Each waited at its
/// crossing for room in the lane the other's queue stood in, for good: in
/// this run from minute 23 on.
#[test]
fn queues_waiting_on_each_other_across_two_crossings_come_apart() {
    let loaded = load("warehouse.toml");
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let opt = Options { threads, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    let minute = 60_000 / sim.tick_ms;
    let mut anchor: Vec<(f64, f64, u64)> = sim.world.robots.iter().map(|b| (b.x, b.y, 0)).collect();
    let mut longest = 0;
    for tick in 1..=26 * minute {
        sim.step();
        for (b, a) in sim.world.robots.iter().zip(&mut anchor) {
            if (b.x - a.0).powi(2) + (b.y - a.1).powi(2) > 0.25 {
                *a = (b.x, b.y, tick);
            }
            longest = longest.max(tick - a.2);
        }
    }
    let bumps: u64 = sim.world.robots.iter().map(|b| b.bumps as u64).sum();
    assert_eq!(bumps, 0, "moves refused");
    assert!(longest < 90 * minute / 60, "a robot stood still for {} s", longest * sim.tick_ms / 1000);
}

/// Queues used to back up through crossings and block the traffic across
/// them, until the middle of the floor stood still: after ten minutes the
/// fleet was down to two thirds of its early rate, and falling.
#[test]
fn a_thousand_robots_keep_their_rate_up() {
    let loaded = load("fleet-1000.toml");
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let opt = Options { threads, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    let minute = 60_000 / sim.tick_ms;
    // Where each robot last was more than 0.5 m from, and since when.
    let mut anchor: Vec<(f64, f64, u64)> = sim.world.robots.iter().map(|b| (b.x, b.y, 0)).collect();
    let (mut early, mut late, mut longest) = (0, 0, 0);
    for tick in 1..=10 * minute {
        let before = sim.tasks_completed();
        sim.step();
        match tick / minute {
            2..=3 => early += sim.tasks_completed() - before,
            8..=9 => late += sim.tasks_completed() - before,
            _ => {}
        }
        for (b, a) in sim.world.robots.iter().zip(&mut anchor) {
            if (b.x - a.0).powi(2) + (b.y - a.1).powi(2) > 0.25 {
                *a = (b.x, b.y, tick);
            }
            longest = longest.max(tick - a.2);
        }
    }
    assert!(early >= 900, "only {early} tasks in minutes 3 and 4");
    assert!(late * 10 >= early * 9, "{late} tasks in minutes 9 and 10, {early} in minutes 3 and 4");
    assert!(longest < 90 * minute / 60, "a robot stood still for {} s", longest * sim.tick_ms / 1000);
}

#[test]
fn a_recorded_robot_replays_identically_on_its_own() {
    let loaded = scenario();
    let robot = 3; // the one that loses its radio
    let opt = Options { threads: 4, deep_hash: false, reverse_run_order: false, record_robot: Some(robot), log_robot: None };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    let mut expected = Vec::new();
    for _ in 0..2000 {
        sim.step();
        expected.push(sim.machines[robot as usize].hash(true));
    }
    let log = sim.machines[robot as usize].take_recording().unwrap();

    let bp = Runtime::new().compile(loaded.spec.clone(), &loaded.modules).unwrap();
    let mut alone = Machine::new(&bp, robot, loaded.scenario.seed);
    let mut got = Vec::new();
    assert!(replay(&mut alone, &log, |m| got.push(m.hash(true))));
    assert_eq!(got, expected);
}

#[test]
fn imperfect_sensors_are_just_as_deterministic() {
    let loaded = degraded();
    let reference = hashes(&loaded, 1, false, 1600);
    assert_eq!(reference, hashes(&loaded, 1, false, 1600), "repeat run");
    assert_eq!(reference, hashes(&loaded, 5, false, 1600), "5 threads");
    assert_eq!(reference, hashes(&loaded, 4, true, 1600), "reverse program order");

    let mut other = degraded();
    other.scenario.seed += 1;
    assert_ne!(reference[0], hashes(&other, 4, false, 1)[0], "seed must matter");
}

#[test]
fn sensor_settings_of_zero_change_nothing() {
    let mut zeroed = scenario();
    for name in ["locator", "encoder", "lidar", "obstacles", "accelerometer"] {
        zeroed.scenario.sensor.insert(name.into(), SensorCfg::default());
    }
    assert_eq!(hashes(&scenario(), 4, false, 600), hashes(&zeroed, 4, false, 600));
}

#[test]
fn one_noisy_sensor_changes_the_run_but_robots_still_work() {
    let mut noisy = scenario();
    noisy.scenario.sensor.insert("lidar".into(), SensorCfg { noise_mm: 20, ..Default::default() });
    assert_ne!(hashes(&scenario(), 4, false, 300), hashes(&noisy, 4, false, 300));

    let opt = Options { threads: 4, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let mut sim = Sim::new(&degraded(), &opt).unwrap();
    for _ in 0..6000 {
        sim.step();
    }
    assert!(sim.tasks_completed() >= 20, "only {} tasks completed", sim.tasks_completed());
    assert!(sim.readings_dropped().unwrap() > 0);
    assert!(sim.machines.iter().all(|m| !m.halted()));
}

#[test]
fn a_robot_with_failing_sensors_replays_identically_on_its_own() {
    let loaded = degraded();
    let robot = 5; // the one that loses its locator
    let opt = Options { threads: 4, deep_hash: false, reverse_run_order: false, record_robot: Some(robot), log_robot: None };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    let mut expected = Vec::new();
    for _ in 0..2000 {
        sim.step();
        expected.push(sim.machines[robot as usize].hash(true));
    }
    let log = sim.machines[robot as usize].take_recording().unwrap();

    // The replay knows nothing about the sensor model: the bad readings are in the log.
    let bp = Runtime::new().compile(loaded.spec.clone(), &loaded.modules).unwrap();
    let mut alone = Machine::new(&bp, robot, loaded.scenario.seed);
    let mut got = Vec::new();
    assert!(replay(&mut alone, &log, |m| got.push(m.hash(true))));
    assert_eq!(got, expected);
}

#[test]
fn losing_the_locator_stops_the_wheels_until_it_returns() {
    let mut loaded = scenario();
    loaded.scenario.event = vec![sensor_event(300, 3, "sensor_off", "locator"), sensor_event(900, 3, "sensor_ok", "locator")];
    let opt = Options { threads: 2, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    let motor = sim.blueprint.device("motor").unwrap();
    let drive = sim.blueprint.program("drive").unwrap() as u32;
    let mut moved_before = false;
    for tick in 0..1500u64 {
        sim.step();
        let stopped = sim.machines[3].output(motor).iter().all(|b| *b == 0);
        match tick {
            0..300 => moved_before |= !stopped,
            // The planner stops within its 500 ms odometry timeout, plus a tick or two to take effect.
            400..900 => assert!(stopped, "tick {tick}: wheels still driven without a position"),
            _ => {}
        }
    }
    assert!(moved_before);
    // The drive program reported a device error on every tick without a position...
    let errors = sim.faults.iter().filter(|f| f.machine == 3 && f.program == drive).count();
    assert!(errors >= 190, "{errors}"); // the simulator keeps the first 200 faults
    assert!(sim.faults.iter().all(|f| f.machine == 3 && f.kind == locust_core::FaultKind::ProgramError));
    // ...and afterwards the robot carried on and nothing was restarted or halted.
    assert!(!sim.machines[3].output(motor).iter().all(|b| *b == 0) || sim.tasks_completed() > 0);
    assert!(!sim.machines[3].halted());
}

#[test]
fn a_slick_floor_is_just_as_deterministic() {
    // So that the slipping code runs.
    let loaded = load("slick.toml");
    let reference = hashes(&loaded, 1, false, 1600);
    assert_eq!(reference, hashes(&loaded, 1, false, 1600), "repeat run");
    assert_eq!(reference, hashes(&loaded, 5, false, 1600), "5 threads");
    assert_eq!(reference, hashes(&loaded, 4, true, 1600), "reverse program order");

    let mut grippy = load("slick.toml");
    grippy.scenario.physics.friction = 0.8;
    assert_ne!(reference, hashes(&grippy, 4, false, 1600), "friction must matter");
}

#[test]
fn robots_slide_on_a_slick_floor_and_not_on_a_dry_one() {
    let run = |name: &str| {
        let opt = Options { threads: 4, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
        let mut sim = Sim::new(&load(name), &opt).unwrap();
        for _ in 0..6000 {
            sim.step();
        }
        assert_eq!(sim.fault_count, 0, "{name}: {:?}", sim.faults);
        let slipped: f64 = sim.world.robots.iter().map(|b| b.slipped).sum();
        (sim.tasks_completed(), slipped)
    };
    let (tasks, slipped) = run("small.toml");
    assert!(tasks >= 20, "only {tasks} tasks completed");
    assert_eq!(slipped, 0.0, "nothing should slip on a dry floor");
    let (slick_tasks, slipped) = run("slick.toml");
    assert!(slipped > 10.0, "only {slipped} m of slip");
    assert!(slick_tasks < tasks);
}

#[test]
fn bad_physics_settings_are_refused() {
    let refuse = |mass_kg: u32, motor_force_n: u32, friction: f64| {
        let mut loaded = scenario();
        loaded.scenario.physics = PhysicsCfg { mass_kg, motor_force_n, friction };
        loaded.scenario.check().unwrap_err()
    };
    assert!(refuse(0, 120, 0.8).contains("mass_kg"));
    assert!(refuse(40, 0, 0.8).contains("motor_force_n"));
    assert!(refuse(40, 120, 0.0).contains("friction"));
    assert!(refuse(40, 120, f64::NAN).contains("friction"));

    // A load of 0 kg would be no load.
    for kg in [[50, 20], [0, 20], [20, 10_001]] {
        let mut loaded = scenario();
        loaded.scenario.payload = PayloadCfg { kg };
        assert!(loaded.scenario.check().unwrap_err().contains("range"), "{kg:?}");
    }
}

#[test]
fn a_scenario_that_says_nothing_gets_the_normal_robot_floor_and_loads() {
    let loaded = scenario();
    assert_eq!(loaded.scenario.physics, PhysicsCfg { mass_kg: 40, motor_force_n: 300, friction: 0.8 });
    assert_eq!(loaded.scenario.payload, PayloadCfg { kg: [20, 80] });
    // Naming one setting leaves the others as they are.
    assert_eq!(load("slick.toml").scenario.physics, PhysicsCfg { mass_kg: 40, motor_force_n: 300, friction: 0.1 });
}

#[test]
fn robots_carry_loads_and_the_weight_matters() {
    let loaded = scenario();
    let reference = hashes(&loaded, 4, false, 1600);

    let opt = Options { threads: 4, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    let mut seen_loaded = false;
    for _ in 0..6000 {
        sim.step();
        seen_loaded |= sim.world.robots.iter().any(|b| b.load > 0.0);
    }
    assert!(seen_loaded);
    assert_eq!(sim.fault_count, 0, "{:?}", sim.faults);
    let (loads, kg) = sim.loads_delivered();
    assert!(loads >= 8, "only {loads} loads delivered");
    let range = loaded.scenario.payload.kg;
    assert!(kg >= loads * range[0] as u64 && kg <= loads * range[1] as u64);
    // A pick-up and a drop-off are one task each.
    assert!(sim.tasks_completed() >= 2 * loads);

    assert_eq!(sim.world.missed_handovers, 0);

    let mut weightless = scenario();
    weightless.scenario.payload = PayloadCfg { kg: [1, 1] };
    assert_ne!(reference, hashes(&weightless, 4, false, 1600), "the weight must matter");
}

/// The small scenario with weak motors and every load at the top of the
/// range: a loaded robot manages 1 m/s².
fn heavy() -> Loaded {
    let mut loaded = scenario();
    loaded.scenario.physics.motor_force_n = 120;
    loaded.scenario.payload = PayloadCfg { kg: [80, 80] };
    loaded
}

/// Loads delivered and moves refused over one simulated minute.
fn deliveries(loaded: &Loaded) -> (u64, u64) {
    let opt = Options { threads: 4, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let mut sim = Sim::new(loaded, &opt).unwrap();
    for _ in 0..6000 {
        sim.step();
    }
    assert!(sim.machines.iter().all(|m| !m.halted()));
    let bumps = sim.world.robots.iter().map(|b| b.bumps as u64).sum();
    (sim.loads_delivered().0, bumps)
}

#[test]
fn robots_that_know_how_slowly_they_brake_deliver_heavy_loads() {
    // Without the accelerometer the planner drives as if the robot were
    // empty; that delivers 1 load and has 11 moves refused.
    let (loads, bumps) = deliveries(&heavy());
    assert!(loads >= 8, "only {loads} loads delivered");
    assert!(bumps <= 2, "{bumps} moves refused");

    // A poor accelerometer is enough.
    let mut noisy = heavy();
    let poor = SensorCfg { noise_mm_s2: 300, bias_mm_s2: 150, dropout: 0.02, delay_ms: 20, ..Default::default() };
    noisy.scenario.sensor.insert("accelerometer".into(), poor);
    let (loads, bumps) = deliveries(&noisy);
    assert!(loads >= 8, "only {loads} loads delivered with a noisy accelerometer");
    assert!(bumps <= 2, "{bumps} moves refused with a noisy accelerometer");
}

#[test]
fn the_weight_from_the_server_stands_in_for_a_dead_accelerometer() {
    // Every accelerometer fails after 3 s, before any robot has a load. What
    // was measured until then still holds for the motors, and the weight
    // sent with each task says what it is worth with the load on board.
    let mut loaded = heavy();
    loaded.scenario.event = (0..loaded.scenario.robots).map(|r| sensor_event(300, r, "sensor_off", "accelerometer")).collect();
    let (loads, bumps) = deliveries(&loaded);
    assert!(loads >= 8, "only {loads} loads delivered");
    assert!(bumps <= 2, "{bumps} moves refused");
}

#[test]
fn bad_sensor_settings_and_events_are_refused() {
    let refuse = |change: &dyn Fn(&mut Loaded)| {
        let mut loaded = scenario();
        change(&mut loaded);
        loaded.scenario.check().unwrap_err()
    };
    let err = refuse(&|l| drop(l.scenario.sensor.insert("sonar".into(), SensorCfg::default())));
    assert!(err.contains("unknown sensor"), "{err}");
    let err = refuse(&|l| drop(l.scenario.sensor.insert("encoder".into(), SensorCfg { noise_mm: 5, ..Default::default() })));
    assert!(err.contains("noise_mm"), "{err}");
    let err = refuse(&|l| drop(l.scenario.sensor.insert("lidar".into(), SensorCfg { dropout: 1.5, ..Default::default() })));
    assert!(err.contains("between 0 and 1"), "{err}");
    let err = refuse(&|l| drop(l.scenario.sensor.insert("accelerometer".into(), SensorCfg { noise_mm: 5, ..Default::default() })));
    assert!(err.contains("noise_mm"), "{err}");
    let err = refuse(&|l| drop(l.scenario.sensor.insert("locator".into(), SensorCfg { bias_mm_s2: 5, ..Default::default() })));
    assert!(err.contains("bias_mm_s2"), "{err}");
    let err = refuse(&|l| l.scenario.event.push(sensor_event(1, 0, "sensor_off", "sonar")));
    assert!(err.contains("unknown sensor"), "{err}");
    let err = refuse(&|l| l.scenario.event.push(Event { tick: 1, robot: 0, action: "sensor_off".into(), sensor: None }));
    assert!(err.contains("needs `sensor`"), "{err}");
    let err = refuse(&|l| l.scenario.event.push(sensor_event(1, 99, "sensor_ok", "lidar")));
    assert!(err.contains("no such robot"), "{err}");
}
