use locust_core::{replay, Machine, Runtime};
use locust_sim::fleet::{Options, Sim};
use locust_sim::manifest::{load_scenario, Loaded};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

mod view;

const USAGE: &str = "\
locust-sim: deterministic warehouse simulator

  locust-sim run <scenario.toml> [options]
      --ticks N          ticks to simulate (default 3000)
      --threads N        host threads for the run phase (default: all cores)
      --deep-hash        include every program's memory in the per-tick hash
      --hashes FILE      write one state hash per tick
      --pace             run at real-time speed instead of flat out
      --show             print the floor at the end
      --log ROBOT        print that robot's program log
      --record ROBOT FILE  record that robot's latched inputs for `replay`
  locust-sim view <scenario.toml> [options]
      run the scenario at real-time speed and show it in a browser
      --port N           port to serve the page on (default 7878)
      --threads N        host threads for the run phase (default: all cores)
      --paused           wait at tick 0 until told to play
  locust-sim verify <scenario.toml> [--ticks N]
      run the scenario with different thread counts and program run orders
      and check that every per-tick hash matches
  locust-sim replay <scenario.toml> <FILE>
      re-run one recorded robot on its own and check it behaves identically
";

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = match args.first().map(String::as_str) {
        Some("run") => run(&args[1..]),
        Some("view") => parse(&args[1..]).and_then(|a| view::serve(view::ViewArgs { scenario: a.scenario, port: a.port, threads: a.threads, paused: a.paused })),
        Some("verify") => verify(&args[1..]),
        Some("replay") => replay_cmd(&args[1..]),
        _ => Err(USAGE.to_string()),
    };
    if let Err(e) = result {
        eprintln!("{e}");
        std::process::exit(1);
    }
}

struct Args {
    scenario: PathBuf,
    positional: Vec<String>,
    ticks: u64,
    threads: usize,
    deep_hash: bool,
    hashes: Option<PathBuf>,
    pace: bool,
    show: bool,
    log: Option<u32>,
    record: Option<(u32, PathBuf)>,
    port: u16,
    paused: bool,
}

fn parse(args: &[String]) -> Result<Args, String> {
    let mut a = Args {
        scenario: PathBuf::new(),
        positional: Vec::new(),
        ticks: 3000,
        threads: std::thread::available_parallelism().map_or(1, |n| n.get()),
        deep_hash: false,
        hashes: None,
        pace: false,
        show: false,
        log: None,
        record: None,
        port: 7878,
        paused: false,
    };
    let mut it = args.iter();
    let value = |it: &mut std::slice::Iter<String>, flag: &str| it.next().cloned().ok_or(format!("{flag} needs a value"));
    let number = |s: String, flag: &str| s.replace('_', "").parse::<u64>().map_err(|_| format!("{flag}: `{s}` is not a number"));
    while let Some(arg) = it.next() {
        match arg.as_str() {
            "--ticks" => a.ticks = number(value(&mut it, arg)?, arg)?,
            "--threads" => a.threads = number(value(&mut it, arg)?, arg)? as usize,
            "--deep-hash" => a.deep_hash = true,
            "--hashes" => a.hashes = Some(value(&mut it, arg)?.into()),
            "--pace" => a.pace = true,
            "--port" => a.port = u16::try_from(number(value(&mut it, arg)?, arg)?).map_err(|_| format!("{arg}: not a port"))?,
            "--paused" => a.paused = true,
            "--show" => a.show = true,
            "--log" => a.log = Some(number(value(&mut it, arg)?, arg)? as u32),
            "--record" => a.record = Some((number(value(&mut it, arg)?, arg)? as u32, value(&mut it, arg)?.into())),
            flag if flag.starts_with("--") => return Err(format!("unknown option {flag}\n\n{USAGE}")),
            _ => a.positional.push(arg.clone()),
        }
    }
    if a.positional.is_empty() {
        return Err(USAGE.to_string());
    }
    a.scenario = a.positional.remove(0).into();
    Ok(a)
}

fn run(args: &[String]) -> Result<(), String> {
    let a = parse(args)?;
    let loaded = load_scenario(&a.scenario)?;
    if let Some((robot, _)) = &a.record {
        if *robot >= loaded.scenario.robots {
            return Err(format!("--record: no robot {robot}"));
        }
    }
    let opt = Options {
        threads: a.threads,
        deep_hash: a.deep_hash,
        reverse_run_order: false,
        record_robot: a.record.as_ref().map(|r| r.0),
        log_robot: a.log,
    };
    let setup = Instant::now();
    let mut sim = Sim::new(&loaded, &opt)?;
    let setup = setup.elapsed();
    let spec = sim.blueprint.spec().clone();
    println!(
        "{}: {} robots, {}x{} m floor, {} ms tick, {} programs per robot, {} host thread(s)",
        a.scenario.display(),
        sim.machines.len(),
        sim.world.width,
        sim.world.height,
        sim.tick_ms,
        spec.programs.len(),
        a.threads.max(1),
    );

    let mut hashes = Vec::with_capacity(a.ticks as usize);
    let mut recorded_hashes = Vec::new();
    let tick = Duration::from_millis(sim.tick_ms);
    let start = Instant::now();
    let mut slowest = Duration::ZERO;
    for n in 0..a.ticks {
        let t0 = Instant::now();
        hashes.push(sim.step());
        slowest = slowest.max(t0.elapsed());
        if let Some((robot, _)) = &a.record {
            recorded_hashes.push(sim.machines[*robot as usize].hash(true));
        }
        if a.pace {
            if let Some(wait) = (tick * (n as u32 + 1)).checked_sub(start.elapsed()) {
                std::thread::sleep(wait);
            }
        }
    }
    let wall = start.elapsed().as_secs_f64();
    let simulated = a.ticks as f64 * sim.tick_ms as f64 * 1e-3;

    println!(
        "{} ticks = {simulated:.1} s simulated in {wall:.2} s ({:.1}x real time, {:.0} ticks/s, slowest tick {:.1} ms; setup {:.2} s)",
        a.ticks,
        simulated / wall,
        a.ticks as f64 / wall,
        slowest.as_secs_f64() * 1e3,
        setup.as_secs_f64(),
    );
    println!();
    println!("{:<10} {:>6} {:>12} {:>10} {:>10} {:>10} {:>7} {:>8}", "program", "period", "activations", "fuel avg", "fuel max", "budget", "faults", "mem kB");
    let mut fuel_total = 0u64;
    for (pi, p) in spec.programs.iter().enumerate() {
        let (mut act, mut fuel, mut max, mut faults, mut mem) = (0u64, 0u64, 0u64, 0u64, 0u32);
        for m in &sim.machines {
            let s = m.stats(pi);
            act += s.activations;
            fuel += s.fuel_total;
            max = max.max(s.fuel_max);
            faults += s.faults as u64;
            mem = mem.max(s.memory_bytes);
        }
        fuel_total += fuel;
        println!("{:<10} {:>6} {:>12} {:>10} {:>10} {:>10} {:>7} {:>8}", p.name, p.period_ticks, act, fuel / act.max(1), max, p.budget, faults, mem / 1024);
    }
    let travelled: f64 = sim.world.robots.iter().map(|b| b.travelled).sum();
    let bumps: u64 = sim.world.robots.iter().map(|b| b.bumps as u64).sum();
    let (sent, lost) = sim.radio_stats();
    println!();
    println!("fuel: {:.3e} total, {:.1} million per wall second", fuel_total as f64, fuel_total as f64 / wall / 1e6);
    println!("tasks completed: {}   distance: {travelled:.0} m   refused moves: {bumps}", sim.tasks_completed());
    println!("radio: {sent} packets, {lost} lost   faults: {}   halted machines: {}", sim.fault_count, sim.machines.iter().filter(|m| m.halted()).count());
    let p = sim.world.physics;
    let slipped: f64 = sim.world.robots.iter().map(|b| b.slipped).sum();
    println!(
        "physics: {:.0} kg robots, motors {:.1} m/s² without a load, grip {:.1} m/s², tyres slipped {slipped:.1} m",
        p.mass,
        p.motor_force / p.mass,
        p.friction * locust_sim::world::GRAVITY
    );
    let (loads, kg) = sim.loads_delivered();
    let range = loaded.scenario.payload.kg;
    let carrying = sim.world.robots.iter().filter(|b| b.load > 0.0).count();
    println!(
        "loads: {loads} of {}-{} kg delivered ({kg} kg in all), {carrying} robots carrying one now, {} handovers missed",
        range[0], range[1], sim.world.missed_handovers
    );
    if let Some(dropped) = sim.readings_dropped() {
        let names: Vec<&str> = loaded.scenario.sensor.keys().map(String::as_str).collect();
        let scripted = loaded.scenario.event.iter().filter(|e| e.sensor.is_some()).count();
        println!("sensors: imperfect [{}], {dropped} readings dropped, {scripted} scripted sensor events", names.join(", "));
    }
    for f in sim.faults.iter().take(10) {
        println!("  fault: tick {} robot {} {}: {:?} ({:?}): {}", f.tick, f.machine, spec.programs[f.program as usize].name, f.kind, f.action, f.detail);
    }
    println!("final state hash: {:016x}", hashes.last().copied().unwrap_or(0));

    if a.show {
        println!("\n{}", sim.world.render());
        println!("robot      x      y  heading   goal x  goal y  task  load kg  cmd l/r mm/s");
        let motor = sim.blueprint.device("motor").unwrap();
        for (id, b) in sim.world.robots.iter().enumerate().take(40) {
            let g = sim.goal_of(id as u32);
            let out = sim.machines[id].output(motor);
            let w = |i: usize| i32::from_le_bytes(out[i..i + 4].try_into().unwrap());
            println!(
                "{id:>5} {:>6.2} {:>6.2} {:>7.0}° {:>8.1} {:>7.1} {:>5} {:>8.0}  {}/{}",
                b.x, b.y, b.theta.to_degrees(), g.x_mm as f64 * 1e-3, g.y_mm as f64 * 1e-3, g.id, b.load, w(0), w(4)
            );
        }
    }
    if let Some(path) = &a.hashes {
        let text: String = hashes.iter().map(|h| format!("{h:016x}\n")).collect();
        std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    if let Some((robot, path)) = &a.record {
        let log = sim.machines[*robot as usize].take_recording().unwrap_or_default();
        let mut file = Vec::new();
        file.extend_from_slice(MAGIC);
        file.extend_from_slice(&robot.to_le_bytes());
        file.extend_from_slice(&sim.seed.to_le_bytes());
        file.extend_from_slice(&(recorded_hashes.len() as u64).to_le_bytes());
        for h in &recorded_hashes {
            file.extend_from_slice(&h.to_le_bytes());
        }
        file.extend_from_slice(&log);
        std::fs::write(path, &file).map_err(|e| format!("{}: {e}", path.display()))?;
        println!("recorded robot {robot}: {} ticks, {} bytes of inputs ({} bytes/tick) -> {}", recorded_hashes.len(), log.len(), log.len() / recorded_hashes.len().max(1), path.display());
    }
    Ok(())
}

const MAGIC: &[u8; 8] = b"LOCUSTR1";

fn hashes_of(loaded: &Loaded, ticks: u64, threads: usize, reverse: bool) -> Result<(Vec<u64>, f64), String> {
    let opt = Options { threads, deep_hash: true, reverse_run_order: reverse, record_robot: None, log_robot: None };
    let mut sim = Sim::new(loaded, &opt)?;
    let start = Instant::now();
    let hashes = (0..ticks).map(|_| sim.step()).collect();
    Ok((hashes, start.elapsed().as_secs_f64()))
}

fn verify(args: &[String]) -> Result<(), String> {
    let mut a = parse(args)?;
    if !args.iter().any(|s| s == "--ticks") {
        a.ticks = 1000;
    }
    let loaded = load_scenario(&a.scenario)?;
    let cores = std::thread::available_parallelism().map_or(1, |n| n.get());
    let (reference, secs) = hashes_of(&loaded, a.ticks, 1, false)?;
    println!("reference: 1 thread, {} ticks, {secs:.2} s, final hash {:016x}", a.ticks, reference.last().unwrap_or(&0));
    let mut failed = false;
    for (name, threads, reverse) in [
        ("1 thread again", 1, false),
        ("2 threads", 2, false),
        ("3 threads", 3, false),
        ("all cores", cores, false),
        ("all cores, programs run in reverse order", cores, true),
    ] {
        let (hashes, secs) = hashes_of(&loaded, a.ticks, threads, reverse)?;
        match hashes.iter().zip(&reference).position(|(a, b)| a != b) {
            None => println!("  ok        {name} ({secs:.2} s)"),
            Some(t) => {
                failed = true;
                println!("  MISMATCH  {name}: first differs at tick {t}");
            }
        }
    }
    if let Some(path) = &a.hashes {
        let text: String = reference.iter().map(|h| format!("{h:016x}\n")).collect();
        std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    if failed {
        return Err("determinism check FAILED".into());
    }
    println!("all {} per-tick hashes identical in every configuration (program memory included)", a.ticks);
    Ok(())
}

fn replay_cmd(args: &[String]) -> Result<(), String> {
    let a = parse(args)?;
    let file = a.positional.first().ok_or(USAGE)?;
    let loaded = load_scenario(&a.scenario)?;
    let bytes = std::fs::read(Path::new(file)).map_err(|e| format!("{file}: {e}"))?;
    if bytes.len() < 28 || &bytes[..8] != MAGIC {
        return Err(format!("{file}: not a locust recording"));
    }
    let u64_at = |i: usize| u64::from_le_bytes(bytes[i..i + 8].try_into().unwrap());
    let robot = u32::from_le_bytes(bytes[8..12].try_into().unwrap());
    let (seed, n) = (u64_at(12), u64_at(20) as usize);
    let log_start = 28 + n * 8;
    if bytes.len() < log_start {
        return Err(format!("{file}: truncated"));
    }
    let expected: Vec<u64> = (0..n).map(|i| u64_at(28 + i * 8)).collect();

    // Just the one machine: no world, no other robots, no radio model.
    let bp = Runtime::new().compile(loaded.spec.clone(), &loaded.modules).map_err(|e| e.to_string())?;
    let mut machine = Machine::new(&bp, robot, seed);
    let mut got = Vec::with_capacity(n);
    if !replay(&mut machine, &bytes[log_start..], |m| got.push(m.hash(true))) {
        return Err(format!("{file}: malformed input log"));
    }
    if got.len() != n {
        return Err(format!("recording has {n} ticks, replay produced {}", got.len()));
    }
    match got.iter().zip(&expected).position(|(a, b)| a != b) {
        None => {
            println!("replayed robot {robot} alone for {n} ticks: machine state identical to the fleet run on every tick");
            Ok(())
        }
        Some(t) => Err(format!("replay DIVERGED from the recording at tick {t}")),
    }
}
