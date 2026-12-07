//! Diagnostic: how a scenario's traffic holds up over time.
//! `cargo run --release --example jam -- scenarios/fleet-1000.toml [ticks] [window] [map | graph | why | time | dump x y [r] | follow id from [every]]`
//!
//! Per window: tasks, distance, refused moves, robots that ended it within
//! 0.5 m of where they began (`still`; `still3`: three windows running),
//! robots that have now kept within 0.5 m of one spot for 90 s (`idle90`), the
//! longest any robot did so in the window (`worst s`), and robots at rest
//! inside a crossing (`in box`). `why` adds what the planners of the robots
//! at rest say they are doing; `graph` and `dump` show it per robot. `time`
//! adds where the window's robot-seconds went: driving, or at rest and why.
use locust_sim::fleet::{Options, Sim};
use locust_sim::manifest::load_scenario;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let loaded = load_scenario(std::path::Path::new(&args[0])).unwrap();
    let ticks: u64 = args.get(1).map_or(30000, |s| s.parse().unwrap());
    let window: u64 = args.get(2).map_or(1500, |s| s.parse().unwrap());
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let opt = Options { threads, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None };
    let mut sim = Sim::new(&loaded, &opt).unwrap();
    let n = sim.world.robots.len();
    // Log lines are not part of the state, so listening changes nothing.
    for m in &mut sim.machines { m.set_logging(true) }
    let mut why: Vec<String> = vec![String::from("?"); n];
    let planner = sim.blueprint.spec().programs.iter().position(|p| p.name == "planner").unwrap();
    let mut anchor: Vec<(f64, f64, u64)> = sim.world.robots.iter().map(|b| (b.x, b.y, 0)).collect();
    let mut worst = 0u64;
    let mut spent: Vec<(String, u64)> = Vec::new();
    let mode = args.get(3).map(String::as_str);
    let crossing = |w: &locust_sim::world::World, x: f64, y: f64| {
        let (cx, cy) = (x as i64, y as i64);
        [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)].iter().filter(|(dx, dy)| w.is_wall(cx + dx, cy + dy)).count() == 1
    };
    let mut at: Vec<(f64, f64)> = sim.world.robots.iter().map(|b| (b.x, b.y)).collect();
    let (mut tasks, mut dist, mut bumps) = (0u64, 0f64, 0u64);
    let mut stuck_for = vec![0u32; n];
    println!("{:>7} {:>6} {:>8} {:>6} {:>6} {:>6} {:>6} {:>7} {:>6}", "sim s", "tasks", "dist m", "bumps", "still", "still3", "idle90", "worst s", "in box");
    for t in 1..=ticks {
        sim.step();
        for (i, m) in sim.machines.iter().enumerate() {
            for l in m.logs() {
                if l.program as usize == planner { why[i] = l.text.clone() }
            }
            let b = &sim.world.robots[i];
            let a = &mut anchor[i];
            if (b.x - a.0).powi(2) + (b.y - a.1).powi(2) > 0.25 { *a = (b.x, b.y, t) }
            worst = worst.max(t - a.2);
            if mode == Some("time") {
                let key = if b.vx * b.vx + b.vy * b.vy >= 0.05 * 0.05 { "(moving)" } else { why[i].as_str() };
                match spent.iter_mut().find(|e| e.0 == key) {
                    Some(e) => e.1 += 1,
                    None => spent.push((key.to_string(), 1)),
                }
            }
        }
        // `follow ID FROM [EVERY]`: one robot and what it could see, from tick FROM on.
        if mode == Some("follow") && t >= args[5].parse::<u64>().unwrap() && t % args.get(6).map_or(5, |s| s.parse::<u64>().unwrap()) == 0 {
            let i: usize = args[4].parse().unwrap();
            let me = &sim.world.robots[i];
            let (hx, hy) = (me.theta.cos(), me.theta.sin());
            let mut ids = [0u32; 4];
            let k = sim.world.nearest(i as u32, 3, &mut ids);
            let mut line = format!("{t:>6} {:>6.2} {:>6.2} hd {:>4.0} v {:.2} {:<28}", me.x, me.y, me.theta.to_degrees(), (me.vx * me.vx + me.vy * me.vy).sqrt(), why[i]);
            for &o in &ids[..k] {
                let b = &sim.world.robots[o as usize];
                let (rx, ry) = (b.x - me.x, b.y - me.y);
                line += &format!(" | {o} {:+.1} {:+.1} v{:.1}", rx * hx + ry * hy, ry * hx - rx * hy, (b.vx * b.vx + b.vy * b.vy).sqrt());
            }
            println!("{line}");
        }
        if t % window == 0 {
            let d: f64 = sim.world.robots.iter().map(|b| b.travelled).sum();
            let b: u64 = sim.world.robots.iter().map(|b| b.bumps as u64).sum();
            let mut still = 0;
            for (i, r) in sim.world.robots.iter().enumerate() {
                let moved = ((r.x - at[i].0).powi(2) + (r.y - at[i].1).powi(2)).sqrt();
                if moved < 0.5 { stuck_for[i] += 1; still += 1 } else { stuck_for[i] = 0 }
                at[i] = (r.x, r.y);
            }
            let still3 = stuck_for.iter().filter(|&&s| s >= 3).count();
            let secs = |ticks: u64| ticks as f64 * sim.tick_ms as f64 * 1e-3;
            let idle90 = anchor.iter().filter(|a| secs(t - a.2) >= 90.0).count();
            let resting = |r: &locust_sim::world::Body| r.vx * r.vx + r.vy * r.vy < 0.05 * 0.05;
            let in_box = sim.world.robots.iter().filter(|r| resting(r) && crossing(&sim.world, r.x, r.y)).count();
            println!("{:>7.0} {:>6} {:>8.0} {:>6} {:>6} {:>6} {:>6} {:>7.0} {:>6}", secs(t), sim.tasks_completed() - tasks, d - dist, b - bumps, still, still3, idle90, secs(worst), in_box);
            if mode == Some("why") {
                let mut by = std::collections::BTreeMap::<&str, (u32, u32)>::new();
                for (i, r) in sim.world.robots.iter().enumerate() {
                    if resting(r) {
                        let e = by.entry(&why[i]).or_default();
                        e.0 += 1;
                        e.1 += crossing(&sim.world, r.x, r.y) as u32;
                    }
                }
                for (k, (c, x)) in by { println!("        {c:>4} at rest ({x:>3} in a crossing): {k}") }
            }
            if mode == Some("time") {
                spent.sort_by(|a, b| b.1.cmp(&a.1));
                let all: u64 = spent.iter().map(|e| e.1).sum();
                for (k, c) in &spent { println!("        {:>5.1} %  {k}", *c as f64 * 100.0 / all as f64) }
                spent.clear();
            }
            worst = 0;
            (tasks, dist, bumps) = (sim.tasks_completed(), d, b);
        }
    }
    // Where the long-stuck robots are.
    let (w, h) = (sim.world.width, sim.world.height);
    let mut grid = vec![b'.'; w * h];
    for (i, wall) in sim.world.walls.iter().enumerate() { if *wall { grid[i] = b'#' } }
    for (i, r) in sim.world.robots.iter().enumerate() {
        let c = (r.y as usize) * w + r.x as usize;
        let q = ((r.theta / std::f64::consts::FRAC_PI_2).round() as i64).rem_euclid(4) as usize;
        let ch = if stuck_for[i] >= 3 { b">^<v"[q] } else { b"o"[0] };
        grid[c] = if grid[c] == b'.' || grid[c] == b'o' { ch } else { b'*' };
    }
    if mode == Some("map") {
        for y in (0..h).rev() { println!("{}", String::from_utf8_lossy(&grid[y * w..(y + 1) * w])); }
    }
    if mode == Some("graph") {
        // Who waits on whom, by the planner's own strip rule.
        let motor = sim.blueprint.device("motor").unwrap();
        let waits_on = |i: usize| -> Option<usize> {
            let me = &sim.world.robots[i];
            let mut ids = [0u32; 4];
            let k = sim.world.nearest(i as u32, 3, &mut ids);
            let (hx, hy) = (me.theta.cos(), me.theta.sin());
            for &o in &ids[..k] {
                let b = &sim.world.robots[o as usize];
                let (rx, ry) = (b.x - me.x, b.y - me.y);
                let (along, left) = (rx * hx + ry * hy, ry * hx - rx * hy);
                if along > 0.0 && along < 1.0 && left.abs() < 0.55 { return Some(o as usize) }
            }
            None
        };
        let show = |i: usize| {
            let b = &sim.world.robots[i];
            let g = sim.goal_of(i as u32);
            let out = sim.machines[i].output(motor);
            let wv = |k: usize| i32::from_le_bytes(out[k..k + 4].try_into().unwrap());
            let l = sim.world.lidar(i as u32);
            let rel = waits_on(i).map(|o| { let ob = &sim.world.robots[o]; let (rx, ry) = (ob.x - b.x, ob.y - b.y); let (hx, hy) = (b.theta.cos(), b.theta.sin()); format!("-> {o} along {:.2} left {:.2}", rx * hx + ry * hy, ry * hx - rx * hy) }).unwrap_or_default();
            println!("    {i:>4} at {:>6.2} {:>6.2} hd {:>4.0} goal {:>6.1} {:>6.1} load {:>2.0} cmd {}/{} stuck {} front {} rear {} {} {rel}", b.x, b.y, b.theta.to_degrees(), g.x_mm as f64 * 1e-3, g.y_mm as f64 * 1e-3, b.load, wv(0), wv(4), stuck_for[i], l[0].min(l[1]).min(l[15]), l[8].min(l[7]).min(l[9]), why[i]);
        };
        let mut seen = vec![false; n];
        let (mut cycles, mut roots) = (std::collections::BTreeMap::<usize, usize>::new(), 0);
        for i in 0..n {
            if stuck_for[i] < 2 || seen[i] { continue }
            let mut path = vec![i];
            let mut cur = i;
            loop {
                seen[cur] = true;
                match waits_on(cur) {
                    None => { roots += 1; println!("root (waits on nobody), chain of {}:", path.len()); show(cur);
                        let me = &sim.world.robots[cur];
                        let mut ids = [0u32; 4];
                        let k = sim.world.nearest(cur as u32, 3, &mut ids);
                        let (hx, hy) = (me.theta.cos(), me.theta.sin());
                        for &o in &ids[..k] {
                            let b = &sim.world.robots[o as usize];
                            let (rx, ry) = (b.x - me.x, b.y - me.y);
                            println!("        near {o}: along {:.2} left {:.2} v {:.2} {:.2} hd {:.0}", rx * hx + ry * hy, ry * hx - rx * hy, b.vx, b.vy, b.theta.to_degrees());
                        }
                        break }
                    Some(o) => {
                        if let Some(pos) = path.iter().position(|&p| p == o) {
                            let cyc = &path[pos..];
                            *cycles.entry(cyc.len()).or_default() += 1;
                            println!("cycle of {}:", cyc.len());
                            if cyc.len() <= 6 { for &c in cyc { show(c) } }
                            break;
                        }
                        if seen[o] { break }
                        path.push(o);
                        cur = o;
                    }
                }
            }
        }
        println!("cycles by length: {cycles:?}, roots: {roots}");
    }
    if mode == Some("dump") {
        let (cx, cy): (f64, f64) = (args[4].parse().unwrap(), args[5].parse().unwrap());
        let r: f64 = args.get(6).map_or(4.0, |s| s.parse().unwrap());
        for y in ((cy - r).max(0.0) as usize..=((cy + r) as usize).min(h - 1)).rev() {
            let (x0, x1) = ((cx - r).max(0.0) as usize, ((cx + r) as usize).min(w - 1));
            println!("{:>4} {}", y, String::from_utf8_lossy(&grid[y * w + x0..=y * w + x1]));
        }
        let motor = sim.blueprint.device("motor").unwrap();
        for (i, b) in sim.world.robots.iter().enumerate() {
            if (b.x - cx).abs() <= r && (b.y - cy).abs() <= r {
                let g = sim.goal_of(i as u32);
                let out = sim.machines[i].output(motor);
                let wv = |k: usize| i32::from_le_bytes(out[k..k + 4].try_into().unwrap());
                println!("{i:>5} at {:>6.2} {:>6.2} hd {:>4.0} goal {:>6.1} {:>6.1} task {:>3} load {:>3.0} cmd {}/{} stuck {} bumps {} v {:.2} {}", b.x, b.y, b.theta.to_degrees(), g.x_mm as f64 * 1e-3, g.y_mm as f64 * 1e-3, g.id, b.load, wv(0), wv(4), stuck_for[i], b.bumps, (b.vx * b.vx + b.vy * b.vy).sqrt(), why[i]);
            }
        }
    }
}
