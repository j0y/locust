//! Diagnostic: find pairs of robots that end up touching, and print how they got there.
//! `touch <scenario> <ticks> [skip] [show]`
use locust_sim::fleet::{Options, Sim};
use locust_sim::manifest::load_scenario;

fn sim(path: &str) -> Sim {
    let loaded = load_scenario(std::path::Path::new(path)).unwrap();
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    Sim::new(&loaded, &Options { threads, deep_hash: false, reverse_run_order: false, record_robot: None, log_robot: None }).unwrap()
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let ticks: u64 = args[1].parse().unwrap();
    let skip: usize = args.get(2).map_or(0, |s| s.parse().unwrap());
    let show: usize = args.get(3).map_or(3, |s| s.parse().unwrap());
    let mut s = sim(&args[0]);
    let n = s.world.robots.len();
    let mut events: Vec<(u64, usize, usize)> = Vec::new();
    let mut kinds = std::collections::BTreeMap::<String, u32>::new();
    let motor = s.blueprint.device("motor").unwrap();
    let mut closest = f64::MAX;
    let mut close = std::collections::BTreeSet::new();
    for t in 0..ticks {
        s.step();
        let mut now = std::collections::BTreeSet::new();
        for i in 0..n {
            let mut ids = [0u32; 4];
            let k = s.world.nearest(i as u32, 1, &mut ids);
            for &o in &ids[..k] {
                let (a, b) = (&s.world.robots[i], &s.world.robots[o as usize]);
                let d = ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt();
                closest = closest.min(d);
                if (o as usize) > i && d < 0.50 {
                    now.insert((i, o as usize));
                    if !close.contains(&(i, o as usize)) {
                        events.push((t, i, o as usize));
                        let turn = (((a.theta - b.theta) / std::f64::consts::FRAC_PI_2).round() as i64).rem_euclid(4);
                        let how = |r: usize, me: &locust_sim::world::Body, other: &locust_sim::world::Body| {
                            let out = s.machines[r].output(motor);
                            let wv = |k: usize| i32::from_le_bytes(out[k..k + 4].try_into().unwrap());
                            let sp = (me.vx * me.vx + me.vy * me.vy).sqrt();
                            let (rx, ry) = (other.x - me.x, other.y - me.y);
                            let (al, lf) = (rx * me.theta.cos() + ry * me.theta.sin(), ry * me.theta.cos() - rx * me.theta.sin());
                            let place = if al.abs() >= lf.abs() { if al > 0.0 { "ahead" } else { "behind" } } else { "abeam" };
                            let mv = if sp < 0.05 { "still" } else if wv(0) < 0 && wv(4) < 0 { "reversing" } else { "forward" };
                            format!("{mv}/other-{place}")
                        };
                        let (mut x, mut y) = (how(i, a, b), how(o as usize, b, a));
                        if x > y { std::mem::swap(&mut x, &mut y) }
                        *kinds.entry(format!("{} | {x} | {y}", ["same heading", "perpendicular", "opposite", "perpendicular"][turn as usize])).or_default() += 1;
                    }
                }
            }
        }
        close = now;
    }
    println!("{} contacts (< 0.50 m) in {ticks} ticks; first at ticks {:?}", events.len(), events.iter().take(12).map(|e| e.0).collect::<Vec<_>>());
    println!("closest approach {closest:.3} m");
    for (k, c) in &kinds { println!("{c:>5}  {k}") }
    for &(te, i, j) in events.iter().skip(skip).take(show) {
        println!("\ncontact at tick {te}: robots {i} and {j}");
        let mut s = sim(&args[0]);
        let motor = s.blueprint.device("motor").unwrap();
        for t in 0..=te + 5 {
            s.step();
            if t + 90 >= te && t <= te + 1 && (t % 5 == 2 || t == te) {
                let mut line = format!("{t:>6}");
                for r in [i, j] {
                    let b = &s.world.robots[r];
                    let out = s.machines[r].output(motor);
                    let wv = |k: usize| i32::from_le_bytes(out[k..k + 4].try_into().unwrap());
                    let g = s.goal_of(r as u32);
                    line += &format!(" | {:>6.2} {:>6.2} hd {:>4.0} v {:>5.2} cmd {:>5}/{:<5} ld {:>2.0} g {:.1},{:.1}", b.x, b.y, b.theta.to_degrees(), (b.vx * b.vx + b.vy * b.vy).sqrt(), wv(0), wv(4), b.load, g.x_mm as f64 * 1e-3, g.y_mm as f64 * 1e-3);
                }
                let (a, b) = (&s.world.robots[i], &s.world.robots[j]);
                println!("{line} | d {:.2}", ((a.x - b.x).powi(2) + (a.y - b.y).powi(2)).sqrt());
            }
        }
    }
}
