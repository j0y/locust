//! Health monitor: counts faults reported by the runtime and distance driven.
#![no_std]

use fleet_msgs::{Odometry, Status};
use robot_sdk::{bus, Fault, State, SysFault};

struct Health {
    status: Status,
    last: Option<(f32, f32)>,
}
static S: State<Health> = State::new(Health {
    status: Status { faults_seen: 0, travelled_mm: 0, ticks_alive: 0 },
    last: None,
});

fn init() {}

fn tick() -> Result<(), Fault> {
    let s = S.get();
    while bus::next::<SysFault>().is_some() {
        s.status.faults_seen += 1;
    }
    if let Ok(odo) = bus::latest::<Odometry>() {
        if let Some((x, y)) = s.last {
            let (dx, dy) = ((odo.x - x) * 1000.0, (odo.y - y) * 1000.0);
            // Manhattan distance is enough for a wear estimate.
            let d = (if dx < 0.0 { -dx } else { dx }) + (if dy < 0.0 { -dy } else { dy });
            s.status.travelled_mm += d as u32;
        }
        s.last = Some((odo.x, odo.y));
    }
    s.status.ticks_alive += 1;
    bus::publish(&s.status);
    Ok(())
}

robot_sdk::program!(init: init, tick: tick);
