//! Task logic: receives assignments from the fleet server over the radio,
//! publishes the current goal, and reports completion.
#![no_std]

use fleet_msgs::{Odometry, Task, TaskAssign, TaskReport};
use robot_sdk::dev::radio;
use robot_sdk::{bus, sys, Fault, State};

const ARRIVE_MM: i64 = 200;

struct Tasks {
    task: Task,
    done: bool,
    last_report: u64,
}
static S: State<Tasks> =
    State::new(Tasks { task: Task { id: 0, x_mm: 0, y_mm: 0, load_kg: 0 }, done: false, last_report: 0 });

fn init() {}

fn tick() -> Result<(), Fault> {
    let s = S.get();
    let now = sys::tick();

    while let Some(a) = radio::recv::<TaskAssign>() {
        if a.id > s.task.id {
            s.task = Task { id: a.id, x_mm: a.x_mm, y_mm: a.y_mm, load_kg: a.load_kg };
            s.done = false;
            sys::log("new task assigned");
        }
    }
    if s.task.id != 0 {
        bus::publish(&s.task);
    }

    let mut report_now = false;
    if s.task.id != 0 && !s.done {
        if let Ok(odo) = bus::fresh::<Odometry>(50) {
            // i64: millimetres squared overflow an i32 beyond about 46 m.
            let dx = ((odo.x * 1000.0) as i32 - s.task.x_mm) as i64;
            let dy = ((odo.y * 1000.0) as i32 - s.task.y_mm) as i64;
            if dx * dx + dy * dy <= ARRIVE_MM * ARRIVE_MM {
                s.done = true;
                report_now = true;
                sys::log("arrived at goal");
            }
        }
    }

    // Heartbeat once a second: the server re-sends anything we missed.
    let heartbeat = 1000 / sys::tick_ms() as u64;
    if report_now || now - s.last_report >= heartbeat {
        radio::send(&TaskReport { id: s.task.id, done: s.done as u32 });
        s.last_report = now;
    }
    Ok(())
}

robot_sdk::program!(init: init, tick: tick);
