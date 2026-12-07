//! Planner: routes over the site grid to the current task's goal and steers
//! along the route, yielding to nearby robots.
//!
//! It drives no faster than it can stop from. How hard the robot can brake
//! comes from the drive program's accelerometer measurement, and the load
//! weight the fleet server sends with each task re-scales it the moment the
//! load changes, before there is a new measurement.
//!
//! The route search is a breadth-first flood from the goal. It is spread over
//! several ticks (a fixed number of cells per activation), so the worst case
//! per tick is bounded and fits the fuel budget whatever the map size.
//!
//! At a crossing the robot waits short of it until it can see room for
//! itself on the far side, so that a queue does not stand across the other
//! road. It sees the far side through the obstacle reports and, straight
//! ahead, the lidar.
#![no_std]

use fleet_msgs::{CmdVel, Limits, Obstacles, Odometry, Task};
use libm::{atan2f, cosf, fabsf, sinf, sqrtf};
use robot_sdk::dev::{lidar, map, SiteMap, MAP_MAX_CELLS};
use robot_sdk::{bus, sys, Fault, State};

const CELLS_PER_TICK: u32 = 500;
const CRUISE: f32 = 1.2; // m/s
const TRACK: f32 = 0.4; // m between wheels
const WAYPOINT_REACHED: f32 = 0.25; // m
const GOAL_REACHED: f32 = 0.12; // m
const CLEAR_AHEAD: f32 = 1.0; // m of free floor wanted in front
const LANE_HALF: f32 = 0.55; // m either side of the heading line: two robots touch at 0.44
const YIELD_SHORT: f32 = 0.8; // m short of a crossing robot's path to wait at, clear of its strip
const YIELD_HOLD_MS: u64 = 500; // a robot that gave way stays put this long after the traffic slows
const ASSUMED_BRAKE: f32 = 1.75; // m/s²: what another robot is taken to manage, fully loaded
const LOOKAHEAD_S: f32 = 0.8; // how far ahead crossing traffic is predicted
const CREEP: f32 = 0.3; // m/s
const BLOCK_MS: u64 = 5000;
const GIVE_WAY_SIDE: f32 = 0.2; // m to the right of the heading line: not a robot queued ahead
const WEDGED: f32 = 0.75; // m: a robot this close ahead is not queued (a queue leaves 0.9)
const CLEAR_BEHIND: i32 = 400; // mm of lidar range wanted behind before backing off
const KEEP_BEHIND: f32 = 0.62; // m to the centre of a robot behind, the same
const ROBOT_KG: f32 = 40.0; // the robot's own weight
const BRAKE_SHARE: f32 = 0.7; // of the measured limit that is counted on
const TURN_OVERSHOOT: f32 = 0.1; // m past a corner of the route the robot may stop in
const STOP_SHORT: f32 = 0.9; // m from a robot ahead to be at rest by
const REACT_S: f32 = 0.1; // one planner period
const RAMP_S: f32 = 0.3; // speed is asked for this far ahead of what the motors can add
const STOP_BEFORE: f32 = 0.35; // m short of a crossing to wait at: clear of the traffic across it
const ROOM_BEYOND: f32 = 1.2; // m of the road beyond a crossing that has to be free of slow robots
const MOVING: f32 = 0.5; // m/s: slower than this, a robot is taken to be staying where it is
const CROSSED_S: f32 = 1.2; // a robot on its way off the route is off it within this time
const MARGIN_S: f32 = 0.3; // wanted between a robot leaving a place and this one reaching it
const BEAM_OFF: f32 = 0.15; // m the forward beam may be off the lane's centre line
const COMMITTED: f32 = 0.1; // m past the waiting point from where the robot no longer stops for room
const PUSH_AFTER: u32 = 3; // waits for room beyond a crossing, one after another, before driving on without it
const SOFT_START_MS: u64 = 300; // setting off at a crossing, the robot creeps for this long
const NEAR: f32 = 2.5; // m within which a robot at rest is one to set off carefully beside
const ROBOT_RADIUS: f32 = 0.22; // m, for turning a lidar range into where a robot's centre is
const PI: f32 = core::f32::consts::PI;

/// The crossing the route enters next, when that is close.
struct Crossing {
    /// The centre of each of its cells on the route, then the last point
    /// beyond it that has to be free.
    path: [(f32, f32); 5],
    points: usize,
    /// Where to wait, and the direction (a unit vector) the route enters in.
    stop: (f32, f32),
    dir: (f32, f32),
    /// The first cell of the road beyond.
    exit: u16,
    /// The route goes straight through, and the road goes on beyond `exit`:
    /// the lidar's forward beam looks along all of it.
    straight: bool,
}

impl Crossing {
    /// Distance from (x, y) to the route through the crossing and beyond.
    fn off_path(&self, x: f32, y: f32) -> f32 {
        let (dx, dy) = (x - self.path[0].0, y - self.path[0].1);
        let mut best = sqrtf(dx * dx + dy * dy);
        for k in 0..self.points - 1 {
            let ((ax, ay), (bx, by)) = (self.path[k], self.path[k + 1]);
            let (sx, sy) = (bx - ax, by - ay);
            let t = (((x - ax) * sx + (y - ay) * sy) / (sx * sx + sy * sy)).clamp(0.0, 1.0);
            let (dx, dy) = (x - ax - t * sx, y - ay - t * sy);
            best = best.min(sqrtf(dx * dx + dy * dy));
        }
        best
    }
}

struct Planner {
    have_map: bool,
    map: SiteMap,
    /// Flow field: `toward[c] - 1` is the neighbour of `c` one step closer to
    /// the goal; 0 means not reached by the search (yet).
    toward: [u16; MAP_MAX_CELLS],
    queue: [u16; MAP_MAX_CELLS],
    /// Cache for `lane_allows`: bit d = direction d known, bit 4+d = allowed.
    lanes: [u8; MAP_MAX_CELLS],
    head: u32,
    tail: u32,
    searching: bool,
    task_id: u32,
    goal: u16,
    /// Cell being driven to, +1; 0 means none.
    waypoint: u16,
    /// Cell temporarily treated as a wall (+1) because a robot sat in it.
    avoid: u16,
    avoid_until: u64,
    waited: u32,
    patience: u32,
    /// Forward speed asked for on the previous activation.
    commanded: f32,
    stuck: u32,
    reverse_until: u64,
    /// Giving way to crossing traffic until this tick, at least.
    yield_until: u64,
    /// Push of the motors, N, worked out from the last measurement and the
    /// load at the time; 0 until there is one.
    push: f32,
    /// `Limits::samples` that `push` was worked out from.
    measured: u32,
    /// Activations spent waiting at a crossing for room beyond it, and how
    /// many of them to put up with before trying another way.
    held: u32,
    hold_patience: u32,
    /// How many times in a row that patience has run out, and the cell the
    /// robot was waiting in.
    hold_rounds: u32,
    hold_cell: u16,
    /// Tick at which the robot last set off from rest.
    set_off: u64,
    /// Index into `WHY` of what the robot was last logged as doing.
    why: u8,
}

static S: State<Planner> = State::new(Planner {
    have_map: false,
    map: SiteMap { width: 0, height: 0, cell_mm: 0, bits: [0; MAP_MAX_CELLS / 8] },
    toward: [0; MAP_MAX_CELLS],
    queue: [0; MAP_MAX_CELLS],
    lanes: [0; MAP_MAX_CELLS],
    head: 0,
    tail: 0,
    searching: false,
    task_id: 0,
    goal: 0,
    waypoint: 0,
    avoid: 0,
    avoid_until: 0,
    waited: 0,
    patience: 0,
    commanded: 0.0,
    stuck: 0,
    reverse_until: 0,
    yield_until: 0,
    push: 0.0,
    measured: 0,
    held: 0,
    hold_patience: 0,
    hold_rounds: 0,
    hold_cell: 0,
    set_off: 0,
    why: 0,
});

impl Planner {
    fn cell_at(&self, x_m: f32, y_m: f32) -> Option<u16> {
        let cell = self.map.cell_mm as f32 * 1e-3;
        let (cx, cy) = ((x_m / cell) as i32, (y_m / cell) as i32);
        if x_m < 0.0 || y_m < 0.0 || cx >= self.map.width as i32 || cy >= self.map.height as i32 {
            return None;
        }
        Some((cy as u32 * self.map.width + cx as u32) as u16)
    }

    fn centre(&self, c: u16) -> (f32, f32) {
        let cell = self.map.cell_mm as f32 * 1e-3;
        let (cx, cy) = (c as u32 % self.map.width, c as u32 / self.map.width);
        ((cx as f32 + 0.5) * cell, (cy as f32 + 0.5) * cell)
    }

    /// Keep-right traffic rule, read off the map: travelling along (tx, ty)
    /// through (x, y) is allowed if that lane has a wall on its right. Inside
    /// a crossing both sides are open, so look along the lane for the nearest
    /// cell that settles it. The map never changes, so answers are cached.
    fn lane_allows(&mut self, x: i32, y: i32, tx: i32, ty: i32) -> bool {
        let cell = (y * self.map.width as i32 + x) as usize;
        let dir = if tx > 0 { 0 } else if tx < 0 { 1 } else if ty > 0 { 2 } else { 3 };
        let (known, allowed) = (1u8 << dir, 16u8 << dir);
        if self.lanes[cell] & known == 0 {
            self.lanes[cell] |= known;
            if self.scan_lane(x, y, tx, ty) {
                self.lanes[cell] |= allowed;
            }
        }
        self.lanes[cell] & allowed != 0
    }

    fn scan_lane(&self, x: i32, y: i32, tx: i32, ty: i32) -> bool {
        for sign in [1, -1] {
            for k in 0..4 {
                let (cx, cy) = (x + sign * k * tx, y + sign * k * ty);
                if self.map.blocked(cx, cy) {
                    break;
                }
                if self.map.blocked(cx + ty, cy - tx) {
                    return true; // wall on the right
                }
                if self.map.blocked(cx - ty, cy + tx) {
                    return false; // wall on the left only: the oncoming lane
                }
            }
        }
        false
    }

    /// Whether a cell is part of a crossing: there is more than one way into
    /// it or more than one way out of it.
    fn in_crossing(&mut self, c: u16) -> bool {
        let w = self.map.width as i32;
        let (x, y) = (c as i32 % w, c as i32 / w);
        let (mut ins, mut outs) = (0, 0);
        for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            if !self.map.blocked(x + dx, y + dy) && self.lane_allows(x, y, dx, dy) {
                outs += 1;
            }
            if !self.map.blocked(x - dx, y - dy) && self.lane_allows(x - dx, y - dy, dx, dy) {
                ins += 1;
            }
        }
        ins > 1 || outs > 1
    }

    /// The crossing the route from `here` enters within two cells, unless
    /// the route ends inside it.
    fn crossing_ahead(&mut self, here: u16) -> Option<Crossing> {
        if self.in_crossing(here) {
            return None;
        }
        let onward = |p: &Planner, c: u16| {
            let next = p.toward[c as usize];
            (next != 0 && next - 1 != c).then(|| next - 1)
        };
        let mut before = here;
        let mut entry = onward(self, before)?;
        if !self.in_crossing(entry) {
            before = entry;
            entry = onward(self, before)?;
            if !self.in_crossing(entry) {
                return None;
            }
        }
        let cell = self.map.cell_mm as f32 * 1e-3;
        let ((bx, by), (ex, ey)) = (self.centre(before), self.centre(entry));
        let dir = ((ex - bx) / cell, (ey - by) / cell);
        let mut path = [(ex, ey); 5];
        let mut points = 1;
        let mut last = entry;
        let exit = loop {
            let next = onward(self, last)?;
            if !self.in_crossing(next) {
                break next;
            }
            if points == 4 {
                return None;
            }
            path[points] = self.centre(next);
            points += 1;
            last = next;
        };
        let ((lx, ly), (ox, oy)) = (self.centre(last), self.centre(exit));
        let out = ((ox - lx) / cell, (oy - ly) / cell);
        let reach = 0.5 * cell + ROOM_BEYOND - LANE_HALF;
        path[points] = (lx + out.0 * reach, ly + out.1 * reach);
        let w = self.map.width as i32;
        let beyond = (exit as i32 % w + out.0 as i32, exit as i32 / w + out.1 as i32);
        Some(Crossing {
            path,
            points: points + 1,
            stop: (ex - dir.0 * (0.5 * cell + STOP_BEFORE), ey - dir.1 * (0.5 * cell + STOP_BEFORE)),
            dir,
            exit,
            straight: points == 2 && out == dir && !self.map.blocked(beyond.0, beyond.1),
        })
    }

    /// Distance along the route from (x, y) to the next place the robot has
    /// to be slow at: a corner, or the goal. `None` if that is far off.
    fn room_to_corner(&self, x: f32, y: f32) -> Option<f32> {
        let w = self.map.width as i32;
        let mut c = (self.waypoint - 1) as i32;
        let (cx, cy) = self.centre(c as u16);
        let (rx, ry) = (cx - x, cy - y);
        let mut room = sqrtf(rx * rx + ry * ry);
        // The robot runs along one axis of the grid towards the waypoint.
        let sign = |v: f32| if v < 0.0 { -1 } else { 1 };
        let mut heading = if fabsf(rx) >= fabsf(ry) { sign(rx) } else { w * sign(ry) };
        if room < 0.05 {
            heading = 0; // on the waypoint: whichever way the route leaves is straight on
        }
        for _ in 0..6 {
            let next = self.toward[c as usize] as i32 - 1;
            if next < 0 {
                return None; // the route is being searched again
            }
            if next == c || (heading != 0 && next - c != heading) {
                return Some(room);
            }
            heading = next - c;
            room += self.map.cell_mm as f32 * 1e-3;
            c = next;
        }
        None
    }

    fn start_search(&mut self, goal: u16) {
        let n = (self.map.width * self.map.height) as usize;
        self.toward[..n].fill(0);
        self.goal = goal;
        self.queue[0] = goal;
        self.toward[goal as usize] = goal + 1;
        self.head = 0;
        self.tail = 1;
        self.searching = true;
        self.waypoint = 0;
    }

    /// Expand a bounded number of cells; stop early once `from` is reached.
    fn search_step(&mut self, from: u16) {
        let (w, h) = (self.map.width as i32, self.map.height as i32);
        let mut budget = CELLS_PER_TICK;
        while budget > 0 && self.head < self.tail && self.toward[from as usize] == 0 {
            let c = self.queue[self.head as usize];
            self.head += 1;
            budget -= 1;
            let (cx, cy) = (c as i32 % w, c as i32 / w);
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let (nx, ny) = (cx + dx, cy + dy);
                if nx < 0 || ny < 0 || nx >= w || ny >= h || self.map.blocked(nx, ny) {
                    continue;
                }
                let n = (ny * w + nx) as u16;
                if self.toward[n as usize] != 0 || n + 1 == self.avoid {
                    continue;
                }
                // The robot would travel from n to c, i.e. along (-dx, -dy).
                if !self.lane_allows(nx, ny, -dx, -dy) {
                    continue;
                }
                self.toward[n as usize] = c + 1;
                self.queue[self.tail as usize] = n;
                self.tail += 1;
            }
        }
        if self.toward[from as usize] != 0 {
            self.searching = false;
        } else if self.head == self.tail {
            // No route. If that is because of the avoided cell, forget it and
            // let the next tick search again.
            self.searching = false;
            self.avoid = 0;
        }
    }
}

fn wrap_angle(mut a: f32) -> f32 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

/// The speed the robot can be doing with `room` metres left to stop in, if
/// it can slow down by `brake` m/s². Without a measurement anything goes.
fn speed_to_stop_in(room: f32, brake: Option<f32>) -> f32 {
    match brake {
        Some(a) => sqrtf(2.0 * a * room.max(0.0)),
        None => f32::INFINITY,
    }
}

fn drive(v: f32, w: f32) {
    let left = (v - w * TRACK * 0.5) * 1000.0;
    let right = (v + w * TRACK * 0.5) * 1000.0;
    bus::publish(&CmdVel { left: left as i32, right: right as i32 });
}

/// What the planner is doing, for the log: a line is written when it changes.
const WHY: [&str; 13] = [
    "starting",
    "no pose or no task",
    "searching for a route",
    "at the goal",
    "driving",
    "turning on the spot",
    "stopped for a robot ahead",
    "giving way",
    "holding after giving way",
    "stopped by the lidar",
    "backing off",
    "waiting for room behind to back off",
    "waiting for room beyond the crossing",
];
const NO_INPUT: u8 = 1;
const SEARCHING: u8 = 2;
const AT_GOAL: u8 = 3;
const DRIVING: u8 = 4;
const TURNING: u8 = 5;
const ROBOT_AHEAD: u8 = 6;
const GIVING_WAY: u8 = 7;
const HOLDING: u8 = 8;
const LIDAR_STOP: u8 = 9;
const BACKING: u8 = 10;
const NO_ROOM_BEHIND: u8 = 11;
const NO_ROOM_BEYOND: u8 = 12;

impl Planner {
    fn note(&mut self, why: u8) {
        if why != self.why {
            self.why = why;
            sys::log(WHY[why as usize]);
        }
    }
}

fn init() {
    S.get().patience = 20;
    S.get().hold_patience = 100;
}

fn tick() -> Result<(), Fault> {
    let p = S.get();
    if !p.have_map {
        map::read_into(&mut p.map)?;
        p.have_map = true;
    }
    let now = sys::tick();
    let tick_ms = sys::tick_ms() as u64;

    let (Ok(odo), Ok(task)) = (bus::fresh::<Odometry>(500 / tick_ms), bus::latest::<Task>()) else {
        p.note(NO_INPUT);
        drive(0.0, 0.0);
        return Ok(());
    };
    let Some(here) = p.cell_at(odo.x, odo.y) else {
        p.note(NO_INPUT);
        drive(0.0, 0.0);
        return Ok(());
    };
    let (goal_x, goal_y) = (task.x_mm as f32 * 1e-3, task.y_mm as f32 * 1e-3);
    let Some(goal) = p.cell_at(goal_x, goal_y) else {
        p.note(NO_INPUT);
        drive(0.0, 0.0);
        return Ok(());
    };

    // What the motors can do does not change with the load, so their push is
    // what is kept. A new measurement replaces it; a new load from the server
    // changes what it is worth at once.
    let mass = ROBOT_KG + task.load_kg as f32;
    if let Ok(limits) = bus::latest::<Limits>() {
        if limits.samples != p.measured {
            p.measured = limits.samples;
            p.push = limits.accel * mass;
        }
    }
    let brake = (p.push > 0.0).then(|| BRAKE_SHARE * p.push / mass);

    if task.id != p.task_id {
        p.task_id = task.id;
        p.avoid = 0;
        p.start_search(goal);
    }
    if p.avoid != 0 && now >= p.avoid_until {
        p.avoid = 0;
    }
    if !p.searching && p.toward[here as usize] == 0 {
        p.start_search(goal);
    }
    if p.searching {
        p.search_step(here);
        if p.searching || p.toward[here as usize] == 0 {
            p.note(SEARCHING);
            drive(0.0, 0.0);
            return Ok(());
        }
    }

    let goal_dist = sqrtf((goal_x - odo.x) * (goal_x - odo.x) + (goal_y - odo.y) * (goal_y - odo.y));
    if goal_dist < GOAL_REACHED {
        p.note(AT_GOAL);
        drive(0.0, 0.0);
        return Ok(());
    }

    // Pick the point to steer at: cell centres along the flow field, then the
    // goal itself once inside the goal cell. A route is joined at the cell
    // after the one the robot is in, never at the centre of its own cell:
    // that can lie behind it, and turning round for it in a queue leaves the
    // robot nose to nose with the one that was following.
    if p.waypoint == 0 || p.toward[(p.waypoint - 1) as usize] == 0 {
        p.waypoint = p.toward[here as usize];
    }
    let (mut tx, mut ty) = p.centre(p.waypoint - 1);
    let mut dist = sqrtf((tx - odo.x) * (tx - odo.x) + (ty - odo.y) * (ty - odo.y));
    if dist > 2.0 * p.map.cell_mm as f32 * 1e-3 {
        // Pushed well off the route: join it again from the cell we are in.
        p.waypoint = p.toward[here as usize];
    } else if dist < WAYPOINT_REACHED && p.waypoint - 1 != goal {
        p.waypoint = p.toward[(p.waypoint - 1) as usize];
    }
    let final_leg = p.waypoint - 1 == goal;
    if final_leg {
        (tx, ty) = (goal_x, goal_y);
    } else {
        (tx, ty) = p.centre(p.waypoint - 1);
    }
    dist = sqrtf((tx - odo.x) * (tx - odo.x) + (ty - odo.y) * (ty - odo.y));

    let err = wrap_angle(atan2f(ty - odo.y, tx - odo.x) - odo.theta);
    let w = (3.0 * err).clamp(-2.5, 2.5);
    let mut why = if fabsf(err) > 0.5 { TURNING } else { DRIVING };
    let mut v = if fabsf(err) > 0.5 {
        0.0
    } else if final_leg {
        // The robot covers some of the way before this takes effect.
        CRUISE.min(0.15 + 2.0 * dist).min(speed_to_stop_in(dist - REACT_S * odo.v, brake).max(0.15))
    } else {
        match p.room_to_corner(odo.x, odo.y) {
            Some(room) => CRUISE.min(speed_to_stop_in(room + TURN_OVERSHOOT - REACT_S * odo.v, brake).max(0.15)),
            None => CRUISE,
        }
    };

    // Stop for anything in the strip of floor directly ahead, and for
    // traffic from the right that is about to drive into it. Traffic from
    // the left gives way to us by the same rule. If a robot ahead stays put,
    // try a route around its cell.
    let (hx, hy) = (cosf(odo.theta), sinf(odo.theta));
    let mut blocker: Option<(u16, f32, bool)> = None;
    let mut room_behind = true;
    // A crossing coming up: is there room beyond it? Not while a robot is on
    // the route through it or just beyond, unless it is driving off fast
    // enough to be gone before this robot can get there. One that is merely
    // driving on does not count as gone: it may be about to stop for a queue
    // that cannot be seen from here, and this robot would stop behind it, in
    // the crossing.
    let mut crossing = if final_leg { None } else { p.crossing_ahead(here) };
    // Waiting has not helped and neither has looking for another way: the
    // robots in the road beyond may be waiting for this one to move, each
    // queue held up by the other. Then the crossing itself is all that has
    // to be clear. The robot drives on and queues behind them, and the robot
    // behind it moves up, which makes room in this road.
    if p.hold_cell != here {
        p.hold_cell = here;
        p.hold_rounds = 0;
    }
    if p.hold_rounds >= PUSH_AFTER {
        if let Some(c) = &mut crossing {
            c.points -= 1;
            c.straight = false;
        }
    }
    let mut no_room = false;
    // A robot at rest close by, other than one queued behind: it may set off
    // at the same moment as this one.
    let mut company = false;
    if let Ok(obs) = bus::fresh::<Obstacles>(500 / tick_ms) {
        for o in &obs.items[..(obs.count as usize).min(obs.items.len())] {
            let (rx, ry) = (o.x_mm as f32 * 1e-3 - odo.x, o.y_mm as f32 * 1e-3 - odo.y);
            let (along, left) = (rx * hx + ry * hy, ry * hx - rx * hy);
            let (vx, vy) = (o.vx_mm_s as f32 * 1e-3, o.vy_mm_s as f32 * 1e-3);
            if let Some(c) = &crossing {
                let (ox, oy) = (odo.x + rx, odo.y + ry);
                if vx * vx + vy * vy < MOVING * MOVING {
                    no_room |= c.off_path(ox, oy) < LANE_HALF;
                } else if c.off_path(ox + vx * CROSSED_S, oy + vy * CROSSED_S) < LANE_HALF {
                    // Driving along the route or onto it, and not about to
                    // be clear of it.
                    no_room = true;
                } else {
                    // On its way off the route, across it or ahead along it:
                    // in the way only where this robot could be before it
                    // is gone.
                    let mut t = 0.0;
                    while t < CROSSED_S {
                        let (qx, qy) = (ox + vx * t, oy + vy * t);
                        let reach = sqrtf((qx - odo.x) * (qx - odo.x) + (qy - odo.y) * (qy - odo.y)) - LANE_HALF;
                        no_room |= c.off_path(qx, qy) < LANE_HALF && reach <= CRUISE * (t + MARGIN_S);
                        t += 0.2;
                    }
                }
            }
            if along > 0.0 && along < CLEAR_AHEAD && fabsf(left) < LANE_HALF {
                // Nearest first, so the first one found is the one in the way.
                if blocker.is_none() {
                    let wedged = rx * rx + ry * ry < WEDGED * WEDGED;
                    blocker = p.cell_at(odo.x + rx, odo.y + ry).map(|cell| (cell, left, wedged));
                }
                v = 0.0;
                why = ROBOT_AHEAD;
                continue;
            }
            if along > 0.0 && fabsf(left) < LANE_HALF {
                v = v.min(speed_to_stop_in(along - STOP_SHORT - REACT_S * odo.v, brake));
            }
            if along < 0.0 && along > -KEEP_BEHIND && fabsf(left) < LANE_HALF {
                room_behind = false;
            }
            // Moving traffic that is about to be in the strip ahead.
            let speed = sqrtf(vx * vx + vy * vy);
            if speed <= 0.2 {
                company |= rx * rx + ry * ry < NEAR * NEAR && !(along < 0.0 && fabsf(left) < LANE_HALF);
                continue;
            }
            // A slow robot may have just set off, and will not stay slow.
            let reach = speed.max(CRUISE) * LOOKAHEAD_S / speed;
            let (px, py) = (rx + vx * reach, ry + vy * reach);
            let (along2, left2) = (px * hx + py * hy, py * hx - px * hy);
            if !(along2 > 0.0 && along2 < CLEAR_AHEAD + 0.6 && fabsf(left2) < LANE_HALF) {
                continue;
            }
            // Traffic from the right has the right of way. So has traffic
            // from the left that is too close to this robot's path to stop
            // short of it, whatever the rule says.
            let its_stop = speed * 2.0 * REACT_S + speed * speed / (2.0 * ASSUMED_BRAKE);
            if !(left < -0.3 || (left > 0.3 && left - LANE_HALF < its_stop)) {
                continue;
            }
            // How far this robot is from the other's line of travel, and how
            // fast driving on closes that. Wait short of the line, clear of
            // the other's strip, rather than wherever the brakes happen to
            // stop the robot: stopped with its nose in the crossing, it
            // blocks the robot it gave way to. If it is too late to stop
            // outside that strip, drive on and clear the crossing; the other
            // robot then has this one ahead of it.
            let (ux, uy) = (vx / speed, vy / speed);
            let off_line = fabsf(rx * uy - ry * ux);
            let closing = fabsf(hx * uy - hy * ux);
            if closing < 0.3 {
                continue; // going the same way, or head on: the strip rule's business
            }
            let stop_in = match brake {
                Some(a) => odo.v.max(0.0) * REACT_S + odo.v * odo.v / (2.0 * a),
                None => 0.0,
            };
            let room = (off_line - YIELD_SHORT) / closing;
            if stop_in <= room {
                v = match brake {
                    Some(_) if room > 0.05 => v.min(speed_to_stop_in(room - REACT_S * odo.v, brake)),
                    _ => 0.0,
                };
                why = GIVING_WAY;
                p.yield_until = now + YIELD_HOLD_MS / tick_ms;
            } else if stop_in <= (off_line - LANE_HALF) / closing || now < p.yield_until {
                // The second case: already braking for it. Half way through
                // is not the moment to change its mind and speed up again.
                v = 0.0;
                why = GIVING_WAY;
                p.yield_until = now + YIELD_HOLD_MS / tick_ms;
            }
        }
    }
    // Traffic that slows for a moment is still traffic: do not set off into
    // its path the instant it drops below walking pace.
    if now < p.yield_until && v > 0.0 && p.commanded == 0.0 {
        v = 0.0;
        why = HOLDING;
    }
    match blocker {
        Some((cell, left, wedged)) if fabsf(err) <= 0.5 => {
            p.waited += 1;
            if p.waited > p.patience {
                p.waited = 0;
                p.patience = 30 + (sys::rand() % 40) as u32;
                if wedged {
                    // Two robots that met at a crossing and stopped touching,
                    // each in the other's strip: neither can drive on, and a
                    // route around does not help. Whoever runs out of
                    // patience first backs out, whichever side the other is on.
                    p.reverse_until = now + (500 + sys::rand() % 1000) / tick_ms;
                } else if cell != here && cell != goal {
                    // Only a crossing has another way out. In a lane the
                    // robot ahead is the queue, and searching would only
                    // keep this robot standing when the queue moves on.
                    if p.in_crossing(here) {
                        p.avoid = cell + 1;
                        p.avoid_until = now + BLOCK_MS / tick_ms;
                        p.start_search(goal);
                    }
                } else if left < -GIVE_WAY_SIDE {
                    // No way round a robot in our own cell. Two robots that
                    // met at a crossing can each be standing in the other's
                    // strip; the one with the other on its right backs out.
                    p.reverse_until = now + (500 + sys::rand() % 1000) / tick_ms;
                }
            }
        }
        _ => p.waited = 0,
    }

    // Last line of defence: never push into something the lidar sees.
    let scan = lidar::read()?;
    let n = scan.range_mm.len();
    let front = scan.range_mm[0].min(scan.range_mm[1]).min(scan.range_mm[n - 1]);
    if front < 300 {
        v = 0.0;
        why = LIDAR_STOP;
    }

    // Wait short of a crossing while there is no room beyond it.
    let mut holding = false;
    if let Some(c) = &crossing {
        let to_stop = (c.stop.0 - odo.x) * c.dir.0 + (c.stop.1 - odo.y) * c.dir.1;
        // The forward beam runs down the lane, if the robot is lined up
        // with it: whatever it hits short of the far end of the room wanted
        // is in the way, moving or not: the beam cannot tell, and it sees
        // further than the obstacle reports do.
        let (fx, fy) = c.path[c.points - 1];
        let far = (fx - odo.x) * c.dir.0 + (fy - odo.y) * c.dir.1 + LANE_HALF;
        let aside = (c.path[0].0 - odo.x) * c.dir.1 - (c.path[0].1 - odo.y) * c.dir.0;
        let askew = hx * c.dir.1 - hy * c.dir.0;
        if c.straight && hx * c.dir.0 + hy * c.dir.1 > 0.0 && fabsf(aside) < BEAM_OFF && fabsf(askew) * far < BEAM_OFF {
            let hit = scan.range_mm[0] as f32 * 1e-3 + ROBOT_RADIUS;
            if hit < far - 0.1 {
                no_room = true;
            }
        }
        // Past the waiting point the robot has set off and keeps going:
        // stopping there would leave its nose in the other road.
        if no_room && to_stop >= -COMMITTED {
            if to_stop > 0.05 {
                v = v.min(speed_to_stop_in(to_stop - REACT_S * odo.v, brake).max(0.15));
            } else {
                v = 0.0;
                why = NO_ROOM_BEYOND;
                holding = true;
            }
        }
    }
    if holding {
        p.held += 1;
        if p.held > p.hold_patience {
            // The road beyond stays full. Try a route that leaves the
            // crossing another way.
            p.held = 0;
            p.hold_rounds += 1;
            p.hold_patience = 80 + (sys::rand() % 80) as u32;
            if let Some(c) = &crossing {
                if c.exit != goal {
                    p.avoid = c.exit + 1;
                    p.avoid_until = now + BLOCK_MS / tick_ms;
                    p.start_search(goal);
                }
            }
        }
    } else {
        p.held = 0;
    }

    // Giving way, or wedged against something the sensors do not show: back
    // off a little, as long as there is room behind.
    if now < p.reverse_until {
        let rear = scan.range_mm[n / 2].min(scan.range_mm[n / 2 - 1]).min(scan.range_mm[n / 2 + 1]);
        let room = rear >= CLEAR_BEHIND && room_behind;
        p.note(if room { BACKING } else { NO_ROOM_BEHIND });
        drive(if room { -CREEP } else { 0.0 }, 0.0);
        return Ok(());
    }
    if p.commanded > 0.2 && fabsf(odo.v) < 0.02 {
        p.stuck += 1;
        if p.stuck > 10 {
            p.stuck = 0;
            p.reverse_until = now + (500 + sys::rand() % 1000) / tick_ms;
        }
    } else {
        p.stuck = 0;
    }
    // Two robots that set off at the same moment are both at full speed
    // before either sees the other move. Where their paths can cross, start
    // slowly enough to stop again when that shows.
    if v > 0.0 && p.commanded == 0.0 {
        p.set_off = now;
    }
    if company && now < p.set_off + SOFT_START_MS / tick_ms && (crossing.is_some() || p.in_crossing(here)) {
        v = v.min(CREEP);
    }
    // Asking for more speed than the motors can add takes their push away
    // from steering, and a heavy robot then swings past its heading.
    if let Some(a) = brake {
        v = v.min(odo.v.max(0.0) + a * RAMP_S);
    }
    p.commanded = v;
    p.note(why);

    drive(v, w);
    Ok(())
}

robot_sdk::program!(init: init, tick: tick);
