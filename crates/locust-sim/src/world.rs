//! 2D warehouse: grid floor plan, differential-drive robots, collisions,
//! ray-cast lidar. Robots have inertia and limited grip, and carry loads
//! that add to their weight.
//!
//! Only `+ - * /`, `sqrt` and the pure-Rust `libm` are used on floats, so the
//! world evolves identically on every host.

use locust_core::hash::Hasher;
use robot_sdk::dev::{LIDAR_BEAMS, LIDAR_MAX_MM};

pub const CELL: f64 = 1.0; // m
pub const RADIUS: f64 = 0.22; // m
pub const TRACK: f64 = 0.4; // m between wheels
pub const MAX_WHEEL: f64 = 2.0; // m/s
pub const GRAVITY: f64 = 9.81; // m/s²
pub const HANDOVER_REACH: f64 = 0.3; // m from the pick-up or drop-off point
const TAU: f64 = core::f64::consts::TAU;
/// Angular acceleration the tyres can give per unit of grip (rad/s² per
/// m/s²): each wheel carries half the weight at half a track from the centre,
/// turning a uniform disc.
const SPIN_PER_GRIP: f64 = TRACK / (RADIUS * RADIUS);
/// How much easier it is to turn the robot than to push it along: the mass
/// a pair of opposed wheel forces has to move, as a share of the total, for
/// a uniform disc. A load is taken to be spread over the robot the same way.
const TURN_INERTIA: f64 = RADIUS * RADIUS / (TRACK * TRACK);

/// Inertia and grip. A motor command is a wheel speed the motors work
/// towards, and the floor can only push the robot as hard as the tyres grip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Physics {
    /// Robot without a load, kg.
    pub mass: f64,
    /// Push of both motors together, N; each wheel has half of it. With a
    /// load on board the same push has more to move.
    pub motor_force: f64,
    /// Tyre-to-floor friction coefficient. The floor can accelerate the robot
    /// by at most `friction * GRAVITY`, in any direction.
    pub friction: f64,
}

impl Default for Physics {
    /// The reference robot on a dry warehouse floor. Its motors manage
    /// 7.5 m/s² empty and 2.5 m/s² with 80 kg on board.
    fn default() -> Self {
        Physics { mass: 40.0, motor_force: 300.0, friction: 0.8 }
    }
}

#[derive(Clone, Debug)]
pub struct Body {
    pub x: f64,
    pub y: f64,
    pub theta: f64,
    /// Cumulative wheel travel in 0.1 mm encoder steps.
    pub enc_left: f64,
    pub enc_right: f64,
    /// Ticks in which a move was refused by a wall or another robot.
    pub bumps: u32,
    pub travelled: f64,
    /// Velocity over the last tick, m/s.
    pub vx: f64,
    pub vy: f64,
    /// How the velocity changed over the last tick, m/s². This is what the
    /// accelerometer reads; stopping dead against a wall is a large spike.
    pub ax: f64,
    pub ay: f64,
    /// Rim speed of each wheel, m/s. Differs from the floor speed under it
    /// while the wheel slips.
    pub wheel_left: f64,
    pub wheel_right: f64,
    /// Turn rate, rad/s.
    pub omega: f64,
    /// Distance the tyres have slipped over the floor, m.
    pub slipped: f64,
    /// Weight being carried, kg.
    pub load: f64,
    /// A pick-up or drop-off the robot has yet to reach.
    pub handover: Option<Handover>,
}

/// A place where a load changes hands. It happens when the robot itself
/// gets there, whatever the robot or the fleet server believe.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Handover {
    pub x: f64,
    pub y: f64,
    /// What the robot carries afterwards, kg: a new load at a pick-up, 0 at
    /// a drop-off.
    pub load: f64,
}

pub struct World {
    pub width: usize,
    pub height: usize,
    pub walls: Vec<bool>,
    pub robots: Vec<Body>,
    pub physics: Physics,
    /// Loads set down at their drop-off, and their total weight in kg.
    pub delivered: u64,
    pub delivered_kg: u64,
    /// Pick-ups and drop-offs a robot was sent on from without reaching.
    pub missed_handovers: u64,
    /// Robot ids per cell, kept in step with `robots`.
    buckets: Vec<Vec<u32>>,
}

impl World {
    /// Shelf blocks 8 cells long and 2 deep, with 2-cell aisles all round.
    pub fn warehouse(width: usize, height: usize) -> Self {
        let mut walls = vec![false; width * height];
        for y in 2..height.saturating_sub(2) {
            for x in 2..width.saturating_sub(2) {
                walls[y * width + x] = (y - 2) % 4 < 2 && (x - 2) % 10 < 8;
            }
        }
        World { width, height, walls, robots: Vec::new(), physics: Physics::default(), delivered: 0, delivered_kg: 0, missed_handovers: 0, buckets: vec![Vec::new(); width * height] }
    }

    pub fn is_wall(&self, cx: i64, cy: i64) -> bool {
        cx < 0 || cy < 0 || cx >= self.width as i64 || cy >= self.height as i64 || self.walls[cy as usize * self.width + cx as usize]
    }

    pub fn free_cells(&self) -> Vec<u32> {
        (0..self.walls.len() as u32).filter(|&c| !self.walls[c as usize]).collect()
    }

    /// Whether a free cell is part of a crossing: the floor runs on through
    /// it both ways, further than the 2 cells an aisle is wide. That takes in
    /// the corners and the T-junctions at the edge of the floor.
    pub fn in_crossing(&self, cell: u32) -> bool {
        let (cx, cy) = ((cell as usize % self.width) as i64, (cell as usize / self.width) as i64);
        let run = |dx: i64, dy: i64| (1..=2).take_while(|k| !self.is_wall(cx + k * dx, cy + k * dy)).count();
        run(1, 0) + run(-1, 0) >= 2 && run(0, 1) + run(0, -1) >= 2
    }

    /// Cells a task can send a robot to: free floor outside the crossings,
    /// where a robot standing at a hand-over is not in the way of two roads.
    pub fn task_cells(&self) -> Vec<u32> {
        self.free_cells().into_iter().filter(|&c| !self.in_crossing(c)).collect()
    }

    pub fn cell_centre(&self, cell: u32) -> (f64, f64) {
        let (cx, cy) = (cell as usize % self.width, cell as usize / self.width);
        ((cx as f64 + 0.5) * CELL, (cy as f64 + 0.5) * CELL)
    }

    fn bucket_of(&self, x: f64, y: f64) -> usize {
        let cx = ((x / CELL) as usize).min(self.width - 1);
        let cy = ((y / CELL) as usize).min(self.height - 1);
        cy * self.width + cx
    }

    pub fn add_robot(&mut self, x: f64, y: f64, theta: f64) {
        let id = self.robots.len() as u32;
        let b = self.bucket_of(x, y);
        self.buckets[b].push(id);
        self.robots.push(Body { x, y, theta, enc_left: 0.0, enc_right: 0.0, bumps: 0, travelled: 0.0, vx: 0.0, vy: 0.0, ax: 0.0, ay: 0.0, wheel_left: 0.0, wheel_right: 0.0, omega: 0.0, slipped: 0.0, load: 0.0, handover: None });
    }

    fn hits_wall(&self, x: f64, y: f64) -> bool {
        let (x0, x1) = (libm::floor((x - RADIUS) / CELL) as i64, libm::floor((x + RADIUS) / CELL) as i64);
        let (y0, y1) = (libm::floor((y - RADIUS) / CELL) as i64, libm::floor((y + RADIUS) / CELL) as i64);
        for cy in y0..=y1 {
            for cx in x0..=x1 {
                if !self.is_wall(cx, cy) {
                    continue;
                }
                // Closest point of the cell to the robot centre.
                let px = x.clamp(cx as f64 * CELL, (cx + 1) as f64 * CELL);
                let py = y.clamp(cy as f64 * CELL, (cy + 1) as f64 * CELL);
                if (px - x) * (px - x) + (py - y) * (py - y) < RADIUS * RADIUS {
                    return true;
                }
            }
        }
        false
    }

    /// Calls `f` for every robot in the cells within `reach` cells of (x, y).
    fn for_nearby(&self, x: f64, y: f64, reach: i64, mut f: impl FnMut(u32, &Body)) {
        let (cx, cy) = ((x / CELL) as i64, (y / CELL) as i64);
        for ny in (cy - reach).max(0)..=(cy + reach).min(self.height as i64 - 1) {
            for nx in (cx - reach).max(0)..=(cx + reach).min(self.width as i64 - 1) {
                for &id in &self.buckets[ny as usize * self.width + nx as usize] {
                    f(id, &self.robots[id as usize]);
                }
            }
        }
    }

    fn hits_robot(&self, me: u32, x: f64, y: f64) -> bool {
        let mut hit = false;
        self.for_nearby(x, y, 1, |id, b| {
            if id != me && (b.x - x) * (b.x - x) + (b.y - y) * (b.y - y) < 4.0 * RADIUS * RADIUS {
                hit = true;
            }
        });
        hit
    }

    /// Tell the floor what to do when robot `id` reaches a pick-up or
    /// drop-off point. This replaces what it was told before.
    pub fn expect_handover(&mut self, id: u32, h: Handover) {
        if self.robots[id as usize].handover.replace(h).is_some() {
            self.missed_handovers += 1;
        }
    }

    /// Load or unload robot `id` if it is at its pick-up or drop-off point.
    /// It takes no time and the robot need not stop.
    pub fn hand_over(&mut self, id: u32) {
        let b = &mut self.robots[id as usize];
        let Some(h) = b.handover else { return };
        if (b.x - h.x) * (b.x - h.x) + (b.y - h.y) * (b.y - h.y) > HANDOVER_REACH * HANDOVER_REACH {
            return;
        }
        if h.load == 0.0 && b.load > 0.0 {
            self.delivered += 1;
            self.delivered_kg += b.load as u64;
        }
        b.load = h.load;
        b.handover = None;
    }

    /// Advance one robot by `dt` seconds with the given commanded wheel
    /// speeds (m/s). Robots are moved one at a time in id order, so the
    /// outcome of a conflict never depends on scheduling.
    ///
    /// The motors bring the wheels towards the commanded speeds, and the
    /// tyres bring the robot towards what the wheels are doing, each as fast
    /// as it can. Whatever the tyres cannot deliver is slip: the robot
    /// slides, and the encoders count wheel turns that the floor never saw.
    pub fn drive(&mut self, id: u32, left: f64, right: f64, dt: f64) {
        let left = left.clamp(-MAX_WHEEL, MAX_WHEEL);
        let right = right.clamp(-MAX_WHEEL, MAX_WHEEL);
        let p = self.physics;
        let b = &self.robots[id as usize];
        // Force each motor would need to reach its commanded speed within
        // this tick: together they push the robot along, against each other
        // they turn it. If one motor cannot manage, both fall short by the
        // same share. Grip does not depend on the load (a heavier robot is
        // harder to push, and presses on the floor harder by the same
        // factor), so weight shows up here only.
        let mass = p.mass + b.load;
        let (dl, dr) = (left - b.wheel_left, right - b.wheel_right);
        let push = mass * (dl + dr) * 0.5 / dt;
        let twist = mass * TURN_INERTIA * (dr - dl) / dt;
        let need = ((push - twist) * 0.5).abs().max(((push + twist) * 0.5).abs());
        let have = p.motor_force * 0.5;
        let (mut wl, mut wr) = if need <= have { (left, right) } else { (b.wheel_left + dl * (have / need), b.wheel_right + dr * (have / need)) };

        // Rolling without slip would mean this velocity and turn rate.
        let (v, w) = ((wl + wr) * 0.5, (wr - wl) / TRACK);
        let (want_x, want_y) = (v * libm::cos(b.theta), v * libm::sin(b.theta));
        let (dvx, dvy) = (want_x - b.vx, want_y - b.vy);
        let dv = (dvx * dvx + dvy * dvy).sqrt();
        let grip = p.friction * GRAVITY * dt;
        let (mut vx, mut vy, slip) = if dv <= grip { (want_x, want_y, 0.0) } else { (b.vx + dvx * (grip / dv), b.vy + dvy * (grip / dv), dv - grip) };
        let spin = grip * SPIN_PER_GRIP;
        let omega = b.omega + (w - b.omega).clamp(-spin, spin);

        let (nx, ny) = (b.x + vx * dt, b.y + vy * dt);
        let mut theta = b.theta + omega * dt;
        if theta > TAU {
            theta -= TAU;
        } else if theta < 0.0 {
            theta += TAU;
        }
        let blocked = (nx != b.x || ny != b.y) && (self.hits_wall(nx, ny) || self.hits_robot(id, nx, ny));
        let (old, new) = (self.bucket_of(b.x, b.y), self.bucket_of(nx, ny));
        let b = &mut self.robots[id as usize];
        b.theta = theta;
        b.omega = omega;
        b.slipped += slip * dt;
        if blocked {
            // The robot stops dead and the motors stall against the
            // obstacle; turning on the spot still works.
            b.bumps += 1;
            (vx, vy) = (0.0, 0.0);
            (wl, wr) = (-w * TRACK * 0.5, w * TRACK * 0.5);
        } else {
            b.travelled += (vx * vx + vy * vy).sqrt() * dt;
            b.x = nx;
            b.y = ny;
            if old != new {
                self.buckets[old].retain(|&r| r != id);
                self.buckets[new].push(id);
            }
        }
        let b = &mut self.robots[id as usize];
        (b.ax, b.ay) = ((vx - b.vx) / dt, (vy - b.vy) / dt);
        (b.vx, b.vy) = (vx, vy);
        (b.wheel_left, b.wheel_right) = (wl, wr);
        b.enc_left += wl * dt * 1e4;
        b.enc_right += wr * dt * 1e4;
    }

    /// Ranges in mm for a full scan from robot `id`: walls exactly, other
    /// robots as discs when their centre lies in a cell the beam crosses.
    pub fn lidar(&self, id: u32) -> [i32; LIDAR_BEAMS] {
        let me = &self.robots[id as usize];
        let max = LIDAR_MAX_MM as f64 * 1e-3;
        let mut out = [LIDAR_MAX_MM; LIDAR_BEAMS];
        for (k, range) in out.iter_mut().enumerate() {
            let a = me.theta + k as f64 * (TAU / LIDAR_BEAMS as f64);
            let (dx, dy) = (libm::cos(a), libm::sin(a));
            let (mut cx, mut cy) = ((me.x / CELL) as i64, (me.y / CELL) as i64);
            let (sx, sy) = (if dx >= 0.0 { 1 } else { -1 }, if dy >= 0.0 { 1 } else { -1 });
            // Distance along the beam to the next vertical / horizontal grid line.
            let next = |p: f64, c: i64, d: f64, s: i64| {
                if d == 0.0 {
                    f64::INFINITY
                } else {
                    ((c + (s + 1) / 2) as f64 * CELL - p) / d
                }
            };
            let (mut tx, mut ty) = (next(me.x, cx, dx, sx), next(me.y, cy, dy, sy));
            let (step_x, step_y) = (if dx == 0.0 { f64::INFINITY } else { CELL / dx.abs() }, if dy == 0.0 { f64::INFINITY } else { CELL / dy.abs() });
            let mut best = max;
            let mut entered = 0.0;
            while entered < best {
                for &other in &self.buckets[cy as usize * self.width + cx as usize] {
                    if other == id {
                        continue;
                    }
                    let o = &self.robots[other as usize];
                    let (ox, oy) = (o.x - me.x, o.y - me.y);
                    let along = ox * dx + oy * dy;
                    let disc = along * along - (ox * ox + oy * oy - RADIUS * RADIUS);
                    if disc >= 0.0 {
                        let t = along - disc.sqrt();
                        if t > 0.0 && t < best {
                            best = t;
                        }
                    }
                }
                if tx < ty {
                    entered = tx;
                    tx += step_x;
                    cx += sx;
                } else {
                    entered = ty;
                    ty += step_y;
                    cy += sy;
                }
                if self.is_wall(cx, cy) {
                    best = best.min(entered);
                    break;
                }
            }
            *range = (best * 1000.0) as i32;
        }
        out
    }

    /// What robot `id`'s accelerometer reads, m/s²: along its heading and to
    /// its left.
    pub fn acceleration(&self, id: u32) -> (f64, f64) {
        let b = &self.robots[id as usize];
        let (c, s) = (libm::cos(b.theta), libm::sin(b.theta));
        (b.ax * c + b.ay * s, b.ay * c - b.ax * s)
    }

    /// Up to `out.len()` nearest other robots within `reach_cells`, nearest
    /// first (ties by id). Returns how many were found.
    pub fn nearest(&self, id: u32, reach_cells: i64, out: &mut [u32]) -> usize {
        let me = &self.robots[id as usize];
        let limit = (reach_cells as f64 * CELL) * (reach_cells as f64 * CELL);
        let mut found: Vec<(f64, u32)> = Vec::new();
        self.for_nearby(me.x, me.y, reach_cells, |other, b| {
            let d2 = (b.x - me.x) * (b.x - me.x) + (b.y - me.y) * (b.y - me.y);
            if other != id && d2 <= limit {
                found.push((d2, other));
            }
        });
        found.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let n = found.len().min(out.len());
        for (slot, (_, other)) in out.iter_mut().zip(&found) {
            *slot = *other;
        }
        n
    }

    pub fn hash_into(&self, h: &mut Hasher) {
        for b in &self.robots {
            for v in [b.x, b.y, b.theta, b.enc_left, b.enc_right, b.travelled, b.vx, b.vy, b.ax, b.ay] {
                h.u64(v.to_bits());
            }
            h.u64(b.bumps as u64);
            let pending = b.handover.unwrap_or(Handover { x: -1.0, y: -1.0, load: -1.0 });
            for v in [b.wheel_left, b.wheel_right, b.omega, b.slipped, b.load, pending.x, pending.y, pending.load] {
                h.u64(v.to_bits());
            }
        }
        for v in [self.delivered, self.delivered_kg, self.missed_handovers] {
            h.u64(v);
        }
    }

    /// Text picture of the floor: `#` shelf, digit = robots in the cell.
    pub fn render(&self) -> String {
        let mut s = String::new();
        for y in (0..self.height).rev() {
            for x in 0..self.width {
                let c = y * self.width + x;
                s.push(match (self.walls[c], self.buckets[c].len()) {
                    (true, _) => '#',
                    (false, 0) => '.',
                    (false, n) => char::from_digit(n.min(9) as u32, 10).unwrap(),
                });
            }
            s.push('\n');
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.01;

    /// Tasks go to the aisles beside the shelves, never to where aisles meet.
    #[test]
    fn task_cells_leave_out_the_crossings() {
        let w = World::warehouse(32, 22);
        let at = |x: usize, y: usize| (y * w.width + x) as u32;
        for (x, y) in [(10, 4), (11, 5), (0, 0), (1, 1), (31, 21), (0, 4), (1, 5), (10, 0), (11, 1), (30, 20)] {
            assert!(w.in_crossing(at(x, y)), "({x}, {y}) is in a crossing");
        }
        for (x, y) in [(5, 4), (5, 5), (5, 0), (5, 1), (0, 2), (1, 3), (30, 10), (31, 11), (9, 4), (12, 5), (5, 20), (10, 2), (11, 3)] {
            assert!(!w.in_crossing(at(x, y)), "({x}, {y}) is in an aisle");
        }
        let cells = w.task_cells();
        assert!(!cells.is_empty() && cells.iter().all(|&c| !w.walls[c as usize] && !w.in_crossing(c)));
        // Every cell left has a shelf or the edge of the floor beside it.
        for &c in &cells {
            let (x, y) = ((c as usize % w.width) as i64, (c as usize / w.width) as i64);
            assert!([(1, 0), (-1, 0), (0, 1), (0, -1)].iter().any(|(dx, dy)| w.is_wall(x + dx, y + dy)), "({x}, {y})");
        }
    }

    /// One 50 kg robot on an open floor, facing +x. `wheel_accel` is what
    /// its motors manage without a load, m/s².
    fn open_floor(wheel_accel: f64, friction: f64) -> World {
        let mut w = World::warehouse(40, 40);
        w.walls.fill(false);
        w.physics = Physics { mass: 50.0, motor_force: wheel_accel * 50.0, friction };
        w.add_robot(5.5, 20.5, 0.0);
        w
    }

    fn run(w: &mut World, left: f64, right: f64, seconds: f64) {
        for _ in 0..(seconds / DT).round() as u32 {
            w.drive(0, left, right, DT);
        }
    }

    fn speed(b: &Body) -> f64 {
        (b.vx * b.vx + b.vy * b.vy).sqrt()
    }

    #[test]
    fn motors_take_time_to_reach_the_commanded_speed() {
        let mut w = open_floor(2.0, 0.8);
        run(&mut w, 1.0, 1.0, 0.25);
        assert!((speed(&w.robots[0]) - 0.5).abs() < 1e-9, "{}", speed(&w.robots[0]));
        run(&mut w, 1.0, 1.0, 0.5);
        assert!((speed(&w.robots[0]) - 1.0).abs() < 1e-9);
        // Grip was never exceeded, so nothing slipped and the encoders are right.
        let b = &w.robots[0];
        assert_eq!(b.slipped, 0.0);
        assert!((b.enc_left * 1e-4 - (b.x - 5.5)).abs() < 1e-9);
    }

    #[test]
    fn a_robot_slides_to_a_stop_on_a_slick_floor() {
        let friction = 0.1;
        let mut w = open_floor(20.0, friction);
        run(&mut w, 1.5, 1.5, 3.0);
        assert!((speed(&w.robots[0]) - 1.5).abs() < 1e-9);
        let (x0, enc0) = (w.robots[0].x, w.robots[0].enc_left);
        run(&mut w, 0.0, 0.0, 3.0);
        let b = &w.robots[0];
        assert_eq!(speed(b), 0.0);
        // v² / 2μg, give or take a tick.
        let expected = 1.5 * 1.5 / (2.0 * friction * GRAVITY);
        assert!((b.x - x0 - expected).abs() < 0.02, "slid {} m, expected {expected}", b.x - x0);
        // The wheels locked almost at once, so the encoders missed most of it.
        assert!((b.enc_left - enc0) * 1e-4 < 0.1);
        assert!(b.slipped > 1.0);
    }

    #[test]
    fn wheels_spin_when_the_motors_out_pull_the_tyres() {
        let mut w = open_floor(20.0, 0.1);
        run(&mut w, 1.5, 1.5, 0.5);
        let b = &w.robots[0];
        assert!((b.wheel_left - 1.5).abs() < 1e-9);
        assert!((speed(b) - 0.1 * GRAVITY * 0.5).abs() < 1e-9);
        assert!(b.enc_left * 1e-4 > 2.0 * (b.x - 5.5));
    }

    #[test]
    fn a_fast_turn_on_a_slick_floor_runs_wide() {
        // 1.5 m/s on a 1 m radius needs 2.25 m/s² of sideways grip.
        let turn = |friction: f64| {
            let mut w = open_floor(4.0, friction);
            run(&mut w, 1.5, 1.5, 2.0);
            let y0 = w.robots[0].y;
            run(&mut w, 1.2, 1.8, 1.0);
            (w.robots[0].y - y0, w.robots[0].slipped)
        };
        let (grippy, slip) = turn(0.8);
        assert_eq!(slip, 0.0);
        let (slick, slip) = turn(0.1);
        assert!(slip > 0.1);
        assert!(slick < 0.7 * grippy, "moved {slick} m sideways on the slick floor, {grippy} m with grip");
    }

    #[test]
    fn a_load_makes_the_robot_slower_to_start_and_to_stop() {
        // Carrying its own weight again: half the acceleration.
        let mut w = open_floor(2.0, 0.8);
        w.robots[0].load = 50.0;
        run(&mut w, 1.0, 1.0, 0.5);
        assert!((speed(&w.robots[0]) - 0.5).abs() < 1e-9, "{}", speed(&w.robots[0]));
        run(&mut w, 1.0, 1.0, 1.0);
        let x0 = w.robots[0].x;
        run(&mut w, 0.0, 0.0, 2.0);
        assert_eq!(speed(&w.robots[0]), 0.0);
        // v² / 2a with a = 1 m/s²; an empty robot would need half of that.
        assert!((w.robots[0].x - x0 - 0.5).abs() < 0.02, "{}", w.robots[0].x - x0);
        // The motors are the limit, not the tyres.
        assert_eq!(w.robots[0].slipped, 0.0);
    }

    #[test]
    fn the_accelerometer_reads_what_the_motors_manage_and_a_spike_at_a_wall() {
        let mut w = open_floor(2.0, 0.8);
        w.robots[0].theta = 2.0; // so that neither axis of the floor is the robot's
        w.robots[0].load = 50.0;
        run(&mut w, 1.0, 1.0, 0.3);
        let (forward, left) = w.acceleration(0);
        assert!((forward - 1.0).abs() < 1e-9 && left.abs() < 1e-9, "{forward} {left}");
        run(&mut w, 1.0, 1.0, 2.0);
        assert_eq!(w.acceleration(0), (0.0, 0.0), "steady speed");
        run(&mut w, 0.0, 0.0, 0.3);
        assert!((w.acceleration(0).0 + 1.0).abs() < 1e-9, "braking reads backwards");

        // A steady turn pulls towards the inside: v²/r to the left.
        let mut w = open_floor(4.0, 0.8);
        run(&mut w, 0.8, 1.2, 3.0);
        let (forward, left) = w.acceleration(0);
        assert!(forward.abs() < 0.02 && (left - 1.0).abs() < 0.02, "{forward} {left}");

        let mut w = open_floor(4.0, 0.8);
        w.walls[20 * 40 + 8] = true;
        let mut hardest: f64 = 0.0;
        for _ in 0..500 {
            w.drive(0, 1.0, 1.0, DT);
            hardest = hardest.min(w.acceleration(0).0);
        }
        assert!((hardest + 1.0 / DT).abs() < 1e-6, "{hardest}");
    }

    #[test]
    fn a_load_changes_hands_only_where_the_robot_really_is() {
        let mut w = open_floor(4.0, 0.8);
        w.expect_handover(0, Handover { x: 8.0, y: 20.5, load: 30.0 });
        w.hand_over(0);
        assert_eq!(w.robots[0].load, 0.0, "still 2.5 m away");
        for _ in 0..1000 {
            w.drive(0, 1.0, 1.0, DT);
            w.hand_over(0);
            if w.robots[0].load > 0.0 {
                break;
            }
        }
        assert_eq!(w.robots[0].load, 30.0);
        assert!((w.robots[0].x - (8.0 - HANDOVER_REACH)).abs() < 0.02);

        // Sent on to the next place before reaching the drop-off: the load stays on.
        w.expect_handover(0, Handover { x: 30.0, y: 20.5, load: 0.0 });
        w.expect_handover(0, Handover { x: 12.0, y: 20.5, load: 0.0 });
        assert_eq!((w.missed_handovers, w.delivered), (1, 0));
        run(&mut w, 1.0, 1.0, 4.0);
        w.hand_over(0);
        assert_eq!((w.robots[0].load, w.delivered, w.delivered_kg), (0.0, 1, 30));
    }

    #[test]
    fn hitting_a_wall_stops_the_robot_dead() {
        let mut w = open_floor(4.0, 0.8);
        w.walls[20 * 40 + 8] = true;
        run(&mut w, 1.0, 1.0, 5.0);
        let b = &w.robots[0];
        assert!(b.bumps > 0);
        assert_eq!(speed(b), 0.0);
        assert!(b.x < 8.0 - RADIUS && b.x > 8.0 - RADIUS - 0.02, "{}", b.x);
    }
}
