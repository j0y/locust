//! Imperfect inputs. Every reading the world produces for a robot passes
//! through here on its way to the machine's latch phase, where it can be
//! made noisy, biased, late, lost, frozen or switched off.
//!
//! Random numbers are drawn from a counter: the value depends only on the
//! seed, the robot, the source and the tick. So the result does not depend
//! on thread count, and changing one source never shifts another's numbers.
//! Only integer arithmetic is used, so it is the same on every host.

use crate::manifest::SensorCfg;
use fleet_msgs::{Obstacle, Obstacles};
use locust_core::hash::Hasher;
use robot_sdk::dev::{Accel, Encoder, LidarScan, Pose, ACCEL_MAX_MM_S2, LIDAR_MAX_MM};
use robot_sdk::Pod;
use std::collections::VecDeque;

/// Where a reading comes from: four devices and the native vision topic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Locator,
    Encoder,
    Lidar,
    Obstacles,
    Accelerometer,
}

impl Source {
    pub const ALL: [Source; 5] = [Source::Locator, Source::Encoder, Source::Lidar, Source::Obstacles, Source::Accelerometer];

    pub fn name(self) -> &'static str {
        match self {
            Source::Locator => "locator",
            Source::Encoder => "encoder",
            Source::Lidar => "lidar",
            Source::Obstacles => "obstacles",
            Source::Accelerometer => "accelerometer",
        }
    }

    pub fn parse(name: &str) -> Option<Source> {
        Source::ALL.into_iter().find(|s| s.name() == name)
    }

    /// The first setting in `cfg` that means nothing for this source.
    pub fn unsupported(self, cfg: &SensorCfg) -> Option<&'static str> {
        let all = [
            ("noise_mm", cfg.noise_mm != 0, !matches!(self, Source::Encoder | Source::Accelerometer)),
            ("noise_mrad", cfg.noise_mrad != 0, self == Source::Locator),
            ("noise_mm_s", cfg.noise_mm_s != 0, self == Source::Obstacles),
            ("noise_steps", cfg.noise_steps != 0, self == Source::Encoder),
            ("bias_mm", cfg.bias_mm != 0, self == Source::Locator),
            ("bias_mrad", cfg.bias_mrad != 0, self == Source::Locator),
            ("noise_mm_s2", cfg.noise_mm_s2 != 0, self == Source::Accelerometer),
            ("bias_mm_s2", cfg.bias_mm_s2 != 0, self == Source::Accelerometer),
            ("miss", cfg.miss != 0.0, matches!(self, Source::Lidar | Source::Obstacles)),
        ];
        all.into_iter().find(|(_, set, allowed)| *set && !*allowed).map(|(name, ..)| name)
    }
}

/// Scripted state of one source on one robot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Ok,
    /// No new readings; the last one stays, and nothing tells the program.
    Frozen,
    /// A device register reads as empty, so the program gets a device error.
    /// A topic is simply not published and goes stale.
    Off,
}

#[derive(Clone, Copy, Default)]
pub struct Params {
    noise_mm: i64,
    noise_mrad: i64,
    noise_mm_s: i64,
    noise_steps: i64,
    bias_mm: i64,
    bias_mrad: i64,
    noise_mm_s2: i64,
    bias_mm_s2: i64,
    miss_ppm: u64,
    dropout_ppm: u64,
    delay_ticks: u64,
    /// No random numbers are needed at all.
    exact: bool,
}

impl Params {
    fn new(cfg: &SensorCfg, tick_ms: u64) -> Self {
        let ppm = |p: f64| (p.clamp(0.0, 1.0) * 1e6) as u64;
        let mut p = Params {
            noise_mm: cfg.noise_mm as i64,
            noise_mrad: cfg.noise_mrad as i64,
            noise_mm_s: cfg.noise_mm_s as i64,
            noise_steps: cfg.noise_steps as i64,
            bias_mm: cfg.bias_mm as i64,
            bias_mrad: cfg.bias_mrad as i64,
            noise_mm_s2: cfg.noise_mm_s2 as i64,
            bias_mm_s2: cfg.bias_mm_s2 as i64,
            miss_ppm: ppm(cfg.miss),
            dropout_ppm: ppm(cfg.dropout),
            delay_ticks: (cfg.delay_ms as u64).div_ceil(tick_ms),
            exact: false,
        };
        p.exact = [p.noise_mm, p.noise_mrad, p.noise_mm_s, p.noise_steps, p.bias_mm, p.bias_mrad, p.noise_mm_s2, p.bias_mm_s2].iter().all(|v| *v == 0)
            && p.miss_ppm == 0
            && p.dropout_ppm == 0;
        p
    }
}

fn mix(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// A short random stream for one reading.
pub struct Draw(u64);

impl Draw {
    fn new(key: u64, counter: u64) -> Self {
        Draw(mix(key ^ mix(counter.wrapping_add(1))))
    }

    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        mix(self.0)
    }

    fn chance(&mut self, ppm: u64) -> bool {
        self.next() % 1_000_000 < ppm
    }

    /// Uniform in `-half..=half`.
    fn uniform(&mut self, half: i64) -> i64 {
        (self.next() % (2 * half as u64 + 1)) as i64 - half
    }

    /// Roughly normal with standard deviation `sigma`: the sum of four
    /// uniform 16-bit numbers, which never exceeds 3.5 sigma.
    fn gauss(&mut self, sigma: i64) -> i64 {
        let r = self.next();
        let sum: i64 = (0..4).map(|i| (r >> (16 * i) & 0xffff) as i64).sum();
        // The sum has mean 131070 and standard deviation 37837.
        (sum - 131_070) * sigma / 37_837
    }
}

/// A reading type and how it goes wrong.
pub trait Sensed: Pod {
    const SOURCE: Source;
    /// Always makes the same draws in the same order, whatever the settings.
    fn corrupt(&mut self, p: &Params, key: u64, d: &mut Draw);
}

impl Sensed for Pose {
    const SOURCE: Source = Source::Locator;
    fn corrupt(&mut self, p: &Params, key: u64, d: &mut Draw) {
        // The bias is fixed per robot for the whole run.
        let mut fixed = Draw::new(key, u64::MAX - 1);
        self.x_mm += fixed.uniform(p.bias_mm) as i32 + d.gauss(p.noise_mm) as i32;
        self.y_mm += fixed.uniform(p.bias_mm) as i32 + d.gauss(p.noise_mm) as i32;
        self.theta_mrad += fixed.uniform(p.bias_mrad) as i32 + d.gauss(p.noise_mrad) as i32;
    }
}

impl Sensed for Encoder {
    const SOURCE: Source = Source::Encoder;
    fn corrupt(&mut self, p: &Params, _key: u64, d: &mut Draw) {
        // Jitter on the reading; the true count is not disturbed.
        self.left = self.left.wrapping_add(d.gauss(p.noise_steps) as i32);
        self.right = self.right.wrapping_add(d.gauss(p.noise_steps) as i32);
    }
}

impl Sensed for Accel {
    const SOURCE: Source = Source::Accelerometer;
    fn corrupt(&mut self, p: &Params, key: u64, d: &mut Draw) {
        // The bias is fixed per robot for the whole run.
        let mut fixed = Draw::new(key, u64::MAX - 1);
        let limit = ACCEL_MAX_MM_S2 as i64;
        for axis in [&mut self.forward, &mut self.left] {
            *axis = (*axis as i64 + fixed.uniform(p.bias_mm_s2) + d.gauss(p.noise_mm_s2)).clamp(-limit, limit) as i32;
        }
    }
}

impl Sensed for LidarScan {
    const SOURCE: Source = Source::Lidar;
    fn corrupt(&mut self, p: &Params, _key: u64, d: &mut Draw) {
        for range in &mut self.range_mm {
            let (missed, noise) = (d.chance(p.miss_ppm), d.gauss(p.noise_mm));
            *range = if missed { LIDAR_MAX_MM } else { (*range as i64 + noise).clamp(0, LIDAR_MAX_MM as i64) as i32 };
        }
    }
}

impl Sensed for Obstacles {
    const SOURCE: Source = Source::Obstacles;
    fn corrupt(&mut self, p: &Params, _key: u64, d: &mut Draw) {
        let seen = (self.count as usize).min(self.items.len());
        let mut kept = 0;
        for i in 0..seen {
            let mut o = self.items[i];
            let missed = d.chance(p.miss_ppm);
            o.x_mm += d.gauss(p.noise_mm) as i32;
            o.y_mm += d.gauss(p.noise_mm) as i32;
            o.vx_mm_s += d.gauss(p.noise_mm_s) as i32;
            o.vy_mm_s += d.gauss(p.noise_mm_s) as i32;
            if !missed {
                self.items[kept] = o;
                kept += 1;
            }
        }
        self.items[kept..].fill(Obstacle::zeroed());
        self.count = kept as u32;
    }
}

/// What to latch this tick.
#[derive(Debug, PartialEq)]
pub enum Reading<T> {
    /// Nothing new; whatever was latched before stays.
    Hold,
    /// The source is switched off.
    Offline,
    Value(T),
}

/// One source on one robot.
pub struct Channel<T> {
    pub mode: Mode,
    /// Readings on their way, with the tick they arrive on.
    pending: VecDeque<(u64, T)>,
    pub dropped: u64,
}

impl<T> Default for Channel<T> {
    fn default() -> Self {
        Channel { mode: Mode::Ok, pending: VecDeque::new(), dropped: 0 }
    }
}

impl<T: Pod> Channel<T> {
    fn hash_into(&self, h: &mut Hasher) {
        h.u64(self.mode as u64);
        h.u64(self.pending.len() as u64);
        for (due, value) in &self.pending {
            h.u64(*due);
            h.bytes(value.as_bytes());
        }
    }
}

/// The sensor state of one robot.
#[derive(Default)]
pub struct RobotSensors {
    pub locator: Channel<Pose>,
    pub encoder: Channel<Encoder>,
    pub lidar: Channel<LidarScan>,
    pub obstacles: Channel<Obstacles>,
    pub accelerometer: Channel<Accel>,
}

impl RobotSensors {
    pub fn set_mode(&mut self, source: Source, mode: Mode) {
        match source {
            Source::Locator => self.locator.mode = mode,
            Source::Encoder => self.encoder.mode = mode,
            Source::Lidar => self.lidar.mode = mode,
            Source::Obstacles => self.obstacles.mode = mode,
            Source::Accelerometer => self.accelerometer.mode = mode,
        }
    }

    pub fn dropped(&self) -> u64 {
        self.locator.dropped + self.encoder.dropped + self.lidar.dropped + self.obstacles.dropped + self.accelerometer.dropped
    }

    pub fn hash_into(&self, h: &mut Hasher) {
        self.locator.hash_into(h);
        self.encoder.hash_into(h);
        self.lidar.hash_into(h);
        self.obstacles.hash_into(h);
        self.accelerometer.hash_into(h);
    }
}

/// The scenario's sensor settings, shared by every robot.
pub struct Model {
    seed: u64,
    params: [Params; 5],
}

impl Model {
    /// `cfg` gives the settings per source; a source without one is exact.
    pub fn new(seed: u64, tick_ms: u64, cfg: impl Fn(Source) -> SensorCfg) -> Self {
        Model { seed, params: Source::ALL.map(|s| Params::new(&cfg(s), tick_ms)) }
    }

    /// True if every source delivers every reading unchanged and at once.
    pub fn exact(&self) -> bool {
        self.params.iter().all(|p| p.exact && p.delay_ticks == 0)
    }

    /// Pass this tick's reading (if the source produced one) through the
    /// model and return what the machine should latch.
    pub fn pass<T: Sensed>(&self, ch: &mut Channel<T>, robot: u32, now: u64, fresh: Option<T>) -> Reading<T> {
        match ch.mode {
            Mode::Ok => {}
            Mode::Frozen => {
                ch.pending.clear();
                return Reading::Hold;
            }
            Mode::Off => {
                ch.pending.clear();
                return Reading::Offline;
            }
        }
        let p = &self.params[T::SOURCE as usize];
        if let Some(mut value) = fresh {
            let mut lost = false;
            if !p.exact {
                let key = mix(self.seed ^ 0x5345_4e53_4f52 ^ mix((robot as u64) << 8 | T::SOURCE as u64));
                let mut d = Draw::new(key, now);
                // The first reading always arrives: the run starts with sensors warmed up.
                lost = d.chance(p.dropout_ppm) && now != 0;
                value.corrupt(p, key, &mut d);
            }
            if lost {
                ch.dropped += 1;
            } else if p.delay_ticks == 0 || now == 0 {
                // The run starts with sensors already warmed up.
                return Reading::Value(value);
            } else {
                ch.pending.push_back((now + p.delay_ticks, value));
            }
        }
        let mut out = Reading::Hold;
        while ch.pending.front().is_some_and(|(due, _)| *due <= now) {
            out = Reading::Value(ch.pending.pop_front().unwrap().1);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model(source: Source, cfg: SensorCfg) -> Model {
        Model::new(7, 10, |s| if s == source { cfg.clone() } else { SensorCfg::default() })
    }

    const POSE: Pose = Pose { x_mm: 5000, y_mm: 7000, theta_mrad: 1000 };

    #[test]
    fn no_settings_means_no_change() {
        let m = model(Source::Locator, SensorCfg::default());
        assert!(m.exact());
        let mut ch = Channel::default();
        assert_eq!(m.pass(&mut ch, 3, 40, Some(POSE)), Reading::Value(POSE));
        assert_eq!(m.pass(&mut ch, 3, 41, None), Reading::Hold);
    }

    #[test]
    fn noise_has_the_requested_spread_and_no_offset() {
        let m = model(Source::Locator, SensorCfg { noise_mm: 20, ..Default::default() });
        let mut ch = Channel::default();
        let (mut sum, mut squares) = (0i64, 0i64);
        let n = 20_000;
        for tick in 0..n {
            let Reading::Value(p) = m.pass(&mut ch, 1, tick, Some(POSE)) else { panic!("lost") };
            let e = (p.x_mm - POSE.x_mm) as i64;
            sum += e;
            squares += e * e;
            assert_eq!(p.theta_mrad, POSE.theta_mrad);
        }
        let (mean, sd) = (sum as f64 / n as f64, (squares as f64 / n as f64).sqrt());
        assert!(mean.abs() < 1.0, "mean {mean}");
        assert!((18.0..22.0).contains(&sd), "standard deviation {sd}");
    }

    #[test]
    fn bias_is_fixed_per_robot_and_within_range() {
        let m = model(Source::Locator, SensorCfg { bias_mm: 50, ..Default::default() });
        let read = |robot, tick| match m.pass(&mut Channel::default(), robot, tick, Some(POSE)) {
            Reading::Value(p) => (p.x_mm - POSE.x_mm, p.y_mm - POSE.y_mm),
            other => panic!("{other:?}"),
        };
        assert_eq!(read(4, 1), read(4, 900));
        assert!((0..50).any(|r| read(r, 1) != read(r + 1, 1)));
        assert!((0..200).all(|r| read(r, 1).0.abs() <= 50 && read(r, 1).1.abs() <= 50));
    }

    #[test]
    fn dropout_loses_about_the_requested_share() {
        let m = model(Source::Encoder, SensorCfg { dropout: 0.25, ..Default::default() });
        let mut ch = Channel::default();
        let held = (0..10_000).filter(|&t| m.pass(&mut ch, 0, t, Some(Encoder { left: 1, right: 2 })) == Reading::Hold).count();
        assert!((2300..2700).contains(&held), "{held}");
        assert_eq!(ch.dropped, held as u64);
    }

    #[test]
    fn delay_delivers_the_same_values_later_and_in_order() {
        let m = model(Source::Locator, SensorCfg { delay_ms: 30, ..Default::default() });
        let mut ch = Channel::default();
        let pose = |t: u64| Pose { x_mm: t as i32, ..POSE };
        assert_eq!(m.pass(&mut ch, 0, 0, Some(pose(0))), Reading::Value(pose(0)));
        for t in 1..=3 {
            assert_eq!(m.pass(&mut ch, 0, t, Some(pose(t))), Reading::Hold);
        }
        for t in 4..50 {
            assert_eq!(m.pass(&mut ch, 0, t, Some(pose(t))), Reading::Value(pose(t - 3)));
        }
    }

    #[test]
    fn frozen_holds_and_off_reads_as_offline() {
        let m = model(Source::Lidar, SensorCfg::default());
        let mut ch = Channel::default();
        let scan = LidarScan { range_mm: [1234; 16] };
        ch.mode = Mode::Frozen;
        assert_eq!(m.pass(&mut ch, 0, 5, Some(scan)), Reading::Hold);
        ch.mode = Mode::Off;
        assert_eq!(m.pass(&mut ch, 0, 6, Some(scan)), Reading::Offline);
        ch.mode = Mode::Ok;
        assert_eq!(m.pass(&mut ch, 0, 7, Some(scan)), Reading::Value(scan));
    }

    #[test]
    fn missed_lidar_beams_read_as_nothing_there() {
        let m = model(Source::Lidar, SensorCfg { miss: 0.5, ..Default::default() });
        let scan = LidarScan { range_mm: [1234; 16] };
        let Reading::Value(got) = m.pass(&mut Channel::default(), 0, 9, Some(scan)) else { panic!() };
        assert!(got.range_mm.iter().all(|r| *r == 1234 || *r == LIDAR_MAX_MM));
        assert!(got.range_mm.contains(&1234) && got.range_mm.contains(&LIDAR_MAX_MM));
    }

    #[test]
    fn missed_obstacles_are_removed_and_the_rest_keep_their_order() {
        let m = model(Source::Obstacles, SensorCfg { miss: 0.5, ..Default::default() });
        let mut all = Obstacles::zeroed();
        all.count = 4;
        for (i, o) in all.items.iter_mut().enumerate() {
            o.x_mm = 100 * (i as i32 + 1);
        }
        let mut counts = [0; 5];
        for tick in 0..400 {
            let Reading::Value(got) = m.pass(&mut Channel::default(), 2, tick, Some(all)) else { panic!() };
            let n = got.count as usize;
            counts[n] += 1;
            assert!(got.items[..n].windows(2).all(|w| w[0].x_mm < w[1].x_mm));
            assert!(got.items[n..].iter().all(|o| *o == Obstacle::zeroed()));
        }
        assert!(counts.iter().all(|c| *c > 0), "{counts:?}");
    }

    #[test]
    fn accelerometer_noise_and_bias_stay_within_its_range() {
        let m = model(Source::Accelerometer, SensorCfg { noise_mm_s2: 200, bias_mm_s2: 100, ..Default::default() });
        let read = |robot, tick, forward| match m.pass(&mut Channel::default(), robot, tick, Some(Accel { forward, left: 0 })) {
            Reading::Value(a) => a,
            other => panic!("{other:?}"),
        };
        // 100 of bias and 3.5 standard deviations of noise at most.
        assert!((0..2000).all(|t| (read(1, t, 1000).forward - 1000).abs() <= 800));
        assert!((0..2000).any(|t| read(1, t, 1000).forward != read(1, t + 1, 1000).forward));
        let mean = |robot| (0..4000).map(|t| read(robot, t, 0).left as i64).sum::<i64>() / 4000;
        assert!((0..20).all(|r| mean(r).abs() <= 110) && (0..20).any(|r| mean(r).abs() > 20));
        assert!((0..2000).all(|t| read(1, t, ACCEL_MAX_MM_S2).forward <= ACCEL_MAX_MM_S2));
    }

    #[test]
    fn settings_that_mean_nothing_for_a_source_are_named() {
        let cfg = SensorCfg { noise_mrad: 5, ..Default::default() };
        assert_eq!(Source::Locator.unsupported(&cfg), None);
        assert_eq!(Source::Lidar.unsupported(&cfg), Some("noise_mrad"));
        assert_eq!(Source::Encoder.unsupported(&SensorCfg { noise_mm: 1, ..Default::default() }), Some("noise_mm"));
        assert_eq!(Source::Accelerometer.unsupported(&SensorCfg { noise_mm: 1, ..Default::default() }), Some("noise_mm"));
        assert_eq!(Source::Lidar.unsupported(&SensorCfg { bias_mm_s2: 1, ..Default::default() }), Some("bias_mm_s2"));
    }
}
