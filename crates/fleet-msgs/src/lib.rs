//! Message types shared by the programs of the reference robot, plus the
//! radio packets exchanged with the fleet server.
#![no_std]

use robot_sdk::{message, record};

message! {
    /// Wheel speed request from the planner, mm/s.
    pub struct CmdVel @ "cmd_vel" { pub left: i32, pub right: i32 }
}

message! {
    /// Pose estimate: metres, radians, m/s.
    pub struct Odometry @ "odometry" { pub x: f32, pub y: f32, pub theta: f32, pub v: f32 }
}

message! {
    /// What the robot has shown it can do, from the accelerometer.
    pub struct Limits @ "limits" {
        /// Change of speed in a straight line the motors and tyres manage,
        /// m/s². Means nothing while `samples` is 0.
        pub accel: f32,
        /// Readings that have gone into `accel` so far.
        pub samples: u32,
    }
}

message! {
    /// Current goal. `id == 0` means no task. `load_kg` is what the server
    /// says is on board on the way there.
    pub struct Task @ "task" { pub id: u32, pub x_mm: i32, pub y_mm: i32, pub load_kg: u32 }
}

pub const MAX_OBSTACLES: usize = 4;
record! {
    /// A tracked moving obstacle in world coordinates.
    pub struct Obstacle { pub x_mm: i32, pub y_mm: i32, pub vx_mm_s: i32, pub vy_mm_s: i32 }
}
message! {
    /// Nearby robots from the (native) vision participant, nearest first.
    pub struct Obstacles @ "obstacles" {
        pub count: u32,
        pub items: [Obstacle; MAX_OBSTACLES],
    }
}

message! {
    /// Health summary.
    pub struct Status @ "status" { pub faults_seen: u32, pub travelled_mm: u32, pub ticks_alive: u32 }
}

record! {
    /// Server -> robot. `load_kg` is the weight the robot should have on
    /// board on the way to the goal: 0 on the way to a pick-up.
    pub struct TaskAssign { pub id: u32, pub x_mm: i32, pub y_mm: i32, pub load_kg: u32 }
}
record! {
    /// Robot -> server, sent on completion and as a 1 Hz heartbeat.
    pub struct TaskReport { pub id: u32, pub done: u32 }
}
