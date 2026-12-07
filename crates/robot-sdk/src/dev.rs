//! Devices of the reference robot. Each device is its own import module
//! (`dev:<name>`), so use of a device not listed in the manifest is caught
//! when the module is loaded.

use crate::record;

record! {
    /// Wheel speed setpoints, mm/s.
    pub struct MotorCmd { pub left: i32, pub right: i32 }
}
record! {
    /// Cumulative wheel travel in 0.1 mm steps (wraps).
    pub struct Encoder { pub left: i32, pub right: i32 }
}
record! {
    /// Absolute pose fix from floor markers: mm and milliradians.
    pub struct Pose { pub x_mm: i32, pub y_mm: i32, pub theta_mrad: i32 }
}

pub const ACCEL_MAX_MM_S2: i32 = 39_240; // 4 g
record! {
    /// How the robot's velocity changed over the last tick, mm/s², in its
    /// own frame: along its heading and to its left. Limited to
    /// `ACCEL_MAX_MM_S2` either way.
    pub struct Accel { pub forward: i32, pub left: i32 }
}

pub const LIDAR_BEAMS: usize = 16;
pub const LIDAR_MAX_MM: i32 = 8000;
record! {
    /// Ranges in mm, beam 0 straight ahead, counter-clockwise.
    pub struct LidarScan { pub range_mm: [i32; LIDAR_BEAMS] }
}

pub const MAP_MAX_CELLS: usize = 16384;
record! {
    /// Occupancy grid of the site; bit `y * width + x` is set for a blocked cell.
    pub struct SiteMap {
        pub width: u32,
        pub height: u32,
        pub cell_mm: u32,
        pub bits: [u8; MAP_MAX_CELLS / 8],
    }
}
impl SiteMap {
    pub fn blocked(&self, x: i32, y: i32) -> bool {
        if x < 0 || y < 0 || x >= self.width as i32 || y >= self.height as i32 {
            return true;
        }
        let i = (y as u32 * self.width + x as u32) as usize;
        self.bits[i / 8] >> (i % 8) & 1 == 1
    }
}

pub const RADIO_MAX_PACKET: usize = 32;

#[cfg(target_arch = "wasm32")]
mod imports {
    use super::*;
    use crate::{Fault, Pod};
    use core::mem::size_of;

    macro_rules! input_register {
        ($module:ident, $import:literal, $ty:ty) => {
            pub mod $module {
                use super::*;
                #[link(wasm_import_module = $import)]
                extern "C" {
                    #[link_name = "read"]
                    fn dev_read(ptr: *mut u8, len: usize) -> i32;
                }
                /// Read the value latched at the start of this tick.
                pub fn read_into(out: &mut $ty) -> Result<(), Fault> {
                    let n = unsafe { dev_read(out as *mut $ty as *mut u8, size_of::<$ty>()) };
                    if n as usize == size_of::<$ty>() { Ok(()) } else { Err(Fault::Device) }
                }
                pub fn read() -> Result<$ty, Fault> {
                    let mut v = <$ty as Pod>::zeroed();
                    read_into(&mut v)?;
                    Ok(v)
                }
            }
        };
    }
    input_register!(encoder, "dev:encoder", Encoder);
    input_register!(locator, "dev:locator", Pose);
    input_register!(accelerometer, "dev:accelerometer", Accel);
    input_register!(lidar, "dev:lidar", LidarScan);
    input_register!(map, "dev:map", SiteMap);

    pub mod motor {
        use super::*;
        #[link(wasm_import_module = "dev:motor")]
        extern "C" {
            #[link_name = "write"]
            fn dev_write(ptr: *const u8, len: usize);
        }
        /// Set wheel speeds in mm/s. Applied when the tick commits.
        pub fn set(left: i32, right: i32) -> Result<(), Fault> {
            let cmd = MotorCmd { left, right };
            unsafe { dev_write(&cmd as *const MotorCmd as *const u8, size_of::<MotorCmd>()) };
            Ok(())
        }
    }

    pub mod radio {
        use super::*;
        #[link(wasm_import_module = "dev:radio")]
        extern "C" {
            #[link_name = "recv"]
            fn dev_recv(ptr: *mut u8, cap: usize) -> i32;
            #[link_name = "send"]
            fn dev_send(ptr: *const u8, len: usize) -> i32;
        }
        /// Next received packet of exactly type `P`; other sizes are skipped.
        pub fn recv<P: Pod>() -> Option<P> {
            let mut buf = [0u8; RADIO_MAX_PACKET];
            loop {
                let n = unsafe { dev_recv(buf.as_mut_ptr(), buf.len()) };
                if n < 0 {
                    return None;
                }
                if let Some(p) = P::from_bytes(&buf[..n as usize]) {
                    return Some(p);
                }
            }
        }
        /// Queue a packet for sending at commit. `false` if the queue is full.
        pub fn send<P: Pod>(p: &P) -> bool {
            unsafe { dev_send(p as *const P as *const u8, size_of::<P>()) == 0 }
        }
    }
}
#[cfg(target_arch = "wasm32")]
pub use imports::*;
