//! Always-available host services.

#[cfg(target_arch = "wasm32")]
#[link(wasm_import_module = "sys")]
extern "C" {
    #[link_name = "tick"]
    fn sys_tick() -> i64;
    #[link_name = "rand"]
    fn sys_rand() -> i64;
    #[link_name = "machine_id"]
    fn sys_machine_id() -> i32;
    #[link_name = "tick_ms"]
    fn sys_tick_ms() -> i32;
    #[link_name = "log"]
    fn sys_log(ptr: *const u8, len: usize);
}

/// Current tick number. The only clock a program can see.
#[cfg(target_arch = "wasm32")]
pub fn tick() -> u64 {
    unsafe { sys_tick() as u64 }
}

/// Next value from this program's seeded generator.
#[cfg(target_arch = "wasm32")]
pub fn rand() -> u64 {
    unsafe { sys_rand() as u64 }
}

/// Id of the machine (robot) this program runs on.
#[cfg(target_arch = "wasm32")]
pub fn machine_id() -> u32 {
    unsafe { sys_machine_id() as u32 }
}

/// Append a line to the host's tick-stamped log stream.
#[cfg(target_arch = "wasm32")]
pub fn log(msg: &str) {
    unsafe { sys_log(msg.as_ptr(), msg.len()) }
}

/// Length of one tick in milliseconds.
#[cfg(target_arch = "wasm32")]
pub fn tick_ms() -> u32 {
    unsafe { sys_tick_ms() as u32 }
}
