//! Guest SDK for programs running in the locust VM.
//!
//! The crate also compiles on the host (without the imports), so the runtime
//! and simulator share the exact message and device record layouts.
#![no_std]

pub mod bus;
pub mod dev;
pub mod sys;

/// Error returned from a program's `tick`. A non-zero code is recorded by the
/// host as a fault of kind "program error".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// No message has ever been published on the topic.
    Absent,
    /// The latest message is older than the caller accepts.
    Stale,
    /// A device returned less data than expected.
    Device,
    /// Program-defined code (must be > 0).
    Custom(u16),
}

impl Fault {
    pub fn code(self) -> i32 {
        match self {
            Fault::Absent => 1,
            Fault::Stale => 2,
            Fault::Device => 3,
            Fault::Custom(c) => 0x1_0000 + c as i32,
        }
    }
}

/// Plain data with a fixed layout and no invalid bit patterns.
///
/// # Safety
/// Implementors must be `repr(C)`, contain only `Pod` fields and no padding.
pub unsafe trait Pod: Copy + 'static {
    fn zeroed() -> Self {
        // SAFETY: all-zero is a valid value for every Pod type.
        unsafe { core::mem::zeroed() }
    }
    fn as_bytes(&self) -> &[u8] {
        // SAFETY: Pod types have no padding and no interior mutability.
        unsafe {
            core::slice::from_raw_parts(self as *const Self as *const u8, core::mem::size_of::<Self>())
        }
    }
    fn from_bytes(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != core::mem::size_of::<Self>() {
            return None;
        }
        // SAFETY: length checked; every bit pattern is valid for Pod.
        Some(unsafe { core::ptr::read_unaligned(bytes.as_ptr() as *const Self) })
    }
}

macro_rules! impl_pod {
    ($($t:ty),*) => { $(unsafe impl Pod for $t {})* };
}
impl_pod!(u8, i8, u16, i16, u32, i32, u64, i64, f32, f64);
unsafe impl<T: Pod, const N: usize> Pod for [T; N] {}

/// Defines a `repr(C)` record made only of [`Pod`] fields, with a compile-time
/// check that it has no padding (so its binary layout is fixed).
#[macro_export]
macro_rules! record {
    ($(#[$m:meta])* $vis:vis struct $name:ident { $($(#[$fm:meta])* $fvis:vis $f:ident : $t:ty),* $(,)? }) => {
        $(#[$m])*
        #[repr(C)]
        #[derive(Clone, Copy, Debug, PartialEq)]
        $vis struct $name { $($(#[$fm])* $fvis $f: $t),* }
        const _: () = assert!(
            core::mem::size_of::<$name>() == 0 $(+ core::mem::size_of::<$t>())*,
            "record has padding; reorder or pad fields explicitly"
        );
        const _: fn() = || { fn pod<T: $crate::Pod>() {} $(pod::<$t>();)* };
        unsafe impl $crate::Pod for $name {}
        impl Default for $name { fn default() -> Self { <Self as $crate::Pod>::zeroed() } }
    };
}

/// A message type bound to one bus topic.
///
/// # Safety
/// Only implement through [`message!`].
pub unsafe trait Message: Pod {
    const TOPIC: &'static str;
    #[doc(hidden)]
    #[cfg(target_arch = "wasm32")]
    unsafe fn raw_read(ptr: *mut u8, len: usize) -> i64;
    #[doc(hidden)]
    #[cfg(target_arch = "wasm32")]
    unsafe fn raw_publish(ptr: *const u8, len: usize);
}

/// Defines a message type for a topic: `message! { pub struct CmdVel @ "cmd_vel" { .. } }`.
///
/// The topic name becomes the WebAssembly import module of the generated
/// accessors, so the loader can check topic use against the manifest before
/// the program ever runs.
#[macro_export]
macro_rules! message {
    ($(#[$m:meta])* $vis:vis struct $name:ident @ $topic:literal { $($body:tt)* }) => {
        $crate::record! { $(#[$m])* $vis struct $name { $($body)* } }
        unsafe impl $crate::Message for $name {
            const TOPIC: &'static str = $topic;
            #[cfg(target_arch = "wasm32")]
            unsafe fn raw_read(ptr: *mut u8, len: usize) -> i64 {
                #[link(wasm_import_module = $topic)]
                extern "C" { fn bus_read(ptr: *mut u8, len: usize) -> i64; }
                bus_read(ptr, len)
            }
            #[cfg(target_arch = "wasm32")]
            unsafe fn raw_publish(ptr: *const u8, len: usize) {
                #[link(wasm_import_module = $topic)]
                extern "C" { fn bus_publish(ptr: *const u8, len: usize); }
                bus_publish(ptr, len)
            }
        }
    };
}

message! {
    /// Published by the runtime on the system topic whenever a program faults.
    pub struct SysFault @ "sys.fault" {
        pub tick: u32,
        /// Index of the program in the manifest.
        pub program: u32,
        /// See `locust_core::FaultKind::code`.
        pub kind: u32,
    }
}

/// Declares the program's entry points.
///
/// `init` runs once at start and after every restart; `tick` runs each time
/// the program is due.
#[macro_export]
macro_rules! program {
    (init: $init:path, tick: $tick:path $(,)?) => {
        #[export_name = "init"]
        pub extern "C" fn __locust_init() {
            $init()
        }
        #[export_name = "tick"]
        pub extern "C" fn __locust_tick() -> i32 {
            let r: Result<(), $crate::Fault> = $tick();
            match r {
                Ok(()) => 0,
                Err(f) => f.code(),
            }
        }
    };
}

/// Program-global mutable state. Programs are single-threaded and never
/// re-entered, which is what makes handing out `&mut` sound here.
pub struct State<T>(core::cell::UnsafeCell<T>);
unsafe impl<T> Sync for State<T> {}
impl<T> State<T> {
    pub const fn new(v: T) -> Self {
        Self(core::cell::UnsafeCell::new(v))
    }
    /// Must not be called while another reference from `get` is alive.
    #[allow(clippy::mut_from_ref)]
    pub fn get(&self) -> &mut T {
        unsafe { &mut *self.0.get() }
    }
}

#[cfg(target_arch = "wasm32")]
mod panic {
    use core::fmt::Write;

    struct Buf {
        data: [u8; 160],
        len: usize,
    }
    impl Write for Buf {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let n = s.len().min(self.data.len() - self.len);
            self.data[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
            self.len += n;
            Ok(())
        }
    }

    #[link(wasm_import_module = "sys")]
    extern "C" {
        fn panic(msg: *const u8, msg_len: usize, file: *const u8, file_len: usize, line: u32);
    }

    #[panic_handler]
    fn on_panic(info: &core::panic::PanicInfo) -> ! {
        let mut buf = Buf { data: [0; 160], len: 0 };
        let _ = write!(buf, "{}", info.message());
        let (file, line) = match info.location() {
            Some(l) => (l.file(), l.line()),
            None => ("", 0),
        };
        unsafe { panic(buf.data.as_ptr(), buf.len, file.as_ptr(), file.len(), line) };
        core::arch::wasm32::unreachable()
    }
}
