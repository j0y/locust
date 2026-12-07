//! Misbehaves on request, for the runtime's fault tests. The test publishes a
//! `Mode` natively; results come back on `probe`.
#![no_std]

use core::hint::black_box;
use robot_sdk::{bus, message, sys, Fault, State};

message! { pub struct Mode @ "mode" { pub mode: u32 } }
message! { pub struct Probe @ "probe" { pub a: u32, pub b: u32, pub activations: u32 } }

struct St {
    activations: u32,
    small: u8,
}
static S: State<St> = State::new(St { activations: 0, small: 0 });

fn init() {}

#[inline(never)]
#[allow(unconditional_recursion)]
fn recurse(n: u64) -> u64 {
    let pad = black_box([n; 16]);
    recurse(n + 1) + pad[(n % 16) as usize]
}

fn tick() -> Result<(), Fault> {
    let s = S.get();
    s.activations += 1;
    let mode = bus::latest::<Mode>().map(|m| m.mode).unwrap_or(0);
    let t = sys::tick() as u32;
    let mut probe = Probe { a: 0, b: 0, activations: s.activations };
    match mode {
        1 => loop {
            black_box(());
        },
        2 => {
            // 100, 200, then 300 does not fit a u8.
            s.small += black_box(100);
            probe.a = s.small as u32;
        }
        3 => {
            let p = black_box(0x7fff_0000usize) as *const u32;
            probe.a = unsafe { p.read_volatile() };
        }
        4 => probe.a = recurse(1) as u32,
        5 => probe.a = 10 / black_box(t - t),
        6 => return Err(Fault::Custom(7)),
        7 => {
            // Try to grow far past the manifest limit: must fail cleanly.
            probe.a = core::arch::wasm32::memory_grow(0, black_box(64)) as u32;
            probe.b = core::arch::wasm32::memory_size(0) as u32;
        }
        8 => {
            // NaNs whose sign differs between x86 and ARM unless canonicalised.
            let zero = black_box((t - t) as f32);
            let inf = black_box(1.0f32) / zero;
            probe.a = (zero / zero).to_bits();
            probe.b = (inf - inf).to_bits();
        }
        9 => {
            let zero = black_box((t - t) as f64);
            let nan = zero / zero;
            let neg = black_box(-1.0f64);
            probe.a = (nan.to_bits() >> 32) as u32;
            probe.b = ((neg * nan + nan).to_bits() >> 32) as u32;
        }
        _ => probe.a = sys::rand() as u32,
    }
    bus::publish(&probe);
    Ok(())
}

robot_sdk::program!(init: init, tick: tick);
