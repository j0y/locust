//! Typed access to the machine's message bus.
#![cfg(target_arch = "wasm32")]

use crate::{Fault, Message};
use core::mem::{size_of, MaybeUninit};

fn read_raw<M: Message>() -> Option<(M, u64)> {
    let mut m = MaybeUninit::<M>::zeroed();
    let stamp = unsafe { M::raw_read(m.as_mut_ptr() as *mut u8, size_of::<M>()) };
    if stamp < 0 {
        None
    } else {
        Some((unsafe { m.assume_init() }, stamp as u64))
    }
}

/// Latest value on a latest-value topic, with the tick it was published on.
pub fn latest_stamped<M: Message>() -> Option<(M, u64)> {
    read_raw()
}

/// Latest value on a latest-value topic.
pub fn latest<M: Message>() -> Result<M, Fault> {
    read_raw().map(|(m, _)| m).ok_or(Fault::Absent)
}

/// Latest value, but only if it was published at most `max_age` ticks ago.
pub fn fresh<M: Message>(max_age: u64) -> Result<M, Fault> {
    let (m, stamp) = read_raw().ok_or(Fault::Absent)?;
    if crate::sys::tick().saturating_sub(stamp) > max_age {
        return Err(Fault::Stale);
    }
    Ok(m)
}

/// Next message from a bounded-queue topic, oldest first.
pub fn next<M: Message>() -> Option<M> {
    read_raw().map(|(m, _)| m)
}

/// Publish a message. It becomes visible to subscribers on the next tick.
pub fn publish<M: Message>(m: &M) {
    unsafe { M::raw_publish(m as *const M as *const u8, size_of::<M>()) }
}
