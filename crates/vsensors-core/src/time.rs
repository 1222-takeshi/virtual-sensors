//! Virtual time.
//!
//! Nothing in vsensors reads the wall clock. Time only moves when a test (or a
//! driver, through [`VirtualDelay`]) advances a [`SimClock`], which keeps tests
//! deterministic and fast.

use core::cell::Cell;

/// A point in virtual time, in nanoseconds since the clock was created.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SimInstant {
    nanos: u64,
}

impl SimInstant {
    /// Time zero.
    pub const ZERO: SimInstant = SimInstant { nanos: 0 };

    /// Creates an instant from nanoseconds.
    pub const fn from_nanos(nanos: u64) -> Self {
        SimInstant { nanos }
    }

    /// Creates an instant from milliseconds.
    pub const fn from_millis(ms: u64) -> Self {
        SimInstant {
            nanos: ms.saturating_mul(1_000_000),
        }
    }

    /// Nanoseconds since time zero.
    pub const fn as_nanos(self) -> u64 {
        self.nanos
    }

    /// Seconds since time zero.
    pub fn as_secs_f32(self) -> f32 {
        self.nanos as f32 / 1e9
    }
}

/// A shared, manually advanced clock.
///
/// Share it by reference (`&SimClock`): with the bus via
/// [`VirtualI2cBus::with_clock`](crate::bus::VirtualI2cBus::with_clock), and
/// with drivers via [`VirtualDelay`].
#[derive(Debug, Default)]
pub struct SimClock {
    nanos: Cell<u64>,
}

impl SimClock {
    /// A clock at time zero.
    pub const fn new() -> Self {
        SimClock {
            nanos: Cell::new(0),
        }
    }

    /// Current virtual time.
    pub fn now(&self) -> SimInstant {
        SimInstant::from_nanos(self.nanos.get())
    }

    /// Advances the clock by `ns` nanoseconds.
    pub fn advance_ns(&self, ns: u64) {
        self.nanos.set(self.nanos.get().saturating_add(ns));
    }

    /// Advances the clock by `ms` milliseconds.
    pub fn advance_ms(&self, ms: u64) {
        self.advance_ns(ms.saturating_mul(1_000_000));
    }

    /// A [`DelayNs`](embedded_hal::delay::DelayNs) that advances this clock.
    pub fn delay(&self) -> VirtualDelay<'_> {
        VirtualDelay { clock: self }
    }
}

/// [`embedded_hal::delay::DelayNs`] that advances a [`SimClock`] instead of
/// sleeping. Hand it to drivers that need a delay.
#[derive(Clone, Copy, Debug)]
pub struct VirtualDelay<'a> {
    clock: &'a SimClock,
}

impl<'a> VirtualDelay<'a> {
    /// A delay that advances `clock`.
    pub fn new(clock: &'a SimClock) -> Self {
        VirtualDelay { clock }
    }
}

impl embedded_hal::delay::DelayNs for VirtualDelay<'_> {
    fn delay_ns(&mut self, ns: u32) {
        self.clock.advance_ns(u64::from(ns));
    }
}
