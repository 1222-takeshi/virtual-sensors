//! Physical-quantity sources for [vsensors](https://github.com/1222-takeshi/virtual-sensors)
//! device models.
//!
//! A device model asks its [`Stimulus`] for the current physical state (for
//! example an [`Imu`](vsensors_core::units::Imu) sample) at a virtual time, and
//! turns it into register values.
//!
//! M0 ships [`Constant`] and [`FnStimulus`]; CSV and ROS 2 bag (MCAP) sources
//! are planned.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub use vsensors_core::time::SimInstant;
pub use vsensors_core::units;

/// A source of physical quantity `Q` over virtual time.
pub trait Stimulus<Q> {
    /// The value of the quantity at virtual time `t`.
    fn sample(&mut self, t: SimInstant) -> Q;
}

/// Always the same value.
///
/// ```
/// use vsensors_stimulus::{Constant, SimInstant, Stimulus, units::Imu};
/// let mut s = Constant(Imu::tilted_deg(45.0));
/// assert_eq!(s.sample(SimInstant::ZERO), Imu::tilted_deg(45.0));
/// ```
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Constant<Q>(pub Q);

impl<Q: Clone> Stimulus<Q> for Constant<Q> {
    fn sample(&mut self, _t: SimInstant) -> Q {
        self.0.clone()
    }
}

/// A closure of virtual time. Build one with [`from_fn`].
#[derive(Clone, Copy, Debug)]
pub struct FnStimulus<F>(pub F);

impl<Q, F: FnMut(SimInstant) -> Q> Stimulus<Q> for FnStimulus<F> {
    fn sample(&mut self, t: SimInstant) -> Q {
        (self.0)(t)
    }
}

/// Wraps a closure `|t: SimInstant| -> Q` as a [`Stimulus`].
///
/// ```
/// use vsensors_stimulus::{from_fn, SimInstant, Stimulus, units::Imu};
/// // Tilt that grows 10 degrees per second.
/// let mut s = from_fn(|t: SimInstant| Imu::tilted_deg(10.0 * t.as_secs_f32()));
/// let a = s.sample(SimInstant::from_millis(4_500)).accel_mps2;
/// assert!(a[0] > 0.0);
/// ```
pub fn from_fn<Q, F: FnMut(SimInstant) -> Q>(f: F) -> FnStimulus<F> {
    FnStimulus(f)
}

impl<Q, S: Stimulus<Q> + ?Sized> Stimulus<Q> for &mut S {
    fn sample(&mut self, t: SimInstant) -> Q {
        (**self).sample(t)
    }
}
