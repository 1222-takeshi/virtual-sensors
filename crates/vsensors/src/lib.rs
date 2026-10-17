//! # vsensors — virtual sensors for embedded-hal
//!
//! Register-level, behavior-accurate models of real sensors, so you can test
//! embedded-hal 1.0 drivers and firmware logic on your laptop — no hardware
//! required.
//!
//! ```
//! # #[cfg(feature = "mpu6050")] {
//! use core::cell::RefCell;
//! use vsensors::{bus::VirtualI2cBus, devices::Mpu6050, units::Imu};
//!
//! let imu = RefCell::new(Mpu6050::with_imu(Imu::tilted_deg(45.0)));
//! let mut bus = VirtualI2cBus::new().with_device(Mpu6050::DEFAULT_ADDRESS, &imu);
//! // `bus` implements embedded_hal::i2c::I2c — hand it to any driver.
//! # use embedded_hal::i2c::I2c;
//! # bus.write(0x68, &[0x6B, 0]).unwrap();
//! # }
//! ```
//!
//! This crate re-exports [`vsensors_core`], [`vsensors_devices`] and
//! [`vsensors_stimulus`]. It is `no_std`.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub use embedded_hal;

pub use vsensors_core::{error, register, target, time, units};

/// The virtual I²C bus.
pub mod bus {
    pub use vsensors_core::bus::*;
}

/// Device models (one Cargo feature per device).
pub mod devices {
    #[cfg(feature = "mpu6050")]
    pub use vsensors_devices::*;
}

/// Physical-quantity sources.
pub mod stimulus {
    pub use vsensors_stimulus::*;
}

/// The most commonly used items.
pub mod prelude {
    pub use crate::bus::VirtualI2cBus;
    #[cfg(feature = "mpu6050")]
    pub use crate::devices::Mpu6050;
    pub use crate::stimulus::{from_fn, Constant, Stimulus};
    pub use crate::target::I2cTarget;
    pub use crate::time::{SimClock, SimInstant, VirtualDelay};
    pub use crate::units::Imu;
}

/// Compiles and runs the code blocks of the repository README as doctests.
#[cfg(all(doctest, feature = "mpu6050"))]
#[doc = include_str!("../../../README.md")]
pub struct ReadmeDoctests;
