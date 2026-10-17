//! Register-level sensor models for the
//! [vsensors](https://github.com/1222-takeshi/virtual-sensors) virtual I²C bus.
//!
//! Each model implements [`vsensors_core::I2cTarget`] and is driven by a
//! [`vsensors_stimulus::Stimulus`] of physical quantities.
//!
//! | Device | Feature | Status |
//! |---|---|---|
//! | [`Mpu6050`] | `mpu6050` (default) | basic model (M0) |
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(feature = "mpu6050")]
pub mod mpu6050;

#[cfg(feature = "mpu6050")]
pub use mpu6050::Mpu6050;
