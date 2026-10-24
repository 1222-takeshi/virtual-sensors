//! Core building blocks of [vsensors](https://github.com/1222-takeshi/virtual-sensors).
//!
//! * [`bus::VirtualI2cBus`] — a virtual I²C bus that implements
//!   [`embedded_hal::i2c::I2c`] (1.0) and routes transactions to device models.
//! * [`target::I2cTarget`] — the trait a device model implements to act as an
//!   I²C target (slave).
//! * [`register::RegisterFile`] — the "register pointer + auto-increment"
//!   building block shared by most I²C sensors.
//! * [`time`] — virtual time ([`time::SimClock`]) and a
//!   [`embedded_hal::delay::DelayNs`] implementation that advances it.
//! * [`units`] — physical quantities (for example [`units::Imu`]).
//!
//! This crate is `no_std` and allocation-free.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod bus;
pub mod error;
pub mod register;
pub mod target;
pub mod time;
pub mod units;

pub use bus::VirtualI2cBus;
pub use error::{AttachError, BusError};
pub use register::{Access, RegisterFile};
pub use target::{Ack, Direction, I2cTarget, TargetError};
pub use time::{SimClock, SimInstant, VirtualDelay};
