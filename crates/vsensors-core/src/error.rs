//! Error types.

use core::fmt;
use embedded_hal::i2c::{ErrorKind, NoAcknowledgeSource};

/// Error returned by [`VirtualI2cBus`](crate::bus::VirtualI2cBus) transactions.
///
/// It implements [`embedded_hal::i2c::Error`], so drivers see the same
/// [`ErrorKind`]s they would get from a real HAL.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum BusError {
    /// No device acknowledged the address (nothing attached there, or the
    /// device model refused it).
    AddressNack,
    /// The device did not acknowledge a data byte it was sent.
    DataNack,
    /// The device model reported an internal failure.
    DeviceFault,
    /// The device model is already mutably borrowed elsewhere (for example a
    /// `RefCell` borrow held across a bus call). This is a test-harness bug,
    /// reported as [`ErrorKind::Other`].
    DeviceBusy,
}

impl embedded_hal::i2c::Error for BusError {
    fn kind(&self) -> ErrorKind {
        match self {
            BusError::AddressNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address),
            BusError::DataNack => ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data),
            BusError::DeviceFault | BusError::DeviceBusy => ErrorKind::Other,
        }
    }
}

impl fmt::Display for BusError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let msg = match self {
            BusError::AddressNack => "address not acknowledged",
            BusError::DataNack => "data byte not acknowledged",
            BusError::DeviceFault => "device model fault",
            BusError::DeviceBusy => "device model already borrowed",
        };
        f.write_str(msg)
    }
}

impl core::error::Error for BusError {}

/// Error returned when attaching a device to the bus fails.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum AttachError {
    /// The address does not fit in 7 bits.
    InvalidAddress(u8),
    /// Another device is already attached at this address.
    AddressInUse(u8),
    /// All device slots of the bus are in use (see the `N` parameter of
    /// [`VirtualI2cBus`](crate::bus::VirtualI2cBus)).
    Full,
}

impl fmt::Display for AttachError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            AttachError::InvalidAddress(a) => write!(f, "0x{a:02X} is not a 7-bit address"),
            AttachError::AddressInUse(a) => write!(f, "address 0x{a:02X} is already in use"),
            AttachError::Full => f.write_str("all device slots are in use"),
        }
    }
}

impl core::error::Error for AttachError {}
