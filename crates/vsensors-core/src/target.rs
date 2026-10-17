//! The device-side (target) view of the I²C bus.

use crate::time::SimInstant;

/// Direction of a bus segment, as encoded in the R/W bit after (REPEATED) START.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Direction {
    /// Controller writes to the target.
    Write,
    /// Controller reads from the target.
    Read,
}

/// Whether the target acknowledges its address.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Ack {
    /// Address acknowledged; the segment proceeds.
    Ack,
    /// Address not acknowledged; the controller aborts with STOP.
    Nack,
}

/// Error a target can report from [`I2cTarget::on_write`] / [`I2cTarget::on_read`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum TargetError {
    /// The target refuses (NACKs) a byte written to it.
    DataNack,
    /// Any other model failure.
    Fault,
}

impl From<TargetError> for crate::error::BusError {
    fn from(e: TargetError) -> Self {
        match e {
            TargetError::DataNack => crate::error::BusError::DataNack,
            TargetError::Fault => crate::error::BusError::DeviceFault,
        }
    }
}

/// A device model that answers on the bus as an I²C target.
///
/// The bus ([`VirtualI2cBus`](crate::bus::VirtualI2cBus)) takes care of the
/// embedded-hal transaction contract and calls these hooks in bus order:
///
/// ```text
/// on_start(Write) on_write(..)* on_start(Read) on_read(..)* ... on_stop()
/// ```
///
/// * `on_start` is called for the initial START **and** for every REPEATED
///   START (that is, whenever the direction changes inside one transaction).
/// * Consecutive operations of the same kind form one segment on the wire.
///   The hook may be called more than once per segment (once per
///   `Operation`); the bytes are contiguous, as if sent in one burst.
/// * `on_stop` is always called once at the end of a transaction that reached
///   this target, including after an error.
pub trait I2cTarget {
    /// START or REPEATED START addressed to this target.
    fn on_start(&mut self, dir: Direction, now: SimInstant) -> Ack {
        let _ = (dir, now);
        Ack::Ack
    }

    /// Bytes written by the controller.
    fn on_write(&mut self, data: &[u8], now: SimInstant) -> Result<(), TargetError>;

    /// Bytes read by the controller; fill `buf` completely.
    fn on_read(&mut self, buf: &mut [u8], now: SimInstant) -> Result<(), TargetError>;

    /// STOP condition.
    fn on_stop(&mut self, now: SimInstant) {
        let _ = now;
    }
}
