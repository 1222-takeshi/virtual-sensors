//! The virtual I²C bus.

use core::cell::RefCell;

use embedded_hal::i2c::{ErrorType, I2c, Operation, SevenBitAddress};

use crate::error::{AttachError, BusError};
use crate::target::{Ack, Direction, I2cTarget};
use crate::time::{SimClock, SimInstant};

/// Default number of device slots of [`VirtualI2cBus`].
pub const DEFAULT_SLOTS: usize = 8;

/// A device attached to the bus: a `RefCell` around any [`I2cTarget`].
///
/// Keeping the `RefCell` on the test side lets the test change the model's
/// physical inputs (or inspect its state) while a driver owns the bus.
pub type DeviceRef<'a> = &'a RefCell<dyn I2cTarget + 'a>;

/// A virtual I²C bus with up to `N` attached device models.
///
/// It implements [`embedded_hal::i2c::I2c`] (7-bit addresses), so any
/// embedded-hal 1.0 driver can use it. `transaction` follows the contract
/// documented on that trait:
///
/// * START, then the address with the R/W bit of the first operation;
/// * adjacent operations of the same kind are one segment (no condition in
///   between);
/// * a change of kind emits a REPEATED START (the target's `on_start` is called
///   again with the new direction);
/// * STOP at the end (also after an error);
/// * an address with no device attached fails with
///   `ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)`.
///
/// The bus keeps no state between transactions: register pointers and other
/// device state live in the device models, so they survive STOP exactly as on
/// real chips.
///
/// ```
/// use core::cell::RefCell;
/// use embedded_hal::i2c::I2c;
/// use vsensors_core::{Ack, Direction, I2cTarget, RegisterFile, SimInstant, TargetError, VirtualI2cBus};
///
/// // A tiny device: 16 read/write registers with an auto-incrementing pointer.
/// struct Eeprom(RegisterFile<16>);
/// impl I2cTarget for Eeprom {
///     fn on_start(&mut self, dir: Direction, _: SimInstant) -> Ack {
///         if dir == Direction::Write { self.0.begin_write(); }
///         Ack::Ack
///     }
///     fn on_write(&mut self, d: &[u8], _: SimInstant) -> Result<(), TargetError> { self.0.bus_write(d); Ok(()) }
///     fn on_read(&mut self, b: &mut [u8], _: SimInstant) -> Result<(), TargetError> { self.0.bus_read(b); Ok(()) }
/// }
///
/// let dev = RefCell::new(Eeprom(RegisterFile::new()));
/// let mut bus = VirtualI2cBus::new().with_device(0x50, &dev);
/// bus.write(0x50, &[0x02, 0xAA, 0xBB]).unwrap();
/// let mut buf = [0u8; 2];
/// bus.write_read(0x50, &[0x02], &mut buf).unwrap();
/// assert_eq!(buf, [0xAA, 0xBB]);
/// assert!(bus.write(0x51, &[0]).is_err()); // nothing at 0x51 -> NACK
/// ```
pub struct VirtualI2cBus<'a, const N: usize = DEFAULT_SLOTS> {
    slots: [Option<(u8, DeviceRef<'a>)>; N],
    clock: Option<&'a SimClock>,
    transactions: u32,
}

impl<'a> VirtualI2cBus<'a, DEFAULT_SLOTS> {
    /// An empty bus with [`DEFAULT_SLOTS`] device slots.
    pub fn new() -> Self {
        Self::with_slots()
    }
}

impl Default for VirtualI2cBus<'_, DEFAULT_SLOTS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'a, const N: usize> VirtualI2cBus<'a, N> {
    /// An empty bus with `N` device slots, e.g. `VirtualI2cBus::<2>::with_slots()`.
    pub fn with_slots() -> Self {
        VirtualI2cBus {
            slots: [None; N],
            clock: None,
            transactions: 0,
        }
    }

    /// Uses `clock` as the time source passed to device models. Without a
    /// clock, models always see [`SimInstant::ZERO`].
    pub fn with_clock(mut self, clock: &'a SimClock) -> Self {
        self.clock = Some(clock);
        self
    }

    /// Builder form of [`attach`](Self::attach).
    ///
    /// # Panics
    /// If attaching fails (invalid or duplicate address, no free slot).
    pub fn with_device(mut self, address: u8, device: DeviceRef<'a>) -> Self {
        if let Err(e) = self.attach(address, device) {
            panic!("VirtualI2cBus::with_device: {e}");
        }
        self
    }

    /// Attaches `device` at the 7-bit `address`.
    pub fn attach(&mut self, address: u8, device: DeviceRef<'a>) -> Result<(), AttachError> {
        if address > 0x7F {
            return Err(AttachError::InvalidAddress(address));
        }
        if self.find(address).is_some() {
            return Err(AttachError::AddressInUse(address));
        }
        let slot = self
            .slots
            .iter_mut()
            .find(|s| s.is_none())
            .ok_or(AttachError::Full)?;
        *slot = Some((address, device));
        Ok(())
    }

    /// Detaches the device at `address`. Returns `true` if one was attached.
    pub fn detach(&mut self, address: u8) -> bool {
        for slot in self.slots.iter_mut() {
            if matches!(slot, Some((a, _)) if *a == address) {
                *slot = None;
                return true;
            }
        }
        false
    }

    /// `true` if a device is attached at `address`.
    pub fn is_attached(&self, address: u8) -> bool {
        self.find(address).is_some()
    }

    /// Number of `transaction` calls (including `read`/`write`/`write_read`)
    /// seen so far, successful or not.
    pub fn transaction_count(&self) -> u32 {
        self.transactions
    }

    fn find(&self, address: u8) -> Option<DeviceRef<'a>> {
        self.slots
            .iter()
            .flatten()
            .find(|(a, _)| *a == address)
            .map(|(_, d)| *d)
    }

    fn now(&self) -> SimInstant {
        self.clock.map_or(SimInstant::ZERO, SimClock::now)
    }
}

impl<const N: usize> ErrorType for VirtualI2cBus<'_, N> {
    type Error = BusError;
}

impl<const N: usize> I2c<SevenBitAddress> for VirtualI2cBus<'_, N> {
    fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Self::Error> {
        self.transactions = self.transactions.wrapping_add(1);
        if operations.is_empty() {
            // Nothing to put on the wire.
            return Ok(());
        }
        let now = self.now();
        let device = self.find(address).ok_or(BusError::AddressNack)?;
        let mut device = device.try_borrow_mut().map_err(|_| BusError::DeviceBusy)?;

        let mut segment: Option<Direction> = None;
        let mut result = Ok(());
        for op in operations.iter_mut() {
            let dir = match op {
                Operation::Write(_) => Direction::Write,
                Operation::Read(_) => Direction::Read,
            };
            if segment != Some(dir) {
                // START (first segment) or REPEATED START (direction change).
                if device.on_start(dir, now) == Ack::Nack {
                    result = Err(BusError::AddressNack);
                    break;
                }
                segment = Some(dir);
            }
            let r = match op {
                Operation::Write(data) => device.on_write(data, now),
                Operation::Read(buf) => device.on_read(buf, now),
            };
            if let Err(e) = r {
                result = Err(e.into());
                break;
            }
        }
        device.on_stop(now);
        result
    }
}
