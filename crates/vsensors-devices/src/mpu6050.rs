//! InvenSense MPU-6050 6-axis IMU (basic model).
//!
//! Register numbers and scale factors follow the MPU-6000/MPU-6050 Register
//! Map and Descriptions (rev. 4.0) and Product Specification (rev. 3.1);
//! section numbers in these docs refer to those revisions.
//!
//! # Modeled
//! * Registers 0x00..=0x75 in a 128-byte register file with an
//!   auto-incrementing pointer, so any start register / burst length works
//!   (6-byte accel burst, 14-byte accel+temp+gyro burst, single bytes, ...).
//! * `WHO_AM_I` (0x75) reads `0x68`; data registers and `WHO_AM_I` are
//!   read-only.
//! * `PWR_MGMT_1` (0x6B): resets to `0x40` (SLEEP). While SLEEP is set the
//!   data registers are frozen. `DEVICE_RESET` (bit 7) restores all register
//!   defaults and clears itself.
//! * `ACCEL_CONFIG.AFS_SEL` (±2/4/8/16 g → 16384/8192/4096/2048 LSB/g) and
//!   `GYRO_CONFIG.FS_SEL` (±250/500/1000/2000 °/s → 131/65.5/32.8/16.4
//!   LSB/(°/s)). Values are rounded and saturate at the `i16` limits.
//! * `TEMP_OUT = (T[°C] − 36.53) × 340`.
//! * Data registers are refreshed from the stimulus at the START of each
//!   transaction addressed to the device (while awake), so all bytes of one
//!   burst come from the same sample.
//!
//! # Model assumptions
//! The Product Specification (rev. 3.1, §9.3) does not specify these; the
//! model chooses:
//! * The register pointer is kept across STOP (write the register address,
//!   STOP, then read in a separate transaction).
//! * The pointer wraps from 0x7F to 0x00 at the end of the 128-byte register
//!   file. Registers the datasheet does not define are plain read/write
//!   storage that resets to 0.
//! * Data registers are refreshed at every START, including a REPEATED START.
//!   Separate single-byte transactions can therefore see different samples
//!   and tear, as on the real chip. The refresh at a REPEATED START is not
//!   covered by tests; M1 changes it to latch only at the first START, as the
//!   datasheet describes.
//!
//! # Not modeled yet (planned for M1+)
//! Sample-rate / DLPF timing on the virtual clock, `INT_STATUS` data-ready
//! (`INT_STATUS` always reads 0, so a driver that polls `DATA_RDY` will wait
//! forever), FIFO, DMP, self-test, noise and bias, `PWR_MGMT_2` standby axes,
//! clock source selection, auxiliary I²C master.

use vsensors_core::register::{Access, RegisterFile};
use vsensors_core::target::{Ack, Direction, I2cTarget, TargetError};
use vsensors_core::time::SimInstant;
use vsensors_core::units::{Imu, STANDARD_GRAVITY};
use vsensors_stimulus::{Constant, Stimulus};

/// Register addresses.
pub mod reg {
    /// Sample rate divider.
    pub const SMPLRT_DIV: u8 = 0x19;
    /// DLPF / FSYNC configuration.
    pub const CONFIG: u8 = 0x1A;
    /// Gyroscope configuration (FS_SEL in bits 4:3).
    pub const GYRO_CONFIG: u8 = 0x1B;
    /// Accelerometer configuration (AFS_SEL in bits 4:3).
    pub const ACCEL_CONFIG: u8 = 0x1C;
    /// Interrupt enable.
    pub const INT_ENABLE: u8 = 0x38;
    /// Interrupt status.
    pub const INT_STATUS: u8 = 0x3A;
    /// First accelerometer data register (X high byte).
    pub const ACCEL_XOUT_H: u8 = 0x3B;
    /// Temperature high byte.
    pub const TEMP_OUT_H: u8 = 0x41;
    /// First gyroscope data register (X high byte).
    pub const GYRO_XOUT_H: u8 = 0x43;
    /// Last gyroscope data register (Z low byte).
    pub const GYRO_ZOUT_L: u8 = 0x48;
    /// User control.
    pub const USER_CTRL: u8 = 0x6A;
    /// Power management 1 (DEVICE_RESET bit 7, SLEEP bit 6).
    pub const PWR_MGMT_1: u8 = 0x6B;
    /// Power management 2.
    pub const PWR_MGMT_2: u8 = 0x6C;
    /// Identity register.
    pub const WHO_AM_I: u8 = 0x75;
}

const PWR_MGMT_1_DEVICE_RESET: u8 = 1 << 7;
const PWR_MGMT_1_SLEEP: u8 = 1 << 6;
const GYRO_LSB_PER_DPS: [f32; 4] = [131.0, 65.5, 32.8, 16.4];

/// MPU-6050 model driven by a [`Stimulus`] of [`Imu`] samples.
///
/// ```
/// use core::cell::RefCell;
/// use embedded_hal::i2c::I2c;
/// use vsensors_core::{units::Imu, VirtualI2cBus};
/// use vsensors_devices::Mpu6050;
///
/// let imu = RefCell::new(Mpu6050::with_imu(Imu::tilted_deg(30.0)));
/// let mut bus = VirtualI2cBus::new().with_device(Mpu6050::DEFAULT_ADDRESS, &imu);
///
/// bus.write(0x68, &[0x6B, 0x00]).unwrap(); // wake up
/// let mut raw = [0u8; 6];
/// bus.write_read(0x68, &[0x3B], &mut raw).unwrap();
/// let ax = i16::from_be_bytes([raw[0], raw[1]]);
/// assert_eq!(ax, 8192); // sin(30°) g at ±2 g full scale
/// ```
#[derive(Clone, Debug)]
pub struct Mpu6050<S = Constant<Imu>> {
    /// 0x00..=0x7F; the pointer wraps 0x7F -> 0x00 (model assumption).
    regs: RegisterFile<128>,
    stimulus: S,
    last_sample: Option<Imu>,
}

/// Address with AD0 low.
pub const DEFAULT_ADDRESS: u8 = 0x68;
/// Address with AD0 high.
pub const ALTERNATE_ADDRESS: u8 = 0x69;
/// Value of `WHO_AM_I`.
pub const WHO_AM_I_VALUE: u8 = 0x68;

impl Mpu6050<Constant<Imu>> {
    /// Address with AD0 low (same as [`DEFAULT_ADDRESS`]).
    pub const DEFAULT_ADDRESS: u8 = DEFAULT_ADDRESS;
    /// Address with AD0 high (same as [`ALTERNATE_ADDRESS`]).
    pub const ALTERNATE_ADDRESS: u8 = ALTERNATE_ADDRESS;

    /// A model whose physical state is the constant `imu` (change it later
    /// with [`set_imu`](Self::set_imu)).
    pub fn with_imu(imu: Imu) -> Self {
        Mpu6050::new(Constant(imu))
    }

    /// Replaces the constant physical state.
    pub fn set_imu(&mut self, imu: Imu) {
        self.stimulus.0 = imu;
    }

    /// The constant physical state.
    pub fn imu(&self) -> Imu {
        self.stimulus.0
    }
}

impl Default for Mpu6050<Constant<Imu>> {
    fn default() -> Self {
        Mpu6050::with_imu(Imu::level())
    }
}

impl<S> Mpu6050<S> {
    /// A model in its power-on state (asleep), driven by `stimulus`.
    pub fn new(stimulus: S) -> Self {
        Mpu6050 {
            regs: power_on_registers(),
            stimulus,
            last_sample: None,
        }
    }

    /// The stimulus.
    pub fn stimulus(&self) -> &S {
        &self.stimulus
    }

    /// The stimulus, mutably.
    pub fn stimulus_mut(&mut self) -> &mut S {
        &mut self.stimulus
    }

    /// `true` while `PWR_MGMT_1.SLEEP` is set.
    pub fn is_sleeping(&self) -> bool {
        self.regs.get(reg::PWR_MGMT_1) & PWR_MGMT_1_SLEEP != 0
    }

    /// The register file, for inspecting configuration written by a driver.
    pub fn registers(&self) -> &RegisterFile<128> {
        &self.regs
    }

    /// The last sample copied into the data registers, if any.
    pub fn last_sample(&self) -> Option<Imu> {
        self.last_sample
    }

    /// Accelerometer sensitivity selected by `ACCEL_CONFIG.AFS_SEL`, LSB/g.
    pub fn accel_lsb_per_g(&self) -> f32 {
        let afs = (self.regs.get(reg::ACCEL_CONFIG) >> 3) & 0b11;
        16384.0 / f32::from(1u8 << afs)
    }

    /// Gyroscope sensitivity selected by `GYRO_CONFIG.FS_SEL`, LSB/(°/s).
    pub fn gyro_lsb_per_dps(&self) -> f32 {
        let fs = (self.regs.get(reg::GYRO_CONFIG) >> 3) & 0b11;
        GYRO_LSB_PER_DPS[usize::from(fs)]
    }

    /// Writes `imu` into the data registers using the current full-scale
    /// settings (regardless of SLEEP).
    pub fn load_sample(&mut self, imu: Imu) {
        let a = self.accel_lsb_per_g() / STANDARD_GRAVITY;
        let g = self.gyro_lsb_per_dps();
        for axis in 0..3 {
            let off = 2 * axis as u8;
            self.regs
                .set_i16_be(reg::ACCEL_XOUT_H + off, to_raw(imu.accel_mps2[axis] * a));
            self.regs.set_i16_be(
                reg::GYRO_XOUT_H + off,
                to_raw(imu.gyro_radps[axis].to_degrees() * g),
            );
        }
        self.regs
            .set_i16_be(reg::TEMP_OUT_H, to_raw((imu.temp_c - 36.53) * 340.0));
        self.last_sample = Some(imu);
    }
}

impl<S: Stimulus<Imu>> Mpu6050<S> {
    /// Samples the stimulus at `now` and updates the data registers, unless
    /// the device is asleep. Called automatically at each START.
    pub fn refresh(&mut self, now: SimInstant) {
        if !self.is_sleeping() {
            let imu = self.stimulus.sample(now);
            self.load_sample(imu);
        }
    }
}

impl<S: Stimulus<Imu>> I2cTarget for Mpu6050<S> {
    fn on_start(&mut self, dir: Direction, now: SimInstant) -> Ack {
        if dir == Direction::Write {
            self.regs.begin_write();
        }
        self.refresh(now);
        Ack::Ack
    }

    fn on_write(&mut self, data: &[u8], _now: SimInstant) -> Result<(), TargetError> {
        let mut reset = false;
        self.regs.bus_write_with(data, |regs, r, value| {
            if r == reg::PWR_MGMT_1 && value & PWR_MGMT_1_DEVICE_RESET != 0 {
                let pointer = regs.pointer();
                *regs = power_on_registers();
                regs.set_pointer(pointer);
                reset = true;
            }
        });
        if reset {
            self.last_sample = None;
        }
        Ok(())
    }

    fn on_read(&mut self, buf: &mut [u8], _now: SimInstant) -> Result<(), TargetError> {
        self.regs.bus_read(buf);
        Ok(())
    }
}

fn power_on_registers() -> RegisterFile<128> {
    let mut r = RegisterFile::new()
        .with_access(reg::INT_STATUS..=reg::GYRO_ZOUT_L, Access::ReadOnly)
        .with_access(reg::WHO_AM_I..=reg::WHO_AM_I, Access::ReadOnly);
    r.set(reg::PWR_MGMT_1, PWR_MGMT_1_SLEEP);
    r.set(reg::WHO_AM_I, WHO_AM_I_VALUE);
    r
}

fn to_raw(x: f32) -> i16 {
    // Round half away from zero; `as` saturates (and maps NaN to 0).
    let r = if x >= 0.0 { x + 0.5 } else { x - 0.5 };
    r as i16
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;
    use embedded_hal::i2c::I2c;
    use vsensors_core::VirtualI2cBus;

    const A: u8 = 0x68;

    fn read_i16s<const K: usize>(bus: &mut impl I2c, start: u8) -> [i16; K] {
        let mut raw = [0u8; 28];
        bus.write_read(A, &[start], &mut raw[..2 * K]).unwrap();
        core::array::from_fn(|i| i16::from_be_bytes([raw[2 * i], raw[2 * i + 1]]))
    }

    #[test]
    fn who_am_i_and_power_on_sleep() {
        let dev = RefCell::new(Mpu6050::default());
        let mut bus = VirtualI2cBus::new().with_device(A, &dev);
        let mut id = [0];
        bus.write_read(A, &[reg::WHO_AM_I], &mut id).unwrap();
        assert_eq!(id[0], 0x68);
        assert!(dev.borrow().is_sleeping());
        // WHO_AM_I is read-only.
        bus.write(A, &[reg::WHO_AM_I, 0x00]).unwrap();
        bus.write_read(A, &[reg::WHO_AM_I], &mut id).unwrap();
        assert_eq!(id[0], 0x68);
    }

    #[test]
    fn data_frozen_while_asleep() {
        let dev = RefCell::new(Mpu6050::with_imu(Imu::tilted_deg(90.0)));
        let mut bus = VirtualI2cBus::new().with_device(A, &dev);
        assert_eq!(read_i16s::<3>(&mut bus, reg::ACCEL_XOUT_H), [0, 0, 0]);
        bus.write(A, &[reg::PWR_MGMT_1, 0x00]).unwrap();
        assert_eq!(read_i16s::<1>(&mut bus, reg::ACCEL_XOUT_H), [16384]);
        // Back to sleep: the last sample stays.
        bus.write(A, &[reg::PWR_MGMT_1, PWR_MGMT_1_SLEEP]).unwrap();
        dev.borrow_mut().set_imu(Imu::tilted_deg(-90.0));
        assert_eq!(read_i16s::<1>(&mut bus, reg::ACCEL_XOUT_H), [16384]);
    }

    #[test]
    fn physical_values_use_datasheet_scales() {
        let imu = Imu::level()
            .with_accel_g([0.5, -1.0, 2.5])
            .with_gyro_dps([100.0, -250.0, 1.0])
            .with_temp_c(36.53 + 1.0);
        let dev = RefCell::new(Mpu6050::with_imu(imu));
        let mut bus = VirtualI2cBus::new().with_device(A, &dev);
        bus.write(A, &[reg::PWR_MGMT_1, 0x00]).unwrap();
        // ±2 g: 2.5 g saturates.
        assert_eq!(
            read_i16s::<7>(&mut bus, reg::ACCEL_XOUT_H),
            [8192, -16384, 32767, 340, 13100, -32750, 131]
        );
        // ±4 g, ±2000 °/s.
        bus.write(A, &[reg::GYRO_CONFIG, 3 << 3, 1 << 3]).unwrap();
        assert_eq!(
            read_i16s::<7>(&mut bus, reg::ACCEL_XOUT_H),
            [4096, -8192, 20480, 340, 1640, -4100, 16]
        );
    }

    #[test]
    fn device_reset_restores_defaults() {
        let dev = RefCell::new(Mpu6050::default());
        let mut bus = VirtualI2cBus::new().with_device(A, &dev);
        bus.write(A, &[reg::ACCEL_CONFIG, 0x18]).unwrap();
        bus.write(A, &[reg::PWR_MGMT_1, 0x00]).unwrap();
        assert!(!dev.borrow().is_sleeping());
        bus.write(A, &[reg::PWR_MGMT_1, PWR_MGMT_1_DEVICE_RESET])
            .unwrap();
        let d = dev.borrow();
        assert!(d.is_sleeping());
        assert_eq!(d.registers().get(reg::PWR_MGMT_1), 0x40);
        assert_eq!(d.registers().get(reg::ACCEL_CONFIG), 0);
        assert_eq!(d.registers().get(reg::ACCEL_XOUT_H), 0);
    }

    #[test]
    fn pointer_survives_stop_for_separate_write_then_read() {
        let dev = RefCell::new(Mpu6050::with_imu(Imu::tilted_deg(90.0)));
        let mut bus = VirtualI2cBus::new().with_device(A, &dev);
        bus.write(A, &[reg::PWR_MGMT_1, 0x00]).unwrap();
        bus.write(A, &[reg::ACCEL_XOUT_H]).unwrap(); // STOP here
        let mut raw = [0u8; 2];
        bus.read(A, &mut raw).unwrap();
        assert_eq!(i16::from_be_bytes(raw), 16384);
    }

    #[test]
    fn rounding_and_saturation() {
        assert_eq!(to_raw(0.49), 0);
        assert_eq!(to_raw(0.5), 1);
        assert_eq!(to_raw(-0.5), -1);
        assert_eq!(to_raw(1e9), i16::MAX);
        assert_eq!(to_raw(-1e9), i16::MIN);
        assert_eq!(to_raw(f32::NAN), 0);
    }
}
