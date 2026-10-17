//! Tilt demo: a tiny application-level MPU6050 reader, written only against
//! `embedded_hal::i2c::I2c`, reads a virtual MPU6050 tilted to known angles.
//!
//! Run with: `cargo run --example tilt`

use core::cell::RefCell;

use embedded_hal::i2c::I2c;
use vsensors::prelude::*;

/// What your firmware would contain: generic over any embedded-hal 1.0 bus.
struct TiltSensor<I> {
    i2c: I,
    address: u8,
}

impl<I: I2c> TiltSensor<I> {
    fn new(i2c: I, address: u8) -> Result<Self, I::Error> {
        let mut s = TiltSensor { i2c, address };
        let mut id = [0];
        s.i2c.write_read(address, &[0x75], &mut id)?; // WHO_AM_I
        assert_eq!(id[0], 0x68, "not an MPU6050");
        s.i2c.write(address, &[0x6B, 0x00])?; // PWR_MGMT_1: wake up
        Ok(s)
    }

    /// Tilt about the Y axis in degrees, from one 6-byte accelerometer burst.
    fn tilt_deg(&mut self) -> Result<f32, I::Error> {
        let mut raw = [0u8; 6];
        self.i2c.write_read(self.address, &[0x3B], &mut raw)?;
        let ax = f32::from(i16::from_be_bytes([raw[0], raw[1]]));
        let az = f32::from(i16::from_be_bytes([raw[4], raw[5]]));
        Ok(ax.atan2(az).to_degrees())
    }
}

fn main() {
    let imu = RefCell::new(Mpu6050::with_imu(Imu::level()));
    let bus = VirtualI2cBus::new().with_device(Mpu6050::DEFAULT_ADDRESS, &imu);
    // The application owns the bus, as it would own a real HAL's I2C.
    let mut sensor = TiltSensor::new(bus, Mpu6050::DEFAULT_ADDRESS).expect("init");

    println!("set tilt  -> measured tilt");
    for set in [0.0f32, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0, -45.0] {
        // The test side changes the physics while the app keeps the bus.
        imu.borrow_mut().set_imu(Imu::tilted_deg(set));
        let measured = sensor.tilt_deg().expect("read");
        println!("{set:>7.1}°  -> {measured:>7.2}°");
        assert!((measured - set).abs() < 0.1, "tilt mismatch");
    }
    println!("ok: measured tilt matches within 0.1°");
}
