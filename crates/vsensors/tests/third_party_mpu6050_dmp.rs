//! A third-party embedded-hal 1.0 driver (`mpu6050-dmp`), used unmodified
//! against the virtual MPU6050. This driver reads the accelerometer and gyro
//! with 6-byte bursts and `motion6` with a 14-byte burst.

use core::cell::RefCell;

use mpu6050_dmp::{
    accel::AccelFullScale, address::Address, gyro::GyroFullScale, sensor::Mpu6050 as Driver,
};
use vsensors::prelude::*;

#[test]
fn reads_physical_values_through_unmodified_driver() {
    let clock = SimClock::new();
    let model = RefCell::new(Mpu6050::with_imu(
        Imu::tilted_deg(30.0)
            .with_gyro_dps([10.0, -20.0, 45.0])
            .with_temp_c(28.0),
    ));
    let bus = VirtualI2cBus::new()
        .with_clock(&clock)
        .with_device(Mpu6050::DEFAULT_ADDRESS, &model);

    let mut drv = Driver::new(bus, Address::default()).expect("init (disable_sleep)");
    assert!(!model.borrow().is_sleeping(), "driver woke the device");

    let a = drv.accel().unwrap().scaled(AccelFullScale::G2);
    assert!((a.x() - 0.5).abs() < 1e-3, "ax = {}", a.x());
    assert!(a.y().abs() < 1e-3);
    assert!((a.z() - 0.866).abs() < 1e-3, "az = {}", a.z());

    let g = drv.gyro().unwrap().scaled(GyroFullScale::Deg250);
    assert!(
        (g.x() - 10.0).abs() < 0.01 && (g.y() + 20.0).abs() < 0.01 && (g.z() - 45.0).abs() < 0.01
    );

    let t = drv.temperature().unwrap().celsius();
    assert!((t - 28.0).abs() < 0.01, "temp = {t}");

    // 14-byte burst gives the same accel as the 6-byte burst.
    let (a14, _) = drv.motion6().unwrap();
    assert_eq!(a14, drv.accel().unwrap());

    // Range change is written to ACCEL_CONFIG and honoured by the model.
    drv.set_accel_full_scale(AccelFullScale::G8).unwrap();
    let a8 = drv.accel().unwrap();
    assert_eq!(a8.x(), 2048); // 0.5 g at 4096 LSB/g
    assert!((a8.scaled(AccelFullScale::G8).x() - 0.5).abs() < 1e-3);

    // Soft reset puts the model back to sleep; the 200 ms wait is virtual.
    let mut delay = clock.delay();
    drv.reset(&mut delay).unwrap();
    assert!(model.borrow().is_sleeping());
    assert_eq!(clock.now().as_nanos(), 200_000_000);
}
