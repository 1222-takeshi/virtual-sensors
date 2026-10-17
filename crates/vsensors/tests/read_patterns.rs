//! M0 acceptance: the accelerometer reads the same whether a driver uses a
//! 6-byte burst, a 14-byte burst, or six single-byte reads.

use core::cell::RefCell;

use embedded_hal::i2c::{I2c, Operation};
use vsensors::prelude::*;

const A: u8 = Mpu6050::DEFAULT_ADDRESS;

fn bus_with(imu: &RefCell<Mpu6050>) -> VirtualI2cBus<'_> {
    let mut bus = VirtualI2cBus::new().with_device(A, imu);
    bus.write(A, &[0x6B, 0x00]).unwrap(); // wake
    bus
}

fn accel(raw: &[u8]) -> [i16; 3] {
    core::array::from_fn(|i| i16::from_be_bytes([raw[2 * i], raw[2 * i + 1]]))
}

fn sample() -> Imu {
    Imu::tilted_deg(45.0).with_accel_mps2({
        let a = Imu::tilted_deg(45.0).accel_mps2;
        [a[0], -3.0, a[2]] // give Y a non-zero, negative value too
    })
}

#[test]
fn six_byte_burst_fourteen_byte_burst_and_single_bytes_agree() {
    let imu = RefCell::new(Mpu6050::with_imu(sample()));
    let mut bus = bus_with(&imu);

    let mut six = [0u8; 6];
    bus.write_read(A, &[0x3B], &mut six).unwrap();

    let mut fourteen = [0u8; 14];
    bus.write_read(A, &[0x3B], &mut fourteen).unwrap();

    let mut singles = [0u8; 6];
    for (i, b) in singles.iter_mut().enumerate() {
        bus.write_read(A, &[0x3B + i as u8], core::slice::from_mut(b))
            .unwrap();
    }

    // Separate write (STOP) then read: pointer kept across STOP.
    let mut split = [0u8; 6];
    bus.write(A, &[0x3B]).unwrap();
    bus.read(A, &mut split).unwrap();

    // Explicit transaction with two read operations in one segment.
    let (mut lo, mut hi) = ([0u8; 2], [0u8; 4]);
    bus.transaction(
        A,
        &mut [
            Operation::Write(&[0x3B]),
            Operation::Read(&mut lo),
            Operation::Read(&mut hi),
        ],
    )
    .unwrap();
    let mut chunked = [0u8; 6];
    chunked[..2].copy_from_slice(&lo);
    chunked[2..].copy_from_slice(&hi);

    let expected = accel(&six);
    assert_eq!(accel(&fourteen[..6]), expected);
    assert_eq!(accel(&singles), expected);
    assert_eq!(accel(&split), expected);
    assert_eq!(accel(&chunked), expected);

    // And the value is what the datasheet scale says (±2 g, 16384 LSB/g).
    let g = vsensors::units::STANDARD_GRAVITY;
    let want = sample()
        .accel_mps2
        .map(|a| (a / g * 16384.0).round() as i16);
    assert_eq!(expected, want);
}

#[test]
fn fourteen_byte_burst_layout_is_accel_temp_gyro() {
    let imu = RefCell::new(Mpu6050::with_imu(
        Imu::level()
            .with_gyro_dps([10.0, 20.0, -30.0])
            .with_temp_c(25.0),
    ));
    let mut bus = bus_with(&imu);
    let mut raw = [0u8; 14];
    bus.write_read(A, &[0x3B], &mut raw).unwrap();
    let w: [i16; 7] = core::array::from_fn(|i| i16::from_be_bytes([raw[2 * i], raw[2 * i + 1]]));
    assert_eq!(w[..3], [0, 0, 16384]);
    let temp_c = f32::from(w[3]) / 340.0 + 36.53;
    assert!((temp_c - 25.0).abs() < 0.01);
    assert_eq!(w[4..], [1310, 2620, -3930]);
}

#[test]
fn time_varying_stimulus_follows_the_virtual_clock() {
    let clock = SimClock::new();
    // Tilt grows 10°/s.
    let imu = RefCell::new(Mpu6050::new(from_fn(|t: SimInstant| {
        Imu::tilted_deg(10.0 * t.as_secs_f32())
    })));
    let mut bus = VirtualI2cBus::new().with_clock(&clock).with_device(A, &imu);
    bus.write(A, &[0x6B, 0x00]).unwrap();
    let mut tilt = || {
        let mut raw = [0u8; 6];
        bus.write_read(A, &[0x3B], &mut raw).unwrap();
        let a = accel(&raw);
        f32::from(a[0]).atan2(f32::from(a[2])).to_degrees()
    };
    assert!(tilt().abs() < 0.1);
    clock.advance_ms(4_500);
    assert!((tilt() - 45.0).abs() < 0.1);
}
