//! M0 acceptance: the accelerometer reads the same whether a driver uses a
//! 6-byte burst, a 14-byte burst, or six single-byte reads.
//!
//! The constant-input tests check that the read patterns agree. The
//! time-varying tests below check *coherence*: every byte of one burst comes
//! from a single sample, even when the physical input keeps changing between
//! transactions, while separate single-byte transactions may mix samples, as
//! on the real chip. The model refreshes its data registers at the START of a
//! transaction, never during a burst (see the `vsensors_devices::mpu6050`
//! docs). Refresh at a REPEATED START is deliberately not tested: it changes
//! in M1.

use core::cell::{Cell, RefCell};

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

// ---------------------------------------------------------------------------
// Time-varying input: coherence of bursts, tearing of single-byte reads.
// ---------------------------------------------------------------------------

/// Raw register words `[AX, AY, AZ, TEMP, GX, GY, GZ]` for ramp step `k`.
///
/// `AX` steps `0x00FF -> 0x0101 -> 0x0103 ...`, so between step 0 and step 1
/// both its high and its low byte change, and a torn read is visible.
fn ramp_words(k: u32) -> [i16; 7] {
    let k = k as i16;
    [
        0x00FF + 2 * k,
        -1000 - 3 * k,
        16000 - 5 * k,
        100 + k,
        10 + k,
        -10 - k,
        1000 + 7 * k,
    ]
}

/// The physical state that produces [`ramp_words`]`(k)` at the default full
/// scales (±2 g, ±250 °/s).
fn ramp_imu(k: u32) -> Imu {
    let w = ramp_words(k).map(f32::from);
    Imu::level()
        .with_accel_g([w[0] / 16384.0, w[1] / 16384.0, w[2] / 16384.0])
        .with_temp_c(w[3] / 340.0 + 36.53)
        .with_gyro_dps([w[4] / 131.0, w[5] / 131.0, w[6] / 131.0])
}

fn words<const K: usize>(raw: &[u8]) -> [i16; K] {
    core::array::from_fn(|i| i16::from_be_bytes([raw[2 * i], raw[2 * i + 1]]))
}

/// The ramp step a coherent burst starting at `ACCEL_XOUT_H` came from, or a
/// panic naming the torn words.
fn coherent_step(w: &[i16]) -> u32 {
    let k = (i32::from(w[0]) - 0x00FF) / 2;
    assert!(
        k >= 0 && i32::from(w[0]) == 0x00FF + 2 * k,
        "AX {:#06x} is not a ramp value: torn read {w:?}",
        w[0]
    );
    let k = k as u32;
    assert_eq!(
        w,
        &ramp_words(k)[..w.len()],
        "torn burst (AX says step {k})"
    );
    k
}

const MS: u64 = 1_000_000;

#[test]
fn ramp_stimulus_round_trips_to_exact_register_words() {
    for k in [0, 1, 2, 50, 1000] {
        let imu = RefCell::new(Mpu6050::with_imu(ramp_imu(k)));
        let mut bus = bus_with(&imu);
        let mut raw = [0u8; 14];
        bus.write_read(A, &[0x3B], &mut raw).unwrap();
        assert_eq!(words::<7>(&raw), ramp_words(k));
    }
}

#[test]
fn bursts_come_from_one_instant_while_the_clock_advances() {
    let clock = SimClock::new();
    // Ramp step = whole milliseconds of virtual time.
    let imu = RefCell::new(Mpu6050::new(from_fn(|t: SimInstant| {
        ramp_imu((t.as_nanos() / MS) as u32)
    })));
    let mut bus = VirtualI2cBus::new().with_clock(&clock).with_device(A, &imu);
    bus.write(A, &[0x6B, 0x00]).unwrap();

    for step in 0..20u32 {
        assert_eq!(clock.now().as_nanos() / MS, u64::from(step));

        let mut six = [0u8; 6];
        bus.write_read(A, &[0x3B], &mut six).unwrap();
        assert_eq!(coherent_step(&words::<3>(&six)), step);

        let mut fourteen = [0u8; 14];
        bus.write_read(A, &[0x3B], &mut fourteen).unwrap();
        assert_eq!(coherent_step(&words::<7>(&fourteen)), step);

        // Pointer set, STOP, the clock crosses into the next step, then a
        // separate read: the data is from the time of the read (the chip
        // keeps updating while the bus is idle), still coherent.
        bus.write(A, &[0x3B]).unwrap();
        clock.advance_ms(1);
        let mut split = [0u8; 14];
        bus.read(A, &mut split).unwrap();
        assert_eq!(coherent_step(&words::<7>(&split)), step + 1);
    }
}

#[test]
fn burst_reads_never_mix_samples_even_if_every_sample_differs() {
    // A stimulus whose value changes on *every* call, independent of time:
    // any model that re-samples during a burst (for example once per byte)
    // produces a torn burst here, even though the clock never moves.
    let calls = Cell::new(0u32);
    let imu = RefCell::new(Mpu6050::new(from_fn(|_t: SimInstant| {
        let k = calls.get();
        calls.set(k + 1);
        ramp_imu(k)
    })));
    let mut bus = VirtualI2cBus::new().with_device(A, &imu);
    bus.write(A, &[0x6B, 0x00]).unwrap();

    let mut last = None;
    for _ in 0..10 {
        let mut six = [0u8; 6];
        bus.write_read(A, &[0x3B], &mut six).unwrap();
        let k6 = coherent_step(&words::<3>(&six));

        let mut fourteen = [0u8; 14];
        bus.write_read(A, &[0x3B], &mut fourteen).unwrap();
        let k14 = coherent_step(&words::<7>(&fourteen));

        let (mut lo, mut hi) = ([0u8; 4], [0u8; 10]);
        bus.transaction(
            A,
            &mut [
                Operation::Write(&[0x3B]),
                Operation::Read(&mut lo),
                Operation::Read(&mut hi),
            ],
        )
        .unwrap();
        let mut chunked = [0u8; 14];
        chunked[..4].copy_from_slice(&lo);
        chunked[4..].copy_from_slice(&hi);
        let kc = coherent_step(&words::<7>(&chunked));

        // The input really does change between transactions.
        assert!(last < Some(k6) && k6 < k14 && k14 < kc);
        last = Some(kc);
    }
    assert!(calls.get() >= 30);
}

#[test]
fn single_byte_reads_across_a_sample_update_can_tear() {
    // Documented, hardware-like behavior: separate transactions may see
    // different samples, so reading the high and low byte of one axis in two
    // transactions can combine bytes from two samples. Drivers must use a
    // burst read for multi-byte values (Register Map rev. 4.0, §4.17-4.19).
    let clock = SimClock::new();
    let imu = RefCell::new(Mpu6050::new(from_fn(|t: SimInstant| {
        ramp_imu((t.as_nanos() / MS) as u32)
    })));
    let mut bus = VirtualI2cBus::new().with_clock(&clock).with_device(A, &imu);
    bus.write(A, &[0x6B, 0x00]).unwrap();

    let (mut hi, mut lo) = ([0u8], [0u8]);
    bus.write_read(A, &[0x3B], &mut hi).unwrap(); // step 0: AX = 0x00FF
    clock.advance_ms(1);
    bus.write_read(A, &[0x3C], &mut lo).unwrap(); // step 1: AX = 0x0101
    let torn = i16::from_be_bytes([hi[0], lo[0]]);
    assert_eq!(torn, 0x0001);
    assert_ne!(torn, ramp_words(0)[0]);
    assert_ne!(torn, ramp_words(1)[0]);

    // Without a sample update in between, single bytes agree with a burst.
    let mut singles = [0u8; 6];
    for (i, b) in singles.iter_mut().enumerate() {
        bus.write_read(A, &[0x3B + i as u8], core::slice::from_mut(b))
            .unwrap();
    }
    assert_eq!(coherent_step(&words::<3>(&singles)), 1);
}
