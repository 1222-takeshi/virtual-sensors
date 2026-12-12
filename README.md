# vsensors — virtual sensors for embedded-hal

Japanese: [docs/README.ja.md](docs/README.ja.md)

**Test your embedded Rust drivers against sensors that behave like the real chips — in `cargo test`, with no hardware attached.**

> Register-level, behavior-accurate models of real sensors, so you can test embedded-hal 1.0 drivers and firmware logic on your laptop — no hardware required.

`vsensors` provides a virtual I²C bus that implements `embedded_hal::i2c::I2c` (1.0),
and device models that answer at the register level like the real chips:
auto-incrementing register pointers, read-only and config registers, sleep/reset
behavior. Where a datasheet leaves bus behavior unspecified, each model documents the
assumption it makes (see [Device fidelity](#device-fidelity)).

You feed them **physical quantities** — acceleration in m/s², angular rate in °/s or
rad/s, temperature in °C, a tilt angle, or a function of virtual time — and they
produce the raw register values your driver reads.

| Tool | What it checks |
|---|---|
| [`embedded-hal-mock`](https://github.com/rust-embedded/embedded-hal-mock) | that your driver issues an exact, scripted sequence of bus transactions |
| [Renode](https://renode.io/) | your whole firmware binary on an emulated SoC |
| **vsensors** | that your driver gets the right answers from a device that *behaves* like the real one, however it chooses to talk to it |

With a scripted mock, switching a driver from one 14-byte burst to three 2-byte reads
breaks the test even though both are correct. With `vsensors` the device keeps state,
so both just work. Renode is the right tool for whole-firmware integration tests;
`vsensors` is a light crate for host-side unit and driver tests, with only two
external dependencies (`embedded-hal` and `libm`).

## Example

```rust
use core::cell::RefCell;
use embedded_hal::i2c::I2c;
use vsensors::prelude::*;

// A virtual MPU6050, tilted 30° about its Y axis.
let imu = RefCell::new(Mpu6050::with_imu(Imu::tilted_deg(30.0)));
let mut bus = VirtualI2cBus::new().with_device(Mpu6050::DEFAULT_ADDRESS, &imu);
// `bus` implements embedded_hal::i2c::I2c — hand it to any driver.

bus.write(0x68, &[0x6B, 0x00]).unwrap();           // PWR_MGMT_1: wake up
let mut raw = [0u8; 6];
bus.write_read(0x68, &[0x3B], &mut raw).unwrap();  // ACCEL_XOUT_H.., 6-byte burst
let ax = i16::from_be_bytes([raw[0], raw[1]]);
assert_eq!(ax, 8192);                               // sin(30°) g at ±2 g (16384 LSB/g)

// Change the physics while the driver keeps the bus.
imu.borrow_mut().set_imu(Imu::tilted_deg(0.0));
```

Run the tilt demo, which reads the virtual sensor at several angles through a small
driver written only against `embedded_hal::i2c::I2c`:

```console
$ cargo run --example tilt
set tilt  -> measured tilt
    0.0°  ->    0.00°
   15.0°  ->   15.00°
   ...
ok: measured tilt matches within 0.1°
```

Third-party drivers work unmodified: the test suite drives the virtual MPU6050 with
[`mpu6050-dmp`](https://crates.io/crates/mpu6050-dmp) (accel, gyro, temperature,
14-byte `motion6`, full-scale change, soft reset with a virtual 200 ms delay).

## Crates

| Crate | Contents | `no_std` |
|---|---|---|
| `vsensors-core` | `VirtualI2cBus`, `I2cTarget` trait, `RegisterFile`, `SimClock` / `VirtualDelay`, units | yes |
| `vsensors-stimulus` | `Stimulus` trait, `Constant`, `from_fn` | yes |
| `vsensors-devices` | device models (feature per device) | yes |
| `vsensors` | facade re-exporting all of the above, `prelude` | yes |

### Writing a device model

Implement `I2cTarget`; the bus handles the embedded-hal transaction contract
(START, segments of same-kind operations, REPEATED START on direction change, STOP,
address NACK for absent devices) and calls your hooks in bus order. `RegisterFile`
gives you the usual "first byte selects the register, then auto-increment" behavior
with per-register access rules (read-write, read-only, write-1-to-clear,
clear-on-read).

## Device fidelity

### MPU6050 (`mpu6050` feature, default)

| Modeled | Not yet modeled |
|---|---|
| Registers 0x00–0x75 (128-byte register file), pointer auto-increment from any start register and length (see assumptions below) | Sample-rate / DLPF timing on the virtual clock |
| `WHO_AM_I` = 0x68, read-only data registers | `INT_STATUS` data-ready (always 0, see below), interrupts |
| `PWR_MGMT_1`: power-on SLEEP (0x40), data frozen while asleep, `DEVICE_RESET` | FIFO, DMP, self-test |
| `ACCEL_CONFIG` ±2/4/8/16 g, `GYRO_CONFIG` ±250/500/1000/2000 °/s scales | Noise, bias, `PWR_MGMT_2` standby axes |
| Temperature `(T − 36.53) × 340`; rounding and `i16` saturation | Auxiliary I²C master |
| One coherent sample per transaction (refreshed at START) | |

**Model assumptions.** The MPU-6050 Product Specification (rev. 3.1, §9.3) describes
burst reads and writes within one transaction but does not specify the following;
the model chooses:

- The register pointer is kept across STOP, so a write of the register address
  followed by a separate read transaction reads from that address.
- The pointer wraps from 0x7F to 0x00 after the last register of the 128-byte
  register file. Registers the datasheet does not define (inside 0x00–0x7F) are
  plain read/write storage that resets to 0.
- Data registers are refreshed from the stimulus at every START (including a
  REPEATED START), which is never during a burst. Separate single-byte transactions
  may therefore see different samples and tear, as on the real chip: use burst
  reads for multi-byte values. The refresh at a REPEATED START is not covered by
  tests; M1 changes it to latch only at the first START of a transaction, as the
  datasheet describes.

**Data-ready is not modeled in M0.** `INT_STATUS` (0x3A) always reads 0, so
`DATA_RDY_INT` never sets. A driver that polls `DATA_RDY` before reading data will
wait forever on this model. Data-ready timing on the virtual clock is planned for M1.

## Minimum supported Rust version

All four crates (the three library crates `vsensors-core`, `vsensors-stimulus` and
`vsensors-devices`, and the `vsensors` facade) need Rust **1.81** or newer
(`rust-version` in `Cargo.toml`). The floor comes from `vsensors-core`, the only crate
that uses `core::error::Error`.

Running the full test suite needs **1.83**. The `vsensors` facade's tests use the
dev-dependency [`mpu6050-dmp`](https://crates.io/crates/mpu6050-dmp) 0.6.1, which needs
floating-point arithmetic in `const fn` (stable since 1.82) and `&mut` in `const fn`
(stable since 1.83). It declares no `rust-version`, so 1.83 was found by trying it.

The CI `msrv` job therefore builds all four crates on 1.81 and runs the tests of the
three library crates only; the `vsensors` facade's tests run on stable.

## Status

Early (pre-0.1, not yet on crates.io). Planned next: BME280, fault injection
(NACK, corrupted bytes, wrong chip ID), data-ready timing on the virtual clock,
conformance tests against more third-party drivers, CSV and ROS 2 bag (MCAP)
stimulus.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE) or <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT license ([LICENSE-MIT](LICENSE-MIT) or <http://opensource.org/licenses/MIT>)

at your option.

### Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.
