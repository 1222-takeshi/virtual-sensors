# Changelog

All notable changes to this project are documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/).

## [Unreleased]

### Added
- Cargo workspace: `vsensors-core`, `vsensors-stimulus`, `vsensors-devices`, `vsensors`.
- `VirtualI2cBus` implementing `embedded_hal::i2c::I2c` (1.0) with the documented
  transaction contract (segments, REPEATED START, STOP, address NACK).
- `I2cTarget` device-model trait, `RegisterFile` with pointer auto-increment and
  access rules, `SimClock` / `VirtualDelay` (`DelayNs`), `Imu` units.
- `Stimulus` trait with `Constant` and `from_fn`.
- Basic MPU6050 model (WHO_AM_I, PWR_MGMT_1 sleep/reset, accel/gyro full-scale,
  temperature, physical-value inputs).
- `tilt` example, bus-contract tests, read-pattern acceptance tests, and a
  conformance test with the third-party `mpu6050-dmp` driver.
- Read-pattern tests with a time-varying stimulus (burst coherence, single-byte
  tearing across a sample update).
- MSRV: `rust-version = "1.81"`.
- CI: fmt, clippy, tests, docs, `no_std` build for `thumbv6m-none-eabi`,
  `--no-default-features`, MSRV; `--locked` builds and SHA-pinned actions.
