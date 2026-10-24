//! The embedded-hal 1.0 `I2c::transaction` contract, as seen by a target.

use std::cell::RefCell;

use embedded_hal::i2c::{Error, ErrorKind, I2c, NoAcknowledgeSource, Operation};
use vsensors_core::{
    Ack, AttachError, BusError, Direction, I2cTarget, SimClock, SimInstant, TargetError,
    VirtualI2cBus,
};

#[derive(Debug, Clone, PartialEq)]
enum Ev {
    Start(Direction),
    Write(Vec<u8>),
    Read(usize),
    Stop,
}

/// Records every hook call; reads return 0xA0, 0xA1, ...
#[derive(Default)]
struct Recorder {
    events: Vec<Ev>,
    next: u8,
    nack_start: bool,
    nack_data: bool,
}

impl I2cTarget for Recorder {
    fn on_start(&mut self, dir: Direction, _: SimInstant) -> Ack {
        self.events.push(Ev::Start(dir));
        if self.nack_start {
            Ack::Nack
        } else {
            Ack::Ack
        }
    }
    fn on_write(&mut self, data: &[u8], _: SimInstant) -> Result<(), TargetError> {
        self.events.push(Ev::Write(data.to_vec()));
        if self.nack_data {
            Err(TargetError::DataNack)
        } else {
            Ok(())
        }
    }
    fn on_read(&mut self, buf: &mut [u8], _: SimInstant) -> Result<(), TargetError> {
        self.events.push(Ev::Read(buf.len()));
        for b in buf {
            *b = 0xA0 + self.next;
            self.next += 1;
        }
        Ok(())
    }
    fn on_stop(&mut self, _: SimInstant) {
        self.events.push(Ev::Stop);
    }
}

use Direction::{Read as R, Write as W};

#[test]
fn write_is_start_write_stop() {
    let dev = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    bus.write(0x20, &[1, 2]).unwrap();
    assert_eq!(
        dev.borrow().events,
        [Ev::Start(W), Ev::Write(vec![1, 2]), Ev::Stop]
    );
}

#[test]
fn read_is_start_read_stop() {
    let dev = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    let mut buf = [0; 3];
    bus.read(0x20, &mut buf).unwrap();
    assert_eq!(buf, [0xA0, 0xA1, 0xA2]);
    assert_eq!(dev.borrow().events, [Ev::Start(R), Ev::Read(3), Ev::Stop]);
}

#[test]
fn write_read_uses_repeated_start_without_stop() {
    let dev = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    let mut buf = [0; 2];
    bus.write_read(0x20, &[0x3B], &mut buf).unwrap();
    assert_eq!(
        dev.borrow().events,
        [
            Ev::Start(W),
            Ev::Write(vec![0x3B]),
            Ev::Start(R), // repeated start, no STOP before it
            Ev::Read(2),
            Ev::Stop
        ]
    );
}

#[test]
fn adjacent_operations_of_same_kind_share_one_segment() {
    let dev = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    let (mut a, mut b) = ([0; 1], [0; 2]);
    bus.transaction(
        0x20,
        &mut [
            Operation::Write(&[1]),
            Operation::Write(&[2, 3]),
            Operation::Read(&mut a),
            Operation::Read(&mut b),
            Operation::Write(&[4]),
        ],
    )
    .unwrap();
    assert_eq!(
        dev.borrow().events,
        [
            Ev::Start(W),
            Ev::Write(vec![1]),
            Ev::Write(vec![2, 3]),
            Ev::Start(R),
            Ev::Read(1),
            Ev::Read(2),
            Ev::Start(W),
            Ev::Write(vec![4]),
            Ev::Stop
        ]
    );
    assert_eq!((a, b), ([0xA0], [0xA1, 0xA2]));
}

#[test]
fn absent_address_is_address_nack() {
    let dev = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    let err = bus.write(0x21, &[0]).unwrap_err();
    assert_eq!(err, BusError::AddressNack);
    assert_eq!(
        err.kind(),
        ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)
    );
    assert!(dev.borrow().events.is_empty());
}

#[test]
fn target_address_nack_still_ends_with_stop() {
    let dev = RefCell::new(Recorder {
        nack_start: true,
        ..Default::default()
    });
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    let err = bus.write(0x20, &[0]).unwrap_err();
    assert_eq!(
        err.kind(),
        ErrorKind::NoAcknowledge(NoAcknowledgeSource::Address)
    );
    assert_eq!(dev.borrow().events, [Ev::Start(W), Ev::Stop]);
}

#[test]
fn data_nack_aborts_with_stop() {
    let dev = RefCell::new(Recorder {
        nack_data: true,
        ..Default::default()
    });
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    let mut buf = [0; 1];
    let err = bus.write_read(0x20, &[0], &mut buf).unwrap_err();
    assert_eq!(
        err.kind(),
        ErrorKind::NoAcknowledge(NoAcknowledgeSource::Data)
    );
    assert_eq!(
        dev.borrow().events,
        [Ev::Start(W), Ev::Write(vec![0]), Ev::Stop]
    );
}

#[test]
fn empty_transaction_touches_nothing() {
    let dev = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    bus.transaction(0x20, &mut []).unwrap();
    bus.transaction(0x55, &mut []).unwrap();
    assert!(dev.borrow().events.is_empty());
    assert_eq!(bus.transaction_count(), 2);
}

#[test]
fn zero_length_write_probes_the_address() {
    let dev = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    assert!(bus.write(0x20, &[]).is_ok());
    assert!(bus.write(0x21, &[]).is_err());
}

#[test]
fn routes_by_address() {
    let a = RefCell::new(Recorder::default());
    let b = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new()
        .with_device(0x10, &a)
        .with_device(0x11, &b);
    bus.write(0x11, &[9]).unwrap();
    assert!(a.borrow().events.is_empty());
    assert_eq!(b.borrow().events.len(), 3);
    assert!(bus.is_attached(0x10) && bus.is_attached(0x11) && !bus.is_attached(0x12));
    assert!(bus.detach(0x10));
    assert!(bus.write(0x10, &[0]).is_err());
}

#[test]
fn attach_errors() {
    let a = RefCell::new(Recorder::default());
    let b = RefCell::new(Recorder::default());
    let c = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::<2>::with_slots();
    assert_eq!(bus.attach(0x80, &a), Err(AttachError::InvalidAddress(0x80)));
    bus.attach(0x10, &a).unwrap();
    assert_eq!(bus.attach(0x10, &b), Err(AttachError::AddressInUse(0x10)));
    bus.attach(0x11, &b).unwrap();
    assert_eq!(bus.attach(0x12, &c), Err(AttachError::Full));
}

#[test]
fn borrowed_device_reports_busy_instead_of_panicking() {
    let dev = RefCell::new(Recorder::default());
    let mut bus = VirtualI2cBus::new().with_device(0x20, &dev);
    let _guard = dev.borrow_mut();
    let err = bus.write(0x20, &[0]).unwrap_err();
    assert_eq!(err, BusError::DeviceBusy);
    assert_eq!(err.kind(), ErrorKind::Other);
}

#[test]
fn models_see_the_virtual_clock() {
    struct Clocked(Vec<u64>);
    impl I2cTarget for Clocked {
        fn on_write(&mut self, _: &[u8], now: SimInstant) -> Result<(), TargetError> {
            self.0.push(now.as_nanos());
            Ok(())
        }
        fn on_read(&mut self, _: &mut [u8], _: SimInstant) -> Result<(), TargetError> {
            Ok(())
        }
    }
    let clock = SimClock::new();
    let dev = RefCell::new(Clocked(vec![]));
    let mut bus = VirtualI2cBus::new()
        .with_clock(&clock)
        .with_device(0x20, &dev);
    bus.write(0x20, &[0]).unwrap();
    let mut delay = clock.delay();
    embedded_hal::delay::DelayNs::delay_ms(&mut delay, 5);
    bus.write(0x20, &[0]).unwrap();
    assert_eq!(dev.borrow().0, [0, 5_000_000]);
}
