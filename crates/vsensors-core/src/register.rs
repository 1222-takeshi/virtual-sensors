//! A register file with an auto-incrementing register pointer.

/// How a register reacts to bus accesses.
///
/// Model code using [`RegisterFile::get`]/[`RegisterFile::set`] is never
/// restricted; access rules only apply to [`RegisterFile::bus_write`] and
/// [`RegisterFile::bus_read`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Access {
    /// Readable and writable.
    #[default]
    ReadWrite,
    /// Bus writes are ignored (the pointer still advances).
    ReadOnly,
    /// Writing a 1 to a bit clears it; writing 0 leaves it unchanged.
    WriteOneToClear,
    /// Bus writes are ignored; a bus read returns the value and then clears it.
    ClearOnRead,
}

/// `SIZE` byte-wide registers plus the register pointer that most I²C sensors
/// use: the first byte written after START selects the register, further
/// written bytes go to consecutive registers, and reads return consecutive
/// registers starting at the pointer. The pointer wraps at `SIZE` and is kept
/// across STOP.
///
/// Device models call [`begin_write`](Self::begin_write) from
/// `I2cTarget::on_start(Direction::Write, ..)` and forward the data hooks to
/// [`bus_write`](Self::bus_write) / [`bus_read`](Self::bus_read).
#[derive(Clone, Debug)]
pub struct RegisterFile<const SIZE: usize> {
    values: [u8; SIZE],
    access: [Access; SIZE],
    pointer: usize,
    expect_pointer: bool,
}

impl<const SIZE: usize> Default for RegisterFile<SIZE> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const SIZE: usize> RegisterFile<SIZE> {
    const VALID: () = assert!(SIZE > 0 && SIZE <= 256, "RegisterFile SIZE must be 1..=256");

    /// All registers zero and [`Access::ReadWrite`], pointer at 0.
    pub const fn new() -> Self {
        #[allow(clippy::let_unit_value)]
        let () = Self::VALID;
        RegisterFile {
            values: [0; SIZE],
            access: [Access::ReadWrite; SIZE],
            pointer: 0,
            expect_pointer: false,
        }
    }

    /// Builder form of [`set_access`](Self::set_access) for a range of
    /// registers (inclusive).
    pub fn with_access(mut self, regs: core::ops::RangeInclusive<u8>, access: Access) -> Self {
        for r in regs {
            self.set_access(r, access);
        }
        self
    }

    /// Sets the bus access rule of register `reg`.
    pub fn set_access(&mut self, reg: u8, access: Access) {
        let i = Self::index(reg);
        self.access[i] = access;
    }

    /// The bus access rule of register `reg`.
    pub fn access(&self, reg: u8) -> Access {
        self.access[Self::index(reg)]
    }

    /// Value of `reg`, without side effects.
    pub fn get(&self, reg: u8) -> u8 {
        self.values[Self::index(reg)]
    }

    /// Sets `reg`, ignoring access rules (model side).
    pub fn set(&mut self, reg: u8, value: u8) {
        self.values[Self::index(reg)] = value;
    }

    /// Big-endian `i16` stored at `reg` (high byte) and `reg + 1` (low byte).
    pub fn get_i16_be(&self, reg: u8) -> i16 {
        i16::from_be_bytes([self.get(reg), self.get(reg.wrapping_add(1))])
    }

    /// Stores `value` big-endian at `reg` and `reg + 1` (model side).
    pub fn set_i16_be(&mut self, reg: u8, value: i16) {
        let [h, l] = value.to_be_bytes();
        self.set(reg, h);
        self.set(reg.wrapping_add(1), l);
    }

    /// Current register pointer.
    pub fn pointer(&self) -> u8 {
        self.pointer as u8
    }

    /// Moves the register pointer (model side).
    pub fn set_pointer(&mut self, reg: u8) {
        self.pointer = Self::index(reg);
    }

    /// Marks the start of a write segment: the next written byte selects the
    /// register.
    pub fn begin_write(&mut self) {
        self.expect_pointer = true;
    }

    /// Handles bytes written by the controller.
    pub fn bus_write(&mut self, data: &[u8]) {
        self.bus_write_with(data, |_, _, _| {});
    }

    /// Like [`bus_write`](Self::bus_write), and calls `hook(self, reg, value)`
    /// after each data byte that a writable register accepted (`value` is the
    /// byte as sent by the controller). Use it for side effects such as a
    /// soft-reset bit.
    pub fn bus_write_with<F>(&mut self, data: &[u8], mut hook: F)
    where
        F: FnMut(&mut Self, u8, u8),
    {
        let mut bytes = data.iter().copied();
        if self.expect_pointer {
            match bytes.next() {
                Some(p) => {
                    self.pointer = usize::from(p) % SIZE;
                    self.expect_pointer = false;
                }
                None => return,
            }
        }
        for byte in bytes {
            let i = self.pointer;
            let accepted = match self.access[i] {
                Access::ReadWrite => {
                    self.values[i] = byte;
                    true
                }
                Access::WriteOneToClear => {
                    self.values[i] &= !byte;
                    true
                }
                Access::ReadOnly | Access::ClearOnRead => false,
            };
            self.pointer = (i + 1) % SIZE;
            if accepted {
                hook(self, i as u8, byte);
            }
        }
    }

    /// Fills `buf` with consecutive registers starting at the pointer.
    pub fn bus_read(&mut self, buf: &mut [u8]) {
        for b in buf.iter_mut() {
            let i = self.pointer;
            *b = self.values[i];
            if self.access[i] == Access::ClearOnRead {
                self.values[i] = 0;
            }
            self.pointer = (i + 1) % SIZE;
        }
    }

    fn index(reg: u8) -> usize {
        usize::from(reg) % SIZE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pointer_then_auto_increment() {
        let mut r = RegisterFile::<8>::new();
        r.begin_write();
        r.bus_write(&[2, 0x11, 0x22, 0x33]);
        assert_eq!([r.get(2), r.get(3), r.get(4)], [0x11, 0x22, 0x33]);
        assert_eq!(r.pointer(), 5);
        r.begin_write();
        r.bus_write(&[3]);
        let mut b = [0; 2];
        r.bus_read(&mut b);
        assert_eq!(b, [0x22, 0x33]);
    }

    #[test]
    fn split_write_segment_is_contiguous() {
        let mut r = RegisterFile::<8>::new();
        r.begin_write();
        r.bus_write(&[1]);
        r.bus_write(&[0xA]);
        r.bus_write(&[0xB]);
        assert_eq!([r.get(1), r.get(2)], [0xA, 0xB]);
    }

    #[test]
    fn wraps_at_size() {
        let mut r = RegisterFile::<4>::new();
        r.begin_write();
        r.bus_write(&[3, 1, 2]);
        assert_eq!([r.get(3), r.get(0)], [1, 2]);
    }

    #[test]
    fn access_rules() {
        let mut r = RegisterFile::<4>::new()
            .with_access(0..=0, Access::ReadOnly)
            .with_access(1..=1, Access::WriteOneToClear)
            .with_access(2..=2, Access::ClearOnRead);
        r.set(0, 0x55);
        r.set(1, 0xFF);
        r.set(2, 0x80);
        let mut hooked = 0;
        r.begin_write();
        r.bus_write_with(&[0, 0xAA, 0x0F, 0x01], |_, _, _| hooked += 1);
        assert_eq!(r.get(0), 0x55, "read-only ignores writes");
        assert_eq!(r.get(1), 0xF0, "W1C clears written ones");
        assert_eq!(r.get(2), 0x80, "clear-on-read ignores writes");
        assert_eq!(hooked, 1);
        r.set_pointer(2);
        let mut b = [0; 1];
        r.bus_read(&mut b);
        assert_eq!(b[0], 0x80);
        assert_eq!(r.get(2), 0, "cleared by the read");
    }

    #[test]
    fn i16_helpers() {
        let mut r = RegisterFile::<4>::new();
        r.set_i16_be(1, -2);
        assert_eq!([r.get(1), r.get(2)], [0xFF, 0xFE]);
        assert_eq!(r.get_i16_be(1), -2);
    }
}
