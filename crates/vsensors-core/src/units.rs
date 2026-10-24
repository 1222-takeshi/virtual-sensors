//! Physical quantities fed into device models.

/// Standard gravity, m/s².
pub const STANDARD_GRAVITY: f32 = 9.806_65;

/// The state an inertial measurement unit senses: specific force
/// (what an accelerometer measures — `+g` pointing *up* when at rest),
/// angular rate and die temperature.
///
/// Axes are the sensor's own axes as printed on the chip/board.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Imu {
    /// Specific force in m/s² along X, Y, Z.
    pub accel_mps2: [f32; 3],
    /// Angular rate in rad/s about X, Y, Z.
    pub gyro_radps: [f32; 3],
    /// Temperature in °C.
    pub temp_c: f32,
}

impl Imu {
    /// Lying flat and still: `+1 g` on Z, no rotation, 25 °C.
    pub const fn level() -> Self {
        Imu {
            accel_mps2: [0.0, 0.0, STANDARD_GRAVITY],
            gyro_radps: [0.0; 3],
            temp_c: 25.0,
        }
    }

    /// At rest, rotated about the sensor's Y axis so that its +X axis points
    /// `angle_deg` above the horizon: accel = `[g·sin θ, 0, g·cos θ]`.
    ///
    /// The tilt can be recovered as `atan2(ax, az)`.
    pub fn tilted_deg(angle_deg: f32) -> Self {
        let (s, c) = sin_cos_deg(angle_deg);
        Imu::level().with_accel_mps2([STANDARD_GRAVITY * s, 0.0, STANDARD_GRAVITY * c])
    }

    /// At rest, rotated about the sensor's X axis so that its +Y axis points
    /// `angle_deg` above the horizon: accel = `[0, g·sin θ, g·cos θ]`.
    pub fn tilted_about_x_deg(angle_deg: f32) -> Self {
        let (s, c) = sin_cos_deg(angle_deg);
        Imu::level().with_accel_mps2([0.0, STANDARD_GRAVITY * s, STANDARD_GRAVITY * c])
    }

    /// Replaces the specific force (m/s²).
    pub const fn with_accel_mps2(mut self, accel: [f32; 3]) -> Self {
        self.accel_mps2 = accel;
        self
    }

    /// Replaces the specific force, given in units of g.
    pub fn with_accel_g(self, accel_g: [f32; 3]) -> Self {
        self.with_accel_mps2(accel_g.map(|a| a * STANDARD_GRAVITY))
    }

    /// Replaces the angular rate (rad/s).
    pub const fn with_gyro_radps(mut self, gyro: [f32; 3]) -> Self {
        self.gyro_radps = gyro;
        self
    }

    /// Replaces the angular rate, given in degrees per second.
    pub fn with_gyro_dps(self, gyro_dps: [f32; 3]) -> Self {
        self.with_gyro_radps(gyro_dps.map(|d| d.to_radians()))
    }

    /// Replaces the temperature (°C).
    pub const fn with_temp_c(mut self, temp_c: f32) -> Self {
        self.temp_c = temp_c;
        self
    }

    /// Angular rate in degrees per second.
    pub fn gyro_dps(&self) -> [f32; 3] {
        self.gyro_radps.map(|r| r.to_degrees())
    }
}

impl Default for Imu {
    fn default() -> Self {
        Imu::level()
    }
}

fn sin_cos_deg(deg: f32) -> (f32, f32) {
    let r = deg.to_radians();
    (libm::sinf(r), libm::cosf(r))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tilt_recovers_angle() {
        for deg in [-90.0f32, -30.0, 0.0, 15.0, 45.0, 89.0] {
            let a = Imu::tilted_deg(deg).accel_mps2;
            let back = libm::atan2f(a[0], a[2]).to_degrees();
            assert!((back - deg).abs() < 1e-3, "{deg} -> {back}");
        }
    }

    #[test]
    fn gyro_unit_round_trip() {
        let imu = Imu::level().with_gyro_dps([90.0, -45.0, 0.0]);
        let d = imu.gyro_dps();
        assert!((d[0] - 90.0).abs() < 1e-4 && (d[1] + 45.0).abs() < 1e-4);
    }
}
