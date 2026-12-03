use AS5600_Driver::{AS56Error, AS5600Driver, AS5600Interface};
use core::f32::consts::PI;

use crate::config::hardware::ENCODER_TICKS_PER_REVOLUTION;

pub struct Encoder<I2C> {
    as5600: AS5600Driver<I2C>,
    zero_offset: i16,
}

impl<I2C: embedded_hal::i2c::I2c> Encoder<I2C> {
    pub fn new(i2c: I2C) -> Self {
        let as5600 = AS5600Driver::new(i2c);
        Self {
            as5600,
            zero_offset: 0,
        }
    }

    /// set angle=zero to zero_angle
    pub fn calibrate(&mut self, zero_angle: u16) {
        self.zero_offset = zero_angle as i16;
    }

    /// unfiltered angle in radians, 0 is up, range is +-pi
    pub fn read_calibrated_angle_radians(&mut self) -> Result<f32, AS56Error<I2C::Error>> {
        self.as5600.read_angle().map(|a| {
            wrap_angle_signed_radians(
                (a as i16 - self.zero_offset) as f32
                    * (2.0 * PI / ENCODER_TICKS_PER_REVOLUTION as f32),
            )
        })
    }

    /// unfiltered angle in ticks, 0 unspecified, range is \[0, 4095\]
    pub fn read_uncalibrated_angle_ticks(&mut self) -> Result<u16, AS56Error<I2C::Error>> {
        self.as5600.read_raw_angle()
    }
}

pub const fn wrap_angle_signed_radians(angle: f32) -> f32 {
    let range = 2.0 * PI;
    let mut wrapped = angle % range;
    if wrapped >= range / 2.0 {
        wrapped -= range;
    } else if wrapped < -range / 2.0 {
        wrapped += range;
    }
    wrapped + 0.0
}
