#[allow(dead_code)]
mod generated {
    include!(concat!(env!("OUT_DIR"), "/params.rs"));
}

pub mod physical {
    pub use super::generated::physical::*;

    pub const INTERTIA: f32 = LENGTH * LENGTH / 12.0 + OFFSET * OFFSET;
    pub const L_EFF_M: f32 = INTERTIA / OFFSET;
    pub const M_EFF: f32 = INTERTIA / (L_EFF_M * L_EFF_M);
}

pub mod calibration {
    pub use super::generated::calibration::*;
}

pub mod control {
    pub use super::generated::control::*;

    pub const FALL_ANGLE_RAD: f32 = FALL_ANGLE_DEG.to_radians();
    pub const HANDOVER_ANGLE_RAD: f32 = HANDOVER_ANGLE_DEG.to_radians();
}

pub mod hardware {
    use tmc2209_uart::MicrostepResolution;

    pub use super::generated::hardware::*;

    pub const MICROSTEP_RES: MicrostepResolution = match MICROSTEPS {
        1 => MicrostepResolution::M1,
        2 => MicrostepResolution::M2,
        4 => MicrostepResolution::M4,
        8 => MicrostepResolution::M8,
        16 => MicrostepResolution::M16,
        32 => MicrostepResolution::M32,
        64 => MicrostepResolution::M64,
        128 => MicrostepResolution::M128,
        256 => MicrostepResolution::M256,
        _ => panic!("unsupported microstep resolution in params.toml"),
    };

    pub const STEPS_PER_REVOLUTION: u32 = FULL_STEPS_PER_REVOLUTION * MICROSTEPS;
    pub const REVOLUTIONS_PER_STEP: f32 = 1.0 / STEPS_PER_REVOLUTION as f32;
    pub const METERS_PER_REVOLUTION: f32 = PULLEY_TEETH as f32 * BELT_PITCH_M;
    pub const METERS_PER_STEP: f32 = METERS_PER_REVOLUTION * REVOLUTIONS_PER_STEP;
    pub const STEPS_PER_METER: f32 = 1.0 / METERS_PER_STEP;
}

pub mod motion {
    pub use super::generated::motion::*;

    pub const MAX_ACCEL_STEPS_S2: i32 =
        (super::control::MAX_ACCEL_M_S2 * super::hardware::STEPS_PER_METER + 0.5) as i32;
}

pub mod logging {
    pub use super::generated::logging::*;
}

const _: () = assert!(control::cbf::X_LIMIT_M < hardware::RAIL_HALF_LENGTH_M);
const _: () = assert!(motion::MAX_ACCEL_STEPS_S2 > 0);
