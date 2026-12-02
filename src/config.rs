use tmc2209_uart::MicrostepResolution;

include!(concat!(env!("OUT_DIR"), "/params.rs"));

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

pub const STEPS_PER_REVOLUTION: usize = FULL_STEPS_PER_REVOLUTION * MICROSTEPS;
pub const REVOLUTIONS_PER_STEP: f32 = 1.0 / STEPS_PER_REVOLUTION as f32;
pub const METERS_PER_REVOLUTION: f32 = PULLEY_TEETH as f32 * BELT_PITCH_M;
pub const METERS_PER_STEP: f32 = METERS_PER_REVOLUTION * REVOLUTIONS_PER_STEP;
pub const STEPS_PER_METER: f32 = 1.0 / METERS_PER_STEP;
pub const FALL_ANGLE_RAD: f32 = FALL_ANGLE_DEG.to_radians();
pub const MAX_ACCEL_M_S2: f32 = MAX_ACCEL_STEP_S2 as f32 / STEPS_PER_METER;
