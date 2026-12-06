use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Duration as EmbassyDuration, Timer};
use esp_hal::{
    Async,
    delay::Delay,
    gpio::{Level, Output},
    peripherals::RMT,
    rmt::{Channel, PulseCode, Rmt, Tx},
    time::Rate,
};
use log::error;
use static_cell::StaticCell;

use crate::config::motion::{
    BLOCK_US, DIR_SETUP_DELAY_US, HIGH_TICKS, MAX_ACCEL_STEPS_S2, MAX_VELOCITY_STEPS_S,
    MIN_VELOCITY_STEPS_S, POSITION_DEADBAND_STEPS, STEP_GEN_TICK_HZ,
};
const MAX_STEPS_PER_BLOCK: usize = crate::config::motion::MAX_ACCEL_STEPS_S2 as usize;

#[derive(Clone, Copy, Debug)]
pub enum MotionCommand {
    Acceleration(i32),
    Velocity(i32),
    Position(i64),
    StopAndReset,
}

const fn initial_motion_command() -> MotionCommand {
    MotionCommand::Acceleration(0)
}
const fn initial_motion_state() -> MotionState {
    MotionState {
        position_steps: 0,
        velocity_steps_s: 0,
    }
}

static COMMAND: Watch<CriticalSectionRawMutex, MotionCommand, 4> =
    Watch::new_with(initial_motion_command());
static STEP_BUF: StaticCell<[PulseCode; MAX_STEPS_PER_BLOCK + 1]> = StaticCell::new();

#[derive(Clone, Copy, Debug, Default)]
pub struct MotionState {
    pub position_steps: i64,
    pub velocity_steps_s: i32,
}

static MOTION_STATE: Watch<CriticalSectionRawMutex, MotionState, 4> =
    Watch::new_with(initial_motion_state());

pub fn set_target_acceleration(accel_steps_per_s2: i32) {
    COMMAND
        .sender()
        .send(MotionCommand::Acceleration(accel_steps_per_s2));
}

pub fn set_target_velocity(velocity_steps_s: i32) {
    COMMAND
        .sender()
        .send(MotionCommand::Velocity(velocity_steps_s));
}

pub fn set_target_position(position_steps: i64) {
    COMMAND
        .sender()
        .send(MotionCommand::Position(position_steps));
}

pub fn motion_state() -> MotionState {
    MOTION_STATE.try_get().unwrap_or_default()
}

pub fn driver_forced_stop() {
    COMMAND.sender().send(MotionCommand::StopAndReset);
}

#[embassy_executor::task]
pub async fn step_task(mut channel: Channel<'static, Async, Tx>, mut dir: Output<'static>) {
    let buf = STEP_BUF.init([PulseCode::end_marker(); MAX_STEPS_PER_BLOCK + 1]);
    let mut motion = Motion::new(MAX_ACCEL_STEPS_S2);
    let state_sender = MOTION_STATE.sender();
    let mut last_dir_high = false;
    let delay = Delay::new();

    loop {
        let command = COMMAND.try_get().unwrap_or(initial_motion_command());
        motion.set_command(command);
        let n = motion.next_block(buf);

        let dir_high = motion.dir_high();
        if n > 0 && dir_high != last_dir_high {
            dir.set_level(if dir_high { Level::High } else { Level::Low });
            delay.delay_micros(DIR_SETUP_DELAY_US);
            last_dir_high = dir_high;
        }

        if n == 0 {
            Timer::after(EmbassyDuration::from_micros(BLOCK_US as u64)).await;
        } else if let Err(err) = channel.transmit(&buf[..=n]).await {
            error!("RMT step transmission failed: {:?}", err);
        }

        state_sender.send(MotionState {
            position_steps: motion.position(),
            velocity_steps_s: motion.velocity(),
        });
    }
}

fn isqrt_u64(value: u64) -> u64 {
    if value < 2 {
        return value;
    }

    let mut x = value;
    let mut y = x.div_ceil(2);
    while y < x {
        x = y;
        y = (x + value / x) / 2;
    }
    x
}

pub struct Motion {
    command: MotionCommand,
    velocity: i32,
    vel_accum: u32,
    max_accel: u32,
    step_accum: u32,
    last_dt_us: u32,
    dir_high: bool,
    period_v: u32,
    period_accum: u32,
    position: i64,
}

impl Motion {
    pub const fn new(max_accel_steps_per_s2: i32) -> Self {
        Self {
            command: MotionCommand::Acceleration(0),
            velocity: 0,
            vel_accum: 0,
            max_accel: max_accel_steps_per_s2.unsigned_abs(),
            step_accum: 0,
            last_dt_us: BLOCK_US,
            dir_high: false,
            period_v: 0,
            period_accum: 0,
            position: 0,
        }
    }

    pub fn set_command(&mut self, command: MotionCommand) {
        self.command = command;
    }

    pub fn velocity(&self) -> i32 {
        self.velocity
    }

    pub fn position(&self) -> i64 {
        self.position
    }

    pub fn dir_high(&self) -> bool {
        self.dir_high
    }

    fn update_velocity(&mut self, dt_us: u32) {
        match self.command {
            MotionCommand::Acceleration(accel) => self.update_velocity_accel(accel, dt_us),
            MotionCommand::Velocity(velocity) => self.update_velocity_toward(velocity, dt_us),
            MotionCommand::Position(position) => {
                let velocity = self.position_velocity_target(position);
                self.update_velocity_toward(velocity, dt_us);
            }
            MotionCommand::StopAndReset => {
                self.stop();
                self.position = 0;
            }
        }
    }

    fn stop(&mut self) {
        self.velocity = 0;
        self.vel_accum = 0;
        self.step_accum = 0;
        self.last_dt_us = BLOCK_US;
        self.period_v = 0;
        self.period_accum = 0;
    }

    fn update_velocity_accel(&mut self, accel_cmd: i32, dt_us: u32) {
        if accel_cmd == 0 {
            self.vel_accum = 0;
            return;
        }

        let accel = accel_cmd.clamp(-(self.max_accel as i32), self.max_accel as i32);
        let total = accel.unsigned_abs() as u64 * dt_us as u64 + self.vel_accum as u64;
        let dv = (total / 1_000_000) as i32;
        self.vel_accum = (total % 1_000_000) as u32;

        if dv == 0 {
            return;
        }

        let next = if accel > 0 {
            self.velocity.saturating_add(dv)
        } else {
            self.velocity.saturating_sub(dv)
        };

        let next = if self.velocity != 0 && next.signum() != self.velocity.signum() {
            0
        } else {
            next.clamp(-(MAX_VELOCITY_STEPS_S as i32), MAX_VELOCITY_STEPS_S as i32)
        };

        if next == 0 {
            self.step_accum = 0;
        }

        self.velocity = next;

        if self.velocity != 0 {
            self.dir_high = self.velocity > 0;
        }
    }

    fn update_velocity_toward(&mut self, target: i32, dt_us: u32) {
        let target = target.clamp(-(MAX_VELOCITY_STEPS_S as i32), MAX_VELOCITY_STEPS_S as i32);
        let target =
            if self.velocity != 0 && target != 0 && target.signum() != self.velocity.signum() {
                0
            } else {
                target
            };

        let total = self.max_accel as u64 * dt_us as u64 + self.vel_accum as u64;
        let max_dv = (total / 1_000_000) as i32;
        self.vel_accum = (total % 1_000_000) as u32;

        if max_dv == 0 {
            return;
        }

        let next = if self.velocity < target {
            self.velocity.saturating_add(max_dv).min(target)
        } else {
            self.velocity.saturating_sub(max_dv).max(target)
        };

        if next == target {
            self.vel_accum = 0;
        }

        if next == 0 {
            self.step_accum = 0;
        }

        self.velocity = next;

        if self.velocity != 0 {
            self.dir_high = self.velocity > 0;
        }
    }

    fn position_velocity_target(&self, target_steps: i64) -> i32 {
        let error = target_steps.saturating_sub(self.position);
        let abs_error = error.unsigned_abs();

        if abs_error <= POSITION_DEADBAND_STEPS as u64 || self.max_accel == 0 {
            return 0;
        }

        let max_velocity = MAX_VELOCITY_STEPS_S as u64;
        let stop_distance = max_velocity * max_velocity / (2 * self.max_accel as u64);
        let speed = if stop_distance == 0 || abs_error >= stop_distance {
            max_velocity
        } else {
            isqrt_u64(2 * self.max_accel as u64 * abs_error)
        };
        let speed = speed.min(max_velocity) as i32;

        if error > 0 { speed } else { -speed }
    }

    fn fill_steps(&mut self, buf: &mut [PulseCode], rate: u32, n: usize) -> u64 {
        if rate != self.period_v {
            self.period_v = rate;
            self.period_accum = 0;
        }

        let base = STEP_GEN_TICK_HZ / rate;
        let rem = STEP_GEN_TICK_HZ % rate;
        let mut total_ticks = 0u64;

        for slot in &mut buf[..n] {
            self.period_accum += rem;
            let mut period = base;
            if self.period_accum >= rate {
                period += 1;
                self.period_accum -= rate;
            }
            total_ticks += period as u64;
            *slot = step_code(period).expect("period clamped to PulseCode range");
        }

        buf[n] = PulseCode::end_marker();
        total_ticks
    }

    pub fn next_block(&mut self, buf: &mut [PulseCode]) -> usize {
        self.update_velocity(self.last_dt_us);

        if self.velocity == 0 || buf.len() < 2 {
            self.step_accum = 0;
            self.last_dt_us = BLOCK_US;
            return 0;
        }

        let speed = self.velocity.unsigned_abs();

        let (rate, n) = if speed < MIN_VELOCITY_STEPS_S {
            let accumulated = self.step_accum as u64 + speed as u64 * self.last_dt_us as u64;
            if accumulated < 1_000_000 {
                self.step_accum = accumulated as u32;
                self.last_dt_us = BLOCK_US;
                return 0;
            }
            self.step_accum = (accumulated - 1_000_000) as u32;
            (MIN_VELOCITY_STEPS_S, 1)
        } else {
            self.step_accum = 0;
            let max_n = (buf.len() - 1).min(MAX_STEPS_PER_BLOCK);
            let n = ((speed as u64 * BLOCK_US as u64) / 1_000_000).clamp(1, max_n as u64) as usize;
            (speed, n)
        };

        let total_ticks = self.fill_steps(buf, rate, n);
        self.last_dt_us = ((total_ticks * 1_000_000) / STEP_GEN_TICK_HZ as u64).max(1) as u32;
        self.position += if self.velocity > 0 {
            n as i64
        } else {
            -(n as i64)
        };

        n
    }
}

pub fn step_generation_rmt(rmt: RMT) -> Rmt<Async> {
    Rmt::new(rmt, Rate::from_hz(STEP_GEN_TICK_HZ))
        .unwrap()
        .into_async()
}

pub fn step_code(period_ticks: u32) -> Option<PulseCode> {
    let high = HIGH_TICKS as u32;
    if period_ticks <= high || period_ticks > PulseCode::MAX_LEN as u32 {
        return None; // too fast or too slow for one symbol
    }
    PulseCode::try_new(
        Level::High,
        HIGH_TICKS,
        Level::Low,
        (period_ticks - high) as u16,
    )
}
