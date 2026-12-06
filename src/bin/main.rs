#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use core::f32::consts::PI;

use cartpole::{
    config::{
        calibration,
        control::{self, cbf as cbf_config, lqr, swingup as swingup_config},
        hardware, motion, physical,
    },
    encoder::{Encoder, wrap_angle_signed_radians},
    event_log,
    filter::ThetaFilter,
    logging::{self, Sample},
    step_generation::{
        driver_forced_stop, motion_state, set_target_acceleration, step_generation_rmt, step_task,
    },
};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::{
    Async,
    clock::CpuClock,
    gpio::{self, Output},
    i2c::master::{self as i2c, I2c},
    rmt::{ChannelCreator, TxChannelConfig, TxChannelCreator},
    system::Stack,
    time::Rate,
    timer::timg::TimerGroup,
    uart::{self, Uart},
    usb::usb_serial_jtag::UsbSerialJtag,
};
use esp_rtos::embassy::Executor;
use log::info;
use micromath::F32Ext;
use static_cell::{ConstStaticCell, StaticCell};
use tmc2209_uart::Tmc2209;

#[panic_handler]
fn panic(panic_info: &core::panic::PanicInfo) -> ! {
    esp_println::println!("# panic: {}", panic_info);
    loop {}
}

esp_bootloader_esp_idf::esp_app_desc!();

static LOG_EXECUTOR: StaticCell<Executor> = StaticCell::new();
static LOG_STACK: ConstStaticCell<Stack<8192>> = ConstStaticCell::new(Stack::new());

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());

    let peripherals = esp_hal::init(config);

    let _do_not_use_these_pins = (
        peripherals.GPIO0,
        peripherals.GPIO3,
        peripherals.GPIO45,
        peripherals.GPIO46,
        peripherals.GPIO27,
        peripherals.GPIO28,
        peripherals.GPIO29,
        peripherals.GPIO30,
        peripherals.GPIO31,
        peripherals.GPIO32,
    );

    let en_sense_pin = peripherals.GPIO18;

    let step_pin = peripherals.GPIO5;
    let dir_pin = peripherals.GPIO4;

    let tx_pin = peripherals.GPIO6;
    let rx_pin = peripherals.GPIO7;

    let sda_pin = peripherals.GPIO2;
    let scl_pin = peripherals.GPIO1;

    let ms1_pin = peripherals.GPIO17;
    let ms2_pin = peripherals.GPIO16;

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);
    event_log::init_logger();
    info!("Embassy initialized!");

    esp_rtos::start_second_core(
        peripherals.CPU_CTRL,
        peripherals.FROM_CPU_INTR1,
        LOG_STACK.take(),
        move || {
            let (_, tx) = UsbSerialJtag::new(peripherals.USB_DEVICE)
                .into_async()
                .split();
            let executor = LOG_EXECUTOR.init(Executor::new());
            executor.run(|spawner| {
                spawner.spawn(logging::log_writer_task(tx).unwrap());
            });
        },
    );

    let tmc_uart = Uart::new(
        peripherals.UART0,
        uart::Config::default().with_baudrate(hardware::TMC_UART_BAUD),
    )
    .unwrap()
    .with_tx(tx_pin)
    .with_rx(rx_pin);

    Output::new(ms1_pin, gpio::Level::Low, Default::default()).set_low();
    Output::new(ms2_pin, gpio::Level::Low, Default::default()).set_low();
    let mut tmc_driver = Tmc2209::new(tmc_uart, 0);
    configure_stepper(&mut tmc_driver);
    info!("Stepper driver initialized!");

    let encoder_i2c = I2c::new(
        peripherals.I2C0,
        i2c::Config::default().with_frequency(Rate::from_khz(hardware::I2C_FREQUENCY_KHZ)),
    )
    .unwrap()
    .with_sda(sda_pin)
    .with_scl(scl_pin);

    let mut encoder = Encoder::new(encoder_i2c);
    info!("Encoder initialized!");
    encoder.calibrate(calibration::UP_ANGLE_TICKS);

    let rmt = step_generation_rmt(peripherals.RMT);
    let step_channel = step_channel(rmt.channel0, motion::RMT_MEMSIZE, step_pin);
    spawner.spawn(
        step_task(
            step_channel,
            gpio::Output::new(dir_pin, gpio::Level::Low, gpio::OutputConfig::default()),
        )
        .unwrap(),
    );

    let en_sense = EnSense::new(en_sense_pin);

    let period = Duration::from_micros(control::CONTROL_PERIOD_US);
    let mut next = Instant::now() + period;
    let mut last_sample_time = Instant::now();

    let mut theta_filter = ThetaFilter::new(encoder.read_calibrated_angle_radians().unwrap(), 0.0);

    let mut pendulum_hanging_still_tracker = PendulumHangingStillTracker::new(2.0, 1.0);
    let mut u_old = 0.0;
    let mut control_mode = ControlMode::Balance;
    let mut crashed = false;

    loop {
        Timer::at(next).await;

        let started = Instant::now();
        next += period;
        while next <= started {
            next += period;
        }

        let elapsed = started - last_sample_time;
        last_sample_time = started;
        let dt = elapsed.as_nanos() as f32 * 1e-9;
        let dt_us = elapsed.as_micros() as u32;
        let t_us = started.as_micros();

        let theta_raw = encoder.read_calibrated_angle_radians().unwrap();

        let ms = motion_state();
        let x = ms.position_steps as f32 * hardware::METERS_PER_STEP;
        let x_dot = ms.velocity_steps_s as f32 * hardware::METERS_PER_STEP;
        let (theta, theta_dot) = theta_filter.update(theta_raw, u_old, dt);
        let theta_with_zero_down = wrap_angle_signed_radians(theta - PI);
        let theta_dot_with_zero_down = -theta_dot;
        pendulum_hanging_still_tracker.update(theta_with_zero_down, dt);

        let driver_enabled = en_sense.enabled();
        let previous_mode = control_mode;
        if !driver_enabled {
            control_mode = ControlMode::Off;
            crashed = false;
        }
        if x.abs() >= hardware::RAIL_HALF_LENGTH_M {
            control_mode = ControlMode::Crashed;
            crashed = true;
        }
        match control_mode {
            ControlMode::Balance => {
                if theta.abs() > control::FALL_ANGLE_RAD {
                    control_mode = ControlMode::Swingup;
                }
            }
            ControlMode::Swingup => {
                if handover(x, x_dot, theta, theta_dot) {
                    control_mode = ControlMode::Balance
                } else if pendulum_hanging_still_tracker.is_hanging_still() {
                    control_mode = ControlMode::Kick;
                }
            }
            ControlMode::Kick => {
                if !pendulum_hanging_still_tracker.is_hanging_still() {
                    control_mode = ControlMode::Swingup;
                }
            } // temp
            ControlMode::Crashed => {
                if !crashed {
                    if handover(x, x_dot, theta, theta_dot) {
                        control_mode = ControlMode::Balance;
                    } else {
                        control_mode = ControlMode::Swingup;
                    }
                }
            }
            ControlMode::Off => {
                if driver_enabled {
                    if handover(x, x_dot, theta, theta_dot) {
                        control_mode = ControlMode::Balance;
                    } else {
                        if pendulum_hanging_still_tracker.is_hanging_still() {
                            control_mode = ControlMode::Kick;
                        } else {
                            control_mode = ControlMode::Swingup;
                        }
                    }
                }
            }
        }

        if control_mode != previous_mode {
            log_mode_change(previous_mode, control_mode, theta, x, driver_enabled);
        }

        let u = match control_mode {
            ControlMode::Balance => balance(x, x_dot, theta, theta_dot),
            ControlMode::Swingup => {
                swingup(x, x_dot, theta_with_zero_down, theta_dot_with_zero_down)
            }
            ControlMode::Kick => 2.0, // temp
            ControlMode::Off | ControlMode::Crashed => 0.0,
        };

        let accel_steps_s2 = (u * hardware::STEPS_PER_METER) as i32;
        if driver_enabled && !crashed {
            set_target_acceleration(accel_steps_s2);
        } else {
            driver_forced_stop();
        }
        u_old = u;

        logging::try_log_sample(Sample {
            t_us,
            x_m: x,
            x_dot_m_s: x_dot,
            theta_raw_rad: theta_raw,
            theta_rad: theta,
            theta_dot_rad_s: theta_dot,
            u_m_s2: u,
            accel_steps_s2,
            dt_us,
        });
    }
}

fn handover(x: f32, x_dot: f32, theta: f32, theta_dot: f32) -> bool {
    let good_angle = theta.abs() < control::HANDOVER_ANGLE_RAD;
    let good_position = x.abs() < control::BALANCE_WITHIN_X_M;
    let nonsaturating_catch = balance(x, x_dot, theta, theta_dot).abs() < control::MAX_ACCEL_M_S2;
    return good_angle && good_position && nonsaturating_catch;
}

fn log_mode_change(
    previous: ControlMode,
    current: ControlMode,
    theta: f32,
    x: f32,
    driver_enabled: bool,
) {
    info!(
        target: "cartpole::control",
        "mode {:?} -> {:?} (theta={:.3} rad, x={:.4} m, driver_enabled={})",
        previous,
        current,
        theta,
        x,
        driver_enabled
    );
}

fn balance(x: f32, x_dot: f32, theta: f32, theta_dot: f32) -> f32 {
    let max_w = (control::MAX_ACCEL_M_S2 / cbf_config::X_LIMIT_M).sqrt();
    let u_cmd = apply_gain([x, x_dot, theta, theta_dot], lqr::GAIN);
    cbf(u_cmd, x, x_dot, cbf_config::ALPHA, max_w)
}

fn swingup(x: f32, x_dot: f32, theta: f32, theta_dot: f32) -> f32 {
    use physical::{G_M_S2, L_EFF_M, M_EFF};
    use swingup_config::{K_E, K_X, K_X_DOT, TARGET_ENERGY_SCALE};
    let cos_theta = theta.cos();
    let e = 0.5 * M_EFF * L_EFF_M * L_EFF_M * theta_dot * theta_dot
        + M_EFF * G_M_S2 * L_EFF_M * (1.0 - cos_theta);
    let e_target = 2.0 * M_EFF * G_M_S2 * L_EFF_M * TARGET_ENERGY_SCALE;
    let u_cmd = -K_E * (e_target - e) * theta_dot * cos_theta - K_X * x - K_X_DOT * x_dot;
    cbf(u_cmd, x, x_dot, cbf_config::ALPHA, cbf_config::W)
}

fn cbf(u_cmd: f32, x: f32, x_dot: f32, alpha: f32, w: f32) -> f32 {
    use cbf_config::X_LIMIT_M;
    use control::MAX_ACCEL_M_S2;
    let a = -2.0 * x_dot / (w * w);
    let h = X_LIMIT_M * X_LIMIT_M - x * x - x_dot * x_dot / (w * w);
    if x_dot.abs() < 1e-4 {
        return u_cmd.clamp(-MAX_ACCEL_M_S2, MAX_ACCEL_M_S2);
    }

    let b = 2.0 * x * x_dot - alpha * h;
    let u_cbf = b / a;

    let mut low = -MAX_ACCEL_M_S2;
    let mut high = MAX_ACCEL_M_S2;
    if a > 0.0 {
        low = low.max(u_cbf);
    } else {
        high = high.min(u_cbf);
    }

    if low > high {
        return if x_dot > 0.0 {
            -MAX_ACCEL_M_S2
        } else {
            MAX_ACCEL_M_S2
        };
    }

    u_cmd.clamp(low, high)
}

struct EnSense<'i> {
    pin: gpio::Input<'i>,
}

impl<'i> EnSense<'i> {
    fn new(pin: impl gpio::InputPin + 'i) -> Self {
        let pin = gpio::Input::new(pin, gpio::InputConfig::default().with_pull(gpio::Pull::Up));
        Self { pin }
    }
    fn enabled(&self) -> bool {
        self.pin.is_low()
    }
}

struct PendulumHangingStillTracker {
    threshold: f32,
    time_within_threshold: f32,
    required_time_within_threshold: f32,
}

impl PendulumHangingStillTracker {
    fn new(threshold_deg: f32, time_required_s: f32) -> Self {
        Self {
            threshold: threshold_deg.to_radians(),
            required_time_within_threshold: time_required_s,
            time_within_threshold: 0.0,
        }
    }
    fn update(&mut self, theta: f32, dt: f32) -> bool {
        if theta.abs() > self.threshold {
            self.time_within_threshold = 0.0;
        } else {
            self.time_within_threshold += dt;
        }
        self.is_hanging_still()
    }
    fn is_hanging_still(&self) -> bool {
        self.time_within_threshold >= self.required_time_within_threshold
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ControlMode {
    Balance,
    Swingup,
    Kick,
    Crashed,
    Off,
}

pub fn step_channel<'ch>(
    rmt_channel: ChannelCreator<'ch, Async, 0>,
    memsize: u8,
    pin: impl gpio::OutputPin + 'ch,
) -> esp_hal::rmt::Channel<'ch, Async, esp_hal::rmt::Tx> {
    rmt_channel
        .configure_tx(
            &TxChannelConfig::default()
                .with_clk_divider(1)
                .with_memsize(memsize)
                .with_idle_output(true)
                .with_idle_output_level(gpio::Level::Low),
        )
        .unwrap()
        .with_pin(pin)
}

fn apply_gain<const N: usize>(state: [f32; N], gain: [f32; N]) -> f32 {
    (0..N).map(|i| state[i] * gain[i]).sum()
}

fn configure_stepper<U: embedded_io::Read + embedded_io::Write>(tmc_driver: &mut Tmc2209<U>) {
    tmc_driver.enable_spreadcycle().unwrap();

    let (run_current, vsense) =
        tmc2209_uart::calculate_current_settings(hardware::IRUN_MA, hardware::RSENSE_OHM).unwrap();
    tmc_driver
        .set_current(run_current, run_current / 4, 6)
        .unwrap();

    let mut chopconf = tmc2209_uart::registers::Chopconf::default();
    chopconf
        .set_microstep_resolution(hardware::MICROSTEP_RES)
        .set_vsense(vsense)
        .set_intpol(false)
        .set_toff(4)
        .set_tbl(2)
        .set_hstrt(4)
        .set_hend(1);
    tmc_driver.write_register(&chopconf).unwrap();

    let mut gconf = tmc2209_uart::registers::Gconf::default();
    gconf
        .set_en_spreadcycle(true)
        .set_pdn_disable(true)
        .set_mstep_reg_select(true)
        .set_i_scale_analog(false);
    tmc_driver.write_register(&gconf).unwrap();

    tmc_driver
        .write_register(&tmc2209_uart::registers::Tpwmthrs::default())
        .unwrap(); // 0
    let mut coolconf = tmc2209_uart::registers::Coolconf::default();
    coolconf.set_semin(0);
    tmc_driver.write_register(&coolconf).unwrap();
}
