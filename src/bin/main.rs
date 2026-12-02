#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use cartpole::{
    GainMatrix, StateVector,
    config::*,
    encoder::Encoder,
    filter::ThetaFilter,
    log_datasample,
    logging::{self, BALANCE_COLUMNS},
    step_generation::{
        MotionState, motion_state, set_target_acceleration, step_generation_rmt, step_task,
    },
};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::{
    Async,
    clock::CpuClock,
    gpio::{Level, Output, OutputConfig, OutputPin},
    i2c::master::{self as i2c, I2c},
    rmt::{ChannelCreator, TxChannelConfig, TxChannelCreator},
    system::Stack,
    time::Rate,
    timer::timg::TimerGroup,
    uart::{self, Uart},
};
use esp_rtos::embassy::Executor;
use log::{error, info};
use static_cell::{ConstStaticCell, StaticCell};
use tmc2209_uart::Tmc2209;

#[panic_handler]
fn panic(panic_info: &core::panic::PanicInfo) -> ! {
    error!("{}", panic_info);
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
    esp_println::logger::init_logger_from_env();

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

    let step_pin = peripherals.GPIO7;
    let dir_pin = peripherals.GPIO6;

    let tx_pin = peripherals.GPIO16;
    let rx_pin = peripherals.GPIO17;

    let sda_pin = peripherals.GPIO9;
    let scl_pin = peripherals.GPIO10;

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);
    info!("Embassy initialized!");

    let tmc_uart = Uart::new(
        peripherals.UART0,
        uart::Config::default().with_baudrate(TMC_UART_BAUD),
    )
    .unwrap()
    .with_tx(tx_pin)
    .with_rx(rx_pin);
    let mut tmc_driver = Tmc2209::new(tmc_uart, TMC_UART_ADDRESS);
    configure_stepper(&mut tmc_driver);
    info!("Stepper driver initialized!");

    let encoder_i2c = I2c::new(
        peripherals.I2C0,
        i2c::Config::default().with_frequency(Rate::from_khz(I2C_FREQUENCY_KHZ)),
    )
    .unwrap()
    .with_sda(sda_pin)
    .with_scl(scl_pin);

    let mut encoder = Encoder::new(encoder_i2c);
    info!("Encoder initialized!");
    encoder.calibrate(UP_ANGLE_TICKS);

    let rmt = step_generation_rmt(peripherals.RMT);
    let step_channel = step_channel(rmt.channel0, RMT_MEMSIZE, step_pin);
    spawner.spawn(
        step_task(
            step_channel,
            Output::new(dir_pin, Level::Low, OutputConfig::default()),
        )
        .unwrap(),
    );

    esp_rtos::start_second_core(
        peripherals.CPU_CTRL,
        peripherals.FROM_CPU_INTR1,
        LOG_STACK.take(),
        || {
            let executor = LOG_EXECUTOR.init(Executor::new());
            executor.run(|spawner| {
                spawner.spawn(logging::log_writer_task(BALANCE_COLUMNS, LOG_PARAMS).unwrap());
            });
        },
    );

    let period = Duration::from_micros(CONTROL_PERIOD_US);
    let mut next = Instant::now() + period;
    let mut last_sample_time = Instant::now();

    let mut theta_filter = ThetaFilter::new(encoder.read_calibrated_angle_radians().unwrap(), 0.0);

    let mut old_u = 0.0;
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

        let MotionState {
            position_steps,
            velocity_steps_s,
        } = motion_state();
        let x = position_steps as f32 * METERS_PER_STEP;
        let x_dot = velocity_steps_s as f32 * METERS_PER_STEP;

        let theta_raw = encoder.read_calibrated_angle_radians().unwrap();
        let (theta, theta_dot) = theta_filter.update(theta_raw, old_u, dt);

        if theta.abs() > FALL_ANGLE_RAD {
            panic!("Fell");
        }
        let state = [x, x_dot, theta, theta_dot];

        let u = apply_gain(state, LQR_GAIN).clamp(-MAX_ACCEL_M_S2, MAX_ACCEL_M_S2);
        let accel_steps_s2 = (u * STEPS_PER_METER) as i32;
        set_target_acceleration(accel_steps_s2);
        old_u = u;
        log_datasample!(
            t_us,
            x,
            x_dot,
            theta_raw,
            theta,
            theta_dot,
            u,
            accel_steps_s2,
            dt_us
        );
    }
}

pub fn step_channel<'ch>(
    rmt_channel: ChannelCreator<'ch, Async, 0>,
    memsize: u8,
    pin: impl OutputPin + 'ch,
) -> esp_hal::rmt::Channel<'ch, Async, esp_hal::rmt::Tx> {
    rmt_channel
        .configure_tx(
            &TxChannelConfig::default()
                .with_clk_divider(1)
                .with_memsize(memsize)
                .with_idle_output(true)
                .with_idle_output_level(Level::Low),
        )
        .unwrap()
        .with_pin(pin)
}

fn apply_gain(state: StateVector, gain: GainMatrix) -> f32 {
    (0..state.len()).map(|i| state[i] * gain[i]).sum()
}

fn configure_stepper<U: embedded_io::Read + embedded_io::Write>(tmc_driver: &mut Tmc2209<U>) {
    tmc_driver.enable_spreadcycle().unwrap();

    let (run_current, vsense) = tmc2209_uart::calculate_current_settings(IRUN_MA, RSENSE).unwrap();
    tmc_driver
        .set_current(run_current, run_current / 2, 6)
        .unwrap();

    let mut chopconf = tmc2209_uart::registers::Chopconf::default();
    chopconf
        .set_microstep_resolution(MICROSTEP_RES)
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
