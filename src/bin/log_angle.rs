#![no_std]
#![no_main]

use cartpole::config::{
    hardware::{I2C_FREQUENCY_KHZ, LOG_ANGLE_SAMPLE_PERIOD_US},
    logging::PARAMS as LOG_PARAMS,
};
use cartpole::encoder::Encoder;
use cartpole::logging::{self, ANGLE_COLUMNS};
use cartpole::{log_datasample, log_error};
use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::i2c::master::{self as i2c, I2c};
use esp_hal::system::Stack;
use esp_hal::time::Rate;
use esp_hal::timer::timg::TimerGroup;
use esp_println::println;
use esp_rtos::embassy::Executor;
use static_cell::{ConstStaticCell, StaticCell};

#[panic_handler]
fn panic(panic_info: &core::panic::PanicInfo) -> ! {
    println!("panic: {}", panic_info);
    loop {}
}

esp_bootloader_esp_idf::esp_app_desc!();

static LOG_EXECUTOR: StaticCell<Executor> = StaticCell::new();
static LOG_STACK: ConstStaticCell<Stack<8192>> = ConstStaticCell::new(Stack::new());

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    let i2c = I2c::new(
        peripherals.I2C0,
        i2c::Config::default().with_frequency(Rate::from_khz(I2C_FREQUENCY_KHZ)),
    )
    .unwrap()
    .with_sda(peripherals.GPIO9)
    .with_scl(peripherals.GPIO10);

    let mut encoder = Encoder::new(i2c);

    esp_rtos::start_second_core(
        peripherals.CPU_CTRL,
        peripherals.FROM_CPU_INTR1,
        LOG_STACK.take(),
        || {
            let executor = LOG_EXECUTOR.init(Executor::new());
            executor.run(|spawner| {
                spawner.spawn(logging::log_writer_task(ANGLE_COLUMNS, LOG_PARAMS).unwrap());
            });
        },
    );
    spawner.spawn(logging::log_writer_task(ANGLE_COLUMNS, LOG_PARAMS).unwrap());

    let period = Duration::from_micros(LOG_ANGLE_SAMPLE_PERIOD_US);
    let mut next = Instant::now() + period;

    loop {
        Timer::at(next).await;

        let started = Instant::now();
        // Never replay missed ticks. If the loop is late, the next sample is
        // scheduled at least one full period after this one started.
        next = core::cmp::max(next + period, started + period);
        let t_us = started.as_micros();

        let read = encoder.read_uncalibrated_angle_ticks();
        match read {
            Ok(value) => {
                log_datasample!(t_us, value);
            }
            Err(_) => {
                log_error!("i2c error");
            }
        }
    }
}
