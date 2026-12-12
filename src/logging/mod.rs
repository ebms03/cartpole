use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use esp_hal::Async;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtagTx;

use crate::config::logging::event_log::EVENT_QUEUE_DEPTH;
use crate::config::logging::{HEADER_INTERVAL, SAMPLE_QUEUE_DEPTH, WRITER_STATUS_INTERVAL};
use crate::logging::buffers::{BatchBuffer, LineBuffer};

type LogUsbTx = UsbSerialJtagTx<'static, Async>;

mod buffers;
mod log_hook;
mod special_cases;
pub use log_hook::init_logger;
pub use special_cases::*;

pub const LOG_VERSION: u32 = 3;
pub const COLUMNS: &str =
    "t_us,x_m,x_dot_m_s,theta_raw_rad,theta_rad,theta_dot_rad_s,u_m_s2,accel_steps_s2,dt_us";

pub enum Event {
    LogLine(LineBuffer),
    ModeChange(ModeChange),
}

static SAMPLE_CHANNEL: Channel<CriticalSectionRawMutex, Sample, SAMPLE_QUEUE_DEPTH> =
    Channel::new();

static EVENT_CHANNEL: Channel<CriticalSectionRawMutex, Event, EVENT_QUEUE_DEPTH> = Channel::new();
static SAMPLES_DROPPED_SINCE_BOOT: AtomicU32 = AtomicU32::new(0);
static EVENTS_DROPPED_SINCE_BOOT: AtomicU32 = AtomicU32::new(0);

pub fn try_log_sample(sample: Sample) {
    if SAMPLE_CHANNEL.try_send(sample).is_err() {
        SAMPLES_DROPPED_SINCE_BOOT.fetch_add(1, Ordering::Relaxed);
    }
}

pub fn try_log_line(line: LineBuffer) {
    if EVENT_CHANNEL.try_send(Event::LogLine(line)).is_err() {
        EVENTS_DROPPED_SINCE_BOOT.fetch_add(1, Ordering::Relaxed);
    }
}

pub fn try_log_mode_change(m: ModeChange) {
    if EVENT_CHANNEL.try_send(Event::ModeChange(m)).is_err() {
        EVENTS_DROPPED_SINCE_BOOT.fetch_add(1, Ordering::Relaxed);
    }
}

fn samples_dropped_since_boot() -> u32 {
    SAMPLES_DROPPED_SINCE_BOOT.load(Ordering::Relaxed)
}

fn events_dropped_since_boot() -> u32 {
    EVENTS_DROPPED_SINCE_BOOT.load(Ordering::Relaxed)
}

async fn push_header(batch: &mut BatchBuffer, tx: &mut LogUsbTx) {
    let mut line = LineBuffer::new();
    let _ = write!(line, "# cartpole log v{LOG_VERSION}");
    batch.push(line.finish(), tx).await;

    let mut line = LineBuffer::new();
    let _ = write!(line, "# columns: {COLUMNS}");
    batch.push(line.finish(), tx).await;
}

async fn push_status(batch: &mut BatchBuffer, tx: &mut LogUsbTx) {
    let mut line = LineBuffer::new();
    let _ = write!(
        line,
        "# dropped_since_boot={}",
        samples_dropped_since_boot()
    );
    batch.push(line.finish(), tx).await;

    let mut line = LineBuffer::new();
    let _ = write!(
        line,
        "# events_dropped_since_boot={}",
        events_dropped_since_boot()
    );
    batch.push(line.finish(), tx).await;
}

async fn push_event(event: Event, batch: &mut BatchBuffer, tx: &mut LogUsbTx) {
    let mut line = match event {
        Event::LogLine(l) => l,
        Event::ModeChange(mode_change) => {
            let mut line = LineBuffer::new();
            format_mode_change(&mut line, &mode_change);
            line
        }
    };
    batch.push(line.finish(), tx).await;
}

async fn push_sample(sample: Sample, batch: &mut BatchBuffer, tx: &mut LogUsbTx) {
    let mut line = LineBuffer::new();
    format_sample(&mut line, &sample);
    batch.push(line.finish(), tx).await;
}

#[embassy_executor::task]
pub async fn log_writer_task(mut tx: LogUsbTx) {
    let sample_receiver = SAMPLE_CHANNEL.receiver();
    let event_receiver = EVENT_CHANNEL.receiver();
    let mut batch = BatchBuffer::new();
    let mut samples_since_status = 0;
    let mut samples_since_header = 0;

    push_header(&mut batch, &mut tx).await;
    batch.flush(&mut tx).await;

    loop {
        if let Ok(event) = event_receiver.try_receive() {
            push_event(event, &mut batch, &mut tx).await;
        }

        if let Some(sample) = sample_receiver.try_receive().ok() {
            push_sample(sample, &mut batch, &mut tx).await;

            samples_since_status += 1;
            if samples_since_status >= WRITER_STATUS_INTERVAL {
                samples_since_status = 0;
                push_status(&mut batch, &mut tx).await;
            }

            samples_since_header += 1;
            if samples_since_header >= HEADER_INTERVAL {
                samples_since_header = 0;
                push_header(&mut batch, &mut tx).await;
            }
        };
    }
}
