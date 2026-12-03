use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embedded_io_async::Write as AsyncWrite;
use esp_hal::Async;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtagTx;

use crate::event_log;

const SAMPLE_QUEUE_DEPTH: usize = 128;
const WRITER_STATUS_INTERVAL: u32 = 1_000;
const HEADER_INTERVAL: u32 = 1_000;
const LINE_BUFFER_SIZE: usize = 192;
const BATCH_BUFFER_SIZE: usize = 2_048;

type LogUsbTx = UsbSerialJtagTx<'static, Async>;

pub const LOG_VERSION: u32 = 3;
pub const COLUMNS: &str =
    "t_us,x_m,x_dot_m_s,theta_raw_rad,theta_rad,theta_dot_rad_s,u_m_s2,accel_steps_s2,dt_us";

#[derive(Clone, Copy)]
pub struct Sample {
    pub t_us: u64,
    pub x_m: f32,
    pub x_dot_m_s: f32,
    pub theta_raw_rad: f32,
    pub theta_rad: f32,
    pub theta_dot_rad_s: f32,
    pub u_m_s2: f32,
    pub accel_steps_s2: i32,
    pub dt_us: u32,
}

static SAMPLE_CHANNEL: Channel<CriticalSectionRawMutex, Sample, SAMPLE_QUEUE_DEPTH> =
    Channel::new();
static SAMPLES_DROPPED_SINCE_BOOT: AtomicU32 = AtomicU32::new(0);

pub fn try_log_sample(sample: Sample) {
    if SAMPLE_CHANNEL.try_send(sample).is_err() {
        SAMPLES_DROPPED_SINCE_BOOT.fetch_add(1, Ordering::Relaxed);
    }
}

pub fn samples_dropped_since_boot() -> u32 {
    SAMPLES_DROPPED_SINCE_BOOT.load(Ordering::Relaxed)
}

struct LineBuffer {
    buf: [u8; LINE_BUFFER_SIZE],
    len: usize,
}

impl LineBuffer {
    fn new() -> Self {
        Self {
            buf: [0; LINE_BUFFER_SIZE],
            len: 0,
        }
    }

    fn finish(&mut self) -> &[u8] {
        if self.len == self.buf.len() {
            self.buf[self.len - 1] = b'\n';
        } else {
            self.buf[self.len] = b'\n';
            self.len += 1;
        }
        &self.buf[..self.len]
    }
}

impl core::fmt::Write for LineBuffer {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.len + s.len();
        if end > self.buf.len() {
            return Err(core::fmt::Error);
        }
        self.buf[self.len..end].copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}

struct BatchBuffer {
    buf: [u8; BATCH_BUFFER_SIZE],
    len: usize,
}

impl BatchBuffer {
    fn new() -> Self {
        Self {
            buf: [0; BATCH_BUFFER_SIZE],
            len: 0,
        }
    }

    async fn push(&mut self, bytes: &[u8], tx: &mut LogUsbTx) {
        if self.len + bytes.len() > self.buf.len() {
            self.flush(tx).await;
        }
        let end = self.len + bytes.len();
        self.buf[self.len..end].copy_from_slice(bytes);
        self.len = end;
    }

    async fn flush(&mut self, tx: &mut LogUsbTx) {
        if self.len > 0 {
            let _ = AsyncWrite::write_all(tx, &self.buf[..self.len]).await;
            self.len = 0;
        }
    }
}

fn format_sample(line: &mut LineBuffer, sample: &Sample) {
    let _ = write!(
        line,
        "{},{:.6},{:.6},{:.6},{:.6},{:.6},{:.6},{},{}",
        sample.t_us,
        sample.x_m,
        sample.x_dot_m_s,
        sample.theta_raw_rad,
        sample.theta_rad,
        sample.theta_dot_rad_s,
        sample.u_m_s2,
        sample.accel_steps_s2,
        sample.dt_us
    );
}

async fn write_bytes(tx: &mut LogUsbTx, bytes: &[u8]) {
    let _ = AsyncWrite::write_all(tx, bytes).await;
}

async fn write_header(tx: &mut LogUsbTx, params: &str) {
    let mut line = LineBuffer::new();
    let _ = write!(line, "# cartpole log v{LOG_VERSION}");
    write_bytes(tx, line.finish()).await;

    let mut line = LineBuffer::new();
    let _ = write!(line, "# params: {params}");
    write_bytes(tx, line.finish()).await;

    let mut line = LineBuffer::new();
    let _ = write!(line, "# columns: {COLUMNS}");
    write_bytes(tx, line.finish()).await;
}

#[embassy_executor::task]
pub async fn log_writer_task(params: &'static str, mut tx: LogUsbTx) {
    let sample_receiver = SAMPLE_CHANNEL.receiver();
    let event_receiver = event_log::receiver();
    let mut records_since_status = 0u32;
    let mut records_since_header = 0u32;
    let mut batch = BatchBuffer::new();

    write_header(&mut tx, params).await;

    loop {
        let mut sample = match select(event_receiver.receive(), sample_receiver.receive()).await {
            Either::First(event) => {
                batch.push(event.bytes(), &mut tx).await;
                None
            }
            Either::Second(sample) => Some(sample),
        };

        loop {
            while let Ok(event) = event_receiver.try_receive() {
                batch.push(event.bytes(), &mut tx).await;
            }

            if let Some(record) = sample.take() {
                let mut line = LineBuffer::new();
                format_sample(&mut line, &record);
                batch.push(line.finish(), &mut tx).await;

                records_since_status += 1;
                if records_since_status >= WRITER_STATUS_INTERVAL {
                    records_since_status = 0;
                    batch.flush(&mut tx).await;
                    let mut line = LineBuffer::new();
                    let _ = write!(
                        line,
                        "# dropped_since_boot={}",
                        samples_dropped_since_boot()
                    );
                    write_bytes(&mut tx, line.finish()).await;

                    let mut line = LineBuffer::new();
                    let _ = write!(
                        line,
                        "# events_dropped_since_boot={}",
                        event_log::events_dropped_since_boot()
                    );
                    write_bytes(&mut tx, line.finish()).await;
                }

                records_since_header += 1;
                if records_since_header >= HEADER_INTERVAL {
                    records_since_header = 0;
                    batch.flush(&mut tx).await;
                    write_header(&mut tx, params).await;
                }
            }

            match sample_receiver.try_receive() {
                Ok(next) => sample = Some(next),
                Err(_) => break,
            }
        }

        batch.flush(&mut tx).await;
    }
}
