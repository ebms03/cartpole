use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::Instant;
use embedded_io_async::Write as AsyncWrite;
use esp_hal::Async;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtagTx;

const LOG_QUEUE_DEPTH: usize = 128;
const WRITER_STATUS_INTERVAL: u32 = 1_000;
const HEADER_INTERVAL: u32 = 1_000;
const LINE_BUFFER_SIZE: usize = 192;
const BATCH_BUFFER_SIZE: usize = 2_048;

type LogUsbTx = UsbSerialJtagTx<'static, Async>;

pub const LOG_VERSION: u32 = 3;
pub const BALANCE_COLUMNS: &str =
    "t_us,x_m,x_dot_m_s,theta_raw_rad,theta_rad,theta_dot_rad_s,u_m_s2,accel_steps_s2,dt_us";

pub const MAX_SEGMENTS: usize = 8;

#[derive(Clone, Copy)]
pub enum Level {
    Info,
    Warn,
    Error,
}

impl Level {
    fn as_str(self) -> &'static str {
        match self {
            Level::Info => "info",
            Level::Warn => "warn",
            Level::Error => "error",
        }
    }
}

#[derive(Clone, Copy)]
pub enum Value {
    Text(&'static str),
    U16(u16),
    U32(u32),
    U64(u64),
    I32(i32),
    I64(i64),
    F32(f32),
    Bool(bool),
}

impl core::fmt::Display for Value {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Value::Text(v) => f.write_str(v),
            Value::U16(v) => v.fmt(f),
            Value::U32(v) => v.fmt(f),
            Value::U64(v) => v.fmt(f),
            Value::I32(v) => v.fmt(f),
            Value::I64(v) => v.fmt(f),
            Value::F32(v) => write!(f, "{v:.6}"),
            Value::Bool(v) => v.fmt(f),
        }
    }
}

impl From<&'static str> for Value {
    fn from(value: &'static str) -> Self {
        Self::Text(value)
    }
}

impl From<u8> for Value {
    fn from(value: u8) -> Self {
        Self::U16(value as u16)
    }
}

impl From<u16> for Value {
    fn from(value: u16) -> Self {
        Self::U16(value)
    }
}

impl From<u32> for Value {
    fn from(value: u32) -> Self {
        Self::U32(value)
    }
}

impl From<usize> for Value {
    fn from(value: usize) -> Self {
        Self::U32(value as u32)
    }
}

impl From<u64> for Value {
    fn from(value: u64) -> Self {
        Self::U64(value)
    }
}

impl From<i8> for Value {
    fn from(value: i8) -> Self {
        Self::I32(value as i32)
    }
}

impl From<i16> for Value {
    fn from(value: i16) -> Self {
        Self::I32(value as i32)
    }
}

impl From<i32> for Value {
    fn from(value: i32) -> Self {
        Self::I32(value)
    }
}

impl From<isize> for Value {
    fn from(value: isize) -> Self {
        Self::I32(value as i32)
    }
}

impl From<i64> for Value {
    fn from(value: i64) -> Self {
        Self::I64(value)
    }
}

impl From<f32> for Value {
    fn from(value: f32) -> Self {
        Self::F32(value)
    }
}

impl From<bool> for Value {
    fn from(value: bool) -> Self {
        Self::Bool(value)
    }
}

#[derive(Clone, Copy)]
enum Kind {
    Datasample,
    Event(Level),
}

#[derive(Clone, Copy)]
pub struct LogRecord {
    t_us: u64,
    kind: Kind,
    values: [Value; MAX_SEGMENTS],
    count: u8,
}

impl LogRecord {
    pub fn datasample(t_us: u64, values: &[Value]) -> Self {
        Self::new(t_us, Kind::Datasample, values)
    }

    pub fn event(level: Level, values: &[Value]) -> Self {
        Self::new(Instant::now().as_micros(), Kind::Event(level), values)
    }

    fn new(t_us: u64, kind: Kind, values: &[Value]) -> Self {
        assert!(values.len() <= MAX_SEGMENTS);
        let mut stored = [Value::Bool(false); MAX_SEGMENTS];
        stored[..values.len()].copy_from_slice(values);
        Self {
            t_us,
            kind,
            values: stored,
            count: values.len() as u8,
        }
    }
}

static LOG_CHANNEL: Channel<CriticalSectionRawMutex, LogRecord, LOG_QUEUE_DEPTH> = Channel::new();
static DROPPED_SINCE_BOOT: AtomicU32 = AtomicU32::new(0);

pub fn try_log(record: LogRecord) -> bool {
    if LOG_CHANNEL.try_send(record).is_err() {
        DROPPED_SINCE_BOOT.fetch_add(1, Ordering::Relaxed);
        false
    } else {
        true
    }
}

pub fn dropped_since_boot() -> u32 {
    DROPPED_SINCE_BOOT.load(Ordering::Relaxed)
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

fn write_event_values(line: &mut LineBuffer, values: &[Value]) {
    for &value in values {
        let _ = write!(line, "{value}");
    }
}

fn format_record(line: &mut LineBuffer, record: &LogRecord) {
    let values = &record.values[..record.count as usize];
    match record.kind {
        Kind::Datasample => {
            let _ = write!(line, "{}", record.t_us);
            for value in values {
                let _ = write!(line, ",{value}");
            }
        }
        Kind::Event(level) => {
            let _ = write!(line, "# [{}|{}] ", level.as_str(), record.t_us);
            write_event_values(line, values);
        }
    }
}

async fn write_bytes(tx: &mut LogUsbTx, bytes: &[u8]) {
    let _ = AsyncWrite::write_all(tx, bytes).await;
}

async fn write_header(tx: &mut LogUsbTx, columns: &str, params: &str) {
    let mut line = LineBuffer::new();
    let _ = write!(line, "# cartpole log v{LOG_VERSION}");
    write_bytes(tx, line.finish()).await;

    let mut line = LineBuffer::new();
    let _ = write!(line, "# params: {params}");
    write_bytes(tx, line.finish()).await;

    let mut line = LineBuffer::new();
    let _ = write!(line, "# columns: {columns}");
    write_bytes(tx, line.finish()).await;
}

#[embassy_executor::task]
pub async fn log_writer_task(columns: &'static str, params: &'static str, mut tx: LogUsbTx) {
    let receiver = LOG_CHANNEL.receiver();
    let mut records_since_status = 0u32;
    let mut records_since_header = 0u32;
    let mut batch = BatchBuffer::new();

    write_header(&mut tx, columns, params).await;

    loop {
        let mut record = receiver.receive().await;

        // Drain everything that is already queued so the USB output is
        // written in large batches instead of one line at a time.
        loop {
            let mut line = LineBuffer::new();
            format_record(&mut line, &record);
            batch.push(line.finish(), &mut tx).await;

            records_since_status += 1;
            if records_since_status >= WRITER_STATUS_INTERVAL {
                records_since_status = 0;
                batch.flush(&mut tx).await;
                let mut line = LineBuffer::new();
                let _ = write!(line, "# dropped_since_boot={}", dropped_since_boot());
                write_bytes(&mut tx, line.finish()).await;
            }

            records_since_header += 1;
            if records_since_header >= HEADER_INTERVAL {
                records_since_header = 0;
                batch.flush(&mut tx).await;
                write_header(&mut tx, columns, params).await;
            }

            match receiver.try_receive() {
                Ok(next) => record = next,
                Err(_) => break,
            }
        }

        batch.flush(&mut tx).await;
    }
}

#[macro_export]
macro_rules! log_datasample {
    ($t_us:expr $(, $value:expr)* $(,)?) => {
        $crate::logging::try_log($crate::logging::LogRecord::datasample(
            $t_us,
            &[$($crate::logging::Value::from($value)),*],
        ))
    };
}

#[macro_export]
macro_rules! log_event {
    ($level:expr $(, $value:expr)* $(,)?) => {
        $crate::logging::try_log($crate::logging::LogRecord::event(
            $level,
            &[$($crate::logging::Value::from($value)),*],
        ))
    };
}

#[macro_export]
macro_rules! log_info {
    ($($arg:expr),* $(,)?) => {
        $crate::log_event!($crate::logging::Level::Info $(, $arg)*)
    };
}

#[macro_export]
macro_rules! log_warn {
    ($($arg:expr),* $(,)?) => {
        $crate::log_event!($crate::logging::Level::Warn $(, $arg)*)
    };
}

#[macro_export]
macro_rules! log_error {
    ($($arg:expr),* $(,)?) => {
        $crate::log_event!($crate::logging::Level::Error $(, $arg)*)
    };
}
