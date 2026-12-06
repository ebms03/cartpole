use core::fmt::Write;
use core::sync::atomic::{AtomicU32, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::{Channel, Receiver};
use embassy_time::Instant;
use log::{Level, LevelFilter, Log, Metadata, Record};

use crate::config::logging::event_log::{EVENT_LINE_SIZE, EVENT_QUEUE_DEPTH};
const EVENT_CONTENT_MAX: usize = EVENT_LINE_SIZE - 4;

pub(crate) struct EventLine {
    buf: [u8; EVENT_LINE_SIZE],
    len: usize,
    truncated: bool,
}

impl EventLine {
    fn new() -> Self {
        Self {
            buf: [0; EVENT_LINE_SIZE],
            len: 0,
            truncated: false,
        }
    }

    fn finish(&mut self) {
        if self.truncated {
            self.buf[self.len..self.len + 3].copy_from_slice(b"...");
            self.len += 3;
        }
        self.buf[self.len] = b'\n';
        self.len += 1;
    }

    pub(crate) fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }
}

impl Write for EventLine {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        for ch in s.chars() {
            let ch = if ch.is_control() { ' ' } else { ch };
            let mut encoded = [0; 4];
            let bytes = ch.encode_utf8(&mut encoded).as_bytes();
            if self.len + bytes.len() > EVENT_CONTENT_MAX {
                self.truncated = true;
                return Err(core::fmt::Error);
            }
            self.buf[self.len..self.len + bytes.len()].copy_from_slice(bytes);
            self.len += bytes.len();
        }
        Ok(())
    }
}

static EVENT_CHANNEL: Channel<CriticalSectionRawMutex, EventLine, EVENT_QUEUE_DEPTH> =
    Channel::new();
static EVENTS_DROPPED_SINCE_BOOT: AtomicU32 = AtomicU32::new(0);

pub(crate) fn receiver() -> Receiver<'static, CriticalSectionRawMutex, EventLine, EVENT_QUEUE_DEPTH>
{
    EVENT_CHANNEL.receiver()
}

pub(crate) fn events_dropped_since_boot() -> u32 {
    EVENTS_DROPPED_SINCE_BOOT.load(Ordering::Relaxed)
}

struct EventLogger;

static EVENT_LOGGER: EventLogger = EventLogger;

impl Log for EventLogger {
    fn enabled(&self, metadata: &Metadata<'_>) -> bool {
        metadata.level() <= log::max_level()
    }

    fn log(&self, record: &Record<'_>) {
        if !self.enabled(record.metadata()) {
            return;
        }

        let t_us = Instant::now().as_micros();
        let mut line = EventLine::new();
        let _ = write!(
            line,
            "# [{}|{}] {}: {}",
            level_str(record.level()),
            t_us,
            record.target(),
            record.args()
        );
        line.finish();

        if EVENT_CHANNEL.try_send(line).is_err() {
            EVENTS_DROPPED_SINCE_BOOT.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn flush(&self) {}
}

pub fn init_logger() {
    log::set_logger(&EVENT_LOGGER).expect("event logger already set");
    log::set_max_level(level_filter_from_env());
}

fn level_str(level: Level) -> &'static str {
    match level {
        Level::Error => "error",
        Level::Warn => "warn",
        Level::Info => "info",
        Level::Debug => "debug",
        Level::Trace => "trace",
    }
}

fn level_filter_from_env() -> LevelFilter {
    let spec = option_env!("ESP_LOG").unwrap_or("info");
    let global = spec.split(',').next().unwrap_or("info").trim();

    if global.eq_ignore_ascii_case("off") {
        LevelFilter::Off
    } else if global.eq_ignore_ascii_case("error") {
        LevelFilter::Error
    } else if global.eq_ignore_ascii_case("warn") {
        LevelFilter::Warn
    } else if global.eq_ignore_ascii_case("info") {
        LevelFilter::Info
    } else if global.eq_ignore_ascii_case("debug") {
        LevelFilter::Debug
    } else if global.eq_ignore_ascii_case("trace") {
        LevelFilter::Trace
    } else {
        LevelFilter::Info
    }
}
