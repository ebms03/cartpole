use core::fmt::Write;

use embassy_time::Instant;
use log::{Level, LevelFilter, Log, Metadata, Record};

use crate::logging::{self, buffers::LineBuffer};

struct EventLogger;

static EVENT_LOGGER: EventLogger = EventLogger;

/// redirect log:: macro into the logging.rs batch buffer
pub fn init_logger() {
    log::set_logger(&EVENT_LOGGER).expect("event logger already set");
    log::set_max_level(level_filter_from_env());
}

impl Log for EventLogger {
    fn enabled(&self, metadata: &Metadata<'_>) -> bool {
        metadata.level() <= log::max_level()
    }

    fn log(&self, record: &Record<'_>) {
        if !self.enabled(record.metadata()) {
            return;
        }

        let t_us = Instant::now().as_micros();
        let mut line = LineBuffer::new();
        let _ = write!(
            line,
            "# [{}|{}] {}: {}",
            level_str(record.level()),
            t_us,
            record.target(),
            record.args()
        );

        logging::try_log_line(line);
    }

    fn flush(&self) {}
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
