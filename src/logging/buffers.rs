use core::fmt::Write;

use embedded_io_async::Write as AsyncWrite;

use crate::{
    config::logging::{BATCH_BUFFER_SIZE, LINE_SIZE},
    logging::LogUsbTx,
};
const LINE_CONTENT_MAX: usize = LINE_SIZE - 4;

pub struct LineBuffer {
    buf: [u8; LINE_SIZE],
    len: usize,
    truncated: bool,
    finished: bool,
}

impl LineBuffer {
    pub fn new() -> Self {
        Self {
            buf: [0; LINE_SIZE],
            len: 0,
            truncated: false,
            finished: false,
        }
    }

    pub fn bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    pub fn finish(&mut self) -> &[u8] {
        if self.finished {
            return self.bytes();
        }
        if self.truncated {
            self.buf[self.len..self.len + 3].copy_from_slice(b"...");
            self.len += 3;
        }
        self.buf[self.len] = b'\n';
        self.len += 1;
        self.finished = true;
        self.bytes()
    }
}

impl Write for LineBuffer {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.finished = false;
        for ch in s.chars() {
            let ch = if ch.is_control() { ' ' } else { ch };
            let mut encoded = [0; 4];
            let bytes = ch.encode_utf8(&mut encoded).as_bytes();
            if self.len + bytes.len() > LINE_CONTENT_MAX {
                self.truncated = true;
                return Err(core::fmt::Error);
            }
            self.buf[self.len..self.len + bytes.len()].copy_from_slice(bytes);
            self.len += bytes.len();
        }
        Ok(())
    }
}

pub struct BatchBuffer {
    buf: [u8; BATCH_BUFFER_SIZE],
    len: usize,
}

impl BatchBuffer {
    pub fn new() -> Self {
        Self {
            buf: [0; BATCH_BUFFER_SIZE],
            len: 0,
        }
    }

    pub async fn push(&mut self, bytes: &[u8], tx: &mut LogUsbTx) {
        if self.len + bytes.len() > self.buf.len() {
            self.flush(tx).await;
        }
        let end = self.len + bytes.len();
        self.buf[self.len..end].copy_from_slice(bytes);
        self.len = end;
    }

    pub async fn flush(&mut self, tx: &mut LogUsbTx) {
        if self.len > 0 {
            let _ = AsyncWrite::write_all(tx, &self.buf[..self.len]).await;
            self.len = 0;
        }
    }
}
