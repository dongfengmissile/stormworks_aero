//! Diagnostic logging routed through `crate::core::host::log` (file in `UserData/logs/` under
//! `standalone`, `api.log` under `swml`).

#[cfg(feature = "standalone")]
use std::fs::{self, OpenOptions};
#[cfg(feature = "standalone")]
use std::io::Write;
#[cfg(feature = "standalone")]
use std::path::PathBuf;
#[cfg(feature = "standalone")]
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
#[cfg(all(feature = "standalone", feature = "logging"))]
use std::sync::OnceLock;
#[cfg(all(feature = "standalone", feature = "logging"))]
use std::time::Instant;

#[cfg(feature = "standalone")]
use crate::core::state::LOG_PATH;

#[cfg(all(feature = "standalone", feature = "logging"))]
static START: OnceLock<Instant> = OnceLock::new();

#[cfg(all(feature = "standalone", feature = "logging"))]
fn stamp() -> String {
    format!("[{} ms] ", START.get_or_init(Instant::now).elapsed().as_millis())
}
#[cfg(all(feature = "standalone", not(feature = "logging")))]
fn stamp() -> &'static str {
    ""
}

#[cfg(feature = "standalone")]
const LOG_BUDGET_BYTES: usize = 8 * 1024 * 1024;
#[cfg(feature = "standalone")]
static LOG_BYTES: AtomicUsize = AtomicUsize::new(0);
#[cfg(feature = "standalone")]
static LOG_CAPPED: AtomicBool = AtomicBool::new(false);

#[cfg(feature = "standalone")]
pub fn set_log_path(path: PathBuf) {
    #[cfg(feature = "logging")]
    START.get_or_init(Instant::now);
    let _ = fs::write(&path, b"");
    LOG_BYTES.store(0, Ordering::Relaxed);
    LOG_CAPPED.store(false, Ordering::Relaxed);
    if let Ok(mut slot) = LOG_PATH.lock() {
        *slot = Some(path);
    }
}

#[cfg(feature = "standalone")]
pub(crate) fn log_line_file(message: &str) {
    let slot = LOG_PATH.lock().unwrap_or_else(|poisoned| poisoned.into_inner());
    if let Some(path) = slot.as_ref() {
        if LOG_BYTES.load(Ordering::Relaxed) >= LOG_BUDGET_BYTES {
            if !LOG_CAPPED.swap(true, Ordering::Relaxed) {
                if let Ok(mut file) = OpenOptions::new().create(true).append(true).open(path) {
                    let _ = writeln!(file, "{}log budget of {} MB reached; further logging is disabled for this launch.", stamp(), LOG_BUDGET_BYTES / (1024 * 1024));
                }
            }
            return;
        }
        if let Ok(mut file) = OpenOptions::new().create(true).append(true).open(path) {
            let _ = writeln!(file, "{}{message}", stamp());
            let _ = file.flush();
            LOG_BYTES.fetch_add(message.len() + 24, Ordering::Relaxed);
        }
    }
}

pub fn log_line(message: &str) {
    crate::core::host::log(message);
}
