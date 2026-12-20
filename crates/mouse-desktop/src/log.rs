//! Persistent JSONL diagnostic event log for the desktop workbench.

use serde_json::{Value, json};
use std::fs::{self, File, OpenOptions};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Clone, Default)]
pub struct Logger {
    file: Option<Arc<Mutex<File>>>,
    path: Option<PathBuf>,
}

impl Logger {
    pub fn noop() -> Self {
        Self::default()
    }

    pub fn open(dir: &Path) -> std::io::Result<Self> {
        fs::create_dir_all(dir)?;
        let path = dir.join("desktop.jsonl");
        let file = OpenOptions::new().create(true).append(true).open(&path)?;
        Ok(Self {
            file: Some(Arc::new(Mutex::new(file))),
            path: Some(path),
        })
    }

    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    pub fn record(&self, event: &str, details: Value) {
        let Some(lock) = &self.file else {
            return;
        };
        let ts_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_millis() as u64);
        let entry = json!({
            "ts_ms": ts_ms,
            "event": event,
            "details": details,
        });
        if let Ok(mut fh) = lock.lock() {
            let _ = writeln!(fh, "{entry}");
            let _ = fh.flush();
        }
    }
}
