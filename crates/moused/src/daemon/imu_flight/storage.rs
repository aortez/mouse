//! Fixed slots keep retention bounded across restarts without a directory
//! scan or a mutable index. The temporary file has the same byte budget.
use mouse_brain::terrain::profiles::Clip;
use serde::Serialize;
#[cfg(unix)]
use std::os::unix::fs::{DirBuilderExt, MetadataExt, OpenOptionsExt};
use std::{
    fs::{self, DirBuilder, File, OpenOptions},
    io::{self, BufWriter, Read, Write},
    path::{Path, PathBuf},
    time::SystemTime,
};

const SLOTS: usize = 8;
const LIMIT: usize = 4 * 1024 * 1024;
const PREFIX: &[u8] = br#"{"schema":"mouse.imu.flight.v1","#;

#[derive(Serialize)]
struct Stored<'a> {
    #[serde(flatten)]
    clip: &'a Clip,
    started_unix_s: u64,
    dropped_total: u64,
}

/// Lock the private directory during selection and replacement. Reject a
/// symlink, a non-private directory or a directory owned by another user.
pub(super) fn prepare(dir: &Path) -> io::Result<File> {
    let mut builder = DirBuilder::new();
    #[cfg(unix)]
    builder.mode(0o700);
    builder.recursive(true).create(dir)?;
    let meta = fs::symlink_metadata(dir)?;
    if !meta.is_dir() {
        return Err(io::Error::other("invalid recorder directory"));
    }
    #[cfg(unix)]
    {
        // SAFETY: geteuid takes no arguments and has no preconditions.
        if meta.mode() & 0o077 != 0 || meta.uid() != unsafe { libc::geteuid() } {
            return Err(io::Error::other("unsafe recorder directory"));
        }
    }
    let handle = File::open(dir)?;
    handle.try_lock()?;
    Ok(handle)
}

fn has_header(path: &Path, meta: &fs::Metadata) -> io::Result<bool> {
    if !meta.is_file() || meta.len() < PREFIX.len() as u64 {
        return Ok(false);
    }
    let mut header = [0; PREFIX.len()];
    File::open(path)?.read_exact(&mut header)?;
    Ok(header == PREFIX)
}

fn slot(dir: &Path) -> io::Result<PathBuf> {
    let mut oldest: Option<(SystemTime, PathBuf)> = None;
    for i in 0..SLOTS {
        let path = dir.join(format!("clip-{i:02}.json"));
        let meta = match fs::symlink_metadata(&path) {
            Err(e) if e.kind() == io::ErrorKind::NotFound => return Ok(path),
            other => other?,
        };
        // Never follow a link or evict a foreign file in a reserved slot.
        if !has_header(&path, &meta)? {
            continue;
        }
        let modified = meta.modified()?;
        if oldest.as_ref().is_none_or(|(t, _)| modified < *t) {
            oldest = Some((modified, path));
        }
    }
    oldest
        .map(|(_, p)| p)
        .ok_or_else(|| io::Error::other("no available clip slot"))
}

struct Limited<W> {
    writer: W,
    left: usize,
}

impl<W: Write> Write for Limited<W> {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        if buf.len() > self.left {
            return Err(io::Error::other("clip exceeds storage budget"));
        }
        let n = self.writer.write(buf)?;
        self.left -= n;
        Ok(n)
    }
    fn flush(&mut self) -> io::Result<()> {
        self.writer.flush()
    }
}

pub(super) fn save(
    dir: &Path,
    started_unix_s: u64,
    dropped_total: u64,
    clip: &Clip,
) -> io::Result<()> {
    let directory = prepare(dir)?;
    let destination = slot(dir)?;
    let temp = dir.join(".pending");
    // This one name is reserved for crash recovery while the lock is held.
    match fs::symlink_metadata(&temp) {
        Ok(meta) if (meta.is_file() && meta.len() == 0) || has_header(&temp, &meta)? => {
            fs::remove_file(&temp)?
        }
        Ok(_) => return Err(io::Error::other("invalid pending file")),
        Err(e) if e.kind() == io::ErrorKind::NotFound => (),
        Err(e) => return Err(e),
    }
    let mut options = OpenOptions::new();
    #[cfg(unix)]
    options.mode(0o600);
    let file = options.create_new(true).write(true).open(&temp)?;
    let result = (|| {
        let mut out = BufWriter::new(Limited {
            writer: &file,
            left: LIMIT,
        });
        serde_json::to_writer(
            &mut out,
            &Stored {
                clip,
                started_unix_s,
                dropped_total,
            },
        )?;
        out.flush()?;
        file.sync_all()?;
        fs::rename(&temp, destination)?;
        directory.sync_all()
    })();
    if result.is_err() {
        let _ = fs::remove_file(temp);
    }
    result
}
