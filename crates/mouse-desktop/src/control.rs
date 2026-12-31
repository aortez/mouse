//! Local Unix-socket UI Control API server, client, and CLI (`mouse-desktop ctl`).
//!
//! Provides a same-user (`0600`) NDJSON request/response channel (one request line
//! per connection) so external CLI callers, automated functional tests, and operators
//! can inspect and drive every `mouse-desktop` mode, viewport, layer, inspector card,
//! simulator/live control, live screenshot capture, and docked Operator Chat session.

use std::collections::VecDeque;
use std::env;
use std::fs::{self, File, OpenOptions};
use std::io::{BufRead, BufReader, ErrorKind, Read, Write};
use std::os::unix::fs::{FileTypeExt, MetadataExt, PermissionsExt};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, mpsc};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use eframe::egui;
use serde_json::{Value, json};

const MAX_REQUEST_BYTES: usize = 256 * 1024;
const MAX_RESPONSE_BYTES: usize = 4 * 1024 * 1024;
const MAX_PENDING_REQUESTS: usize = 32;
const MAX_CONCURRENT_CLIENTS: usize = 8;
const SOCKET_IO_TIMEOUT: Duration = Duration::from_secs(5);
const DEFAULT_UI_DISPATCH_TIMEOUT: Duration = Duration::from_secs(15);
const MIN_UI_DISPATCH_TIMEOUT_MS: u64 = 50;
const MAX_UI_DISPATCH_TIMEOUT_MS: u64 = 30_000;
const ACCEPT_POLL_INTERVAL: Duration = Duration::from_millis(8);
const DEFAULT_CLIENT_TIMEOUT: Duration = Duration::from_secs(20);
const DEFAULT_WAIT_TIMEOUT: Duration = Duration::from_secs(180);

const REQ_PENDING: u8 = 0;
const REQ_CLAIMED: u8 = 1;
const REQ_EXPIRED: u8 = 2;

static STAGING_SEQ: AtomicU64 = AtomicU64::new(1);

/// Default user-private control socket path (`$MOUSE_DESKTOP_CONTROL_SOCKET`,
/// `$XDG_STATE_HOME/mouse-desktop/control.sock`, or
/// `$HOME/.local/state/mouse-desktop/control.sock`).
pub fn default_control_socket_path() -> Option<PathBuf> {
    if let Some(env_path) = env::var_os("MOUSE_DESKTOP_CONTROL_SOCKET").filter(|v| !v.is_empty()) {
        return Some(PathBuf::from(env_path));
    }
    if let Some(xdg) = env::var_os("XDG_STATE_HOME").filter(|v| !v.is_empty()) {
        return Some(
            PathBuf::from(xdg)
                .join("mouse-desktop")
                .join("control.sock"),
        );
    }
    env::var_os("HOME").filter(|v| !v.is_empty()).map(|home| {
        PathBuf::from(home)
            .join(".local/state/mouse-desktop")
            .join("control.sock")
    })
}

/// Error returned while binding the UI control socket.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BindError {
    AlreadyInUse(PathBuf),
    Other(String),
}

impl std::fmt::Display for BindError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::AlreadyInUse(p) => write!(
                f,
                "control socket {} is already in use by another process",
                p.display()
            ),
            Self::Other(msg) => f.write_str(msg),
        }
    }
}

/// One validated control request queued for execution on the `egui` UI thread.
pub struct PendingControlRequest {
    pub request: Value,
    pub deadline: Instant,
    state: Arc<AtomicU8>,
    reply_tx: mpsc::SyncSender<Value>,
}

impl PendingControlRequest {
    /// Atomically claim this request before execution.
    ///
    /// Returns `false` if the waiting client already timed out and cancelled it,
    /// guaranteeing timed-out requests never mutate state after expiration.
    pub fn try_claim(&self) -> bool {
        if Instant::now() >= self.deadline {
            let _ = self.state.compare_exchange(
                REQ_PENDING,
                REQ_EXPIRED,
                Ordering::SeqCst,
                Ordering::SeqCst,
            );
            return false;
        }
        self.state
            .compare_exchange(REQ_PENDING, REQ_CLAIMED, Ordering::SeqCst, Ordering::SeqCst)
            .is_ok()
    }

    pub fn respond_ok(self, result: Value) {
        let _ = self.reply_tx.send(json!({ "ok": true, "result": result }));
    }

    pub fn respond_err(self, error: impl Into<String>) {
        let _ = self
            .reply_tx
            .send(json!({ "ok": false, "error": error.into() }));
    }

    pub fn into_async_parts(self) -> (Value, Instant, mpsc::SyncSender<Value>) {
        (self.request, self.deadline, self.reply_tx)
    }
}

struct ServerShared {
    queue: Mutex<VecDeque<PendingControlRequest>>,
    egui_ctx: Mutex<Option<egui::Context>>,
    stop: AtomicBool,
    stop_lock: Mutex<()>,
    stop_cvar: Condvar,
    active_clients: AtomicUsize,
}

impl ServerShared {
    fn wake_ui(&self) {
        if let Ok(guard) = self.egui_ctx.lock()
            && let Some(ctx) = guard.as_ref()
        {
            ctx.request_repaint();
        }
    }
}

fn current_uid() -> Result<u32, BindError> {
    fs::metadata("/proc/self")
        .map(|m| m.uid())
        .map_err(|e| BindError::Other(format!("cannot determine current uid: {e}")))
}

fn lock_path_for(socket_path: &Path) -> PathBuf {
    let name = socket_path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("control.sock");
    let lock_name = format!(".{name}.lock");
    match socket_path.parent() {
        Some(parent) if !parent.as_os_str().is_empty() => parent.join(lock_name),
        _ => PathBuf::from(lock_name),
    }
}

fn acquire_socket_lock(socket_path: &Path, my_uid: u32) -> Result<File, BindError> {
    let lock_path = lock_path_for(socket_path);
    if let Ok(meta) = fs::symlink_metadata(&lock_path) {
        if !meta.file_type().is_file() {
            return Err(BindError::Other(format!(
                "refusing to use non-regular lock path {}",
                lock_path.display()
            )));
        }
        if meta.uid() != my_uid {
            return Err(BindError::Other(format!(
                "lock file {} is owned by uid {}, expected {}",
                lock_path.display(),
                meta.uid(),
                my_uid
            )));
        }
    }
    let file = OpenOptions::new()
        .create(true)
        .read(true)
        .write(true)
        .truncate(false)
        .open(&lock_path)
        .map_err(|e| {
            BindError::Other(format!(
                "cannot open control socket lock {}: {e}",
                lock_path.display()
            ))
        })?;
    let meta = file.metadata().map_err(|e| {
        BindError::Other(format!(
            "cannot stat control socket lock {}: {e}",
            lock_path.display()
        ))
    })?;
    if !meta.file_type().is_file() || meta.uid() != my_uid {
        return Err(BindError::Other(format!(
            "unexpected control socket lock metadata at {}",
            lock_path.display()
        )));
    }
    let _ = file.set_permissions(fs::Permissions::from_mode(0o600));
    file.lock().map_err(|e| {
        BindError::Other(format!(
            "cannot lock control socket lock {}: {e}",
            lock_path.display()
        ))
    })?;
    Ok(file)
}

fn validate_or_create_parent_dir(parent: &Path, my_uid: u32) -> Result<(), BindError> {
    if parent.as_os_str().is_empty() {
        return Ok(());
    }
    let existed = fs::symlink_metadata(parent).is_ok();
    if !existed {
        fs::create_dir_all(parent).map_err(|e| {
            BindError::Other(format!(
                "cannot create control socket directory {}: {e}",
                parent.display()
            ))
        })?;
        fs::set_permissions(parent, fs::Permissions::from_mode(0o700)).map_err(|e| {
            BindError::Other(format!(
                "cannot chmod control socket directory {} to 0700: {e}",
                parent.display()
            ))
        })?;
    }
    let meta = fs::symlink_metadata(parent).map_err(|e| {
        BindError::Other(format!(
            "cannot stat control socket directory {}: {e}",
            parent.display()
        ))
    })?;
    if !meta.file_type().is_dir() {
        return Err(BindError::Other(format!(
            "control socket parent {} must be a real directory (not a symlink)",
            parent.display()
        )));
    }
    let mode = meta.permissions().mode();
    let owned_by_me = meta.uid() == my_uid;
    let sticky_tmp = meta.uid() == 0 && (mode & 0o1000) != 0;
    if !owned_by_me && !sticky_tmp {
        return Err(BindError::Other(format!(
            "control socket directory {} is owned by uid {}, not current user {}",
            parent.display(),
            meta.uid(),
            my_uid
        )));
    }
    // Enforce private permissions on our dedicated `mouse-desktop` directory.
    if owned_by_me
        && parent.file_name().and_then(|n| n.to_str()) == Some("mouse-desktop")
        && (mode & 0o077) != 0
    {
        fs::set_permissions(parent, fs::Permissions::from_mode(0o700)).map_err(|e| {
            BindError::Other(format!(
                "cannot tighten permissions on {} to 0700: {e}",
                parent.display()
            ))
        })?;
    }
    Ok(())
}

/// Background Unix-domain socket listener forwarding NDJSON control requests to `MouseApp`.
pub struct ControlServer {
    path: PathBuf,
    uid: u32,
    inode: Option<(u64, u64)>,
    shared: Arc<ServerShared>,
    accept_thread: Option<JoinHandle<()>>,
}

impl ControlServer {
    /// Bind a user-private (`0600`) Unix socket at `path` and spawn the listener thread.
    ///
    /// Safety guarantees:
    /// - Validates parent directory ownership and refuses symlinked parent/target paths.
    /// - Serializes bind and cleanup with a per-socket advisory lock file.
    /// - Recovers an existing socket ONLY when owned by the current user and a stream
    ///   connect returns `ECONNREFUSED` (never unlinks live stream or datagram sockets).
    /// - Stages the new socket with `0600` permissions before publishing it at `path`.
    pub fn bind(path: PathBuf) -> Result<Self, BindError> {
        if path.as_os_str().is_empty() {
            return Err(BindError::Other(
                "control socket path cannot be empty".into(),
            ));
        }
        let my_uid = current_uid()?;
        if let Some(parent) = path.parent() {
            validate_or_create_parent_dir(parent, my_uid)?;
        }

        let _lock = acquire_socket_lock(&path, my_uid)?;

        let mut stale_to_replace = false;
        if let Ok(meta) = fs::symlink_metadata(&path) {
            if !meta.file_type().is_socket() {
                return Err(BindError::Other(format!(
                    "refusing to replace non-socket path {}",
                    path.display()
                )));
            }
            if meta.uid() != my_uid {
                return Err(BindError::Other(format!(
                    "refusing to touch control socket {} owned by uid {}",
                    path.display(),
                    meta.uid()
                )));
            }
            match UnixStream::connect(&path) {
                Ok(_) => return Err(BindError::AlreadyInUse(path)),
                Err(err) if err.kind() == ErrorKind::ConnectionRefused => {
                    stale_to_replace = true;
                }
                Err(err) => {
                    // Live SOCK_DGRAM sockets return EPROTOTYPE, saturated listeners
                    // return EAGAIN, and other errors are not proof of a dead endpoint.
                    let raw = err.raw_os_error();
                    if raw == Some(91) || err.kind() == ErrorKind::WouldBlock {
                        return Err(BindError::AlreadyInUse(path));
                    }
                    return Err(BindError::Other(format!(
                        "existing socket {} could not be verified stale: {err}",
                        path.display()
                    )));
                }
            }
        }

        let seq = STAGING_SEQ.fetch_add(1, Ordering::Relaxed);
        let staging_name = format!(".mdctl-{}-{seq}", std::process::id());
        let staging_path = match path.parent() {
            Some(parent) if !parent.as_os_str().is_empty() => parent.join(staging_name),
            _ => PathBuf::from(staging_name),
        };
        let _ = fs::remove_file(&staging_path);

        let listener = UnixListener::bind(&staging_path).map_err(|e| {
            BindError::Other(format!(
                "cannot bind control socket {}: {e}",
                path.display()
            ))
        })?;
        if let Err(e) = fs::set_permissions(&staging_path, fs::Permissions::from_mode(0o600)) {
            let _ = fs::remove_file(&staging_path);
            return Err(BindError::Other(format!(
                "cannot chmod control socket {}: {e}",
                path.display()
            )));
        }
        if let Err(e) = listener.set_nonblocking(true) {
            let _ = fs::remove_file(&staging_path);
            return Err(BindError::Other(format!(
                "cannot set nonblocking mode on control socket {}: {e}",
                path.display()
            )));
        }

        let inode = fs::symlink_metadata(&staging_path)
            .ok()
            .map(|m| (m.dev(), m.ino()));

        if stale_to_replace {
            // Re-verify before atomic rename replacement.
            if let Ok(meta) = fs::symlink_metadata(&path)
                && (!meta.file_type().is_socket() || meta.uid() != my_uid)
            {
                let _ = fs::remove_file(&staging_path);
                return Err(BindError::Other(format!(
                    "path {} changed before socket publication",
                    path.display()
                )));
            }
        }

        if let Err(e) = fs::rename(&staging_path, &path) {
            let _ = fs::remove_file(&staging_path);
            return Err(BindError::Other(format!(
                "cannot publish control socket {}: {e}",
                path.display()
            )));
        }

        let shared = Arc::new(ServerShared {
            queue: Mutex::new(VecDeque::new()),
            egui_ctx: Mutex::new(None),
            stop: AtomicBool::new(false),
            stop_lock: Mutex::new(()),
            stop_cvar: Condvar::new(),
            active_clients: AtomicUsize::new(0),
        });

        let thread_shared = Arc::clone(&shared);
        let accept_thread = thread::Builder::new()
            .name("mouse-desktop-ctl".into())
            .spawn(move || accept_loop(listener, thread_shared))
            .map_err(|e| {
                if let Some(expected) = inode
                    && let Ok(meta) = fs::symlink_metadata(&path)
                    && meta.file_type().is_socket()
                    && (meta.dev(), meta.ino()) == expected
                {
                    let _ = fs::remove_file(&path);
                }
                BindError::Other(format!("cannot spawn control socket thread: {e}"))
            })?;

        Ok(Self {
            path,
            uid: my_uid,
            inode,
            shared,
            accept_thread: Some(accept_thread),
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Register the `egui::Context` so incoming socket requests immediately wake idle frames.
    pub fn set_egui_ctx(&self, ctx: egui::Context) {
        if let Ok(mut guard) = self.shared.egui_ctx.lock() {
            *guard = Some(ctx);
        }
        let has_pending = self
            .shared
            .queue
            .lock()
            .map(|q| !q.is_empty())
            .unwrap_or(false);
        if has_pending {
            self.shared.wake_ui();
        }
    }

    /// Drain all queued requests on the UI thread.
    pub fn drain_requests(&self) -> Vec<PendingControlRequest> {
        match self.shared.queue.lock() {
            Ok(mut q) => q.drain(..).collect(),
            Err(_) => Vec::new(),
        }
    }
}

impl Drop for ControlServer {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        {
            let _guard = self.shared.stop_lock.lock();
            self.shared.stop_cvar.notify_all();
        }
        if let Some(handle) = self.accept_thread.take() {
            let _ = handle.join();
        }
        if let Ok(mut q) = self.shared.queue.lock() {
            while let Some(req) = q.pop_front() {
                if req.try_claim() {
                    req.respond_err("mouse-desktop is shutting down");
                }
            }
        }
        // Only remove the socket file if it still refers to our own bound inode,
        // serialized with concurrent bind attempts via the lock file.
        let _lock = acquire_socket_lock(&self.path, self.uid).ok();
        if let Some(expected) = self.inode
            && let Ok(meta) = fs::symlink_metadata(&self.path)
            && meta.file_type().is_socket()
            && meta.uid() == self.uid
            && (meta.dev(), meta.ino()) == expected
        {
            let _ = fs::remove_file(&self.path);
        }
    }
}

struct ActiveClientGuard<'a>(&'a AtomicUsize);

impl Drop for ActiveClientGuard<'_> {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::SeqCst);
    }
}

fn accept_loop(listener: UnixListener, shared: Arc<ServerShared>) {
    loop {
        if shared.stop.load(Ordering::SeqCst) {
            break;
        }
        match listener.accept() {
            Ok((stream, _)) => {
                if shared.stop.load(Ordering::SeqCst) {
                    break;
                }
                let prev = shared.active_clients.fetch_add(1, Ordering::SeqCst);
                if prev >= MAX_CONCURRENT_CLIENTS {
                    shared.active_clients.fetch_sub(1, Ordering::SeqCst);
                    let mut stream = stream;
                    let _ = stream.set_nonblocking(false);
                    let _ = stream.set_write_timeout(Some(SOCKET_IO_TIMEOUT));
                    let _ = write_json_line(
                        &mut stream,
                        &json!({"ok": false, "error": "too many concurrent control connections"}),
                    );
                    continue;
                }
                let client_shared = Arc::clone(&shared);
                let spawn_res = thread::Builder::new()
                    .name("mouse-desktop-ctl-client".into())
                    .spawn(move || {
                        let _guard = ActiveClientGuard(&client_shared.active_clients);
                        handle_client(stream, &client_shared);
                    });
                if spawn_res.is_err() {
                    shared.active_clients.fetch_sub(1, Ordering::SeqCst);
                }
            }
            Err(err) if err.kind() == ErrorKind::WouldBlock => {
                let Ok(guard) = shared.stop_lock.lock() else {
                    break;
                };
                if shared.stop.load(Ordering::SeqCst) {
                    break;
                }
                let _ = shared.stop_cvar.wait_timeout(guard, ACCEPT_POLL_INTERVAL);
            }
            Err(_) => {
                if shared.stop.load(Ordering::SeqCst) {
                    break;
                }
                thread::sleep(ACCEPT_POLL_INTERVAL);
            }
        }
    }
}

fn handle_client(mut stream: UnixStream, shared: &ServerShared) {
    let _ = stream.set_nonblocking(false);
    let _ = stream.set_read_timeout(Some(SOCKET_IO_TIMEOUT));
    let _ = stream.set_write_timeout(Some(SOCKET_IO_TIMEOUT));

    let line = match read_capped_line(&stream, MAX_REQUEST_BYTES) {
        Ok(Some(line)) => line,
        Ok(None) => return,
        Err(err) => {
            let _ = write_json_line(&mut stream, &json!({"ok": false, "error": err}));
            return;
        }
    };

    let request: Value = match serde_json::from_str::<Value>(&line) {
        Ok(v) if v.is_object() => v,
        Ok(_) => {
            let _ = write_json_line(
                &mut stream,
                &json!({"ok": false, "error": "control request must be a JSON object"}),
            );
            return;
        }
        Err(err) => {
            let _ = write_json_line(
                &mut stream,
                &json!({"ok": false, "error": format!("invalid JSON request: {err}")}),
            );
            return;
        }
    };

    if shared.stop.load(Ordering::SeqCst) {
        let _ = write_json_line(
            &mut stream,
            &json!({"ok": false, "error": "mouse-desktop is shutting down"}),
        );
        return;
    }

    let timeout = request
        .get("timeout_ms")
        .and_then(Value::as_u64)
        .map(|ms| {
            Duration::from_millis(ms.clamp(MIN_UI_DISPATCH_TIMEOUT_MS, MAX_UI_DISPATCH_TIMEOUT_MS))
        })
        .unwrap_or(DEFAULT_UI_DISPATCH_TIMEOUT);
    let deadline = Instant::now() + timeout;
    let state = Arc::new(AtomicU8::new(REQ_PENDING));
    let (reply_tx, reply_rx) = mpsc::sync_channel(1);
    {
        let Ok(mut q) = shared.queue.lock() else {
            let _ = write_json_line(
                &mut stream,
                &json!({"ok": false, "error": "control queue poisoned"}),
            );
            return;
        };
        if q.len() >= MAX_PENDING_REQUESTS {
            let _ = write_json_line(
                &mut stream,
                &json!({"ok": false, "error": "control request queue is full"}),
            );
            return;
        }
        q.push_back(PendingControlRequest {
            request,
            deadline,
            state: Arc::clone(&state),
            reply_tx,
        });
    }
    shared.wake_ui();

    let wait_dur = deadline.saturating_duration_since(Instant::now());
    let response = match reply_rx.recv_timeout(wait_dur) {
        Ok(resp) => resp,
        Err(mpsc::RecvTimeoutError::Timeout) => {
            match state.compare_exchange(
                REQ_PENDING,
                REQ_EXPIRED,
                Ordering::SeqCst,
                Ordering::SeqCst,
            ) {
                Ok(_) => json!({
                    "ok": false,
                    "error": "timed out waiting for mouse-desktop UI thread (cancelled before execution)",
                    "cancelled": true,
                }),
                Err(_) => match reply_rx.try_recv() {
                    Ok(resp) => resp,
                    Err(_) => json!({
                        "ok": false,
                        "error": "timed out after mouse-desktop started executing request (outcome indeterminate)",
                        "indeterminate": true,
                    }),
                },
            }
        }
        Err(mpsc::RecvTimeoutError::Disconnected) => {
            json!({"ok": false, "error": "mouse-desktop closed before answering request"})
        }
    };
    let _ = write_json_line(&mut stream, &response);
}

fn read_capped_line(stream: &UnixStream, max_bytes: usize) -> Result<Option<String>, String> {
    let mut reader = BufReader::new(stream.take((max_bytes + 1) as u64));
    let mut buf = Vec::new();
    let n = reader
        .read_until(b'\n', &mut buf)
        .map_err(|e| format!("failed reading control message: {e}"))?;
    if n == 0 {
        return Ok(None);
    }
    if buf.len() > max_bytes {
        return Err(format!("control message exceeds {max_bytes} byte limit"));
    }
    let text = String::from_utf8(buf).map_err(|e| format!("control message is not UTF-8: {e}"))?;
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return Ok(None);
    }
    Ok(Some(trimmed.to_owned()))
}

fn write_json_line(stream: &mut UnixStream, value: &Value) -> std::io::Result<()> {
    let mut line = serde_json::to_string(value)
        .unwrap_or_else(|_| r#"{"ok":false,"error":"serialization error"}"#.to_owned());
    line.push('\n');
    stream.write_all(line.as_bytes())?;
    stream.flush()
}

/// Send one JSON control request to a running `mouse-desktop` socket and return the parsed envelope.
pub fn send_request(
    socket_path: &Path,
    request: &Value,
    timeout: Duration,
) -> Result<Value, String> {
    let mut stream = UnixStream::connect(socket_path).map_err(|e| {
        format!(
            "cannot connect to mouse-desktop control socket {}: {e}",
            socket_path.display()
        )
    })?;
    let _ = stream.set_read_timeout(Some(timeout));
    let _ = stream.set_write_timeout(Some(timeout));
    write_json_line(&mut stream, request)
        .map_err(|e| format!("failed writing control request: {e}"))?;
    let line = read_capped_line(&stream, MAX_RESPONSE_BYTES)?
        .ok_or_else(|| "mouse-desktop closed control socket without replying".to_owned())?;
    serde_json::from_str(&line).map_err(|e| format!("invalid JSON response from desktop: {e}"))
}

// ---------------------------------------------------------------------------
// CLI (`mouse-desktop ctl ...`)
// ---------------------------------------------------------------------------

const CTL_HELP: &str = "Usage: mouse-desktop ctl [OPTIONS] <COMMAND> [ARGS...]

Control and inspect a running mouse-desktop window over its local UI control socket.

Global options:
  --socket PATH          Control socket path (default: $MOUSE_DESKTOP_CONTROL_SOCKET,
                         $XDG_STATE_HOME/mouse-desktop/control.sock, or
                         ~/.local/state/mouse-desktop/control.sock)
  --timeout SECS         Request / wait timeout in seconds
  --raw                  Print the raw {\"ok\":...} JSON envelope instead of unwrapped result
  -h, --help             Print this help message

Commands:
  ping
  state
  mode <patrol|playground|recorded|live|motion-lab>
  view <map|split|fpv>
  fpv [--source camera|sensors_3d|arena] [--camera-view first_person|chase|orbit] [--pip on|off]
  zen <on|off>
  fit
  layer <name> <on|off>
  inspector [--secondary on|off] [--collapse CARD] [--expand CARD]
            [--move-column CARD] [--move-up CARD] [--move-down CARD]
            [--camera-rot 0|90|180|270] [--reset]
  timeline [--step N | --delta N] [--play | --pause] [--speed F]
  playground <single-scan|toggle-west-box|checkpoint|restore|reset|
              layout NAME|controller NAME|drive-to X Y|stop-drive|live-scanning on|off|
              localization wheels|inertial|fused ideal|slip|drift|
              auto-explore on|off|cruise on|off>
  playground mission <new|add X Y|undo|return on|off|start|pause|resume|skip|home|cancel>
  playground mission explore [seconds] [nearest|geometry|lookahead]
  live <connect [TARGET]|disconnect|stop|integrate on|off|pose X Y DEG|console-page PAGE>
  arena <status|stream on|off|allow-mouse on|off|mock-frame [clear|W H R G B|FILE]>
  screenshot <PATH.png>
  chat state [--turns]
  chat open | hide
  chat connect [--profile NAME | --demo] [--wait] [--timeout S]
  chat disconnect
  chat new-session
  chat select-session <SESSION_ID>
  chat motion-mode <read_only|armed>
  chat send <PROMPT...> [--session ID] [--wait] [--timeout S]
  chat queue-prompt <PROMPT...>
  chat stop [--turn-id ID]
  chat behavior start <explorer|return_home> [--max-stops N] [--no-return-home]
  chat behavior <pause|resume|stop|dismiss>
  chat proposal <confirm|refresh|discard> <TURN_ID> <CARD_ID>
  chat notes | save-notes <TEXT...> | clear-notes
  chat estop | confirm-unplugged
  raw <JSON>
  quit";

/// Entry point for `mouse-desktop ctl ...`.
pub fn run_ctl(args: &[String]) -> ExitCode {
    match run_ctl_inner(args) {
        Ok(Some(output)) => {
            println!("{output}");
            ExitCode::SUCCESS
        }
        Ok(None) => ExitCode::SUCCESS,
        Err((code, msg)) => {
            eprintln!("{msg}");
            ExitCode::from(code)
        }
    }
}

fn run_ctl_inner(args: &[String]) -> Result<Option<String>, (u8, String)> {
    if args.is_empty() || args.iter().any(|a| a == "-h" || a == "--help") {
        println!("{CTL_HELP}");
        return Ok(None);
    }

    let mut socket_path: Option<PathBuf> = None;
    let mut timeout_s: Option<u64> = None;
    let mut raw_output = false;
    let mut idx = 0;

    while idx < args.len() {
        match args[idx].as_str() {
            "--socket" => {
                let val = args
                    .get(idx + 1)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| (2, "--socket requires a path".to_owned()))?;
                socket_path = Some(PathBuf::from(val));
                idx += 2;
            }
            "--timeout" => {
                let val = args
                    .get(idx + 1)
                    .ok_or_else(|| (2, "--timeout requires seconds".to_owned()))?;
                let secs = val
                    .parse::<u64>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or_else(|| (2, "--timeout requires a positive integer".to_owned()))?;
                timeout_s = Some(secs);
                idx += 2;
            }
            "--raw" => {
                raw_output = true;
                idx += 1;
            }
            other if other.starts_with('-') => {
                return Err((2, format!("unknown ctl option {other}\n\n{CTL_HELP}")));
            }
            _ => break,
        }
    }

    let rest = &args[idx..];
    if rest.is_empty() {
        println!("{CTL_HELP}");
        return Ok(None);
    }

    let socket = socket_path
        .or_else(default_control_socket_path)
        .ok_or_else(|| {
            (
                2,
                "cannot determine control socket path (pass --socket)".to_owned(),
            )
        })?;

    let req_timeout = timeout_s
        .map(Duration::from_secs)
        .unwrap_or(DEFAULT_CLIENT_TIMEOUT);
    let wait_timeout = timeout_s
        .map(Duration::from_secs)
        .unwrap_or(DEFAULT_WAIT_TIMEOUT);

    if rest[0] == "chat" && rest.len() >= 2 && rest[1] == "connect" {
        return run_chat_connect_cli(&socket, &rest[2..], req_timeout, wait_timeout, raw_output);
    }
    if rest[0] == "chat" && rest.len() >= 2 && rest[1] == "send" {
        return run_chat_send_cli(&socket, &rest[2..], req_timeout, wait_timeout, raw_output);
    }

    let request = parse_ctl_request(rest).map_err(|e| (2, e))?;
    let resp = send_request(&socket, &request, req_timeout).map_err(|e| (1, e))?;
    format_cli_response(&resp, raw_output)
}

fn format_cli_response(resp: &Value, raw_output: bool) -> Result<Option<String>, (u8, String)> {
    let ok = resp.get("ok").and_then(Value::as_bool).unwrap_or(false);
    if raw_output {
        let text = serde_json::to_string_pretty(resp).unwrap_or_else(|_| resp.to_string());
        if ok {
            return Ok(Some(text));
        }
        return Err((1, text));
    }
    if ok {
        let result = resp.get("result").unwrap_or(&Value::Null);
        let text = serde_json::to_string_pretty(result).unwrap_or_else(|_| result.to_string());
        Ok(Some(text))
    } else {
        let err = resp
            .get("error")
            .and_then(Value::as_str)
            .unwrap_or("control request failed");
        Err((1, format!("error: {err}")))
    }
}

fn remaining_before(deadline: Instant, msg: &str) -> Result<Duration, (u8, String)> {
    let now = Instant::now();
    if now >= deadline {
        return Err((1, msg.to_owned()));
    }
    Ok(deadline.saturating_duration_since(now))
}

fn run_chat_connect_cli(
    socket: &Path,
    args: &[String],
    req_timeout: Duration,
    default_wait: Duration,
    raw_output: bool,
) -> Result<Option<String>, (u8, String)> {
    let mut profile: Option<String> = None;
    let mut demo = false;
    let mut wait = false;
    let mut wait_timeout = default_wait;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--profile" => {
                let v = args
                    .get(i + 1)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| (2, "--profile requires a value".to_owned()))?;
                profile = Some(v.clone());
                i += 2;
            }
            "--demo" => {
                demo = true;
                i += 1;
            }
            "--wait" => {
                wait = true;
                i += 1;
            }
            "--timeout" => {
                let v = args
                    .get(i + 1)
                    .ok_or_else(|| (2, "--timeout requires seconds".to_owned()))?;
                let secs = v
                    .parse::<u64>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or_else(|| (2, "--timeout requires a positive integer".to_owned()))?;
                wait_timeout = Duration::from_secs(secs);
                i += 2;
            }
            other => {
                return Err((2, format!("unknown chat connect option {other}")));
            }
        }
    }

    let deadline = Instant::now() + if wait { wait_timeout } else { req_timeout };
    let initial_timeout = if wait {
        remaining_before(deadline, "timed out waiting for Operator Chat to connect")?
            .min(req_timeout)
    } else {
        req_timeout
    };

    let mut req = json!({
        "cmd": "chat.connect",
        "demo": demo,
        "timeout_ms": (initial_timeout.as_millis() as u64).max(MIN_UI_DISPATCH_TIMEOUT_MS),
    });
    if let Some(p) = profile {
        req["profile"] = Value::String(p);
    }
    let resp = send_request(socket, &req, initial_timeout).map_err(|e| (1, e))?;
    if !resp.get("ok").and_then(Value::as_bool).unwrap_or(false) || !wait {
        return format_cli_response(&resp, raw_output);
    }
    if Instant::now() >= deadline {
        return Err((
            1,
            "timed out waiting for Operator Chat to become ready".into(),
        ));
    }
    if resp["result"].get("ready").and_then(Value::as_bool) == Some(true) {
        return format_cli_response(&resp, raw_output);
    }

    let mut last_banner = String::new();
    loop {
        let timeout_msg = format!(
            "timed out waiting for Operator Chat to become ready (last status: {})",
            if last_banner.is_empty() {
                "connecting"
            } else {
                &last_banner
            }
        );
        let rem = remaining_before(deadline, &timeout_msg)?;
        let io_timeout = rem.min(req_timeout);
        let state_resp = send_request(
            socket,
            &json!({
                "cmd": "chat.state",
                "include_turns": false,
                "timeout_ms": (io_timeout.as_millis() as u64).max(MIN_UI_DISPATCH_TIMEOUT_MS),
            }),
            io_timeout,
        )
        .map_err(|e| (1, e))?;
        remaining_before(deadline, &timeout_msg)?;
        if !state_resp
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false)
        {
            return format_cli_response(&state_resp, raw_output);
        }
        let result = &state_resp["result"];
        if let Some(err) = result.get("connect_error").and_then(Value::as_str) {
            return Err((1, format!("chat connect error: {err}")));
        }
        if let Some(err) = result.get("error").and_then(Value::as_str) {
            return Err((1, format!("chat error: {err}")));
        }
        if let Some(banner) = result.get("status_banner").and_then(Value::as_str)
            && banner != last_banner
        {
            eprintln!("[chat] {banner}");
            last_banner = banner.to_owned();
        }
        if result.get("ready").and_then(Value::as_bool) == Some(true) {
            return format_cli_response(&state_resp, raw_output);
        }
        let sleep_dur = remaining_before(deadline, &timeout_msg)?.min(Duration::from_millis(150));
        thread::sleep(sleep_dur);
    }
}

fn run_chat_send_cli(
    socket: &Path,
    args: &[String],
    req_timeout: Duration,
    default_wait: Duration,
    raw_output: bool,
) -> Result<Option<String>, (u8, String)> {
    let mut prompt_parts: Vec<String> = Vec::new();
    let mut session_id: Option<String> = None;
    let mut wait = false;
    let mut wait_timeout = default_wait;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--session" => {
                let v = args
                    .get(i + 1)
                    .filter(|s| !s.is_empty())
                    .ok_or_else(|| (2, "--session requires a session id".to_owned()))?;
                session_id = Some(v.clone());
                i += 2;
            }
            "--wait" => {
                wait = true;
                i += 1;
            }
            "--timeout" => {
                let v = args
                    .get(i + 1)
                    .ok_or_else(|| (2, "--timeout requires seconds".to_owned()))?;
                let secs = v
                    .parse::<u64>()
                    .ok()
                    .filter(|&n| n >= 1)
                    .ok_or_else(|| (2, "--timeout requires a positive integer".to_owned()))?;
                wait_timeout = Duration::from_secs(secs);
                i += 2;
            }
            other => {
                prompt_parts.push(other.to_owned());
                i += 1;
            }
        }
    }
    let prompt = prompt_parts.join(" ");
    if prompt.trim().is_empty() {
        return Err((2, "chat send requires a non-empty prompt".to_owned()));
    }

    let deadline = Instant::now() + if wait { wait_timeout } else { req_timeout };
    let initial_timeout = if wait {
        remaining_before(deadline, "timed out sending chat prompt")?.min(req_timeout)
    } else {
        req_timeout
    };

    let mut req = json!({
        "cmd": "chat.send",
        "prompt": prompt,
        "timeout_ms": (initial_timeout.as_millis() as u64).max(MIN_UI_DISPATCH_TIMEOUT_MS),
    });
    if let Some(sid) = session_id {
        req["session_id"] = Value::String(sid);
    }
    let resp = send_request(socket, &req, initial_timeout).map_err(|e| (1, e))?;
    if !resp.get("ok").and_then(Value::as_bool).unwrap_or(false) || !wait {
        return format_cli_response(&resp, raw_output);
    }

    let timeout_msg = "timed out waiting for chat turn to finish";
    remaining_before(deadline, timeout_msg)?;

    let dispatched_sid = resp["result"]["session_id"]
        .as_str()
        .map(ToOwned::to_owned)
        .ok_or_else(|| {
            (
                1,
                "chat.send did not return a session_id to track".to_owned(),
            )
        })?;
    let dispatched_tid = resp["result"]["turn_id"]
        .as_str()
        .map(ToOwned::to_owned)
        .ok_or_else(|| (1, "chat.send did not return a turn_id to track".to_owned()))?;

    let mut last_status = String::new();
    loop {
        let rem = remaining_before(deadline, timeout_msg)?;
        let io_timeout = rem.min(req_timeout);
        let turn_resp = send_request(
            socket,
            &json!({
                "cmd": "chat.turn",
                "session_id": dispatched_sid,
                "turn_id": dispatched_tid,
                "timeout_ms": (io_timeout.as_millis() as u64).max(MIN_UI_DISPATCH_TIMEOUT_MS),
            }),
            io_timeout,
        )
        .map_err(|e| (1, e))?;
        remaining_before(deadline, timeout_msg)?;

        if !turn_resp
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false)
        {
            return format_cli_response(&turn_resp, raw_output);
        }

        let result = &turn_resp["result"];
        if let Some(status) = result.get("live_status").and_then(Value::as_str)
            && status != last_status
        {
            eprintln!("[chat] {status}");
            last_status = status.to_owned();
        }

        if result.get("found").and_then(Value::as_bool) == Some(true) {
            let turn = &result["turn"];
            let status = turn
                .get("status")
                .and_then(Value::as_str)
                .unwrap_or("running");
            match status {
                "running" => {}
                "completed" => {
                    let envelope = json!({
                        "ok": true,
                        "result": {
                            "session_id": dispatched_sid,
                            "turn": turn,
                        }
                    });
                    return format_cli_response(&envelope, raw_output);
                }
                "failed" => {
                    let detail = turn
                        .get("error")
                        .and_then(Value::as_str)
                        .or_else(|| turn.get("stop_reason").and_then(Value::as_str))
                        .unwrap_or("chat turn failed");
                    let envelope = json!({
                        "ok": false,
                        "error": format!("chat turn failed: {detail}"),
                        "result": {
                            "session_id": dispatched_sid,
                            "turn": turn,
                        }
                    });
                    return format_cli_response(&envelope, raw_output);
                }
                "stopped" => {
                    let detail = turn
                        .get("stop_reason")
                        .and_then(Value::as_str)
                        .unwrap_or("stopped");
                    let envelope = json!({
                        "ok": false,
                        "error": format!("chat turn stopped ({detail})"),
                        "result": {
                            "session_id": dispatched_sid,
                            "turn": turn,
                        }
                    });
                    return format_cli_response(&envelope, raw_output);
                }
                other => {
                    return Err((1, format!("unexpected chat turn status '{other}'")));
                }
            }
        } else if result.get("session_changed").and_then(Value::as_bool) == Some(true) {
            return Err((
                1,
                format!(
                    "chat session switched away from '{dispatched_sid}' while waiting for turn '{dispatched_tid}'"
                ),
            ));
        } else if result.get("connected").and_then(Value::as_bool) == Some(false) {
            return Err((
                1,
                "Operator Chat disconnected while waiting for turn".into(),
            ));
        }

        let sleep_dur = remaining_before(deadline, timeout_msg)?.min(Duration::from_millis(200));
        thread::sleep(sleep_dur);
    }
}

fn parse_bool_flag(raw: &str) -> Result<bool, String> {
    match raw {
        "on" | "true" | "1" | "yes" => Ok(true),
        "off" | "false" | "0" | "no" => Ok(false),
        other => Err(format!("expected on|off or true|false, got {other}")),
    }
}

fn parse_mission(args: &[String]) -> Result<mouse_sim::mission::Action, String> {
    use mouse_sim::mission::Action;
    let coordinate = |value: &str| {
        value
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .ok_or("mission add requires finite X Y in metres")
    };
    match args {
        [action, options @ ..] if action == "explore" && options.len() <= 2 => {
            let seconds = options.first()
                .map_or(Ok(60), |s| s.parse::<u16>())
                .map_err(|_| "Expected whole seconds")?;
            let name = options.get(1).map_or("lookahead", String::as_str);
            let strategy = serde_json::from_value(json!(name))
                .map_err(|_| "Expected nearest, geometry or lookahead")?;
            Ok(Action::Explore { seconds, strategy })
        }
        [action, value] if action == "return" => Ok(Action::Return(parse_bool_flag(value)?)),
        [action, x, y] if action == "add" => Ok(Action::Add([coordinate(x)?, coordinate(y)?])),
        [action] => serde_json::from_value(json!(action))
            .map_err(|_| format!("Invalid mission action or missing arguments for {action}")),
        _ => Err("Expected mission new, add X Y, undo, return on|off, start, explore [seconds] [strategy], pause, resume, skip, home or cancel".into()),
    }
}

/// Convert `mouse-desktop ctl` subcommand arguments into a wire JSON request.
pub fn parse_ctl_request(args: &[String]) -> Result<Value, String> {
    let cmd = args
        .first()
        .map(String::as_str)
        .ok_or_else(|| "missing ctl command".to_owned())?;
    let rest = &args[1..];

    match cmd {
        "ping" => Ok(json!({ "cmd": "ping" })),
        "state" => Ok(json!({ "cmd": "state" })),
        "fit" => Ok(json!({ "cmd": "fit_view" })),
        "quit" => Ok(json!({ "cmd": "quit" })),
        "mode" => {
            let mode = rest.first().ok_or_else(|| {
                "mode requires <patrol|playground|recorded|live|motion-lab>".to_owned()
            })?;
            Ok(json!({ "cmd": "set_mode", "mode": mode }))
        }
        "view" => {
            let view = rest
                .first()
                .ok_or_else(|| "view requires <map|split|fpv>".to_owned())?;
            Ok(json!({ "cmd": "set_view", "view": view }))
        }
        "zen" => {
            let enabled = parse_bool_flag(
                rest.first()
                    .map(String::as_str)
                    .ok_or_else(|| "zen requires <on|off>".to_owned())?,
            )?;
            Ok(json!({ "cmd": "set_zen", "enabled": enabled }))
        }
        "fpv" => {
            let mut req = json!({ "cmd": "set_live_fpv" });
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--source" => {
                        let v = rest.get(i + 1).ok_or_else(|| {
                            "--source requires camera|sensors_3d|arena".to_owned()
                        })?;
                        req["source"] = Value::String(v.clone());
                        i += 2;
                    }
                    "--camera-view" => {
                        let v = rest.get(i + 1).ok_or_else(|| {
                            "--camera-view requires first_person|chase|orbit".to_owned()
                        })?;
                        req["camera_view"] = Value::String(v.clone());
                        i += 2;
                    }
                    "--pip" => {
                        let v = rest
                            .get(i + 1)
                            .ok_or_else(|| "--pip requires on|off".to_owned())?;
                        req["pip"] = Value::Bool(parse_bool_flag(v)?);
                        i += 2;
                    }
                    other => return Err(format!("unknown fpv option {other}")),
                }
            }
            if req.as_object().is_none_or(|m| m.len() <= 1) {
                return Err("fpv requires at least one of --source, --camera-view, --pip".into());
            }
            Ok(req)
        }
        "layer" => {
            if rest.len() != 2 {
                return Err("layer requires <name> <on|off>".into());
            }
            let enabled = parse_bool_flag(&rest[1])?;
            Ok(json!({ "cmd": "set_layer", "layer": rest[0], "enabled": enabled }))
        }
        "inspector" => {
            let mut req = json!({ "cmd": "inspector.set" });
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--secondary" => {
                        let v = rest
                            .get(i + 1)
                            .ok_or_else(|| "--secondary requires on|off".to_owned())?;
                        req["secondary_open"] = Value::Bool(parse_bool_flag(v)?);
                        i += 2;
                    }
                    "--collapse" => {
                        let card = rest
                            .get(i + 1)
                            .ok_or_else(|| "--collapse requires a card key".to_owned())?;
                        req["collapse"] = json!({ "card": card, "collapsed": true });
                        i += 2;
                    }
                    "--expand" => {
                        let card = rest
                            .get(i + 1)
                            .ok_or_else(|| "--expand requires a card key".to_owned())?;
                        req["collapse"] = json!({ "card": card, "collapsed": false });
                        i += 2;
                    }
                    "--move-column" => {
                        let card = rest
                            .get(i + 1)
                            .ok_or_else(|| "--move-column requires a card key".to_owned())?;
                        req["move_column"] = Value::String(card.clone());
                        i += 2;
                    }
                    "--move-up" => {
                        let card = rest
                            .get(i + 1)
                            .ok_or_else(|| "--move-up requires a card key".to_owned())?;
                        req["move_up"] = Value::String(card.clone());
                        i += 2;
                    }
                    "--move-down" => {
                        let card = rest
                            .get(i + 1)
                            .ok_or_else(|| "--move-down requires a card key".to_owned())?;
                        req["move_down"] = Value::String(card.clone());
                        i += 2;
                    }
                    "--camera-rot" => {
                        let deg = rest
                            .get(i + 1)
                            .ok_or_else(|| "--camera-rot requires 0|90|180|270".to_owned())?
                            .parse::<u16>()
                            .map_err(|_| "--camera-rot requires 0|90|180|270".to_owned())?;
                        req["camera_rotation_deg"] = json!(deg);
                        i += 2;
                    }
                    "--reset" => {
                        req["reset"] = Value::Bool(true);
                        i += 1;
                    }
                    other => return Err(format!("unknown inspector option {other}")),
                }
            }
            if req.as_object().is_none_or(|m| m.len() <= 1) {
                return Err("inspector requires at least one option".into());
            }
            Ok(req)
        }
        "timeline" => {
            let mut req = json!({ "cmd": "timeline.step" });
            let mut i = 0;
            while i < rest.len() {
                match rest[i].as_str() {
                    "--step" => {
                        let s = rest
                            .get(i + 1)
                            .ok_or_else(|| "--step requires a step number".to_owned())?
                            .parse::<usize>()
                            .map_err(|_| "--step requires an integer >= 1".to_owned())?;
                        req["step"] = json!(s);
                        i += 2;
                    }
                    "--delta" => {
                        let d = rest
                            .get(i + 1)
                            .ok_or_else(|| "--delta requires an integer".to_owned())?
                            .parse::<i64>()
                            .map_err(|_| "--delta requires an integer".to_owned())?;
                        req["delta"] = json!(d);
                        i += 2;
                    }
                    "--play" => {
                        req["playing"] = Value::Bool(true);
                        i += 1;
                    }
                    "--pause" => {
                        req["playing"] = Value::Bool(false);
                        i += 1;
                    }
                    "--speed" => {
                        let sp = rest
                            .get(i + 1)
                            .ok_or_else(|| "--speed requires a number".to_owned())?
                            .parse::<f64>()
                            .map_err(|_| "--speed requires a finite positive number".to_owned())?;
                        req["speed"] = json!(sp);
                        i += 2;
                    }
                    other => return Err(format!("unknown timeline option {other}")),
                }
            }
            if req.as_object().is_none_or(|m| m.len() <= 1) {
                return Err("timeline requires at least one option".into());
            }
            Ok(req)
        }
        "playground" => {
            let sub = rest
                .first()
                .map(String::as_str)
                .ok_or_else(|| "playground requires an action".to_owned())?;
            match sub {
                "mission" => {
                    let mission = parse_mission(&rest[1..])?;
                    Ok(json!({"cmd":"playground.action","action":"mission","mission":mission}))
                }
                "localization" => {
                    let [_, mode, profile] = rest else {
                        return Err(
                            "localization requires wheels|inertial|fused and ideal|slip|drift"
                                .into(),
                        );
                    };
                    Ok(
                        json!({"cmd":"playground.action","action":"localization","settings":{"mode":mode,"profile":profile}}),
                    )
                }
                "drive-to" => {
                    let coordinate = |s: &String| s.parse::<f64>().ok().filter(|v| v.is_finite());
                    let [_, x, y] = rest else {
                        return Err("drive-to requires X Y in metres".into());
                    };
                    let (Some(x), Some(y)) = (coordinate(x), coordinate(y)) else {
                        return Err("drive-to requires two finite coordinates".into());
                    };
                    Ok(json!({"cmd":"playground.action","action":"drive_to","x_m":x,"y_m":y}))
                }
                "stop-drive" if rest.len() == 1 => {
                    Ok(json!({"cmd":"playground.action","action":"stop_drive"}))
                }
                "single-scan" => Ok(json!({ "cmd": "playground.action", "action": "single_scan" })),
                "toggle-west-box" => {
                    Ok(json!({ "cmd": "playground.action", "action": "toggle_west_box" }))
                }
                "checkpoint" => Ok(json!({ "cmd": "playground.action", "action": "checkpoint" })),
                "restore" => Ok(json!({ "cmd": "playground.action", "action": "restore" })),
                "reset" => Ok(json!({ "cmd": "playground.action", "action": "reset" })),
                "layout" => {
                    let name = rest
                        .get(1)
                        .ok_or_else(|| "playground layout requires a layout slug".to_owned())?;
                    Ok(
                        json!({ "cmd": "playground.action", "action": "set_layout", "layout": name }),
                    )
                }
                "controller" => {
                    let name = rest.get(1).ok_or_else(|| {
                        "playground controller requires scripted|learned".to_owned()
                    })?;
                    Ok(json!({
                        "cmd": "playground.action",
                        "action": "set_controller",
                        "controller": name
                    }))
                }
                "live-scanning" => {
                    let enabled = parse_bool_flag(
                        rest.get(1)
                            .map(String::as_str)
                            .ok_or_else(|| "live-scanning requires on|off".to_owned())?,
                    )?;
                    Ok(json!({
                        "cmd": "playground.action",
                        "action": "set_live_scanning",
                        "enabled": enabled
                    }))
                }
                "auto-explore" => {
                    let enabled = parse_bool_flag(
                        rest.get(1)
                            .map(String::as_str)
                            .ok_or_else(|| "auto-explore requires on|off".to_owned())?,
                    )?;
                    Ok(json!({
                        "cmd": "playground.action",
                        "action": "set_auto_explore",
                        "enabled": enabled
                    }))
                }
                "cruise" => {
                    let enabled = parse_bool_flag(
                        rest.get(1)
                            .map(String::as_str)
                            .ok_or_else(|| "cruise requires on|off".to_owned())?,
                    )?;
                    Ok(json!({
                        "cmd": "playground.action",
                        "action": "set_cruise",
                        "enabled": enabled
                    }))
                }
                other => Err(format!("unknown playground action {other}")),
            }
        }
        "live" => {
            let sub = rest.first().map(String::as_str).ok_or_else(|| {
                "live requires connect|disconnect|stop|integrate|pose|console-page".to_owned()
            })?;
            match sub {
                "connect" => {
                    let mut req = json!({ "cmd": "live.connect" });
                    if let Some(target) = rest.get(1) {
                        req["target"] = Value::String(target.clone());
                    }
                    Ok(req)
                }
                "disconnect" => Ok(json!({ "cmd": "live.disconnect" })),
                "stop" => Ok(json!({ "cmd": "live.stop" })),
                "integrate" => {
                    let enabled = parse_bool_flag(
                        rest.get(1)
                            .map(String::as_str)
                            .ok_or_else(|| "live integrate requires on|off".to_owned())?,
                    )?;
                    Ok(json!({ "cmd": "live.set", "integrate_map": enabled }))
                }
                "pose" => {
                    if rest.len() != 4 {
                        return Err("live pose requires <X_M> <Y_M> <HEADING_DEG>".into());
                    }
                    let x = rest[1]
                        .parse::<f64>()
                        .map_err(|_| "invalid x_m".to_owned())?;
                    let y = rest[2]
                        .parse::<f64>()
                        .map_err(|_| "invalid y_m".to_owned())?;
                    let deg = rest[3]
                        .parse::<f64>()
                        .map_err(|_| "invalid heading_deg".to_owned())?;
                    Ok(json!({
                        "cmd": "live.set",
                        "pose": { "x_m": x, "y_m": y, "heading_deg": deg }
                    }))
                }
                "console-page" => {
                    let page = rest.get(1).ok_or_else(|| {
                        "live console-page requires <face|radar|controls|thought|imu|canvas>"
                            .to_owned()
                    })?;
                    Ok(json!({ "cmd": "live.console_page", "page": page }))
                }
                other => Err(format!("unknown live subcommand {other}")),
            }
        }
        "arena" => {
            let sub = rest
                .first()
                .map(String::as_str)
                .ok_or_else(|| "arena requires status|stream|allow-mouse|mock-frame".to_owned())?;
            match sub {
                "status" => Ok(json!({ "cmd": "arena.status" })),
                "stream" => {
                    let enabled = parse_bool_flag(
                        rest.get(1)
                            .map(String::as_str)
                            .ok_or_else(|| "arena stream requires on|off".to_owned())?,
                    )?;
                    Ok(json!({ "cmd": "arena.set_stream", "enabled": enabled }))
                }
                "allow-mouse" => {
                    let enabled = parse_bool_flag(
                        rest.get(1)
                            .map(String::as_str)
                            .ok_or_else(|| "arena allow-mouse requires on|off".to_owned())?,
                    )?;
                    Ok(json!({ "cmd": "arena.set_allow_mouse", "enabled": enabled }))
                }
                "mock-frame" => match rest.get(1).map(String::as_str) {
                    Some("clear") => Ok(json!({ "cmd": "arena.set_mock_frame", "clear": true })),
                    None => Ok(json!({
                        "cmd": "arena.set_mock_frame",
                        "width": 640,
                        "height": 360,
                        "rgb": [36, 72, 92],
                    })),
                    Some(_) if rest.len() == 6 => {
                        let w = rest[1]
                            .parse::<u32>()
                            .map_err(|_| "invalid mock width".to_owned())?;
                        let h = rest[2]
                            .parse::<u32>()
                            .map_err(|_| "invalid mock height".to_owned())?;
                        let r = rest[3]
                            .parse::<u8>()
                            .map_err(|_| "invalid mock r".to_owned())?;
                        let g = rest[4]
                            .parse::<u8>()
                            .map_err(|_| "invalid mock g".to_owned())?;
                        let b = rest[5]
                            .parse::<u8>()
                            .map_err(|_| "invalid mock b".to_owned())?;
                        Ok(json!({
                            "cmd": "arena.set_mock_frame",
                            "width": w,
                            "height": h,
                            "rgb": [r, g, b],
                        }))
                    }
                    Some(path) if rest.len() == 2 => Ok(json!({
                        "cmd": "arena.set_mock_frame",
                        "path": path,
                    })),
                    _ => Err(
                        "arena mock-frame expects `clear`, `<FILE>`, or `<W> <H> <R> <G> <B>`"
                            .into(),
                    ),
                },
                other => Err(format!("unknown arena subcommand {other}")),
            }
        }
        "screenshot" => {
            let path = rest
                .first()
                .filter(|s| !s.is_empty())
                .ok_or_else(|| "screenshot requires <PATH.png>".to_owned())?;
            Ok(json!({ "cmd": "screenshot", "path": path }))
        }
        "chat" => parse_chat_ctl_request(rest),
        "raw" => {
            if rest.is_empty() {
                return Err("raw requires a JSON object string".into());
            }
            let joined = rest.join(" ");
            let v: Value =
                serde_json::from_str(&joined).map_err(|e| format!("invalid JSON: {e}"))?;
            if !v.is_object() {
                return Err("raw request must be a JSON object".into());
            }
            Ok(v)
        }
        other => Err(format!("unknown ctl command {other}\n\n{CTL_HELP}")),
    }
}

fn parse_chat_ctl_request(rest: &[String]) -> Result<Value, String> {
    let sub = rest
        .first()
        .map(String::as_str)
        .ok_or_else(|| "chat requires a subcommand".to_owned())?;
    let args = &rest[1..];
    match sub {
        "state" => {
            let include_turns = args.iter().any(|a| a == "--turns");
            Ok(json!({ "cmd": "chat.state", "include_turns": include_turns }))
        }
        "open" => Ok(json!({ "cmd": "chat.open", "open": true })),
        "hide" => Ok(json!({ "cmd": "chat.open", "open": false })),
        "disconnect" => Ok(json!({ "cmd": "chat.disconnect" })),
        "new-session" => Ok(json!({ "cmd": "chat.new_session" })),
        "select-session" => {
            let sid = args
                .first()
                .ok_or_else(|| "chat select-session requires <SESSION_ID>".to_owned())?;
            Ok(json!({ "cmd": "chat.select_session", "session_id": sid }))
        }
        "motion-mode" => {
            let mode = args
                .first()
                .ok_or_else(|| "chat motion-mode requires read_only|armed".to_owned())?;
            Ok(json!({ "cmd": "chat.set_motion_mode", "mode": mode }))
        }
        "queue-prompt" => {
            let prompt = args.join(" ");
            if prompt.trim().is_empty() {
                return Err("chat queue-prompt requires non-empty text".into());
            }
            Ok(json!({ "cmd": "chat.queue_prompt", "prompt": prompt }))
        }
        "stop" => {
            let mut req = json!({ "cmd": "chat.stop_turn" });
            if args.len() == 2 && args[0] == "--turn-id" {
                req["turn_id"] = Value::String(args[1].clone());
            } else if !args.is_empty() {
                return Err("chat stop accepts optional --turn-id <ID>".into());
            }
            Ok(req)
        }
        "behavior" => {
            let bsub = args.first().map(String::as_str).ok_or_else(|| {
                "chat behavior requires start|pause|resume|stop|dismiss".to_owned()
            })?;
            match bsub {
                "start" => {
                    let behavior = args.get(1).ok_or_else(|| {
                        "chat behavior start requires explorer|return_home".to_owned()
                    })?;
                    let mut max_stops: u32 = 4;
                    let mut return_home = true;
                    let mut i = 2;
                    while i < args.len() {
                        match args[i].as_str() {
                            "--max-stops" => {
                                max_stops = args
                                    .get(i + 1)
                                    .ok_or_else(|| "--max-stops requires an integer".to_owned())?
                                    .parse::<u32>()
                                    .ok()
                                    .filter(|&n| n >= 1)
                                    .ok_or_else(|| "--max-stops requires >= 1".to_owned())?;
                                i += 2;
                            }
                            "--no-return-home" => {
                                return_home = false;
                                i += 1;
                            }
                            other => return Err(format!("unknown behavior start option {other}")),
                        }
                    }
                    Ok(json!({
                        "cmd": "chat.start_behavior",
                        "behavior": behavior,
                        "max_stops": max_stops,
                        "return_home": return_home,
                    }))
                }
                "pause" | "resume" | "stop" | "dismiss" => {
                    Ok(json!({ "cmd": "chat.behavior_control", "action": bsub }))
                }
                other => Err(format!("unknown chat behavior subcommand {other}")),
            }
        }
        "proposal" => {
            if args.len() != 3 {
                return Err(
                    "chat proposal requires <confirm|refresh|discard> <TURN_ID> <CARD_ID>".into(),
                );
            }
            Ok(json!({
                "cmd": "chat.proposal",
                "action": args[0],
                "turn_id": args[1],
                "card_id": args[2],
            }))
        }
        "notes" => Ok(json!({ "cmd": "chat.notes" })),
        "save-notes" => {
            let content = args.join(" ");
            Ok(json!({ "cmd": "chat.save_notes", "content": content }))
        }
        "clear-notes" => Ok(json!({ "cmd": "chat.clear_notes" })),
        "estop" => Ok(json!({ "cmd": "chat.emergency_stop" })),
        "confirm-unplugged" => Ok(json!({ "cmd": "chat.confirm_unplugged" })),
        other => Err(format!("unknown chat subcommand {other}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::os::unix::net::UnixDatagram;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn unique_sock_dir(label: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos());
        let dir =
            std::env::temp_dir().join(format!("mdctl-{label}-{}-{nanos}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn parse_ctl_requests_cover_screens_and_chat() {
        assert_eq!(
            parse_ctl_request(&["mode".into(), "live".into()]).unwrap(),
            json!({"cmd": "set_mode", "mode": "live"})
        );
        assert_eq!(
            parse_ctl_request(&[
                "fpv".into(),
                "--source".into(),
                "sensors_3d".into(),
                "--camera-view".into(),
                "chase".into(),
                "--pip".into(),
                "off".into(),
            ])
            .unwrap(),
            json!({
                "cmd": "set_live_fpv",
                "source": "sensors_3d",
                "camera_view": "chase",
                "pip": false,
            })
        );
        assert_eq!(
            parse_ctl_request(&["live".into(), "console-page".into(), "canvas".into(),]).unwrap(),
            json!({
                "cmd": "live.console_page",
                "page": "canvas",
            })
        );
        assert_eq!(
            parse_ctl_request(&[
                "chat".into(),
                "behavior".into(),
                "start".into(),
                "explorer".into(),
                "--max-stops".into(),
                "3".into(),
                "--no-return-home".into(),
            ])
            .unwrap(),
            json!({
                "cmd": "chat.start_behavior",
                "behavior": "explorer",
                "max_stops": 3,
                "return_home": false,
            })
        );
    }

    #[test]
    fn server_roundtrip_permissions_and_duplicate_guard() {
        let dir = unique_sock_dir("rt");
        let path = dir.join("control.sock");
        let server = ControlServer::bind(path.clone()).unwrap();

        let mode = fs::symlink_metadata(&path).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600, "control socket must be owner-only");

        assert_eq!(
            ControlServer::bind(path.clone()).err(),
            Some(BindError::AlreadyInUse(path.clone()))
        );

        let path_for_client = path.clone();
        let client = thread::spawn(move || {
            send_request(
                &path_for_client,
                &json!({"cmd": "ping"}),
                Duration::from_secs(3),
            )
        });

        let deadline = Instant::now() + Duration::from_secs(2);
        let mut answered = false;
        while Instant::now() < deadline {
            let mut reqs = server.drain_requests();
            if let Some(req) = reqs.pop() {
                assert!(req.try_claim());
                assert_eq!(req.request["cmd"], "ping");
                req.respond_ok(json!({"pong": true}));
                answered = true;
                break;
            }
            thread::sleep(Duration::from_millis(5));
        }
        assert!(answered, "expected queued request from client");

        let resp = client.join().unwrap().unwrap();
        assert_eq!(resp, json!({"ok": true, "result": {"pong": true}}));

        drop(server);
        assert!(
            !path.exists(),
            "dropping owned ControlServer must unlink socket file"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn server_refuses_non_socket_and_live_datagram_and_recovers_stale_stream() {
        let dir = unique_sock_dir("stale");

        let regular = dir.join("regular.sock");
        fs::write(&regular, b"not a socket").unwrap();
        assert!(matches!(
            ControlServer::bind(regular.clone()),
            Err(BindError::Other(_))
        ));
        assert_eq!(fs::read(&regular).unwrap(), b"not a socket");

        // Live Unix datagram socket must NEVER be unlinked as "stale" (B5).
        let dgram_path = dir.join("dgram.sock");
        let _live_dgram = UnixDatagram::bind(&dgram_path).unwrap();
        assert_eq!(
            ControlServer::bind(dgram_path.clone()).err(),
            Some(BindError::AlreadyInUse(dgram_path.clone()))
        );
        assert!(dgram_path.exists(), "live datagram socket must stay intact");

        // Dead stream socket (ECONNREFUSED) IS safely replaced.
        let stale = dir.join("dead.sock");
        {
            let _dead = UnixListener::bind(&stale).unwrap();
        }
        assert!(stale.exists());
        let server = ControlServer::bind(stale.clone()).unwrap();
        drop(server);
        assert!(!stale.exists());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn drop_completes_promptly_after_socket_is_renamed_or_unlinked() {
        // B4: shutdown must not hang when pathname was renamed or removed.
        let dir = unique_sock_dir("drop");
        let path = dir.join("control.sock");
        let renamed = dir.join("moved.sock");
        let server = ControlServer::bind(path.clone()).unwrap();
        fs::rename(&path, &renamed).unwrap();

        let started = Instant::now();
        drop(server);
        assert!(
            started.elapsed() < Duration::from_secs(1),
            "shutdown hung after socket rename"
        );
        assert!(
            renamed.exists(),
            "drop must not remove a renamed path it no longer tracks"
        );
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn expired_request_is_cancelled_and_cannot_be_claimed_later() {
        // B3: a timed-out client request must refuse late execution when UI later drains it.
        let dir = unique_sock_dir("exp");
        let path = dir.join("control.sock");
        let server = ControlServer::bind(path.clone()).unwrap();

        let resp = send_request(
            &path,
            &json!({"cmd": "set_mode", "mode": "playground", "timeout_ms": 80}),
            Duration::from_secs(2),
        )
        .unwrap();
        assert_eq!(resp["ok"], false);
        assert_eq!(resp["cancelled"], true);

        // Now UI wakes up later and drains: try_claim() must return false.
        let reqs = server.drain_requests();
        assert_eq!(reqs.len(), 1);
        assert!(
            !reqs[0].try_claim(),
            "cancelled timed-out request must never be claimed for late execution"
        );

        drop(server);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn chat_connect_wait_enforces_single_monotonic_deadline() {
        // N5: slow socket server must not let `--wait --timeout 1` succeed past deadline.
        let dir = unique_sock_dir("wait");
        let path = dir.join("slow.sock");
        let listener = UnixListener::bind(&path).unwrap();
        let srv = thread::spawn(move || {
            if let Ok((mut s, _)) = listener.accept() {
                let _ = read_capped_line(&s, MAX_REQUEST_BYTES);
                thread::sleep(Duration::from_millis(1250));
                let _ = write_json_line(
                    &mut s,
                    &json!({"ok": true, "result": {"ready": true, "connected": true}}),
                );
            }
        });

        let started = Instant::now();
        let res = run_chat_connect_cli(
            &path,
            &[
                "--demo".into(),
                "--wait".into(),
                "--timeout".into(),
                "1".into(),
            ],
            Duration::from_secs(5),
            Duration::from_secs(5),
            false,
        );
        let elapsed = started.elapsed();
        assert!(res.is_err(), "late reply past 1s deadline must fail");
        assert!(
            elapsed < Duration::from_millis(1400),
            "wait exceeded bounded 1s deadline: {elapsed:?}"
        );
        let _ = srv.join();
        let _ = fs::remove_dir_all(&dir);
    }
}
