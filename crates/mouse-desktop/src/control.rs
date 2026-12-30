//! Local Unix-socket UI Control API server, client, and CLI (`mouse-desktop ctl`).
//!
//! Provides a same-user (`0600`) NDJSON request/response channel so external CLI
//! callers, automated functional tests, and operators can inspect and drive every
//! `mouse-desktop` mode, viewport, layer, inspector card, simulator/live control,
//! live screenshot capture, and docked Operator Chat session through the same
//! state transitions as interactive UI controls.

use std::collections::VecDeque;
use std::env;
use std::fs;
use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::fs::{FileTypeExt, MetadataExt, PermissionsExt};
use std::os::unix::net::{UnixListener, UnixStream};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, mpsc};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use eframe::egui;
use serde_json::{Value, json};

const MAX_REQUEST_BYTES: usize = 256 * 1024;
const MAX_RESPONSE_BYTES: usize = 4 * 1024 * 1024;
const MAX_PENDING_REQUESTS: usize = 32;
const MAX_CONCURRENT_CLIENTS: usize = 8;
const SOCKET_IO_TIMEOUT: Duration = Duration::from_secs(5);
const UI_DISPATCH_TIMEOUT: Duration = Duration::from_secs(15);
const DEFAULT_CLIENT_TIMEOUT: Duration = Duration::from_secs(20);
const DEFAULT_WAIT_TIMEOUT: Duration = Duration::from_secs(180);

/// Default user-private control socket path (`$XDG_STATE_HOME/mouse-desktop/control.sock`
/// or `$HOME/.local/state/mouse-desktop/control.sock`).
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
                "control socket {} is already in use by another mouse-desktop instance",
                p.display()
            ),
            Self::Other(msg) => f.write_str(msg),
        }
    }
}

/// One validated control request queued for execution on the `egui` UI thread.
pub struct PendingControlRequest {
    pub request: Value,
    reply_tx: mpsc::SyncSender<Value>,
}

impl PendingControlRequest {
    pub fn respond_ok(self, result: Value) {
        let _ = self.reply_tx.send(json!({ "ok": true, "result": result }));
    }

    pub fn respond_err(self, error: impl Into<String>) {
        let _ = self
            .reply_tx
            .send(json!({ "ok": false, "error": error.into() }));
    }

    pub fn into_reply_sender(self) -> (Value, mpsc::SyncSender<Value>) {
        (self.request, self.reply_tx)
    }
}

struct ServerShared {
    queue: Mutex<VecDeque<PendingControlRequest>>,
    egui_ctx: Mutex<Option<egui::Context>>,
    stop: AtomicBool,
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

/// Background Unix-domain socket listener forwarding NDJSON control requests to `MouseApp`.
pub struct ControlServer {
    path: PathBuf,
    inode: Option<(u64, u64)>,
    shared: Arc<ServerShared>,
    accept_thread: Option<JoinHandle<()>>,
}

impl ControlServer {
    /// Bind a user-private (`0600`) Unix socket at `path` and spawn the listener thread.
    ///
    /// If `path` already exists:
    /// - Refuses to overwrite non-socket files or symlinks.
    /// - Returns [`BindError::AlreadyInUse`] if another live process is accepting connections.
    /// - Removes stale dead sockets left behind by an unclean crash before binding.
    pub fn bind(path: PathBuf) -> Result<Self, BindError> {
        if path.as_os_str().is_empty() {
            return Err(BindError::Other(
                "control socket path cannot be empty".into(),
            ));
        }
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            let existed = parent.exists();
            fs::create_dir_all(parent).map_err(|e| {
                BindError::Other(format!(
                    "cannot create control socket directory {}: {e}",
                    parent.display()
                ))
            })?;
            if !existed {
                let _ = fs::set_permissions(parent, fs::Permissions::from_mode(0o700));
            }
        }

        if let Ok(meta) = fs::symlink_metadata(&path) {
            if !meta.file_type().is_socket() {
                return Err(BindError::Other(format!(
                    "refusing to replace non-socket path {}",
                    path.display()
                )));
            }
            if UnixStream::connect(&path).is_ok() {
                return Err(BindError::AlreadyInUse(path));
            }
            fs::remove_file(&path).map_err(|e| {
                BindError::Other(format!(
                    "cannot remove stale control socket {}: {e}",
                    path.display()
                ))
            })?;
        }

        let listener = UnixListener::bind(&path).map_err(|e| {
            BindError::Other(format!(
                "cannot bind control socket {}: {e}",
                path.display()
            ))
        })?;
        fs::set_permissions(&path, fs::Permissions::from_mode(0o600)).map_err(|e| {
            let _ = fs::remove_file(&path);
            BindError::Other(format!(
                "cannot chmod control socket {}: {e}",
                path.display()
            ))
        })?;
        let inode = fs::symlink_metadata(&path).ok().map(|m| (m.dev(), m.ino()));

        let shared = Arc::new(ServerShared {
            queue: Mutex::new(VecDeque::new()),
            egui_ctx: Mutex::new(None),
            stop: AtomicBool::new(false),
            active_clients: AtomicUsize::new(0),
        });

        let thread_shared = Arc::clone(&shared);
        let accept_thread = thread::Builder::new()
            .name("mouse-desktop-ctl".into())
            .spawn(move || accept_loop(listener, thread_shared))
            .map_err(|e| {
                let _ = fs::remove_file(&path);
                BindError::Other(format!("cannot spawn control socket thread: {e}"))
            })?;

        Ok(Self {
            path,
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
        // If requests arrived before the first frame registered the context, wake immediately.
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
        // Connect once to unblock the blocking `accept()` immediately.
        let _ = UnixStream::connect(&self.path);
        if let Some(handle) = self.accept_thread.take() {
            let _ = handle.join();
        }
        if let Ok(mut q) = self.shared.queue.lock() {
            while let Some(req) = q.pop_front() {
                req.respond_err("mouse-desktop is shutting down");
            }
        }
        // Only remove the socket file if it still refers to our own bound inode.
        if let Some(expected) = self.inode
            && let Ok(meta) = fs::symlink_metadata(&self.path)
            && meta.file_type().is_socket()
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
    for incoming in listener.incoming() {
        if shared.stop.load(Ordering::SeqCst) {
            break;
        }
        let stream = match incoming {
            Ok(s) => s,
            Err(_) => {
                if shared.stop.load(Ordering::SeqCst) {
                    break;
                }
                continue;
            }
        };
        if shared.stop.load(Ordering::SeqCst) {
            break;
        }
        let prev = shared.active_clients.fetch_add(1, Ordering::SeqCst);
        if prev >= MAX_CONCURRENT_CLIENTS {
            shared.active_clients.fetch_sub(1, Ordering::SeqCst);
            let mut stream = stream;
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
}

fn handle_client(mut stream: UnixStream, shared: &ServerShared) {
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
        q.push_back(PendingControlRequest { request, reply_tx });
    }
    shared.wake_ui();

    let response = match reply_rx.recv_timeout(UI_DISPATCH_TIMEOUT) {
        Ok(resp) => resp,
        Err(mpsc::RecvTimeoutError::Timeout) => {
            json!({"ok": false, "error": "timed out waiting for mouse-desktop UI thread"})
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
  --socket PATH          Control socket path (default: $MOUSE_DESKTOP_CONTROL_SOCKET or
                         ~/.local/state/mouse-desktop/control.sock)
  --timeout SECS         Request / wait timeout in seconds
  --raw                  Print the raw {\"ok\":...} JSON envelope instead of unwrapped result
  -h, --help             Print this help message

Commands:
  ping
  state
  mode <patrol|playground|recorded|live|motion-lab>
  view <map|split|fpv>
  fpv [--source camera|sensors_3d] [--camera-view first_person|chase|orbit] [--pip on|off]
  zen <on|off>
  fit
  layer <name> <on|off>
  inspector [--secondary on|off] [--collapse CARD] [--expand CARD]
            [--move-column CARD] [--move-up CARD] [--move-down CARD]
            [--camera-rot 0|90|180|270] [--reset]
  timeline [--step N | --delta N] [--play | --pause] [--speed F]
  playground <single-scan|toggle-west-box|checkpoint|restore|reset|
              layout NAME|controller NAME|live-scanning on|off|
              auto-explore on|off|cruise on|off>
  live <connect [TARGET]|disconnect|stop|integrate on|off|pose X Y DEG>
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

    // Special `--wait` flows for asynchronous chat actions.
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

    let mut req = json!({ "cmd": "chat.connect", "demo": demo });
    if let Some(p) = profile {
        req["profile"] = Value::String(p);
    }
    let resp = send_request(socket, &req, req_timeout).map_err(|e| (1, e))?;
    if !resp.get("ok").and_then(Value::as_bool).unwrap_or(false) || !wait {
        return format_cli_response(&resp, raw_output);
    }

    let deadline = Instant::now() + wait_timeout;
    let mut last_banner = String::new();
    loop {
        let state_resp = send_request(
            socket,
            &json!({"cmd": "chat.state", "include_turns": false}),
            req_timeout,
        )
        .map_err(|e| (1, e))?;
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
        let ready = result
            .get("ready")
            .and_then(Value::as_bool)
            .unwrap_or(false);
        if ready {
            return format_cli_response(&state_resp, raw_output);
        }
        if Instant::now() >= deadline {
            return Err((
                1,
                format!(
                    "timed out waiting for Operator Chat to become ready (last status: {})",
                    if last_banner.is_empty() {
                        "connecting"
                    } else {
                        &last_banner
                    }
                ),
            ));
        }
        thread::sleep(Duration::from_millis(150));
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

    let mut req = json!({ "cmd": "chat.send", "prompt": prompt });
    if let Some(sid) = session_id {
        req["session_id"] = Value::String(sid);
    }
    let resp = send_request(socket, &req, req_timeout).map_err(|e| (1, e))?;
    if !resp.get("ok").and_then(Value::as_bool).unwrap_or(false) || !wait {
        return format_cli_response(&resp, raw_output);
    }

    let prev_turns_count = resp["result"]["prev_turns_count"].as_u64().unwrap_or(0) as usize;
    let prev_last_id = resp["result"]["prev_last_turn_id"]
        .as_str()
        .map(ToOwned::to_owned);
    let deadline = Instant::now() + wait_timeout;
    let mut last_status = String::new();
    let mut saw_new_turn = false;

    loop {
        let state_resp = send_request(
            socket,
            &json!({"cmd": "chat.state", "include_turns": true}),
            req_timeout,
        )
        .map_err(|e| (1, e))?;
        if !state_resp
            .get("ok")
            .and_then(Value::as_bool)
            .unwrap_or(false)
        {
            return format_cli_response(&state_resp, raw_output);
        }
        let result = &state_resp["result"];
        if let Some(status) = result.get("live_status").and_then(Value::as_str)
            && status != last_status
        {
            eprintln!("[chat] {status}");
            last_status = status.to_owned();
        }
        let busy = result.get("busy").and_then(Value::as_bool).unwrap_or(false);
        let turns = result.get("turns").and_then(Value::as_array);
        let new_turn = turns.and_then(|arr| {
            let last = arr.last()?;
            let id = last.get("id").and_then(Value::as_str);
            if arr.len() > prev_turns_count || id != prev_last_id.as_deref() {
                Some(last.clone())
            } else {
                None
            }
        });
        if let Some(turn) = new_turn {
            saw_new_turn = true;
            let status = turn
                .get("status")
                .and_then(Value::as_str)
                .unwrap_or("running");
            if status != "running" && !busy {
                let envelope = json!({
                    "ok": true,
                    "result": {
                        "session_id": result.get("selected_session").cloned().unwrap_or(Value::Null),
                        "turn": turn,
                    }
                });
                return format_cli_response(&envelope, raw_output);
            }
        } else if saw_new_turn && !busy {
            return format_cli_response(&state_resp, raw_output);
        } else if let Some(err) = result.get("error").and_then(Value::as_str)
            && !busy
        {
            return Err((1, format!("chat error: {err}")));
        }

        if Instant::now() >= deadline {
            return Err((1, "timed out waiting for chat turn to finish".to_owned()));
        }
        thread::sleep(Duration::from_millis(250));
    }
}

fn parse_bool_flag(raw: &str) -> Result<bool, String> {
    match raw {
        "on" | "true" | "1" | "yes" => Ok(true),
        "off" | "false" | "0" | "no" => Ok(false),
        other => Err(format!("expected on|off or true|false, got {other}")),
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
                        let v = rest
                            .get(i + 1)
                            .ok_or_else(|| "--source requires camera|sensors_3d".to_owned())?;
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
            let sub = rest
                .first()
                .map(String::as_str)
                .ok_or_else(|| "live requires connect|disconnect|stop|integrate|pose".to_owned())?;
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
                other => Err(format!("unknown live subcommand {other}")),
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
    use std::time::{SystemTime, UNIX_EPOCH};

    fn unique_sock_path(label: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos());
        std::env::temp_dir().join(format!(
            "mouse-desktop-ctl-{label}-{}-{nanos}.sock",
            std::process::id()
        ))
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
        let path = unique_sock_path("roundtrip");
        let server = ControlServer::bind(path.clone()).unwrap();

        let mode = fs::symlink_metadata(&path).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600, "control socket must be owner-only");

        // Binding a second server on the active socket must report AlreadyInUse and not clobber it.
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

        // Wait briefly for request to enter queue, then answer it like the UI thread.
        let deadline = Instant::now() + Duration::from_secs(2);
        let mut answered = false;
        while Instant::now() < deadline {
            let mut reqs = server.drain_requests();
            if let Some(req) = reqs.pop() {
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
    }

    #[test]
    fn server_refuses_non_socket_file_and_recovers_stale_socket() {
        let regular = unique_sock_path("regular");
        fs::write(&regular, b"not a socket").unwrap();
        assert!(matches!(
            ControlServer::bind(regular.clone()),
            Err(BindError::Other(_))
        ));
        assert_eq!(fs::read(&regular).unwrap(), b"not a socket");
        let _ = fs::remove_file(&regular);

        // Create a real stale socket (bound listener immediately dropped without unlinking).
        let stale = unique_sock_path("stale");
        {
            let _dead = UnixListener::bind(&stale).unwrap();
        }
        assert!(stale.exists());
        let server = ControlServer::bind(stale.clone()).unwrap();
        drop(server);
        assert!(!stale.exists());
    }
}
