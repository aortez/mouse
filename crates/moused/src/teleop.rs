//! Real-time teleop cockpit abstraction, low-latency UDP control protocol,
//! and Linux `evdev` gamepad driver.
//!
//! Designed around a device-independent [`CockpitInput`] model (variable throttle,
//! brake, steering, clutch, speed gears, gimbal, and E-Stop) so gamepads today and
//! a full sim rig (wheelbase, pedals, clutch, shifter) later share the exact same
//! driving kinematics, safety limits, and cockpit HUD.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::motion::{
    GIMBAL_PAN_MAX_DEG, GIMBAL_PAN_MIN_DEG, GIMBAL_TILT_MAX_DEG, GIMBAL_TILT_MIN_DEG,
};

/// Default UDP port for low-latency 50 Hz teleop control (`moused --teleop`).
pub const DEFAULT_TELEOP_PORT: u16 = 7422;
/// Maximum accepted UDP teleop datagram size in bytes.
pub const MAX_TELEOP_PACKET_BYTES: usize = 1024;
/// Default deadman lease duration for UDP teleop drive packets.
pub const DEFAULT_TELEOP_LEASE_MS: u64 = 180;

/// Transmission / speed-range gear shared by gamepads and sim-rig shifters.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Gear {
    Park,
    Reverse,
    Gear1,
    #[default]
    Gear2,
    Gear3,
}

impl Gear {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Park => "P",
            Self::Reverse => "R",
            Self::Gear1 => "1",
            Self::Gear2 => "2",
            Self::Gear3 => "3",
        }
    }

    pub const fn description(self) -> &'static str {
        match self {
            Self::Park => "Park",
            Self::Reverse => "Reverse (0.08 m/s)",
            Self::Gear1 => "Crawl (0.08 m/s)",
            Self::Gear2 => "Normal (0.14 m/s)",
            Self::Gear3 => "Fast (0.20 m/s)",
        }
    }

    pub const fn max_linear_mps(self) -> f64 {
        match self {
            Self::Park => 0.0,
            Self::Reverse => 0.08,
            Self::Gear1 => 0.08,
            Self::Gear2 => 0.14,
            Self::Gear3 => 0.20,
        }
    }

    pub const fn max_omega_rps(self) -> f64 {
        match self {
            Self::Park => 0.0,
            Self::Reverse => 0.90,
            Self::Gear1 => 0.90,
            Self::Gear2 => 1.30,
            Self::Gear3 => 1.75,
        }
    }

    pub const fn is_reverse(self) -> bool {
        matches!(self, Self::Reverse)
    }

    pub const fn shift_up(self) -> Self {
        match self {
            Self::Park => Self::Reverse,
            Self::Reverse => Self::Gear1,
            Self::Gear1 => Self::Gear2,
            Self::Gear2 | Self::Gear3 => Self::Gear3,
        }
    }

    pub const fn shift_down(self) -> Self {
        match self {
            Self::Gear3 => Self::Gear2,
            Self::Gear2 => Self::Gear1,
            Self::Gear1 => Self::Reverse,
            Self::Reverse | Self::Park => Self::Park,
        }
    }
}

/// How the variable clutch axis (`0.0..=1.0`) modifies skid-steer rover behavior.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ClutchMode {
    /// Smoothly feathers forward/reverse speed down as clutch increases (`1 - clutch`)
    /// while unlocking full zero-radius tank pivot at high clutch.
    #[default]
    PivotAndFeather,
    /// Holds wheel velocity at zero while clutch is depressed (`>= 0.45`) and routes
    /// steering input directly to gimbal pan.
    GimbalDecouple,
}

impl ClutchMode {
    pub const fn toggle(self) -> Self {
        match self {
            Self::PivotAndFeather => Self::GimbalDecouple,
            Self::GimbalDecouple => Self::PivotAndFeather,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::PivotAndFeather => "Pivot/Feather",
            Self::GimbalDecouple => "Gimbal Decouple",
        }
    }
}

/// Active role of the clutch for HUD visualization.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ClutchRole {
    #[default]
    Disengaged,
    Feathering,
    TankPivot,
    GimbalDecouple,
}

impl ClutchRole {
    pub const fn label(self) -> &'static str {
        match self {
            Self::Disengaged => "DRIVE",
            Self::Feathering => "FEATHER",
            Self::TankPivot => "PIVOT",
            Self::GimbalDecouple => "GIMBAL",
        }
    }
}

/// Device-independent cockpit control state (shared by gamepads and future sim rigs).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CockpitInput {
    /// Variable accelerator (`0.0..=1.0`).
    pub throttle: f32,
    /// Variable brake (`0.0..=1.0`); overrides throttle and brings wheels to zero.
    pub brake: f32,
    /// Variable steering (`-1.0..=1.0`, positive = clockwise / right).
    pub steer: f32,
    /// Variable clutch (`0.0..=1.0`).
    pub clutch: f32,
    /// Active gear / speed range.
    pub gear: Gear,
    /// Active clutch behavior mode.
    pub clutch_mode: ClutchMode,
    /// Gimbal pan rate axis (`-1.0..=1.0`, positive = pan right).
    pub gimbal_pan_axis: f32,
    /// Gimbal tilt rate axis (`-1.0..=1.0`, positive = tilt up).
    pub gimbal_tilt_axis: f32,
}

/// Tunable shaping parameters for [`CockpitMapper`].
#[derive(Clone, Copy, Debug)]
pub struct CockpitConfig {
    pub steer_deadzone: f32,
    pub pedal_deadzone: f32,
    pub steer_cubic_blend: f32,
    pub throttle_exponent: f32,
    pub gimbal_pan_dps: f32,
    pub gimbal_tilt_dps: f32,
    /// Linear speed scale (`1.0` for real rover, higher optional scale for sim Playground).
    pub linear_scale: f64,
    /// Angular rate scale (`1.0` for real rover).
    pub omega_scale: f64,
}

impl Default for CockpitConfig {
    fn default() -> Self {
        Self {
            steer_deadzone: 0.08,
            pedal_deadzone: 0.04,
            steer_cubic_blend: 0.45,
            throttle_exponent: 1.35,
            gimbal_pan_dps: 75.0,
            gimbal_tilt_dps: 55.0,
            linear_scale: 1.0,
            omega_scale: 1.0,
        }
    }
}

/// Mapped rover velocity and gimbal command produced from a [`CockpitInput`] frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CockpitCommand {
    pub v_mps: f64,
    pub omega_rps: f64,
    pub allow_reverse: bool,
    pub clutch_role: ClutchRole,
    pub braking: bool,
    pub gimbal_delta_pan_deg: f32,
    pub gimbal_delta_tilt_deg: f32,
}

/// Pure deterministic mapper from normalized [`CockpitInput`] to rover velocity & gimbal deltas.
#[derive(Clone, Copy, Debug, Default)]
pub struct CockpitMapper {
    pub config: CockpitConfig,
}

impl CockpitMapper {
    pub fn new(config: CockpitConfig) -> Self {
        Self { config }
    }

    pub fn map(&self, input: CockpitInput, dt_s: f32) -> CockpitCommand {
        let dt = dt_s.clamp(0.0, 0.25);
        let throttle = shape_pedal(
            input.throttle,
            self.config.pedal_deadzone,
            self.config.throttle_exponent,
        );
        let brake = shape_pedal(input.brake, self.config.pedal_deadzone, 1.0);
        let clutch = apply_deadzone_01(input.clutch, self.config.pedal_deadzone);
        let steer = shape_steer(
            input.steer,
            self.config.steer_deadzone,
            self.config.steer_cubic_blend,
        );
        let g_pan = apply_deadzone_signed(input.gimbal_pan_axis, self.config.steer_deadzone);
        let g_tilt = apply_deadzone_signed(input.gimbal_tilt_axis, self.config.steer_deadzone);

        let mut gimbal_delta_pan_deg = g_pan * self.config.gimbal_pan_dps * dt;
        let mut gimbal_delta_tilt_deg = g_tilt * self.config.gimbal_tilt_dps * dt;

        // Clutch in GimbalDecouple mode stops wheels and redirects steering & throttle/brake to gimbal pan/tilt.
        if input.clutch_mode == ClutchMode::GimbalDecouple && clutch >= 0.45 {
            gimbal_delta_pan_deg += steer * self.config.gimbal_pan_dps * dt;
            gimbal_delta_tilt_deg += (throttle - brake) * self.config.gimbal_tilt_dps * dt;
            return CockpitCommand {
                v_mps: 0.0,
                omega_rps: 0.0,
                allow_reverse: false,
                clutch_role: ClutchRole::GimbalDecouple,
                braking: brake > 0.0,
                gimbal_delta_pan_deg,
                gimbal_delta_tilt_deg,
            };
        }

        if input.gear == Gear::Park {
            return CockpitCommand {
                v_mps: 0.0,
                omega_rps: 0.0,
                allow_reverse: false,
                clutch_role: ClutchRole::Disengaged,
                braking: brake > 0.0,
                gimbal_delta_pan_deg,
                gimbal_delta_tilt_deg,
            };
        }

        let max_v = input.gear.max_linear_mps() * self.config.linear_scale;
        let max_w = input.gear.max_omega_rps() * self.config.omega_scale;

        // Brake pedal overrides throttle and smoothly clamps speed down to zero.
        let braking = brake > 0.0;
        let net_throttle = if braking {
            (throttle * (1.0 - brake * 1.4)).max(0.0)
        } else {
            throttle
        };

        // Clutch in PivotAndFeather mode feathers linear speed smoothly toward zero as
        // clutch approaches 1.0, unlocking pure zero-radius tank pivot at full clutch.
        let linear_feather = (1.0 - clutch).clamp(0.0, 1.0);
        let dir = if input.gear.is_reverse() { -1.0 } else { 1.0 };
        let v_mps = if brake >= 0.80 {
            0.0
        } else {
            dir * f64::from(net_throttle * linear_feather) * max_v
        };

        let clutch_role = if clutch >= 0.80 {
            ClutchRole::TankPivot
        } else if clutch > 0.05 {
            ClutchRole::Feathering
        } else {
            ClutchRole::Disengaged
        };

        let omega_rps = if brake >= 0.80 {
            0.0
        } else if clutch >= 0.80 {
            // Pure in-place tank pivot at full clutch authority.
            f64::from(steer) * max_w
        } else if v_mps.abs() > 0.008 {
            // Moving arc: invert steering sign in Reverse so backing feels natural like a car.
            let steer_sign = if input.gear.is_reverse() { -1.0 } else { 1.0 };
            let speed_blend = (0.45 + 0.55 * (v_mps.abs() / max_v.max(1e-3))).clamp(0.45, 1.0);
            steer_sign * f64::from(steer) * max_w * speed_blend
        } else {
            // Stationary gentle pivot when nudging steering without throttle (scales up with clutch).
            let pivot_scale = 0.55 + 0.45 * f64::from(clutch);
            f64::from(steer) * max_w * pivot_scale
        };

        CockpitCommand {
            v_mps,
            omega_rps,
            allow_reverse: input.gear.is_reverse() && v_mps < -1e-4,
            clutch_role,
            braking,
            gimbal_delta_pan_deg,
            gimbal_delta_tilt_deg,
        }
    }
}

/// Apply clamped gimbal deltas cleanly within safe mechanical servo limits.
pub fn apply_gimbal_deltas(pan_deg: f32, tilt_deg: f32, d_pan: f32, d_tilt: f32) -> (f32, f32) {
    (
        (pan_deg + d_pan).clamp(GIMBAL_PAN_MIN_DEG as f32, GIMBAL_PAN_MAX_DEG as f32),
        (tilt_deg + d_tilt).clamp(GIMBAL_TILT_MIN_DEG as f32, GIMBAL_TILT_MAX_DEG as f32),
    )
}

fn apply_deadzone_01(raw: f32, dz: f32) -> f32 {
    if !raw.is_finite() {
        return 0.0;
    }
    let clamped = raw.clamp(0.0, 1.0);
    if clamped <= dz || dz >= 0.99 {
        0.0
    } else {
        ((clamped - dz) / (1.0 - dz)).clamp(0.0, 1.0)
    }
}

fn apply_deadzone_signed(raw: f32, dz: f32) -> f32 {
    if !raw.is_finite() {
        return 0.0;
    }
    let sign = raw.signum();
    let mag = apply_deadzone_01(raw.abs(), dz);
    sign * mag
}

fn shape_pedal(raw: f32, dz: f32, exp: f32) -> f32 {
    let lin = apply_deadzone_01(raw, dz);
    if lin <= 0.0 {
        0.0
    } else {
        lin.powf(exp.max(0.25))
    }
}

fn shape_steer(raw: f32, dz: f32, cubic_blend: f32) -> f32 {
    let x = apply_deadzone_signed(raw, dz);
    let b = cubic_blend.clamp(0.0, 1.0);
    ((1.0 - b) * x + b * x * x * x).clamp(-1.0, 1.0)
}

// ---------------------------------------------------------------------------
// Low-latency UDP teleop wire protocol (`moused --teleop 0.0.0.0:7422`)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum TeleopOp {
    Drive {
        v_mps: f64,
        omega_rps: f64,
        #[serde(default = "default_teleop_lease_ms")]
        lease_ms: u64,
        #[serde(default)]
        allow_reverse: bool,
        #[serde(default = "default_soft_wall_true")]
        soft_wall: bool,
    },
    Stop,
    Gimbal {
        #[serde(default)]
        pan_deg: f64,
        #[serde(default)]
        tilt_deg: f64,
        #[serde(default)]
        center: bool,
    },
    Ping,
}

fn default_teleop_lease_ms() -> u64 {
    DEFAULT_TELEOP_LEASE_MS
}

fn default_soft_wall_true() -> bool {
    true
}

/// Client-to-rover UDP teleop datagram.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TeleopPacket {
    pub session_id: u32,
    pub seq: u64,
    #[serde(flatten)]
    pub op: TeleopOp,
}

/// Rover-to-client compact UDP teleop acknowledgement + live Reflex feedback.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TeleopReply {
    pub seq: u64,
    pub ok: bool,
    pub code: u16,
    pub applied_v_mps: f64,
    pub applied_omega_rps: f64,
    /// `1.0` = unrestricted forward speed; `0.0..1.0` = soft-wall tapering; `0.0` = hard stop.
    pub reflex_scale: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub forward_clearance_m: Option<f64>,
    pub reflex_veto: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reflex_blocker: Option<String>,
    pub mode: String,
    #[serde(default)]
    pub waking: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

// ---------------------------------------------------------------------------
// Gamepad state snapshot + hot-plugging Linux `evdev` monitor
// ---------------------------------------------------------------------------

/// Gamepad axis-to-cockpit control scheme.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GamepadDriveLayout {
    /// Default (ideal for digital-trigger pads like 8BitDo SN30 Pro):
    /// Left Stick X = steer, Right Stick Y = variable throttle (up) / brake (down),
    /// LB = clutch (or L-Stick ↓ when analog stick clutch is enabled),
    /// D-Pad ←/→ (or Clutch Gimbal Decouple) = gimbal pan/tilt.
    #[default]
    TwinStick,
    /// Analog-trigger racing layout (Xbox / DualSense / SN30 Pro+):
    /// Left Stick X = steer, RT/LT = variable throttle/brake,
    /// LB = clutch (or R-Stick ↓ when analog stick clutch is enabled),
    /// Right Stick = gimbal pan/tilt.
    Triggers,
}

impl GamepadDriveLayout {
    pub const fn toggle(self) -> Self {
        match self {
            Self::TwinStick => Self::Triggers,
            Self::Triggers => Self::TwinStick,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::TwinStick => "Twin-Stick",
            Self::Triggers => "Triggers",
        }
    }
}

/// Normalized live snapshot from a connected gamepad, including monotonic edge
/// counters so UI frames never miss quick button taps.
#[derive(Clone, Debug, Default)]
pub struct GamepadSnapshot {
    pub connected: bool,
    pub device_name: String,
    pub device_path: String,
    /// Normalized sticks (`-1.0..=1.0`, `ly`/`ry` positive = stick pushed UP).
    pub lx: f32,
    pub ly: f32,
    pub rx: f32,
    pub ry: f32,
    /// D-pad horizontal axis (`-1.0` left, `0.0` center, `+1.0` right).
    pub hat_x: f32,
    /// Normalized triggers (`0.0..=1.0`, smoothly ramped on digital-trigger pads).
    pub lt: f32,
    pub rt: f32,
    /// Smoothed bumper clutch (`0.0..=1.0` when LB is held).
    pub lb_clutch: f32,
    pub lb_down: bool,
    pub rb_down: bool,
    pub a_down: bool,
    pub b_down: bool,
    pub x_down: bool,
    pub y_down: bool,
    /// Monotonic rising-edge event counters.
    pub shift_up_edges: u64,
    pub shift_down_edges: u64,
    pub estop_edges: u64,
    pub clutch_mode_edges: u64,
    pub gimbal_center_edges: u64,
    pub wake_edges: u64,
    pub arm_edges: u64,
    pub has_analog_triggers: bool,
    pub last_event_ms: u64,
}

impl GamepadSnapshot {
    /// Convert current gamepad axes into a unified [`CockpitInput`].
    ///
    /// - [`GamepadDriveLayout::TwinStick`] (default): Left Stick X steers, Right Stick Y
    ///   provides full analog throttle (up) and brake (down) so digital-trigger controllers
    ///   like the 8BitDo SN30 Pro get crisp variable throttle/brake without button mash.
    /// - [`GamepadDriveLayout::Triggers`]: RT/LT drive throttle/brake and Right Stick aims
    ///   the gimbal (best for Xbox / DualSense analog triggers).
    pub fn to_cockpit_input(
        &self,
        gear: Gear,
        clutch_mode: ClutchMode,
        layout: GamepadDriveLayout,
        analog_clutch_on_stick: bool,
    ) -> CockpitInput {
        match layout {
            GamepadDriveLayout::TwinStick => {
                let throttle = self.ry.max(0.0).clamp(0.0, 1.0);
                let brake = (-self.ry).max(0.0).clamp(0.0, 1.0);
                // Generous 22% deadzone on L-Stick ↓ so horizontal steering never accidentally trips clutch.
                let stick_clutch = if analog_clutch_on_stick {
                    apply_deadzone_01((-self.ly).max(0.0), 0.22)
                } else {
                    0.0
                };
                let clutch = self.lb_clutch.max(stick_clutch).clamp(0.0, 1.0);
                CockpitInput {
                    throttle,
                    brake,
                    steer: self.lx.clamp(-1.0, 1.0),
                    clutch,
                    gear,
                    clutch_mode,
                    gimbal_pan_axis: self.hat_x.clamp(-1.0, 1.0),
                    gimbal_tilt_axis: 0.0,
                }
            }
            GamepadDriveLayout::Triggers => {
                let throttle = self.rt.clamp(0.0, 1.0);
                let brake = self.lt.clamp(0.0, 1.0);
                let clutch = if analog_clutch_on_stick {
                    self.lb_clutch.max((-self.ry).max(0.0)).clamp(0.0, 1.0)
                } else {
                    self.lb_clutch.clamp(0.0, 1.0)
                };
                let gimbal_tilt_axis = if analog_clutch_on_stick {
                    self.ry.max(0.0)
                } else {
                    self.ry
                };
                CockpitInput {
                    throttle,
                    brake,
                    steer: self.lx.clamp(-1.0, 1.0),
                    clutch,
                    gear,
                    clutch_mode,
                    gimbal_pan_axis: self.rx.clamp(-1.0, 1.0),
                    gimbal_tilt_axis: gimbal_tilt_axis.clamp(-1.0, 1.0),
                }
            }
        }
    }
}

type WakeCallback = Arc<dyn Fn() + Send + Sync>;

/// Background hot-plugging gamepad monitor (`evdev` on Linux, no-op stub elsewhere).
pub struct GamepadMonitor {
    stop: Arc<AtomicBool>,
    wake_enabled: Arc<AtomicBool>,
    state: Arc<Mutex<GamepadSnapshot>>,
    on_event: Arc<Mutex<Option<WakeCallback>>>,
    _handle: Option<std::thread::JoinHandle<()>>,
}

impl GamepadMonitor {
    pub fn spawn() -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let wake_enabled = Arc::new(AtomicBool::new(false));
        let state = Arc::new(Mutex::new(GamepadSnapshot::default()));
        let on_event: Arc<Mutex<Option<WakeCallback>>> = Arc::new(Mutex::new(None));
        #[cfg(target_os = "linux")]
        let handle = {
            let stop_bg = Arc::clone(&stop);
            let wake_bg = Arc::clone(&wake_enabled);
            let state_bg = Arc::clone(&state);
            let on_event_bg = Arc::clone(&on_event);
            Some(std::thread::spawn(move || {
                linux_evdev::run_gamepad_loop(stop_bg, wake_bg, state_bg, on_event_bg)
            }))
        };
        #[cfg(not(target_os = "linux"))]
        let handle = None;
        Self {
            stop,
            wake_enabled,
            state,
            on_event,
            _handle: handle,
        }
    }

    /// Enable or suppress the UI wake callback (disabled in non-driving modes so a live
    /// gamepad does not wake timeline/inspector views unnecessarily).
    pub fn set_wake_enabled(&self, enabled: bool) {
        self.wake_enabled.store(enabled, Ordering::Relaxed);
    }

    /// Register a callback invoked whenever new gamepad input or hot-plug state arrives
    /// (e.g. `egui::Context::request_repaint`) so idle UI frames cost 0 CPU/GPU.
    pub fn set_on_event(&self, cb: impl Fn() + Send + Sync + 'static) {
        if let Ok(mut slot) = self.on_event.lock() {
            *slot = Some(Arc::new(cb));
        }
    }

    pub fn snapshot(&self) -> GamepadSnapshot {
        self.state.lock().map(|g| g.clone()).unwrap_or_default()
    }
}

impl Drop for GamepadMonitor {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// Normalize a signed axis reading using kernel `EVIOCGABS` `(min, max, flat)` metadata.
pub fn normalize_signed_axis(val: i32, min: i32, max: i32, flat: i32) -> f32 {
    if max <= min {
        return 0.0;
    }
    let center = (f64::from(min) + f64::from(max)) * 0.5;
    let half = (f64::from(max) - f64::from(min)) * 0.5;
    if half <= 0.0 {
        return 0.0;
    }
    let delta = f64::from(val) - center;
    if delta.abs() <= f64::from(flat.max(0)) {
        return 0.0;
    }
    (delta / half).clamp(-1.0, 1.0) as f32
}

/// Normalize a trigger axis (`min..=max` -> `0.0..=1.0`).
pub fn normalize_trigger_axis(val: i32, min: i32, max: i32) -> f32 {
    if max <= min {
        return 0.0;
    }
    ((f64::from(val) - f64::from(min)) / (f64::from(max) - f64::from(min))).clamp(0.0, 1.0) as f32
}

#[cfg(target_os = "linux")]
mod linux_evdev {
    use super::*;
    use std::ffi::CString;
    use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};

    const EV_KEY: u16 = 0x01;
    const EV_ABS: u16 = 0x03;

    const ABS_X: u16 = 0x00;
    const ABS_Y: u16 = 0x01;
    const ABS_Z: u16 = 0x02;
    const ABS_RX: u16 = 0x03;
    const ABS_RY: u16 = 0x04;
    const ABS_RZ: u16 = 0x05;
    const ABS_HAT0X: u16 = 0x10;
    const ABS_HAT0Y: u16 = 0x11;

    const BTN_SOUTH: u16 = 0x130; // A / Cross
    const BTN_EAST: u16 = 0x131; // B / Circle
    const BTN_NORTH: u16 = 0x133; // X on Xbox / Y on Nintendo — wait: Linux kernel BTN_NORTH=0x133, BTN_WEST=0x134
    const BTN_WEST: u16 = 0x134;
    const BTN_TL: u16 = 0x136; // LB / L1
    const BTN_TR: u16 = 0x137; // RB / R1
    const BTN_TL2: u16 = 0x138; // Digital L2 on some pads
    const BTN_TR2: u16 = 0x139; // Digital R2 on some pads
    const BTN_SELECT: u16 = 0x13a;
    const BTN_START: u16 = 0x13b;
    const BTN_THUMBL: u16 = 0x13d;
    const BTN_THUMBR: u16 = 0x13e;

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct InputAbsInfo {
        value: i32,
        minimum: i32,
        maximum: i32,
        fuzz: i32,
        flat: i32,
        resolution: i32,
    }

    // Linux `_IOC` helper matching `<asm-generic/ioctl.h>`.
    const fn ioc_read(ev_type: u8, nr: u8, size: usize) -> libc::c_ulong {
        ((2u64 << 30) | ((size as u64) << 16) | ((ev_type as u64) << 8) | (nr as u64))
            as libc::c_ulong
    }

    fn eviocgbit(ev: u8, len: usize) -> libc::c_ulong {
        ioc_read(b'E', 0x20 + ev, len)
    }

    fn eviocgname(len: usize) -> libc::c_ulong {
        ioc_read(b'E', 0x06, len)
    }

    fn eviocgabs(abs: u8) -> libc::c_ulong {
        ioc_read(b'E', 0x40 + abs, std::mem::size_of::<InputAbsInfo>())
    }

    fn bit_is_set(bytes: &[u8], bit: usize) -> bool {
        let idx = bit / 8;
        idx < bytes.len() && (bytes[idx] & (1u8 << (bit % 8))) != 0
    }

    struct OpenGamepad {
        fd: OwnedFd,
        path: String,
        name: String,
        abs: [InputAbsInfo; 24],
    }

    fn probe_device(path: &str) -> Option<OpenGamepad> {
        let c_path = CString::new(path).ok()?;
        // SAFETY: opening `/dev/input/eventN` non-blocking read-only with CLOEXEC.
        let raw_fd = unsafe {
            libc::open(
                c_path.as_ptr(),
                libc::O_RDONLY | libc::O_NONBLOCK | libc::O_CLOEXEC,
            )
        };
        if raw_fd < 0 {
            return None;
        }
        // SAFETY: uniquely owned file descriptor returned by open(2).
        let fd = unsafe { OwnedFd::from_raw_fd(raw_fd) };

        let mut ev_bits = [0u8; 4];
        // SAFETY: valid ioctl buffer for EVIOCGBIT(0, 4).
        if unsafe {
            libc::ioctl(
                fd.as_raw_fd(),
                eviocgbit(0, ev_bits.len()) as _,
                ev_bits.as_mut_ptr(),
            )
        } < 0
        {
            return None;
        }
        if !bit_is_set(&ev_bits, usize::from(EV_KEY)) || !bit_is_set(&ev_bits, usize::from(EV_ABS))
        {
            return None;
        }

        let mut key_bits = [0u8; 96];
        // SAFETY: valid ioctl buffer for EVIOCGBIT(EV_KEY, 96) covering BTN_SOUTH (0x130).
        if unsafe {
            libc::ioctl(
                fd.as_raw_fd(),
                eviocgbit(EV_KEY as u8, key_bits.len()) as _,
                key_bits.as_mut_ptr(),
            )
        } < 0
        {
            return None;
        }
        // Require standard gamepad south button (`BTN_GAMEPAD` / `BTN_SOUTH`).
        if !bit_is_set(&key_bits, usize::from(BTN_SOUTH)) {
            return None;
        }

        let mut name_buf = [0u8; 128];
        // SAFETY: valid ioctl buffer for EVIOCGNAME(128).
        let name = if unsafe {
            libc::ioctl(
                fd.as_raw_fd(),
                eviocgname(name_buf.len()) as _,
                name_buf.as_mut_ptr(),
            )
        } >= 0
        {
            let nul = name_buf
                .iter()
                .position(|&b| b == 0)
                .unwrap_or(name_buf.len());
            String::from_utf8_lossy(&name_buf[..nul]).trim().to_owned()
        } else {
            "Gamepad".to_owned()
        };

        let mut abs = [InputAbsInfo::default(); 24];
        for (code, slot) in abs.iter_mut().enumerate() {
            let mut info = InputAbsInfo::default();
            // SAFETY: valid InputAbsInfo buffer for EVIOCGABS(code).
            if unsafe { libc::ioctl(fd.as_raw_fd(), eviocgabs(code as u8) as _, &mut info) } >= 0 {
                *slot = info;
            }
        }

        Some(OpenGamepad {
            fd,
            path: path.to_owned(),
            name,
            abs,
        })
    }

    fn find_first_gamepad() -> Option<OpenGamepad> {
        for idx in 0..64 {
            let path = format!("/dev/input/event{idx}");
            if let Some(pad) = probe_device(&path) {
                return Some(pad);
            }
        }
        None
    }

    fn ramp_smooth(cur: f32, target: f32, rate_up: f32, dt_s: f32) -> f32 {
        if target <= cur {
            // Instant release to zero for safety and crisp feel.
            target
        } else {
            (cur + rate_up * dt_s).min(target)
        }
    }

    fn notify_wake(wake_enabled: &AtomicBool, on_event: &Arc<Mutex<Option<WakeCallback>>>) {
        if !wake_enabled.load(Ordering::Relaxed) {
            return;
        }
        if let Ok(slot) = on_event.lock()
            && let Some(cb) = slot.as_ref()
        {
            cb();
        }
    }

    pub(super) fn run_gamepad_loop(
        stop: Arc<AtomicBool>,
        wake_enabled: Arc<AtomicBool>,
        state: Arc<Mutex<GamepadSnapshot>>,
        on_event: Arc<Mutex<Option<WakeCallback>>>,
    ) {
        let started = Instant::now();
        let mut active: Option<OpenGamepad> = None;
        let mut last_scan = Instant::now() - Duration::from_secs(5);
        let mut last_tick = Instant::now();

        let mut raw_rt = 0.0f32;
        let mut raw_lt = 0.0f32;
        let mut tr2_down = false;
        let mut tl2_down = false;
        let mut hat_y_prev = 0i32;

        while !stop.load(Ordering::Relaxed) {
            if active.is_none() {
                if last_scan.elapsed() >= Duration::from_millis(800) {
                    last_scan = Instant::now();
                    if let Some(pad) = find_first_gamepad() {
                        raw_rt = 0.0;
                        raw_lt = 0.0;
                        tr2_down = false;
                        tl2_down = false;
                        hat_y_prev = 0;
                        if let Ok(mut g) = state.lock() {
                            let prev_edges = (
                                g.shift_up_edges,
                                g.shift_down_edges,
                                g.estop_edges,
                                g.clutch_mode_edges,
                                g.gimbal_center_edges,
                                g.wake_edges,
                                g.arm_edges,
                            );
                            *g = GamepadSnapshot {
                                connected: true,
                                device_name: pad.name.clone(),
                                device_path: pad.path.clone(),
                                shift_up_edges: prev_edges.0,
                                shift_down_edges: prev_edges.1,
                                estop_edges: prev_edges.2,
                                clutch_mode_edges: prev_edges.3,
                                gimbal_center_edges: prev_edges.4,
                                wake_edges: prev_edges.5,
                                arm_edges: prev_edges.6,
                                ..GamepadSnapshot::default()
                            };
                        }
                        active = Some(pad);
                        notify_wake(&wake_enabled, &on_event);
                    }
                }
                if active.is_none() {
                    std::thread::sleep(Duration::from_millis(100));
                    continue;
                }
            }

            let Some(pad) = active.as_ref() else {
                continue;
            };
            let mut pfd = libc::pollfd {
                fd: pad.fd.as_raw_fd(),
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: polling valid evdev fd with 10 ms timeout.
            let rc = unsafe { libc::poll(&mut pfd, 1, 10) };
            let mut disconnected =
                rc < 0 && std::io::Error::last_os_error().kind() != std::io::ErrorKind::Interrupted;
            if rc > 0 && (pfd.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0 {
                disconnected = true;
            }

            let mut ev_buf = [unsafe { std::mem::zeroed::<libc::input_event>() }; 32];
            let prev_state = state.lock().ok().map(|g| {
                (
                    g.lx,
                    g.ly,
                    g.rx,
                    g.ry,
                    g.hat_x,
                    g.rt,
                    g.lt,
                    g.lb_clutch,
                    g.lb_down,
                    g.rb_down,
                    g.a_down,
                    g.b_down,
                    g.x_down,
                    g.y_down,
                    g.shift_up_edges,
                    g.shift_down_edges,
                    g.estop_edges,
                    g.clutch_mode_edges,
                    g.gimbal_center_edges,
                    g.wake_edges,
                    g.arm_edges,
                )
            });
            if !disconnected && rc > 0 && (pfd.revents & libc::POLLIN) != 0 {
                loop {
                    let byte_cap = std::mem::size_of_val(&ev_buf);
                    // SAFETY: reading integral number of `libc::input_event` structs from non-blocking evdev fd.
                    let n = unsafe {
                        libc::read(pad.fd.as_raw_fd(), ev_buf.as_mut_ptr().cast(), byte_cap)
                    };
                    if n < 0 {
                        let err = std::io::Error::last_os_error();
                        if err.kind() == std::io::ErrorKind::WouldBlock
                            || err.kind() == std::io::ErrorKind::Interrupted
                        {
                            break;
                        }
                        disconnected = true;
                        break;
                    }
                    let count = (n as usize) / std::mem::size_of::<libc::input_event>();
                    if count == 0 {
                        break;
                    }
                    let now_ms = started.elapsed().as_millis() as u64;
                    if let Ok(mut g) = state.lock() {
                        g.last_event_ms = now_ms;
                        for ev in &ev_buf[..count] {
                            match ev.type_ {
                                EV_ABS => {
                                    let code = ev.code as usize;
                                    let info = pad.abs.get(code).copied().unwrap_or_default();
                                    match ev.code {
                                        ABS_X => {
                                            g.lx = normalize_signed_axis(
                                                ev.value,
                                                info.minimum,
                                                info.maximum,
                                                info.flat,
                                            );
                                        }
                                        ABS_Y => {
                                            // Kernel Y is negative when pushed UP; invert so +ly = forward.
                                            g.ly = -normalize_signed_axis(
                                                ev.value,
                                                info.minimum,
                                                info.maximum,
                                                info.flat,
                                            );
                                        }
                                        ABS_RX => {
                                            g.rx = normalize_signed_axis(
                                                ev.value,
                                                info.minimum,
                                                info.maximum,
                                                info.flat,
                                            );
                                        }
                                        ABS_RY => {
                                            g.ry = -normalize_signed_axis(
                                                ev.value,
                                                info.minimum,
                                                info.maximum,
                                                info.flat,
                                            );
                                        }
                                        ABS_Z => {
                                            let norm = normalize_trigger_axis(
                                                ev.value,
                                                info.minimum,
                                                info.maximum,
                                            );
                                            if (0.05..0.95).contains(&norm) {
                                                g.has_analog_triggers = true;
                                            }
                                            raw_lt = norm;
                                        }
                                        ABS_RZ => {
                                            let norm = normalize_trigger_axis(
                                                ev.value,
                                                info.minimum,
                                                info.maximum,
                                            );
                                            if (0.05..0.95).contains(&norm) {
                                                g.has_analog_triggers = true;
                                            }
                                            raw_rt = norm;
                                        }
                                        ABS_HAT0Y => {
                                            if ev.value < 0 && hat_y_prev >= 0 {
                                                g.shift_up_edges += 1;
                                            } else if ev.value > 0 && hat_y_prev <= 0 {
                                                g.shift_down_edges += 1;
                                            }
                                            hat_y_prev = ev.value;
                                        }
                                        ABS_HAT0X => {
                                            g.hat_x = (ev.value as f32).clamp(-1.0, 1.0);
                                        }
                                        _ => {}
                                    }
                                }
                                EV_KEY => {
                                    let pressed = ev.value != 0;
                                    let rising = ev.value == 1;
                                    match ev.code {
                                        BTN_SOUTH => {
                                            g.a_down = pressed;
                                            if rising {
                                                g.arm_edges += 1;
                                            }
                                        }
                                        BTN_EAST => {
                                            g.b_down = pressed;
                                            if rising {
                                                g.estop_edges += 1;
                                            }
                                        }
                                        BTN_NORTH => {
                                            g.x_down = pressed;
                                            if rising {
                                                g.clutch_mode_edges += 1;
                                            }
                                        }
                                        BTN_WEST => {
                                            g.y_down = pressed;
                                            if rising {
                                                g.wake_edges += 1;
                                            }
                                        }
                                        BTN_TL => {
                                            g.lb_down = pressed;
                                        }
                                        BTN_TR => {
                                            g.rb_down = pressed;
                                            if rising {
                                                g.shift_up_edges += 1;
                                            }
                                        }
                                        BTN_TL2 => {
                                            tl2_down = pressed;
                                        }
                                        BTN_TR2 => {
                                            tr2_down = pressed;
                                        }
                                        BTN_THUMBR if rising => {
                                            g.gimbal_center_edges += 1;
                                        }
                                        BTN_START if rising => {
                                            g.wake_edges += 1;
                                        }
                                        BTN_SELECT | BTN_THUMBL if rising => {
                                            g.shift_down_edges += 1;
                                        }
                                        _ => {}
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                }
            }

            let dt_s = last_tick.elapsed().as_secs_f32().clamp(0.001, 0.1);
            last_tick = Instant::now();

            if disconnected {
                active = None;
                raw_rt = 0.0;
                raw_lt = 0.0;
                tr2_down = false;
                tl2_down = false;
                if let Ok(mut g) = state.lock() {
                    // Zero every live axis immediately on unplug (and trigger estop safety edge).
                    g.connected = false;
                    g.device_name.clear();
                    g.device_path.clear();
                    g.lx = 0.0;
                    g.ly = 0.0;
                    g.rx = 0.0;
                    g.ry = 0.0;
                    g.hat_x = 0.0;
                    g.lt = 0.0;
                    g.rt = 0.0;
                    g.lb_clutch = 0.0;
                    g.lb_down = false;
                    g.rb_down = false;
                    g.estop_edges += 1;
                }
                notify_wake(&wake_enabled, &on_event);
            } else if let Ok(mut g) = state.lock() {
                let target_rt = raw_rt.max(if tr2_down { 1.0 } else { 0.0 });
                let target_lt = raw_lt.max(if tl2_down { 1.0 } else { 0.0 });
                if g.has_analog_triggers {
                    g.rt = target_rt;
                    g.lt = target_lt;
                } else {
                    // Smooth 200 ms ramp on digital triggers (e.g., 8BitDo SN30 Pro) so taps feel progressive.
                    g.rt = ramp_smooth(g.rt, target_rt, 4.5, dt_s);
                    g.lt = ramp_smooth(g.lt, target_lt, 5.5, dt_s);
                }
                let target_clutch = if g.lb_down { 1.0 } else { 0.0 };
                g.lb_clutch = ramp_smooth(g.lb_clutch, target_clutch, 4.0, dt_s);
                let state_changed = prev_state.is_none_or(|p| {
                    (g.lx - p.0).abs() > 1e-4
                        || (g.ly - p.1).abs() > 1e-4
                        || (g.rx - p.2).abs() > 1e-4
                        || (g.ry - p.3).abs() > 1e-4
                        || (g.hat_x - p.4).abs() > 1e-4
                        || (g.rt - p.5).abs() > 1e-4
                        || (g.lt - p.6).abs() > 1e-4
                        || (g.lb_clutch - p.7).abs() > 1e-4
                        || g.lb_down != p.8
                        || g.rb_down != p.9
                        || g.a_down != p.10
                        || g.b_down != p.11
                        || g.x_down != p.12
                        || g.y_down != p.13
                        || g.shift_up_edges != p.14
                        || g.shift_down_edges != p.15
                        || g.estop_edges != p.16
                        || g.clutch_mode_edges != p.17
                        || g.gimbal_center_edges != p.18
                        || g.wake_edges != p.19
                        || g.arm_edges != p.20
                });
                drop(g);
                if state_changed {
                    notify_wake(&wake_enabled, &on_event);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cockpit_mapper_handles_gears_brake_clutch_feathering_and_tank_pivot() {
        let mapper = CockpitMapper::default();

        // Park locks all wheel velocity.
        let park = mapper.map(
            CockpitInput {
                throttle: 1.0,
                steer: 1.0,
                gear: Gear::Park,
                ..CockpitInput::default()
            },
            0.02,
        );
        assert_eq!(park.v_mps, 0.0);
        assert_eq!(park.omega_rps, 0.0);

        // Gear 2 full throttle straight ahead -> 0.14 m/s.
        let fwd = mapper.map(
            CockpitInput {
                throttle: 1.0,
                gear: Gear::Gear2,
                ..CockpitInput::default()
            },
            0.02,
        );
        assert!((fwd.v_mps - 0.14).abs() < 1e-6);
        assert!(!fwd.allow_reverse);
        assert_eq!(fwd.clutch_role, ClutchRole::Disengaged);

        // Half clutch smoothly feathers forward speed down.
        let half = mapper.map(
            CockpitInput {
                throttle: 1.0,
                clutch: 0.52,
                gear: Gear::Gear2,
                ..CockpitInput::default()
            },
            0.02,
        );
        assert!(half.v_mps > 0.04 && half.v_mps < 0.09, "half={half:?}");
        assert_eq!(half.clutch_role, ClutchRole::Feathering);

        // Full clutch cuts forward speed to zero and unlocks full zero-radius tank pivot.
        let pivot = mapper.map(
            CockpitInput {
                throttle: 1.0,
                steer: 1.0,
                clutch: 1.0,
                gear: Gear::Gear2,
                ..CockpitInput::default()
            },
            0.02,
        );
        assert_eq!(pivot.v_mps, 0.0);
        assert!((pivot.omega_rps - 1.30).abs() < 1e-6);
        assert_eq!(pivot.clutch_role, ClutchRole::TankPivot);

        // Reverse enables allow_reverse and flips steering arc intuitively.
        let rev = mapper.map(
            CockpitInput {
                throttle: 1.0,
                steer: 0.8,
                gear: Gear::Reverse,
                ..CockpitInput::default()
            },
            0.02,
        );
        assert!(rev.v_mps < -0.07);
        assert!(rev.allow_reverse);
        assert!(rev.omega_rps < 0.0);

        // Hard brake overrides throttle completely.
        let brk = mapper.map(
            CockpitInput {
                throttle: 1.0,
                brake: 0.9,
                steer: 0.5,
                gear: Gear::Gear3,
                ..CockpitInput::default()
            },
            0.02,
        );
        assert_eq!(brk.v_mps, 0.0);
        assert_eq!(brk.omega_rps, 0.0);
        assert!(brk.braking);

        // GimbalDecouple clutch mode holds wheels stopped and pans gimbal with steer.
        let dec = mapper.map(
            CockpitInput {
                throttle: 1.0,
                steer: 1.0,
                clutch: 0.9,
                gear: Gear::Gear2,
                clutch_mode: ClutchMode::GimbalDecouple,
                ..CockpitInput::default()
            },
            0.1,
        );
        assert_eq!(dec.v_mps, 0.0);
        assert_eq!(dec.omega_rps, 0.0);
        assert_eq!(dec.clutch_role, ClutchRole::GimbalDecouple);
        assert!(dec.gimbal_delta_pan_deg > 5.0);
    }

    #[test]
    fn teleop_udp_packets_roundtrip_compact_json() {
        let pkt = TeleopPacket {
            session_id: 0x1234_5678,
            seq: 42,
            op: TeleopOp::Drive {
                v_mps: 0.14,
                omega_rps: -0.35,
                lease_ms: 180,
                allow_reverse: false,
                soft_wall: true,
            },
        };
        let wire = serde_json::to_vec(&pkt).unwrap();
        assert!(wire.len() < 160, "compact UDP payload: {}B", wire.len());
        let decoded: TeleopPacket = serde_json::from_slice(&wire).unwrap();
        assert_eq!(decoded, pkt);

        let reply = TeleopReply {
            seq: 42,
            ok: true,
            code: 200,
            applied_v_mps: 0.08,
            applied_omega_rps: -0.35,
            reflex_scale: 0.57,
            forward_clearance_m: Some(0.41),
            reflex_veto: false,
            reflex_blocker: None,
            mode: "drive".to_owned(),
            waking: false,
            error: None,
        };
        let rwire = serde_json::to_vec(&reply).unwrap();
        let rdec: TeleopReply = serde_json::from_slice(&rwire).unwrap();
        assert_eq!(rdec, reply);
    }

    #[test]
    fn axis_normalization_and_gamepad_analog_clutch_mapping() {
        assert_eq!(normalize_signed_axis(0, -32768, 32767, 128), 0.0);
        assert_eq!(normalize_signed_axis(100, -32768, 32767, 128), 0.0);
        assert!((normalize_signed_axis(32767, -32768, 32767, 128) - 1.0).abs() < 1e-3);
        assert!((normalize_signed_axis(-32768, -32768, 32767, 128) + 1.0).abs() < 1e-3);
        assert!((normalize_trigger_axis(128, 0, 255) - 0.502).abs() < 0.01);

        // TwinStick (default): Right Stick Y = variable throttle/brake, Left Stick X = steer.
        let snap_twin = GamepadSnapshot {
            connected: true,
            lx: 0.5,
            ly: -0.61,
            ry: 0.70,
            hat_x: -1.0,
            ..GamepadSnapshot::default()
        };
        let c_twin = snap_twin.to_cockpit_input(
            Gear::Gear2,
            ClutchMode::PivotAndFeather,
            GamepadDriveLayout::TwinStick,
            true,
        );
        assert!((c_twin.steer - 0.5).abs() < 1e-5);
        assert!((c_twin.throttle - 0.70).abs() < 1e-5);
        assert_eq!(c_twin.brake, 0.0);
        assert!((c_twin.clutch - 0.5).abs() < 0.01);
        assert_eq!(c_twin.gimbal_pan_axis, -1.0);

        let snap_brake = GamepadSnapshot {
            connected: true,
            ry: -0.65,
            ..GamepadSnapshot::default()
        };
        let c_brk = snap_brake.to_cockpit_input(
            Gear::Gear2,
            ClutchMode::PivotAndFeather,
            GamepadDriveLayout::TwinStick,
            false,
        );
        assert_eq!(c_brk.throttle, 0.0);
        assert!((c_brk.brake - 0.65).abs() < 1e-5);

        // Triggers layout: RT/LT drive throttle/brake and Right Stick ↓ can serve as analog clutch.
        let snap_trig = GamepadSnapshot {
            connected: true,
            lx: 0.5,
            rt: 0.6,
            ry: -0.75,
            ..GamepadSnapshot::default()
        };
        let c_trig = snap_trig.to_cockpit_input(
            Gear::Gear2,
            ClutchMode::PivotAndFeather,
            GamepadDriveLayout::Triggers,
            true,
        );
        assert!((c_trig.throttle - 0.6).abs() < 1e-5);
        assert!((c_trig.clutch - 0.75).abs() < 1e-5);
        assert_eq!(c_trig.gimbal_tilt_axis, 0.0);
    }
}
