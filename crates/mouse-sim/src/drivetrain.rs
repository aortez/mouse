//! Deterministic skid-steer response in the step-start frame (+forward, +right).
//! Wheel distances are signed. Heading is unwrapped, positive clockwise.
//! The effective track captures net turning scrub. Wheel spacing is a separate input.

use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Response {
    pub gain: f64,
    pub tau_s: f64,
}

impl Response {
    /// Exact end speed and signed travel for a constant setpoint.
    pub fn advance(self, initial: f64, setpoint: f64, dt_s: f64) -> (f64, f64) {
        let target = self.gain * setpoint;
        if dt_s == 0.0 {
            return (initial, 0.0);
        }
        if self.tau_s == 0.0 {
            return (target, target * dt_s);
        }
        let change = (initial - target) * (-dt_s / self.tau_s).exp_m1();
        (initial + change, target * dt_s - self.tau_s * change)
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DriveModel {
    /// (left + right) / 2
    pub rolling: Response,
    /// (left - right) / 2
    pub steering: Response,
    /// The ESP32 actively brakes when both setpoints are zero.
    pub brake_tau_s: f64,
    pub effective_track_m: f64,
}

impl DriveModel {
    pub const IDEAL: Self = Self {
        rolling: Response {
            gain: 1.0,
            tau_s: 0.0,
        },
        steering: Response {
            gain: 1.0,
            tau_s: 0.0,
        },
        brake_tau_s: 0.0,
        effective_track_m: 0.28,
    };

    /// Check parameter ranges supported by the rover simulator.
    pub fn validate(self) -> Result<Self, &'static str> {
        if ![self.rolling.gain, self.steering.gain]
            .iter()
            .all(|g| (0.1..=2.0).contains(g))
            || ![self.rolling.tau_s, self.steering.tau_s, self.brake_tau_s]
                .iter()
                .all(|t| (0.0..=1.0).contains(t))
            || !(0.10..=0.8).contains(&self.effective_track_m)
        {
            return Err("invalid drivetrain gain, time constant or effective track");
        }
        Ok(self)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize)]
pub struct Pose {
    pub forward_m: f64,
    pub right_m: f64,
    pub yaw_rad: f64,
}

impl Pose {
    /// Integrate a short arc with constant curvature.
    pub fn advance(&mut self, ds_m: f64, turn_rad: f64) {
        self.advance_body(ds_m, 0., turn_rad);
    }

    /// Exact integral of constant body-frame forward and right velocities
    /// over an arc. Distances are signed metres, yaw is clockwise radians.
    pub fn advance_body(&mut self, forward_m: f64, right_m: f64, turn_rad: f64) {
        let half = turn_rad * 0.5;
        let chord = |distance: f64| {
            if half.abs() < 1e-8 {
                distance
            } else {
                distance * half.sin() / half
            }
        };
        let (f, r) = (chord(forward_m), chord(right_m));
        let (s, c) = (self.yaw_rad + half).sin_cos();
        self.forward_m += f * c - r * s;
        self.right_m += f * s + r * c;
        self.yaw_rad += turn_rad;
    }
}

/// Loss of forward progress when the wheels disagree more than the measured
/// turn explains. The nominal wheel spacing is distinct from effective track.
/// This model is for forward rolling motion, with no correction on pivots.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct RollingSlip {
    track_m: f64,
    fraction: f64,
}

impl RollingSlip {
    pub fn new(track_m: f64, fraction: f64) -> Result<Self, &'static str> {
        if !track_m.is_finite() || track_m <= 0. || !(0.0..=1.0).contains(&fraction) {
            return Err("rolling slip needs a positive track and a fraction in [0,1]");
        }
        Ok(Self { track_m, fraction })
    }

    /// Signed side travel in metres and unwrapped heading increment in radians.
    pub fn loss_m(self, left: f64, right: f64, yaw: f64) -> f64 {
        let forward = ((left + right) * 0.5).max(0.);
        let differential = (0.5 * (left - right).abs()).min(forward);
        self.fraction * (differential - 0.5 * self.track_m * yaw.abs()).max(0.)
    }
}

/// Fraction of the outside wheel's *extra* travel transmitted to the
/// floor in a forward turn. At zero, both contact patches cover the
/// inner wheel's distance even if the outer encoder is spinning.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct TurnGrip(f64);

impl TurnGrip {
    pub const FULL: Self = Self(1.);

    pub fn new(retained: f64) -> Result<Self, &'static str> {
        if !(0.0..=1.0).contains(&retained) {
            return Err("retained turn response must be in [0,1]");
        }
        Ok(Self(retained))
    }

    /// Reduce only the excess side travel. Pivots, reverse and straight
    /// travel keep their usual response.
    /// The inputs and outputs are the mean wheel distance and half the
    /// signed left-minus-right distance, both in metres.
    pub fn contact(self, mean: f64, half_diff: f64) -> (f64, f64) {
        if mean <= half_diff.abs() {
            return (mean, half_diff);
        }
        (mean - (1. - self.0) * half_diff.abs(), self.0 * half_diff)
    }
}

/// How wheel travel reaches the floor for one integration interval.
/// All losses and sideways motion are opt-in. They affect chassis pose
/// while encoders continue to report motion at the shafts.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct Contact {
    transfer: [f64; 2],
    lateral_m_per_rad: f64,
    /// Applied before per-side transfer on forward rolling turns.
    pub turn_grip: TurnGrip,
    /// Applied to the remaining contact travel after per-side transfer.
    pub rolling_slip: Option<RollingSlip>,
}

impl Default for Contact {
    fn default() -> Self {
        Self {
            transfer: [1.; 2],
            lateral_m_per_rad: 0.,
            turn_grip: TurnGrip::FULL,
            rolling_slip: None,
        }
    }
}

impl Contact {
    /// Fractions of signed travel retained on the left and right sides.
    /// A negative lateral coefficient moves the center outwards during
    /// forward turns. This coefficient can also represent a fixed offset
    /// between the tracked point and the effective center of rotation.
    pub fn new(transfer: [f64; 2], lateral_m_per_rad: f64) -> Result<Self, &'static str> {
        if !transfer.iter().all(|x| (0.0..=1.0).contains(x)) || !lateral_m_per_rad.is_finite() {
            return Err("contact requires two fractions in [0,1] and a finite lateral coefficient");
        }
        Ok(Self {
            transfer,
            lateral_m_per_rad,
            ..Self::default()
        })
    }

    fn advance(self, pose: &mut Pose, mean: f64, half_diff: f64, forward: bool, track_m: f64) {
        let rolling = forward && mean > half_diff.abs();
        let (mut ds, mut dw) = if rolling {
            self.turn_grip.contact(mean, half_diff)
        } else {
            (mean, half_diff)
        };
        if self.transfer != [1.; 2] {
            let l = (ds + dw) * self.transfer[0];
            let r = (ds - dw) * self.transfer[1];
            ds = 0.5 * (l + r);
            dw = 0.5 * (l - r);
        }
        let yaw = 2. * dw / track_m;
        let loss = self
            .rolling_slip
            .map_or(0., |s| s.loss_m(ds + dw, ds - dw, yaw));
        let lateral = if rolling {
            self.lateral_m_per_rad * yaw
        } else {
            0.
        };
        pose.advance_body(ds - loss, lateral, yaw);
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DriveState {
    pub pose: Pose,
    /// Cumulative signed wheel travel [left, right] before floor losses.
    pub distance_m: [f64; 2],
    pub speed_mps: [f64; 2],
}

impl DriveState {
    /// Hold one left/right wheel command on the default surface.
    /// See [Self::advance_on] for units and input requirements.
    pub fn advance(&mut self, model: DriveModel, command: [f64; 2], dt_s: f64) {
        self.advance_on(model, command, dt_s, Contact::default());
    }

    /// Integrate one constant setpoint in m/s and a constant contact state.
    /// Wheel travel is integrated analytically. The pose uses one arc per
    /// interval, so use short ticks for changing curvature and split at
    /// contact or command changes. Active braking uses the
    /// brake time constant whenever both commands are zero.
    ///
    /// # Panics
    /// Panics for a rejected [DriveModel::validate] result, nonfinite inputs
    /// or a negative time interval. Validate external input before replay.
    pub fn advance_on(
        &mut self,
        model: DriveModel,
        command: [f64; 2],
        dt_s: f64,
        contact: Contact,
    ) {
        assert!(dt_s.is_finite() && dt_s >= 0.0);
        assert!(model.validate().is_ok() && command.iter().all(|v| v.is_finite()));
        if dt_s == 0. {
            return;
        }
        let [l, r] = self.speed_mps;
        let [cl, cr] = command;
        let mut mean = model.rolling;
        let mut diff = model.steering;
        if command == [0.0; 2] {
            mean.tau_s = model.brake_tau_s;
            diff.tau_s = model.brake_tau_s;
        }
        let (v, ds) = mean.advance((l + r) * 0.5, (cl + cr) * 0.5, dt_s);
        let (w, dw) = diff.advance((l - r) * 0.5, (cl - cr) * 0.5, dt_s);
        self.speed_mps = [v + w, v - w];
        self.distance_m[0] += ds + dw;
        self.distance_m[1] += ds - dw;
        contact.advance(
            &mut self.pose,
            ds,
            dw,
            cl > 0. && cr > 0.,
            model.effective_track_m,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn independent_side_loss_is_signed_and_keeps_the_same_encoder_counts() {
        for (transfer, expected) in [([0.75, 1.], -0.1), ([1., 0.75], 0.1), ([0.75; 2], 0.)] {
            for sign in [1., -1.] {
                let mut state = DriveState::default();
                let u = [sign * 0.112; 2];
                state.advance_on(
                    DriveModel::IDEAL,
                    u,
                    1.,
                    Contact::new(transfer, 0.).unwrap(),
                );
                assert_eq!(state.speed_mps, u);
                assert_eq!(state.distance_m, u);
                assert!((state.pose.yaw_rad - sign * expected).abs() < 1e-12);
                let mut truth = Pose::default();
                truth.advance(sign * 0.056 * (transfer[0] + transfer[1]), sign * expected);
                assert!((state.pose.forward_m - truth.forward_m).abs() < 1e-12);
                assert!((state.pose.right_m - truth.right_m).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn staggered_crossing_only_turns_while_one_side_has_changed() {
        let mut state = DriveState::default();
        let mut control = state;
        let model = DriveModel {
            brake_tau_s: 0.03,
            ..DriveModel::IDEAL
        };
        for i in 0..70 {
            let cmd = if i < 60 { [0.112; 2] } else { [0.; 2] };
            let transfer = [20, 30].map(|arrival| if i >= arrival { 0.75 } else { 1. });
            state.advance_on(model, cmd, 0.05, Contact::new(transfer, 0.).unwrap());
            control.advance(model, cmd, 0.05);
            assert_eq!(state.distance_m, control.distance_m);
            assert_eq!(state.speed_mps, control.speed_mps);
            // 0.112 m/s × 25% × 50 ms / 0.28 m per staggered tick.
            let expected = -0.005 * f64::from((i + 1 - 20).clamp(0, 10));
            assert!((state.pose.yaw_rad - expected).abs() < 1e-12);
        }
        assert!(state.pose.right_m < 0.);
        assert!(state.speed_mps[0] < 1e-7);
    }

    #[test]
    fn wheel_spin_can_show_forward_encoders_and_no_chassis_motion() {
        let mut state = DriveState::default();
        let contact = Contact::new([0.; 2], -0.01).unwrap();
        state.advance_on(DriveModel::IDEAL, [0.17, 0.05], 1., contact);
        assert!(state.distance_m.iter().all(|v| *v > 0.));
        assert_eq!(state.pose, Pose::default());
    }

    #[test]
    fn lateral_displacement_rotates_with_the_chassis_and_mirrors() {
        // At the end of a quarter turn, lateral motion has contributed
        // to both start-frame axes. The outer displacement is 1 cm on each.
        for (cmd, sign) in [([0.18, 0.04], 1.), ([0.04, 0.18], -1.)] {
            let mut nominal = DriveState::default();
            let mut offset = nominal;
            nominal.advance(DriveModel::IDEAL, cmd, std::f64::consts::PI);
            let surface = Contact::new([1.; 2], -0.01).unwrap();
            for _ in 0..20 {
                offset.advance_on(DriveModel::IDEAL, cmd, std::f64::consts::PI / 20., surface);
            }
            assert!((offset.pose.yaw_rad - sign * std::f64::consts::FRAC_PI_2).abs() < 1e-12);
            assert!((offset.pose.forward_m - nominal.pose.forward_m - 0.01).abs() < 1e-12);
            assert!((offset.pose.right_m - nominal.pose.right_m + sign * 0.01).abs() < 1e-12);
            assert!((nominal.pose.yaw_rad - offset.pose.yaw_rad).abs() < 1e-12);
            for i in 0..2 {
                assert!((nominal.distance_m[i] - offset.distance_m[i]).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn reject_invalid_surface_parameters() {
        for invalid in [-0.1, 1.01, f64::INFINITY, f64::NAN] {
            assert!(Contact::new([1., invalid], 0.).is_err());
            assert!(Contact::new([invalid, 1.], 0.).is_err());
        }
        assert!(Contact::new([1.; 2], f64::NAN).is_err());
        assert!(Contact::new([1.; 2], f64::INFINITY).is_err());
    }

    #[test]
    fn turn_grip_changes_chassis_motion_and_preserves_both_encoders() {
        for bad in [-0.01, 1.01, f64::INFINITY, f64::NAN] {
            assert!(TurnGrip::new(bad).is_err());
        }
        let model = DriveModel::IDEAL;
        let slip = Some(RollingSlip::new(0.125, 0.67).unwrap());
        for (wheels, sign) in [([0.20, 0.04], 1.), ([0.04, 0.20], -1.)] {
            let drive = |q| {
                let mut s = DriveState::default();
                s.advance_on(
                    model,
                    wheels,
                    1.,
                    Contact {
                        rolling_slip: slip,
                        turn_grip: TurnGrip::new(q).unwrap(),
                        ..Contact::default()
                    },
                );
                s
            };
            let full = drive(1.);
            let half = drive(0.5);
            let lost = drive(0.);
            for s in [half, lost] {
                assert_eq!(s.speed_mps, full.speed_mps);
                assert_eq!(s.distance_m, full.distance_m);
            }
            // The slower wheel still covers 4 cm. Only the outside
            // wheel's extra 16 cm can be lost to spin.
            assert_eq!(lost.pose.yaw_rad, 0.);
            assert!((lost.pose.forward_m - 0.04).abs() < 1e-12);
            assert!((half.pose.yaw_rad - sign * 0.08 / 0.28).abs() < 1e-12);
            let mut expected = DriveState::default();
            let reduced = if sign > 0. {
                [0.12, 0.04]
            } else {
                [0.04, 0.12]
            };
            expected.advance_on(
                model,
                reduced,
                1.,
                Contact {
                    rolling_slip: slip,
                    ..Contact::default()
                },
            );
            assert!((half.pose.forward_m - expected.pose.forward_m).abs() < 1e-12);
            assert!((half.pose.right_m - expected.pose.right_m).abs() < 1e-12);
        }
    }

    #[test]
    fn grip_does_not_change_pivots_reverse_straights_or_active_braking() {
        let model = DriveModel {
            brake_tau_s: 0.1,
            ..DriveModel::IDEAL
        };
        for cmd in [[0.12, -0.12], [0., 0.1], [-0.12, -0.05], [0.1; 2], [0.; 2]] {
            let mut a = DriveState {
                speed_mps: [0.2, 0.08],
                ..DriveState::default()
            };
            let mut b = a;
            a.advance(model, cmd, 0.05);
            b.advance_on(
                model,
                cmd,
                0.05,
                Contact {
                    turn_grip: TurnGrip::new(0.).unwrap(),
                    ..Contact::new([1.; 2], -0.01).unwrap()
                },
            );
            assert_eq!(a.pose, b.pose);
            assert_eq!(a.distance_m, b.distance_m);
        }
    }

    #[test]
    fn only_unexplained_forward_differential_loses_distance() {
        let slip = RollingSlip::new(0.125, 0.6).unwrap();
        assert_eq!(slip.loss_m(0.1, 0.1, 0.), 0.);
        assert_eq!(slip.loss_m(0.1, -0.1, 0.), 0.);
        assert_eq!(slip.loss_m(-0.1, -0.2, -0.1), 0.);
        assert_eq!(slip.loss_m(0.15, 0.05, 0.8), 0.);
        let loss = slip.loss_m(0.15, 0.05, 0.4);
        assert!((loss - 0.015).abs() < 1e-12);
        assert_eq!(loss, slip.loss_m(0.05, 0.15, -0.4));
        assert!(RollingSlip::new(0., 1.).is_err());
        assert!(RollingSlip::new(0.125, f64::NAN).is_err());
    }

    #[test]
    fn forward_slip_preserves_encoder_and_gyro_feedback() {
        let slip = RollingSlip::new(0.125, 0.7).unwrap();
        let (mut base, mut sliding) = (DriveState::default(), DriveState::default());
        for cmd in [[0.19, 0.05], [0.17, 0.04], [0., 0.]] {
            base.advance(DriveModel::IDEAL, cmd, 0.1);
            sliding.advance_on(
                DriveModel::IDEAL,
                cmd,
                0.1,
                Contact {
                    rolling_slip: Some(slip),
                    ..Contact::default()
                },
            );
            assert_eq!(base.speed_mps, sliding.speed_mps);
            assert_eq!(base.distance_m, sliding.distance_m);
            assert_eq!(base.pose.yaw_rad, sliding.pose.yaw_rad);
            assert!(sliding.pose.forward_m < base.pose.forward_m);
        }
    }

    #[test]
    fn exact_response_is_independent_of_subdivision() {
        let r = Response {
            gain: 0.87,
            tau_s: 0.13,
        };
        let (speed, distance) = r.advance(0.01, 0.18, 0.2);
        let (v, a) = r.advance(0.01, 0.18, 0.06);
        let (end, b) = r.advance(v, 0.18, 0.14);
        assert!((speed - end).abs() < 1e-12);
        assert!((distance - a - b).abs() < 1e-12);
        assert!(distance > 0.0 && distance < speed * 0.2);
    }

    #[test]
    fn arc_is_clockwise_and_heading_does_not_wrap() {
        let mut state = DriveState::default();
        for _ in 0..5 {
            state.advance(DriveModel::IDEAL, [0.28, 0.0], std::f64::consts::FRAC_PI_2);
        }
        assert!((state.pose.forward_m - 0.14).abs() < 1e-12);
        assert!((state.pose.right_m - 0.14).abs() < 1e-12);
        assert!(state.pose.yaw_rad > std::f64::consts::TAU);
    }

    #[test]
    fn stop_uses_brake_time_and_reaches_rest() {
        let model = DriveModel {
            brake_tau_s: 0.03,
            ..DriveModel::IDEAL
        };
        let mut state = DriveState::default();
        state.advance(model, [0.1, 0.1], 1.0);
        state.advance(model, [0.0, 0.0], 1.0);
        assert!(state.speed_mps[0].abs() < 1e-12);
        assert!((state.pose.forward_m - 0.103).abs() < 1e-12);
        assert_eq!(state.pose.right_m, 0.0);
    }
}
