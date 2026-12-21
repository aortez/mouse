//! Compact pure-Rust neural navigation controller operating strictly on Mouse's
//! 111-float ego-centric `PolarObservation` ring (`111 -> 32 -> 16 -> 2` tanh MLP).
//!
//! Architecture & safety boundary:
//! - Input: `[proximity, masked, missing] × 36 + [goal_sin, goal_cos, tanh_dist]` (111 floats).
//!   Never accesses global coordinates or ground-truth room geometry.
//! - Output: `(linear_mps in [0.0, 0.42], omega_rad_s in [-1.80, +1.80])` mapped to
//!   differential-drive wheel speeds and always gated by `reflex::supervise`.
//! - Training: Deterministic multi-layout DAgger (expert rollouts + domain-randomized
//!   near-wall recovery poses + closed-loop corrective rollouts) using Adam + cosine LR
//!   decay, holding out `RoomLayout::Crossroads` strictly for unseen generalization tests.

use std::fmt::Write as _;

use crate::comparison::bearing_deg;
use crate::frontier::ExplorePolicy;
use crate::occupancy::{Mount, Pose};
use crate::patrol::{DynamicRoom, ROVER_RADIUS_M, RoomLayout, TRACK_WIDTH_M};
use crate::polar::{POLAR_SECTORS, PolarObservation, drive_toward_view};
use crate::reflex;
use crate::runtime::{ExperimentRuntime, NavControllerKind, RuntimeCommand, RuntimeConfig};

pub const NAV_INPUT_DIM: usize = POLAR_SECTORS * 3 + 3; // 111
pub const NAV_H1: usize = 32;
pub const NAV_H2: usize = 16;
pub const NAV_OUT: usize = 2;

pub const NAV_W1_LEN: usize = NAV_H1 * NAV_INPUT_DIM;
pub const NAV_W2_LEN: usize = NAV_H2 * NAV_H1;
pub const NAV_W3_LEN: usize = NAV_OUT * NAV_H2;
pub const NAV_PARAM_COUNT: usize = NAV_W1_LEN + NAV_H1 + NAV_W2_LEN + NAV_H2 + NAV_W3_LEN + NAV_OUT;

const MAX_LINEAR_MPS: f64 = 0.42;
const MAX_OMEGA_RAD_S: f64 = 1.80;

#[derive(Clone, Debug)]
pub struct NavNet {
    pub w1: Vec<f32>,
    pub b1: Vec<f32>,
    pub w2: Vec<f32>,
    pub b2: Vec<f32>,
    pub w3: Vec<f32>,
    pub b3: Vec<f32>,
}

#[derive(Clone, Debug)]
struct ForwardCache {
    h1: [f32; NAV_H1],
    h2: [f32; NAV_H2],
    out: [f32; NAV_OUT],
}

impl NavNet {
    /// Load the baked, deterministically trained navigation weights.
    pub fn pretrained() -> Self {
        crate::learned_nav_weights::pretrained_nav_net()
    }

    /// Deterministic Xavier/Glorot-initialized network for fresh training runs.
    pub fn new_seeded(seed: u64) -> Self {
        let mut rng = Rng::new(seed);
        let s1 = (2.0_f32 / (NAV_INPUT_DIM + NAV_H1) as f32).sqrt();
        let s2 = (2.0_f32 / (NAV_H1 + NAV_H2) as f32).sqrt();
        let s3 = (2.0_f32 / (NAV_H2 + NAV_OUT) as f32).sqrt();

        let w1 = (0..NAV_W1_LEN).map(|_| rng.normal() * s1).collect();
        let b1 = vec![0.0; NAV_H1];
        let w2 = (0..NAV_W2_LEN).map(|_| rng.normal() * s2).collect();
        let b2 = vec![0.0; NAV_H2];
        let w3 = (0..NAV_W3_LEN).map(|_| rng.normal() * s3).collect();
        let b3 = vec![0.0; NAV_OUT];
        Self {
            w1,
            b1,
            w2,
            b2,
            w3,
            b3,
        }
    }

    /// Evaluate the `111 -> 32 -> 16 -> 2` tanh MLP on a polar feature vector.
    pub fn forward(&self, x: &[f32; NAV_INPUT_DIM]) -> [f32; NAV_OUT] {
        self.forward_with_cache(x).out
    }

    fn forward_with_cache(&self, x: &[f32; NAV_INPUT_DIM]) -> ForwardCache {
        let mut h1 = [0.0_f32; NAV_H1];
        for (j, slot) in h1.iter_mut().enumerate() {
            let row = &self.w1[j * NAV_INPUT_DIM..(j + 1) * NAV_INPUT_DIM];
            let mut sum = self.b1[j];
            for i in 0..NAV_INPUT_DIM {
                sum += row[i] * x[i];
            }
            *slot = sum.tanh();
        }

        let mut h2 = [0.0_f32; NAV_H2];
        for (k, slot) in h2.iter_mut().enumerate() {
            let row = &self.w2[k * NAV_H1..(k + 1) * NAV_H1];
            let mut sum = self.b2[k];
            for (j, &hj) in h1.iter().enumerate() {
                sum += row[j] * hj;
            }
            *slot = sum.tanh();
        }

        let mut out = [0.0_f32; NAV_OUT];
        for (m, slot) in out.iter_mut().enumerate() {
            let row = &self.w3[m * NAV_H2..(m + 1) * NAV_H2];
            let mut sum = self.b3[m];
            for (k, &hk) in h2.iter().enumerate() {
                sum += row[k] * hk;
            }
            *slot = sum.tanh();
        }

        ForwardCache { h1, h2, out }
    }

    /// Convert raw `tanh` outputs `[-1, 1]^2` into differential-drive `(left_mps, right_mps)`.
    pub fn raw_to_wheels(out: [f32; NAV_OUT]) -> (f64, f64) {
        let linear = (0.5 * (f64::from(out[0]) + 1.0) * MAX_LINEAR_MPS).clamp(0.0, MAX_LINEAR_MPS);
        let omega = (f64::from(out[1]) * MAX_OMEGA_RAD_S).clamp(-MAX_OMEGA_RAD_S, MAX_OMEGA_RAD_S);
        let half_diff = 0.5 * omega * TRACK_WIDTH_M;
        (linear + half_diff, linear - half_diff)
    }

    /// Encode target differential-drive wheel speeds into normalized `[-1, 1]^2` network targets.
    pub fn wheels_to_raw(left_mps: f64, right_mps: f64) -> [f32; NAV_OUT] {
        let linear = (0.5 * (left_mps + right_mps)).clamp(0.0, MAX_LINEAR_MPS);
        let omega =
            ((left_mps - right_mps) / TRACK_WIDTH_M).clamp(-MAX_OMEGA_RAD_S, MAX_OMEGA_RAD_S);
        let v_norm = ((linear / MAX_LINEAR_MPS) * 2.0 - 1.0).clamp(-0.98, 0.98) as f32;
        let w_norm = (omega / MAX_OMEGA_RAD_S).clamp(-0.98, 0.98) as f32;
        [v_norm, w_norm]
    }

    /// Compute raw (unsupervised) differential-drive wheel commands toward a viewpoint so
    /// `ExperimentRuntime` can apply a single authoritative `reflex::supervise_with_motion` gate.
    pub fn drive_toward_view_raw(
        &self,
        pose: Pose,
        polar: &PolarObservation,
        final_goal: (f64, f64),
        final_heading_deg: f64,
    ) -> Option<(f64, f64)> {
        let dist_final = (final_goal.0 - pose.x_m).hypot(final_goal.1 - pose.y_m);
        if dist_final <= 0.055 {
            let yaw_err = bearing_deg(final_heading_deg, pose.heading_deg);
            if yaw_err.abs() <= 3.0 {
                return None;
            }
            let omega = (yaw_err.to_radians() * 2.4).clamp(-1.55, 1.55);
            let w = 0.5 * omega * TRACK_WIDTH_M;
            return Some((w, -w));
        }

        let features = polar.to_features();
        let raw = self.forward(&features);
        Some(Self::raw_to_wheels(raw))
    }

    /// Compute Reflex-supervised differential-drive wheel commands toward a viewpoint.
    /// During transit (`dist_final > 0.055 m`), all steering and obstacle-avoidance commands
    /// come strictly from the 111-float ego-centric neural network; once arrived at the
    /// viewpoint position, Mouse settles onto `final_heading_deg` before returning `None`.
    pub fn drive_toward_view(
        &self,
        pose: Pose,
        polar: &PolarObservation,
        final_goal: (f64, f64),
        final_heading_deg: f64,
    ) -> Option<(f64, f64)> {
        let (left_mps, right_mps) =
            self.drive_toward_view_raw(pose, polar, final_goal, final_heading_deg)?;
        let supervised = reflex::supervise(left_mps, right_mps, Some(polar), 0.0);
        Some((supervised.left_mps, supervised.right_mps))
    }

    /// Flatten all 4,146 parameters into a single slice-ordered vector.
    pub fn to_flat_params(&self) -> Vec<f32> {
        let mut flat = Vec::with_capacity(NAV_PARAM_COUNT);
        flat.extend_from_slice(&self.w1);
        flat.extend_from_slice(&self.b1);
        flat.extend_from_slice(&self.w2);
        flat.extend_from_slice(&self.b2);
        flat.extend_from_slice(&self.w3);
        flat.extend_from_slice(&self.b3);
        flat
    }

    /// Reconstruct a `NavNet` from a flat `NAV_PARAM_COUNT` parameter slice.
    pub fn from_flat_params(flat: &[f32]) -> Result<Self, String> {
        if flat.len() != NAV_PARAM_COUNT {
            return Err(format!(
                "expected {NAV_PARAM_COUNT} nav weights, got {}",
                flat.len()
            ));
        }
        let mut idx = 0;
        let mut take = |n: usize| -> Vec<f32> {
            let slice = flat[idx..idx + n].to_vec();
            idx += n;
            slice
        };
        Ok(Self {
            w1: take(NAV_W1_LEN),
            b1: take(NAV_H1),
            w2: take(NAV_W2_LEN),
            b2: take(NAV_H2),
            w3: take(NAV_W3_LEN),
            b3: take(NAV_OUT),
        })
    }

    /// Render the weights as a self-contained Rust source module for embedding in `mouse-sim`.
    pub fn to_rust_source(&self, metadata_comment: &str) -> String {
        let flat = self.to_flat_params();
        let mut out = String::with_capacity(flat.len() * 11 + 512);
        let _ = writeln!(
            out,
            "//! Pretrained weights for the 111 -> 32 -> 16 -> 2 ego-centric polar navigation MLP."
        );
        for line in metadata_comment.lines() {
            let _ = writeln!(out, "//! {line}");
        }
        let _ = writeln!(
            out,
            "\nuse crate::learned_nav::{{NAV_PARAM_COUNT, NavNet}};\n"
        );
        let _ = writeln!(
            out,
            "#[allow(clippy::excessive_precision)]\nstatic WEIGHTS: [f32; NAV_PARAM_COUNT] = ["
        );
        for chunk in flat.chunks(8) {
            out.push_str("    ");
            for (i, &v) in chunk.iter().enumerate() {
                if i > 0 {
                    out.push(' ');
                }
                let _ = write!(out, "{v:.6},");
            }
            out.push('\n');
        }
        let _ = writeln!(out, "];\n");
        let _ = writeln!(
            out,
            "pub fn pretrained_nav_net() -> NavNet {{\n    NavNet::from_flat_params(&WEIGHTS).expect(\"embedded NavNet weight length\")\n}}"
        );
        out
    }
}

#[derive(Clone, Debug)]
pub struct TrainConfig {
    pub seed: u64,
    pub synthetic_samples_per_layout: usize,
    pub stage1_epochs: usize,
    pub dagger_rounds: usize,
    pub dagger_epochs: usize,
    pub batch_size: usize,
    pub learning_rate: f32,
    pub weight_decay: f32,
}

impl Default for TrainConfig {
    fn default() -> Self {
        Self {
            seed: 2026_1220,
            synthetic_samples_per_layout: 900,
            stage1_epochs: 55,
            dagger_rounds: 2,
            dagger_epochs: 35,
            batch_size: 64,
            learning_rate: 3.5e-3,
            weight_decay: 1.0e-4,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LayoutEval {
    pub layout: RoomLayout,
    pub held_out: bool,
    pub free_coverage_ratio: f64,
    pub wall_recall_ratio: f64,
    pub actual_travel_m: f64,
    pub actual_turn_deg: f64,
    pub sim_time_s: f64,
    pub completed_goals: usize,
    pub wall_contacts: u64,
    pub false_free_obstacles: usize,
}

#[derive(Clone, Debug)]
pub struct TrainReport {
    pub net: NavNet,
    pub dataset_size: usize,
    pub final_mse: f32,
    pub evaluations: Vec<LayoutEval>,
}

#[derive(Clone)]
struct SamplePair {
    features: [f32; NAV_INPUT_DIM],
    target: [f32; NAV_OUT],
    weight: f32,
}

/// Deterministic XorShift64* PRNG so training runs are reproducible without external crates.
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_f491_4f6c_dd1d)
    }

    fn uniform(&mut self) -> f32 {
        ((self.next_u64() >> 40) as f32) / ((1u64 << 24) as f32)
    }

    fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.uniform()
    }

    fn normal(&mut self) -> f32 {
        let u1 = self.uniform().clamp(1e-6, 1.0 - 1e-6);
        let u2 = self.uniform();
        (-2.0 * u1.ln()).sqrt() * (std::f32::consts::TAU * u2).cos()
    }

    fn shuffle<T>(&mut self, slice: &mut [T]) {
        for i in (1..slice.len()).rev() {
            let j = (self.next_u64() as usize) % (i + 1);
            slice.swap(i, j);
        }
    }
}

/// Train a fresh `NavNet` across `RoomLayout::BENCHMARK_LAYOUTS` (holding out
/// `RoomLayout::Crossroads` strictly for unseen generalization evaluation).
pub fn train_nav_net(config: &TrainConfig) -> TrainReport {
    let mut rng = Rng::new(config.seed);
    let mut dataset = Vec::new();

    // 1. Collect clean closed-loop expert rollouts across all 4 training layouts.
    for &layout in &RoomLayout::BENCHMARK_LAYOUTS {
        for policy in [ExplorePolicy::Geometry, ExplorePolicy::Nearest] {
            collect_expert_rollout(&mut dataset, layout, policy, &mut rng);
        }
        collect_perturbed_recovery_samples(
            &mut dataset,
            layout,
            config.synthetic_samples_per_layout,
            &mut rng,
        );
    }

    let mut net = NavNet::new_seeded(config.seed ^ 0x9e37_79b9_7f4a_7c15);
    let mut mse = train_adam(
        &mut net,
        &dataset,
        config.stage1_epochs,
        config.batch_size,
        config.learning_rate,
        config.weight_decay,
        &mut rng,
    );

    // 2. DAgger rounds: drive closed-loop with the current `NavNet` and add corrective expert labels.
    for round in 0..config.dagger_rounds {
        let mut corrective = Vec::new();
        for &layout in &RoomLayout::BENCHMARK_LAYOUTS {
            collect_dagger_rollout(&net, &mut corrective, layout, ExplorePolicy::Geometry);
        }
        dataset.extend(corrective);
        let lr = config.learning_rate * (0.55_f32).powi((round + 1) as i32);
        mse = train_adam(
            &mut net,
            &dataset,
            config.dagger_epochs,
            config.batch_size,
            lr,
            config.weight_decay,
            &mut rng,
        );
    }

    // 3. Evaluate across all 5 layouts (including strictly unseen `Crossroads`).
    let evaluations = RoomLayout::ALL
        .iter()
        .map(|&layout| evaluate_controller(layout, NavControllerKind::Learned, Some(&net)))
        .collect();

    TrainReport {
        net,
        dataset_size: dataset.len(),
        final_mse: mse,
        evaluations,
    }
}

/// Evaluate either `Scripted` or `Learned` closed-loop autonomous exploration on `layout`.
pub fn evaluate_controller(
    layout: RoomLayout,
    controller: NavControllerKind,
    custom_net: Option<&NavNet>,
) -> LayoutEval {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        controller,
        policy: ExplorePolicy::Geometry,
        ..RuntimeConfig::for_layout(layout)
    });
    if let Some(net) = custom_net {
        rt.set_nav_net(net.clone());
    }
    rt.execute(RuntimeCommand::SetAutoExplore(true));
    for _ in 0..1200 {
        rt.step_ticks(1);
        if !rt.snapshot().auto_explore && !rt.snapshot().has_active_goal {
            break;
        }
    }
    let snap = rt.snapshot();
    let score = rt.score();
    LayoutEval {
        layout,
        held_out: layout == RoomLayout::Crossroads,
        free_coverage_ratio: score.free_coverage_ratio,
        wall_recall_ratio: score.wall_recall_ratio,
        actual_travel_m: snap.actual_travel_m,
        actual_turn_deg: snap.actual_turn_deg,
        sim_time_s: snap.sim_time_s,
        completed_goals: snap.completed_goals,
        wall_contacts: snap.wall_contacts,
        false_free_obstacles: score.false_free_obstacles,
    }
}

fn collect_expert_rollout(
    out: &mut Vec<SamplePair>,
    layout: RoomLayout,
    policy: ExplorePolicy,
    rng: &mut Rng,
) {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        policy,
        ..RuntimeConfig::for_layout(layout)
    });
    rt.execute(RuntimeCommand::SetAutoExplore(true));
    for tick in 0..1000 {
        if let Some(ctx) = rt.active_transit_context()
            && let Some((l, r)) = drive_toward_view(
                rt.pose(),
                &ctx.polar,
                ctx.next_wp,
                ctx.goal_xy,
                ctx.goal_heading_deg,
            )
            && tick % 2 == 0
        {
            let target = NavNet::wheels_to_raw(l, r);
            let clean_feat = ctx.polar.to_features();
            out.push(SamplePair {
                features: clean_feat,
                target,
                weight: 1.0,
            });
            // Domain-randomized noisy copy (range jitter + occasional dropped sector).
            let noisy_feat = augment_features(&clean_feat, rng);
            out.push(SamplePair {
                features: noisy_feat,
                target,
                weight: 0.75,
            });
        }
        rt.step_ticks(1);
        if !rt.snapshot().auto_explore && !rt.snapshot().has_active_goal {
            break;
        }
    }
}

fn collect_dagger_rollout(
    net: &NavNet,
    out: &mut Vec<SamplePair>,
    layout: RoomLayout,
    policy: ExplorePolicy,
) {
    let mut rt = ExperimentRuntime::new(RuntimeConfig {
        controller: NavControllerKind::Learned,
        policy,
        ..RuntimeConfig::for_layout(layout)
    });
    rt.set_nav_net(net.clone());
    rt.execute(RuntimeCommand::SetAutoExplore(true));
    for tick in 0..1000 {
        if let Some(ctx) = rt.active_transit_context()
            && let Some((l, r)) = drive_toward_view(
                rt.pose(),
                &ctx.polar,
                ctx.next_wp,
                ctx.goal_xy,
                ctx.goal_heading_deg,
            )
            && tick % 2 == 0
        {
            let features = ctx.polar.to_features();
            let target = NavNet::wheels_to_raw(l, r);
            let pred = net.forward(&features);
            let err = (pred[0] - target[0]).hypot(pred[1] - target[1]);
            // Emphasize states where the learned policy currently deviates from safe expert steering.
            let weight = if err > 0.15 { 2.5 } else { 1.0 };
            out.push(SamplePair {
                features,
                target,
                weight,
            });
        }
        rt.step_ticks(1);
        if !rt.snapshot().auto_explore && !rt.snapshot().has_active_goal {
            break;
        }
    }
}

fn collect_perturbed_recovery_samples(
    out: &mut Vec<SamplePair>,
    layout: RoomLayout,
    count: usize,
    rng: &mut Rng,
) {
    let room = DynamicRoom::from_layout(layout);
    let mount = Mount::mouse();
    let min_clear = ROVER_RADIUS_M + 0.03;
    let mut collected = 0;
    let mut attempts = 0;
    while collected < count && attempts < count * 12 {
        attempts += 1;
        let x = rng.range(room.outer_min[0] + min_clear, room.outer_max[0] - min_clear);
        let y = rng.range(room.outer_min[1] + min_clear, room.outer_max[1] - min_clear);
        if room.point_is_solid(x, y)
            || room.point_is_solid(x + min_clear, y)
            || room.point_is_solid(x - min_clear, y)
            || room.point_is_solid(x, y + min_clear)
            || room.point_is_solid(x, y - min_clear)
        {
            continue;
        }
        let heading = f64::from(rng.range(-180.0, 180.0));
        let pose = Pose {
            x_m: f64::from(x),
            y_m: f64::from(y),
            heading_deg: heading,
        };
        let dist = f64::from(rng.range(0.18, 1.50));
        let rel_deg = f64::from(rng.range(-180.0, 180.0));
        let (sin, cos) = (heading + rel_deg).to_radians().sin_cos();
        let wp = (pose.x_m + dist * sin, pose.y_m + dist * cos);
        let samples = room.simulate_scan(pose, &mount);
        let polar = PolarObservation::from_scan(pose, &mount, &samples, Some(wp));
        if let Some((l, r)) = drive_toward_view(pose, &polar, wp, wp, heading) {
            let features = augment_features(&polar.to_features(), rng);
            let target = NavNet::wheels_to_raw(l, r);
            out.push(SamplePair {
                features,
                target,
                weight: 1.0,
            });
            collected += 1;
        }
    }
}

fn augment_features(src: &[f32; NAV_INPUT_DIM], rng: &mut Rng) -> [f32; NAV_INPUT_DIM] {
    let mut out = *src;
    for i in 0..POLAR_SECTORS {
        let masked = out[i * 3 + 1] > 0.5;
        let missing = out[i * 3 + 2] > 0.5;
        if !masked && !missing {
            if rng.uniform() < 0.025 {
                // Simulate occasional missing/unreturned peripheral ray.
                out[i * 3] = 0.0;
                out[i * 3 + 2] = 1.0;
            } else {
                // Simulate ±12 mm range sensor noise on proximity.
                out[i * 3] = (out[i * 3] + rng.normal() * 0.008).clamp(0.0, 1.0);
            }
        }
    }
    out
}

fn train_adam(
    net: &mut NavNet,
    dataset: &[SamplePair],
    epochs: usize,
    batch_size: usize,
    base_lr: f32,
    weight_decay: f32,
    rng: &mut Rng,
) -> f32 {
    if dataset.is_empty() || epochs == 0 {
        return 0.0;
    }
    let mut params = net.to_flat_params();
    let mut m = vec![0.0_f32; NAV_PARAM_COUNT];
    let mut v = vec![0.0_f32; NAV_PARAM_COUNT];
    let mut grads = vec![0.0_f32; NAV_PARAM_COUNT];
    let mut order: Vec<usize> = (0..dataset.len()).collect();
    let mut step = 0_u32;
    let mut last_mse = 0.0_f32;

    let beta1 = 0.9_f32;
    let beta2 = 0.999_f32;
    let eps = 1e-8_f32;

    for epoch in 0..epochs {
        rng.shuffle(&mut order);
        let progress = epoch as f32 / epochs.max(1) as f32;
        let lr = base_lr * (0.1 + 0.9 * 0.5 * (1.0 + (std::f32::consts::PI * progress).cos()));
        let mut epoch_loss = 0.0_f32;
        let mut epoch_w = 0.0_f32;

        for batch in order.chunks(batch_size.max(1)) {
            grads.fill(0.0);
            let mut batch_w = 0.0_f32;

            for &idx in batch {
                let sample = &dataset[idx];
                let cache = net.forward_with_cache(&sample.features);
                let w = sample.weight;
                batch_w += w;

                let mut d_out = [0.0_f32; NAV_OUT];
                for (o, slot) in d_out.iter_mut().enumerate() {
                    let diff = cache.out[o] - sample.target[o];
                    epoch_loss += w * diff * diff;
                    // d(0.5 * diff^2)/d(z3) = diff * (1 - tanh(z3)^2)
                    *slot = w * diff * (1.0 - cache.out[o] * cache.out[o]);
                }
                epoch_w += w;

                let w3_off = NAV_W1_LEN + NAV_H1 + NAV_W2_LEN + NAV_H2;
                let b3_off = w3_off + NAV_W3_LEN;
                let mut d_h2 = [0.0_f32; NAV_H2];
                for (o, &do_val) in d_out.iter().enumerate() {
                    grads[b3_off + o] += do_val;
                    for (k, dh2) in d_h2.iter_mut().enumerate() {
                        grads[w3_off + o * NAV_H2 + k] += do_val * cache.h2[k];
                        *dh2 += do_val * net.w3[o * NAV_H2 + k];
                    }
                }

                let w2_off = NAV_W1_LEN + NAV_H1;
                let b2_off = w2_off + NAV_W2_LEN;
                let mut d_h1 = [0.0_f32; NAV_H1];
                for (k, &dh2) in d_h2.iter().enumerate() {
                    let dz2 = dh2 * (1.0 - cache.h2[k] * cache.h2[k]);
                    grads[b2_off + k] += dz2;
                    for (j, dh1) in d_h1.iter_mut().enumerate() {
                        grads[w2_off + k * NAV_H1 + j] += dz2 * cache.h1[j];
                        *dh1 += dz2 * net.w2[k * NAV_H1 + j];
                    }
                }

                let b1_off = NAV_W1_LEN;
                for (j, &dh1) in d_h1.iter().enumerate() {
                    let dz1 = dh1 * (1.0 - cache.h1[j] * cache.h1[j]);
                    grads[b1_off + j] += dz1;
                    let row_off = j * NAV_INPUT_DIM;
                    for (i, &xi) in sample.features.iter().enumerate() {
                        grads[row_off + i] += dz1 * xi;
                    }
                }
            }

            step += 1;
            let inv_w = 1.0 / batch_w.max(1e-6);
            let b1_corr = 1.0 - beta1.powi(step as i32);
            let b2_corr = 1.0 - beta2.powi(step as i32);

            for i in 0..NAV_PARAM_COUNT {
                let g = (grads[i] * inv_w).clamp(-5.0, 5.0) + weight_decay * params[i];
                m[i] = beta1 * m[i] + (1.0 - beta1) * g;
                v[i] = beta2 * v[i] + (1.0 - beta2) * g * g;
                let m_hat = m[i] / b1_corr;
                let v_hat = v[i] / b2_corr;
                params[i] -= lr * m_hat / (v_hat.sqrt() + eps);
            }
            *net = NavNet::from_flat_params(&params).expect("valid param count");
        }
        last_mse = epoch_loss / (epoch_w.max(1e-6) * NAV_OUT as f32);
    }
    last_mse
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ld19::Sample;

    #[test]
    fn nav_net_round_trips_flat_weights_and_respects_reflex_on_empty_scan() {
        let net = NavNet::new_seeded(42);
        let flat = net.to_flat_params();
        assert_eq!(flat.len(), NAV_PARAM_COUNT);
        let restored = NavNet::from_flat_params(&flat).unwrap();
        let x = [0.25_f32; NAV_INPUT_DIM];
        assert_eq!(net.forward(&x), restored.forward(&x));

        // Reflex must still veto forward driving for the neural controller when scan is empty/zero.
        let mount = Mount::mouse();
        let zero_scan: Vec<Sample> = (0..360)
            .map(|deg| Sample {
                angle_deg: f64::from(deg),
                range_mm: 0,
                confidence: 0,
            })
            .collect();
        let obs =
            PolarObservation::from_scan(Pose::default(), &mount, &zero_scan, Some((0.0, 1.0)));
        let (l, r) = net
            .drive_toward_view(Pose::default(), &obs, (0.0, 1.0), 0.0)
            .unwrap();
        assert!(
            0.5 * (l + r) <= 1e-6,
            "Reflex must veto forward translation from NavNet on zero-range scan, got ({l}, {r})"
        );
    }

    #[test]
    fn pretrained_nav_net_navigates_all_layouts_including_unseen_crossroads_collision_free() {
        for layout in RoomLayout::ALL {
            let ev = evaluate_controller(layout, NavControllerKind::Learned, None);
            assert_eq!(
                ev.wall_contacts,
                0,
                "pretrained NavNet hit wall on {}",
                layout.slug()
            );
            assert_eq!(
                ev.false_free_obstacles,
                0,
                "pretrained NavNet produced false-free error on {}",
                layout.slug()
            );
            let min_cov = if ev.held_out { 0.95 } else { 0.90 };
            assert!(
                ev.free_coverage_ratio >= min_cov,
                "pretrained NavNet reached only {:.1}% floor on {} (expected >= {:.0}%)",
                ev.free_coverage_ratio * 100.0,
                layout.slug(),
                min_cov * 100.0
            );
        }
    }
}
