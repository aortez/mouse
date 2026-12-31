//! Small-motion point-to-line ICP for the simulator's ordered 360° sweeps.
//! Keep a raw reference scan for sub-cell corrections. Quantizing both sweeps
//! to the 50 mm planning grid would hide millimetres of wheel slip.
use super::*;
use crate::occupancy::RayKind;
use rapier2d::na::{Matrix3, Vector2, Vector3};

type Point = Vector2<f64>;

fn hits(pose: Pose, mount: &Mount, samples: &[Sample]) -> impl Iterator<Item = Option<Point>> {
    let laser = mount.scanner_pose(pose);
    samples.iter().map(move |&sample| {
        let RayKind::Hit {
            bearing_deg,
            range_m,
        } = mount.classify(sample)
        else {
            return None;
        };
        let (s, c) = (laser.heading_deg + bearing_deg).to_radians().sin_cos();
        Some(Point::new(laser.x_m + s * range_m, laser.y_m + c * range_m))
    })
}

#[derive(Clone, Debug)]
pub(super) struct Keyframe {
    laser: Pose,
    forward: f64,
    points: Vec<Option<Point>>,
}

impl Keyframe {
    pub fn new(pose: Pose, mount: &Mount, samples: &[Sample]) -> Option<Self> {
        let points: Vec<_> = hits(pose, mount, samples).collect();
        (points.iter().flatten().count() >= 60).then(|| Self {
            laser: mount.scanner_pose(pose),
            forward: mount.forward_deg,
            points,
        })
    }

    pub fn needs_refresh(&self, pose: Pose) -> bool {
        (pose.x_m - self.laser.x_m).hypot(pose.y_m - self.laser.y_m) > 0.25
    }

    // Project into the previous sweep to find the two bracketing rays.
    // Gaps and jumps in range (occluding edges) do not describe surfaces.
    fn surface(&self, p: Point) -> Option<(Point, Point)> {
        let n = self.points.len();
        let raw = (p.x - self.laser.x_m)
            .atan2(p.y - self.laser.y_m)
            .to_degrees()
            - self.laser.heading_deg
            + self.forward;
        let i = (raw.rem_euclid(360.) * n as f64 / 360.) as usize % n;
        let a = self.points[i]?;
        let b = self.points[(i + 1) % n]?;
        let d = b - a;
        let len = d.norm();
        if !(0.002..0.10).contains(&len) || (p - a).norm_squared() > 0.01 {
            return None;
        }
        Some((a, Point::new(d.y, -d.x) / len))
    }

    /// A stopped mission can search around the last trusted keyframe.
    /// Require multiple seeds to agree on a well supported solution. A
    /// second cluster of matches is ambiguous, so keep the rover stopped.
    pub fn reacquire(
        &self,
        prior: Pose,
        mount: &Mount,
        samples: &[Sample],
    ) -> Option<(Pose, usize)> {
        let mut candidate: Option<(Pose, usize)> = None;
        let mut votes = 0;
        for dx in [-0.03, 0., 0.03] {
            for dy in [-0.03, 0., 0.03] {
                for yaw in [-2., 0., 2.] {
                    let seed = Pose {
                        x_m: prior.x_m + dx,
                        y_m: prior.y_m + dy,
                        heading_deg: prior.heading_deg + yaw,
                    };
                    let Some((p, n)) = self.align(seed, mount, samples) else {
                        continue;
                    };
                    if n * 3 < samples.len()
                        || (p.x_m - prior.x_m).hypot(p.y_m - prior.y_m) > 0.05
                        || bearing_deg(p.heading_deg, prior.heading_deg).abs() > 3.
                    {
                        continue;
                    }
                    if let Some((q, _)) = candidate
                        && ((p.x_m - q.x_m).hypot(p.y_m - q.y_m) > 0.003
                            || bearing_deg(p.heading_deg, q.heading_deg).abs() > 0.25)
                    {
                        return None;
                    }
                    votes += 1;
                    if candidate.is_none_or(|(_, hits)| n > hits) {
                        candidate = Some((p, n));
                    }
                }
            }
        }
        candidate.filter(|_| votes >= 2)
    }

    pub fn align(&self, prior: Pose, mount: &Mount, samples: &[Sample]) -> Option<(Pose, usize)> {
        let mut pose = prior;
        let mut count = 0;
        for _ in 0..3 {
            let mut h = Matrix3::zeros();
            let mut b = Vector3::zeros();
            count = 0;
            for p in hits(pose, mount, samples).step_by(2).flatten() {
                let Some((a, normal)) = self.surface(p) else {
                    continue;
                };
                let error = normal.dot(&(p - a));
                if error.abs() > 0.035 {
                    continue;
                }
                let weight = 1. / (1. + (error / 0.005).powi(2));
                // Clockwise heading gives d(x,y)/d(theta) = (y,-x).
                let j = Vector3::new(
                    normal.x,
                    normal.y,
                    normal.x * (p.y - pose.y_m) - normal.y * (p.x - pose.x_m),
                );
                h += (weight * j) * j.transpose();
                b -= (weight * error) * j;
                count += 1;
            }
            // Reject sparse overlap and poorly constrained motion (e.g. a
            // single visible wall), even when residuals happen to be small.
            if count < 40
                || count * 8 < samples.len()
                || h.determinant() < 0.001 * h.trace().powi(3)
            {
                return None;
            }
            let delta = h.cholesky()?.solve(&b);
            pose.x_m += delta.x;
            pose.y_m += delta.y;
            pose.heading_deg = bearing_deg(pose.heading_deg + delta.z.to_degrees(), 0.);
            if (pose.x_m - prior.x_m).hypot(pose.y_m - prior.y_m) > 0.025
                || bearing_deg(pose.heading_deg, prior.heading_deg).abs() > 2.
            {
                return None;
            }
            if delta.norm_squared() < 1e-10 {
                break;
            }
        }
        Some((pose, count))
    }
}
