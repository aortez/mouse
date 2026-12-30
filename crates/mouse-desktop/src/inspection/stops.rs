//! A simulation veto carries the actual limiting return. Live stop reports
//! and sensor streams are asynchronous, so never treat a match as the cause.
use super::{BLIND, MARGIN, Point};
use crate::live::LiveRoverState;
use eframe::egui::{Color32, FontId, Painter, Pos2, Rect, Stroke, pos2, vec2};
use mouse_brain::Scan;
use mouse_sim::{
    occupancy::{Pose, RayKind},
    polar::PolarBin,
    reflex::ReflexVeto,
    rig::SensorRig,
    runtime::ReflexStop,
};
use moused::motion;

#[derive(Clone, Debug)]
pub(crate) struct Explanation {
    pub title: String,
    pub detail: String,
    pub point: Option<Point>,
    pub veto: bool,
}

fn hit(scanner: Pose, bearing: f64, range: f64, height: f64) -> Point {
    let (s, c) = (scanner.heading_deg + bearing).to_radians().sin_cos();
    [scanner.x_m + range * s, scanner.y_m + range * c, height]
}

impl Explanation {
    pub fn as_history(&self) -> Self {
        Self {
            title: self.title.replacen("STOP", "Last stop", 1),
            detail: format!("At stop · {}", self.detail),
            point: None,
            veto: false,
        }
    }

    pub fn simulated(stop: ReflexStop, height: f64) -> Self {
        use ReflexVeto::*;
        let cause = match stop.reason {
            ForwardObstacle => "front LiDAR",
            ReverseObstacle => "rear LiDAR",
            MissingOrStaleScan => "missing or stale scan",
            InsufficientForwardCoverage => "front blind sector",
            InsufficientReverseCoverage => "rear blind sector",
        };
        Self::laser(cause, stop.scanner, stop.bin, stop.scan_age_s, height, true)
    }

    pub fn laser(
        cause: &str,
        scanner: Pose,
        bin: Option<PolarBin>,
        age_s: f64,
        height: f64,
        veto: bool,
    ) -> Self {
        let mut point = None;
        let mut detail = if age_s.is_finite() {
            format!("scan age {:.0} ms", age_s * 1000.)
        } else {
            "no scan".into()
        };
        if let Some(bin) = bin {
            if let (Some(range), Some(bearing)) = (bin.range_m, bin.hit_bearing_deg) {
                point = Some(hit(scanner, bearing, range.into(), height));
                detail = format!("{range:.3} m · {bearing:+.1}° · {detail}");
            } else {
                let why = if bin.masked { "masked" } else { "missing" };
                detail = format!("{:+.0}° {why} · {detail}", bin.bearing_deg);
            }
        }
        let action = if veto { "STOP" } else { "SLOW" };
        Self {
            title: format!("{action} · {cause}"),
            detail,
            point,
            veto,
        }
    }

    pub fn live(
        live: &LiveRoverState,
        clearance: Option<f64>,
        motion_cmd: (f64, f64),
    ) -> Option<Self> {
        if !live.is_connected() {
            return None;
        }
        let teleop = &live.teleop_status;
        let fresh_age = live
            .lidar_age_ms()
            .filter(|&ms| ms <= motion::MAX_LIDAR_AGE_MS);
        let fresh_reply = teleop.is_fresh();
        let blocker = if fresh_reply {
            teleop.reflex_blocker.as_deref()
        } else {
            live.motion_diag
                .fresh_reflex()
                .and_then(|s| s.reflex_blocker.as_deref())
        };
        let fallback = live
            .last_lidar_clearance
            .filter(|c| fresh_age.is_some() && c.reflex_veto)
            .map(|c| {
                if c.forward_coverage_ok {
                    "lidar"
                } else {
                    "blind"
                }
            });
        // UDP also sets reflex_veto for a blocked corridor during an
        // unrestricted reverse or pivot. The applied scale disambiguates it.
        let veto = fresh_reply && teleop.reflex_veto && teleop.reflex_scale <= 0.01;
        let reason = blocker.or(fallback).or(veto.then_some("unknown"))?;
        let action = if veto {
            "STOP"
        } else if fresh_reply && teleop.reflex_scale < 0.98 {
            "SLOW"
        } else if blocker.is_none()
            || (fresh_reply && teleop.reflex_veto && matches!(reason, "lidar" | "blind"))
        {
            "FRONT BLOCKED"
        } else {
            "REFLEX"
        };
        let label = match reason {
            "rear_drop" => "rear ToF drop",
            "rear" => "reverse clearance",
            "low_tof" => "low obstacle / ToF",
            "arc" => "turn clearance",
            "blind" => "coverage missing or stale",
            "lidar" => "front LiDAR",
            _ => "blocker unavailable",
        };
        let mut matches = Matches::default();
        if matches!(reason, "low_tof" | "rear_drop" | "rear" | "arc") {
            matches.depth(live, reason, clearance, motion_cmd);
        }
        if matches!(reason, "lidar" | "rear" | "arc")
            && let Some(age) = fresh_age
            && let Some(scan) = live.point().scan()
        {
            matches.lidar(scan, age, live.sensor_rig(), reason, clearance, motion_cmd);
        }
        let (point, detail) = if reason == "blind" {
            (
                None,
                live.lidar_age_ms()
                    .map_or_else(|| "No scan".into(), |ms| format!("LiDAR age ≥ {ms} ms")),
            )
        } else if matches.ambiguous {
            (None, "Multiple possible contacts · no pin".into())
        } else if let Some((point, detail)) = matches.contact {
            (Some(point), detail)
        } else if matches!(reason, "low_tof" | "lidar")
            && let Some(r) = clearance
        {
            (None, format!("{r:.3} m clearance · no pin"))
        } else {
            (None, "No matching fresh return".into())
        };
        Some(Self {
            title: format!("{action} · {label}"),
            detail,
            point,
            veto,
        })
    }

    pub fn paint(&self, p: &Painter, rect: Rect, projected: Option<Pos2>, show_text: bool) {
        let color = if self.veto { BLIND } else { MARGIN };
        let bg = Color32::from_rgba_unmultiplied(7, 15, 23, 235);
        if let Some(pt) = projected.filter(|q| rect.contains(*q)) {
            p.circle_stroke(pt, 9., Stroke::new(4.0_f32, bg));
            p.circle_stroke(pt, 9., Stroke::new(2.0_f32, color));
            p.circle_filled(pt, 2.7, color);
        }
        if !show_text || rect.width() < 145. || rect.height() < 150. {
            return;
        }
        let font = FontId::monospace(11.);
        let width = (rect.width() - 46.).min(320.);
        let title = p.layout(self.title.clone(), font.clone(), color, width);
        let detail = p.layout(self.detail.clone(), font, Color32::WHITE, width);
        let size = vec2(
            title.size().x.max(detail.size().x) + 20.,
            title.size().y + detail.size().y + 15.,
        );
        let anchor = pos2(rect.right() - size.x - 9., rect.top() + 60.);
        let card = Rect::from_min_size(anchor, size);
        p.rect_filled(card, 4., bg);
        p.line_segment(
            [card.left_top(), card.left_bottom()],
            Stroke::new(2.0_f32, color),
        );
        p.galley(
            anchor + vec2(10., 6. + title.size().y + 3.),
            detail,
            Color32::WHITE,
        );
        p.galley(anchor + vec2(10., 6.), title, color);
    }
}

// Observations are separate from the stop report. Only show a possible pin if
// all plausible hits form one small cluster. Never average across obstacles.
#[derive(Default)]
struct Matches {
    contact: Option<(Point, String)>,
    candidates: Vec<[f64; 2]>,
    nearest_m: f64,
    ambiguous: bool,
}

impl Matches {
    fn consider(&mut self, point: Point, range_m: f64, label: impl FnOnce() -> String) {
        if self.ambiguous {
            return;
        }
        if self
            .candidates
            .iter()
            .any(|&[x, y]| (point[0] - x).hypot(point[1] - y) > 0.04)
        {
            self.ambiguous = true;
            self.contact = None;
            return;
        }
        self.candidates.push([point[0], point[1]]);
        if self.contact.is_none() || range_m < self.nearest_m {
            self.nearest_m = range_m;
            self.contact = Some((point, label()));
        }
    }

    fn depth(
        &mut self,
        live: &LiveRoverState,
        reason: &str,
        clearance: Option<f64>,
        cmd: (f64, f64),
    ) {
        let Some(fusion) = &live.fusion else { return };
        let moving = live.is_actively_moving();
        let rear = matches!(reason, "rear" | "rear_drop") || (reason == "arc" && cmd.0 < 0.);
        let (age, hits, drops) = if rear && fusion.is_rear_fresh(moving) {
            if reason == "rear_drop" {
                (
                    fusion.rear_age_ms,
                    &[][..],
                    fusion.rear_drop_points_body_m.as_slice(),
                )
            } else {
                (
                    fusion.rear_age_ms,
                    fusion.rear_low_points_body_m.as_slice(),
                    &[][..],
                )
            }
        } else if !rear && fusion.is_fresh(moving) {
            (
                fusion.age_ms,
                fusion.low_points_body_m.as_slice(),
                fusion.drop_points_body_m.as_slice(),
            )
        } else {
            return;
        };
        let Some(age) = age else { return };
        let ms = age.saturating_add(fusion.received_at.elapsed().as_millis() as u64);
        for (&[x, y, z], kind) in hits
            .iter()
            .map(|p| (p, "hit"))
            .chain(drops.iter().map(|p| (p, "brink")))
        {
            let plausible = match reason {
                "rear_drop" => y < -0.05 && x.abs() <= 0.16,
                "rear" => {
                    y < -0.10 && x.abs() <= 0.125 && x.hypot(y) < motion::MIN_REVERSE_CLEARANCE_M
                }
                "arc" => motion::virtual_arc_min_margin_m(
                    &[(x as f32, y as f32)],
                    cmd.0,
                    cmd.1,
                    ms as f64 * 0.001,
                )
                .is_some_and(|m| m < motion::SOFT_WALL_ARC_START_M),
                "low_tof" => {
                    y > 0.11
                        && x.abs() <= 0.125
                        && clearance.is_some_and(|r| {
                            (r - x.hypot(y - motion::SCANNER_FORWARD_OFFSET_M)).abs() <= 0.005
                        })
                }
                _ => false,
            };
            if plausible {
                let (wx, wy) = live.fusion_point_desktop_xy(fusion, x, y);
                self.consider([wx, wy, z.max(0.)], x.hypot(y), || {
                    format!(
                        "Possible ToF {kind} · {:.3} m from center · {ms} ms",
                        x.hypot(y)
                    )
                });
            }
        }
    }

    fn lidar(
        &mut self,
        scan: &Scan,
        ms: u64,
        rig: SensorRig,
        reason: &str,
        clearance: Option<f64>,
        cmd: (f64, f64),
    ) {
        // Mapping can use edited calibration. The rover evaluated the raw
        // scan with the hardware mount, including its physical mask.
        let mount = rig.lidar();
        let height = rig.laser_height_mm() * 0.001;
        let mut candidates = Vec::new();
        let scanner = mount.scanner_pose(scan.pose);
        let setback = (motion::SCANNER_FORWARD_OFFSET_M - mount.forward_offset_m).max(0.);
        for &sample in &scan.samples {
            if sample.confidence < motion::MIN_LIDAR_CONFIDENCE {
                continue;
            }
            let RayKind::Hit {
                bearing_deg: b,
                range_m: r,
            } = mount.classify(sample)
            else {
                continue;
            };
            // Straight Reflex compares ten-degree sectors. Keep the unrounded
            // angle for curved clearance and for positioning the marker.
            let sector = (b / 10.).round() * 10.;
            let (sin, cos) = sector.to_radians().sin_cos();
            let side = (r * sin).abs() < motion::SWEPT_SHOULDER_HALF_WIDTH_M;
            let y = r * cos + mount.forward_offset_m;
            let plausible = match reason {
                "lidar" => {
                    let ahead = sector.abs() <= 35.
                        && clearance.is_some_and(|clr| {
                            clr <= motion::SOFT_WALL_START_M
                                && ((r - setback).max(0.) - clr).abs() <= 0.002
                        });
                    ahead
                        || (sector.abs() <= 95.
                            && side
                            && y > -0.02
                            && y < motion::SWEPT_SHOULDER_FRONT_M)
                }
                "rear" => {
                    (sector.abs() >= 145.
                        && r - mount.forward_offset_m < motion::MIN_REVERSE_CLEARANCE_M)
                        || (sector.abs() >= 85.
                            && side
                            && y < -motion::ROVER_HALF_LENGTH_M + 0.01
                            && y > -motion::SWEPT_SHOULDER_FRONT_M)
                }
                "arc" if r <= 1.25 => {
                    let (sin, cos) = b.to_radians().sin_cos();
                    near_arc(
                        r * sin + mount.right_offset_m,
                        r * cos + mount.forward_offset_m,
                        cmd,
                        ms,
                    )
                }
                _ => false,
            };
            if plausible {
                candidates.push((b, r));
            }
        }
        if reason == "arc" && candidates.len() < motion::MIN_ARC_LIDAR_RETURNS {
            return;
        }
        for (b, r) in candidates {
            let point = hit(scanner, b, r, height);
            let range = (point[0] - scan.pose.x_m).hypot(point[1] - scan.pose.y_m);
            self.consider(point, range, || {
                format!("Possible LiDAR hit · {r:.3} m · ≥{ms} ms")
            });
            if self.ambiguous {
                break;
            }
        }
    }
}

fn near_arc(x: f64, y: f64, (v, w): (f64, f64), ms: u64) -> bool {
    motion::curved_arc_min_margin_m(&[(x as f32, y as f32)], v, w, ms as f64 * 0.001)
        .is_some_and(|m| m < motion::SOFT_WALL_ARC_START_M)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mouse_sim::{ld19::Sample, polar::PolarObservation, reflex};

    fn scan() -> Scan {
        let mount = SensorRig::Centered.lidar();
        let mut samples: Vec<_> = (0..36)
            .map(|i| Sample {
                angle_deg: f64::from(i * 10),
                range_mm: 1200,
                confidence: 200,
            })
            .collect();
        samples.push(Sample {
            angle_deg: 102.04,
            range_mm: 242,
            confidence: 200,
        });
        Scan {
            pose: Pose {
                x_m: 1.,
                y_m: 2.,
                heading_deg: 90.,
            },
            mount,
            samples,
            captured_ms: 40,
            seq: 1,
            integrate_map: true,
        }
    }

    fn stop(scan: &Scan, speed: f64, age: f64) -> ReflexStop {
        let obs = PolarObservation::from_scan(scan.pose, &scan.mount, &scan.samples, None);
        let command = reflex::supervise(speed, speed, Some(&obs), age);
        ReflexStop {
            reason: command.veto.unwrap(),
            bin: command.blocking_bin,
            scanner: scan.mount.scanner_pose(scan.pose),
            scan_age_s: age,
            requested_wheels: (speed, speed),
        }
    }

    #[test]
    fn simulator_marks_the_unrounded_return_in_the_capture_frame() {
        let scan = scan();
        let gate = stop(&scan, 0.2, 0.04);
        assert_eq!(gate.reason, ReflexVeto::ForwardObstacle);
        assert_eq!(gate.bin.unwrap().bearing_deg, 10.);
        let report = Explanation::simulated(gate, 0.15);
        let [x, y, z] = report.point.unwrap();
        let (s, c) = 12.04_f64.to_radians().sin_cos();
        assert!((x - (1.003 + 0.242 * c)).abs() < 1e-6);
        assert!((y - (2. - 0.242 * s)).abs() < 1e-6);
        assert_eq!(z, 0.15);
        assert_eq!(report.detail, "0.242 m · +12.0° · scan age 40 ms");
        assert!(report.as_history().point.is_none());
        assert!(report.as_history().title.starts_with("Last stop"));
    }

    #[test]
    fn stale_and_masked_scans_never_pin_a_hit() {
        let mut scan = scan();
        let stale = Explanation::simulated(stop(&scan, 0.2, 0.4), 0.15);
        assert!(stale.point.is_none() && stale.title.contains("stale"));
        scan.samples[27].range_mm = 150;
        let rear = Explanation::simulated(stop(&scan, -0.2, 0.04), 0.15);
        assert!(rear.point.unwrap()[0] < 1. && rear.title.contains("rear LiDAR"));
        scan.mount = SensorRig::Original.lidar();
        let masked = Explanation::simulated(stop(&scan, -0.2, 0.04), 0.165);
        assert!(masked.point.is_none() && masked.detail.contains("masked"));
    }

    #[test]
    fn hardware_mask_and_forward_offset_take_precedence_over_edited_calibration() {
        let mut scan = scan();
        scan.mount = SensorRig::Original.lidar();
        scan.mount.masked_raw_deg.clear();
        scan.mount.forward_offset_m = 0.;
        scan.samples[27].range_mm = 180;
        scan.samples[9].range_mm = 120;
        let mut hits = Matches::default();
        hits.lidar(
            &scan,
            45,
            SensorRig::Original,
            "lidar",
            Some(0.18),
            (0.1, 0.),
        );
        assert!((hits.contact.unwrap().0[0] - 1.238).abs() < 1e-6);
        let mut rear = Matches::default();
        rear.lidar(&scan, 45, SensorRig::Original, "rear", None, (-0.1, 0.));
        assert!(rear.contact.is_none());
    }

    #[test]
    fn live_turn_requires_two_lidar_hits_and_a_tight_cluster() {
        let mut scan = scan();
        let matches = |scan: &Scan| {
            let mut m = Matches::default();
            m.lidar(scan, 45, SensorRig::Centered, "arc", None, (0.2, 0.4));
            m
        };
        scan.samples[9].range_mm = 170;
        scan.samples.last_mut().unwrap().range_mm = 1200;
        assert!(matches(&scan).contact.is_none());
        scan.samples.push(Sample {
            angle_deg: 91.,
            range_mm: 151,
            confidence: 200,
        });
        assert!(matches(&scan).contact.unwrap().1.contains("0.151 m"));
        let mut m = Matches::default();
        for x in [0., -0.03, 0.03] {
            m.consider([x, 0.2, 0.], 0.2, String::new);
        }
        assert!(m.ambiguous && m.contact.is_none());
    }

    #[test]
    fn live_lidar_uses_the_corrected_clearance_and_rejects_separate_candidates() {
        let mut scan = scan();
        let matched = |scan: &Scan, clr| {
            let mut hits = Matches::default();
            hits.lidar(scan, 45, SensorRig::Centered, "lidar", Some(clr), (0.2, 0.));
            hits
        };
        assert!(matched(&scan, 0.242).contact.is_none());
        let single = matched(&scan, 0.187);
        let (point, detail) = single.contact.unwrap();
        assert!(detail.starts_with("Possible LiDAR") && detail.contains("45 ms"));
        assert!(!single.ambiguous && point[1] < 2.);
        scan.samples.push(Sample {
            angle_deg: 78.,
            range_mm: 242,
            confidence: 0,
        });
        assert!(!matched(&scan, 0.187).ambiguous);
        scan.samples.last_mut().unwrap().confidence = 200;
        assert!(matched(&scan, 0.187).ambiguous);
        // A swept shoulder can be blocked even with a distant straight-ahead return.
        scan.samples[17].range_mm = 120;
        assert!(matched(&scan, 1.145).contact.unwrap().1.contains("0.120 m"));
    }
}
