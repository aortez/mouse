//! Rank hypothetical parked observations. A forecast has no sensor stamp
//! and cannot update a track. Only the simulator supplies candidate poses.
use super::{
    Evidence, Grid, Kind, LocalMap, MapPose, Memory, Mount, Point, Source, State, Track, Window,
    evidence, sensor_origin, zone,
};
use crate::{comparison::bearing_deg, patrol::ROVER_RADIUS_M, tof::returns::FloorReturns};
use serde::Serialize;

/// Uniform cell centers over a ±5 mm, ±5 mm, ±1° placement box.
/// Include combined offsets. Testing only one axis at a time misses cases
/// where a return falls between sensor zones.
const AXIS: [f64; 5] = [-0.8, -0.4, 0., 0.4, 0.8];
const POSE_CHECKS: usize = AXIS.len().pow(3);

#[derive(Debug, Serialize)]
pub struct View {
    pub pose: MapPose,
    pub forward_mm: f64,
    pub right_mm: f64,
    pub turn_deg: f64,
    /// One projected [row,column] for each stored support point, in order.
    pub zones: Vec<Option<[usize; 2]>>,
    pub nominal: bool,
    pub passes: usize,
}

#[derive(Debug, Serialize)]
pub struct Search {
    pub id: usize,
    pub support_mm: Vec<[f64; 3]>,
    pub pose_checks: usize,
    pub candidates: usize,
    pub blocked: usize,
    pub nominal_matches: usize,
    pub current: View,
    /// None when no candidate improves on staying parked.
    pub selected: Option<View>,
}

// Check detectability under the hypothesis of exposed level floor. Upper
// zones have no calibrated floor model and are deliberately left unknown.
struct Floor {
    grids: [Grid; 9],
    map: LocalMap,
}

impl Floor {
    fn new(material: FloorReturns) -> Self {
        let response = material.response().expect("calibrated floor preset");
        let mount = Mount::MOUSE;
        let mut grid = [[4000; 8]; 8];
        for (i, row) in grid[5..].iter_mut().enumerate() {
            for (col, d) in row.iter_mut().enumerate() {
                let depth = -mount.height_mm / mount.ray(col, i + 5)[2];
                *d = (depth.round() + response.offset_mm(i, col, 0.)) as u16;
            }
        }
        let grids = [grid; 9];
        Self {
            grids,
            map: LocalMap::build(mount, &grids, &[]),
        }
    }

    fn covers(&self, track: &Track, pose: MapPose) -> bool {
        let w = Window {
            pose,
            start_ms: 0,
            end_ms: 528,
            source: Source::Simulated,
            mount: Mount::MOUSE,
            depths: &self.grids,
            scans: &[],
        };
        evidence(track, &w, &self.map, [0., 0., 1.]) == Evidence::BeyondSurface
    }
}

/// Project stored map points into the nominal sensor cells at a new pose.
/// Missing entries are outside the usable cone or between rays.
pub fn projected_zones(support_mm: &[[f64; 3]], pose: MapPose) -> Vec<Option<[usize; 2]>> {
    let m = Mount::MOUSE;
    let sensor = MapPose {
        position: sensor_origin(pose, m),
        ..pose
    };
    support_mm
        .iter()
        .map(|&[x, y, z]| {
            let (forward, right) = sensor.local(Point::new(x * 0.001, y * 0.001));
            zone(m, [right * 1000., forward * 1000., z - m.height_mm])
                .map(|(row, col, _)| [row, col])
        })
        .collect()
}

fn describe(track: &Track, origin: MapPose, pose: MapPose, nominal: bool, passes: usize) -> View {
    let (f, r) = origin.local(pose.position);
    View {
        pose,
        forward_mm: f * 1000.,
        right_mm: r * 1000.,
        turn_deg: bearing_deg(pose.heading_deg, origin.heading_deg),
        zones: projected_zones(&track.footprint.support_mm, pose),
        nominal,
        passes,
    }
}

// Conservative broad phase only. Reject even a bounding-box overlap between
// the swept disk and a remembered patch. This is never a route check.
fn overlaps(memory: &Memory, origin: Point, end: Point) -> bool {
    let radius = 1000. * f64::from(ROVER_RADIUS_M) + 5.;
    memory
        .tracks()
        .iter()
        .filter(|t| t.state != State::Retired)
        .any(|t| {
            let (lo, hi) = t.footprint.bounds_mm();
            [(origin.x_m, end.x_m), (origin.y_m, end.y_m)]
                .iter()
                .enumerate()
                .all(|(i, &(a, b))| {
                    1000. * a.min(b) - radius <= hi[i] && 1000. * a.max(b) + radius >= lo[i]
                })
        })
}

/// Estimate which sensor poses could confirm disappearance. The caller
/// supplies a finite set of simulated viewpoints. No access to hidden
/// geometry, future readings, or the true floor material.
pub fn search(
    memory: &Memory,
    id: usize,
    origin: MapPose,
    candidates: &[MapPose],
) -> Result<Search, &'static str> {
    let track = memory
        .tracks()
        .iter()
        .find(|t| t.id == id)
        .ok_or("unknown obstacle")?;
    if track.kind != Kind::Low
        || track.state != State::Recheck
        || !matches!(
            track.evidence,
            Evidence::Inconclusive | Evidence::OutOfView | Evidence::Isolated
        )
        || track.footprint.support_truncated
        || track.footprint.support_mm.is_empty()
        || track.beyond_windows != 0
        || track.recorded_hits != 0
    {
        return Err("need a complete simulated low patch awaiting recheck");
    }
    if std::iter::once(&origin)
        .chain(candidates)
        .any(|p| !p.position.finite() || !p.heading_deg.is_finite())
    {
        return Err("invalid inspection pose");
    }
    let floors = [
        Floor::new(FloorReturns::Carpet),
        Floor::new(FloorReturns::Hardwood),
    ];
    let covers = |p| floors.iter().all(|f| f.covers(track, p));
    let score = |pose: MapPose| {
        let mut passes = 0;
        for f in AXIS {
            for r in AXIS {
                let position = pose.world(0.005 * f, 0.005 * r);
                for h in AXIS {
                    passes += usize::from(covers(MapPose {
                        position,
                        heading_deg: pose.heading_deg + h,
                    }));
                }
            }
        }
        passes
    };
    let nominal = covers(origin);
    let current = describe(track, origin, origin, nominal, score(origin));
    let mut best = if nominal { current.passes } else { 0 };
    let mut cost = 0.;
    let mut selected = None;
    let mut blocked = 0;
    let mut nominal_matches = 0;
    for &pose in candidates {
        if overlaps(memory, origin.position, pose.position) {
            blocked += 1;
            continue;
        }
        if !covers(pose) {
            continue;
        }
        nominal_matches += 1;
        let passes = score(pose);
        // Tie-break by translation plus the arc swept by the sensor in a turn.
        let turn = bearing_deg(pose.heading_deg, origin.heading_deg)
            .to_radians()
            .abs();
        let effort =
            origin.position.distance(pose.position) + turn * crate::terrain::window()[1] * 0.001;
        if passes > best || (passes == best && effort < cost) {
            best = passes;
            cost = effort;
            selected = Some(describe(track, origin, pose, true, passes));
        }
    }
    Ok(Search {
        id,
        support_mm: track.footprint.support_mm.clone(),
        pose_checks: POSE_CHECKS,
        candidates: candidates.len(),
        blocked,
        nominal_matches,
        current,
        selected,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn ambiguous(source: Source) -> Memory {
        let mut memory = Memory::default();
        let mut g = [[4000; 8]; 8];
        g[4][2..=3].fill(320);
        g[5][2..=4].fill(305);
        g[6].fill(295);
        g[7].fill(225);
        for start_ms in [0, 12000] {
            if start_ms > 0 {
                g[4].fill(4000);
                g[5].fill(405);
            }
            memory
                .update_low(
                    Window {
                        pose: MapPose::default(),
                        start_ms,
                        end_ms: start_ms + 528,
                        source,
                        mount: Mount::MOUSE,
                        depths: &[g; 9],
                        scans: &[],
                    },
                    [0., 0., 1.],
                )
                .unwrap();
        }
        assert_eq!(memory.tracks()[0].state, State::Recheck);
        memory
    }

    #[test]
    fn forecasts_never_vote_and_wait_when_the_view_already_covers_the_patch() {
        let mem = ambiguous(Source::Simulated);
        let here = MapPose::default();
        let good = MapPose {
            position: Point::new(0., 0.10),
            heading_deg: 10.,
        };
        let overlapping = MapPose {
            position: Point::new(0., 0.32),
            ..here
        };
        let yaw = MapPose {
            heading_deg: 10.,
            ..here
        };
        let none = search(&mem, 1, here, &[yaw, overlapping]).unwrap();
        assert_eq!(none.blocked, 1);
        assert!(none.selected.is_none());
        for _ in 0..3 {
            let advice = search(&mem, 1, here, &[yaw, good, overlapping]).unwrap();
            assert_eq!(advice.nominal_matches, 1);
            let view = advice.selected.unwrap();
            assert_eq!(view.pose, good);
            assert_eq!(view.zones.len(), 5);
            assert!(
                view.zones
                    .iter()
                    .all(|z| z.is_some_and(|[row, _]| row >= 5))
            );
            assert!(view.passes > 0);
            assert!(search(&mem, 1, good, &[good]).unwrap().selected.is_none());
        }
        let track = &mem.tracks()[0];
        assert_eq!(
            (
                track.beyond_windows,
                track.simulated_hits,
                track.last_seen_ms
            ),
            (0, 1, 528)
        );
        assert_eq!(track.state, State::Recheck);
    }

    #[test]
    fn reject_partial_or_recorded_support_and_expired_or_invalid_targets() {
        let here = MapPose::default();
        let check = |m: &Memory| search(m, 1, here, &[]);
        assert!(check(&ambiguous(Source::Recorded)).is_err());
        let mut mem = ambiguous(Source::Simulated);
        assert!(search(&mem, 2, here, &[]).is_err());
        assert!(
            search(
                &mem,
                1,
                here,
                &[MapPose {
                    heading_deg: f64::NAN,
                    ..here
                }]
            )
            .is_err()
        );
        mem.tracks[0].footprint.support_truncated = true;
        assert!(check(&mem).is_err());
        mem.tracks[0].footprint.support_truncated = false;
        mem.tracks[0].state = State::Retired;
        assert!(check(&mem).is_err());
        mem.tracks[0].state = State::Recheck;
        mem.interrupt();
        assert!(check(&mem).is_err());
    }
}
