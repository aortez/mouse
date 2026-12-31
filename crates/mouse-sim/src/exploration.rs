//! Receding two-view exploration on the D03 belief map. Score alternatives
//! from the same snapshot, then commit only the first leg. No room geometry.
use crate::{
    frontier::{ExplorePolicy, recommend_views},
    navigation::{Navigator, Point, Policy, TripFailure, distance},
    occupancy::{OccupancyGrid, Pose},
    rig::SensorRig,
};
use std::collections::HashSet;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Strategy {
    Nearest,
    Geometry,
    #[default]
    Lookahead,
}

impl Strategy {
    pub const ALL: [Self; 3] = [Self::Nearest, Self::Geometry, Self::Lookahead];
    pub fn label(self) -> &'static str {
        match self {
            Self::Nearest => "Nearest",
            Self::Geometry => "Geometry",
            Self::Lookahead => "Lookahead",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Reason {
    Complete,
    Budget,
    NoRoute,
    StopLimit,
    Requested,
}

impl Reason {
    pub fn label(self) -> &'static str {
        match self {
            Self::Complete => "No new viewpoints",
            Self::Budget => "Time reserved for home",
            Self::NoRoute => "No viable round trip",
            Self::StopLimit => "Stop limit reached",
            Self::Requested => "Return requested",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Rejection {
    Outbound,
    Return,
    Budget,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct OptionView {
    pub id: char,
    pub target: Point,
    pub gain_m2: f64,
    pub travel_s: f64,
    pub home_s: f64,
    pub clearance_m: f64,
    pub score: f64,
    pub rejected: Option<Rejection>,
    pub follow: Option<char>,
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize)]
pub struct Decision {
    pub choices: Vec<OptionView>,
    pub selected: Option<char>,
    pub follow_route: Vec<Point>,
    pub return_route: Vec<Point>,
    /// World centres of the unknown cells this choice predicts will be seen.
    #[serde(skip)]
    pub forecast: Vec<Point>,
    pub cell_m: f64,
    pub reason: Option<Reason>,
}

impl Decision {
    pub fn chosen(&self) -> Option<&OptionView> {
        self.choices.iter().find(|v| Some(v.id) == self.selected)
    }
}

/// Include extra time for alignment, sensing and one short rescan.
pub fn reserve(travel_s: f64) -> f64 {
    1.2 * travel_s + 2.
}

pub struct Search<'a> {
    pub pose: Pose,
    pub home: Point,
    pub remaining_s: f64,
    pub visited: &'a [Point],
    pub strategy: Strategy,
    pub uncertainty_m: f64,
}

/// Use the same candidate pool and return checks for all three strategies.
/// The two baselines keep the existing order. Lookahead charges for turns
/// and tight spots and discounts overlap between the first and second view.
pub fn decide(grid: &OccupancyGrid, hazards: &[Point], search: Search<'_>) -> Decision {
    let Search {
        pose,
        home,
        remaining_s,
        visited,
        strategy,
        uncertainty_m,
    } = search;
    let policy = if strategy == Strategy::Nearest {
        ExplorePolicy::Nearest
    } else {
        ExplorePolicy::Geometry
    };
    let start = [pose.x_m, pose.y_m];
    let views: Vec<_> = recommend_views(grid, pose, &SensorRig::Centered.lidar(), policy)
        .into_iter()
        .filter(|v| {
            let p = [v.pose.x_m, v.pose.y_m];
            // The D03 laser sees all bearings. A pivot may change ray
            // quantization but is not another place to visit.
            distance(start, p) > 0.15 && visited.iter().all(|&q| distance(q, p) > 0.25)
        })
        .collect();
    let mut out = Decision::default();
    let nav = Navigator::new(grid, hazards, Policy::Observed);
    let mut best = f64::NEG_INFINITY;
    for v in &views {
        let target = [v.pose.x_m, v.pose.y_m];
        let mut option = OptionView {
            id: v.id,
            target,
            gain_m2: v.predicted_unknown_m2,
            travel_s: 0.,
            home_s: 0.,
            clearance_m: 0.,
            score: 0.,
            rejected: None,
            follow: None,
        };
        let trip = match nav.round_trip(start, pose.heading_deg, target, home) {
            Ok(t) => t,
            Err(e) => {
                option.rejected = Some(match e {
                    TripFailure::Outbound(_) => Rejection::Outbound,
                    TripFailure::Return(_) => Rejection::Return,
                });
                out.choices.push(option);
                continue;
            }
        };
        option.travel_s = trip.outbound_travel.seconds;
        option.home_s = trip.return_s;
        option.clearance_m = trip.outbound.clearance_m;
        if option.travel_s + reserve(option.home_s) > remaining_s {
            option.rejected = Some(Rejection::Budget);
            out.choices.push(option);
            continue;
        }
        let score = |gain: f64, out_s: f64, home_s: f64, clearance: f64| {
            let tight = (0.28 + uncertainty_m - clearance).max(0.);
            gain / (2. + out_s + 0.45 * home_s + 18. * tight)
        };
        option.score = match strategy {
            Strategy::Nearest => 1. / (0.25 + v.cost),
            Strategy::Geometry => v.geometry_score,
            Strategy::Lookahead => score(
                option.gain_m2,
                option.travel_s,
                option.home_s,
                option.clearance_m,
            ),
        };
        let mut route = vec![];
        if strategy == Strategy::Lookahead {
            let first_score = option.score;
            let seen: HashSet<_> = v.predicted_unknown_cells.iter().copied().collect();
            for w in &views {
                if w.id == v.id {
                    continue;
                }
                let second = [w.pose.x_m, w.pose.y_m];
                let Ok(next) =
                    nav.round_trip(target, trip.outbound_travel.end_heading_deg, second, home)
                else {
                    continue;
                };
                let time = option.travel_s + next.outbound_travel.seconds;
                if time + reserve(next.return_s) > remaining_s {
                    continue;
                }
                let extra = w
                    .predicted_unknown_cells
                    .iter()
                    .filter(|c| !seen.contains(*c))
                    .count();
                // Reward the marginal discovery rate of a feasible second
                // leg. Its value is discounted because the next scan may
                // change both the frontier and the path.
                let gain = extra as f64 * grid.cell_m().powi(2);
                let value = first_score
                    + 0.5
                        * score(
                            gain,
                            next.outbound_travel.seconds,
                            next.return_s,
                            next.outbound.clearance_m,
                        );
                if value > option.score {
                    option.score = value;
                    option.follow = Some(w.id);
                    route = next.outbound.points;
                }
            }
        }
        if option.score > best {
            best = option.score;
            out.selected = Some(v.id);
            out.return_route = trip.back.points;
            out.follow_route = route;
            out.cell_m = grid.cell_m();
            out.forecast = v
                .predicted_unknown_cells
                .iter()
                .map(|&(c, r)| {
                    let (x, y) = grid.cell_center(c, r);
                    [x, y]
                })
                .collect();
        }
        out.choices.push(option);
    }
    if out.selected.is_none() {
        out.reason = Some(if views.is_empty() {
            Reason::Complete
        } else if out
            .choices
            .iter()
            .any(|v| v.rejected == Some(Rejection::Budget))
        {
            Reason::Budget
        } else {
            Reason::NoRoute
        });
    }
    out
}
