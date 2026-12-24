//! Parked floor responses for the synthetic depth sensor. Each preset
//! describes a single scene, including any residual mounting error.
use serde::Serialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum FloorReturns {
    #[default]
    Default,
    Carpet,
    Hardwood,
}

impl FloorReturns {
    pub const ALL: [Self; 3] = [Self::Default, Self::Carpet, Self::Hardwood];

    pub fn name(self) -> &'static str {
        match self {
            Self::Default => "default",
            Self::Carpet => "carpet",
            Self::Hardwood => "hardwood",
        }
    }

    // First 42 frames of each film-off, clear-floor recording. Rounded
    // relative to the ray caster's integer mm. See docs/live-terrain.md.
    pub fn response(self) -> Option<Response> {
        Some(match self {
            Self::Default => return None,
            Self::Carpet => Response {
                bias_mm: [
                    [-9, -13, -7, -9, -17, -32, -22, -45],
                    [-1, 8, 13, 15, 8, -3, -15, -29],
                    [-1, 3, 7, 11, 5, -3, -7, 4],
                ],
                sigma_mm: [[13.9, 10.0], [5.3, 4.1], [3.0, 3.6]],
            },
            Self::Hardwood => Response {
                bias_mm: [
                    [-32, -49, -46, -48, -43, -47, -39, -56],
                    [-6, 0, 5, 4, 1, -7, -14, -28],
                    [-4, -1, 1, 3, -2, -7, -11, -4],
                ],
                sigma_mm: [[13.8, 11.7], [4.0, 4.3], [2.2, 2.7]],
            },
        })
    }
}

impl std::str::FromStr for FloorReturns {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, String> {
        Self::ALL
            .into_iter()
            .find(|f| f.name() == s)
            .ok_or_else(|| format!("unknown floor returns {s}"))
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct Response {
    /// Rows 5..=7 (zero-based), from the farthest to the nearest.
    pub bias_mm: [[i16; 8]; 3],
    /// Pooled within-zone sample deviations, central four then outer four.
    pub sigma_mm: [[f64; 2]; 3],
}

pub fn group(col: usize) -> usize {
    usize::from(!(2..=5).contains(&col))
}

impl Response {
    pub fn offset_mm(&self, i: usize, col: usize, normal: f64) -> f64 {
        f64::from(self.bias_mm[i][col]) + normal * self.sigma_mm[i][group(col)]
    }
}
