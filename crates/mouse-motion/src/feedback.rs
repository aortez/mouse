use super::Feedback;
use serde::Deserialize;

// Decode the module 0 format strictly. Missing axes, pan/tilt, servo errors
// and serial command echoes must never refresh wheel feedback.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct Sample {
    #[serde(rename = "T")]
    kind: u16,
    #[serde(rename = "L")]
    left: f64,
    #[serde(rename = "R")]
    right: f64,
    odl: f64,
    odr: f64,
    v: u16,
    ax: i16,
    ay: i16,
    az: i16,
    gx: i16,
    gy: i16,
    gz: i16,
    mx: i16,
    my: i16,
    mz: i16,
}

impl TryFrom<Sample> for Feedback {
    type Error = &'static str;

    fn try_from(sample: Sample) -> Result<Self, Self::Error> {
        if sample.kind != 1001 {
            return Err("expected T=1001");
        }
        Ok(Feedback {
            speeds_mps: [sample.left, sample.right],
            odometers_cm: [sample.odl, sample.odr],
            centivolts: sample.v,
            axes: [
                sample.ax, sample.ay, sample.az, sample.gx, sample.gy, sample.gz, sample.mx,
                sample.my, sample.mz,
            ],
        })
    }
}
