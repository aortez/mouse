use super::Feedback;
use serde::Deserialize;

// Decode the module 0 format strictly. Missing axes, pan/tilt, servo errors
// and serial command echoes must never refresh wheel feedback. Optional
// Mouse v2 ESP32 telemetry fields (raw encoder ticks, INA219 mA/mW, fw tag)
// are explicitly typed so unknown keys remain rejected.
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
    #[serde(default, rename = "el")]
    _el: Option<i64>,
    #[serde(default, rename = "er")]
    _er: Option<i64>,
    #[serde(default, rename = "pl")]
    _pl: Option<i16>,
    #[serde(default, rename = "pr")]
    _pr: Option<i16>,
    #[serde(default, rename = "il")]
    _il: Option<i16>,
    #[serde(default, rename = "ir")]
    _ir: Option<i16>,
    #[serde(default, rename = "dt")]
    _dt: Option<u32>,
    #[serde(default, rename = "miss")]
    _miss: Option<u32>,
    #[serde(default, rename = "ma")]
    _ma: Option<i32>,
    #[serde(default, rename = "mw")]
    _mw: Option<i32>,
    #[serde(default, rename = "fw")]
    _fw: Option<u16>,
    #[serde(default, rename = "ms")]
    _ms: Option<u32>,
    #[serde(default, rename = "seq")]
    _seq: Option<u32>,
    #[serde(default, rename = "gn")]
    _gn: Option<u32>,
    #[serde(default, rename = "gzs")]
    _gzs: Option<i64>,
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accepts_v2_and_v3_fields_and_still_rejects_unknown_or_gimbal_keys() {
        let v4 = r#"{"T":1001,"L":0.15,"R":-0.15,"ax":1,"ay":2,"az":8700,"gx":0,"gy":0,"gz":-10,"mx":0,"my":0,"mz":0,"odl":1,"odr":-1,"el":84,"er":-84,"pl":48,"pr":-48,"il":3,"ir":-3,"dt":10015,"miss":0,"v":1170,"ma":550,"mw":6435,"fw":4,"ms":12345,"seq":99,"gn":410,"gzs":-4200}"#;
        let parsed: Feedback = serde_json::from_str(v4).expect("v4 module-0 telemetry parses");
        assert_eq!(parsed.speeds_mps, [0.15, -0.15]);
        assert_eq!(parsed.centivolts, 1170);

        let with_gimbal = r#"{"T":1001,"L":0,"R":0,"ax":1,"ay":2,"az":8700,"gx":0,"gy":0,"gz":0,"mx":0,"my":0,"mz":0,"odl":0,"odr":0,"v":1170,"pan":0,"tilt":0}"#;
        assert!(serde_json::from_str::<Feedback>(with_gimbal).is_err());

        let with_unknown = r#"{"T":1001,"L":0,"R":0,"ax":1,"ay":2,"az":8700,"gx":0,"gy":0,"gz":0,"mx":0,"my":0,"mz":0,"odl":0,"odr":0,"v":1170,"bogus":1}"#;
        assert!(serde_json::from_str::<Feedback>(with_unknown).is_err());
    }
}
