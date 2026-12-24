//! Add a motor temperature sensor and a windowed processor in a consumer crate.
//! Run with `cargo run --locked -p mouse-brain --example add_sensor`.

use mouse_brain::{
    Config, Error, Payload, Processor, Run, Snapshot, Source, Stamp,
    recording::{Recorder, Registry},
};
use serde::{Deserialize, Serialize};

#[derive(Debug, Serialize, Deserialize)]
struct Temperature {
    celsius: f64,
}

impl Payload for Temperature {
    const SCHEMA: &'static str = "example.temperature.v1";

    fn validate(&self) -> Result<(), Error> {
        if !self.celsius.is_finite() {
            return Err(Error::Invalid("nonfinite temperature"));
        }
        Ok(())
    }
}

struct MeanTemperature<'a> {
    sensor: &'a str,
}

impl Processor for MeanTemperature<'_> {
    type Output = f64;

    fn process(&self, point: &Snapshot) -> Result<f64, Error> {
        let latest = point.fresh::<Temperature>(self.sensor, 100)?;
        let rows = point.window::<Temperature>(self.sensor, 500)?;
        for (i, row) in rows.iter().enumerate() {
            if !row.stamp.valid
                || row.stamp.calibration != latest.stamp.calibration
                || row.stamp.frame != latest.stamp.frame
                || row.stamp.timing != latest.stamp.timing
                || (i > 0 && row.missing_before != 0)
            {
                return Err(Error::Unavailable);
            }
        }
        Ok(rows.iter().map(|r| r.value.celsius).sum::<f64>() / rows.len() as f64)
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut run = Run::open(Source::Simulation, Config::default())?;
    let mut bytes = Vec::new();
    let mut writer = Recorder::new(&mut bytes, &run)?;
    let mean = MeanTemperature {
        sensor: "left_motor",
    };
    let mut expected = Vec::new();
    for (seq, celsius) in [(0, 25.), (1, 27.), (2, 29.)] {
        let stamp = Stamp::new(mean.sensor, seq, seq * 100, "left_motor_case", "factory_v1");
        run.publish(stamp, Temperature { celsius })?;
        writer.flush_run(&run)?;
        expected.push(run.snapshot().process(&mean)?);
    }

    let mut registry = Registry::default();
    registry.register::<Temperature>()?;
    let mut replayed = Vec::new();
    registry.replay(bytes.as_slice(), |run| {
        let point = run.snapshot();
        replayed.push(point.process(&mean).map_err(|e| e.to_string())?);
        Ok(())
    })?;
    assert_eq!(expected, [25., 26., 27.]);
    assert_eq!(replayed, expected);
    println!("Left motor mean °C · {replayed:?} · simulation and replay agree");
    Ok(())
}
