//! Inspect a parked run offline. Timestamps are Pi arrival times, not exposure times.
use std::collections::BTreeMap;
use std::fs::File;
use std::io::{BufRead, BufReader};

use moused::{PROTOCOL_VERSION, StreamEvent, parse_esp32_telemetry};
use serde::Serialize;
use serde_json::Value;

// Messages can keep arriving at 20 Hz while all nine sensor values stay frozen.
#[derive(Debug, Default, Serialize)]
pub(super) struct ImuVariation {
    complete_samples: usize,
    changes: usize,
    longest_identical_run: usize,
    #[serde(skip)]
    previous: Option<[i64; 9]>,
    #[serde(skip)]
    run: usize,
}

impl ImuVariation {
    pub(super) fn observe(&mut self, msg: &Value) {
        let fields = ["ax", "ay", "az", "gx", "gy", "gz", "mx", "my", "mz"];
        let mut axes = [0; 9];
        for (slot, key) in axes.iter_mut().zip(fields) {
            let Some(value) = msg[key].as_i64() else {
                self.previous = None;
                return;
            };
            *slot = value;
        }
        self.complete_samples += 1;
        match self.previous.replace(axes) {
            Some(prev) if prev == axes => self.run += 1,
            prev => {
                self.changes += usize::from(prev.is_some());
                self.run = 1;
            }
        }
        self.longest_identical_run = self.longest_identical_run.max(self.run);
    }

    pub(super) fn print(&self, total: usize) {
        println!(
            "IMU   {}/{total} complete, {} changes, longest identical run {} samples",
            self.complete_samples, self.changes, self.longest_identical_run
        );
        if total > 1 && self.longest_identical_run == total {
            println!("Possible frozen IMU. All nine fields stayed identical for the whole window.");
        }
    }
}

#[derive(Debug, Serialize)]
struct Timing {
    samples: usize,
    span_ms: u64,
    hz: f64,
    median_gap_ms: f64,
    max_gap_ms: u64,
}

/// Sort a nonempty sample in place, so callers can also read its extrema.
pub(super) fn median(values: &mut [f64]) -> f64 {
    values.sort_unstable_by(f64::total_cmp);
    let mid = values.len() / 2;
    (values[(values.len() - 1) / 2] + values[mid]) / 2.0
}

fn timing(times: &[u64]) -> Result<Timing, String> {
    if times.len() < 2 || times.first() == times.last() {
        return Err("need at least two distinct arrival times".into());
    }
    let span_ms = times[times.len() - 1] - times[0];
    let mut gaps: Vec<_> = times.windows(2).map(|t| (t[1] - t[0]) as f64).collect();
    Ok(Timing {
        samples: times.len(),
        span_ms,
        hz: gaps.len() as f64 * 1000.0 / span_ms as f64,
        median_gap_ms: median(&mut gaps),
        max_gap_ms: gaps[gaps.len() - 1] as u64,
    })
}

#[derive(Debug, Serialize)]
struct Baseline {
    telemetry: Timing,
    imu: ImuVariation,
    recorded_servo_errors_by_id: BTreeMap<u8, usize>,
    lidar: Option<Timing>,
    lidar_crc_errors: Option<u64>,
    voltage_range: [f64; 2],
    speed_nonzero_samples: usize,
    odometer_span_cm: [f64; 2],
    gz_median_raw: f64,
    gz_mad_raw: f64,
    gz_range_raw: [f64; 2],
}

impl Baseline {
    fn wheels_quiet(&self) -> bool {
        self.speed_nonzero_samples == 0 && self.odometer_span_cm == [0.0; 2]
    }
}

fn analyze(reader: impl BufRead) -> Result<Baseline, String> {
    let mut lines = reader.lines().enumerate().map(|(index, line)| {
        let line = line.map_err(|e| e.to_string())?;
        serde_json::from_str::<StreamEvent>(&line).map_err(|e| format!("line {}: {e}", index + 1))
    });
    match lines.next().transpose()? {
        Some(StreamEvent::Hello {
            version: PROTOCOL_VERSION,
            source,
        }) if source == "live" => {}
        _ => return Err("expected a moused live stream, starting with a supported hello".into()),
    }

    let mut last_ms = 0;
    let mut telemetry = Vec::new();
    let mut recorded_servo_errors_by_id = BTreeMap::new();
    let mut scans = Vec::new();
    let mut lidar_crc_errors = None;
    let mut speed_nonzero_samples = 0;
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    let mut gyro = Vec::new();
    let mut imu = ImuVariation::default();

    for line in lines {
        let event = line?;
        let ms = match &event {
            StreamEvent::Hello { .. } => return Err("multiple sessions in one file".into()),
            // Live acoustic and console events come from independent USB threads and may arrive
            // out of order with respect to serial timestamps; ignore them in motion analysis.
            StreamEvent::Acoustic { .. } | StreamEvent::Console { .. } => continue,
            StreamEvent::Power { mono_ms, .. }
            | StreamEvent::Motion { mono_ms, .. }
            | StreamEvent::Effectiveness { mono_ms, .. } => *mono_ms,
            StreamEvent::ServoError { mono_ms, id, .. } => {
                *recorded_servo_errors_by_id.entry(*id).or_default() += 1;
                *mono_ms
            }
            StreamEvent::Scan {
                mono_ms,
                seq,
                crc_errors,
                ..
            } => {
                if *seq != scans.len() as u64 + 1 || Some(*crc_errors) < lidar_crc_errors {
                    return Err("missing or out-of-order LiDAR scan or counter reset".into());
                }
                scans.push(*mono_ms);
                lidar_crc_errors = Some(*crc_errors);
                *mono_ms
            }
            StreamEvent::Telemetry {
                mono_ms,
                raw_esp32,
                l_mps: left,
                r_mps: right,
                odl_cm: odl,
                odr_cm: odr,
                gz_raw: gz,
                ..
            } => {
                // Earlier v1 senders substituted 0 for missing fields. Go back to the source.
                let raw = raw_esp32
                    .as_deref()
                    .ok_or("missing raw_esp32, record with an updated moused")?;
                let Some(StreamEvent::Telemetry {
                    l_mps,
                    r_mps,
                    odl_cm,
                    odr_cm,
                    v_volts,
                    gz_raw,
                    ..
                }) = parse_esp32_telemetry(raw, *mono_ms)
                else {
                    return Err(format!("invalid ESP32 sample at {mono_ms} ms"));
                };
                if [l_mps, r_mps, odl_cm, odr_cm] != [*left, *right, *odl, *odr] || gz_raw != *gz {
                    return Err(format!(
                        "raw and decoded motion data disagree at {mono_ms} ms"
                    ));
                }
                telemetry.push(*mono_ms);
                if l_mps != 0.0 || r_mps != 0.0 {
                    speed_nonzero_samples += 1;
                }
                for (i, value) in [odl_cm, odr_cm, v_volts].into_iter().enumerate() {
                    low[i] = low[i].min(value);
                    high[i] = high[i].max(value);
                }
                gyro.push(gz_raw as f64);
                imu.observe(&serde_json::from_str(raw).map_err(|e| e.to_string())?);
                *mono_ms
            }
        };
        if ms < last_ms {
            return Err(format!("arrival time went backwards at {ms} ms"));
        }
        last_ms = ms;
    }

    let telemetry = timing(&telemetry).map_err(|e| format!("ESP32 telemetry: {e}"))?;
    let lidar = if scans.is_empty() {
        None
    } else {
        Some(timing(&scans).map_err(|e| format!("LiDAR: {e}"))?)
    };
    let gz_median_raw = median(&mut gyro);
    let gz_range_raw = [gyro[0], gyro[gyro.len() - 1]];
    for g in &mut gyro {
        *g = (*g - gz_median_raw).abs();
    }
    Ok(Baseline {
        telemetry,
        imu,
        recorded_servo_errors_by_id,
        lidar,
        lidar_crc_errors,
        voltage_range: [low[2], high[2]],
        speed_nonzero_samples,
        odometer_span_cm: [high[0] - low[0], high[1] - low[1]],
        gz_median_raw,
        gz_mad_raw: median(&mut gyro),
        gz_range_raw,
    })
}

fn print_timing(name: &str, t: &Timing) {
    println!(
        "{name}   {} samples over {:.3} s, {:.2} Hz, median gap {:.1} ms, max gap {} ms",
        t.samples,
        t.span_ms as f64 / 1000.0,
        t.hz,
        t.median_gap_ms,
        t.max_gap_ms
    );
}

pub fn run(args: &[String]) -> Result<bool, String> {
    let (file, json) = match args {
        [opt, file] if opt == "--recording" => (file, false),
        [opt, file, flag] if opt == "--recording" && flag == "--json" => (file, true),
        _ => {
            return Err("Usage: mouse gym motion-baseline --recording FILE.ndjson [--json]".into());
        }
    };
    let input = File::open(file).map_err(|e| format!("{file}: {e}"))?;
    let b = analyze(BufReader::new(input))?;
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&b).map_err(|e| e.to_string())?
        );
    } else {
        print_timing("ESP32", &b.telemetry);
        for (id, count) in &b.recorded_servo_errors_by_id {
            println!("Servo ID {id}   {count} feedback errors");
        }
        if let (Some(lidar), Some(crc)) = (&b.lidar, b.lidar_crc_errors) {
            print_timing("LiDAR", lidar);
            println!("LiDAR CRC errors through last scan   {crc}");
        } else {
            println!("No LiDAR scans");
        }
        let [left, right] = b.odometer_span_cm;
        let [min_v, max_v] = b.voltage_range;
        let [min_g, max_g] = b.gz_range_raw;
        println!("Battery   {min_v:.2}–{max_v:.2} V");
        println!(
            "Wheels   {} nonzero speed samples, odometer span L {left} / R {right} cm",
            b.speed_nonzero_samples
        );
        println!(
            "Gyro Z   median {}, MAD {}, range {min_g} to {max_g} (raw)",
            b.gz_median_raw, b.gz_mad_raw
        );
        b.imu.print(b.telemetry.samples);
        if b.wheels_quiet() {
            println!("No wheel motion reported in the observed samples.");
        } else {
            println!("Wheel motion or an odometer change invalidates this parked baseline.");
        }
    }
    Ok(b.wheels_quiet())
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    const HELLO: &str = r#"{"type":"hello","version":1,"source":"live"}"#;

    fn feedback(ms: u64, speed: f64, distance: i32, gz: i32) -> String {
        let line = json!({
            "T":1001,"L":0,"R":speed,"odl":distance,"odr":-7,
            "v":1130,"gz":gz,"pan":0,"tilt":0,
        });
        serde_json::to_string(&parse_esp32_telemetry(&line.to_string(), ms).unwrap()).unwrap()
    }

    fn scan(seq: u64, t: u64) -> String {
        serde_json::to_string(&StreamEvent::Scan {
            rig: Default::default(),
            seq,
            mono_ms: t,
            crc_errors: seq + 1,
            raw_hex: String::new(),
            perception: None,
            airborne: false,
        })
        .unwrap()
    }

    #[test]
    fn detects_unchanged_imu_even_as_other_fields_change() {
        let mut imu = ImuVariation::default();
        let mut msg = json!({
            "ax":24,"ay":-84,"az":8696,"gx":-19,"gy":11,"gz":-11,
            "mx":-563,"my":-130,"mz":1234,
        });
        for v in 1210..1215 {
            msg["v"] = json!(v);
            imu.observe(&msg);
        }
        assert_eq!(imu.longest_identical_run, 5);
        assert_eq!(imu.changes, 0);
        msg["mz"] = json!(1235);
        imu.observe(&msg);
        imu.observe(&json!({"gz": -11})); // A partial sample breaks adjacency.
        msg["ax"] = json!(14);
        imu.observe(&msg);
        assert_eq!(imu.changes, 1);
        assert_eq!(imu.complete_samples, 7);
        assert_eq!(imu.run, 1);
    }

    #[test]
    fn estimates_cadence_from_arrivals_and_handles_gyro_outliers() {
        let data = [
            HELLO.to_owned(),
            feedback(25, 0., 100, -3),
            scan(1, 25),
            feedback(75, 0., 100, -2),
            feedback(125, 0., 100, -1),
            scan(2, 125),
            feedback(325, 0., 100, 12000),
        ]
        .join("\n");
        let b = analyze(data.as_bytes()).unwrap();
        assert!(b.wheels_quiet());
        assert_eq!(b.imu.complete_samples, 0);
        assert_eq!(b.telemetry.hz, 10.);
        assert_eq!(b.telemetry.max_gap_ms, 200);
        assert_eq!(b.telemetry.median_gap_ms, 50.);
        assert_eq!(b.lidar.unwrap().hz, 10.);
        assert_eq!(b.lidar_crc_errors, Some(3));
        assert_eq!(b.gz_median_raw, -1.5);
        assert_eq!(b.gz_mad_raw, 1.);
        assert_eq!(b.gz_range_raw, [-3., 12000.]);
        assert_eq!(b.voltage_range, [11.3; 2]);
    }

    #[test]
    fn counts_servo_failures_separately_from_wheel_samples() {
        let mut records = vec![HELLO.to_owned(), feedback(0, 0., 0, 0)];
        for (ms, id) in [(10, 1), (40, 2), (110, 2)] {
            let line = json!({"T":1005, "status":0, "id":id}).to_string();
            let event = parse_esp32_telemetry(&line, ms).unwrap();
            records.push(serde_json::to_string(&event).unwrap());
        }
        records.push(feedback(225, 0., 0, 0));
        let b = analyze(records.join("\n").as_bytes()).unwrap();
        assert_eq!(
            b.recorded_servo_errors_by_id,
            BTreeMap::from([(1, 1), (2, 2)])
        );
        assert_eq!(b.telemetry.samples, 2);
        assert_eq!(b.telemetry.max_gap_ms, 225);
    }

    #[test]
    fn catches_motion_between_identical_endpoints() {
        for (speed, distance) in [(0.01, 100), (0., 99)] {
            let data = [
                HELLO.to_owned(),
                feedback(1, 0., 100, -1),
                feedback(2, speed, distance, 0),
                feedback(3, 0., 100, 1),
            ]
            .join("\n");
            assert!(!analyze(data.as_bytes()).unwrap().wheels_quiet());
        }
    }

    #[test]
    fn rejects_mock_legacy_incomplete_and_out_of_order_sessions() {
        let first = feedback(1, 0., 100, -1);
        let last = feedback(2, 0., 100, -1);
        let run = format!("{HELLO}\n{first}\n{last}");
        let mut legacy: serde_json::Value = serde_json::from_str(&last).unwrap();
        legacy.as_object_mut().unwrap().remove("raw_esp32");
        for bad in [
            HELLO.to_owned(),
            run.replace("live", "replay"),
            run.replace(r#""l_mps":0.0"#, r#""l_mps":0.1"#),
            format!("{run}\n{HELLO}"),
            format!("{run}\n{first}"),
            format!("{run}\n{legacy}"),
            format!("{run}\n{{"),
            format!("{run}\n{}", scan(2, 6)),
            format!("{HELLO}\n{first}\n{first}"),
        ] {
            assert!(analyze(bad.as_bytes()).is_err(), "{bad}");
        }
    }

    #[test]
    fn ignores_interleaved_live_acoustic_events_with_higher_timestamps() {
        let acoustic = serde_json::to_string(&StreamEvent::Acoustic {
            mono_ms: 40,
            sensor: "camera_mic".to_owned(),
            seq: 1,
            captured_ms: 21,
            valid: true,
            features: mouse_brain::sensors::AcousticFeatures {
                sample_rate_hz: 48_000,
                window_samples: 1024,
                hop_samples: 1024,
                analysis_channel: "mix(auto)".to_owned(),
                rms_dbfs: -45.0,
                sub_db: -50.0,
                low_db: -50.0,
                mid_db: -50.0,
                hi_db: -50.0,
                ultra_db: -60.0,
                peak_hz: 1000.0,
                low_mid_peak_hz: 1000.0,
                low_mid_tonality_db: 5.0,
                spectral_flux: 0.5,
                clipped: false,
            },
            delta_rms_db: None,
            delta_low_db: None,
            delta_mid_db: None,
            delta_hi_db: None,
            transient: None,
        })
        .unwrap();
        let data = [
            HELLO.to_owned(),
            feedback(30, 0., 100, -1),
            acoustic,
            feedback(38, 0., 100, 0),
        ]
        .join("\n");
        let b = analyze(data.as_bytes()).expect("interleaved acoustic event must be ignored");
        assert_eq!(b.telemetry.samples, 2);
        assert_eq!(b.telemetry.max_gap_ms, 8);
    }
}
