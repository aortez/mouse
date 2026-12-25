use super::*;
use std::fs;
use std::os::unix::fs::{PermissionsExt, symlink};

struct Scratch(PathBuf);
impl Scratch {
    fn new(label: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("mouse-imu-{label}-{}", std::process::id()));
        fs::create_dir(&dir).unwrap();
        Self(dir)
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn recorder() -> FlightRecorder {
    let g = |v: [i32; 3]| json!({"mean_counts":v,"samples":60,"rms_fraction":0.01});
    let refs = |z| json!({"level":g([0,0,z]),"front_up":g([800,0,z-35]),"left_up":g([0,625,z-24])});
    let study: Calibration = serde_json::from_value(json!({
        "schema":"mouse.imu.study.v1","reference":refs(8200),"high":refs(8900),
        "high_offset_counts":[0,0,700]
    }))
    .unwrap();
    FlightRecorder::new(study.fit().unwrap())
}

fn packet(i: u64, z: u64) -> String {
    json!({"T":1001,"seq":i,"ms":50*i,"fw":7,"pl":0,"pr":0,"stall":0,
        "L":0,"R":0,"el":-4,"er":3,"gx":1,"gy":-2,"gz":-1,
        "ax":i%3,"ay":0,"az":z+i%2})
    .to_string()
}

#[test]
fn bounded_queue_marks_loss_and_reconfirms_after_two_fresh_windows() {
    let scratch = Scratch::new("loss");
    let dir = scratch.0.join("clips");
    let (mut input, receiver) = channel();
    let limit = QUEUE as u64;
    for i in 0..limit {
        input.offer(
            i * 50,
            Some(&packet(i, if i < limit - 24 { 8900 } else { 8200 })),
        );
    }
    // Do not allow a blocked writer to slow the producer. Even if the next
    // packet repeats the lost sequence, confirmation has to start over.
    input.offer(limit * 50, Some(&packet(limit, 8200)));
    assert_eq!(input.status()["dropped_total"], 1);
    let mut samples: Vec<_> = receiver.try_iter().collect();
    for i in limit..limit + 48 {
        input.offer(i * 50, Some(&packet(i, 8200)));
    }
    input.offer(
        (limit + 48) * 50,
        Some(&"x".repeat(FlightRecorder::MAX_PACKET_BYTES + 1)),
    );
    assert_eq!(input.status()["missing_raw_total"], 1);
    samples.extend(receiver.try_iter());
    assert!(samples.last().unwrap().raw.is_none());
    record(samples, recorder(), &dir, 123, &input.counters);
    let clip: Value = serde_json::from_slice(&fs::read(dir.join("clip-00.json")).unwrap()).unwrap();
    assert_eq!(clip["dropped_total"], 1);
    assert_eq!(clip["records"][QUEUE]["status"]["reason"], "missing");
    assert_eq!(clip["changes"][0]["confirmed_ms"], (limit + 47) * 50);
    assert_eq!(input.status()["saved_total"], 1);
    drop(receiver);
    input.offer(0, None);
    assert_eq!(input.status()["dropped_total"], 2);
}

#[test]
fn storage_failure_does_not_stop_consumption_or_persist_a_steady_profile() {
    let scratch = Scratch::new("errors");
    let dir = scratch.0.join("offline");
    fs::write(&dir, "occupied").unwrap();
    let samples = (0..1500).map(|i| Sample {
        mono_ms: 50 * i,
        raw: Some(packet(i, 9600)),
        dropped_total: 0,
    });
    let counters = Counters::default();
    record(samples, recorder(), &dir, 123, &counters);
    assert_eq!(counters.processed.load(Relaxed), 1500);
    assert_eq!(counters.saved.load(Relaxed), 0);
    assert_eq!(counters.errors.load(Relaxed), 2); // probe and clip
    assert_eq!(fs::read_to_string(&dir).unwrap(), "occupied");
    let known = scratch.0.join("steady");
    let samples = (0..80).map(|i| Sample {
        mono_ms: 50 * i,
        raw: Some(packet(i, 8900)),
        dropped_total: 0,
    });
    record(samples, recorder(), &known, 456, &counters);
    assert_eq!(fs::read_dir(known).unwrap().count(), 0);
}

#[test]
fn rotation_survives_restart_and_oversize_does_not_replace_good_data() {
    let scratch = Scratch::new("rotation");
    let dir = scratch.0.join("clips");
    let mut r = recorder();
    for i in 0..48 {
        r.observe(i * 50, Some(&packet(i, 9600)));
    }
    let clip = r.finish().unwrap();
    for i in 0..8 {
        storage::save(&dir, i, 0, &clip).unwrap();
    }
    let slot = dir.join("clip-03.json");
    File::open(&slot)
        .unwrap()
        .set_modified(std::time::UNIX_EPOCH)
        .unwrap();
    fs::write(
        dir.join(".pending"),
        br#"{"schema":"mouse.imu.flight.v1","records":["#,
    )
    .unwrap();
    storage::save(&dir, 9, 0, &clip).unwrap();
    assert_eq!(fs::read_dir(&dir).unwrap().count(), 8);
    assert_eq!(dir.metadata().unwrap().permissions().mode() & 0o777, 0o700);
    assert_eq!(slot.metadata().unwrap().permissions().mode() & 0o777, 0o600);
    let previous = fs::read(&slot).unwrap();
    assert_eq!(
        serde_json::from_slice::<Value>(&previous).unwrap()["started_unix_s"],
        9
    );
    let mut oversized = clip;
    let mut record = oversized.records[0].clone();
    record.raw_esp32 = Some("x".repeat(FlightRecorder::MAX_PACKET_BYTES));
    oversized.records.resize(2300, record);
    File::open(&slot)
        .unwrap()
        .set_modified(std::time::UNIX_EPOCH)
        .unwrap();
    assert!(storage::save(&dir, 10, 0, &oversized).is_err());
    assert_eq!(fs::read(slot).unwrap(), previous);
    assert!(!dir.join(".pending").exists());
}

#[test]
fn reserved_names_cannot_redirect_writes_and_foreign_files_survive() {
    let scratch = Scratch::new("links");
    let dir = scratch.0.join("clips");
    let file = scratch.0.join("private");
    fs::write(&file, "unchanged").unwrap();
    let mut r = recorder();
    for i in 0..48 {
        r.observe(i * 50, Some(&packet(i, 9600)));
    }
    let clip = r.finish().unwrap();
    let lock = storage::prepare(&dir).unwrap();
    assert!(storage::save(&dir, 0, 0, &clip).is_err());
    drop(lock);
    symlink(&file, dir.join("clip-00.json")).unwrap();
    fs::write(dir.join("clip-01.json"), "other").unwrap();
    symlink(&file, dir.join(".pending")).unwrap();
    assert!(storage::save(&dir, 0, 0, &clip).is_err());
    fs::remove_file(dir.join(".pending")).unwrap();
    fs::write(dir.join(".pending"), "foreign").unwrap();
    assert!(storage::save(&dir, 0, 0, &clip).is_err());
    assert_eq!(fs::read_to_string(dir.join(".pending")).unwrap(), "foreign");
    fs::remove_file(dir.join(".pending")).unwrap();
    storage::save(&dir, 0, 0, &clip).unwrap();
    assert!(dir.join("clip-00.json").is_symlink());
    assert_eq!(
        fs::read_to_string(dir.join("clip-01.json")).unwrap(),
        "other"
    );
    assert!(dir.join("clip-02.json").is_file());
    assert_eq!(fs::read_to_string(file).unwrap(), "unchanged");
    let link = scratch.0.join("link");
    symlink(&dir, &link).unwrap();
    assert!(storage::prepare(&link).is_err());
    fs::set_permissions(&dir, fs::Permissions::from_mode(0o755)).unwrap();
    assert!(storage::prepare(&dir).is_err());
}

#[test]
fn malformed_or_oversize_study_fails_before_worker_start() {
    let scratch = Scratch::new("invalid");
    let study = scratch.0.join("invalid.json");
    for data in [b"{}".to_vec(), vec![b' '; STUDY_LIMIT as usize + 1]] {
        fs::write(&study, data).unwrap();
        let cfg = ImuFlightConfig {
            study: study.clone(),
            directory: scratch.0.clone(),
        };
        assert!(matches!(cfg.start(0),Err(e) if e.kind()==io::ErrorKind::InvalidInput));
    }
    assert_eq!(fs::read_dir(&scratch.0).unwrap().count(), 1);
}
