use mouse_brain::{
    Config, Error, Payload, Run, Source, Stamp, Timing,
    recording::{Recorder, Registry},
    sensors::MediaRef,
};
use serde::{Deserialize, Serialize};

#[derive(Debug, Serialize, Deserialize, PartialEq)]
struct RangeMm(u16);

impl Payload for RangeMm {
    const SCHEMA: &'static str = "example.range.v1";
    fn validate(&self) -> Result<(), Error> {
        if self.0 == 0 {
            return Err(Error::Invalid("invalid zero distance"));
        }
        Ok(())
    }
}

fn custom() -> Registry {
    let mut registry = Registry::default();
    registry.register::<RangeMm>().unwrap();
    registry
}

fn start() -> Run {
    Run::open(Source::Simulation, Config::default()).unwrap()
}

fn stamp(seq: u64) -> Stamp {
    Stamp::new("left", seq, 20 * seq, "bumper", "tape_v1")
}

#[test]
fn custom_type_round_trips_epochs_timing_clock_only_and_loss() {
    let mut run = start();
    let mut bytes = Vec::new();
    let mut out = Recorder::new(&mut bytes, &run).unwrap();
    let mut s = stamp(1);
    s.timing = Timing::EstimatedReceipt;
    s.uncertainty_ms = Some(3);
    s.available_ms = 25;
    run.publish(s.clone(), RangeMm(350)).unwrap();
    run.reset_map(30).unwrap();
    out.flush_run(&run).unwrap();
    run.publish(stamp(4), RangeMm(355)).unwrap();
    run.advance_to(240).unwrap();
    out.flush_run(&run).unwrap();
    out.flush_run(&run).unwrap();
    let mut points = vec![];
    let replayed = custom()
        .replay(bytes.as_slice(), |r| {
            points.push(r.snapshot());
            Ok(())
        })
        .unwrap();
    assert_eq!(points.len(), 4);
    let first = points[0].latest::<RangeMm>("left").unwrap();
    assert_eq!(first.stamp, &s);
    assert_eq!(first.value, &RangeMm(350));
    assert_eq!(points[0].decision_ms(), 25);
    assert_eq!(points[1].sensors().count(), 0);
    assert_eq!(points[2].map_epoch(), 1);
    assert_eq!(
        points[2].latest::<RangeMm>("left").unwrap().missing_before,
        2
    );
    assert_eq!(points[2].decision_ms(), 80);
    assert_eq!(points[3].decision_ms(), 240);
    assert_eq!(points[3].cursor(), points[2].cursor());
    let end = replayed.snapshot();
    assert_eq!(end.source(), Source::Replay);
    assert_eq!(end.decision_ms(), 240);
    assert_eq!(
        end.fresh::<RangeMm>("left", 150).unwrap_err(),
        Error::Stale {
            age_ms: 160,
            max_age_ms: 150
        }
    );
    assert_ne!(end.cursor().run_id(), run.snapshot().cursor().run_id());
}

#[test]
fn decode_validates_schema_payload_sequence_and_index_before_visiting() {
    let mut run = start();
    run.publish(stamp(1), RangeMm(150)).unwrap();
    let mut bytes = vec![];
    Recorder::new(&mut bytes, &run)
        .unwrap()
        .flush_run(&run)
        .unwrap();
    let raw = String::from_utf8(bytes).unwrap();
    let mut reg = custom();
    assert!(reg.register::<RangeMm>().is_err());
    let err = |body: &str, r: &Registry| {
        r.replay(body.as_bytes(), |_| panic!("bad sample was visited"))
            .err()
            .unwrap()
    };
    assert!(err(&raw, &Registry::default()).contains("unregistered schema"));
    for (a, b, expected) in [
        (
            "mouse.observations.v1",
            "mouse.observations.v99",
            "expected mouse.observations.v1",
        ),
        ("\"index\":1", "\"index\":2", "expected event"),
        ("\"value\":150", "\"value\":0", "invalid zero distance"),
        (
            "\"available_ms\":20",
            "\"available_ms\":19",
            "capture follows",
        ),
    ] {
        assert!(err(&raw.replace(a, b), &reg).contains(expected));
    }
}

#[test]
fn recorder_detects_foreign_and_expired_cursors() {
    let mut run = Run::open(
        Source::Simulation,
        Config {
            history_len: 1,
            ..Config::default()
        },
    )
    .unwrap();
    let mut out = Recorder::new(Vec::new(), &run).unwrap();
    assert!(out.flush_run(&start()).unwrap_err().contains("another run"));
    run.publish(stamp(1), RangeMm(1)).unwrap();
    run.publish(stamp(2), RangeMm(2)).unwrap();
    assert!(out.flush_run(&run).unwrap_err().contains("expired"));
}

#[test]
fn media_is_a_reference_and_replay_never_needs_the_files() {
    let mut run = start();
    let mut bytes = Vec::new();
    let camera = MediaRef::Jpeg {
        file: "images/first.jpg".into(),
    };
    let audio = MediaRef::Wav {
        file: "audio.wav".into(),
        start_frame: 960,
        frames: 480,
        rate_hz: 48000,
        channels: 2,
    };
    run.publish(
        Stamp::new("camera", 1, 10, "gimbal", "lens"),
        camera.clone(),
    )
    .unwrap();
    run.publish(Stamp::new("mic", 1, 20, "mic", "gain1"), audio.clone())
        .unwrap();
    Recorder::new(&mut bytes, &run)
        .unwrap()
        .flush_run(&run)
        .unwrap();
    let snap = Registry::default()
        .replay(bytes.as_slice(), |_| Ok(()))
        .unwrap()
        .snapshot();
    assert_eq!(snap.latest::<MediaRef>("mic").unwrap().value, &audio);
    assert_eq!(snap.latest::<MediaRef>("camera").unwrap().value, &camera);
    for file in [
        "../personal.jpg",
        "/abs.jpg",
        "file:///tmp/test.jpg",
        "a/../b",
        "C:\\images\\a.jpg",
    ] {
        assert!(
            run.publish(stamp(1), MediaRef::Jpeg { file: file.into() })
                .is_err()
        );
    }
    assert!(
        run.publish(
            stamp(1),
            MediaRef::Wav {
                file: "x.wav".into(),
                start_frame: u64::MAX,
                frames: 1,
                rate_hz: 48000,
                channels: 1
            }
        )
        .is_err()
    );
}
