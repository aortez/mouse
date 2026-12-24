use super::*;

fn report(ms: u64) -> Sample {
    let ticks = (0.12 * ms as f64 / 1000. / METERS_PER_TICK).round() as i64;
    Sample {
        sample_ms: ms + 9000,
        at_ms: ms,
        command_ms: ms,
        command_mps: [0.12; 2],
        ticks: Some([ticks; 2]),
        gyro_dps: Some(0.),
        pwm: Some([75; 2]),
        fix: Some(Fix {
            at_ms: ms,
            xy_m: [0.00012 * ms as f64, 0.],
        }),
    }
}

fn feed(m: &mut Monitor, mutate: impl Fn(&mut Sample)) -> Observation {
    let mut row = None;
    for t in (0..=500).step_by(50) {
        let mut sample = report(t);
        mutate(&mut sample);
        row = Some(m.observe(sample));
    }
    row.unwrap()
}

#[test]
fn a_driven_side_needs_ticks_even_when_bridge_effort_is_zero() {
    for side in [0, 1] {
        let mut monitor = Monitor::new(0.29).unwrap();
        for ms in (0..=500).step_by(50) {
            let mut s = report(ms);
            s.command_mps[side] = 0.025;
            s.pwm.as_mut().unwrap()[side] = 0;
            s.ticks.as_mut().unwrap()[side] = 123;
            let row = monitor.observe(s);
            if ms < 500 {
                assert_eq!(row.state, State::Waiting);
            } else {
                assert_eq!(row.state, State::NoEncoderProgress);
                assert_eq!(row.side, Some([Side::Left, Side::Right][side]));
                let e = row.evidence.unwrap();
                assert_eq!(e.start_ms, 0);
                assert_eq!(e.mean_abs_pwm.unwrap()[side], 0.);
                assert_eq!(e.encoder_cm[side], 0.);
            }
        }
    }
}

#[test]
fn intentional_stops_slow_inside_wheels_and_reversals_do_not_count_as_stalls() {
    for speed in [0., 0.01, 0.12] {
        let mut monitor = Monitor::new(0.29).unwrap();
        let row = feed(&mut monitor, |s| {
            s.command_mps[0] = if s.at_ms < 250 { speed } else { -speed };
            s.ticks.as_mut().unwrap()[0] = 0;
        });
        assert!(!row.state.is_finding());
    }
}

#[test]
fn stale_or_invalid_evidence_cannot_support_a_new_finding() {
    for corrupt in 0..7 {
        let mut m = Monitor::new(0.29).unwrap();
        assert_eq!(feed(&mut m, |_| {}).state, State::Consistent);
        let mut s = report(550);
        match corrupt {
            0 => s.sample_ms += 120,
            1 => s.sample_ms -= 50,
            2 => s.at_ms += 250,
            3 => s.command_ms = 0,
            4 => s.ticks = None,
            5 => s.command_mps[0] = f64::NAN,
            _ => s.ticks = Some([i64::MAX, i64::MIN]),
        }
        assert_eq!(m.observe(s).state, State::Unknown);
        assert!(!m.observe(report(600)).state.is_finding());
    }
    for missing in 0..4 {
        let mut m = Monitor::new(0.29).unwrap();
        let row = feed(&mut m, |s| match missing {
            0 => s.gyro_dps = None,
            1 => s.fix = None,
            2 => {
                s.fix = Some(Fix {
                    at_ms: 0,
                    xy_m: [0., 0.],
                })
            }
            _ => {
                s.fix = Some(Fix {
                    at_ms: s.at_ms + 1,
                    xy_m: [0., 0.],
                })
            }
        });
        assert_eq!(row.state, State::Unknown);
    }
}

#[test]
fn short_yaw_tail_is_rejected_and_zero_resets_history() {
    let mut m = Monitor::new(0.29).unwrap();
    assert!(!feed(&mut m, |s| s.gyro_dps = Some(19.)).state.is_finding());
    for ms in [550, 600, 650] {
        assert!(!m.observe(report(ms)).state.is_finding());
    }
    let mut stop = report(700);
    stop.command_mps = [0.; 2];
    assert_eq!(m.observe(stop).state, State::Idle);
    assert_eq!(m.observe(report(750)).state, State::Waiting);
}

#[test]
fn turn_response_needs_forward_rolling_ticks_and_a_fresh_gyro() {
    for side in [0, 1] {
        for missing in [false, true] {
            let mut m = Monitor::new(0.29).unwrap();
            let row = feed(&mut m, |s| {
                s.command_mps[side] = 0.215;
                s.command_mps[1 - side] = 0.025;
                s.ticks = Some(
                    s.command_mps
                        .map(|v| (v * s.at_ms as f64 / 1000. / METERS_PER_TICK).round() as i64),
                );
                if missing && s.at_ms == 200 {
                    s.gyro_dps = None;
                }
            });
            assert_eq!(
                row.state,
                if missing {
                    State::Unknown
                } else {
                    State::WeakTurn
                }
            );
            assert_eq!(
                row.evidence.unwrap().turn_fraction,
                if missing { None } else { Some(0.) }
            );
        }
    }
}
