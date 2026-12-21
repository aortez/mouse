use mouse_motion::{Decision, Feedback, Input, Prompt, Request, Stop, Supervisor, Ticket};

fn frame(ms: u64) -> Feedback {
    let mut axes = [0; 9];
    axes[0] = (ms / 50) as i16;
    Feedback {
        speeds_mps: [0.; 2],
        odometers_cm: [5.; 2],
        centivolts: 1220,
        axes,
    }
}

fn ready() -> (Supervisor, Ticket) {
    let mut gate = Supervisor::new(17, 0);
    for t in (0..=350).step_by(50) {
        assert_eq!(gate.step(t, Input::Feedback(frame(t))), None);
        if t != 350 {
            assert_eq!(gate.step(t, Input::Tick), None);
        }
    }
    let Some(Decision::Prompt {
        prompt: Prompt::Arm { ticket },
    }) = gate.step(350, Input::Tick)
    else {
        panic!("missing arm prompt")
    };
    (gate, ticket)
}

fn armed() -> (Supervisor, Ticket) {
    let (mut gate, arm) = ready();
    assert_eq!(
        gate.step(355, Input::Request(Request::Arm { ticket: arm })),
        None
    );
    let Some(Decision::Prompt {
        prompt: Prompt::Hold { ticket },
    }) = gate.step(355, Input::Tick)
    else {
        panic!("missing hold prompt")
    };
    (gate, ticket)
}

fn stopped(reason: Stop) -> Option<Decision> {
    Some(Decision::Stop { reason })
}

#[test]
fn arming_does_not_drive_and_an_unanswered_offer_expires() {
    let (mut gate, _) = armed();
    assert_eq!(gate.step(400, Input::Feedback(frame(400))), None);
    assert_eq!(gate.step(444, Input::Tick), None);
    assert_eq!(gate.step(445, Input::Tick), stopped(Stop::ExpiredReply));
}

#[test]
fn one_valid_response_yields_exactly_one_forward_write() {
    for delay in 0..=95 {
        let (mut gate, ticket) = armed();
        let now = 355 + delay;
        let request = Input::Request(Request::Hold { ticket });
        if delay >= 90 {
            assert_eq!(gate.step(now, request), stopped(Stop::ExpiredReply));
        } else {
            assert_eq!(
                gate.step(now, request),
                Some(Decision::Forward {
                    issued_ms: now,
                    expires_ms: 480
                })
            );
            assert_eq!(gate.step(now, Input::Tick), None);
            assert_eq!(gate.step(now, request), stopped(Stop::UnexpectedReply));
        }
        assert!(gate.stopped().is_some());
        assert_eq!(gate.step(now + 1, request), None);
        assert_eq!(gate.step(now + 1000, Input::Tick), None);
    }
}

#[test]
fn an_old_turn_time_or_session_cannot_authorize_a_fresh_hold() {
    for field in 0..3 {
        let (mut gate, mut ticket) = armed();
        match field {
            0 => ticket.session += 1,
            1 => ticket.turn -= 1,
            _ => ticket.issued_ms -= 1,
        }
        assert_eq!(
            gate.step(365, Input::Request(Request::Hold { ticket })),
            stopped(Stop::UnexpectedReply)
        );
    }
}

#[test]
fn a_fresh_sample_or_response_cannot_revive_an_expired_session() {
    let (mut gate, ticket) = armed();
    gate.step(360, Input::Request(Request::Hold { ticket }));
    assert_eq!(gate.step(400, Input::Feedback(frame(400))), None);
    assert_eq!(gate.step(409, Input::Tick), None);
    let Some(Decision::Prompt {
        prompt: Prompt::Hold { ticket },
    }) = gate.step(410, Input::Tick)
    else {
        panic!("missing next hold")
    };
    assert_eq!(
        gate.step(480, Input::Request(Request::Hold { ticket })),
        stopped(Stop::LeaseExpired)
    );
    let (mut gate, ticket) = armed();
    gate.step(360, Input::Request(Request::Hold { ticket }));
    assert_eq!(
        gate.step(475, Input::Feedback(frame(475))),
        stopped(Stop::StaleFeedback)
    );
}

#[test]
fn invalid_feedback_or_motion_before_arming_ends_the_session() {
    let f = frame(350);
    for bad in [
        Feedback {
            speeds_mps: [f64::NAN, 0.],
            ..f
        },
        Feedback {
            speeds_mps: [0., 0.2],
            ..f
        },
        Feedback {
            centivolts: 1050,
            ..f
        },
        Feedback {
            axes: [i16::MIN; 9],
            ..f
        },
        Feedback {
            odometers_cm: [0., f64::INFINITY],
            ..f
        },
    ] {
        assert_eq!(
            ready().0.step(351, Input::Feedback(bad)),
            stopped(Stop::InvalidFeedback)
        );
    }
    for bad in [
        Feedback {
            speeds_mps: [0., 0.01],
            ..f
        },
        Feedback {
            odometers_cm: [5., 6.],
            ..f
        },
    ] {
        assert_eq!(
            armed().0.step(356, Input::Feedback(bad)),
            stopped(Stop::NotStationary)
        );
    }
}

#[test]
fn release_and_faults_latch_before_any_subsequent_input() {
    for fault in [
        Stop::Disconnected,
        Stop::LinkDown,
        Stop::Released,
        Stop::InvalidInput,
        Stop::OutputFailed,
    ] {
        let (mut gate, ticket) = armed();
        let request = Input::Request(Request::Hold { ticket });
        let event = if fault == Stop::Released {
            Input::Request(Request::Release)
        } else {
            Input::Fault(fault)
        };
        gate.step(360, request);
        assert_eq!(gate.step(361, event), stopped(fault));
        for input in [request, Input::Feedback(frame(362)), Input::Tick] {
            assert_eq!(gate.step(362, input), None);
        }
        assert_eq!(gate.stopped(), Some(fault));
    }
}

#[test]
fn repeated_imu_samples_and_clock_reversal_fail_closed() {
    let mut gate = Supervisor::new(2, 100);
    assert_eq!(gate.step(99, Input::Tick), stopped(Stop::ClockReversed));
    let mut gate = Supervisor::new(3, 0);
    for ms in (0..300).step_by(50) {
        assert_eq!(gate.step(ms, Input::Feedback(frame(0))), None);
    }
    assert_eq!(
        gate.step(300, Input::Feedback(frame(300))),
        stopped(Stop::FrozenImu)
    );
    let mut gate = Supervisor::new(4, 0);
    assert_eq!(
        gate.step(1500, Input::Tick),
        stopped(Stop::PreflightTimeout)
    );
}

#[test]
fn echoing_the_prompt_or_passing_a_client_speed_is_not_a_reply() {
    let (_, ticket) = armed();
    let prompt = serde_json::to_vec(&Prompt::Hold { ticket }).unwrap();
    assert!(serde_json::from_slice::<Request>(&prompt).is_err());
    let bad = serde_json::json!({"op":"hold","ticket":ticket,"L":1});
    assert!(serde_json::from_value::<Request>(bad).is_err());
}
