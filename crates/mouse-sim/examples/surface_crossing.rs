//! Synthetic two-surface fixture. Run with --csv for 20 Hz observations.
//! The contact times and fractions are prescribed, independent of pose.
use mouse_sim::drivetrain::{Contact, DriveModel, DriveState, Response};

const DT_MS: u64 = 50;
const DT: f64 = DT_MS as f64 / 1000.;
const BRAKE_MS: u64 = 3000;
const END_MS: u64 = 3500;
const A: f64 = 1.;
const B: f64 = 0.75;

// Both uniform controls, simultaneous contact, and both orders in
// each direction. Times refer to the start of a command interval.
const CASES: [(&str, f64, f64, [u64; 2]); 8] = [
    ("uniform_a", A, A, [1000, 1000]),
    ("uniform_b", B, B, [1000, 1000]),
    ("a_to_b_head_on", A, B, [1000, 1000]),
    ("a_to_b_left_first", A, B, [1000, 1500]),
    ("a_to_b_right_first", A, B, [1500, 1000]),
    ("b_to_a_head_on", B, A, [1000, 1000]),
    ("b_to_a_left_first", B, A, [1000, 1500]),
    ("b_to_a_right_first", B, A, [1500, 1000]),
];

fn main() {
    let csv = std::env::args().any(|arg| arg == "--csv");
    let model = DriveModel {
        rolling: Response {
            gain: 1.,
            tau_s: 0.15,
        },
        brake_tau_s: 0.03,
        ..DriveModel::IDEAL
    };
    if csv {
        println!(
            "case,entry_mps,end_ms,command_mps,left_transfer,right_transfer,left_encoder_m,right_encoder_m,travel_mps,yaw_dps,forward_m,right_m,yaw_deg"
        );
    } else {
        println!("case                  m/s    yaw (deg)    right (cm)    coast (cm)");
    }
    for entry in [0.10, 0.18] {
        for (case, from, to, arrival_ms) in CASES {
            let mut state = DriveState::default();
            let mut coast = 0.;
            for start in (0..END_MS).step_by(DT_MS as usize) {
                let transfer = arrival_ms.map(|t| if start < t { from } else { to });
                let contact = Contact::new(transfer, 0.).unwrap();
                let command = if start < BRAKE_MS { entry } else { 0. };
                let before = state.pose;
                state.advance_on(model, [command; 2], DT, contact);
                let p = state.pose;
                let distance = (p.forward_m - before.forward_m).hypot(p.right_m - before.right_m);
                if start >= BRAKE_MS {
                    coast += distance;
                }
                if csv {
                    let [l, r] = transfer;
                    let [el, er] = state.distance_m;
                    let yaw_rate = (p.yaw_rad - before.yaw_rad).to_degrees() / DT;
                    println!(
                        "{case},{entry:.2},{},{command:.2},{l:.2},{r:.2},{el:.6},{er:.6},{:.6},{yaw_rate:.5},{:.6},{:.6},{:.5}",
                        start + DT_MS,
                        distance / DT,
                        p.forward_m,
                        p.right_m,
                        p.yaw_rad.to_degrees()
                    );
                }
            }
            if !csv {
                println!(
                    "{case:<20} {entry:.2} {:+12.2} {:+13.2} {:13.2}",
                    state.pose.yaw_rad.to_degrees(),
                    state.pose.right_m * 100.,
                    coast * 100.
                );
            }
        }
    }
}
