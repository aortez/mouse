//! Raw payloads shared by adapters and offline experiments.

use crate::{Error, Payload};
use mouse_sim::tof::{Grid, Mount};
use serde::{Deserialize, Serialize};

pub const IMU: &str = "imu";
pub const FRONT_DEPTH: &str = "front_depth";

/// Gyro and accelerometer in native counts. Preserve a device clock without
/// interpreting its epoch as the host clock. Older sessions may lack acceleration.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Imu {
    pub gyro_z_raw: i64,
    pub gyro_xy_raw: Option<[i64; 2]>,
    pub accel_raw: Option<[f64; 3]>,
    pub device_ms: Option<u32>,
}

impl Payload for Imu {
    const SCHEMA: &'static str = "mouse.imu.v1";

    fn validate(&self) -> Result<(), Error> {
        if self
            .accel_raw
            .is_some_and(|a| !a.iter().all(|n| n.is_finite()))
        {
            return Err(Error::Invalid("invalid accelerometer reading"));
        }
        Ok(())
    }
}

/// Eight rows from top to bottom, eight columns from left to right.
/// The mount travels with the frame so recalibration cannot rewrite history.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DepthFrame {
    pub raw_mm: Grid,
    pub mount: Mount,
}

impl Payload for DepthFrame {
    const SCHEMA: &'static str = "mouse.depth8.v1";
    fn validate(&self) -> Result<(), Error> {
        let m = self.mount;
        if ![
            m.forward_mm,
            m.height_mm,
            m.yaw_right_deg,
            m.pitch_down_deg,
            m.roll_right_down_deg,
        ]
        .into_iter()
        .all(f64::is_finite)
        {
            return Err(Error::Invalid("invalid depth mount"));
        }
        Ok(())
    }
}

/// An external asset relative to the recording directory. Reading this record
/// never opens a path or URL. A future media adapter owns any actual I/O.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum MediaRef {
    Jpeg {
        file: String,
    },
    Wav {
        file: String,
        start_frame: u64,
        frames: u64,
        rate_hz: u32,
        channels: u16,
    },
}

impl Payload for MediaRef {
    const SCHEMA: &'static str = "mouse.media.v1";
    fn validate(&self) -> Result<(), Error> {
        let file = match self {
            Self::Jpeg { file } => file,
            Self::Wav {
                file,
                start_frame,
                frames,
                rate_hz,
                channels,
            } => {
                if *frames == 0
                    || *rate_hz == 0
                    || *channels == 0
                    || start_frame.checked_add(*frames).is_none()
                {
                    return Err(Error::Invalid("invalid audio frame interval"));
                }
                file
            }
        };
        if file.contains([':', '\\', '\0'])
            || file.split('/').any(|part| matches!(part, "" | "." | ".."))
        {
            return Err(Error::Invalid("expected a relative media path"));
        }
        Ok(())
    }
}
