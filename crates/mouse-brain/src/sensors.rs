//! Raw payloads shared by adapters and offline experiments.

use crate::{Error, Payload};
use mouse_sim::tof::{Grid, Mount};
use serde::{Deserialize, Serialize};

pub const IMU: &str = "imu";
pub const FRONT_DEPTH: &str = "front_depth";
pub const REAR_DEPTH: &str = "rear_depth";
pub const CAMERA_MIC: &str = "camera_mic";
pub const CHASSIS_MIC: &str = "chassis_mic";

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

pub const WHEELS: &str = "wheels";

/// Wheel feedback from the same ESP32 packet as the IMU reading. The two
/// host sequences match even if the device counter resets or is absent.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Wheels {
    pub l_mps: f64,
    pub r_mps: f64,
    pub odl_cm: f64,
    pub odr_cm: f64,
    pub el_ticks: Option<i64>,
    pub er_ticks: Option<i64>,
    pub device_seq: Option<u64>,
}

impl Payload for Wheels {
    const SCHEMA: &'static str = "mouse.wheels.v1";

    fn validate(&self) -> Result<(), Error> {
        if ![self.l_mps, self.r_mps, self.odl_cm, self.odr_cm]
            .into_iter()
            .all(f64::is_finite)
        {
            return Err(Error::Invalid("nonfinite wheel reading"));
        }
        Ok(())
    }
}

#[derive(Deserialize, Default)]
struct Packet {
    ms: Option<u32>,
    seq: Option<u64>,
    gx: Option<i64>,
    gy: Option<i64>,
    ax: Option<f64>,
    ay: Option<f64>,
    az: Option<f64>,
}

impl Imu {
    pub fn gyro_only(gyro_z_raw: i64) -> Self {
        Self {
            gyro_z_raw,
            gyro_xy_raw: None,
            accel_raw: None,
            device_ms: None,
        }
    }

    /// Decode optional axes without confusing the device clock with the run clock.
    pub fn from_packet(gyro_z_raw: i64, raw: Option<&str>) -> Result<(Self, Option<u64>), Error> {
        let packet: Packet = raw
            .map(serde_json::from_str)
            .transpose()
            .map_err(|_| Error::Invalid("invalid IMU packet"))?
            .unwrap_or_default();
        let gyro_xy_raw = match (packet.gx, packet.gy) {
            (Some(x), Some(y)) => Some([x, y]),
            (None, None) => None,
            _ => return Err(Error::Invalid("partial gyro X/Y pair")),
        };
        let accel_raw = match (packet.ax, packet.ay, packet.az) {
            (Some(x), Some(y), Some(z)) => Some([x, y, z]),
            (None, None, None) => None,
            _ => return Err(Error::Invalid("partial accelerometer vector")),
        };
        Ok((
            Self {
                gyro_z_raw,
                gyro_xy_raw,
                accel_raw,
                device_ms: packet.ms,
            },
            packet.seq,
        ))
    }
}

/// One causal Hann-windowed STFT feature frame (`mouse.acoustic.features.v1`).
/// Band powers are one-sided Hann-energy-normalized power per bin integrated
/// across each band in dB (minimum floor `-120.0 dB`). Window geometry travels
/// with each frame so changing FFT settings cannot rewrite earlier readings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AcousticFeatures {
    pub sample_rate_hz: u32,
    pub window_samples: u32,
    pub hop_samples: u32,
    pub analysis_channel: String,
    pub rms_dbfs: f64,
    pub sub_db: f64,
    pub low_db: f64,
    pub mid_db: f64,
    pub hi_db: f64,
    pub ultra_db: f64,
    pub peak_hz: f64,
    pub low_mid_peak_hz: f64,
    pub low_mid_tonality_db: f64,
    pub spectral_flux: f64,
    pub clipped: bool,
}

impl Payload for AcousticFeatures {
    const SCHEMA: &'static str = "mouse.acoustic.features.v1";

    fn validate(&self) -> Result<(), Error> {
        if self.sample_rate_hz == 0 {
            return Err(Error::Invalid("acoustic sample_rate_hz must be positive"));
        }
        if self.window_samples < 64 || !self.window_samples.is_power_of_two() {
            return Err(Error::Invalid(
                "acoustic window_samples must be a power of two >= 64",
            ));
        }
        if self.hop_samples == 0 {
            return Err(Error::Invalid("acoustic hop_samples must be positive"));
        }
        if self.analysis_channel.trim().is_empty()
            || self.analysis_channel.len() > 64
            || self.analysis_channel.contains(char::is_control)
        {
            return Err(Error::Invalid("invalid acoustic analysis_channel"));
        }
        let levels = [
            self.rms_dbfs,
            self.sub_db,
            self.low_db,
            self.mid_db,
            self.hi_db,
            self.ultra_db,
        ];
        let all_finite = levels
            .into_iter()
            .all(|v| v.is_finite() && (-120.0..=100.0).contains(&v))
            && [
                self.peak_hz,
                self.low_mid_peak_hz,
                self.low_mid_tonality_db,
                self.spectral_flux,
            ]
            .into_iter()
            .all(f64::is_finite);
        if !all_finite {
            return Err(Error::Invalid("nonfinite or out-of-range acoustic feature"));
        }
        let nyquist = f64::from(self.sample_rate_hz) * 0.5;
        if self.peak_hz < 0.0
            || self.peak_hz > nyquist
            || self.low_mid_peak_hz < 0.0
            || self.low_mid_peak_hz > nyquist
            || !(0.0..=200.0).contains(&self.low_mid_tonality_db)
            || !(0.0..=1_000.0).contains(&self.spectral_flux)
        {
            return Err(Error::Invalid("acoustic feature out of valid range"));
        }
        Ok(())
    }
}
