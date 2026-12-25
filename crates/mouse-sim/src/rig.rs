//! Paired calibrations for the same chassis before and after moving the LD19.
//! Older captures and untagged tools retain the original front mount.
use crate::{occupancy, tof};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SensorRig {
    #[default]
    Original,
    Centered,
}

/// Physical camera freedom, independent of the video capture backend.
#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum CameraMount {
    Fixed,
    PanTilt,
}

impl SensorRig {
    /// Defaults for the two known assemblies. A custom rig can override this.
    pub fn camera_mount(self) -> CameraMount {
        match self {
            Self::Centered => CameraMount::Fixed,
            Self::Original => CameraMount::PanTilt,
        }
    }

    pub fn named(name: &str) -> Option<Self> {
        match name {
            "original" => Some(Self::Original),
            "centered" => Some(Self::Centered),
            _ => None,
        }
    }

    pub fn is_original(&self) -> bool {
        *self == Self::Original
    }

    pub fn lidar(self) -> occupancy::Mount {
        let mut mount = occupancy::Mount::mouse();
        if self == Self::Centered {
            // The fixed ToF remained 98 mm forward of the turning centre.
            // The LD19 axis moved 55 mm aft and its raw direction reversed.
            mount.forward_deg = 90.;
            mount.forward_offset_m = 0.003;
            mount.masked_raw_deg.clear();
        }
        mount
    }

    pub fn depth(self) -> tof::Mount {
        let mut mount = tof::Mount::MOUSE;
        if self == Self::Centered {
            mount.forward_mm = 95.;
        }
        mount
    }

    pub fn laser_height_mm(self) -> f64 {
        match self {
            Self::Original => crate::local_map::LASER_HEIGHT_MM,
            Self::Centered => 150.,
        }
    }

    pub fn depth_calibration(self) -> &'static str {
        match self {
            Self::Original => "mouse_v1",
            Self::Centered => "mouse_centered_v1",
        }
    }

    pub fn from_depth(mount: tof::Mount) -> Option<Self> {
        [Self::Original, Self::Centered]
            .into_iter()
            .find(|rig| rig.depth() == mount)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::landmarks::MapPose;
    use crate::spatial_memory::sensor_origin;

    #[test]
    fn moving_scanner_keeps_the_depth_window_fixed() {
        for rig in [SensorRig::Original, SensorRig::Centered] {
            let pos = rig.lidar().forward_offset_m * 1000. + rig.depth().forward_mm;
            assert_eq!(pos, 98.);
            assert_eq!(SensorRig::from_depth(rig.depth()), Some(rig));
        }
        let pose = MapPose {
            position: Default::default(),
            heading_deg: 45.,
        };
        assert_eq!(
            sensor_origin(pose, SensorRig::Original.depth()),
            sensor_origin(pose, SensorRig::Centered.depth())
        );
    }
}
