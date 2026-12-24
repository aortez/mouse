//! Typed samples with a common clock. Only the recording boundary needs JSON.

use std::{any::Any, fmt::Debug, sync::Arc};

use serde::{Deserialize, Serialize, de::DeserializeOwned};
use serde_json::Value;

use crate::{Cursor, Error};

/// A versioned payload. Independent instances of one type have separate sensor IDs.
/// The type must preserve its meaning and round-trip through JSON. Reject nonfinite
/// floats and malformed shapes in `validate`. Missing measurements can use Option.
pub trait Payload: Debug + Send + Sync + Serialize + DeserializeOwned + 'static {
    const SCHEMA: &'static str;
    fn validate(&self) -> Result<(), Error> {
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Timing {
    /// Capture and availability are supplied in the run clock.
    Capture,
    /// Receipt is the only known time. Physical measurement age is unknown.
    Receipt,
    /// Receipt was estimated by converting between clocks.
    EstimatedReceipt,
    /// Desktop v1 provides a single timestamp. Availability is a lower bound.
    SessionHighWater,
}

/// Milliseconds in the run's clock. Keep independent device ticks in the payload.
/// A false validity flag is an observation of failure and supersedes older data.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stamp {
    pub sensor: String,
    pub seq: u64,
    pub captured_ms: u64,
    pub available_ms: u64,
    pub frame: String,
    pub calibration: String,
    pub timing: Timing,
    pub uncertainty_ms: Option<u32>,
    pub valid: bool,
}

impl Stamp {
    /// Synchronous input. Override time fields for delayed or estimated samples.
    pub fn new(sensor: &str, seq: u64, ms: u64, frame: &str, calibration: &str) -> Self {
        Self {
            sensor: sensor.into(),
            seq,
            captured_ms: ms,
            available_ms: ms,
            frame: frame.into(),
            calibration: calibration.into(),
            timing: Timing::Capture,
            uncertainty_ms: None,
            valid: true,
        }
    }

    pub(crate) fn validate(&self) -> Result<(), Error> {
        if self.captured_ms > self.available_ms {
            return Err(Error::FutureCapture);
        }
        if [&self.sensor, &self.frame, &self.calibration]
            .into_iter()
            .any(|s| s.trim().is_empty() || s.len() > 128 || s.contains(char::is_control))
        {
            return Err(Error::Invalid(
                "invalid sensor, frame or calibration identifier",
            ));
        }
        Ok(())
    }
}

/// Borrowed view of exactly one event in a pinned snapshot.
#[derive(Debug)]
pub struct Reading<'a, T> {
    pub cursor: Cursor,
    pub stamp: &'a Stamp,
    pub missing_before: u64,
    pub value: &'a T,
}

pub(crate) trait Stored: Any + Debug + Send + Sync {
    fn schema(&self) -> &'static str;
    fn encode(&self) -> serde_json::Result<Value>;
}

impl<T: Payload> Stored for T {
    fn schema(&self) -> &'static str {
        T::SCHEMA
    }
    fn encode(&self) -> serde_json::Result<Value> {
        serde_json::to_value(self)
    }
}

/// Owns an immutable payload. Multiple readers and the journal share one allocation.
#[derive(Clone, Debug)]
pub struct Observation {
    pub stamp: Stamp,
    pub(crate) data: Arc<dyn Stored>,
}

impl Observation {
    pub fn schema(&self) -> &'static str {
        self.data.schema()
    }

    pub fn value<T: Payload>(&self) -> Result<&T, Error> {
        (&*self.data as &dyn Any)
            .downcast_ref::<T>()
            .ok_or(Error::TypeMismatch)
    }
}
