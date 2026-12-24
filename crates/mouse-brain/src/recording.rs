//! One NDJSON stream for an offline run. Record the original observations and
//! replay them through the same validators. Views are recomputed on demand.

use std::{
    collections::BTreeMap,
    io::{BufRead, Write},
};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::{
    Config, Cursor, Error, Payload, Pose, Run, Scan, Source, Stamp,
    perception::Tracking,
    sensors::{AcousticFeatures, DepthFrame, Imu, MediaRef, Wheels},
};

pub const FORMAT: &str = "mouse.observations.v1";

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Header {
    schema: String,
    config: Config,
}

#[derive(Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
enum Row {
    Sample {
        index: u64,
        stamp: Stamp,
        schema: String,
        value: Value,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tracking: Option<Tracking>,
    },
    Reset {
        index: u64,
        available_ms: u64,
    },
    Advance {
        decision_ms: u64,
    },
}

/// Call `flush_run` before the delivery journal expires, including once after
/// the final event. Discard partial output on errors. No I/O happens in Run.
pub struct Recorder<W> {
    out: W,
    cursor: Cursor,
    decision_ms: u64,
}

fn line(out: &mut impl Write, row: &impl Serialize) -> Result<(), String> {
    serde_json::to_writer(&mut *out, row).map_err(|e| e.to_string())?;
    out.write_all(b"\n").map_err(|e| e.to_string())
}

impl<W: Write> Recorder<W> {
    pub fn new(mut out: W, run: &Run) -> Result<Self, String> {
        line(
            &mut out,
            &Header {
                schema: FORMAT.into(),
                config: run.config,
            },
        )?;
        let cursor = Cursor {
            index: 0,
            ..run.current.cursor
        };
        Ok(Self {
            out,
            cursor,
            decision_ms: 0,
        })
    }

    pub fn flush_run(&mut self, run: &Run) -> Result<(), String> {
        let events = run
            .events(self.cursor, usize::MAX)
            .map_err(|e| e.to_string())?;
        for event in events {
            let index = event.cursor.index();
            let row = match &event.observation {
                Some(obs) => Row::Sample {
                    index,
                    stamp: obs.stamp.clone(),
                    schema: obs.schema().into(),
                    tracking: event.tracking,
                    value: obs.data.encode().map_err(|e| e.to_string())?,
                },
                None => Row::Reset {
                    index,
                    available_ms: event.available_ms,
                },
            };
            line(&mut self.out, &row)?;
            self.cursor = event.cursor;
            self.decision_ms = event.available_ms;
        }
        if self.decision_ms < run.current.decision_ms {
            let decision_ms = run.current.decision_ms;
            line(&mut self.out, &Row::Advance { decision_ms })?;
            self.decision_ms = decision_ms;
        }
        self.out.flush().map_err(|e| e.to_string())
    }
}

type Decode = fn(&mut Run, Stamp, Value) -> Result<(), String>;

/// Register an experiment's own types alongside the built-in decoders.
/// An unknown schema fails explicitly instead of silently skipping evidence.
pub struct Registry(BTreeMap<&'static str, Decode>);

impl Default for Registry {
    fn default() -> Self {
        let mut registry = Self(BTreeMap::new());
        registry.register::<Scan>().unwrap();
        registry.register::<Wheels>().unwrap();
        registry.register::<Pose>().unwrap();
        registry.register::<Imu>().unwrap();
        registry.register::<DepthFrame>().unwrap();
        registry.register::<MediaRef>().unwrap();
        registry.register::<AcousticFeatures>().unwrap();
        registry
    }
}

impl Registry {
    pub fn register<T: Payload>(&mut self) -> Result<(), Error> {
        if T::SCHEMA.trim().is_empty() || T::SCHEMA.len() > 128 || self.0.contains_key(T::SCHEMA) {
            return Err(Error::Invalid("invalid or duplicate schema"));
        }
        self.0.insert(T::SCHEMA, |run, stamp, value| {
            let data: T = serde_json::from_value(value).map_err(|e| e.to_string())?;
            run.publish(stamp, data).map_err(|e| e.to_string())?;
            Ok(())
        });
        Ok(())
    }

    /// Visit each sample, reset and explicit clock advance in delivery order.
    /// The callback sees only the prefix through this row. Clock-only advances
    /// change the decision time without changing the event cursor.
    pub fn replay(
        &self,
        input: impl BufRead,
        mut visit: impl FnMut(&Run) -> Result<(), String>,
    ) -> Result<Run, String> {
        let mut lines = input.lines();
        let first = lines
            .next()
            .ok_or("empty recording")?
            .map_err(|e| e.to_string())?;
        let header: Header =
            serde_json::from_str(&first).map_err(|e| format!("recording header: {e}"))?;
        if header.schema != FORMAT {
            return Err(format!("expected {FORMAT}, got {}", header.schema));
        }
        let mut run = Run::open(Source::Replay, header.config).map_err(|e| e.to_string())?;
        for (i, row) in lines.enumerate() {
            let row = row.map_err(|e| e.to_string())?;
            self.apply(&mut run, &row)
                .map_err(|e| format!("recording line {}: {e}", i + 2))?;
            visit(&run)?;
        }
        Ok(run)
    }

    fn apply(&self, run: &mut Run, row: &str) -> Result<(), String> {
        let row: Row = serde_json::from_str(row).map_err(|e| e.to_string())?;
        let next = run.current.cursor.index() + 1;
        match row {
            Row::Sample { index, .. } | Row::Reset { index, .. } if index != next => {
                return Err(format!("expected event {next}, got {index}"));
            }
            Row::Advance { decision_ms } => {
                run.advance_to(decision_ms).map_err(|e| e.to_string())?
            }
            Row::Reset { available_ms, .. } => {
                run.reset_map(available_ms).map_err(|e| e.to_string())?;
            }
            Row::Sample {
                stamp,
                schema,
                value,
                tracking: Some(policy),
                ..
            } => {
                if schema != Scan::SCHEMA {
                    return Err("only a primary scan can request tracking".into());
                }
                let scan: Scan = serde_json::from_value(value).map_err(|e| e.to_string())?;
                run.check(&stamp, &scan).map_err(|e| e.to_string())?;
                run.track_scan(stamp, scan.mount, scan.samples, policy)
                    .map_err(|e| e.to_string())?;
            }
            Row::Sample {
                stamp,
                schema,
                value,
                ..
            } => {
                let decode = self
                    .0
                    .get(schema.as_str())
                    .ok_or_else(|| format!("unregistered schema {schema}"))?;
                decode(run, stamp, value)?;
            }
        }
        Ok(())
    }
}
