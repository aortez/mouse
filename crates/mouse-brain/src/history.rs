//! The global delivery journal and each sensor's capture history roll independently.

use std::{
    any::TypeId,
    collections::{BTreeMap, VecDeque},
    sync::Arc,
};

use crate::{Error, Event, Observation, Payload, Reading, Snapshot};

const MAX_CHANNELS: usize = 64;

#[derive(Debug, Clone)]
struct Channel {
    schema: &'static str,
    ty: TypeId,
    last_seq: u64,
    evicted_ms: Option<u64>,
    events: VecDeque<Arc<Event>>,
}

impl Channel {
    fn last(&self) -> Option<&Observation> {
        self.events.back()?.observation.as_ref()
    }
}

#[derive(Debug, Default, Clone)]
pub(super) struct History(BTreeMap<String, Channel>);

impl History {
    pub fn latest_events(&self) -> impl Iterator<Item = &Event> {
        self.0
            .values()
            .filter_map(|ch| ch.events.back().map(Arc::as_ref))
    }

    pub fn require_room(&self, ids: &[&str]) -> Result<(), Error> {
        let new_ids = ids.iter().filter(|id| !self.0.contains_key(**id)).count();
        if self.0.len() + new_ids > MAX_CHANNELS {
            return Err(Error::Invalid("too many sensor IDs in one run"));
        }
        Ok(())
    }

    pub fn next_sequence(&self, sensor: &str) -> Result<u64, Error> {
        self.0.get(sensor).map_or(Ok(1), |ch| {
            ch.last_seq
                .checked_add(1)
                .ok_or(Error::Invalid("sensor sequence exhausted"))
        })
    }

    pub fn check<T: Payload>(&self, stamp: &crate::Stamp) -> Result<u64, Error> {
        let ty = TypeId::of::<T>();
        let Some(channel) = self.0.get(&stamp.sensor) else {
            self.require_room(&[&stamp.sensor])?;
            if self
                .0
                .values()
                .any(|ch| ch.schema == T::SCHEMA && ch.ty != ty)
            {
                return Err(Error::TypeMismatch);
            }
            return Ok(0);
        };
        if channel.ty != ty {
            return Err(Error::TypeMismatch);
        }
        if stamp.seq <= channel.last_seq {
            return Err(Error::OutOfOrder {
                previous: channel.last_seq,
                received: stamp.seq,
            });
        }
        if channel
            .last()
            .is_some_and(|s| stamp.captured_ms < s.stamp.captured_ms)
        {
            return Err(Error::ClockReversed);
        }
        Ok(stamp.seq - channel.last_seq - 1)
    }

    pub fn record(&mut self, event: Arc<Event>, limit: usize) {
        let Some(obs) = &event.observation else {
            for ch in self.0.values_mut() {
                ch.events.clear();
                ch.evicted_ms = None;
            }
            return;
        };
        let stamp = &obs.stamp;
        let ch = self
            .0
            .entry(stamp.sensor.clone())
            .or_insert_with(|| Channel {
                schema: obs.schema(),
                ty: obs.data.as_ref().type_id(),
                last_seq: stamp.seq,
                evicted_ms: None,
                events: VecDeque::new(),
            });
        ch.last_seq = stamp.seq;
        if ch.events.len() == limit {
            let old = ch.events.pop_front().unwrap();
            ch.evicted_ms = Some(old.observation.as_ref().unwrap().stamp.captured_ms);
        }
        ch.events.push_back(event);
    }
}

impl Event {
    /// Map resets have no payload. Other events include the original validity flag.
    pub fn reading<T: Payload>(&self) -> Result<Reading<'_, T>, Error> {
        let obs = self.observation.as_ref().ok_or(Error::Unavailable)?;
        Ok(Reading {
            cursor: self.cursor,
            stamp: &obs.stamp,
            missing_before: self.missing_before,
            value: obs.value()?,
        })
    }
}

impl Snapshot {
    /// IDs with at least one reading in this epoch, in lexical order.
    pub fn sensors(&self) -> impl Iterator<Item = &str> {
        self.channels
            .0
            .iter()
            .filter(|(_, ch)| !ch.events.is_empty())
            .map(|(k, _)| k.as_str())
    }

    /// Latest delivered reading, including flagged or stale data for inspection.
    pub fn latest<T: Payload>(&self, id: &str) -> Result<Reading<'_, T>, Error> {
        self.channels
            .0
            .get(id)
            .and_then(|ch| ch.events.back())
            .ok_or(Error::Unavailable)?
            .reading()
    }

    /// Never fall back to a previous success if the latest report is invalid.
    pub fn fresh<T: Payload>(&self, id: &str, max_age_ms: u64) -> Result<Reading<'_, T>, Error> {
        let r = self.latest::<T>(id)?;
        if !r.stamp.valid {
            return Err(Error::InvalidReading);
        }
        let age_ms = self.decision_ms - r.stamp.captured_ms;
        if age_ms > max_age_ms {
            return Err(Error::Stale { age_ms, max_age_ms });
        }
        Ok(r)
    }

    /// Inclusive capture-time window ending at this decision. Inspect validity
    /// and sequence gaps on the returned rows. Never pad or hide eviction.
    pub fn window<T: Payload>(
        &self,
        id: &str,
        length_ms: u64,
    ) -> Result<Vec<Reading<'_, T>>, Error> {
        self.between(
            id,
            self.decision_ms.saturating_sub(length_ms),
            self.decision_ms,
        )
    }

    /// Select an earlier interval from observations already delivered at this cursor.
    pub fn between<T: Payload>(
        &self,
        id: &str,
        start: u64,
        end: u64,
    ) -> Result<Vec<Reading<'_, T>>, Error> {
        if start > end || end > self.decision_ms {
            return Err(Error::Invalid("interval must end by the decision"));
        }
        let ch = self.channels.0.get(id).ok_or(Error::Unavailable)?;
        if ch.ty != TypeId::of::<T>() {
            return Err(Error::TypeMismatch);
        }
        if ch.evicted_ms.is_some_and(|t| t >= start) {
            return Err(Error::Expired);
        }
        let rows = ch
            .events
            .iter()
            .filter(|e| {
                e.observation
                    .as_ref()
                    .is_some_and(|o| (start..=end).contains(&o.stamp.captured_ms))
            })
            .map(|e| e.reading())
            .collect::<Result<Vec<_>, _>>()?;
        if rows.is_empty() {
            return Err(Error::Unavailable);
        }
        Ok(rows)
    }
}
