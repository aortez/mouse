//! Wi-Fi and UART are independent experiment inputs. An SSH timeout and
//! a software stop do not by themselves prove Wi-Fi disassociation.
use super::replay::{load, ms, read};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::path::Path;

#[derive(Serialize)]
pub(super) struct Network {
    pub source: &'static str,
    pub monitor_passed: bool,
    pub disconnect_to_zero_ms: Option<f64>,
    association_gap_ms: Option<f64>,
}

#[derive(Deserialize)]
struct Event {
    us: u64,
    kind: String,
    values: Vec<Value>,
}

pub(super) fn analyze(dir: &Path, last: u64, zero: u64) -> Result<Network, String> {
    let text = load(dir, "link.ndjson")?;
    let (data, monitor_passed) = match text.split_once("Traceback (most recent call last):") {
        Some((data, error)) if error.trim_end().ends_with("AssertionError") => (data, false),
        _ => (text.as_str(), true),
    };
    let events: Vec<Event> = data.lines().map(read).collect::<Result<_, _>>()?;
    let find = |kind: &str| {
        let mut matches = events.iter().filter(|e| e.kind == kind);
        let event = matches
            .next()
            .ok_or_else(|| format!("missing network event {kind}"))?;
        if matches.next().is_some() {
            return Err(format!("duplicate network event {kind}"));
        }
        Ok(event)
    };
    let ready = find("ready")?;
    let trigger = find("triggered")?.us;
    if !events.is_sorted_by_key(|e| e.us)
        || ready.us > last
        || trigger < ready.us
        || trigger >= zero
    {
        return Err("network events out of sequence".into());
    }
    if ready.values.first().and_then(Value::as_str) == Some("--dry") {
        if !monitor_passed || find("mock-only")?.us < trigger || find("done")?.us < trigger {
            return Err("incomplete simulated outage".into());
        }
        return Ok(Network {
            source: "silent_client",
            monitor_passed,
            disconnect_to_zero_ms: None,
            association_gap_ms: None,
        });
    }
    if ready.values.first().and_then(Value::as_str) != Some("--wlan0")
        || find("disconnect-exit")?.values.first() != Some(&Value::from(0))
        || find("rollback")?.us <= zero
        || find("up")?.us < find("rollback")?.us
    {
        return Err("unverified Wi-Fi recovery".into());
    }
    let (source, down, up) = if monitor_passed {
        let up = find("up")?.us;
        if find("done")?.us < up {
            return Err("incomplete carrier log".into());
        }
        ("carrier", find("down")?.us, up)
    } else {
        // Some drivers keep carrier high through disassociation. Preserve
        // the failed carrier check and seek independent evidence.
        if events.iter().any(|r| r.kind == "down")
            || ready.values.get(1).and_then(Value::as_u64).is_none()
            || ready.values.get(1) != find("up")?.values.first()
        {
            return Err("ambiguous carrier failure".into());
        }
        let (down, up) = association(&load(dir, "journal-nm.txt")?, trigger, find("up")?.us)?;
        ("supplicant", down, up)
    };
    if down < trigger || last >= down || down >= up || up <= zero {
        return Err("Wi-Fi outage does not bracket the stop".into());
    }
    Ok(Network {
        source,
        monitor_passed,
        disconnect_to_zero_ms: Some((i128::from(zero) - i128::from(down)) as f64 / 1000.),
        association_gap_ms: Some(ms(up - down)),
    })
}

fn association(journal: &str, begin: u64, end: u64) -> Result<(u64, u64), String> {
    let mut lines = journal.lines();
    // Bracket a Pi BOOTTIME reading with two MONOTONIC readings in ns.
    // journalctl uses MONOTONIC. Do not subtract clocks across a suspend.
    let bracket: Vec<u64> = lines
        .next()
        .ok_or("missing clock comparison")?
        .split_whitespace()
        .map(|s| s.parse().map_err(|_| "invalid clock comparison"))
        .collect::<Result<_, _>>()?;
    if bracket.len() != 3 || !bracket.is_sorted() || bracket[2] - bracket[0] > 100_000 {
        return Err("journal and supervisor clocks do not agree".into());
    }
    let mut boot = None;
    let mut times = Vec::new();
    for line in lines {
        let e: Value = read(line)?;
        let us = e["__MONOTONIC_TIMESTAMP"]
            .as_str()
            .and_then(|s| s.parse().ok())
            .ok_or("missing journal timestamp")?;
        if !(begin..=end).contains(&us) {
            continue;
        }
        let id = e["_BOOT_ID"].as_str().ok_or("missing boot id")?;
        if boot.get_or_insert_with(|| id.to_owned()) != id {
            return Err("mixed journal boots".into());
        }
        let message = e["MESSAGE"].as_str().ok_or("missing journal message")?;
        if let Some(state) = message
            .split_once("device (wlan0): supplicant interface state: ")
            .map(|(_, s)| s)
            && matches!(
                state,
                "completed -> disconnected" | "4way_handshake -> completed"
            )
        {
            times.push((us, state == "completed -> disconnected"));
        }
    }
    match times.as_slice() {
        &[(down, true), (up, false)] if down < up => Ok((down, up)),
        _ => Err("expected one Wi-Fi disassociation and reconnection".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disassociation_needs_two_events_from_the_same_boot_and_clock() {
        let row = |time: &str, boot: &str, state: &str| {
            serde_json::json!({"__MONOTONIC_TIMESTAMP":time,"_BOOT_ID":boot,"MESSAGE":format!("device (wlan0): supplicant interface state: {state}")}).to_string()
        };
        let down = row("5130", "a", "completed -> disconnected");
        let up = row("9250", "a", "4way_handshake -> completed");
        let other = row("9250", "b", "4way_handshake -> completed");
        let replay = |input: &str| association(input, 5000, 9500);
        let ok = format!("100 101 103\n{down}\n{up}");
        assert_eq!(replay(&ok), Ok((5130, 9250)));
        for input in [
            format!("100 101 103\n{down}"),
            format!("100 101 103\n{down}\n{other}"),
            format!("100 101 103\n{up}\n{down}"),
            format!("100 101 103\n{down}\n{down}\n{up}"),
            format!("100 200000 103\n{down}\n{up}"),
        ] {
            assert!(replay(&input).is_err());
        }
    }
}
