use crate::{Client, Failure, exit, result_of};
use duck_ipc_proto::{Call, WalkTraceParams};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::path::Path;

const PAGE_SIZE: u8 = 16;
const MAX_FRAMES: usize = 250;

#[derive(Serialize, Deserialize)]
struct Snapshot {
    joint_names: Vec<String>,
    joint_ids: Vec<u8>,
    retained_frames: usize,
    frames: Vec<Value>,
    #[serde(default)]
    trace_complete: bool,
}

fn invalid(detail: &str) -> Failure {
    Failure::new(
        exit::FAILED,
        format!("invalid robot.walkTrace response: {detail}"),
    )
}

fn collect(
    mut page: impl FnMut(Option<u64>, u8) -> Result<Snapshot, Failure>,
) -> Result<Snapshot, Failure> {
    let mut snapshot = page(None, PAGE_SIZE)?;
    if snapshot.retained_frames > MAX_FRAMES
        || snapshot.joint_names.len() != snapshot.joint_ids.len()
    {
        return Err(invalid("invalid frame count or joint mapping"));
    }
    let mut frames = std::mem::take(&mut snapshot.frames);
    let mut descending = Vec::with_capacity(snapshot.retained_frames);
    let mut cursor = None;
    let mut requested = PAGE_SIZE;
    loop {
        let count = frames.len();
        if count > usize::from(requested) || descending.len() + count > snapshot.retained_frames {
            return Err(invalid("oversized page"));
        }
        for frame in frames.into_iter().rev() {
            let time = frame["t_ns"]
                .as_u64()
                .ok_or_else(|| invalid("missing t_ns"))?;
            if cursor.is_some_and(|before| time >= before) {
                return Err(invalid("non-monotonic timestamps or repeated page"));
            }
            cursor = Some(time);
            descending.push(frame);
        }
        let remaining = snapshot.retained_frames - descending.len();
        if count < usize::from(requested) || remaining == 0 {
            break;
        }
        requested = remaining.min(usize::from(PAGE_SIZE)) as u8;
        let next = page(cursor, requested)?;
        if next.joint_names != snapshot.joint_names || next.joint_ids != snapshot.joint_ids {
            return Err(invalid("joint mapping changed between pages"));
        }
        frames = next.frames;
    }
    descending.reverse();
    snapshot.trace_complete = descending.len() == snapshot.retained_frames;
    snapshot.frames = descending;
    Ok(snapshot)
}

pub(super) fn run(socket: &Path, json: bool) -> Result<(), Failure> {
    let mut client = Client::connect_to("robotd", socket)?;
    client.hello()?;
    let snapshot = collect(|before_ns, limit| {
        let call = Call::RobotWalkTrace(WalkTraceParams {
            before_ns,
            limit: Some(limit),
        });
        serde_json::from_value(result_of(client.call(&call)?)?)
            .map_err(|err| invalid(&err.to_string()))
    })?;
    if !snapshot.trace_complete {
        eprintln!(
            "Oldest walk samples expired during collection ({} of {}).",
            snapshot.frames.len(),
            snapshot.retained_frames
        );
    }
    if json {
        let text = serde_json::to_string(&snapshot)
            .map_err(|e| Failure::new(exit::FAILED, e.to_string()))?;
        println!("{text}");
    } else {
        println!("{} recorded walk ticks", snapshot.frames.len());
        for frame in &snapshot.frames {
            let time = frame["t_ns"].as_u64().expect("validated frame timestamp");
            let feedback = if frame["feedback"].is_array() {
                "fresh"
            } else {
                "missing"
            };
            let issued = if frame["issued"].is_array() {
                "issued"
            } else {
                "no write"
            };
            let rate = frame["rate_limited_mask"].as_u64().unwrap_or(0);
            let range = frame["range_limited_mask"].as_u64().unwrap_or(0);
            let fault = frame["violation"]["reason"].as_str().unwrap_or("-");
            println!(
                "{time} ns  feedback={feedback}  {issued}  rate=0x{rate:04x}  range=0x{range:04x}  fault={fault}"
            );
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn page(times: impl Iterator<Item = u64>, retained: usize) -> Snapshot {
        Snapshot {
            joint_names: vec!["right_knee".into()],
            joint_ids: vec![13],
            retained_frames: retained,
            frames: times
                .map(|t| serde_json::json!({"t_ns":t,"issued":[0.5]}))
                .collect(),
            trace_complete: false,
        }
    }

    #[test]
    fn pages_with_exclusive_cursor_are_exported_oldest_first() {
        let mut calls = Vec::new();
        let snapshot = collect(|before, limit| {
            calls.push((before, limit));
            let end = before.unwrap_or(33);
            Ok(page(end - u64::from(limit)..end, 33))
        })
        .unwrap_or_else(|e| panic!("{}", e.message));
        assert_eq!(calls, [(None, 16), (Some(17), 16), (Some(1), 1)]);
        assert!(snapshot.trace_complete);
        for (i, f) in snapshot.frames.iter().enumerate() {
            assert_eq!(f["t_ns"], i as u64);
            assert_eq!(f["issued"][0], 0.5);
        }
    }

    #[test]
    fn overwritten_history_is_reported_and_repeated_pages_fail() {
        let partial =
            collect(|cursor, _| Ok(page(if cursor.is_none() { 9..25 } else { 9..9 }, 25)))
                .unwrap_or_else(|e| panic!("{}", e.message));
        assert_eq!(partial.frames.len(), 16);
        assert!(!partial.trace_complete);
        assert!(collect(|_, _| Ok(page(3..19, 32))).is_err());
        let empty = collect(|_, _| Ok(page(0..0, 0))).unwrap_or_else(|e| panic!("{}", e.message));
        assert!(empty.trace_complete && empty.frames.is_empty());
    }
}
