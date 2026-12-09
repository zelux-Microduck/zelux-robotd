use serde_json::{Value, json};
use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixListener;
use std::process::Command;
use std::thread;
use std::time::Duration;

#[test]
fn walk_trace_json_uses_only_read_only_calls_and_merges_original_frames() {
    let temp = tempfile::tempdir().unwrap();
    let socket = temp.path().join("robotd.sock");
    let listener = UnixListener::bind(&socket).unwrap();
    let daemon = thread::spawn(move || {
        let (mut stream, _) = listener.accept().unwrap();
        stream
            .set_read_timeout(Some(Duration::from_secs(5)))
            .unwrap();
        let mut reader = BufReader::new(stream.try_clone().unwrap());
        let mut line = String::new();
        for method in ["hello", "robot.walkTrace", "robot.walkTrace"] {
            line.clear();
            reader.read_line(&mut line).unwrap();
            let call: Value = serde_json::from_str(&line).unwrap();
            assert_eq!(call["method"], method);
            let result = if method == "hello" {
                json!({"api_version":duck_ipc_proto::API_VERSION})
            } else {
                let params = &call["params"];
                let end = params["before_ns"].as_u64().unwrap_or(18);
                let limit = params["limit"].as_u64().unwrap();
                assert!(matches!((end, limit), (18, 16) | (2, 2)));
                let frames: Vec<_> = (end - limit..end)
                    .map(|t| json!({"t_ns":t,"issued":[0.5]}))
                    .collect();
                json!({"joint_ids":[13],"joint_names":["right_knee"],"retained_frames":18,"frames":frames})
            };
            writeln!(
                stream,
                "{}",
                json!({"jsonrpc":"2.0","id":call["id"],"result":result})
            )
            .unwrap();
        }
    });
    let output = Command::new(env!("CARGO_BIN_EXE_robotctl"))
        .arg("--robot-socket")
        .arg(&socket)
        .args(["walk-trace", "--json"])
        .output()
        .unwrap();
    daemon.join().unwrap();
    assert!(output.status.success(), "{output:?}");
    let data: Value = serde_json::from_slice(&output.stdout).unwrap();
    assert_eq!(data["trace_complete"], true);
    assert_eq!(data["joint_ids"], json!([13]));
    let frames = data["frames"].as_array().unwrap();
    assert_eq!(frames.len(), 18);
    for (index, frame) in frames.iter().enumerate() {
        assert_eq!(frame["t_ns"], index as u64);
        assert_eq!(frame["issued"][0], 0.5);
    }
}
