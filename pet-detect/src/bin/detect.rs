//! Live petting detector: 16-bit signed LE mono PCM at 16 kHz on stdin, one line per
//! inference on stdout: `<ts_ms>\t<p>\t<state>`.
//!
//! ```text
//! pet-detect --live --model <onnx>
//! pet-detect --model <onnx> < recording.s16le
//! ```

use std::io::Read;
use std::path::PathBuf;
use std::time::Instant;

use anyhow::{Result, anyhow};
use clap::Parser;
use pet_detect::{PettingDetector, PettingDetectorConfig, WINDOW_SAMPLES, i16_to_f32};

#[derive(Parser)]
#[command(
    name = "pet-detect",
    about = "Hear head scratches on the onboard mic",
    version
)]
struct Args {
    /// Subscribe to the live zeluxd microphone. The default reads raw PCM on stdin.
    #[arg(long)]
    live: bool,
    /// Path to the trained ONNX model.
    #[arg(
        long,
        default_value = "/opt/robot/daemon/current/models/pet_detect.onnx"
    )]
    model: PathBuf,
    /// Hop between inference windows in samples (default ≈ 250 ms).
    #[arg(long, default_value_t = WINDOW_SAMPLES / 4)]
    stride: usize,
    /// Probability above which petting is declared started.
    #[arg(long, default_value_t = 0.95)]
    threshold: f32,
    /// Probability below which petting is declared ended (hysteresis).
    #[arg(long, default_value_t = 0.85)]
    exit_threshold: f32,
}

fn main() -> Result<()> {
    let args = Args::parse();

    let mut detector = PettingDetector::new(
        &args.model,
        PettingDetectorConfig {
            stride: args.stride,
            enter_threshold: args.threshold,
            exit_threshold: args.exit_threshold,
        },
    )?;

    let start_t = Instant::now();
    let stdin = std::io::stdin();
    let mut reader: Box<dyn Read> = if args.live {
        #[cfg(unix)]
        {
            Box::new(zelux_audio_client::subscribe(
                &zelux_audio_client::socket_path(),
            )?)
        }
        #[cfg(not(unix))]
        {
            return Err(anyhow!("live capture requires the zeluxd Unix socket"));
        }
    } else {
        Box::new(stdin.lock())
    };
    let mut buf = [0u8; 4096];
    let mut i16_buf: Vec<i16> = Vec::with_capacity(2048);

    let mut carry = 0;
    loop {
        let read = reader.read(&mut buf[carry..])?;
        if read == 0 {
            if carry != 0 {
                return Err(anyhow!("partial i16 sample at end of input"));
            }
            break;
        }
        let received = carry + read;
        carry = received % 2;
        let n = received - carry;
        i16_buf.clear();
        for chunk in buf[..n].as_chunks::<2>().0 {
            i16_buf.push(i16::from_le_bytes(*chunk));
        }
        if carry != 0 {
            buf[0] = buf[n];
        }
        // Always audible: this reads a stream somebody is analysing, and a probability per
        // window — including the quiet ones — is the whole output. The live gate is
        // `pet_detect::worker`'s, off the ambient floor it is already measuring.
        let (events, last_p) = detector.push_samples(&i16_to_f32(&i16_buf), true)?;
        if let Some(p) = last_p {
            let state = if detector.is_petting() {
                "petting"
            } else {
                "normal"
            };
            println!("{}\t{:.3}\t{}", start_t.elapsed().as_millis(), p, state);
        }
        for ev in events {
            eprintln!("event: {ev:?}");
        }
    }
    Ok(())
}
