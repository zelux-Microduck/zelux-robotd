//! PCM transport for robot sounds and microphone consumers. The device agent owns ALSA.
#![cfg(unix)]

use serde_json::{Value, json};
use socket2::{Domain, SockAddr, Socket, Type};
use std::io::{self, Read, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

const IO_TIMEOUT: Duration = Duration::from_secs(2);
const MAX_FRAME_BYTES: usize = 65_536;

pub fn socket_path() -> PathBuf {
    std::env::var_os("ZELUX_AUDIO_SOCKET")
        .map(PathBuf::from)
        .unwrap_or_else(|| "/run/zelux-audio/audio.sock".into())
}

fn connect(path: &Path) -> io::Result<UnixStream> {
    // An AF_UNIX connect with a full listen backlog can block indefinitely. The
    // producer treats a full queue like an offline owner and drops stale sounds.
    let socket = Socket::new(Domain::UNIX, Type::STREAM, None)?;
    socket.set_nonblocking(true)?;
    socket.connect(&SockAddr::unix(path)?)?;
    socket.set_nonblocking(false)?;
    let stream = UnixStream::from(std::os::fd::OwnedFd::from(socket));
    stream.set_read_timeout(Some(IO_TIMEOUT))?;
    stream.set_write_timeout(Some(IO_TIMEOUT))?;
    Ok(stream)
}

fn reply(stream: &mut UnixStream, budget: Duration) -> io::Result<()> {
    let deadline = Instant::now() + budget;
    // Don't buffer past the newline: capture PCM may already be in the socket.
    let mut line = Vec::new();
    for _ in 0..4096 {
        let timeout = deadline.saturating_duration_since(Instant::now());
        if timeout.is_zero() {
            return Err(io::Error::new(
                io::ErrorKind::TimedOut,
                "audio reply timeout",
            ));
        }
        stream.set_read_timeout(Some(timeout))?;
        let mut b = [0];
        stream.read_exact(&mut b)?;
        if b[0] == b'\n' {
            let value: Value = serde_json::from_slice(&line)?;
            return if value["ok"].as_bool() == Some(true) {
                Ok(())
            } else {
                Err(io::Error::other(
                    value["error"].as_str().unwrap_or("audio request failed"),
                ))
            };
        }
        line.push(b[0]);
    }
    Err(io::Error::new(
        io::ErrorKind::InvalidData,
        "oversized audio reply",
    ))
}

fn request(mut stream: UnixStream, header: Value) -> io::Result<UnixStream> {
    writeln!(stream, "{header}")?;
    reply(&mut stream, IO_TIMEOUT)?;
    stream.set_read_timeout(Some(IO_TIMEOUT))?;
    Ok(stream)
}

/// Ordered 16 kHz mono signed little-endian samples from the selected input.
pub fn subscribe(path: &Path) -> io::Result<UnixStream> {
    request(connect(path)?, json!({"v": 1, "op": "capture"}))
}

/// One effect stream. Dropping the connection cancels it, including during drain.
pub struct Playback {
    stream: UnixStream,
    alignment: usize,
    rate: u32,
    audible_until: Instant,
}

impl Playback {
    pub fn open(path: &Path, rate: u32, channels: u16) -> io::Result<Self> {
        Self::open_interruptible(path, rate, channels, |_| Ok(()))
    }

    /// Lets a producer register cancellation before it waits for the owner's handshake.
    pub fn open_interruptible(
        path: &Path,
        rate: u32,
        channels: u16,
        register: impl FnOnce(&UnixStream) -> io::Result<()>,
    ) -> io::Result<Self> {
        if !(8_000..=96_000).contains(&rate) || !(1..=2).contains(&channels) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "unsupported PCM format",
            ));
        }
        let stream = connect(path)?;
        register(&stream)?;
        let stream = request(
            stream,
            json!({
                "v": 1, "op": "play", "kind": "effect", "rate": rate, "channels": channels
            }),
        )?;
        Ok(Self {
            stream,
            alignment: usize::from(channels) * 2,
            rate,
            audible_until: Instant::now(),
        })
    }

    pub fn send(&mut self, pcm: &[u8]) -> io::Result<()> {
        if !pcm.len().is_multiple_of(self.alignment) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "partial PCM sample",
            ));
        }
        for frame in pcm.chunks(MAX_FRAME_BYTES) {
            self.stream.write_all(&(frame.len() as u32).to_be_bytes())?;
            let started = Instant::now();
            self.stream.write_all(frame)?;
            let seconds = (frame.len() / self.alignment) as f64 / f64::from(self.rate);
            self.audible_until = self.audible_until.max(started) + Duration::from_secs_f64(seconds);
        }
        Ok(())
    }

    pub fn finish(mut self) -> io::Result<()> {
        self.stream.write_all(&0u32.to_be_bytes())?;
        // Account for samples accepted into local socket and mixer buffers but not
        // yet heard. A failed owner still cannot strand this worker indefinitely.
        let queued = self.audible_until.saturating_duration_since(Instant::now());
        reply(
            &mut self.stream,
            IO_TIMEOUT + queued.min(Duration::from_secs(30)),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{BufRead, BufReader};
    use std::os::unix::net::UnixListener;
    use std::thread;

    fn server(
        name: &str,
        serve: impl FnOnce(UnixStream) + Send + 'static,
    ) -> (PathBuf, thread::JoinHandle<()>) {
        let path =
            std::env::temp_dir().join(format!("zelux-audio-{}-{name}.sock", std::process::id()));
        let listener = UnixListener::bind(&path).unwrap();
        let cleanup = path.clone();
        (
            path,
            thread::spawn(move || {
                let (peer, _) = listener.accept().unwrap();
                peer.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
                serve(peer);
                std::fs::remove_file(cleanup).unwrap();
            }),
        )
    }

    fn read_request(peer: &UnixStream) -> Value {
        let mut header = String::new();
        BufReader::new(peer).read_line(&mut header).unwrap();
        serde_json::from_str(&header).unwrap()
    }

    #[test]
    fn capture_keeps_pcm_sent_with_the_acknowledgement() {
        let (path, worker) = server("capture", |mut peer| {
            assert_eq!(read_request(&peer), json!({"v":1,"op":"capture"}));
            peer.write_all(b"{\"ok\":true}\n\x01\x02\x03\x04").unwrap();
        });
        let mut audio = subscribe(&path).unwrap();
        let mut pcm = [0; 4];
        audio.read_exact(&mut pcm).unwrap();
        assert_eq!(pcm, [1, 2, 3, 4]);
        worker.join().unwrap();
    }

    #[test]
    fn playback_frames_are_bounded_and_finish_reports_the_owners_drain_result() {
        let (path, worker) = server("play", |mut peer| {
            assert_eq!(
                read_request(&peer),
                json!({"v":1,"op":"play","kind":"effect","rate":48_000,"channels":2})
            );
            peer.write_all(b"{\"ok\":true,\"id\":\"1\"}\n").unwrap();
            for expected in [65536usize, 8, 0] {
                let mut prefix = [0; 4];
                peer.read_exact(&mut prefix).unwrap();
                assert_eq!(u32::from_be_bytes(prefix) as usize, expected);
                let mut bytes = vec![0; expected];
                peer.read_exact(&mut bytes).unwrap();
                assert!(bytes.iter().all(|b| *b == 7));
            }
            peer.write_all(b"{\"ok\":false,\"error\":\"drain failed\"}\n")
                .unwrap();
        });
        let mut play = Playback::open(&path, 48_000, 2).unwrap();
        assert!(play.send(&[7; 2]).is_err());
        play.send(&vec![7; 65544]).unwrap();
        assert_eq!(play.finish().unwrap_err().to_string(), "drain failed");
        worker.join().unwrap();
    }
}
