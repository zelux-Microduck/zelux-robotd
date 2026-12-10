//! A cancellable robot sound. All IPC, WAV reads and drain acknowledgements run off the tick.

use std::io;
use std::net::Shutdown;
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, mpsc};
use std::time::Instant;
use zelux_audio_client::Playback;

#[derive(Default)]
struct Cancel {
    stopped: bool,
    socket: Option<UnixStream>,
}

pub(super) struct AudioJob {
    cancel: Arc<Mutex<Cancel>>,
    done: mpsc::Receiver<()>,
}

impl AudioJob {
    /// A file supplies its own rate and channel count. A live generator already knows them.
    pub(super) fn start<F, S>(socket: PathBuf, prepare: F) -> io::Result<Self>
    where
        F: FnOnce() -> io::Result<(u32, u16, S)> + Send + 'static,
        S: FnOnce(&mut Playback) -> io::Result<()>,
    {
        let cancel = Arc::new(Mutex::new(Cancel::default()));
        let shared = cancel.clone();
        let (tx, done) = mpsc::channel();
        std::thread::Builder::new()
            .name("robot-sound".into())
            .spawn(move || {
                let run = || -> io::Result<()> {
                    if shared.lock().unwrap().stopped {
                        return Ok(());
                    }
                    let (rate, channels, produce) = prepare()?;
                    let mut stream =
                        Playback::open_interruptible(&socket, rate, channels, |stream| {
                            let handle = stream.try_clone()?;
                            let mut state = shared.lock().unwrap();
                            if state.stopped {
                                return Err(io::Error::new(
                                    io::ErrorKind::Interrupted,
                                    "audio cancelled",
                                ));
                            }
                            state.socket = Some(handle);
                            Ok(())
                        })?;
                    produce(&mut stream)?;
                    stream.finish()
                };
                if let Err(error) = run() {
                    tracing::debug!(%error, "robot sound unavailable");
                }
                shared.lock().unwrap().socket = None;
                let _ = tx.send(());
            })?;
        Ok(Self { cancel, done })
    }

    pub(super) fn complete(&self) -> bool {
        !matches!(self.done.try_recv(), Err(mpsc::TryRecvError::Empty))
    }

    pub(super) fn wait_until(self, deadline: Instant) {
        let _ = self
            .done
            .recv_timeout(deadline.saturating_duration_since(Instant::now()));
    }
}

impl Drop for AudioJob {
    fn drop(&mut self) {
        let mut state = self.cancel.lock().unwrap();
        state.stopped = true;
        if let Some(socket) = state.socket.take() {
            let _ = socket.shutdown(Shutdown::Both);
        }
    }
}

/// Stream an operator-supplied PCM or float WAV as S16_LE. Reading and conversion are
/// bounded by the chunk size and stereo stays stereo.
pub(super) fn open_wav(
    path: &Path,
) -> io::Result<(
    u32,
    u16,
    impl FnOnce(&mut Playback) -> io::Result<()> + use<>,
)> {
    let mut reader = hound::WavReader::open(path).map_err(io::Error::other)?;
    let spec = reader.spec();
    let produce = move |out: &mut Playback| {
        let mut block = Vec::with_capacity(8192);
        let mut push = |v: i16| -> io::Result<()> {
            block.extend_from_slice(&v.to_le_bytes());
            if block.len() == 8192 {
                out.send(&block)?;
                block.clear();
            }
            Ok(())
        };
        match spec.sample_format {
            hound::SampleFormat::Float => {
                for sample in reader.samples::<f32>() {
                    push((sample.map_err(io::Error::other)? * 32768.0) as i16)?;
                }
            }
            hound::SampleFormat::Int => {
                for sample in reader.samples::<i32>() {
                    let sample = sample.map_err(io::Error::other)?;
                    let scaled = if spec.bits_per_sample > 16 {
                        sample >> (spec.bits_per_sample - 16)
                    } else {
                        sample << (16 - spec.bits_per_sample)
                    };
                    push(scaled as i16)?;
                }
            }
        }
        out.send(&block)
    };
    Ok((spec.sample_rate, spec.channels, produce))
}
