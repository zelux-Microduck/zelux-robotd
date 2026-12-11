//! The robot's voice. The agent owns the PCM device. Each effect is a cancellable
//! local audio stream, rendered and submitted on a worker outside the 50 Hz loop.
//! A new effect interrupts its predecessor. A held wheee can instead land by
//! releasing the loop and sending its end segment. Theremin and chorale writers
//! track published control parameters without blocking their producers.
use crate::audio_job::{AudioJob, open_wav};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};
use zelux_audio_client::Playback;

use sounds::{Personality, Stream};

use crate::intents::WheeeHold;

/// How long the blocking goodbye peck may hold up the power-off. The longest bank sound is
/// well under a second; this is a ceiling on a wedged PCM, not a playback budget.
const BLOCKING_PLAY_MAX: Duration = Duration::from_millis(1500);

/// Audio block the theremin writer renders at a time: 10 ms.
///
/// Short, because it bounds how stale the parameters can be by the time they are heard, and
/// the stream is deliberately indifferent to block size (`sounds::stream`) so this is a
/// latency choice and nothing else.
const SYNTH_BLOCK: usize = sounds::SR as usize / 100;

/// How far ahead of playback the theremin writer stays. An instrument's whole quality is
/// this number — see the module docs for why it is not the ride's 250 ms.
const SYNTH_LEAD_S: f64 = 0.03;

/// How loud one voice of an ensemble sings.
///
/// Under full scale, and not for headroom: **four ducks in a room sum acoustically.** The offline
/// preview divides its mix by the square root of the voice count for exactly this reason; on real
/// hardware nothing divides anything, so each duck has to arrive already knowing it is one of
/// several. A single duck singing alone is therefore a little quiet, which is the right way round —
/// the alternative was a quartet that saturated, which is what the first run on the robot sounded
/// like.
const CHORALE_LEVEL: f64 = 0.55;

/// Where the duck's own speaker gives up, hertz.
///
/// Measured by ear rather than from a datasheet: the chorale's 130 Hz bass line did not come
/// through the driver, and this is where it starts to. `sounds::Stream::set_speaker_rolloff` uses it
/// to carry a low note on harmonics the driver can make instead of a fundamental it cannot.
const SPEAKER_ROLLOFF_HZ: f64 = 300.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Ride {
    /// No ride. The PCM is free for one-shots.
    Off,
    /// The writer thread is streaming start → loop into an open pipe.
    Riding,
    /// The writer is on the end segment, or zeluxd is draining it. Reaped when the job
    /// exits; a fresh press supersedes it.
    Landing,
    /// The theremin holds the PCM: a writer thread is synthesizing from live parameters,
    /// and will keep doing so until the loop takes the instrument away.
    Theremin,
    /// The chorale holds the PCM: a writer thread is rendering one part of a score at whatever
    /// position the loop last published.
    Singing,
}

/// The theremin's parameters, as the control loop hands them to the writer thread.
///
/// Atomics rather than a channel: the loop must never block on audio, the writer must never
/// block the loop, and a parameter is a *level* — a writer that missed one update wants the
/// newest value, not a queue of every value it slept through.
#[derive(Debug)]
struct Live {
    /// Carrier frequency, hertz, as `f64` bits.
    hz: AtomicU64,
    /// 0 silent, 1 full, as `f64` bits. The note's key.
    level: AtomicU64,
    /// Mouth opening, 0..1, as `f64` bits — the same value the servo is being sent, so
    /// what is heard and what is seen are one gesture.
    open: AtomicU64,
    /// Cleared to tell the writer to fade out and let go of the pipe.
    playing: AtomicBool,
}

impl Live {
    fn new() -> Self {
        Self {
            hz: AtomicU64::new(0.0f64.to_bits()),
            level: AtomicU64::new(0.0f64.to_bits()),
            open: AtomicU64::new(0.0f64.to_bits()),
            playing: AtomicBool::new(true),
        }
    }

    /// Where in the score to sing, in beats, and whether to sing at all.
    ///
    /// The position is published rather than the audio being driven: the control loop knows where
    /// the ensemble is (from the conductor or the phase lock) and the writer thread knows how to
    /// turn a score position into samples. A duck whose audio stalls therefore resumes *in the
    /// right place* instead of a bar behind, because position is a function of time and not a
    /// count of samples played.
    fn set_position(&self, beats: f64, singing: bool) {
        self.hz.store(beats.to_bits(), Ordering::Relaxed);
        self.level.store(
            if singing { 1.0f64 } else { 0.0 }.to_bits(),
            Ordering::Relaxed,
        );
    }

    fn position(&self) -> (f64, bool) {
        (
            f64::from_bits(self.hz.load(Ordering::Relaxed)),
            f64::from_bits(self.level.load(Ordering::Relaxed)) > 0.5,
        )
    }

    fn set(&self, hz: f64, level: f64, open: f64) {
        self.hz.store(hz.to_bits(), Ordering::Relaxed);
        self.level.store(level.to_bits(), Ordering::Relaxed);
        self.open.store(open.to_bits(), Ordering::Relaxed);
    }

    fn read(&self) -> (f64, f64, f64) {
        (
            f64::from_bits(self.hz.load(Ordering::Relaxed)),
            f64::from_bits(self.level.load(Ordering::Relaxed)),
            f64::from_bits(self.open.load(Ordering::Relaxed)),
        )
    }
}

/// The player. Constructed once by the control loop; `None`-like when the bank is missing —
/// every play degrades to a debug line, so a robot without a generated bank (or a codec)
/// walks fine and stays quiet.
pub struct Sound {
    bank: PathBuf,
    socket: PathBuf,
    job: Option<AudioJob>,
    /// The wheee rider loops while this is true. Shared with the writer thread; clearing
    /// it while keeping the stream open is what makes the end segment play.
    wheee_held: Arc<AtomicBool>,
    /// What the ride is doing. Not a bool: a plain sound must not flip it, and "landing"
    /// (the end segment is being written) has to be told apart from both "riding" and
    /// "off", or the trigger restarts a ride that is still finishing.
    ride: Ride,
    /// Bank missing is logged once, not per press.
    warned_missing: bool,
    /// The live parameters of whatever the writer thread is rendering — a theremin's pitch, or a
    /// chorale's score position.
    live: Option<Arc<Live>>,
    /// The piece and part being sung, so a tick that asks for the same one does not restart the
    /// voice mid-phrase.
    singing: Option<(String, sounds::chorale::Part)>,
    /// Read at startup, before the control loop first requests pitch or a score.
    personality: Option<Personality>,
}

impl Sound {
    pub fn new(bank: PathBuf, socket: PathBuf) -> Self {
        let seed = std::fs::read_to_string(bank.join(".seed"))
            .ok()
            .and_then(|marker| marker.trim().split(':').next()?.parse::<u32>().ok())
            .or_else(|| sounds::hardware_seed().ok());
        let personality = seed.map(Personality::from_seed);
        Self {
            bank,
            socket,
            job: None,
            wheee_held: Arc::new(AtomicBool::new(false)),
            ride: Ride::Off,
            warned_missing: false,
            live: None,
            singing: None,
            personality,
        }
    }

    /// Random wav from the bank's `tag` directory — the prototype's nanos-based pick, which
    /// is exactly as random as a duck needs.
    fn pick(dir: &Path) -> Option<PathBuf> {
        let mut files: Vec<_> = std::fs::read_dir(dir)
            .ok()?
            .filter_map(|e| Some(e.ok()?.path()))
            .filter(|p| p.extension().is_some_and(|x| x == "wav"))
            .collect();
        if files.is_empty() {
            return None;
        }
        files.sort();
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.subsec_nanos() as usize)
            .unwrap_or(0);
        Some(files.swap_remove(nanos % files.len()))
    }

    /// Stop whatever is on the PCM, now. The ride's abrupt exit, and what every one-shot
    /// does to its predecessor.
    fn stop_playback(&mut self) {
        self.wheee_held.store(false, Ordering::Relaxed);
        // A theremin writer blocked in `write_all` on the stream
        // needs telling as well: clearing this is what gets it out of its loop, and the
        // `EPIPE` its next write returns is what gets it out if it was already inside one.
        if let Some(live) = self.live.take() {
            live.playing.store(false, Ordering::Relaxed);
        }
        self.singing = None;
        self.ride = Ride::Off;
        self.job = None;
    }

    /// The ride's *other* exit: let the writer out of its loop but leave the stream open, so
    /// it writes the end segment and the host drains it. The job stays here and
    /// is reaped by [`Self::reap_landing`] on a later tick.
    fn land_ride(&mut self) {
        self.wheee_held.store(false, Ordering::Relaxed);
        self.ride = Ride::Landing;
        if self.job.is_none() {
            // Nothing to land (the degraded path's one-shot already finished, or never
            // spawned): the PCM is free again straight away.
            self.ride = Ride::Off;
        }
    }

    /// Free the PCM once a landing ride has actually finished. Called per tick while
    /// landing, which is the only cadence available — nothing here waits.
    fn reap_landing(&mut self) {
        if self.job.as_ref().is_none_or(AudioJob::complete) {
            self.job = None;
            self.ride = Ride::Off;
        }
    }

    /// Play a voice-bank sound, cutting off any still-playing one. `blocking` waits for
    /// playback — used right before poweroff so the goodbye peck is heard.
    pub fn play(&mut self, tag: &str, blocking: bool) {
        // A ride reserves this producer for as long as it lasts. Cutting it for a
        // 200 ms chirp would restart the wheee from its start segment on every press of the
        // other trigger — and holding both triggers is the expected way to use them, since
        // either one opens the mouth. The one-shot is dropped, not queued: it is an event,
        // and an event that arrives during a ride is stale by the time the ride ends.
        //
        // The blocking goodbye peck is the exception, and the only one: it is the last
        // sound this process makes, so it takes the PCM off whatever holds it.
        if self.ride != Ride::Off && !blocking {
            tracing::debug!(tag, "sound skipped: the wheee ride has the PCM");
            return;
        }
        let deadline = Instant::now() + BLOCKING_PLAY_MAX;
        self.stop_playback();
        let dir = self.bank.join(tag);
        let job = AudioJob::start(self.socket.clone(), move || {
            let wav = Self::pick(&dir).ok_or_else(|| std::io::Error::other("no bank sound"))?;
            open_wav(&wav)
        });
        match job {
            Ok(job) if blocking => job.wait_until(deadline),
            Ok(job) => self.job = Some(job),
            Err(error) => tracing::debug!(%error, tag, "cannot start robot sound"),
        }
    }

    /// Take the PCM for a live theremin, if this robot has a voice to play it in.
    ///
    /// Idempotent: called on the rising edge, and safe to call again — an instrument already
    /// in hand is left playing rather than restarted, because restarting it would drop the
    /// note the player is in the middle of.
    pub fn theremin_start(&mut self) -> bool {
        if self.ride == Ride::Theremin && self.live.is_some() {
            return true;
        }
        let Some(personality) = self.personality else {
            if !self.warned_missing {
                self.warned_missing = true;
                tracing::warn!(
                    bank = %self.bank.display(),
                    "no voice seed — the theremin has no voice to play in \
                     (run `sounds ensure-bank`)"
                );
            }
            return false;
        };
        self.stop_playback();

        self.ride = Ride::Theremin;

        let live = Arc::new(Live::new());
        self.live = Some(live.clone());
        // The variant is fixed rather than picked per performance: an instrument that
        // re-rolled its own wobble rate every time it was picked up would be a different
        // instrument every time, which is the one kind of variety a duck does not want.
        let mut stream = Stream::wheee(&personality, 0);

        let job = self.start_stream(sounds::SR, move |out| {
            let bytes_per_sec = f64::from(sounds::SR) * 2.0;
            let t0 = Instant::now();
            let mut sent = 0usize;
            let mut block = vec![0.0f32; SYNTH_BLOCK];
            let mut bytes = Vec::with_capacity(SYNTH_BLOCK * 2);

            loop {
                let playing = live.playing.load(Ordering::Relaxed);
                let (hz, level, open) = live.read();
                // Letting go is a fade, not a cut: the level target goes to zero and the
                // stream is rendered until it has actually reached silence, which is the
                // difference between an instrument being put down and one being unplugged.
                stream.set(hz, if playing { level } else { 0.0 }, open);
                if !playing && stream.is_silent() {
                    return Ok(());
                }

                stream.block(&mut block);
                bytes.clear();
                for sample in &block {
                    let scaled = (sample * 32767.0).clamp(-32768.0, 32767.0) as i16;
                    bytes.extend_from_slice(&scaled.to_le_bytes());
                }

                // Stay just behind playback. Without this the socket could accept every
                // block the moment it is rendered and the instrument would run at the
                // speed of the CPU rather than of the sound card.
                let ahead = sent as f64 / bytes_per_sec - t0.elapsed().as_secs_f64();
                if ahead > SYNTH_LEAD_S {
                    std::thread::sleep(Duration::from_secs_f64(ahead - SYNTH_LEAD_S));
                }
                sent += bytes.len();
                out.send(&bytes)?;
            }
        });
        if !job {
            tracing::warn!("cannot spawn the theremin writer");
            self.stop_playback();
            return false;
        }
        tracing::warn!(
            seed = personality.seed,
            "theremin: the PCM is an instrument"
        );
        true
    }

    /// Take the PCM to sing one part of a score, at whatever position the loop publishes.
    ///
    /// Idempotent for the same piece and part: called on every tick while a chorale runs, and a
    /// second call does not restart the voice. A *different* part does restart it, which is what
    /// happens when a duck is reseated between pieces.
    pub fn sing_start(
        &mut self,
        score: &sounds::chorale::Score,
        part: sounds::chorale::Part,
    ) -> bool {
        if self.ride == Ride::Singing
            && self.singing.as_ref() == Some(&(score.name.clone(), part))
            && self.live.is_some()
        {
            return true;
        }
        let Some(personality) = self.personality else {
            if !self.warned_missing {
                self.warned_missing = true;
                tracing::warn!(
                    bank = %self.bank.display(),
                    "no voice seed — this robot cannot sing (run `sounds ensure-bank`)"
                );
            }
            return false;
        };
        self.stop_playback();
        self.ride = Ride::Singing;
        self.singing = Some((score.name.clone(), part));

        let live = Arc::new(Live::new());
        self.live = Some(live.clone());
        // The part, flattened once: the writer must not walk a score on the audio thread.
        let line: Vec<sounds::chorale::Note> = score.line(part).copied().collect();
        let beat_s = score.beat_s();
        let seat = sounds::chorale::seat_for(&personality, part);
        let detune = 2.0f64.powf(seat.detune_cents / 1200.0);
        let mut voice = Stream::choral(&personality, part as u32);
        // The duck's own speaker, not a full-range one: a bass line's fundamental is not quiet
        // here, it is absent, so the note is carried by harmonics the driver can actually make.
        voice.set_speaker_rolloff(Some(SPEAKER_ROLLOFF_HZ));

        let job = self.start_stream(sounds::SR, move |out| {
            let bytes_per_sec = f64::from(sounds::SR) * 2.0;
            let t0 = Instant::now();
            let mut sent = 0usize;
            let mut block = vec![0.0f32; SYNTH_BLOCK];
            let mut bytes = Vec::with_capacity(SYNTH_BLOCK * 2);

            loop {
                let playing = live.playing.load(Ordering::Relaxed);
                let (beats, singing) = live.position();
                // Where the playhead is for *this* duck: the ensemble's position, offset by the
                // few milliseconds of onset spread that make a choir a choir.
                let at = beats * beat_s - seat.onset_offset_s;
                let note = line
                    .iter()
                    .find(|note| at >= note.start_beat * beat_s && at < note.end_beat() * beat_s);
                match note.filter(|_| playing && singing) {
                    Some(note) => {
                        // Release a little early so a change of chord re-articulates rather
                        // than sliding, exactly as the offline render does.
                        let sustain = note.beats * beat_s * 0.92;
                        let held = at - note.start_beat * beat_s < sustain;
                        voice.set_formant_shift(note.vowel.formant_shift());
                        voice.set(
                            sounds::chorale::midi_hz(f64::from(note.midi)) * detune,
                            if held {
                                note.level * note.vowel.level_scale() * CHORALE_LEVEL
                            } else {
                                0.0
                            },
                            note.vowel.open(),
                        );
                    }
                    // Between notes, or asked to stop: silence at the pitch it was on, which is
                    // a release rather than a slide out of the chord.
                    None => voice.set_level(0.0),
                }
                if !playing && voice.is_silent() {
                    return Ok(());
                }

                voice.block(&mut block);
                bytes.clear();
                for sample in &block {
                    let scaled = (sample * 32767.0).clamp(-32768.0, 32767.0) as i16;
                    bytes.extend_from_slice(&scaled.to_le_bytes());
                }
                let ahead = sent as f64 / bytes_per_sec - t0.elapsed().as_secs_f64();
                if ahead > SYNTH_LEAD_S {
                    std::thread::sleep(Duration::from_secs_f64(ahead - SYNTH_LEAD_S));
                }
                sent += bytes.len();
                out.send(&bytes)?;
            }
        });
        if !job {
            tracing::warn!("cannot spawn the chorale writer");
            self.stop_playback();
            return false;
        }
        tracing::warn!(part = part.as_str(), piece = %score.name, "chorale: singing");
        true
    }

    /// Where in the score to sing. Cheap enough for every tick.
    pub fn sing_at(&self, beats: f64, singing: bool) {
        if let Some(live) = self.live.as_ref() {
            live.set_position(beats, singing);
        }
    }

    /// Stop singing: fade out and let the PCM go.
    pub fn sing_stop(&mut self) {
        if self.ride != Ride::Singing {
            return;
        }
        if let Some(live) = self.live.take() {
            live.playing.store(false, Ordering::Relaxed);
        }
        self.singing = None;
        self.ride = Ride::Landing;
    }

    /// The note a 0..1 closeness plays in this robot's voice, hertz.
    ///
    /// The mapping lives with the voice (`sounds::stream::hz_at`) rather than in the
    /// theremin, because it is a fact about *this duck's register*: a low duck plays low,
    /// and the playable span is the one its own joy-ride recipe uses.
    pub fn theremin_hz_at(&mut self, closeness: f64) -> Option<f64> {
        let personality = self.personality?;
        Some(sounds::stream::hz_at(&personality, closeness))
    }

    fn start_stream(
        &mut self,
        rate: u32,
        produce: impl FnOnce(&mut Playback) -> std::io::Result<()> + Send + 'static,
    ) -> bool {
        match AudioJob::start(self.socket.clone(), move || Ok((rate, 1, produce))) {
            Ok(job) => {
                self.job = Some(job);
                true
            }
            Err(error) => {
                tracing::debug!(%error, "cannot start audio stream");
                false
            }
        }
    }

    /// Hand the writer the parameters it should be rendering. Cheap enough for every tick.
    ///
    /// Silently ignored when no instrument is in hand, so the loop can call it
    /// unconditionally rather than mirroring this module's state.
    pub fn theremin_set(&self, hz: f64, level: f64, open: f64) {
        if let Some(live) = self.live.as_ref() {
            live.set(hz, level, open);
        }
    }

    /// Put the instrument down: fade the note out, then let the PCM go.
    ///
    /// The writer owns the fade, so this returns at once and the job is reaped on a later
    /// tick by [`Self::theremin_settle`] — the loop has no time to wait for audio.
    ///
    pub fn theremin_stop(&mut self) {
        if self.ride != Ride::Theremin {
            return;
        }
        if let Some(live) = self.live.take() {
            live.playing.store(false, Ordering::Relaxed);
        }
        self.ride = Ride::Landing;
    }

    /// Reap a faded-out instrument, freeing the PCM for one-shots again.
    ///
    /// Called once per tick, which is the only cadence available: the fade happens in the
    /// writer thread and the loop cannot wait for it. Until this reaps, the PCM is still
    /// held — which is correct, and is why a quack right after letting go is dropped rather
    /// than talking over the tail of the note.
    pub fn theremin_settle(&mut self) {
        if self.ride == Ride::Landing && self.live.is_none() {
            self.reap_landing();
        }
    }

    /// This robot's voice, for anyone that needs its register or its seed — the chorale casts from
    /// the first and identifies itself with a byte of the second.
    pub fn personality(&self) -> Option<Personality> {
        self.personality
    }

    /// The ride, level-driven: the loop calls this every tick with what the wheee hold
    /// currently says. The rising edge starts it; the two ways of stopping are different
    /// sounds, which is the whole point of [`WheeeHold`] carrying three states.
    pub fn wheee(&mut self, hold: WheeeHold) {
        // The theremin is played *with* the trigger held in practice (the same hand is on
        // the pad), and a ride restarting under a theremin would be an instrument that
        // stops whenever the player touches anything. The instrument keeps the PCM until
        // the loop takes it away; the trigger is simply inaudible while it does.
        if matches!(self.ride, Ride::Theremin | Ride::Singing) {
            return;
        }
        match hold {
            // A press during a landing ride supersedes it — `start_wheee` takes the PCM.
            WheeeHold::Held if self.ride != Ride::Riding => self.start_wheee(),
            WheeeHold::Held => {}
            // The client said "released": cut it, as the prototype does.
            WheeeHold::Released if self.ride != Ride::Off => self.stop_playback(),
            // The hold went stale — the client stopped re-notifying, or stopped existing.
            // Land the ride rather than chopping it: nobody asked for a cut.
            WheeeHold::Decayed if self.ride == Ride::Riding => self.land_ride(),
            WheeeHold::Decayed if self.ride == Ride::Landing => self.reap_landing(),
            WheeeHold::Released | WheeeHold::Decayed => {}
        }
    }

    /// Latch even an incomplete legacy bank: holding the trigger must start at most one job.
    fn start_wheee(&mut self) {
        self.stop_playback();
        let held = Arc::new(AtomicBool::new(true));
        self.wheee_held = held.clone();
        self.ride = Ride::Riding;
        let dir = self.bank.join("wheee");
        type Writer = Box<dyn FnOnce(&mut Playback) -> std::io::Result<()>>;
        match AudioJob::start(
            self.socket.clone(),
            move || -> std::io::Result<(_, _, Writer)> {
                let Some(parts) = wheee_parts(&dir) else {
                    let wav =
                        Self::pick(&dir).ok_or_else(|| std::io::Error::other("no wheee bank"))?;
                    let (rate, channels, write) = open_wav(&wav)?;
                    return Ok((rate, channels, Box::new(write)));
                };
                Ok((
                    parts.rate,
                    1,
                    Box::new(move |out| {
                        const CHUNK: usize = 8192;
                        let bytes_per_sec = f64::from(parts.rate) * 2.0;
                        let t0 = Instant::now();
                        let mut sent = 0usize;
                        let mut send = |chunk: &[u8]| -> std::io::Result<()> {
                            let ahead = sent as f64 / bytes_per_sec - t0.elapsed().as_secs_f64();
                            if ahead > 0.25 {
                                std::thread::sleep(Duration::from_secs_f64(ahead - 0.25));
                            }
                            sent += chunk.len();
                            out.send(chunk)
                        };
                        for chunk in parts.start.chunks(CHUNK) {
                            send(chunk)?;
                        }
                        while held.load(Ordering::Relaxed) {
                            for chunk in parts.looping.chunks(CHUNK) {
                                send(chunk)?;
                            }
                        }
                        // Out of the loop with the stream still open: the hold decayed and
                        // `land_ride` cleared the flag without killing us. Play the ride out.
                        for chunk in parts.end.chunks(CHUNK) {
                            send(chunk)?;
                        }
                        Ok(())
                    }),
                ))
            },
        ) {
            Ok(job) => self.job = Some(job),
            Err(error) => tracing::debug!(%error, "cannot start wheee writer"),
        }
    }
}

struct WheeeParts {
    rate: u32,
    start: Vec<u8>,
    looping: Vec<u8>,
    end: Vec<u8>,
}

fn wheee_parts(dir: &Path) -> Option<WheeeParts> {
    let mut letters: Vec<String> = std::fs::read_dir(dir)
        .ok()?
        .filter_map(|entry| {
            let name = entry.ok()?.file_name().into_string().ok()?;
            Some(
                name.strip_prefix("wheee_start_")?
                    .strip_suffix(".wav")?
                    .to_owned(),
            )
        })
        .collect();
    if letters.is_empty() {
        return None;
    }
    letters.sort();
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.subsec_nanos() as usize)
        .unwrap_or(0);
    let letter = letters.swap_remove(nanos % letters.len());
    let seg = |name: &str| read_wav_pcm(&dir.join(format!("wheee_{name}_{letter}.wav")));
    let (rate, start) = seg("start")?;
    let (loop_rate, looping) = seg("loop")?;
    let (end_rate, end) = seg("end")?;
    (rate == loop_rate && rate == end_rate && !looping.is_empty()).then_some(WheeeParts {
        rate,
        start,
        looping,
        end,
    })
}

/// The three generated segments share the mono S16_LE format.
fn read_wav_pcm(path: &Path) -> Option<(u32, Vec<u8>)> {
    let mut wav = hound::WavReader::open(path).ok()?;
    let spec = wav.spec();
    if (spec.channels, spec.bits_per_sample, spec.sample_format)
        != (1, 16, hound::SampleFormat::Int)
    {
        return None;
    }
    let mut pcm = Vec::new();
    for sample in wav.samples::<i16>() {
        pcm.extend_from_slice(&sample.ok()?.to_le_bytes());
    }
    Some((spec.sample_rate, pcm))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_wedged_agent_cannot_hold_up_poweroff_or_the_normal_tick() {
        use std::io::{BufRead, BufReader, Read};
        use std::os::unix::net::UnixListener;
        use std::sync::mpsc;

        let dir = tempfile::tempdir().unwrap();
        let bank = dir.path().join("bank");
        let tag = bank.join("chirp");
        std::fs::create_dir_all(&tag).unwrap();
        sounds::to_wav(&[0.5; 32], &tag.join("one.wav")).unwrap();
        let socket = dir.path().join("audio.sock");
        let listener = UnixListener::bind(&socket).unwrap();
        let (handshake, in_progress) = mpsc::channel();
        let fake = std::thread::spawn(move || {
            for _ in 0..2 {
                let (mut stream, _) = listener.accept().unwrap();
                stream
                    .set_read_timeout(Some(Duration::from_secs(3)))
                    .unwrap();
                let mut header = String::new();
                BufReader::new(&stream).read_line(&mut header).unwrap();
                assert!(header.contains("play"));
                handshake.send(()).unwrap();
                // Withhold acknowledgement. Cancellation, including the goodbye
                // deadline, must close the connection without sending any PCM.
                assert_eq!(stream.read(&mut [0]).unwrap(), 0);
            }
        });
        let mut sound = Sound::new(bank, socket);
        let start = Instant::now();
        sound.play("chirp", false);
        assert!(start.elapsed() < Duration::from_millis(250));
        in_progress.recv_timeout(Duration::from_secs(2)).unwrap();

        let goodbye = Instant::now();
        sound.play("chirp", true);
        assert!(goodbye.elapsed() >= BLOCKING_PLAY_MAX);
        assert!(goodbye.elapsed() < BLOCKING_PLAY_MAX + Duration::from_millis(350));
        in_progress.recv_timeout(Duration::from_secs(1)).unwrap();
        fake.join().unwrap();
    }

    /// The segment loader must read back what the `sounds` crate writes — the two halves of the
    /// wheee pipeline meet at this file format.
    #[test]
    fn read_wav_pcm_reads_what_sounds_writes() {
        let dir = std::env::temp_dir().join(format!("sound-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("t.wav");
        let buf: Vec<f32> = (0..480).map(|i| (i as f32 / 480.0).sin()).collect();
        sounds::to_wav(&buf, &path).unwrap();

        let (rate, pcm) = read_wav_pcm(&path).expect("wav must parse");
        assert_eq!(rate, sounds::SR);
        assert_eq!(pcm.len(), 480 * 2, "S16LE mono payload");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// A missing bank must degrade to silence, not errors — robots without a codec walk on.
    #[test]
    fn a_missing_bank_is_silent_not_fatal() {
        let mut sound = Sound::new(PathBuf::from("/nonexistent/bank"), "default".into());
        sound.play("chirp", false);
        sound.wheee(WheeeHold::Held);
        sound.wheee(WheeeHold::Released);
        assert!(sound.job.is_none());
        assert_eq!(sound.ride, Ride::Off);
    }

    /// A bank whose `wheee/` holds no triads (a half-rendered `ensure-bank`, or a bank from
    /// before the wheee was segmented) must latch the ride on the fallback. Without the
    /// latch the trigger re-enters `start_wheee` every 20 ms for as long as it is held —
    /// a `read_dir` and a worker launch, fifty times a second, silently.
    #[test]
    fn a_bank_without_wheee_triads_latches_instead_of_respawning() {
        let dir = std::env::temp_dir().join(format!("sound-triads-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("wheee")).unwrap();
        let mut sound = Sound::new(dir.clone(), "null".into());

        sound.wheee(WheeeHold::Held);
        assert_eq!(sound.ride, Ride::Riding, "the fallback must latch");
        sound.wheee(WheeeHold::Held);
        assert_eq!(sound.ride, Ride::Riding, "a held trigger must not re-enter");
        sound.wheee(WheeeHold::Released);
        assert_eq!(sound.ride, Ride::Off);
        std::fs::remove_dir_all(&dir).ok();
    }

    /// The two exits are different sounds, and only one of them plays `wheee_end_*`: a
    /// client that says "released" gets the cut, a hold that goes stale gets the landing.
    /// Both must end at `Off` — a ride that cannot leave `Landing` blocks every one-shot.
    #[test]
    fn a_decayed_hold_lands_and_a_release_cuts() {
        let dir = std::env::temp_dir().join(format!("sound-exits-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("wheee")).unwrap();
        let mut sound = Sound::new(dir.clone(), "null".into());

        // The empty bank worker discovers the missing file off the control tick.
        sound.wheee(WheeeHold::Held);
        sound.wheee(WheeeHold::Decayed);
        let deadline = Instant::now() + Duration::from_secs(2);
        while sound.ride == Ride::Landing && Instant::now() < deadline {
            sound.wheee(WheeeHold::Decayed);
            std::thread::yield_now();
        }
        assert_eq!(sound.ride, Ride::Off);

        // Release: cut, straight to Off, and the writer's loop flag is down either way.
        sound.wheee(WheeeHold::Held);
        sound.wheee(WheeeHold::Released);
        assert_eq!(sound.ride, Ride::Off);
        assert!(!sound.wheee_held.load(Ordering::Relaxed));
        std::fs::remove_dir_all(&dir).ok();
    }
}
