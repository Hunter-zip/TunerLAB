//! Thin `cpal` wrapper: opens the default output device and runs the synthesizer in its
//! callback.
//!
//! The callback never blocks: continuous parameters are published in a lock-free
//! latest-value cell, notes wait in a bounded queue drained with `try_lock`, and the clock
//! and health counters are atomics. The synthesizer renders a bounded amount of work into
//! a fixed buffer.

use std::collections::VecDeque;
use std::sync::atomic::{
    AtomicBool, AtomicU32, AtomicU64,
    Ordering::{AcqRel, Acquire, Relaxed, Release},
};
use std::sync::{Arc, Mutex};

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{BufferSize, ErrorKind, FromSample, SampleFormat, SizedSample, StreamConfig};

use super::synth::{Command, Note, Params, Synth};

/// Notes kept pending for the audio callback. At 5× speed a stalled 150 ms frame produces
/// roughly 170 pulses on a 4-cylinder at 6800 rpm (about 400 on a V8 at 8000 rpm), so 1024
/// leaves headroom. When full, the oldest pending note is overwritten (coalesced away) and
/// counted in [`Health`].
pub const NOTE_QUEUE: usize = 1024;
/// Output periods per second requested when the driver's own buffer size is refused: 20 ms.
/// The driver default comes first: a forced short buffer underruns (audible dropouts) on
/// busy machines and on many Windows devices.
const PERIODS_PER_S: u32 = 50;
/// Samples rendered at once inside the callback.
const CHUNK: usize = 512;

/// Health of the audio output as seen by the UI thread.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Health {
    /// The stream is running (no fatal error reported).
    pub alive: bool,
    /// Pending notes dropped because the queue was full when a newer note arrived.
    pub notes_overwritten: u64,
}

/// Latest operating point, written by the UI thread and read by the callback without locks.
///
/// `seq` is odd while a write is in progress and even when the fields are consistent; the
/// callback ignores odd or changed values and picks up the newest complete snapshot on its
/// next run. Parameters are a latest-value signal, so an older snapshot is never needed.
#[derive(Debug, Default)]
struct ParamsCell {
    seq: AtomicU64,
    rpm: AtomicU32,
    throttle: AtomicU32,
    air_flow_g_s: AtomicU32,
    turbo_rpm: AtomicU32,
    boost_kpa: AtomicU32,
    gain: AtomicU32,
    /// Cylinders in bits 0..8, cranking flag in bit 8.
    flags: AtomicU32,
}

impl ParamsCell {
    fn store(&self, p: Params) {
        // AcqRel keeps the odd sequence tag from being reordered after the field writes on
        // weakly ordered targets (ARM64); the Release below publishes the completed snapshot.
        self.seq.fetch_add(1, AcqRel);
        self.rpm.store(p.rpm.to_bits(), Relaxed);
        self.throttle.store(p.throttle.to_bits(), Relaxed);
        self.air_flow_g_s.store(p.air_flow_g_s.to_bits(), Relaxed);
        self.turbo_rpm.store(p.turbo_rpm.to_bits(), Relaxed);
        self.boost_kpa.store(p.boost_kpa.to_bits(), Relaxed);
        self.gain.store(p.gain.to_bits(), Relaxed);
        let flags = u32::from(p.cylinders) | (u32::from(p.cranking) << 8);
        self.flags.store(flags, Relaxed);
        self.seq.fetch_add(1, Release);
    }

    /// Returns the newest snapshot if it differs from `last` (the caller's sequence number).
    fn load(&self, last: &mut u64) -> Option<Params> {
        let seq = self.seq.load(Acquire);
        if seq & 1 != 0 || seq == *last {
            return None;
        }
        let flags = self.flags.load(Relaxed);
        let params = Params {
            rpm: f32::from_bits(self.rpm.load(Relaxed)),
            throttle: f32::from_bits(self.throttle.load(Relaxed)),
            air_flow_g_s: f32::from_bits(self.air_flow_g_s.load(Relaxed)),
            turbo_rpm: f32::from_bits(self.turbo_rpm.load(Relaxed)),
            boost_kpa: f32::from_bits(self.boost_kpa.load(Relaxed)),
            cylinders: (flags & 0xff) as u8,
            cranking: flags & 0x100 != 0,
            gain: f32::from_bits(self.gain.load(Relaxed)),
        };
        if self.seq.load(Acquire) != seq {
            return None;
        }
        *last = seq;
        Some(params)
    }
}

/// Bounded pending-note queue shared by the UI thread and the audio callback.
#[derive(Debug, Default)]
struct NoteQueue {
    pending: Mutex<VecDeque<Note>>,
    overflow: AtomicU64,
}

impl NoteQueue {
    /// Adds a note; when the queue is full the oldest pending note is coalesced away.
    fn push(&self, note: Note) {
        let mut pending = self.pending.lock().unwrap_or_else(|e| e.into_inner());
        if pending.len() >= NOTE_QUEUE {
            pending.pop_front();
            self.overflow.fetch_add(1, Relaxed);
        }
        pending.push_back(note);
    }

    /// Drains pending notes without waiting for the UI thread (the callback never blocks).
    fn drain(&self, mut apply: impl FnMut(Note)) {
        let Ok(mut pending) = self.pending.try_lock() else {
            return;
        };
        for note in pending.drain(..) {
            apply(note);
        }
    }

    fn overflow(&self) -> u64 {
        self.overflow.load(Relaxed)
    }
}

/// State the callback shares with the UI thread.
#[derive(Debug, Default)]
struct Shared {
    /// Samples rendered so far.
    clock: AtomicU64,
    /// Frames of the last callback.
    period: AtomicU32,
    /// The stream reported a fatal error.
    failed: AtomicBool,
    /// Latest continuous parameters (never dropped).
    params: ParamsCell,
    /// Pending combustion notes (newest kept when the queue is full).
    notes: NoteQueue,
}

impl Shared {
    fn submit(&self, command: Command) {
        match command {
            Command::Note(note) => self.notes.push(note),
            Command::Params(params) => self.params.store(params),
        }
    }

    fn health(&self) -> Health {
        Health {
            alive: !self.failed.load(Relaxed),
            notes_overwritten: self.notes.overflow(),
        }
    }
}

/// A running output stream.
pub struct Output {
    _stream: cpal::Stream,
    shared: Arc<Shared>,
    sample_rate: u32,
}

impl Output {
    /// Opens the default output device, or `None` when there is none or it refuses every
    /// configuration tried.
    pub fn open() -> Option<Self> {
        let device = cpal::default_host().default_output_device()?;
        let supported = device.default_output_config().ok()?;
        let format = supported.sample_format();
        let mut config = supported.config();
        let wanted = (config.sample_rate / PERIODS_PER_S).max(64);
        let fixed = match supported.buffer_size() {
            cpal::SupportedBufferSize::Range { min, max } if min <= max => {
                Some(BufferSize::Fixed(wanted.clamp(*min, *max)))
            }
            _ => None,
        };
        for buffer in [BufferSize::Default].into_iter().chain(fixed) {
            config.buffer_size = buffer;
            let built = match format {
                SampleFormat::F32 => build::<f32>(&device, &config),
                SampleFormat::I16 => build::<i16>(&device, &config),
                SampleFormat::U16 => build::<u16>(&device, &config),
                SampleFormat::I32 => build::<i32>(&device, &config),
                _ => None,
            };
            if built.is_some() {
                return built;
            }
        }
        None
    }

    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    /// Samples the callback has rendered so far.
    pub fn clock(&self) -> u64 {
        self.shared.clock.load(Relaxed)
    }

    /// Length of the last callback period \[s\] (zero before the first one).
    pub fn period_s(&self) -> f64 {
        f64::from(self.shared.period.load(Relaxed)) / f64::from(self.sample_rate.max(1))
    }

    /// The stream is running (no fatal error reported).
    pub fn is_alive(&self) -> bool {
        self.health().alive
    }

    /// Stream state and note-queue overflow count.
    pub fn health(&self) -> Health {
        self.shared.health()
    }

    /// Publishes a command without waiting: parameters replace the previous snapshot and
    /// notes go to the bounded pending queue, where overflow is counted in [`Health`].
    pub fn send(&self, command: Command) {
        self.shared.submit(command);
    }
}

fn build<T>(device: &cpal::Device, config: &StreamConfig) -> Option<Output>
where
    T: SizedSample + FromSample<f32>,
{
    let shared = Arc::new(Shared::default());
    let mut synth = Synth::new(config.sample_rate as f32);
    let channels = usize::from(config.channels.max(1));
    let mut mono = [0.0_f32; CHUNK];
    let mut applied_params = 0u64;
    let callback_shared = Arc::clone(&shared);
    let data = move |data: &mut [T], _: &cpal::OutputCallbackInfo| {
        if let Some(params) = callback_shared.params.load(&mut applied_params) {
            synth.apply(Command::Params(params));
        }
        callback_shared
            .notes
            .drain(|note| synth.apply(Command::Note(note)));
        for chunk in data.chunks_mut(channels * CHUNK) {
            let frames = chunk.len() / channels;
            synth.render(&mut mono[..frames]);
            for (frame, &s) in chunk.chunks_mut(channels).zip(&mono[..frames]) {
                let v = T::from_sample(s);
                frame.fill(v);
            }
        }
        callback_shared.clock.store(synth.clock(), Relaxed);
        let period = u32::try_from(data.len() / channels).unwrap_or(u32::MAX);
        callback_shared.period.store(period, Relaxed);
    };
    let error_shared = Arc::clone(&shared);
    let error = move |err: cpal::Error| match err.kind() {
        // Recoverable: the stream keeps running.
        ErrorKind::Xrun | ErrorKind::DeviceChanged | ErrorKind::RealtimeDenied => {}
        _ => {
            // Report once; the UI then shows sound as unavailable.
            if !error_shared.failed.swap(true, Relaxed) {
                eprintln!("TunerLAB: audio output stopped: {err}");
            }
        }
    };
    let stream = device
        .build_output_stream(*config, data, error, None)
        .ok()?;
    stream.play().ok()?;
    Some(Output {
        _stream: stream,
        shared,
        sample_rate: config.sample_rate,
    })
}

#[cfg(test)]
mod tests {
    use super::super::synth::Sound;
    use super::*;

    fn pulse(at: u64) -> Command {
        Command::Note(Note {
            at,
            sound: Sound::Pulse {
                amp: 0.5,
                rpm: 3000.0,
            },
        })
    }

    fn params(rpm: f32) -> Command {
        Command::Params(Params {
            rpm,
            gain: 0.5,
            ..Params::default()
        })
    }

    #[test]
    fn latest_params_are_never_dropped_by_a_full_note_queue() {
        let shared = Shared::default();
        for at in 0..(NOTE_QUEUE as u64 + 25) {
            shared.submit(pulse(at));
        }
        for rpm in [1000.0, 2500.0, 6800.0] {
            shared.submit(params(rpm));
        }
        assert_eq!(shared.health().notes_overwritten, 25);
        let mut applied = 0;
        let p = shared.params.load(&mut applied).expect("latest params");
        assert_eq!(p.rpm, 6800.0);
        assert_eq!(p.gain, 0.5);
        assert!(
            shared.params.load(&mut applied).is_none(),
            "params stay latest-value"
        );
    }

    #[test]
    fn full_note_queue_keeps_newest_and_counts_overflow_in_health() {
        let shared = Shared::default();
        for at in 0..(NOTE_QUEUE as u64 + 10) {
            shared.submit(pulse(at));
        }
        let health = shared.health();
        assert!(health.alive);
        assert_eq!(health.notes_overwritten, 10);
        let mut drained = Vec::new();
        shared.notes.drain(|note| drained.push(note));
        assert_eq!(drained.len(), NOTE_QUEUE);
        assert_eq!(
            drained.first().unwrap().at,
            10,
            "oldest notes coalesced away"
        );
        assert_eq!(
            drained.last().unwrap().at,
            NOTE_QUEUE as u64 + 9,
            "newest note kept"
        );
        // A drained queue accepts new notes normally.
        shared.submit(pulse(99));
        let mut again = Vec::new();
        shared.notes.drain(|note| again.push(note));
        assert_eq!(again.len(), 1);
        assert_eq!(again[0].at, 99);
    }

    #[test]
    fn params_cell_publishes_complete_snapshots() {
        let cell = ParamsCell::default();
        let mut applied = 0;
        assert!(cell.load(&mut applied).is_none());
        cell.store(Params {
            rpm: 4000.0,
            cylinders: 6,
            cranking: true,
            gain: 0.25,
            ..Params::default()
        });
        let p = cell.load(&mut applied).expect("stored params");
        assert_eq!(p.rpm, 4000.0);
        assert_eq!(p.cylinders, 6);
        assert!(p.cranking);
        assert_eq!(p.gain, 0.25);
        assert!(cell.load(&mut applied).is_none());
    }
}
