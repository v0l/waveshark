//! Pulse-train vocabulary.
//!
//! These types live in `common` rather than `dsp` because they are carried on
//! graph edges, and the graph must not depend on the DSP implementation that
//! happens to produce them. The detector lives in `dsp`; the shape of what it
//! emits belongs to everybody.

use crate::{C32, Decoded};

/// One mark/gap pair, in microseconds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pulse {
    /// Carrier present, in microseconds.
    pub mark: u32,
    /// Carrier absent, in microseconds. The final gap of a package is the
    /// timeout that ended it and carries no information.
    pub gap: u32,
}

/// A complete burst: the pulses between two long silences.
///
/// One of the two kinds of evidence a packet carries, the other being
/// [`Frame`]. A detector produces this, a slicer reads it, and it travels on
/// [`crate::PacketBody::Pulses`] with the level and the frequency it was
/// measured at rather than having those copied onto the packet around it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Package {
    pub pulses: Vec<Pulse>,
    /// Estimated SNR of the burst, in dB.
    pub snr_db: f32,
    /// Received level in dB, referenced to a full scale sample *at the
    /// detector's input*.
    ///
    /// Worth having next to the SNR rather than instead of it: a strong packet
    /// in a noisy channel and a weak one in a quiet channel can share an SNR,
    /// and only the level tells them apart or says the front end is clipping.
    ///
    /// Not calibrated to the antenna, and not quite calibrated to the ADC
    /// either: every filter between the two has gain, so a very strong signal
    /// reads a little above zero rather than pinning at it. Measured on the
    /// Fine Offset capture through a channelizer it comes out at +1 dB. It is
    /// a comparable number between packets on one receiver, which is what it
    /// is for, and not a field strength.
    pub rssi_dbfs: f32,
    /// Sample index where the burst started, for correlating with a waterfall.
    pub start_sample: u64,
    /// Where the burst was received, in Hz.
    ///
    /// Stamped by the detector from the stream it read, which in a channel
    /// bank is the channel's own centre rather than the tuner's. A package
    /// that has been separated from the port it arrived on is otherwise
    /// unplaceable, and a burst without a frequency is not evidence of much.
    pub center_hz: u64,
    /// What the burst was measured to be keyed on, when something measured it.
    ///
    /// `None` where the front end was chosen in advance rather than from the
    /// signal, which is every chain that runs one demodulator by
    /// configuration. A guess from the channel width stands in there, and it
    /// is a guess: a 125 kHz channel holds an OOK sensor as readily as an FSK
    /// one.
    pub modulation: Option<crate::Modulation>,
}

impl Package {
    pub fn len(&self) -> usize {
        self.pulses.len()
    }

    /// Rejoin marks split by a dropout too short to be a symbol.
    ///
    /// A weak burst does not fail cleanly. Its envelope crosses back under the
    /// threshold for a few microseconds in the middle of a mark, and what was
    /// one symbol arrives as two marks with a sliver of gap between them. Every
    /// timing measured after that is wrong, so a capture that is 20 dB above
    /// the point where the bits stop being recoverable can still decode
    /// nothing at all.
    ///
    /// The threshold for "too short" is taken from the burst rather than set
    /// in advance, which is Universal Radio Hacker's trick: the shortest
    /// widths that occur *often* are the symbol, so anything well under them is
    /// damage. A constant cannot do this because the symbol width is what
    /// varies between devices, by two orders of magnitude across this corpus.
    ///
    /// Returns how many joins were made.
    pub fn merge_dropouts(&mut self) -> usize {
        let Some(tol) = self.glitch_tolerance_us() else { return 0 };
        let before = self.pulses.len();
        let mut out: Vec<Pulse> = Vec::with_capacity(before);
        for p in self.pulses.iter().copied() {
            match out.last_mut() {
                // The previous pulse's gap was a dropout, not a gap: the two
                // marks and the sliver between them are one mark.
                Some(prev) if prev.gap > 0 && prev.gap < tol => {
                    prev.mark += prev.gap + p.mark;
                    prev.gap = p.gap;
                }
                _ => out.push(p),
            }
        }
        // A tolerance that swallows most of the burst was the wrong estimate,
        // and half a burst rewritten is worse than a burst left alone.
        if out.len() * 2 < before {
            return 0;
        }
        self.pulses = out;
        before - self.pulses.len()
    }

    /// Width below which a gap is damage rather than a symbol.
    ///
    /// An eighth of the median gap. The median is what the transmitter is
    /// doing: a burst coming apart grows short fragments at both ends of the
    /// distribution but its middle stays where it was, so the middle is the
    /// only stable thing to measure against. The shortest width is not, which
    /// is the trap: as a burst fragments, the shortest width is itself damage,
    /// so a tolerance derived from it shrinks exactly when it needs to grow.
    ///
    /// An eighth is well under the ratio between the two symbols of every
    /// coding here, which is two to one at its narrowest, so a real short
    /// symbol is never mistaken for a dropout.
    fn glitch_tolerance_us(&self) -> Option<u32> {
        if self.pulses.len() < 3 {
            return None;
        }
        // The final gap is the timeout that ended the burst rather than a gap
        // the transmitter sent, so it is left out of the estimate.
        let mut gaps: Vec<u32> =
            self.pulses[..self.pulses.len() - 1].iter().map(|p| p.gap).collect();
        gaps.retain(|g| *g > 0);
        if gaps.len() < 2 {
            return None;
        }
        gaps.sort_unstable();
        Some((gaps[gaps.len() / 2] / 8).max(1))
    }

    pub fn is_empty(&self) -> bool {
        self.pulses.is_empty()
    }

    /// Total on-air duration in microseconds, excluding the trailing timeout.
    pub fn duration_us(&self) -> u64 {
        self.pulses.iter().map(|p| p.mark as u64 + p.gap as u64).sum::<u64>()
            - self.pulses.last().map(|p| p.gap as u64).unwrap_or(0)
    }

    /// Histogram of mark widths, bucketed to `tol_us`.
    ///
    /// Reading this is how an unknown protocol gets identified by hand: PWM
    /// shows two clear mark clusters, PPM shows one mark cluster and two gap
    /// clusters, Manchester shows clusters at T and 2T in both.
    pub fn mark_histogram(&self, tol_us: u32) -> Vec<(u32, usize)> {
        histogram(self.pulses.iter().map(|p| p.mark), tol_us)
    }

    pub fn gap_histogram(&self, tol_us: u32) -> Vec<(u32, usize)> {
        // The trailing gap is a timeout, not signal, so leave it out.
        let n = self.pulses.len().saturating_sub(1);
        histogram(self.pulses[..n].iter().map(|p| p.gap), tol_us)
    }
}

/// Histogram of mark widths in a burst, bucketed to `tol_us`
pub fn mark_histogram(pulses: &[Pulse], tol_us: u32) -> Vec<(u32, usize)> {
    histogram(pulses.iter().map(|p| p.mark), tol_us)
}

/// The same for gaps, less the trailing timeout that ended the burst
pub fn gap_histogram(pulses: &[Pulse], tol_us: u32) -> Vec<(u32, usize)> {
    let n = pulses.len().saturating_sub(1);
    histogram(pulses[..n].iter().map(|p| p.gap), tol_us)
}

/// On-air duration of a burst in microseconds, less the trailing timeout
pub fn duration_us(pulses: &[Pulse]) -> u64 {
    pulses.iter().map(|p| p.mark as u64 + p.gap as u64).sum::<u64>()
        - pulses.last().map(|p| p.gap as u64).unwrap_or(0)
}

fn histogram(vals: impl Iterator<Item = u32>, tol_us: u32) -> Vec<(u32, usize)> {
    let mut buckets: Vec<(u32, usize, u64)> = Vec::new();
    for v in vals {
        match buckets.iter_mut().find(|(c, _, _)| v.abs_diff(*c) <= tol_us) {
            Some((c, n, sum)) => {
                *n += 1;
                *sum += v as u64;
                *c = (*sum / *n as u64) as u32;
            }
            None => buckets.push((v, 1, v as u64)),
        }
    }
    buckets.sort_by_key(|(c, _, _)| *c);
    buckets.into_iter().map(|(c, n, _)| (c, n)).collect()
}

/// One packet on the bus: what a demodulator produced, and where.
///
/// The common currency between everything that produces packets and
/// everything that consumes them. A channel bank produces timings, a Mode S
/// demodulator produces frames, and a log, a list, a map or a tracker take
/// either without caring which front end was involved.
///
/// What is *not* here is a parse. A model name and a field map are
/// conclusions, and a conclusion travelling in place of its evidence cannot
/// be checked, corrected or re-decoded later.
#[derive(Clone, Debug, PartialEq)]
pub struct Packet {
    /// Wall clock when the block carrying it was processed, in microseconds
    /// since the epoch.
    pub at_us: u64,

    /// The width it was heard through. The same burst read through a 31 kHz
    /// channel and a 125 kHz one is not the same recording.
    pub bandwidth_hz: u32,
    /// The evidence itself: a burst's timings or a demodulator's frame, each
    /// carrying where it was heard and how strongly.
    ///
    /// Those used to be four more fields here, copied in from whichever of
    /// the two produced the packet and copied back out by `package()`. Two
    /// places to look for a level is one too many: a frame that measured its
    /// own preamble and a packet that had a level filled in for it disagreed,
    /// and nothing said which to believe.
    pub body: PacketBody,
    /// The burst itself, as complex samples at the rate it was read at,
    /// when the front end kept them.
    ///
    /// Shared rather than copied, since the packages of one burst all refer
    /// to the same samples, and carried in memory only: a log keeps
    /// timings and measurements, a list keeps the samples of what it shows.
    /// They are what an unknown device is worked out from, the way Universal
    /// Radio Hacker shows a burst beside its bits.
    pub iq: Option<std::sync::Arc<IqBurst>>,
    /// Speech the demodulator decoded, for a protocol that carries voice.
    ///
    /// The payload of a voice transmission is what was said, and no rendering
    /// of its bytes is that. Shared for the same reason the samples are: a
    /// minute of speech is megabytes, and the log, the player and anything
    /// writing it to a file all want the one copy.
    pub audio: Option<std::sync::Arc<Speech>>,
    /// What the protocols made of it, filled in by the one stage that runs
    /// them and read by everything downstream.
    ///
    /// A conclusion travelling *beside* its evidence, never in place of it:
    /// the timings and the bytes are still here, so a decode can be checked
    /// against them or made again by a decoder written later. Empty until the
    /// protocols node has seen the packet, and empty afterwards for a burst
    /// nothing claimed.
    ///
    /// This is what stops each view parsing for itself. The map used to
    /// re-parse ADS-B, AIS and APRS, and the device database ran the whole
    /// table a second time, so a decoder fix reached the packet list and not
    /// the map until somebody noticed.
    pub decodes: Vec<Decoded>,
    /// What the burst was measured to be, when something measured it before
    /// deciding how to read it. Travels with the timings because it is
    /// evidence about the same burst: a chirp's sweep rate or a keyed
    /// signal's tone separation is what identifies a device the tables do
    /// not know, and a burst no front end reads has nothing else to say.
    pub measure: Option<Measure>,
}

/// A burst's samples, as the front end that read it saw them: the lead-in,
/// the burst and the silence that ended it.
#[derive(Clone, Debug, PartialEq)]
pub struct IqBurst {
    /// Sample rate of `samples`.
    pub rate: f64,
    /// RF centre the samples are at baseband from.
    pub center_hz: u64,
    pub samples: Vec<C32>,
}

/// One demodulated frame, with what it was heard at.
///
/// The bytes alone were what this port used to carry, and every front end
/// that produces frames rather than pulses lost its level, its noise and its
/// samples at that boundary: a Mode S frame arrives from a demodulator that
/// measured the preamble, a BLE advertisement from one that measured the
/// burst and the floor either side of it, and both reached the packet list
/// reading NaN. A frame is evidence, and evidence carries how strong it was
/// and what it looked like.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub bytes: Vec<u8>,
    /// Where it was received. The front end's own answer, which is finer
    /// than the port's where a span holds more than one channel it reads:
    /// three BLE advertising channels, two AIS channels.
    pub center_hz: u64,
    pub rssi_dbfs: f32,
    pub snr_db: f32,
    /// The samples it was read from, when the front end kept them.
    pub iq: Option<std::sync::Arc<IqBurst>>,
}

impl Frame {
    /// A frame at what the front end that read it measured.
    ///
    /// There is no constructor without a level. A front end holds the samples
    /// its frame came from and is the only thing that can say how strong it
    /// was, so a frame reaching the bus without one is a front end that has
    /// not been finished; [`crate::Packet::fill_level`] is for a source that
    /// measured the extraction rather than the burst, and a remote feed
    /// passes on what its own receiver reported.
    pub fn measured(bytes: Vec<u8>, rssi_dbfs: f32, snr_db: f32) -> Self {
        Self { bytes, center_hz: 0, rssi_dbfs, snr_db, iq: None }
    }

    pub fn at(mut self, center_hz: u64) -> Self {
        self.center_hz = center_hz;
        self
    }

    pub fn with_iq(mut self, iq: std::sync::Arc<IqBurst>) -> Self {
        self.iq = Some(iq);
        self
    }
}

/// What a burst was measured to be, before any decoder read it.
#[derive(Clone, Debug, PartialEq)]
pub struct Measure {
    /// The classifier's verdict.
    pub modulation: crate::Modulation,
    /// How far that verdict stood above the runner-up, 0 to 1.
    pub confidence: f32,
    /// Which front end the burst was sent to.
    pub front_end: FrontEnd,
    /// The mode the parameters place it in, when one is known: "LoRa SF9
    /// BW125".
    pub mode: Option<String>,
    pub duration_us: u32,
    pub bandwidth_hz: f32,
    /// Symbol rate in baud, zero when none was found.
    pub baud: f32,
    /// Tone separation in hertz, for keyed signals; zero otherwise.
    pub separation_hz: f32,
    /// Sweep rate in hertz per second, for chirps; zero otherwise.
    pub sweep_hz_s: f32,
    /// Period of a repeating structure in microseconds, a cyclic prefix or
    /// a chip sequence; zero otherwise.
    pub symbol_period_us: f32,
}

/// The front ends a burst can be sent to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum FrontEnd {
    Ook,
    Ask,
    Fsk,
    C4fm,
    /// Both the envelope and the discriminator path, for a burst that could
    /// be either.
    OokFsk,
    /// Measured and sent nowhere.
    #[default]
    None,
}

impl FrontEnd {
    pub fn label(self) -> &'static str {
        match self {
            Self::Ook => "ook",
            Self::Ask => "ask",
            Self::Fsk => "fsk",
            Self::C4fm => "c4fm",
            Self::OokFsk => "ook+fsk",
            Self::None => "none",
        }
    }

    /// What a stored label names, or `None` for one this does not know.
    pub fn from_label(s: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|f| f.label() == s)
    }

    pub const ALL: [Self; 6] =
        [Self::Ook, Self::Ask, Self::Fsk, Self::C4fm, Self::OokFsk, Self::None];
}

impl std::fmt::Display for FrontEnd {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.label())
    }
}

impl Measure {
    /// One line a list can show: what it was, how sure, and the numbers
    /// that identify it.
    ///
    /// Only the numbers that belong to the verdict: the tone separation of
    /// a keyed signal, the sweep of a chirp, the period of a multi-carrier
    /// or spread signal. Every feature is measured on every burst, and the
    /// ones that belong to the hypotheses that lost are noise here.
    pub fn summary(&self) -> String {
        let mut parts = vec![format!("{} {:.2}", self.modulation, self.confidence)];
        if let Some(m) = &self.mode {
            parts.push(m.clone());
        }
        if self.bandwidth_hz > 0.0 {
            parts.push(format!("{:.1} kHz wide", self.bandwidth_hz / 1e3));
        }
        use crate::Modulation as M;
        let keyed = matches!(
            self.modulation,
            M::Ook | M::Ask | M::Fsk2 | M::Fsk4 | M::Msk | M::Psk2 | M::Psk4 | M::Dqpsk
        );
        if keyed && self.baud > 0.0 {
            parts.push(format!("{:.0} baud", self.baud));
        }
        if matches!(self.modulation, M::Fsk2 | M::Fsk4 | M::Msk) && self.separation_hz > 0.0 {
            parts.push(format!("tones {:.1} kHz apart", self.separation_hz / 1e3));
        }
        if self.modulation == M::Chirp && self.sweep_hz_s.abs() > 0.0 {
            parts.push(format!("sweep {:.1} MHz/s", self.sweep_hz_s / 1e6));
        }
        if matches!(self.modulation, M::Ofdm | M::Dsss) && self.symbol_period_us > 0.0 {
            parts.push(format!("period {:.1} us", self.symbol_period_us));
        }
        parts.push(format!("{:.1} ms", self.duration_us as f64 / 1e3));
        parts.join(", ")
    }
}

/// Decoded speech, at whatever rate the codec produces.
#[derive(Clone, Debug, PartialEq)]
pub struct Speech {
    pub pcm: Vec<f32>,
    pub rate: f64,
}

impl Speech {
    pub fn seconds(&self) -> f64 {
        self.pcm.len() as f64 / self.rate.max(1.0)
    }
}

/// Speech a front end is producing right now, and who is producing it.
///
/// The recorded [`Speech`] of a transmission travels with the packet that
/// ends it. This is the other half, and it cannot travel that way: somebody
/// listening wants the forty milliseconds that were just decoded, not the
/// whole over once it is finished. Every front end that carries voice reports
/// it the same way, so a listener is written once rather than once per
/// protocol.
/// What audio nobody decoded is called on the bus.
///
/// A demodulated channel is a system like any other as far as a
/// subscription, a call row or the transcript is concerned, and every one of
/// them has to name it the same way.
pub const ANALOGUE: &str = "Audio";

#[derive(Clone, Debug, PartialEq)]
pub struct Voice {
    /// The system it belongs to: "M17", "DMR". What a subscription names.
    pub system: &'static str,
    /// Centre of the channel it was heard on, in hertz.
    pub channel_hz: f64,
    /// The group or party being called, when a transmission is in progress.
    pub to: Option<String>,
    /// Who is talking, when the system says.
    pub from: Option<String>,
    /// The coded squelch the traffic is using, as a radio names it: a CTCSS
    /// tone as "141.3" or a DCS code as "D023".
    ///
    /// Analogue only, and beside the labels rather than part of them: it
    /// takes half a second of audio to read, and the conversation key is
    /// what the call list, the recorder and the transcriber file by, so a
    /// name that gained it part way through an over split the over three
    /// ways. It says which group is using the channel, which for most
    /// analogue traffic is the only identity there is.
    pub code: Option<String>,
    /// The network the transmission is on, where the system names one: a
    /// TETRA network's MCC and MNC as "272-91". Carriers naming the same
    /// network are its sites, and one call sent by several of them is one
    /// call, heard once.
    pub network: Option<String>,
    /// What the system says about the transmission itself, where it says
    /// anything: the vocoder it is in, what protects it, and whether it is
    /// still running. Stated once, here, because this is where the audio it
    /// is about already travels; a copy on the packet was a second place to
    /// look for who was talking, and the two disagreed the moment either was
    /// filled in by a fallback.
    pub over: Option<Over>,
    pub rate: f64,
    /// How many channels `pcm` interleaves. One for every codec; a
    /// broadcast in stereo keeps its sides through the bus.
    pub channels: usize,
    /// Decoded in the last block. Empty when the channel is idle, which is
    /// still worth reporting: it says the front end is there and listening.
    pub pcm: Vec<f32>,
}

/// What the system says about a transmission in progress.
///
/// Only a decoder can say any of it: a destination alone is not a call, or
/// every short data message would be one. `seconds` is what this block adds
/// to the over rather than the whole of it, so anything counting airtime adds
/// blocks up and nothing has to wait for the end.
#[derive(Clone, Debug, PartialEq)]
pub struct Over {
    /// The vocoder the speech is in, as the front end names it: "AMBE+2
    /// 2450", "Codec 2 3200", "ACELP 4.6k"
    pub codec: Option<&'static str>,
    pub secrecy: crate::Secrecy,
    pub phase: Phase,
    /// Seconds of the channel this block accounts for, where the system
    /// counts them rather than the audio: a P25 voice frame is 180 ms of the
    /// channel whether or not anything here can decode the speech in it, and
    /// a call list that waited for audio would show nothing at all on a
    /// network whose vocoder is not built in.
    pub seconds: f64,
}

/// Where a transmission is in its life, as the system said.
///
/// The end is the terminator the transmitter sent, which is the only end that
/// is not a guess: a call list that closed a row on silence closed it every
/// time the talker drew breath.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Phase {
    Started,
    #[default]
    Running,
    Ended,
}

impl Over {
    pub fn new(codec: Option<&'static str>) -> Self {
        Self { codec, secrecy: crate::Secrecy::Unsaid, phase: Phase::Running, seconds: 0.0 }
    }

    pub fn protected_by(mut self, secrecy: crate::Secrecy) -> Self {
        self.secrecy = secrecy;
        self
    }

    /// How much of the channel this block is, where the system counts it
    pub fn lasting(mut self, seconds: f64) -> Self {
        self.seconds = seconds;
        self
    }

    pub fn at(mut self, phase: Phase) -> Self {
        self.phase = phase;
        self
    }

    /// Whether there is any point listening to it
    pub fn encrypted(&self) -> bool {
        self.secrecy.encrypted()
    }
}

impl Voice {
    pub fn called(&self) -> Option<&str> {
        self.to.as_deref().filter(|t| !t.trim().is_empty())
    }

    /// Frames in this block: samples per channel.
    pub fn frames(&self) -> usize {
        self.pcm.len() / self.channels.max(1)
    }

    /// Seconds of audio in this block.
    pub fn seconds(&self) -> f64 {
        self.frames() as f64 / self.rate.max(1.0)
    }

    /// One channel, averaged from however many there are.
    pub fn mono(&self) -> Vec<f32> {
        let ch = self.channels.max(1);
        if ch == 1 {
            return self.pcm.clone();
        }
        self.pcm.chunks(ch).map(|f| f.iter().sum::<f32>() / ch as f32).collect()
    }
}

/// Which conversation a block of speech belongs to.
///
/// One type rather than a string each end formats for itself. The audio bus
/// keys who is talking now on it, the transcriber files what was said under
/// it, the call list rows on it and a meter is read back by it, and a row
/// showed no transcript the moment any two of them spelled it differently.
#[derive(Clone, Debug, Default)]
pub struct ConversationKey {
    /// The system it was heard on: "M17", "DMR", or what an analogue channel
    /// is called on the bus.
    pub system: String,
    /// Centre of the channel, to the hertz. Rounded from the frequency the
    /// front end reported, so the key can be compared and hashed.
    pub channel_hz: u64,
    /// The talkgroup, reflector or party being called, where the system
    /// names one.
    pub to: Option<String>,
    /// Who is talking, where the system says. `None` on a meter's key: a
    /// meter belongs to the channel and the group, and a caller changing
    /// mid-conversation must not move it.
    pub from: Option<String>,
    /// The network the conversation is on, where the system names one. A
    /// key with a network is the same conversation on every site of it, so
    /// the channel is where it was heard rather than part of what it is.
    pub network: Option<String>,
}

impl ConversationKey {
    fn identity(&self) -> (&str, Option<&str>, u64, Option<&str>, Option<&str>) {
        (
            &self.system,
            self.network.as_deref(),
            if self.network.is_some() { 0 } else { self.channel_hz },
            self.to.as_deref(),
            self.from.as_deref(),
        )
    }
}

impl PartialEq for ConversationKey {
    fn eq(&self, other: &Self) -> bool {
        self.identity() == other.identity()
    }
}

impl Eq for ConversationKey {}

impl std::hash::Hash for ConversationKey {
    fn hash<H: std::hash::Hasher>(&self, state: &mut H) {
        self.identity().hash(state);
    }
}

impl PartialOrd for ConversationKey {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for ConversationKey {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.identity().cmp(&other.identity())
    }
}

/// How far apart two frequencies can be and still be the same channel.
///
/// A rounding rather than a channel: the narrowest grid anything here uses
/// is 12.5 kHz, and the same talkgroup found by two front ends a few hundred
/// hertz apart is one conversation rather than two rows.
pub const CHANNEL_MATCH_HZ: f64 = 500.0;

impl ConversationKey {
    pub fn new(system: impl Into<String>, channel_hz: f64) -> Self {
        Self {
            system: system.into(),
            channel_hz: channel_hz.max(0.0) as u64,
            to: None,
            from: None,
            network: None,
        }
    }

    pub fn on(mut self, network: Option<String>) -> Self {
        self.network = network;
        self
    }

    pub fn to(mut self, to: Option<String>) -> Self {
        self.to = to;
        self
    }

    pub fn from(mut self, from: Option<String>) -> Self {
        self.from = from;
        self
    }

    /// The key of the conversation this speech is part of.
    pub fn of(v: &Voice) -> Self {
        Self::new(v.system, v.channel_hz)
            .to(v.to.clone())
            .from(v.from.clone())
            .on(v.network.clone())
    }

    /// The same conversation with nobody named as talking: what a meter is
    /// filed under, since a trunked carrier holds several groups and each of
    /// them meters on its own.
    pub fn meter(&self) -> Self {
        Self { from: None, ..self.clone() }
    }

    /// Whether two keys name the same conversation, allowing for the
    /// hundreds of hertz two front ends can disagree about a channel by.
    /// A caller either side may be unnamed: on TETRA the grant names who is
    /// talking and the traffic that follows does not.
    pub fn same_conversation(&self, other: &Self) -> bool {
        let place = match (&self.network, &other.network) {
            (Some(a), Some(b)) => a == b,
            (None, None) => self.channel_hz.abs_diff(other.channel_hz) < CHANNEL_MATCH_HZ as u64,
            _ => false,
        };
        self.system == other.system
            && self.to == other.to
            && place
            && (self.from == other.from || self.from.is_none() || other.from.is_none())
    }
}

impl std::fmt::Display for ConversationKey {
    /// What a person, a log line or a saved transcript reads.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{}:{}:{}:{}",
            self.system,
            self.channel_hz,
            self.to.as_deref().unwrap_or(""),
            self.from.as_deref().unwrap_or("")
        )
    }
}

/// How a video frame's samples are laid out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pixels {
    /// One byte a pixel, 0 for black and 255 for peak white.
    Luma8,
    /// Three bytes a pixel, red then green then blue.
    Rgb8,
    /// Four bytes a pixel, red, green, blue and an alpha nothing sets to
    /// anything but opaque.
    ///
    /// It exists because the screen wants it: every texture is four bytes a
    /// pixel, so a picture that arrives as three is expanded pixel by pixel
    /// on the thread that paints. A decoder that can put out four for the
    /// same work should.
    Rgba8,
    Yuv420(Yuv),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Decoder {
    Software,
    Nvdec,
    Vaapi,
    VideoToolbox,
    D3d11va,
    Hardware(&'static str),
}

impl Decoder {
    pub fn of_device(name: &'static str) -> Self {
        match name {
            "cuda" => Self::Nvdec,
            "vaapi" => Self::Vaapi,
            "videotoolbox" => Self::VideoToolbox,
            "d3d11va" => Self::D3d11va,
            other => Self::Hardware(other),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Software => "software",
            Self::Nvdec => "NVDEC",
            Self::Vaapi => "VA-API",
            Self::VideoToolbox => "VideoToolbox",
            Self::D3d11va => "D3D11VA",
            Self::Hardware(name) => name,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Yuv {
    pub chroma: Chroma,
    pub matrix: Matrix,
    pub range: Range,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Chroma {
    Planar,
    Interleaved,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Matrix {
    Bt601,
    Bt709,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Range {
    Limited,
    Full,
}

impl Matrix {
    pub fn red_v(self) -> f32 {
        match self {
            Self::Bt601 => 1.402,
            Self::Bt709 => 1.5748,
        }
    }

    pub fn green_u(self) -> f32 {
        match self {
            Self::Bt601 => 0.344_136,
            Self::Bt709 => 0.187_324,
        }
    }

    pub fn green_v(self) -> f32 {
        match self {
            Self::Bt601 => 0.714_136,
            Self::Bt709 => 0.468_124,
        }
    }

    pub fn blue_u(self) -> f32 {
        match self {
            Self::Bt601 => 1.772,
            Self::Bt709 => 1.8556,
        }
    }
}

impl Range {
    pub fn luma(self) -> (f32, f32) {
        match self {
            Self::Limited => (16.0, 255.0 / 219.0),
            Self::Full => (0.0, 1.0),
        }
    }

    pub fn chroma_scale(self) -> f32 {
        match self {
            Self::Limited => 255.0 / 224.0,
            Self::Full => 1.0,
        }
    }
}

impl Yuv {
    pub fn chroma_size(width: usize, height: usize) -> (usize, usize) {
        (width.div_ceil(2), height.div_ceil(2))
    }

    pub fn len(width: usize, height: usize) -> usize {
        let (cw, ch) = Self::chroma_size(width, height);
        width * height + 2 * cw * ch
    }

    pub fn rgb(self, y: u8, u: u8, v: u8) -> [u8; 3] {
        let (black, gain) = self.range.luma();
        let y = (f32::from(y) - black) * gain;
        let c = self.range.chroma_scale();
        let (u, v) = ((f32::from(u) - 128.0) * c, (f32::from(v) - 128.0) * c);
        let m = self.matrix;
        let r = y + m.red_v() * v;
        let g = y - m.green_u() * u - m.green_v() * v;
        let b = y + m.blue_u() * u;
        [r, g, b].map(|x| x.round().clamp(0.0, 255.0) as u8)
    }
}

impl Pixels {
    pub fn bytes(self) -> usize {
        match self {
            Self::Luma8 | Self::Yuv420(_) => 1,
            Self::Rgb8 => 3,
            Self::Rgba8 => 4,
        }
    }
}

/// How a picture arrives, and so how long one is worth keeping.
///
/// Not a preference: a camera and an SSTV transmission want opposite
/// treatment. A field that stopped arriving means the transmitter has gone,
/// and holding it on the screen claims a picture that is not there. A still
/// is finished when it stops arriving, and dropping it a moment later throws
/// away the only copy of what was received.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cadence {
    /// Fields at the transmission's own rate, each superseding the last.
    Live,
    /// One picture built over seconds or minutes and then kept.
    Still,
}

impl Cadence {
    /// How long a picture stays worth showing after the last update.
    pub fn hold_s(self) -> f64 {
        match self {
            // Long enough to ride a dropout on a fading link, short enough
            // that nobody mistakes a still of a departed transmitter for a
            // live picture.
            Self::Live => 0.5,
            // A finished picture is evidence. It stays until something
            // replaces it or the receiver is retuned.
            Self::Still => 3600.0,
        }
    }
}

/// What a [`VideoFrame`] carries: a picture, or part of one being built.
///
/// A front end that builds a picture a line at a time should send the lines
/// it just decoded, not the whole picture again. SSTV rescanned its own audio
/// every sixteen lines to hand over a picture that was mostly the same as the
/// last one, which costs the decode sixteen times over and gives a viewer a
/// picture that flashes rather than one that fills in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Update {
    /// The whole picture, superseding whatever was there.
    Whole,
    /// Rows from `first` onwards, as many as the samples hold. They are
    /// painted into the picture the bus is keeping for this transmission,
    /// which [`VideoFrame::sequence`] identifies.
    Rows { first: usize },
}

/// One frame of a power spectrum, as it was measured.
///
/// The junction between whatever transforms samples and whatever wants bins:
/// the waterfall draws them, the heatmap records them, and neither should
/// run its own FFT over the same span. Not [`crate::Update`] or a real port:
/// a frame arrives a few times a second in one lump, at the transform's own
/// rate rather than the graph's, and it carries the span it covers.
///
/// The readings are unsmoothed. Averaging across frames is a property of a
/// display, not of what was measured, so it belongs to whoever draws rather
/// than to what is published.
#[derive(Clone, Debug, PartialEq)]
pub struct SpectrumFrame {
    /// Unix microseconds the frame finished at.
    pub at_us: u64,
    /// Middle of the span, in hertz.
    pub center_hz: f64,
    /// What the frame covers, in hertz.
    pub span_hz: f64,
    /// The loudest each bin reached over the frame's own interval, in
    /// dBFS, lowest frequency first. What finds a transmission: a burst of
    /// a few milliseconds inside a frame of a hundred reads at its own
    /// level here and is 14 dB down in the mean.
    pub db: std::sync::Arc<Vec<f32>>,
    /// Mean power over the same interval, which is what measures a floor.
    pub mean_db: std::sync::Arc<Vec<f32>>,
}

impl SpectrumFrame {
    /// The frequency the middle of a bin holds.
    pub fn bin_hz(&self, bin: usize) -> f64 {
        if self.db.is_empty() {
            return self.center_hz;
        }
        let step = self.span_hz / self.db.len() as f64;
        self.center_hz - self.span_hz / 2.0 + (bin as f64 + 0.5) * step
    }
}

/// A picture as it was received, with what it was received from.
///
/// The video counterpart of [`Voice`], and here for the same reason: a field
/// does not arrive at the rate the graph negotiated. It arrives fifty times a
/// second in one lump, at the camera's rate rather than the receiver's, and
/// it carries what it came from. Squeezed through a byte port it would lose
/// its geometry; through a real-valued one it would be a lie about the rate.
///
/// The samples are behind an `Arc` because a field is half a megabyte and the
/// receiver hands the same one to a pane, a recorder and whatever else is
/// watching. Nothing here copies it.
#[derive(Clone, Debug, PartialEq)]
pub struct VideoFrame {
    /// What produced it: "analogue video", and later "APT", "SSTV". What a
    /// subscription names, the way [`Voice::system`] is.
    ///
    /// The system, not the use it is being put to: a model aircraft's camera
    /// and a security camera send the same composite video and differ only in
    /// where they send it, which `channel_hz` and `label` already say.
    pub system: &'static str,
    /// Centre of the channel it was received on.
    pub channel_hz: f64,
    /// What the channel is called where it has a name: a channel of the
    /// 5.8 GHz plan pilots use, a satellite, a callsign. `None` on a band with
    /// no naming convention, which is a fact about the band rather than a
    /// gap.
    pub label: Option<String>,
    pub width: usize,
    pub height: usize,
    /// How wide the picture is against its height when drawn.
    ///
    /// Not `width` over `height`: how many samples a line was cut into is a
    /// fact about the receiver's clock, and a field is half a frame. Both
    /// analogue standards are 4:3, and a picture drawn from the sample grid
    /// instead came out squeezed in from the sides.
    pub aspect: f32,
    pub pixels: Pixels,
    pub samples: std::sync::Arc<Vec<u8>>,
    /// Rows that were actually received, out of `height`.
    ///
    /// Analogue video has no integrity check of any kind, so this is the only
    /// thing a viewer has to judge a picture by: a field assembled from a
    /// third of its lines is a picture of a fade, and a receiver that draws it
    /// without saying so is claiming more than it knows.
    pub lines_seen: usize,
    /// Which picture this is.
    ///
    /// For [`Update::Whole`] it counts fields, so a viewer can tell a
    /// repeated frame from a still. For [`Update::Rows`] it names the picture
    /// the rows belong to: rows with a new number start a new canvas, which
    /// is how a second SSTV transmission does not paint over the first.
    pub sequence: u64,
    /// Whole picture or rows of one.
    pub update: Update,
    /// How it arrives, and so how long it is kept.
    pub cadence: Cadence,
    /// When the sender said the picture was taken, in microseconds since the
    /// epoch, for a transmission that carries a clock of its own.
    ///
    /// `None` for the many that do not, and then the only time there is is
    /// the receiver's own. A picture is written when it ends rather than
    /// when it began, so on a fifteen minute satellite pass the two are a
    /// quarter of an hour apart and only this one matches a set of orbital
    /// elements.
    pub sent_at_us: Option<u64>,
    pub decoder: Option<Decoder>,
}

impl VideoFrame {
    /// How complete the picture is, 0 to 1.
    pub fn completeness(&self) -> f32 {
        if self.height == 0 {
            return 0.0;
        }
        self.lines_seen as f32 / self.height as f32
    }

    /// Bytes one row of this picture occupies.
    pub fn stride(&self) -> usize {
        self.width * self.pixels.bytes()
    }

    /// How many rows the samples hold, which for [`Update::Rows`] is the
    /// batch rather than the picture.
    pub fn rows(&self) -> usize {
        match (self.pixels, self.stride()) {
            (_, 0) => 0,
            (Pixels::Yuv420(_), _) => self.height,
            (_, s) => self.samples.len() / s,
        }
    }

    pub fn rgb(&self) -> std::borrow::Cow<'_, [u8]> {
        use std::borrow::Cow;
        match self.pixels {
            Pixels::Rgb8 => Cow::Borrowed(&self.samples),
            Pixels::Rgba8 => Cow::Owned(
                self.samples.as_chunks::<4>().0.iter().flat_map(|p| [p[0], p[1], p[2]]).collect(),
            ),
            Pixels::Luma8 => Cow::Owned(self.samples.iter().flat_map(|&v| [v, v, v]).collect()),
            Pixels::Yuv420(yuv) => Cow::Owned(self.yuv_to_rgb(yuv)),
        }
    }

    fn yuv_to_rgb(&self, yuv: Yuv) -> Vec<u8> {
        let (w, h) = (self.width, self.height);
        if self.samples.len() < Yuv::len(w, h) {
            return vec![0; w * h * 3];
        }
        let (cw, ch) = Yuv::chroma_size(w, h);
        let (luma, chroma) = self.samples.split_at(w * h);
        let mut out = Vec::with_capacity(w * h * 3);
        for y in 0..h {
            for x in 0..w {
                let c = (y / 2) * cw + x / 2;
                let (u, v) = match yuv.chroma {
                    Chroma::Planar => (chroma[c], chroma[cw * ch + c]),
                    Chroma::Interleaved => (chroma[2 * c], chroma[2 * c + 1]),
                };
                out.extend_from_slice(&yuv.rgb(luma[y * w + x], u, v));
            }
        }
        out
    }
}

/// What the demodulator actually produced.
#[derive(Clone, Debug, PartialEq)]
pub enum PacketBody {
    /// A burst a detector found, as mark and gap timings.
    Pulses(Package),
    /// A whole frame from a demodulator that produces bytes.
    Frame(Frame),
}

impl Packet {
    /// A burst a detector found, on the bus.
    pub fn of_pulses(at_us: u64, bandwidth_hz: u32, package: Package) -> Self {
        Self {
            at_us,
            bandwidth_hz,
            body: PacketBody::Pulses(package),
            iq: None,
            audio: None,
            measure: None,
            decodes: Vec::new(),
        }
    }

    /// A frame a demodulator produced, on the bus.
    pub fn of_frame(at_us: u64, bandwidth_hz: u32, frame: Frame) -> Self {
        Self {
            at_us,
            bandwidth_hz,
            body: PacketBody::Frame(frame),
            iq: None,
            audio: None,
            measure: None,
            decodes: Vec::new(),
        }
    }

    /// Fill in a level the evidence did not carry.
    ///
    /// For a front end that measures the source rather than the burst: the
    /// auto node knows how loud its extraction was and the demodulator inside
    /// it may not have measured anything. Only fills what is missing, so a
    /// measurement always wins over an estimate.
    pub fn fill_level(&mut self, rssi_dbfs: f32, snr_db: f32) {
        let (r, s) = match &mut self.body {
            PacketBody::Pulses(p) => (&mut p.rssi_dbfs, &mut p.snr_db),
            PacketBody::Frame(f) => (&mut f.rssi_dbfs, &mut f.snr_db),
        };
        if r.is_nan() {
            *r = rssi_dbfs;
        }
        if s.is_nan() {
            *s = snr_db;
        }
    }

    /// Say where it was heard, for a front end whose evidence did not.
    pub fn set_center(&mut self, hz: u64) {
        match &mut self.body {
            PacketBody::Pulses(p) => p.center_hz = hz,
            PacketBody::Frame(f) => f.center_hz = hz,
        }
    }

    /// The burst's timings, ready to hand to a decoder.
    pub fn package(&self) -> Option<&Package> {
        match &self.body {
            PacketBody::Pulses(p) => Some(p),
            PacketBody::Frame(_) => None,
        }
    }

    pub fn frame(&self) -> Option<&[u8]> {
        match &self.body {
            PacketBody::Frame(f) => Some(&f.bytes),
            PacketBody::Pulses(_) => None,
        }
    }

    /// Where it was received, in hertz: the channel's own centre in a bank,
    /// the advertising channel a BLE frame arrived on.
    pub fn center_hz(&self) -> u64 {
        match &self.body {
            PacketBody::Pulses(p) => p.center_hz,
            PacketBody::Frame(f) => f.center_hz,
        }
    }

    /// Received level in dBFS, as whatever produced the evidence measured it.
    pub fn rssi_dbfs(&self) -> f32 {
        match &self.body {
            PacketBody::Pulses(p) => p.rssi_dbfs,
            PacketBody::Frame(f) => f.rssi_dbfs,
        }
    }

    pub fn snr_db(&self) -> f32 {
        match &self.body {
            PacketBody::Pulses(p) => p.snr_db,
            PacketBody::Frame(f) => f.snr_db,
        }
    }

    /// What the burst was measured to be keyed on. See
    /// [`Package::modulation`]. A frame comes from a front end chosen in
    /// advance, so its keying is the front end's and not a measurement.
    pub fn modulation(&self) -> Option<crate::Modulation> {
        match &self.body {
            PacketBody::Pulses(p) => p.modulation,
            PacketBody::Frame(_) => None,
        }
    }

    /// The samples behind it: the burst's own, or the packet's where the
    /// front end attached them to the packet instead.
    pub fn samples(&self) -> Option<&std::sync::Arc<IqBurst>> {
        match &self.body {
            PacketBody::Frame(f) if f.iq.is_some() => f.iq.as_ref(),
            _ => self.iq.as_ref(),
        }
    }
}

#[cfg(test)]
mod dropout_tests {
    use super::*;

    fn pkg(pulses: &[(u32, u32)]) -> Package {
        Package {
            pulses: pulses.iter().map(|(m, g)| Pulse { mark: *m, gap: *g }).collect(),
            ..Default::default()
        }
    }

    #[test]
    fn a_dropout_inside_a_mark_is_rejoined() {
        // 500 us marks on a 500 us raster, with one mark split by a 20 us dip.
        let mut p = pkg(&[(500, 500), (240, 20), (240, 500), (500, 500)]);
        assert_eq!(p.merge_dropouts(), 1);
        assert_eq!(
            p.pulses,
            pkg(&[(500, 500), (500, 500), (500, 500)]).pulses,
            "the split mark should read as one 500 us mark again"
        );
    }

    #[test]
    fn a_real_short_symbol_is_left_alone() {
        // PWM: 250 and 500 us marks, 250 us gaps. Nothing here is damage, and
        // a tolerance that ate the short symbol would destroy every bit.
        let mut p = pkg(&[(250, 250), (500, 250), (250, 250), (500, 250)]);
        assert_eq!(p.merge_dropouts(), 0);
        assert_eq!(p.pulses.len(), 4);
    }

    #[test]
    fn one_odd_reading_does_not_set_the_tolerance() {
        // A single 8 us sliver must not make 8 us the yardstick: the estimate
        // comes from the shortest width that repeats.
        let mut p = pkg(&[(8, 500), (500, 500), (500, 500), (500, 500)]);
        p.merge_dropouts();
        assert!(p.pulses.len() >= 3);
    }

    #[test]
    fn a_burst_that_would_be_mostly_rewritten_is_left_alone() {
        // Every gap under the tolerance means the estimate was wrong, and
        // collapsing the burst to one pulse invents a signal that was not sent.
        let mut p = pkg(&[(100, 5), (100, 5), (100, 5), (100, 5), (100, 5)]);
        let before = p.pulses.clone();
        p.merge_dropouts();
        assert_eq!(p.pulses, before);
    }
}

#[cfg(test)]
mod yuv_tests {
    use super::*;

    const HD: Yuv = Yuv { chroma: Chroma::Planar, matrix: Matrix::Bt709, range: Range::Limited };
    const SD: Yuv = Yuv { chroma: Chroma::Planar, matrix: Matrix::Bt601, range: Range::Limited };

    #[test]
    fn itu_colour_bars_come_back_as_the_primaries_they_were_made_from() {
        assert_eq!(HD.rgb(16, 128, 128), [0, 0, 0]);
        assert_eq!(HD.rgb(235, 128, 128), [255, 255, 255]);
        assert_eq!(HD.rgb(63, 102, 240), [255, 1, 0], "BT.709 red");
        assert_eq!(HD.rgb(173, 42, 26), [0, 255, 1], "BT.709 green");
        assert_eq!(HD.rgb(32, 240, 118), [1, 0, 255], "BT.709 blue");
        assert_eq!(SD.rgb(81, 90, 240), [254, 0, 0], "BT.601 red");
    }

    #[test]
    fn a_two_by_two_picture_reads_the_same_whichever_way_its_chroma_is_laid() {
        let frame = |pixels, samples: Vec<u8>| VideoFrame {
            system: "test",
            channel_hz: 0.0,
            label: None,
            width: 2,
            height: 2,
            aspect: 1.0,
            pixels,
            samples: std::sync::Arc::new(samples),
            lines_seen: 2,
            sequence: 0,
            update: Update::Whole,
            cadence: Cadence::Live,
            sent_at_us: None,
            decoder: None,
        };
        let planar = frame(Pixels::Yuv420(HD), vec![16, 235, 63, 173, 102, 240]);
        let nv12 = Yuv { chroma: Chroma::Interleaved, ..HD };
        let interleaved = frame(Pixels::Yuv420(nv12), vec![16, 235, 63, 173, 102, 240]);
        assert_eq!(planar.rows(), 2);
        assert_eq!(planar.rgb(), interleaved.rgb());
        assert_eq!(planar.rgb().len(), 12);
        assert_eq!(planar.rgb()[..3], HD.rgb(16, 102, 240));
    }
}

#[cfg(test)]
mod decoder_tests {
    use super::*;

    #[test]
    fn ffmpeg_device_names_become_the_names_their_makers_use() {
        let named: Vec<&str> = ["cuda", "vaapi", "videotoolbox", "d3d11va", "vulkan"]
            .into_iter()
            .map(|n| Decoder::of_device(n).label())
            .collect();
        assert_eq!(named, ["NVDEC", "VA-API", "VideoToolbox", "D3D11VA", "vulkan"]);
        assert_eq!(Decoder::Software.label(), "software");
    }
}
