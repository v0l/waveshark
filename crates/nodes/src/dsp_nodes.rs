//! DSP primitives wrapped as graph nodes.
//!
//! Each is a thin adapter: the arithmetic stays in `dsp`, and these add
//! rate negotiation and parameter introspection. Keeping them separate means
//! `dsp` is usable without the graph, and the graph never constrains how the
//! DSP is written.

use common::{C32, Result};
use dsp::agc::Agc;
use dsp::blanker::Blanker;
use dsp::denoise::Denoiser;
use dsp::squelch::{NoiseMeter, Squelch};
use dsp::ssb::{Sideband, SsbDemod};
use dsp::{Deemphasis, FirDecim, FmDemod, HighBlend, Mixer};
use pipeline::node::{Node, NodeCtx, PortSpec, Simple};
use pipeline::param::{Param, ParamValue};
use pipeline::port::{Payload, PortKind, StreamSpec, Tag, TagValue};
use pipeline::registry::{Category, Settings, SettingsExt, StageDesc};

/// The setting names these stages read, spelled once for the builder, the
/// parameter list and the setter that share each of them.
const SHIFT_HZ: &str = "shift_hz";
const FACTOR: &str = "factor";
const PASSBAND: &str = "passband";
const ATTEN_DB: &str = "atten_db";
const DEVIATION_HZ: &str = "deviation_hz";
const TAU_US: &str = "tau_us";
const SIDEBAND: &str = "sideband";
const LOW_HZ: &str = "low_hz";
const HIGH_HZ: &str = "high_hz";
const PITCH_HZ: &str = "pitch_hz";
const WIDTH_HZ: &str = "width_hz";
const PRESET: &str = "preset";
const ATTACK_MS: &str = "attack_ms";
const RELEASE_MS: &str = "release_ms";
const HANG_MS: &str = "hang_ms";
const MAX_GAIN_DB: &str = "max_gain_db";
const ENABLED: &str = "enabled";
const DEPTH_DB: &str = "depth_db";
const KIND: &str = "kind";
const THRESHOLD_DB: &str = "threshold_db";
const HYSTERESIS_DB: &str = "hysteresis_db";

/// Shift a signal in frequency.
///
/// Used to bring an off-centre signal to baseband. Tuning a receiver so the
/// signal of interest sits at 0 Hz puts it directly on the RTL2832U's DC spur,
/// so the usual arrangement is to tune deliberately off and correct here.
pub struct MixerNode {
    shift_hz: f64,
    /// The rate the stream negotiated at, kept because a shift set while the
    /// graph is running has to be turned into a phase step here: without it
    /// the oscillator went on running at whatever the last negotiation set,
    /// and a shift changed by hand moved nothing.
    rate: f64,
    mixer: Mixer,
}

impl MixerNode {
    pub fn new(shift_hz: f64) -> Self {
        Self { shift_hz, rate: 0.0, mixer: Mixer::new(shift_hz, 1.0) }
    }
}

impl Simple for MixerNode {
    fn name(&self) -> &str {
        "mixer"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Iq {
            return Err(common::Error::other("mixer needs an IQ input"));
        }
        self.rate = i.spec.rate;
        self.mixer.set_shift(self.shift_hz, i.spec.rate);
        // The centre frequency moves with the shift, so anything downstream
        // reporting "where did this come from" stays correct.
        let mut out = i.spec;
        out.center = common::Hz(
            (i.spec.center.get() as i64).saturating_sub(self.shift_hz as i64).max(0) as u64,
        );
        Ok(out)
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        let input = i.as_iq().unwrap();
        // A shift of nothing is the head of every unzoomed chain, and a
        // rotating phasor multiplied through 16 MS/s of it cost a tenth of
        // real time to change no sample.
        if self.shift_hz == 0.0 {
            o.iq_mut().extend_from_slice(input);
        } else {
            self.mixer.process(input, o.iq_mut());
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.mixer.reset();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(SHIFT_HZ, self.shift_hz, -30e6..=30e6).unit("Hz").label("Frequency shift"),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            SHIFT_HZ => {
                self.shift_hz =
                    v.as_f64().ok_or_else(|| common::Error::other("expected a number"))?;
                if self.rate > 0.0 {
                    self.mixer.set_shift(self.shift_hz, self.rate);
                }
                Ok(())
            }
            _ => Err(common::Error::other(format!("mixer: unknown parameter {name:?}"))),
        }
    }
}

/// Passband edge as a fraction of the output Nyquist, when nothing has said
/// where it belongs in hertz.
const PASSBAND_FRACTION: f64 = 0.9;

/// Stopband attenuation of the decimating filter, in dB.
const STOPBAND_DB: f64 = 80.0;

/// Lowpass and decimate.
pub struct DecimateNode {
    factor: usize,
    passband: f64,
    atten_db: f64,
    dec: FirDecim,
}

impl DecimateNode {
    /// Place the passband edge at a real frequency rather than a fraction of
    /// Nyquist. What matters is the signal's bandwidth: a filter sized from the
    /// decimation factor alone puts the transition band wherever it lands,
    /// which is either wasteful or lets an alias through.
    pub fn set_passband_hz(&mut self, input_rate: f64, hz: f64) {
        let out = input_rate / self.factor as f64;
        self.passband = (hz / (out / 2.0)).clamp(0.1, 0.99);
    }

    pub fn new(factor: usize) -> Self {
        Self {
            factor: factor.max(1),
            passband: PASSBAND_FRACTION,
            atten_db: STOPBAND_DB,
            dec: FirDecim::design(factor.max(1), PASSBAND_FRACTION, STOPBAND_DB),
        }
    }
}

impl Simple for DecimateNode {
    fn name(&self) -> &str {
        "decimate"
    }

    /// A passband is designed rather than set, so it is not something one
    /// number can carry: the design needs the rate it is being cut from.
    fn configure(&mut self, settings: &Settings) {
        let pb = settings.f64_or("passband_hz", 0.0);
        let rate = settings.f64_or("input_rate_hz", 0.0);
        if pb > 0.0 && rate > 0.0 {
            self.set_passband_hz(rate, pb);
        }
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Iq {
            return Err(common::Error::other("decimate needs an IQ input"));
        }
        // Rebuild here, not in the constructor: the tap count depends on the
        // transition width, which is only knowable once the rate is.
        self.dec = FirDecim::design(self.factor, self.passband, self.atten_db);
        Ok(i.spec.with_rate(i.spec.rate / self.factor as f64))
    }

    fn latency(&self) -> u64 {
        // A symmetric FIR delays by half its length, measured at the output
        // rate. Reporting this is what lets a fan-in node align its branches.
        if self.factor == 1 {
            return 0;
        }
        self.dec.latency() as u64
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        let input = i.as_iq().unwrap();
        // By one is the head of every unzoomed chain. Designed as a filter
        // it is a hundred-odd taps at the full rate that keep every sample
        // as it was: 45% of real time at 16 MS/s, measured, for nothing.
        if self.factor == 1 {
            o.iq_mut().extend_from_slice(input);
        } else {
            self.dec.process(input, o.iq_mut());
        }
        Ok(())
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::int(FACTOR, self.factor as i64, 1..=1024).label("Decimation").affects_rate(),
            Param::float(PASSBAND, self.passband, 0.5..=0.99).label("Passband fraction"),
            Param::float(ATTEN_DB, self.atten_db, 30.0..=120.0)
                .unit("dB")
                .label("Stopband attenuation"),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            FACTOR => {
                self.factor = v.as_i64().unwrap_or(1).max(1) as usize;
                Ok(())
            }
            PASSBAND => {
                self.passband = v.as_f64().unwrap_or(PASSBAND_FRACTION).clamp(0.1, 0.99);
                Ok(())
            }
            ATTEN_DB => {
                self.atten_db = v.as_f64().unwrap_or(STOPBAND_DB).clamp(20.0, 150.0);
                Ok(())
            }
            _ => Err(common::Error::other(format!("decimate: unknown parameter {name:?}"))),
        }
    }
}

/// Complex magnitude: the envelope an OOK detector needs.
pub struct EnvelopeNode;

impl Simple for EnvelopeNode {
    fn name(&self) -> &str {
        "envelope"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Iq {
            return Err(common::Error::other("envelope needs an IQ input"));
        }
        Ok(i.spec.with_kind(PortKind::Real))
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        o.real_mut().extend(i.as_iq().unwrap().iter().map(|c| c.norm()));
        Ok(())
    }
}

/// Peak deviation of broadcast FM, which is what a discriminator with
/// nothing else to go on is scaled for.
pub const WIDE_DEVIATION_HZ: f64 = 75_000.0;

/// Frequency demodulator.
pub struct FmDemodNode {
    deviation_hz: f64,
    demod: FmDemod,
}

impl FmDemodNode {
    pub fn new(deviation_hz: f64) -> Self {
        Self { deviation_hz, demod: FmDemod::new(1.0, deviation_hz) }
    }

    /// Broadcast WFM: 75 kHz peak deviation.
    pub fn wide() -> Self {
        Self::new(WIDE_DEVIATION_HZ)
    }

    /// Narrowband voice and most FSK telemetry.
    pub fn narrow() -> Self {
        Self::new(5_000.0)
    }
}

impl Simple for FmDemodNode {
    fn name(&self) -> &str {
        "fm_demod"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Iq {
            return Err(common::Error::other("fm_demod needs an IQ input"));
        }
        self.demod = FmDemod::new(i.spec.rate, self.deviation_hz);
        Ok(i.spec.with_kind(PortKind::Real))
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        self.demod.process(i.as_iq().unwrap(), o.real_mut());
        Ok(())
    }

    fn reset(&mut self) {
        self.demod.reset();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(DEVIATION_HZ, self.deviation_hz, 500.0..=200_000.0)
                .unit("Hz")
                .label("Peak deviation")
                .log(),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            DEVIATION_HZ => {
                self.deviation_hz = v.as_f64().unwrap_or(WIDE_DEVIATION_HZ).max(1.0);
                Ok(())
            }
            _ => Err(common::Error::other(format!("fm_demod: unknown parameter {name:?}"))),
        }
    }
}

/// The pre-emphasis time constant used in Europe, in microseconds. The
/// Americas use 75.
pub const EUROPE_TAU_US: f64 = 50.0;

/// FM de-emphasis, undoing the transmitter's treble boost.
pub struct DeemphasisNode {
    tau_us: f64,
    /// One per channel. A single filter run over interleaved samples feeds
    /// each channel the other's history, which is both crosstalk and a cutoff
    /// at half the intended frequency.
    filt: Vec<Deemphasis>,
}

impl DeemphasisNode {
    pub fn new(tau_us: f64) -> Self {
        Self { tau_us, filt: vec![Deemphasis::new(1.0, tau_us)] }
    }
}

impl Simple for DeemphasisNode {
    fn name(&self) -> &str {
        "deemphasis"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Real {
            return Err(common::Error::other("deemphasis needs a real input"));
        }
        let ch = i.spec.channels.max(1);
        self.filt = (0..ch).map(|_| Deemphasis::new(i.spec.frame_rate(), self.tau_us)).collect();
        Ok(i.spec)
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        let out = o.real_mut();
        out.extend_from_slice(i.as_real().unwrap());
        let ch = self.filt.len().max(1);
        if ch == 1 {
            self.filt[0].process(out);
            return Ok(());
        }
        for (c, f) in self.filt.iter_mut().enumerate() {
            f.process_strided(out, c, ch);
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.filt.iter_mut().for_each(|f| f.reset());
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(TAU_US, self.tau_us, 25.0..=100.0)
                .unit("us")
                .label("Time constant (50 EU, 75 Americas)"),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            TAU_US => {
                self.tau_us = v.as_f64().unwrap_or(EUROPE_TAU_US).clamp(1.0, 1000.0);
                Ok(())
            }
            _ => Err(common::Error::other(format!("deemphasis: unknown parameter {name:?}"))),
        }
    }
}

/// Decimate a real-valued stream, for audio after a demodulator.
pub struct RealDecimateNode {
    factor: usize,
    passband: f64,
    dec: Vec<FirDecim>,
    scratch: Vec<C32>,
    out: Vec<C32>,
}

impl RealDecimateNode {
    pub fn new(factor: usize) -> Self {
        Self {
            factor: factor.max(1),
            passband: PASSBAND_FRACTION,
            dec: vec![FirDecim::design(factor.max(1), PASSBAND_FRACTION, STOPBAND_DB)],
            scratch: Vec::new(),
            out: Vec::new(),
        }
    }

    /// Put the passband edge at an audio frequency rather than a fraction of
    /// Nyquist, so the filter is sized by what has to survive it.
    pub fn set_passband_hz(&mut self, input_frame_rate: f64, hz: f64) {
        let out = input_frame_rate / self.factor as f64;
        self.passband = (hz / (out / 2.0)).clamp(0.1, 0.99);
    }
}

impl Simple for RealDecimateNode {
    fn name(&self) -> &str {
        "real_decimate"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Real {
            return Err(common::Error::other("real_decimate needs a real input"));
        }
        let ch = i.spec.channels.max(1);
        self.dec =
            (0..ch).map(|_| FirDecim::design(self.factor, self.passband, STOPBAND_DB)).collect();
        Ok(i.spec.with_rate(i.spec.frame_rate() / self.factor as f64))
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        // Reuses the complex decimator with a zero imaginary part. Wasteful by
        // half, but it keeps one well-tested filter implementation instead of
        // two that can drift apart.
        let src = i.as_real().unwrap();
        let ch = self.dec.len().max(1);
        let frames = src.len() / ch;
        let out = o.real_mut();
        let base = out.len();
        for c in 0..ch {
            self.scratch.clear();
            self.scratch.extend((0..frames).map(|k| C32::new(src[k * ch + c], 0.0)));
            self.out.clear();
            self.dec[c].process(&self.scratch, &mut self.out);
            if c == 0 {
                out.resize(base + self.out.len() * ch, 0.0);
            }
            for (k, v) in self.out.iter().enumerate() {
                let idx = base + k * ch + c;
                if idx < out.len() {
                    out[idx] = v.re;
                }
            }
        }
        Ok(())
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::int(FACTOR, self.factor as i64, 1..=1024).label("Decimation").affects_rate()]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            FACTOR => {
                self.factor = v.as_i64().unwrap_or(1).max(1) as usize;
                Ok(())
            }
            _ => Err(common::Error::other(format!("real_decimate: unknown parameter {name:?}"))),
        }
    }
}

/// Roll the treble off as the signal gets noisy, reading the noise estimate a
/// demodulator upstream tagged onto the stream.
///
/// The measurement has to happen before decimation, since it looks at
/// discriminator output above the audio band, so this node cannot make it
/// itself and takes it from a tag instead.
pub struct HighBlendNode {
    /// Empty until negotiation. There is no placeholder rate worth inventing:
    /// the lowpass clamps its cutoff against the sample rate, so constructing
    /// one at a made-up rate panics rather than being merely wrong.
    blend: Vec<HighBlend>,
    noise: f32,
}

impl Default for HighBlendNode {
    fn default() -> Self {
        Self::new()
    }
}

impl HighBlendNode {
    pub fn new() -> Self {
        Self { blend: Vec::new(), noise: 0.0 }
    }

    /// Current cutoff, for display.
    pub fn cutoff(&self) -> f64 {
        self.blend.first().map(|b| b.cutoff()).unwrap_or(0.0)
    }
}

impl Simple for HighBlendNode {
    fn name(&self) -> &str {
        "high_blend"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Real {
            return Err(common::Error::other("high_blend needs a real input"));
        }
        let ch = i.spec.channels.max(1);
        self.blend = (0..ch).map(|_| HighBlend::new(i.spec.frame_rate())).collect();
        Ok(i.spec)
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, c: &mut NodeCtx<'_>) -> Result<()> {
        // Last tag in the window rather than the first: it is the most recent
        // estimate, and a block covers many of them at audio rate.
        for t in c.in_tags(0) {
            if t.key == "noise"
                && let TagValue::Float(v) = t.value
            {
                self.noise = v as f32;
            }
        }
        let out = o.real_mut();
        out.extend_from_slice(i.as_real().unwrap());
        let ch = self.blend.len();
        if ch == 0 {
            return Err(common::Error::other("high_blend ran before negotiation"));
        }
        if ch == 1 {
            self.blend[0].process(self.noise, out);
            return Ok(());
        }
        // Deinterleave, filter, put back. Each channel must keep its own
        // history or the filter mixes the two together.
        let frames = out.len() / ch;
        let mut lane = vec![0.0f32; frames];
        for (k, b) in self.blend.iter_mut().enumerate() {
            for f in 0..frames {
                lane[f] = out[f * ch + k];
            }
            b.process(self.noise, &mut lane);
            for f in 0..frames {
                out[f * ch + k] = lane[f];
            }
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.blend.iter_mut().for_each(|b| b.reset());
        self.noise = 0.0;
    }
}

/// The speech passband a sideband receiver filters to, in hertz.
pub const VOICE_LOW_HZ: f64 = 300.0;
pub const VOICE_HIGH_HZ: f64 = 2_700.0;

/// Single sideband and CW demodulator.
pub struct SsbDemodNode {
    sideband: Sideband,
    low_hz: f64,
    high_hz: f64,
    demod: SsbDemod,
}

impl SsbDemodNode {
    pub fn new(sideband: Sideband, low_hz: f64, high_hz: f64) -> Self {
        Self {
            sideband,
            low_hz,
            high_hz,
            demod: SsbDemod::new(48_000.0, sideband, low_hz, high_hz),
        }
    }

    pub fn voice(sideband: Sideband) -> Self {
        Self::new(sideband, VOICE_LOW_HZ, VOICE_HIGH_HZ)
    }

    /// A CW filter of `width_hz` centred on the pitch the operator hears.
    pub fn cw(sideband: Sideband, pitch_hz: f64, width_hz: f64) -> Self {
        let half = width_hz.max(50.0) / 2.0;
        Self::new(sideband, (pitch_hz - half).max(50.0), pitch_hz + half)
    }
}

impl Simple for SsbDemodNode {
    fn name(&self) -> &str {
        "ssb_demod"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Iq {
            return Err(common::Error::other("ssb_demod needs an IQ input"));
        }
        self.demod = SsbDemod::new(i.spec.rate, self.sideband, self.low_hz, self.high_hz);
        Ok(i.spec.with_kind(PortKind::Real))
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        self.demod.process(i.as_iq().unwrap(), o.real_mut());
        Ok(())
    }

    fn reset(&mut self) {
        self.demod.reset();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(LOW_HZ, self.low_hz, common::demod::AUDIO_EDGE_RANGE_HZ)
                .unit("Hz")
                .label("Filter low edge"),
            Param::float(HIGH_HZ, self.high_hz, common::demod::AUDIO_EDGE_RANGE_HZ)
                .unit("Hz")
                .label("Filter high edge"),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            LOW_HZ => self.low_hz = v.as_f64().unwrap_or(VOICE_LOW_HZ),
            HIGH_HZ => self.high_hz = v.as_f64().unwrap_or(VOICE_HIGH_HZ),
            _ => {
                return Err(common::Error::other(format!("ssb_demod: unknown parameter {name:?}")));
            }
        }
        self.demod = SsbDemod::new(self.demod_rate(), self.sideband, self.low_hz, self.high_hz);
        Ok(())
    }
}

impl SsbDemodNode {
    fn demod_rate(&self) -> f64 {
        48_000.0
    }
}

/// How much gain the control will apply before it stops, in dB.
const DEFAULT_MAX_GAIN_DB: f64 = 60.0;

pub const AGC_DECAY_RANGE_MS: std::ops::RangeInclusive<f64> = 50.0..=5_000.0;
pub const AGC_MAX_GAIN_RANGE_DB: std::ops::RangeInclusive<f64> = 0.0..=90.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AgcTune {
    pub decay_ms: Option<f64>,
    pub max_gain_db: f64,
}

impl Default for AgcTune {
    fn default() -> Self {
        Self { decay_ms: None, max_gain_db: DEFAULT_MAX_GAIN_DB }
    }
}

impl AgcTune {
    pub fn settings(self, s: &mut Settings) {
        if let Some(ms) = self.decay_ms {
            s.insert(RELEASE_MS.into(), ParamValue::Float(ms));
        }
        s.insert(MAX_GAIN_DB.into(), ParamValue::Float(self.max_gain_db));
    }
}

/// Automatic gain control on an audio stream.
pub struct AgcNode {
    attack_ms: f64,
    release_ms: f64,
    hang_ms: f64,
    max_gain_db: f32,
    enabled: bool,
    agc: Agc,
}

impl AgcNode {
    pub fn new(attack_ms: f64, release_ms: f64, hang_ms: f64) -> Self {
        Self {
            attack_ms,
            release_ms,
            hang_ms,
            max_gain_db: DEFAULT_MAX_GAIN_DB as f32,
            enabled: true,
            agc: Agc::new(48_000.0, attack_ms, release_ms, hang_ms),
        }
    }

    /// The times a mode asks for by name.
    pub fn preset(p: AgcPreset) -> Self {
        let (attack, release, hang) = p.times();
        Self::new(attack, release, hang)
    }
}

/// The gain behaviour a mode asks for by name, so a derived chain does not
/// have to restate three time constants to say "the one for speech".
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AgcPreset {
    /// Speech: fast enough to catch a syllable, slow enough not to pump.
    Voice,
    /// Morse: faster still, and a long hang so the gain does not ride up
    /// between characters.
    Cw,
}

impl AgcPreset {
    /// Attack, release and hang, in milliseconds.
    pub fn times(self) -> (f64, f64, f64) {
        match self {
            Self::Voice => (5.0, 500.0, 300.0),
            Self::Cw => (2.0, 1_000.0, 500.0),
        }
    }

    /// What a setting or a menu calls it, and what [`FromStr`] reads back.
    pub fn label(self) -> &'static str {
        match self {
            Self::Voice => "voice",
            Self::Cw => "cw",
        }
    }
}

impl std::str::FromStr for AgcPreset {
    type Err = common::Error;

    fn from_str(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "voice" => Ok(Self::Voice),
            "cw" => Ok(Self::Cw),
            other => Err(common::Error::other(format!("no gain preset called {other:?}"))),
        }
    }
}

impl std::fmt::Display for AgcPreset {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.label())
    }
}

impl AgcNode {
    /// Gain currently applied, or 0 dB when switched off.
    pub fn gain_db(&self) -> f32 {
        if self.enabled { self.agc.gain_db() } else { 0.0 }
    }

    pub fn set_enabled(&mut self, on: bool) {
        // Reset on the way back in, so switching it on does not apply a gain
        // worked out from a signal that was there a minute ago.
        if on && !self.enabled {
            self.agc.reset();
        }
        self.enabled = on;
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }
}

impl Simple for AgcNode {
    fn name(&self) -> &str {
        "agc"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Real {
            return Err(common::Error::other("agc needs a real input"));
        }
        self.agc = Agc::new(i.spec.rate, self.attack_ms, self.release_ms, self.hang_ms);
        self.agc.set_max_gain_db(self.max_gain_db);
        Ok(i.spec)
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, c: &mut NodeCtx<'_>) -> Result<()> {
        let out = o.real_mut();
        out.extend_from_slice(i.as_real().unwrap());
        if !self.enabled {
            return Ok(());
        }
        self.agc.process(out);
        // Reported rather than hidden: on a weak signal the gain is the
        // difference between "the band is dead" and "the receiver is deaf",
        // and only one of those is worth acting on.
        c.tag(Tag::new(c.sample_index, "agc_gain_db", TagValue::Float(self.agc.gain_db() as f64)));
        Ok(())
    }

    fn reset(&mut self) {
        self.agc.reset();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(ATTACK_MS, self.attack_ms, 0.5..=50.0).unit("ms").label("Attack"),
            Param::float(RELEASE_MS, self.release_ms, 50.0..=5_000.0)
                .unit("ms")
                .label("Release")
                .log(),
            Param::float(HANG_MS, self.hang_ms, 0.0..=2_000.0).unit("ms").label("Hang"),
            Param::float(MAX_GAIN_DB, self.max_gain_db as f64, 0.0..=90.0)
                .unit("dB")
                .label("Maximum gain"),
            Param::bool(ENABLED, self.enabled).label("Enabled"),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        let (attack, release, hang) = AgcPreset::Voice.times();
        match name {
            ATTACK_MS => self.attack_ms = v.as_f64().unwrap_or(attack),
            RELEASE_MS => self.release_ms = v.as_f64().unwrap_or(release),
            HANG_MS => self.hang_ms = v.as_f64().unwrap_or(hang),
            MAX_GAIN_DB => {
                self.max_gain_db = v.as_f64().unwrap_or(DEFAULT_MAX_GAIN_DB) as f32;
                self.agc.set_max_gain_db(self.max_gain_db);
                return Ok(());
            }
            ENABLED => {
                self.set_enabled(v.as_bool().unwrap_or(true));
                return Ok(());
            }
            _ => return Err(common::Error::other(format!("agc: unknown parameter {name:?}"))),
        }
        let rate = self.agc.rate();
        self.agc = Agc::new(rate, self.attack_ms, self.release_ms, self.hang_ms);
        self.agc.set_max_gain_db(self.max_gain_db);
        Ok(())
    }
}

pub struct NoiseBlankerNode {
    enabled: bool,
    threshold_db: f32,
    rate: f64,
    blanker: Option<Blanker>,
    blanked: f32,
}

impl NoiseBlankerNode {
    pub fn new(enabled: bool, threshold_db: f32) -> Self {
        Self { enabled, threshold_db, rate: 0.0, blanker: None, blanked: 0.0 }
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    pub fn threshold_db(&self) -> f32 {
        self.threshold_db
    }

    pub fn blanked(&self) -> f32 {
        if self.enabled { self.blanked } else { 0.0 }
    }

    fn set_enabled(&mut self, on: bool) {
        if on != self.enabled {
            self.enabled = on;
            self.blanker = None;
            self.blanked = 0.0;
        }
    }
}

impl Simple for NoiseBlankerNode {
    fn name(&self) -> &str {
        "noise_blanker"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Iq {
            return Err(common::Error::other("noise blanker needs IQ"));
        }
        if self.rate != i.spec.rate {
            self.rate = i.spec.rate;
            self.blanker = None;
        }
        Ok(i.spec)
    }

    fn latency(&self) -> u64 {
        match (self.enabled, self.rate > 0.0) {
            (true, true) => dsp::blanker::delay_at(self.rate) as u64,
            _ => 0,
        }
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        let iq = i.as_iq().unwrap_or(&[]);
        let out = o.iq_mut();
        out.extend_from_slice(iq);
        if !self.enabled || iq.is_empty() {
            return Ok(());
        }
        let (rate, db) = (self.rate, self.threshold_db);
        let b = self.blanker.get_or_insert_with(|| Blanker::new(rate, db));
        let fraction = b.process(out) as f32 / iq.len() as f32;
        let weight = (iq.len() as f64 / (rate * BLANKED_OVER_S)).min(1.0) as f32;
        self.blanked += (fraction - self.blanked) * weight;
        Ok(())
    }

    fn reset(&mut self) {
        self.blanker = None;
        self.blanked = 0.0;
    }

    fn params(&self) -> Vec<Param> {
        let (lo, hi) = dsp::blanker::THRESHOLD_RANGE_DB;
        vec![
            Param::bool(ENABLED, self.enabled).label("Enabled"),
            Param::float(THRESHOLD_DB, self.threshold_db as f64, lo as f64..=hi as f64)
                .unit("dB")
                .label("Over the average"),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            ENABLED => self.set_enabled(v.as_bool().unwrap_or(false)),
            THRESHOLD_DB => {
                self.threshold_db =
                    v.as_f64().map_or(dsp::blanker::DEFAULT_THRESHOLD_DB, |d| d as f32);
                if let Some(b) = &mut self.blanker {
                    b.set_threshold_db(self.threshold_db);
                }
            }
            _ => {
                return Err(common::Error::other(format!(
                    "noise_blanker: unknown parameter {name:?}"
                )));
            }
        }
        Ok(())
    }
}

const BLANKED_OVER_S: f64 = 0.5;

pub struct DenoiseNode {
    enabled: bool,
    depth_db: f32,
    denoiser: Denoiser,
}

impl DenoiseNode {
    pub fn new() -> Self {
        let depth_db = dsp::denoise::DEFAULT_DEPTH_DB;
        Self { enabled: false, depth_db, denoiser: Denoiser::new(48_000.0, depth_db) }
    }

    pub fn is_enabled(&self) -> bool {
        self.enabled
    }

    pub fn depth_db(&self) -> f32 {
        self.depth_db
    }

    pub fn set_enabled(&mut self, on: bool) {
        if on && !self.enabled {
            self.denoiser.reset();
        }
        self.enabled = on;
    }
}

impl Default for DenoiseNode {
    fn default() -> Self {
        Self::new()
    }
}

impl Simple for DenoiseNode {
    fn name(&self) -> &str {
        "denoise"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        match i.spec.kind {
            PortKind::Real => self.denoiser = Denoiser::new(i.spec.frame_rate(), self.depth_db),
            PortKind::Voice => {}
            other => {
                return Err(common::Error::other(format!(
                    "denoise takes audio or speech, not {other:?}"
                )));
            }
        }
        Ok(i.spec)
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, _c: &mut NodeCtx<'_>) -> Result<()> {
        match i {
            Payload::Voice(voices) => {
                for v in voices {
                    let mut v = v.clone();
                    if self.enabled && v.channels <= 1 {
                        if self.denoiser.rate() != v.rate {
                            self.denoiser = Denoiser::new(v.rate, self.depth_db);
                        }
                        self.denoiser.process(&mut v.pcm);
                    }
                    o.voice_mut().push(v);
                }
            }
            _ => {
                let out = o.real_mut();
                out.extend_from_slice(i.as_real().unwrap_or_default());
                if self.enabled {
                    self.denoiser.process(out);
                }
            }
        }
        Ok(())
    }

    fn reset(&mut self) {
        self.denoiser.reset();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(ENABLED, self.enabled).label("Enabled"),
            Param::float(DEPTH_DB, self.depth_db as f64, dsp::denoise::DEPTH_RANGE_DB)
                .unit("dB")
                .label("Depth"),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            ENABLED => self.set_enabled(v.as_bool().unwrap_or(false)),
            DEPTH_DB => {
                self.depth_db = v.as_f64().unwrap_or(dsp::denoise::DEFAULT_DEPTH_DB as f64) as f32;
                self.denoiser.set_depth_db(self.depth_db);
            }
            _ => return Err(common::Error::other(format!("denoise: unknown parameter {name:?}"))),
        }
        Ok(())
    }
}

/// How a squelch decides whether a channel is busy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SquelchKind {
    /// Noise above the speech band against everything below it. For FM.
    Noise,
    /// Plain audio level. For everything else.
    Level,
}

impl SquelchKind {
    /// What a setting or a menu calls it, and what [`FromStr`] reads back.
    pub fn label(self) -> &'static str {
        match self {
            Self::Noise => "noise",
            Self::Level => "level",
        }
    }
}

impl std::str::FromStr for SquelchKind {
    type Err = common::Error;

    fn from_str(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "noise" => Ok(Self::Noise),
            "level" => Ok(Self::Level),
            other => Err(common::Error::other(format!("no squelch measurement called {other:?}"))),
        }
    }
}

impl std::fmt::Display for SquelchKind {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.label())
    }
}

/// Where a squelch opens by default, in dB on whatever it measures: the
/// level at which narrowband FM speech becomes intelligible.
pub const DEFAULT_SQUELCH_DB: f32 = 9.0;

/// How far the level has to fall below the threshold before the mute closes
/// again, in dB.
const DEFAULT_HYSTERESIS_DB: f64 = 3.0;

/// Where the coded squelch is filtered out of the audio, in hertz, and how
/// steeply.
///
/// Above the highest CTCSS tone, 254.1 Hz, and below anything a transmitter
/// sends: a radio filters its microphone at 300 Hz before it modulates, so
/// nothing that was said is lost. One pole leaves a tone ten decibels down
/// and still audible as a rumble under every over; three put it thirty down.
const TONE_HZ: f64 = 300.0;
const TONE_POLES: usize = 3;

/// Mute a channel with nothing on it, or with the wrong people on it.
///
/// Both halves of what a radio's squelch does. The first is the obvious one:
/// nothing on the channel, nothing on the speaker. The second is the coded
/// squelch every analogue radio sends, a CTCSS tone or a DCS code under the
/// speech, which is how two groups share a frequency without hearing each
/// other. Reading it here rather than further down the chain is what lets a
/// channel be set to one group and stay shut for the rest, and it is the last
/// point at which the tone is wanted: it goes out of the audio on the way
/// through, so nothing downstream carries it into a speaker, a recording, a
/// transcriber or a gain control.
pub struct SquelchNode {
    kind: SquelchKind,
    threshold_db: f32,
    hysteresis_db: f32,
    squelch: Squelch,
    meter: NoiseMeter,
    open: bool,
    measured: f32,
    /// The coded squelch: a tone, or a code, whichever the group uses.
    ctcss: dsp::ctcss::Ctcss,
    dcs: dsp::dcs::Dcs,
    /// What is being sent now: a tone, or a code.
    code: Option<dsp::squelch::Coded>,
    /// The code this channel is set to, or `None` for whoever is there.
    want: Option<dsp::squelch::Coded>,
    filter_tones: bool,
    tone_filter: [dsp::filter::Biquad; TONE_POLES],
}

/// How long the mute takes to open or close, in milliseconds.
///
/// Five was a click on every transmission when the threshold sat near the
/// signal's own level; twenty is short enough not to swallow the first
/// syllable and long enough that the edge is a fade rather than a step.
const RAMP_MS: f64 = 20.0;

impl SquelchNode {
    pub fn new(kind: SquelchKind, threshold_db: f32) -> Self {
        Self {
            kind,
            threshold_db,
            hysteresis_db: DEFAULT_HYSTERESIS_DB as f32,
            squelch: Squelch::new(
                48_000.0,
                threshold_db,
                threshold_db - DEFAULT_HYSTERESIS_DB as f32,
                RAMP_MS,
            ),
            meter: NoiseMeter::new(48_000.0, 4_000.0),
            open: false,
            measured: -120.0,
            ctcss: dsp::ctcss::Ctcss::new(48_000.0),
            dcs: dsp::dcs::Dcs::new(48_000.0),
            code: None,
            want: None,
            filter_tones: true,
            tone_filter: [dsp::filter::Biquad::design(
                dsp::filter::Response::Highpass,
                48_000.0,
                TONE_HZ,
                0.707,
            ); TONE_POLES],
        }
    }

    /// The coded squelch heard now.
    pub fn code(&self) -> Option<dsp::squelch::Coded> {
        self.code
    }

    /// Whether what is being sent is what this channel is set to.
    ///
    /// An empty setting hears everybody, which is what a receiver is for: a
    /// scanner that stayed shut until it was told a code would hear nothing
    /// at all on a channel nobody had set up.
    fn wanted(&self) -> bool {
        self.want.is_none() || self.want == self.code
    }

    /// Narrowband FM, at the level where a signal becomes intelligible.
    pub fn fm() -> Self {
        Self::new(SquelchKind::Noise, DEFAULT_SQUELCH_DB)
    }

    pub fn is_open(&self) -> bool {
        self.open
    }

    /// What the squelch measured on the last block, in dB.
    pub fn measured_db(&self) -> f32 {
        self.measured
    }

    /// Where the squelch opens, in dB on whatever it is measuring.
    pub fn threshold_db(&self) -> f32 {
        self.threshold_db
    }

    pub fn set_threshold_db(&mut self, db: f32) {
        self.threshold_db = db;
        self.squelch.set_thresholds(db, db - self.hysteresis_db);
    }

    /// What the threshold means for this squelch, for a control to label.
    pub fn kind(&self) -> SquelchKind {
        self.kind
    }
}

impl Simple for SquelchNode {
    fn name(&self) -> &str {
        "squelch"
    }

    fn negotiate(&mut self, i: &PortSpec) -> Result<StreamSpec> {
        if i.spec.kind != PortKind::Real {
            return Err(common::Error::other("squelch needs a real input"));
        }
        self.squelch = Squelch::new(
            i.spec.rate,
            self.threshold_db,
            self.threshold_db - self.hysteresis_db,
            RAMP_MS,
        );
        self.meter = NoiseMeter::new(i.spec.rate, 4_000.0);
        // Both detectors decimate to a kilohertz of their own, so reading
        // them here, on the discriminator's own rate, costs a running sum
        // per sample and nothing else.
        self.ctcss = dsp::ctcss::Ctcss::new(i.spec.rate);
        self.dcs = dsp::dcs::Dcs::new(i.spec.rate);
        self.tone_filter = [dsp::filter::Biquad::design(
            dsp::filter::Response::Highpass,
            i.spec.rate,
            TONE_HZ,
            0.707,
        ); TONE_POLES];
        Ok(i.spec)
    }

    fn process(&mut self, i: &Payload, o: &mut Payload, c: &mut NodeCtx<'_>) -> Result<()> {
        let input = i.as_real().unwrap();
        let measured = match self.kind {
            SquelchKind::Noise => self.meter.measure(input),
            SquelchKind::Level => dsp::squelch::level_db(input),
        };
        // The coded squelch, read off the audio as it arrived. Both
        // detectors are fed every block whatever the other one says: they
        // hold windows half a second long, and one starved of a block while
        // the other answered had a hole in it.
        //
        // A transmitter sends one or the other, never both, so hearing both
        // means one of them is wrong. DCS wins: it is data with a Golay
        // check and a table of 104 words behind it, while a tone is a line
        // in a band a voice also occupies. A DCS code's own waveform puts
        // energy at 58 and 76 Hz, which is in the tone set, so this is the
        // ordinary case on a channel using DCS rather than a rare one.
        let code = self.dcs.push(input);
        let tone = self.ctcss.push(input);
        let read = match (code, tone, self.dcs.code()) {
            (Some(c), _, _) => Some(dsp::squelch::Coded::Dcs(c.digits)),
            (None, Some(t), None) => Some(dsp::squelch::Coded::Tone(t.index)),
            _ => None,
        };
        if let Some(read) = read {
            self.code = Some(read);
            c.tag(Tag::new(c.sample_index, "squelch_code", TagValue::Text(read.label())));
        }
        // The coded squelch is the other half of the decision, and it is the
        // squelch's own: a channel set to one group stays shut for another
        // however loud that other group is.
        self.squelch.mute(!self.wanted());
        self.open = self.squelch.update(measured, input.len());
        // The smoothed figure, not the raw one. The meter exists to set the
        // threshold against, and a bar that jumps either side of a line the
        // audio is not crossing makes the control look broken.
        self.measured = self.squelch.level_db();
        let out = o.real_mut();
        match self.filter_tones {
            true => out.extend(
                input.iter().map(|s| self.tone_filter.iter_mut().fold(*s, |x, b| b.process(x))),
            ),
            false => out.extend_from_slice(input),
        }
        // Muted on the decision rather than on the measurement, so a channel
        // set to a code stays shut while the wrong group is on it.
        self.squelch.apply(out);
        let at = c.sample_index;
        c.tag(Tag::new(at, "squelch_open", TagValue::Int(self.open as i64)));
        c.tag(Tag::new(at, "squelch_db", TagValue::Float(measured as f64)));
        Ok(())
    }

    fn reset(&mut self) {
        self.squelch.reset();
        self.meter.reset();
        self.ctcss.reset();
        self.dcs.reset();
        for b in &mut self.tone_filter {
            b.reset();
        }
        self.code = None;
        self.open = false;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(THRESHOLD_DB, self.threshold_db as f64, -100.0..=40.0)
                .unit("dB")
                .label("Threshold"),
            Param::float(HYSTERESIS_DB, self.hysteresis_db as f64, 0.0..=20.0)
                .unit("dB")
                .label("Hysteresis"),
            Param::text("code", self.want.map(|c| c.label()).unwrap_or_default())
                .label("Only this group"),
            Param::bool("filter_tones", self.filter_tones).label("Filter the coded squelch out"),
        ]
    }

    fn set_param(&mut self, name: &str, v: ParamValue) -> Result<()> {
        match name {
            THRESHOLD_DB => {
                self.threshold_db = v.as_f64().unwrap_or(DEFAULT_SQUELCH_DB as f64) as f32
            }
            HYSTERESIS_DB => {
                self.hysteresis_db = v.as_f64().unwrap_or(DEFAULT_HYSTERESIS_DB) as f32
            }
            "code" => {
                let said = v.as_str().unwrap_or_default().trim().to_string();
                self.want = match said.is_empty() {
                    true => None,
                    false => Some(said.parse().map_err(|()| {
                        common::Error::other(format!(
                            "squelch: {said:?} is neither a CTCSS tone nor a DCS code"
                        ))
                    })?),
                };
                return Ok(());
            }
            "filter_tones" => {
                self.filter_tones = v.as_bool().unwrap_or(self.filter_tones);
                return Ok(());
            }
            _ => return Err(common::Error::other(format!("squelch: unknown parameter {name:?}"))),
        }
        self.squelch.set_thresholds(self.threshold_db, self.threshold_db - self.hysteresis_db);
        Ok(())
    }
}

/// What the registry knows about these stages, and how it builds one.
///
/// The description sits beside the node it describes so that a default is
/// spelled once: the registry used to restate the discriminator's deviation
/// and the de-emphasis time constant, and either could be changed here
/// without the other following.
pub const MIXER: StageDesc = StageDesc {
    name: "mixer",
    summary: "Shift the signal in frequency, to bring an off-centre \
              carrier to baseband and away from the DC spur",
    category: Category::Filter,
    feeds_bus: false,
};

pub fn build_mixer(s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(MixerNode::new(s.f64_or(SHIFT_HZ, 0.0))))
}

pub const DECIMATE: StageDesc = StageDesc {
    name: "decimate",
    summary: "Lowpass and reduce the sample rate of an IQ stream",
    category: Category::Filter,
    feeds_bus: false,
};

pub fn build_decimate(s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(DecimateNode::new(s.i64_or(FACTOR, 1).max(1) as usize)))
}

pub const REAL_DECIMATE: StageDesc = StageDesc {
    name: "real_decimate",
    summary: "Reduce the sample rate of a real stream, for audio",
    category: Category::Filter,
    feeds_bus: false,
};

pub fn build_real_decimate(s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(RealDecimateNode::new(s.i64_or(FACTOR, 1).max(1) as usize)))
}

pub const ENVELOPE: StageDesc = StageDesc {
    name: "envelope",
    summary: "Complex magnitude; the input an OOK pulse detector needs",
    category: Category::Demod,
    feeds_bus: false,
};

pub fn build_envelope(_s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(EnvelopeNode))
}

pub const FM_DEMOD: StageDesc = StageDesc {
    name: "fm_demod",
    summary: "Quadrature frequency discriminator, for FM and FSK",
    category: Category::Demod,
    feeds_bus: false,
};

pub fn build_fm_demod(s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(FmDemodNode::new(s.f64_or(DEVIATION_HZ, WIDE_DEVIATION_HZ))))
}

pub const DEEMPHASIS: StageDesc = StageDesc {
    name: "deemphasis",
    summary: "Undo broadcast FM pre-emphasis (50 us in Europe, 75 in the Americas)",
    category: Category::Filter,
    feeds_bus: false,
};

pub fn build_deemphasis(s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(DeemphasisNode::new(s.f64_or(TAU_US, EUROPE_TAU_US))))
}

pub const SSB_DEMOD: StageDesc = StageDesc {
    name: "ssb_demod",
    summary: "Demodulate one sideband, or a narrow slice of it for CW",
    category: Category::Demod,
    feeds_bus: false,
};

pub fn build_ssb_demod(s: &Settings) -> Result<Box<dyn Node>> {
    let sideband = s.str_or(SIDEBAND, Sideband::Upper.label()).parse().unwrap_or(Sideband::Upper);
    // A CW filter is the same stage with its passband put around the pitch
    // the operator hears rather than around speech.
    if s.get(PITCH_HZ).is_some() {
        return Ok(Box::new(SsbDemodNode::cw(
            sideband,
            s.f64_or(PITCH_HZ, 700.0),
            s.f64_or(WIDTH_HZ, 500.0),
        )));
    }
    Ok(Box::new(SsbDemodNode::new(
        sideband,
        s.f64_or(LOW_HZ, VOICE_LOW_HZ),
        s.f64_or(HIGH_HZ, VOICE_HIGH_HZ),
    )))
}

pub const HIGH_BLEND: StageDesc = StageDesc {
    name: "high_blend",
    summary: "Roll the top off audio in proportion to the noise on it, \
              so a weak channel hisses less",
    category: Category::Audio,
    feeds_bus: false,
};

pub fn build_high_blend(_s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(HighBlendNode::new()))
}

pub const AGC: StageDesc = StageDesc {
    name: "agc",
    summary: "Hold audio at a usable level without riding the volume control",
    category: Category::Audio,
    feeds_bus: false,
};

pub fn build_agc(s: &Settings) -> Result<Box<dyn Node>> {
    let preset = s.str_or(PRESET, "").parse::<AgcPreset>().unwrap_or(AgcPreset::Voice);
    let (attack, release, hang) = preset.times();
    let mut n = AgcNode::new(
        s.f64_or(ATTACK_MS, attack),
        s.f64_or(RELEASE_MS, release),
        s.f64_or(HANG_MS, hang),
    );
    if let Some(v) = s.get(MAX_GAIN_DB) {
        Node::set_param(&mut n, MAX_GAIN_DB, v.clone())?;
    }
    Ok(Box::new(n))
}

pub const NOISE_BLANKER: StageDesc = StageDesc {
    name: "noise_blanker",
    summary: "Cut ignition, power line and switching supply clicks out of IQ \
              before a channel filter smears them",
    category: Category::Filter,
    feeds_bus: false,
};

pub fn build_noise_blanker(s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(NoiseBlankerNode::new(
        s.bool_or(ENABLED, false),
        s.f64_or(THRESHOLD_DB, dsp::blanker::DEFAULT_THRESHOLD_DB as f64) as f32,
    )))
}

pub const DENOISE: StageDesc = StageDesc {
    name: "denoise",
    summary: "Take the steady hiss out of what the speaker plays, leaving speech and tones",
    category: Category::Audio,
    feeds_bus: false,
};

pub fn build_denoise(_s: &Settings) -> Result<Box<dyn Node>> {
    Ok(Box::new(DenoiseNode::new()))
}

pub const SQUELCH: StageDesc = StageDesc {
    name: "squelch",
    summary: "Mute a channel with nothing on it, by noise for FM or by level",
    category: Category::Audio,
    feeds_bus: false,
};

pub fn build_squelch(s: &Settings) -> Result<Box<dyn Node>> {
    let kind = s.str_or(KIND, SquelchKind::Noise.label()).parse().unwrap_or(SquelchKind::Noise);
    let mut n = SquelchNode::new(kind, s.f64_or(THRESHOLD_DB, DEFAULT_SQUELCH_DB as f64) as f32);
    for name in ["code", "filter_tones"] {
        if let Some(v) = s.get(name) {
            Node::set_param(&mut n, name, v.clone())?;
        }
    }
    Ok(Box::new(n))
}

#[cfg(test)]
mod mixer_tests {
    use super::*;

    fn spec(rate: f64) -> PortSpec {
        PortSpec { spec: StreamSpec { kind: PortKind::Iq, rate, ..Default::default() }, latency: 0 }
    }

    fn block(n: &mut MixerNode, len: usize) -> Vec<common::C32> {
        let input = Payload::Iq(vec![common::C32::new(1.0, 0.0); len]);
        let mut out = Payload::empty_of(PortKind::Iq);
        let (mut ev, mut tg) = (Vec::new(), Vec::new());
        let ins = [spec(1_000.0)];
        let ctx = &mut NodeCtx::new(0, &ins, &[], &mut ev, &mut tg);
        Simple::process(n, &input, &mut out, ctx).unwrap();
        out.as_iq().unwrap().to_vec()
    }

    /// A shift set while the graph runs moves the signal.
    ///
    /// It did not: the oscillator was only given its step at negotiation, so
    /// a shift changed by hand set a number nothing read and the samples came
    /// out where they went in. The transmit chain's offset is this setting.
    #[test]
    fn a_shift_set_after_negotiation_reaches_the_samples() {
        let mut n = MixerNode::new(0.0);
        Simple::negotiate(&mut n, &spec(1_000.0)).unwrap();
        let flat = block(&mut n, 8);
        assert!(flat.iter().all(|s| s.im.abs() < 1e-6), "nothing shifted and it moved: {flat:?}");

        Simple::set_param(&mut n, SHIFT_HZ, ParamValue::Float(250.0)).unwrap();
        let turned = block(&mut n, 8);
        // 250 Hz at 1 kS/s is a quarter turn per sample, so the fourth sample
        // is back where the first was and the second is on the imaginary axis.
        assert!((turned[1].im.abs() - 1.0).abs() < 0.01, "{:?}", turned[1]);
        assert!((turned[4].re - turned[0].re).abs() < 0.01, "{:?}", turned[4]);
    }
}

#[cfg(test)]
mod squelch_tests {
    use super::*;
    use pipeline::node::Node;
    use pipeline::port::{Tag, TagValue};

    const RATE: f64 = 24_000.0;

    fn node() -> SquelchNode {
        let mut n = SquelchNode::fm();
        let spec = StreamSpec {
            kind: PortKind::Real,
            rate: RATE,
            center: common::Hz(145_500_000),
            channels: 1,
            ..Default::default()
        };
        Simple::negotiate(&mut n, &PortSpec { spec, latency: 0 }).expect("audio in, audio out");
        n
    }

    /// One block through, answering with the audio and the tags it published.
    fn run(n: &mut dyn Node, pcm: &[f32]) -> (Vec<f32>, Vec<Tag>) {
        let spec =
            StreamSpec { kind: PortKind::Real, rate: RATE, channels: 1, ..Default::default() };
        let ins = [PortSpec { spec, latency: 0 }];
        let (tags, mut events, mut new_tags) = (Vec::new(), Vec::new(), Vec::new());
        let mut out = [Payload::Real(Vec::new())];
        let mut ctx = NodeCtx::new(0, &ins, &tags, &mut events, &mut new_tags);
        ctx.block_seconds = pcm.len() as f64 / RATE;
        Node::process(n, &[&Payload::Real(pcm.to_vec())], &mut out, &mut ctx).expect("a block");
        (out[0].as_real().unwrap_or(&[]).to_vec(), new_tags)
    }

    /// Speech, as a voice on a channel measures: a pitch that moves, with
    /// harmonics, and nothing under 150 Hz.
    fn talking(seconds: f64) -> Vec<f32> {
        let n = (RATE * seconds) as usize;
        let mut phase = [0.0f64; 11];
        (0..n)
            .map(|i| {
                let t = i as f64 / RATE;
                let pitch = 190.0 + 40.0 * (std::f64::consts::TAU * 2.0 * t).sin();
                let mut v = 0.0;
                for (h, ph) in phase.iter_mut().enumerate().skip(1) {
                    *ph += std::f64::consts::TAU * pitch * h as f64 / RATE;
                    v += ph.sin() / h as f64;
                }
                (v * 0.2) as f32
            })
            .collect()
    }

    fn with_tone(voice: &[f32], hz: f64, amp: f32) -> Vec<f32> {
        voice
            .iter()
            .enumerate()
            .map(|(i, s)| s + (std::f64::consts::TAU * hz * i as f64 / RATE).sin() as f32 * amp)
            .collect()
    }

    fn with_code(voice: &[f32], code: u16) -> Vec<f32> {
        let word = dsp::dcs::word_of(code);
        let per_bit = RATE / dsp::dcs::BAUD;
        voice
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let bit = (i as f64 / per_bit) as usize % 23;
                s + if word >> bit & 1 == 1 { 0.2 } else { -0.2 }
            })
            .collect()
    }

    fn said(tags: &[Tag]) -> Option<String> {
        tags.iter().find_map(|t| match (t.key, &t.value) {
            ("squelch_code", TagValue::Text(c)) => Some(c.clone()),
            _ => None,
        })
    }

    /// The group a radio is in, off its coded squelch: a tone or a code,
    /// under the speech, which is the only identity most analogue traffic
    /// carries at all.
    #[test]
    fn the_coded_squelch_says_which_group_it_is() {
        let voice = talking(2.0);

        // CTCSS: a tone under the voice, as a PMR446 handheld sends it.
        let mut n = node();
        let (_, tags) = run(&mut n, &with_tone(&voice, 141.3, 0.2));
        assert_eq!(said(&tags).as_deref(), Some("141.3"));
        assert_eq!(n.code().map(|c| c.label()).as_deref(), Some("141.3"));

        // DCS: the same, with a code instead of a tone.
        let mut n = node();
        let (_, tags) = run(&mut n, &with_code(&voice, 23));
        assert_eq!(said(&tags).as_deref(), Some("D023"));

        // And an over with neither is in no group rather than the nearest
        // tone to somebody's voice.
        let mut n = node();
        let (_, tags) = run(&mut n, &voice);
        assert_eq!(said(&tags), None);
        assert_eq!(n.code(), None);
    }

    /// A channel using DCS reports the code and not a tone.
    ///
    /// The two are never sent together, so hearing both means one is wrong,
    /// and the code is the one with a check behind it. It matters because a
    /// DCS waveform is a 134.4 bps square wave whose own components land in
    /// the tone set: on a channel using DCS, a tone detector has something
    /// to find on every over.
    #[test]
    fn a_code_wins_over_a_tone() {
        let mut n = node();
        let voice = talking(2.0);
        let both = with_tone(&with_code(&voice, 23), 141.3, 0.1);
        let (_, tags) = run(&mut n, &both);
        assert_eq!(said(&tags).as_deref(), Some("D023"), "a tone was reported over a checked code");
    }

    /// The tone does not come out the other side.
    ///
    /// This is the one stage that wants it, so it is the stage that takes it
    /// away: everything downstream is worse for carrying it, from the gain
    /// control to the speaker to what a transcriber hears between words.
    #[test]
    fn the_tone_is_not_in_the_audio_that_comes_out() {
        let voice = talking(2.0);
        let mut n = node();
        let (out, _) = run(&mut n, &with_tone(&voice, 141.3, 0.2));
        // How much of the block is at the tone's frequency, against how much
        // of it is speech.
        let energy = |buf: &[f32], hz: f64| -> f64 {
            let (mut re, mut im) = (0.0f64, 0.0f64);
            for (i, s) in buf.iter().enumerate() {
                let a = std::f64::consts::TAU * hz * i as f64 / RATE;
                re += *s as f64 * a.cos();
                im += *s as f64 * a.sin();
            }
            (re * re + im * im).sqrt() / buf.len() as f64
        };
        let half = out.len() / 2;
        let sent = with_tone(&voice, 141.3, 0.2);
        let (was, now) = (energy(&sent[half..], 141.3), energy(&out[half..], 141.3));
        assert!(now * 20.0 < was, "the tone went in at {was:.4} and came out at {now:.4}");
        // And the speech is still there. The filter cuts at 300 Hz, so this
        // voice's own 190 Hz fundamental goes with the tone, which is what an
        // FM transmitter does to it before it modulates anyway.
        let peak = out[half..].iter().fold(0.0f32, |a, s| a.max(s.abs()));
        assert!(peak > 0.05, "the speech went with it, at a peak of {peak:.3}");
    }

    /// A channel set to one group stays shut for another.
    ///
    /// The half of a squelch a level cannot do: two groups share the
    /// frequency, both are loud, and only one of them is yours.
    #[test]
    fn a_channel_set_to_a_code_hears_only_that_group() {
        let voice = talking(2.0);
        let mut n = node();
        Simple::set_param(&mut n, "code", ParamValue::Text("D023".into())).unwrap();
        let (out, _) = run(&mut n, &with_code(&voice, 23));
        assert!(out.iter().any(|s| s.abs() > 0.01), "the channel's own group was muted");

        let mut n = node();
        Simple::set_param(&mut n, "code", ParamValue::Text("D023".into())).unwrap();
        let (out, _) = run(&mut n, &with_code(&voice, 25));
        assert!(out.iter().all(|s| s.abs() < 0.01), "somebody else's group came through");

        // With nothing set, everybody is heard: a receiver told no code is a
        // receiver, not a radio waiting to be programmed.
        let mut n = node();
        let (out, _) = run(&mut n, &with_code(&voice, 25));
        assert!(out.iter().any(|s| s.abs() > 0.01), "an unset channel muted a signal");
    }

    /// A tone the channel is recalled with is the tone it opens on.
    ///
    /// The saved half of the same decision: a memory carries the tone a
    /// repeater sends, and the stage is built with it rather than set by
    /// hand afterwards.
    #[test]
    fn a_squelch_built_with_a_tone_opens_on_that_tone_alone() {
        let voice = talking(2.0);
        let mut s = Settings::new();
        s.insert("kind".into(), ParamValue::Text(SquelchKind::Noise.label().into()));
        s.insert("threshold_db".into(), ParamValue::Float(DEFAULT_SQUELCH_DB as f64));
        s.insert("code".into(), ParamValue::Text("88.5".into()));
        let built = |s: &Settings| {
            let mut n = build_squelch(s).expect("a squelch");
            let spec = StreamSpec {
                kind: PortKind::Real,
                rate: RATE,
                center: common::Hz(145_500_000),
                channels: 1,
                ..Default::default()
            };
            Node::negotiate(n.as_mut(), &[PortSpec { spec, latency: 0 }]).expect("audio in");
            n
        };

        let mut n = built(&s);
        let (out, _) = run(n.as_mut(), &with_tone(&voice, 88.5, 0.2));
        assert!(out.iter().any(|v| v.abs() > 0.01), "the channel's own tone was muted");

        let mut n = built(&s);
        let (out, _) = run(n.as_mut(), &with_tone(&voice, 141.3, 0.2));
        assert!(out.iter().all(|v| v.abs() < 0.01), "the next town's tone came through");

        // A number no radio offers is refused rather than quietly heard as
        // everybody: a codeplug typed wrong is a channel that would open on
        // whatever is there.
        s.insert("code".into(), ParamValue::Text("89.2".into()));
        assert!(build_squelch(&s).is_err(), "89.2 Hz is not a tone any radio sends");
    }
}

#[cfg(test)]
mod blanker_tests {
    use super::*;
    use common::C32;

    const RATE: f64 = 240_000.0;

    fn negotiated(on: bool) -> NoiseBlankerNode {
        let mut n = NoiseBlankerNode::new(on, dsp::blanker::DEFAULT_THRESHOLD_DB);
        let spec = StreamSpec { kind: PortKind::Iq, rate: RATE, ..Default::default() };
        Simple::negotiate(&mut n, &PortSpec { spec, latency: 0 }).unwrap();
        n
    }

    fn clicking(len: usize) -> Vec<C32> {
        (0..len)
            .map(|k| match k % 2_400 {
                1_200 => C32::new(3.0, 0.0),
                _ => C32::new(0.01, 0.0),
            })
            .collect()
    }

    fn run(n: &mut NoiseBlankerNode, iq: &[C32]) -> Vec<C32> {
        let input = Payload::Iq(iq.to_vec());
        let mut out = Payload::empty_of(PortKind::Iq);
        let (mut ev, mut tg) = (Vec::new(), Vec::new());
        let spec = StreamSpec { kind: PortKind::Iq, rate: RATE, ..Default::default() };
        let ins = [PortSpec { spec, latency: 0 }];
        let ctx = &mut NodeCtx::new(0, &ins, &[], &mut ev, &mut tg);
        Simple::process(n, &input, &mut out, ctx).unwrap();
        out.as_iq().unwrap().to_vec()
    }

    #[test]
    fn switched_off_it_passes_the_clicks_and_reports_nothing() {
        let mut n = negotiated(false);
        let iq = clicking(24_000);
        assert_eq!(run(&mut n, &iq), iq);
        assert_eq!(n.blanked(), 0.0);
        assert_eq!(Simple::latency(&n), 0);
    }

    #[test]
    fn switched_on_it_bridges_one_click_in_2400_and_reports_a_percent() {
        let mut n = negotiated(false);
        Simple::set_param(&mut n, ENABLED, ParamValue::Bool(true)).unwrap();
        assert_eq!(Simple::latency(&n), 49);
        let iq = clicking(RATE as usize);
        let mut left = 0;
        for c in iq.chunks(4_800) {
            left += run(&mut n, c).iter().filter(|s| s.norm() > 0.02).count();
        }
        assert_eq!(left, 0, "a click got through");
        let pct = n.blanked() * 100.0;
        assert!((0.9..1.2).contains(&pct), "{pct:.2} % blanked, 25 samples of every 2400");
        Simple::set_param(&mut n, ENABLED, ParamValue::Bool(false)).unwrap();
        assert_eq!(n.blanked(), 0.0);
    }

    #[test]
    fn it_refuses_audio() {
        let mut n = NoiseBlankerNode::new(true, 18.0);
        let spec = StreamSpec { kind: PortKind::Real, rate: RATE, ..Default::default() };
        assert!(Simple::negotiate(&mut n, &PortSpec { spec, latency: 0 }).is_err());
    }
}
