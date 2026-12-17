//! LoRa: chirp spread spectrum, the physical layer of LoRaWAN and Meshtastic.
//!
//! A LoRa symbol is one linear sweep across the channel that wraps back to
//! the bottom part way through, and where it wraps is the symbol's value.
//! Multiplying by a sweep of the opposite slope, dechirping, turns the whole
//! symbol into a single tone whose bin is that value, so a transmission
//! spread over 250 kHz collapses into one line of an FFT. That is why LoRa
//! reads below the noise floor and why an energy detector never sees it: the
//! processing gain is 10*log10(2^SF), 33 dB at SF11, and none of it exists
//! until the dechirp has happened.
//!
//! A packet opens with a run of plain upchirps, then two symbols carrying the
//! network's sync word, then two and a quarter downchirps. Those give
//! everything the receiver needs before the first data symbol: the upchirps
//! fix the symbol clock, and comparing an upchirp's bin with a downchirp's
//! separates carrier offset from timing offset, because a frequency error
//! moves both the same way and a timing error moves them apart.
//!
//! This works two samples per chip, so the caller resamples the channel to
//! twice the bandwidth first. One sample per chip is enough in principle and
//! is not enough in practice: at that rate the signal fills the whole Nyquist
//! band, so the decimating filter has to cut exactly at the band edge and
//! either takes the top of the sweep with it or folds the neighbours in. Two
//! samples give the filter somewhere to roll off, and the second half of the
//! spectrum is folded back onto the first before the peak is picked, which
//! is where the energy at the edges comes back.
//!
//! Verified against two off-air Meshtastic transmissions at SF11 over 250
//! kHz, recorded 128 seconds apart from different nodes, both of which come
//! out with a valid header checksum and a valid payload CRC. Spreading
//! factors other than 11 and low data rate optimisation are implemented but
//! have not met a real transmission here.

use crate::FirDecim;
use common::C32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// Spreading factors LoRa defines, and that this can be pointed at.
///
/// SF5 and SF6 only carry an implicit header, so a receiver has to be told
/// the length, coding rate and CRC that a header would otherwise have said.
/// They are what ExpressLRS and other latency-sensitive links use.
pub const SPREADING_FACTORS: std::ops::RangeInclusive<u8> = 5..=12;

/// The spreading factors searched when nothing says which one to expect.
///
/// Not all of them: see [`peak_min_for`]. The margin between a real symbol
/// and noise closes as the factor falls, so scanning for SF5 blind would open
/// on noise, and a source that says nothing about its spreading factor is far
/// more likely to be one of these. Pin the factor to read a lower one.
pub const SCANNED_SPREADING_FACTORS: std::ops::RangeInclusive<u8> = 7..=12;

/// The peak-to-mean floor that suits a spreading factor.
///
/// A dechirped symbol stands over the noise in proportion to the chips in it,
/// so a threshold that suits SF7's 128 chips starves SF5's 32: a synthesised
/// SF5 packet here found its preamble and its sync word and then yielded no
/// data symbols at all, because every one of them fell under the floor. It
/// reads correctly at 4.0.
///
/// The catch, and the reason the low factors are not scanned for by default,
/// is that noise gives three or four whatever the spreading factor. At SF7
/// and above the gap is wide; at SF5 there is almost none left.
pub fn peak_min_for(sf: u8) -> f32 {
    if sf <= 5 { 4.0 } else { 10.0 }
}

/// Downchirps between the sync word and the first data symbol. The quarter
/// is not a rounding: the standard puts the payload a quarter of a symbol
/// into the third one.
const DOWNCHIRPS: f64 = 2.25;

/// Sync word symbols sit at eight times the nibble, so a sync word of 0x2B
/// is a pair of symbols at 16 and 88.
const SYNC_STEP: u16 = 8;

/// Samples per chip the demodulator works at.
pub const OVERSAMPLE: usize = 2;

#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// Spreading factor, 7 to 12. One symbol is 2^sf samples here.
    pub sf: u8,
    /// Peak to mean below which a dechirped window is not a chirp.
    ///
    /// Noise gives three or four whatever the spreading factor, and a clean
    /// SF11 symbol three hundred, so the floor between them is wide. It is
    /// set low anyway because a carrier half a bin off nominal, which is the
    /// worst case and not a rare one, scatters most of the peak into its
    /// neighbours: at SF7 that took a synthetic preamble from hundreds to
    /// twenty four.
    pub peak_min: f32,
    /// Preamble symbols that must agree on a bin before a packet is claimed.
    pub preamble_min: usize,
    /// Symbols to read after the header before giving up on a packet whose
    /// end never falls below `peak_min`.
    pub max_symbols: usize,
    /// Read the band the other way up.
    ///
    /// The SX1280 puts LoRa on 2.4 GHz with I and Q swapped against the
    /// SX127x convention, so its preamble is a run of downchirps to a
    /// receiver built for 868 MHz and a dechirper that expects upchirps finds
    /// nothing whatever the spreading factor. That is not a property of the
    /// capture or of the tuner, so it belongs here rather than in a caller
    /// that remembers to conjugate.
    pub inverted: bool,
}

impl Config {
    /// The configuration for one spreading factor, with the detection floor
    /// that suits it. Prefer this to setting `sf` on [`Config::default`],
    /// which keeps SF7's floor whatever the factor.
    pub fn for_sf(sf: u8) -> Self {
        Config { sf, peak_min: peak_min_for(sf), ..Default::default() }
    }

    /// The same, for a transmitter that inverts: ExpressLRS and everything
    /// else on an SX1280.
    pub fn inverted_for_sf(sf: u8) -> Self {
        Config { inverted: true, ..Config::for_sf(sf) }
    }
}

impl Default for Config {
    fn default() -> Self {
        Self { sf: 7, peak_min: 10.0, preamble_min: 6, max_symbols: 600, inverted: false }
    }
}

/// What a dechirp of one window found: the bin the tone landed in, which is
/// fractional when the FFT was zero padded, and how far the peak stood above
/// the mean.
#[derive(Clone, Copy, Debug)]
pub struct Peak {
    pub bin: f32,
    pub peak_mean: f32,
}

#[derive(Clone, Debug)]
pub struct Packet {
    pub sf: u8,
    /// Sample index of the first preamble symbol.
    pub start: usize,
    /// Upchirps counted before the sync word.
    pub preamble_syms: usize,
    /// The network's sync word, 0x12 for a private network, 0x34 for a
    /// LoRaWAN one, 0x2B for Meshtastic.
    pub sync_word: u8,
    /// Carrier offset in bins. One bin is bandwidth over 2^sf.
    pub cfo_bins: f32,
    /// Timing offset in chips, from the same pair of measurements.
    pub sto: f32,
    /// Data symbols, already referenced to the preamble's bin.
    pub symbols: Vec<u16>,
    /// Mean peak to mean over the data symbols, which is the closest thing
    /// to an SNR the dechirp produces.
    pub peak_mean: f32,
    /// Whether the packet ended inside the block rather than the block
    /// ending inside the packet. Something feeding a stream has to keep the
    /// samples and ask again when this is false, or it decodes half a
    /// transmission and reports the rest as a CRC failure.
    pub complete: bool,
    /// Samples from the start of the block to the end of the last symbol
    /// read, which is what a caller draining a buffer should drop.
    pub end: usize,
}

pub struct Demod {
    cfg: Config,
    /// Chips in a symbol, and so the number of values a symbol can take.
    n: usize,
    /// Samples in a symbol.
    step: usize,
    /// Conjugate of the upchirp: multiplying an upchirp by this gives a tone.
    down: Vec<C32>,
    /// The upchirp, for reading the downchirps that end the preamble.
    up: Vec<C32>,
    fft: Arc<dyn Fft<f32>>,
    /// Four times zero padded, for the quarter-bin resolution the offset
    /// estimate needs. A symbol's value is an integer and does not.
    fft_fine: Arc<dyn Fft<f32>>,
    buf: Vec<C32>,
    mag: Vec<f32>,
    /// Where the last `detect` that found nothing left off: the first
    /// window it did not clear, so the next call over the same samples can
    /// start there instead of at the front.
    resume: usize,
}

impl Demod {
    pub fn new(cfg: Config) -> Self {
        let n = 1usize << cfg.sf;
        let step = n * OVERSAMPLE;
        let mut planner = FftPlanner::new();
        let mut down = Vec::with_capacity(step);
        for k in 0..step {
            // The same continuous sweep as at one sample per chip, read at
            // the higher rate: chip position is the sample index over the
            // oversampling factor.
            let t = k as f32 / OVERSAMPLE as f32;
            let phase = -std::f32::consts::PI * (t * t / n as f32 - t);
            down.push(C32::from_polar(1.0, phase));
        }
        let up = down.iter().map(|c| c.conj()).collect();
        Self {
            n,
            step,
            down,
            up,
            fft: planner.plan_fft_forward(step),
            fft_fine: planner.plan_fft_forward(step * 4),
            buf: Vec::new(),
            mag: Vec::new(),
            resume: 0,
            cfg,
        }
    }

    /// Position a repeat of the last `detect` over the same buffer, grown
    /// at the end, may start from without missing anything. Meaningful only
    /// after a call that returned `None`.
    pub fn resume(&self) -> usize {
        self.resume
    }

    /// Samples in one symbol at the rate this demodulator expects.
    pub fn symbol_len(&self) -> usize {
        self.step
    }

    pub fn spreading_factor(&self) -> u8 {
        self.cfg.sf
    }

    /// Whether this reads a transmitter that swaps I and Q.
    pub fn inverted(&self) -> bool {
        self.cfg.inverted
    }

    /// Dechirp one symbol-length window and find the tone. `up_ref` selects
    /// the reference: an upchirp window is read against the conjugate sweep,
    /// a downchirp against the sweep itself.
    ///
    /// A dechirped symbol is one tone, but oversampling puts half the
    /// transform beyond the chip rate where the wrapped part of the sweep
    /// lands. Folding the top half onto the bottom by magnitude puts that
    /// energy back in the bin it belongs to.
    fn peak(&mut self, iq: &[C32], at: usize, up_ref: bool, fine: bool) -> Peak {
        if at + self.step > iq.len() {
            return Peak { bin: 0.0, peak_mean: 0.0 };
        }
        let zp = if fine { 4 } else { 1 };
        let len = self.step * zp;
        let bins = self.n * zp;
        self.buf.clear();
        self.buf.resize(len, C32::default());
        let r = if up_ref { &self.down } else { &self.up };
        // Conjugating the samples rather than the reference chirps: the
        // reference way round mirrors the transform, which would negate every
        // symbol value while leaving the preamble looking correct.
        if self.cfg.inverted {
            for k in 0..self.step {
                self.buf[k] = iq[at + k].conj() * r[k];
            }
        } else {
            for k in 0..self.step {
                self.buf[k] = iq[at + k] * r[k];
            }
        }
        if fine { &self.fft_fine } else { &self.fft }.process(&mut self.buf);

        self.mag.clear();
        let mut sum = 0.0f32;
        let mut best = (0usize, 0.0f32);
        for k in 0..bins {
            let m = self.buf[k].norm_sqr().sqrt() + self.buf[len - bins + k].norm_sqr().sqrt();
            self.mag.push(m);
            sum += m;
            if m > best.1 {
                best = (k, m);
            }
        }
        let mean = sum / bins as f32;

        // A parabola through the peak and its neighbours. The zero padded
        // grid alone resolves a quarter of a bin, which is coarser than the
        // drift a long packet accumulates, and the drift has to be visible
        // before it can be taken out.
        let k = best.0;
        let a = self.mag[(k + bins - 1) % bins];
        let c = self.mag[(k + 1) % bins];
        let curve = a - 2.0 * best.1 + c;
        let delta = if curve.abs() > 1e-12 { 0.5 * (a - c) / curve } else { 0.0 };
        Peak {
            bin: (k as f32 + delta.clamp(-0.5, 0.5)) / zp as f32,
            peak_mean: if mean > 0.0 { best.1 / mean } else { 0.0 },
        }
    }

    /// Find one packet in a block of samples at [`OVERSAMPLE`] per chip, from
    /// `from` onward.
    ///
    /// The search is coarse on purpose: a quarter symbol step is enough to
    /// land inside a preamble that stands hundreds to one over the noise, and
    /// the bin it reads is itself the correction that aligns the window.
    pub fn detect(&mut self, iq: &[C32], from: usize) -> Option<Packet> {
        let n = self.n;
        let sym = self.step;
        let mut at = from;
        // A whole symbol per step. The scan is a dechirp and a transform
        // per step for each of six spreading factors, and at a quarter
        // symbol it was the dearest thing running on every wide source. A
        // preamble is eight or more identical upchirps and any window inside
        // it dechirps to the tone whether or not it is aligned, so a step
        // of one symbol cannot pass one by; where the first window to clear
        // the floor falls is refined below.
        while at + sym <= iq.len() && self.peak(iq, at, true, false).peak_mean < self.cfg.peak_min {
            at += sym;
        }
        // Everything before the rise is quiet, so a later scan over more of
        // the same stream begins here; where the rise ran into the end of
        // the buffer it is re-read once more samples arrive.
        let rise = at;
        self.resume = rise;
        if at + 2 * sym > iq.len() {
            return None;
        }

        // Step a symbol further in before aligning. The window that first
        // rose above the floor may be half silence, and a partial sweep
        // reports a bin that is neither the offset nor anything else; a
        // window one symbol later is inside the preamble whether or not it
        // is aligned to it. Being unaligned costs nothing there, because a
        // run of identical upchirps is periodic and any window over two of
        // them dechirps to the same tone as a window over one.
        at += sym;
        let bin = self.peak(iq, at, true, false).bin;

        // The bin a preamble upchirp lands in is the offset of the window
        // from the symbol boundary, so subtracting it aligns to the symbol.
        let mut start = at as isize - bin.round() as isize * OVERSAMPLE as isize;
        while start - (sym as isize) >= from as isize {
            let p = self.peak(iq, (start - sym as isize) as usize, true, false);
            // A partial symbol at the packet's edge can still clear the
            // floor, and its bin is the giveaway: every symbol of a preamble
            // reads the same one.
            if p.peak_mean < self.cfg.peak_min
                || (p.bin - bin).abs().min(n as f32 - (p.bin - bin).abs()) > 2.0
            {
                break;
            }
            start -= sym as isize;
        }
        let start = start.max(0) as usize;

        // Walk forward to the downchirps: the first window that reads as a
        // sweep the other way ends the preamble and the sync word.
        let mut down_sym = 1usize;
        loop {
            if start + (down_sym + 1) * sym > iq.len() {
                return None;
            }
            if down_sym > 64 {
                // Upchirps with no end in sight is a tone, not a preamble;
                // move on past what was read rather than reading it again.
                self.resume = (start + down_sym * sym).max(rise + sym / 4);
                return None;
            }
            if self.peak(iq, start + down_sym * sym, false, false).peak_mean > self.cfg.peak_min {
                break;
            }
            down_sym += 1;
        }
        if down_sym < self.cfg.preamble_min + 2 {
            self.resume = (start + down_sym * sym).max(rise + sym / 4);
            return None;
        }
        let preamble_syms = down_sym - 2;

        // Comparing the two sweep directions separates the carrier offset
        // from the timing one: a carrier error moves the upchirp and
        // downchirp bins the same way and a timing error moves them apart.
        // Both are measured and reported, and neither is corrected, because
        // neither has to be. Every window in the packet sits on one grid, so
        // whatever that grid is out by is in the preamble's bin as much as in
        // a data symbol's, and the difference between the two is the value.
        // Shifting the grid by the measured timing was tried in both
        // directions and changed nothing at all, which is the same statement
        // from the other end.
        let up_at = start + (preamble_syms / 2) * sym;
        let u = wrap(self.peak(iq, up_at, true, true).bin, n);
        let d = wrap(self.peak(iq, start + down_sym * sym, false, true).bin, n);
        let cfo_bins = (u + d) / 2.0;
        let sto = (u - d) / 2.0;

        // The bin every other symbol is read against. Measuring it rather
        // than using the estimate above is what makes the values come out
        // whole: it is the same measurement, on the same windows, through the
        // same interpolation, so whatever bias that chain carries cancels
        // instead of accumulating.
        let reference = self.preamble_bin(iq, start, preamble_syms);

        let sync = |demod: &mut Self, k: usize| -> u16 {
            let b = demod.peak(iq, start + k * sym, true, true).bin;
            (((b - reference).round() as isize).rem_euclid(n as isize)) as u16
        };
        let hi = sync(self, preamble_syms);
        let lo = sync(self, preamble_syms + 1);
        let sync_word = (((hi / SYNC_STEP) << 4) | (lo / SYNC_STEP)) as u8;

        let (data, mean, complete) = self.symbols(iq, start, down_sym, reference);
        let end = start + ((down_sym as f64 + DOWNCHIRPS) * sym as f64) as usize + data.len() * sym;
        Some(Packet {
            sf: self.cfg.sf,
            start,
            preamble_syms,
            sync_word,
            cfo_bins,
            sto,
            symbols: data,
            peak_mean: mean,
            complete,
            end,
        })
    }

    /// Where the preamble sits, averaged over the upchirps that are far
    /// enough inside it to be clear of whatever opened the burst.
    ///
    /// The average is taken around the first symbol's bin rather than
    /// straight, because a preamble at bin zero reads a hair either side of
    /// it and half the measurements would otherwise wrap to the top of the
    /// span and drag the mean into the middle of it.
    fn preamble_bin(&mut self, iq: &[C32], start: usize, preamble_syms: usize) -> f32 {
        let sym = self.step;
        let n = self.n as f32;
        let first = 1.min(preamble_syms.saturating_sub(1));
        let anchor = self.peak(iq, start + first * sym, true, true).bin;
        let mut sum = 0.0f32;
        let mut count = 0.0f32;
        for k in first..preamble_syms {
            let b = self.peak(iq, start + k * sym, true, true).bin;
            let d = (b - anchor + n * 1.5) % n - n / 2.0;
            sum += d;
            count += 1.0;
        }
        if count == 0.0 { anchor } else { anchor + sum / count }
    }

    fn symbols(
        &mut self,
        iq: &[C32],
        start: usize,
        down_sym: usize,
        reference: f32,
    ) -> (Vec<u16>, f32, bool) {
        let sym = self.step;
        // Where the frame says the payload is. Both off-air captures read a
        // chip later than this, consistently and in the same direction from
        // two different transmitters, so the last chip of it is not settled;
        // `decode::lora` resolves what is left against the header checksum.
        let first = start + ((down_sym as f64 + DOWNCHIRPS) * sym as f64) as usize;

        let mut bins: Vec<f32> = Vec::new();
        let mut sum = 0.0f32;
        let mut ended = false;
        while bins.len() < self.cfg.max_symbols {
            if first + (bins.len() + 1) * sym > iq.len() {
                break;
            }
            let p = self.peak(iq, first + bins.len() * sym, true, false);
            if p.peak_mean < self.cfg.peak_min {
                ended = true;
                break;
            }
            sum += p.peak_mean;
            bins.push(p.bin - reference);
        }
        let mean = if bins.is_empty() { 0.0 } else { sum / bins.len() as f32 };
        (self.round(&bins), mean, ended || bins.len() >= self.cfg.max_symbols)
    }

    /// Turn measured bins into symbol values, taking out the slow slide that
    /// sits under them.
    ///
    /// The receiver's clock and the transmitter's differ by the same ratio
    /// their carriers do, so the symbol boundary walks through the packet:
    /// four parts per million over six hundred milliseconds is half a bin,
    /// which is nothing until it is either side of a rounding decision. It
    /// was, and the first thirty-seven symbols of a Meshtastic capture came
    /// out one bin high while the rest were right. Fitting the line the
    /// fractional parts trace and subtracting it is what makes the answer
    /// come from the signal rather than from where the rounding happened to
    /// fall.
    fn round(&self, bins: &[f32]) -> Vec<u16> {
        let mut fit = vec![0.0f32; bins.len()];
        let residual: Vec<f32> = bins.iter().map(|b| b - b.round()).collect();
        if residual.len() >= 8 {
            // The drift is under a bin over a whole packet, so a residual
            // that jumps by more than half a bin has wrapped rather than
            // moved.
            let mut unwrapped = Vec::with_capacity(residual.len());
            let mut turns = 0.0f32;
            for (i, r) in residual.iter().enumerate() {
                if i > 0 {
                    let d = r - residual[i - 1];
                    if d > 0.5 {
                        turns -= 1.0;
                    } else if d < -0.5 {
                        turns += 1.0;
                    }
                }
                unwrapped.push(r + turns);
            }
            let n = unwrapped.len() as f32;
            let mean_x = (n - 1.0) / 2.0;
            let mean_y = unwrapped.iter().sum::<f32>() / n;
            let (mut sxy, mut sxx) = (0.0f32, 0.0f32);
            for (i, y) in unwrapped.iter().enumerate() {
                let dx = i as f32 - mean_x;
                sxy += dx * (y - mean_y);
                sxx += dx * dx;
            }
            let slope = if sxx > 0.0 { sxy / sxx } else { 0.0 };
            let intercept = mean_y - slope * mean_x;
            // A fit that claims more than a bin of movement is reading noise,
            // not drift; the mean alone still fixes a constant offset.
            if (slope * n).abs() < 1.0 {
                for (i, f) in fit.iter_mut().enumerate() {
                    *f = intercept + slope * i as f32;
                }
            } else {
                fit.fill(mean_y);
            }
        }
        bins.iter()
            .zip(&fit)
            .map(|(b, f)| ((b - f).round() as isize).rem_euclid(self.n as isize) as u16)
            .collect()
    }
}

/// Build a packet the way a transmitter would, at [`OVERSAMPLE`] samples a
/// chip: `preamble` upchirps, the sync word, the downchirps, then one
/// symbol per value, with half a symbol of silence before and a symbol
/// after. `inverted` builds it the way an SX128x sends it.
///
/// Here for the reason every demodulator in this tree has a modulator next
/// to it: it proves the plumbing, and it is what a decoder for a packet
/// format that has no explicit header is tested against, since the
/// fixtures in `decode` can only say what one real transmitter sent.
pub fn modulate(sf: u8, preamble: usize, sync: u8, values: &[u16], inverted: bool) -> Vec<C32> {
    let d = Demod::new(Config { sf, ..Default::default() });
    let sym = d.symbol_len();
    // A symbol of value v is the upchirp shifted cyclically by v chips,
    // which is the definition the dechirp inverts rather than a model of
    // it.
    let mut out = vec![C32::default(); sym / 2];
    let push_up = |out: &mut Vec<C32>, v: u16| {
        let shift = v as usize * OVERSAMPLE;
        for k in 0..sym {
            out.push(d.up[(k + shift) % sym]);
        }
    };
    for _ in 0..preamble {
        push_up(&mut out, 0);
    }
    push_up(&mut out, (sync >> 4) as u16 * SYNC_STEP);
    push_up(&mut out, (sync & 0xf) as u16 * SYNC_STEP);
    for k in 0..(2 * sym + sym / 4) {
        out.push(d.down[k % sym]);
    }
    for &v in values {
        push_up(&mut out, v);
    }
    out.extend(std::iter::repeat_n(C32::default(), sym));
    if inverted {
        for c in &mut out {
            *c = c.conj();
        }
    }
    out
}

/// A bin above half the span is a negative offset, not a large positive one.
fn wrap(bin: f32, n: usize) -> f32 {
    if bin > n as f32 / 2.0 { bin - n as f32 } else { bin }
}

/// Symbol period in seconds, which is what decides whether low data rate
/// optimisation is on: above 16 ms the last two bits of every symbol are
/// thrown away as unreliable.
pub fn symbol_period(sf: u8, bw: f64) -> f64 {
    (1u32 << sf) as f64 / bw
}

pub fn ldro_default(sf: u8, bw: f64) -> bool {
    symbol_period(sf, bw) > 16e-3
}

/// One packet the reader found: its symbols, the samples it stood in and
/// the level they had.
pub struct Found {
    pub packet: Packet,
    pub samples: Vec<C32>,
    pub rssi_dbfs: f32,
    pub snr_db: f32,
}

/// The half of a LoRa front end that turns a stream into packets of
/// symbols: bring the stream to two samples a chip, hold it, and ask each
/// spreading factor's demodulator what it sees. What the symbols mean is
/// the other half, and it differs: an explicit-header LoRa frame and an
/// ExpressLRS packet are read by different nodes over the same reader.
pub struct ChirpReader {
    bandwidth_hz: f64,
    /// The one that has been answering, so the search is not repeated on
    /// every window of a source that already said what it is.
    locked_sf: Option<u8>,
    decim: Option<FirDecim>,
    /// Input samples the decimator produces per output sample wanted, so the
    /// stream reaching the demodulator is exactly [`OVERSAMPLE`] per chip. The
    /// decimator can only divide by a whole number, and a common SDR rate
    /// (2.048 MS/s) does not divide to 500 kS/s, so what it leaves (512 kS/s)
    /// is resampled the last 2.4% here. A whole-number-only chain drifts the
    /// symbol boundary across an SF11 packet and the header checksum fails,
    /// which read as "no LoRa here" on air even though the preamble locked.
    resample_step: f64,
    /// Fractional read position into `pending`, and the tail carried between
    /// blocks.
    resample_pos: f64,
    pending: Vec<C32>,
    demods: Vec<Demod>,
    /// How far into `held` each demodulator has already found nothing.
    ///
    /// Without it every block scanned the whole of `held` again for every
    /// spreading factor, so a source open for a second cost a second of
    /// dechirping per block, six times over, and a strong signal's image
    /// held open for that long took the whole receiver under real time.
    scanned: Vec<usize>,
    /// Samples `held` must reach before a packet found still in progress
    /// is read again. Every block otherwise re-read the whole of it, from
    /// its preamble to the buffer's end, and a 640 ms packet cost the last
    /// of its blocks tens of milliseconds each. Eight symbols later is soon
    /// enough to notice that it ended.
    retry_at: usize,
    /// Samples at [`OVERSAMPLE`] per chip, waiting to be read.
    held: Vec<C32>,
    /// Most samples held before the oldest are dropped.
    hold: usize,
    center_hz: f64,
    /// Power of the stream arriving and of the channel cut out of it, each
    /// smoothed over the last few blocks. Their ratio says whether what is
    /// transmitting fits the channel: a chirp twice the channel's width
    /// dechirps, at two spreading factors up, as a packet in the narrower
    /// one, with half its energy left outside. That packet is an alias of
    /// the wider channel's and is refused here by the energy that is not in
    /// the channel; the wider channel's own demodulator reads the real one.
    in_pow: f32,
    chan_pow: f32,
}

impl Default for ChirpReader {
    fn default() -> Self {
        Self::new()
    }
}

impl ChirpReader {
    pub fn new() -> Self {
        Self {
            bandwidth_hz: 0.0,
            locked_sf: None,
            decim: None,
            resample_step: 1.0,
            resample_pos: 0.0,
            pending: Vec::new(),
            demods: Vec::new(),
            scanned: Vec::new(),
            retry_at: 0,
            held: Vec::new(),
            hold: 0,
            center_hz: 0.0,
            in_pow: 0.0,
            chan_pow: 0.0,
        }
    }

    pub fn bandwidth(&self) -> f64 {
        self.bandwidth_hz
    }

    pub fn center_hz(&self) -> f64 {
        self.center_hz
    }

    /// The per-spreading-factor demodulators it was designed with, which is
    /// what says which factors a channel is being read at.
    pub fn demods(&self) -> &[Demod] {
        &self.demods
    }

    pub fn locked_sf(&self) -> Option<u8> {
        self.locked_sf
    }

    /// The rate the samples a packet leaves with are at.
    pub fn sample_rate(&self) -> f64 {
        self.bandwidth_hz * OVERSAMPLE as f64
    }

    /// Design for a stream at `rate` centred on `center_hz`, reading a
    /// channel `bw` wide at the spreading factors given.
    pub fn design(
        &mut self,
        rate: f64,
        center_hz: f64,
        bw: f64,
        sfs: impl IntoIterator<Item = u8>,
        inverted: bool,
    ) -> common::Result<()> {
        // Two samples a chip, exactly. The decimator divides by a whole
        // number and lands near the target; the last few percent is a
        // fractional resample here. It is not optional: the demodulator's
        // symbol length is a whole number of samples at OVERSAMPLE per chip,
        // and a rate 2.4% off (512 kS/s from a 2.048 MS/s SDR against the
        // 500 kS/s a 250 kHz channel wants) drifts the symbol boundary far
        // enough across an SF11 packet that the header checksum fails.
        let want = bw * OVERSAMPLE as f64;
        // The stream has to carry two samples a chip before any resample: a
        // resample can retime samples that exist, not invent ones a rate
        // below the target never had.
        if rate < want {
            return Err(common::Error::other(format!(
                "lora needs {want:.0} S/s for a {bw:.0} Hz channel and this \
                 stream is only {rate:.0}"
            )));
        }
        let factor = (rate / want).round().max(1.0) as usize;
        let got = rate / factor as f64;
        if got < want {
            // The decimator must not land below the wanted rate, or the
            // resample would have to invent samples: pick the factor that
            // leaves it at or above `want`.
            let factor = factor.saturating_sub(1).max(1);
            self.resample_step = (rate / factor as f64) / want;
            self.decim = Some(FirDecim::design_hz(rate, factor, bw / 2.0, 60.0));
        } else {
            self.resample_step = got / want;
            self.decim = Some(FirDecim::design_hz(rate, factor, bw / 2.0, 60.0));
        }
        self.resample_pos = 0.0;
        self.pending.clear();
        self.bandwidth_hz = bw;
        self.center_hz = center_hz;
        let cfg = |sf: u8| {
            if inverted { Config::inverted_for_sf(sf) } else { Config::for_sf(sf) }
        };
        self.demods = sfs.into_iter().map(|sf| Demod::new(cfg(sf))).collect();
        if self.demods.is_empty() {
            return Err(common::Error::other("lora: no spreading factor to read"));
        }
        self.scanned = vec![0; self.demods.len()];
        self.held.clear();
        self.locked_sf = None;
        self.hold = (want * HOLD_SECONDS) as usize;
        Ok(())
    }

    pub fn reset(&mut self) {
        self.held.clear();
        self.scanned.fill(0);
        self.retry_at = 0;
        self.pending.clear();
        self.resample_pos = 0.0;
        self.locked_sf = None;
        if let Some(d) = &mut self.decim {
            d.reset();
        }
    }

    pub fn unlock(&mut self) {
        self.locked_sf = None;
    }

    /// Bring a block to two samples a chip and hold it.
    pub fn feed(&mut self, iq: &[C32]) {
        let Some(decim) = self.decim.as_mut() else { return };
        // Decimate to near the target, then resample the last few percent to
        // exactly OVERSAMPLE per chip. `pending` holds the decimator output
        // with the fractional read position carried between blocks.
        let before = self.pending.len();
        decim.process(iq, &mut self.pending);
        if !iq.is_empty() && self.pending.len() > before {
            let mean = |s: &[C32]| s.iter().map(|c| c.norm_sqr()).sum::<f32>() / s.len() as f32;
            let (a, b) = (mean(iq), mean(&self.pending[before..]));
            self.in_pow += (a - self.in_pow) * 0.2;
            self.chan_pow += (b - self.chan_pow) * 0.2;
        }
        let step = self.resample_step;
        while (self.resample_pos as usize) + 1 < self.pending.len() {
            let idx = self.resample_pos as usize;
            let frac = (self.resample_pos - idx as f64) as f32;
            self.held.push(self.pending[idx] * (1.0 - frac) + self.pending[idx + 1] * frac);
            self.resample_pos += step;
        }
        // Drop consumed pending samples, keeping the one the position still
        // sits inside so the next block continues the phase.
        let consumed = self.resample_pos as usize;
        if consumed > 0 && consumed <= self.pending.len() {
            self.pending.drain(..consumed);
            self.resample_pos -= consumed as f64;
        }
    }

    /// The next complete packet in what is held, or None when there is
    /// nothing whole to read yet. The packet's samples are taken out of the
    /// hold before it is returned, so the caller reads the packet and asks
    /// again.
    pub fn packet(&mut self) -> Option<Found> {
        if self.demods.is_empty() || self.held.len() < self.retry_at {
            return None;
        }
        self.retry_at = 0;
        loop {
            // The one that has worked before is asked first, both because it
            // is usually right and because a wrong spreading factor can find
            // a preamble in another one's payload.
            let order: Vec<usize> = match self.locked_sf {
                Some(sf) => {
                    let at = self.demods.iter().position(|d| d.spreading_factor() == sf);
                    at.into_iter()
                        .chain((0..self.demods.len()).filter(|k| Some(*k) != at))
                        .collect()
                }
                None => (0..self.demods.len()).collect(),
            };

            let mut found = None;
            for k in order {
                let Some(p) = self.demods[k].detect(&self.held, self.scanned[k]) else {
                    self.scanned[k] = self.demods[k].resume();
                    continue;
                };
                if !p.complete {
                    // The window ends inside a transmission. Keeping the
                    // samples and asking again is the whole point of holding
                    // them; decoding now would report a truncated packet as
                    // a CRC failure, which is a worse answer than silence.
                    self.retry_at = self.held.len() + 8 * self.demods[k].symbol_len();
                    return None;
                }
                found = Some(p);
                break;
            }
            let Some(packet) = found else {
                // Nothing here. Keep a packet's worth in case one is
                // arriving, and drop the rest so a quiet source does not
                // grow a buffer for as long as it stays open.
                if self.held.len() > self.hold {
                    let drop = self.held.len() - self.hold;
                    self.held.drain(..drop);
                    for s in &mut self.scanned {
                        *s = s.saturating_sub(drop);
                    }
                }
                return None;
            };

            let end = packet.end.min(self.held.len());
            // More than twice the channel's power arriving than is in the
            // channel: what was read is the middle of something wider.
            if self.in_pow > self.chan_pow * OUTSIDE_RATIO {
                self.held.drain(..end);
                self.scanned.fill(0);
                if self.held.len() < self.demods[0].symbol_len() * 4 {
                    return None;
                }
                continue;
            }
            // The packet's own samples, at two a chip, and the level they
            // stood at against the channel just before the preamble. A
            // dechirp's peak over its transform is a processing gain, not a
            // channel SNR, so the level is measured on the samples
            // themselves.
            let samples = self.held[packet.start..end].to_vec();
            let power =
                |s: &[C32]| s.iter().map(|c| c.norm_sqr()).sum::<f32>() / s.len().max(1) as f32;
            let sig = power(&samples);
            let sym = self.demods[0].symbol_len();
            let before = &self.held[packet.start.saturating_sub(2 * sym)..packet.start];
            let (rssi_dbfs, snr_db) = if before.len() >= sym / 2 && sig > 0.0 {
                let noise = power(before).max(1e-20);
                (10.0 * sig.log10(), 10.0 * ((sig - noise).max(noise * 0.01) / noise).log10())
            } else {
                (10.0 * sig.max(1e-20).log10(), f32::NAN)
            };
            self.locked_sf = Some(packet.sf);
            self.held.drain(..end);
            self.scanned.fill(0);
            return Some(Found { packet, samples, rssi_dbfs, snr_db });
        }
    }
}

/// Power arriving over power in the channel past which a packet read is
/// taken to be the alias of a wider channel's. A packet that fills its
/// channel reads near one; one that fills twice the width reads two.
pub const OUTSIDE_RATIO: f32 = 1.5;

/// Seconds of samples held while waiting for a packet to finish.
///
/// The longest packet LoRa can send is a 255 byte payload at SF12 over 125
/// kHz, which is a little over six seconds. Holding that at two samples a
/// chip costs 12 MB per source at the widest bandwidth, which is why the cap
/// is on time rather than on symbols: at 500 kHz the same six seconds is the
/// same buffer and a far longer packet than anyone sends.
pub const HOLD_SECONDS: f64 = 6.5;

#[cfg(test)]
mod tests {
    use super::*;

    /// See [`modulate`].
    fn synth(sf: u8, preamble: usize, sync: u8, values: &[u16]) -> Vec<C32> {
        modulate(sf, preamble, sync, values, false)
    }

    /// A transmitter that swaps I and Q is read by a demodulator told to
    /// expect it, and is invisible to one that is not. This is what an
    /// ExpressLRS handset on 2.4 GHz does, and five captures of one read as
    /// an empty band before it was noticed.
    #[test]
    fn an_inverted_transmitter_is_read_when_the_demodulator_is_told() {
        let values: Vec<u16> = (0..16).map(|i| i * 5 + 9).collect();
        let iq = synth(7, 8, 0x12, &values);
        let inverted: Vec<C32> = iq.iter().map(|c| c.conj()).collect();

        let mut plain = Demod::new(Config::for_sf(7));
        assert!(
            plain.detect(&inverted, 0).is_none(),
            "an upchirp demodulator should not see downchirps"
        );

        let mut d = Demod::new(Config::inverted_for_sf(7));
        let p = d.detect(&inverted, 0).expect("packet");
        assert_eq!(p.sync_word, 0x12);
        assert_eq!(&p.symbols[..values.len()], &values[..], "symbols came back changed");

        // And the same demodulator does not then read an ordinary
        // transmitter, which is why this is a setting and not a fallback.
        assert!(d.detect(&iq, 0).is_none());
    }

    #[test]
    fn a_synthetic_packet_gives_back_its_symbols() {
        let values: Vec<u16> = (0..16).map(|i| i * 7 + 3).collect();
        let iq = synth(7, 8, 0x12, &values);
        let mut d = Demod::new(Config { sf: 7, ..Default::default() });
        let p = d.detect(&iq, 0).expect("packet");
        assert_eq!(p.preamble_syms, 8, "preamble length");
        assert_eq!(p.sync_word, 0x12, "sync word");
        assert_eq!(&p.symbols[..values.len()], &values[..], "symbols");
    }

    /// The low spreading factors read back, given the detection floor that
    /// suits them. SF5 does not without it, which is what [`peak_min_for`]
    /// exists for.
    #[test]
    fn the_low_spreading_factors_give_back_their_symbols() {
        for sf in [5u8, 6] {
            let n = 1u16 << sf;
            let values: Vec<u16> = (0..16).map(|i| (i * 7 + 3) % n).collect();
            let iq = synth(sf, 8, 0x12, &values);

            let mut d = Demod::new(Config::for_sf(sf));
            let p = d.detect(&iq, 0).unwrap_or_else(|| panic!("SF{sf}: no packet"));
            assert_eq!(p.sync_word, 0x12, "SF{sf} sync word");
            assert_eq!(&p.symbols[..values.len()], &values[..], "SF{sf} symbols");
        }
    }

    /// SF7's floor is too high for SF5, and silently costs every data symbol
    /// rather than the whole packet, which is why it went unnoticed.
    #[test]
    fn sf5_yields_nothing_at_sf7s_detection_floor() {
        let values: Vec<u16> = (0..16).map(|i| (i * 7 + 3) % 32).collect();
        let iq = synth(5, 8, 0x12, &values);
        let mut d = Demod::new(Config { sf: 5, ..Default::default() });
        let found = d.detect(&iq, 0);
        assert!(found.is_none_or(|p| p.symbols.is_empty()), "SF5 should starve at SF7's floor");
    }

    #[test]
    fn a_carrier_offset_does_not_move_the_symbols() {
        let values: Vec<u16> = (0..16).map(|i| i * 7 + 3).collect();
        let base = synth(7, 8, 0x12, &values);
        for cfo in [-2.5f32, -0.5, 0.5, 3.25] {
            let n = 1usize << 7;
            let iq: Vec<C32> = base
                .iter()
                .enumerate()
                .map(|(i, s)| {
                    *s * C32::from_polar(
                        1.0,
                        2.0 * std::f32::consts::PI * cfo / (n * OVERSAMPLE) as f32 * i as f32,
                    )
                })
                .collect();
            let mut d = Demod::new(Config { sf: 7, ..Default::default() });
            let Some(p) = d.detect(&iq, 0) else { panic!("cfo {cfo}: no packet") };
            eprintln!(
                "cfo {cfo}: pre {} sync {:02x} cfo_est {} sto {} syms {:?}",
                p.preamble_syms,
                p.sync_word,
                p.cfo_bins,
                p.sto,
                &p.symbols[..4.min(p.symbols.len())]
            );
            assert_eq!(&p.symbols[..values.len()], &values[..], "cfo {cfo} bins");
        }
    }

    #[test]
    fn silence_holds_no_packet() {
        let iq = vec![C32::default(); 1 << 14];
        let mut d = Demod::new(Config { sf: 7, ..Default::default() });
        assert!(d.detect(&iq, 0).is_none());
    }

    #[test]
    fn ldro_follows_the_symbol_period() {
        assert!(!ldro_default(11, 250_000.0), "8.2 ms symbol");
        assert!(ldro_default(12, 125_000.0), "32.8 ms symbol");
    }
}
