//! Every SSTV mode, against transmissions whose source picture is known.
//!
//! One pySSTV recording per mode, all of the same picture: the colour bars
//! across the top half, a red-to-green ramp at constant blue across the
//! bottom. What should come out is therefore not a judgement, and what is
//! asserted is the value each bar reads as, which line count came back, and
//! that the ramp rises.
//!
//! Bars rather than a photograph, because what differs between the modes is
//! the timing table and nothing else, and a wrong figure there gives a
//! picture that still looks like a picture: sheared by a fraction of a line,
//! or with the colour a channel out of step. On a photograph that reads as a
//! poor signal. On bars, cyan turns green.
//!
//! Two real bugs are pinned here. Robot 36's two colour differences were
//! swapped, and its even lines borrowed the missing half from the line before
//! rather than the line after; both survived an off-air photograph looking
//! merely dull.
//!
//! Robot 72 is not covered: pySSTV has no encoder for it, so the only thing
//! behind that mode is the published timing table.

use decode::sstv;

/// The bars, in the order they are sent.
const BARS: [(&str, (u8, u8, u8)); 7] = [
    ("white", (255, 255, 255)),
    ("yellow", (255, 255, 0)),
    ("cyan", (0, 255, 255)),
    ("green", (0, 255, 0)),
    ("magenta", (255, 0, 255)),
    ("red", (255, 0, 0)),
    ("blue", (0, 0, 255)),
];

/// The fixture, the mode it should be read as, and how many lines of it come
/// back. The counts are pinned rather than checked for "most of it": a mode
/// whose last line needs a neighbour it never gets is one short, and that is
/// a fact about the mode rather than a fault.
const MODES: [(&str, &str, usize); 5] = [
    ("sstv_martin2_bars_44100.wav", "Martin 2", 256),
    ("sstv_scottie1_bars_44100.wav", "Scottie 1", 256),
    ("sstv_scottie2_bars_44100.wav", "Scottie 2", 256),
    ("sstv_scottiedx_bars_44100.wav", "Scottie DX", 256),
    ("sstv_robot36_bars_44100.wav", "Robot 36", 240),
];

fn audio_of(name: &str) -> Option<(Vec<f32>, f64)> {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata").join(name);
    if !p.exists() {
        eprintln!("skipping: {name} absent, run testdata/fetch.sh to enable");
        return None;
    }
    let raw = std::fs::read(&p).ok()?;
    let rate = u32::from_le_bytes([raw[24], raw[25], raw[26], raw[27]]) as f64;
    let audio = raw[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0)
        .collect();
    Some((audio, rate))
}

/// The same transmission from a transmitter whose clock runs at `factor`
/// times the receiver's, by reading between the samples.
fn at_clock(audio: &[f32], factor: f64) -> Vec<f32> {
    let n = (audio.len() as f64 / factor) as usize;
    (0..n)
        .map(|i| {
            let x = i as f64 * factor;
            let (a, f) = (x.floor() as usize, (x - x.floor()) as f32);
            let (lo, hi) = (audio[a], *audio.get(a + 1).unwrap_or(&0.0));
            lo + (hi - lo) * f
        })
        .collect()
}

fn picture(name: &str) -> Option<sstv::Picture> {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../testdata").join(name);
    if !p.exists() {
        eprintln!("skipping: {name} absent, run testdata/fetch.sh to enable");
        return None;
    }
    let raw = std::fs::read(&p).ok()?;
    let rate = u32::from_le_bytes([raw[24], raw[25], raw[26], raw[27]]) as f64;
    let audio: Vec<f32> = raw[44..]
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| i16::from_le_bytes([c[0], c[1]]) as f32 / 32768.0)
        .collect();
    sstv::decode(&audio, rate)
}

fn pixel(p: &sstv::Picture, x: usize, y: usize) -> (u8, u8, u8) {
    let at = (y * p.width + x) * 3;
    (p.rgb[at], p.rgb[at + 1], p.rgb[at + 2])
}

/// Which bar a pixel is, for asking where a bar landed rather than what
/// value it read: a picture read off a clock that is not the transmitter's
/// has moved sideways, and the colour it moved to is what says so.
fn nearest_bar(got: (u8, u8, u8)) -> usize {
    BARS.iter()
        .enumerate()
        .min_by_key(|(_, (_, c))| {
            let d = |a: u8, b: u8| (a as i64 - b as i64).pow(2);
            d(got.0, c.0) + d(got.1, c.1) + d(got.2, c.2)
        })
        .map(|(k, _)| k)
        .unwrap_or(usize::MAX)
}

/// How far a pixel is from the colour that was sent, in counts of the
/// furthest of its three channels.
fn off_by(got: (u8, u8, u8), want: (u8, u8, u8)) -> i64 {
    let d = |a: u8, b: u8| (a as i64 - b as i64).abs();
    d(got.0, want.0).max(d(got.1, want.1)).max(d(got.2, want.2))
}

/// The bars in the order they were sent, and the ramp as a ramp, off one
/// decode of the transmission: the ramp says the tone scale is right and the
/// lines are in step, since a picture built from the wrong neighbour shows it
/// as a stair rather than a slope, and one read at the wrong rate shows it
/// sheared.
///
/// One test per mode rather than one loop over all of them, so a mode is
/// decoded once and the five run beside each other.
fn reads_the_picture_it_was_sent(which: usize) {
    let (file, mode, lines) = MODES[which];
    let Some(p) = picture(file) else { return };
    assert_eq!(p.mode.name, mode, "{file}: the VIS code named the wrong mode");
    assert_eq!(p.lines, lines, "{mode}: lines decoded");

    // An even line and an odd one, because Robot 36 carries a different
    // half of the colour on each and a bug in one is invisible in the
    // other.
    for y in [30usize, 31] {
        for (i, (name, want)) in BARS.iter().enumerate() {
            let x = i * p.width / 7 + p.width / 14;
            let got = pixel(&p, x, y);
            // The value, not merely the nearest bar. Measured, the worst
            // of these is three counts in every mode, Robot 36's
            // half-width colour differences included; with the tone
            // meter's old barycentric peak it was 41, and 86 on Robot 36.
            let off = off_by(got, *want);
            assert!(off <= 6, "{mode} line {y}: the {name} bar read as {got:?}, {off} out");
        }
    }

    let y = p.height * 3 / 4;
    let left = pixel(&p, p.width / 16, y);
    let mid = pixel(&p, p.width / 2, y);
    let right = pixel(&p, p.width * 15 / 16, y);
    assert!(left.0 < mid.0 && mid.0 < right.0, "{mode}: red rises {left:?} {mid:?} {right:?}");
    assert!(left.1 > mid.1 && mid.1 > right.1, "{mode}: green falls {left:?} {mid:?} {right:?}");
    for (at, px) in [("left", left), ("middle", mid), ("right", right)] {
        assert!((px.2 as i32 - 128).abs() < 60, "{mode}: blue is constant, {at} read {}", px.2);
    }
}

#[test]
fn martin_2_reads_the_bars_and_the_ramp() {
    reads_the_picture_it_was_sent(0);
}

#[test]
fn scottie_1_reads_the_bars_and_the_ramp() {
    reads_the_picture_it_was_sent(1);
}

#[test]
fn scottie_2_reads_the_bars_and_the_ramp() {
    reads_the_picture_it_was_sent(2);
}

#[test]
fn scottie_dx_reads_the_bars_and_the_ramp() {
    reads_the_picture_it_was_sent(3);
}

#[test]
fn robot_36_reads_the_bars_and_the_ramp() {
    reads_the_picture_it_was_sent(4);
}

/// A transmitter whose clock is not the receiver's.
///
/// Every line carries its own sync pulse and the decoder realigns on each, so
/// half a percent either way should cost a couple of pixels of width and no
/// shear at all. A picture that slides sideways as it goes down is this
/// tracking having failed, which is worth being able to rule out: the pulse
/// hunt looks a pulse and a half behind the clock as well as forwards, since
/// a transmitter running fast puts the pulse before the clock expects it.
#[test]
fn a_clock_that_is_not_ours_does_not_shear_the_picture() {
    let Some((audio, rate)) = audio_of("sstv_robot36_bars_44100.wav") else { return };
    for factor in [0.995, 1.005] {
        let shifted = at_clock(&audio, factor);
        let p = sstv::decode(&shifted, rate).expect("a picture at a different clock");
        assert_eq!(p.mode.name, "Robot 36");
        // The top of the bars and the bottom of them, which is halfway down
        // the picture: a drift of a pixel a line has had a hundred lines to
        // add up by then.
        for y in [20usize, 110] {
            for (i, (name, _)) in BARS.iter().enumerate() {
                let x = i * p.width / 7 + p.width / 14;
                let got = pixel(&p, x, y);
                assert_eq!(
                    nearest_bar(got),
                    i,
                    "clock {factor}, line {y}: the {name} bar read as {got:?}"
                );
            }
        }
    }
}
