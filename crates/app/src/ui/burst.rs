//! Drawing one decoded packet: its levels, its envelope and its bytes.
//!
//! Free functions rather than widgets: each draws into the `Ui` it is given
//! and keeps nothing between frames.

use super::*;
use crate::row::Reception;

/// A level in dB, or blank when the decoder did not measure one. Blank rather
/// than a zero: a missing measurement and a strong signal must not look alike.
pub(super) fn fmt_db(v: f32) -> String {
    if v.is_finite() { format!("{v:6.1}") } else { " -".into() }
}

/// Amber when a packet is loud enough to be clipping the front end, which is
/// worth seeing: a decode can fail from too much gain as easily as too little.
pub(super) fn level_color(rssi_dbfs: f32) -> Color32 {
    if rssi_dbfs > -3.0 {
        theme::FAULT
    } else if rssi_dbfs > -12.0 {
        theme::READOUT
    } else {
        theme::LEGEND
    }
}

/// Size for a dense column of figures: a hex dump, a score, a list of facts.
/// Smaller than a reading on the panel, because these are read a screenful at
/// a time rather than glanced at.
const DENSE: f32 = 11.0;

/// Green for a verified packet, amber for one with no check to verify, red for
/// a failed one, grey for a burst nothing claimed. The same colours are used
/// on the waterfall.
pub(super) fn row_color(rec: &Reception) -> Color32 {
    if !rec.is_known() {
        return theme::LEGEND;
    }
    match rec.integrity() {
        common::packet::Integrity::Passed => CRC_OK,
        common::packet::Integrity::Corrected { .. } => CRC_OK,
        common::packet::Integrity::Failed => theme::FAULT,
        common::packet::Integrity::Unchecked => theme::READOUT,
    }
}

/// What a selected packet holds: its fields, then its bytes.
///
/// The fields come first because they are the answer; the bytes are there for
/// when the answer is wrong, or when the protocol is unknown and the bytes are
/// all there is. Both are also what a view widget would consume: a map reads
/// the fields, an image pane reads the bytes and the media type.
/// What the operator asked of a packet from its detail pane.
#[derive(Default)]
pub(super) struct Asked {
    /// Hear the transmission again. The caller turns it into a command:
    /// the audio device belongs to the radio thread, and a view does not
    /// get to open its own.
    pub play: bool,
    /// Open the signal identification modal on this packet.
    pub sigid: bool,
    /// Write this burst out as a Flipper `.sub` file.
    pub save_sub: bool,
}

/// What a `.sub` file written from this packet would hold, or `None` for a
/// packet that cannot be one: no timings kept, and no key recovered.
///
/// A key file where a decoder read the code, because that is the file a
/// Flipper can edit and put back in a remote; the timings as heard
/// otherwise, which is all that can honestly be said about a burst nothing
/// claimed.
pub(super) fn sub_save(rec: &Reception) -> Option<decode::subghz::Save> {
    // A remote is its code, so the identity the decoder stated is what a key
    // file is written from; a burst nothing claimed is written as the widths
    // it was heard at.
    let body =
        code_of(rec).and_then(|c| decode::subghz::key_of_decode(rec.kind(), c)).or_else(|| {
            match rec.packet.keying.as_ref().map(|k| &k.symbols) {
                Some(common::packet::Symbols::Pulses(v)) => {
                    Some(decode::subghz::Body::Raw(v.clone()))
                }
                _ => None,
            }
        })?;
    Some(decode::subghz::Save {
        frequency: rec.freq().max(0.0) as u64,
        preset: decode::subghz::Preset::of_modulation(rec.modulation()),
        body,
    })
}

/// The code a fixed-code remote sends, which is the whole of its frame.
///
/// Read off the bytes rather than out of the identity: a remote's identifier
/// is the serial it repeats, and the button it was pressed with is the rest
/// of the same word. A key file carries the word.
fn code_of(rec: &Reception) -> Option<u64> {
    let bytes = rec.bytes();
    if bytes.is_empty() || bytes.len() > 8 {
        return None;
    }
    Some(bytes.iter().fold(0u64, |acc, b| (acc << 8) | u64::from(*b)))
}

/// The detail pane under the packet list.
pub(super) fn packet_detail(ui: &mut egui::Ui, rec: &Reception) -> Asked {
    // The burst view takes up to half the room the inspector was dragged
    // to, never less than its natural height, so dragging the divider up
    // grows the RF view and the bytes together rather than only the
    // scrollback under them. A packet without samples gets the same area,
    // blank, so the bytes sit where they did for the last packet.
    let h = (ui.available_height() * 0.5).clamp(BURST_VIEW_H, 320.0);
    match &rec.packet.carrier.iq {
        Some(iq) => burst_view(ui, iq, h),
        None => {
            Line::new().legend("burst").note("no samples kept for this packet").show(ui);
            let (rect, _) = ui
                .allocate_exact_size(Vec2::new(ui.available_width().max(200.0), h), Sense::hover());
            ui.painter().rect_filled(rect, 2.0, theme::WELL);
        }
    }
    ui.add_space(4.0);
    // A voice transmission's payload is what was said, so the row offers to
    // say it again. The bytes below are the vocoder's, and nobody reads those.
    let mut asked = Asked::default();
    if let Some(a) = None::<&std::sync::Arc<common::Speech>> {
        let (peak, rms) = crate::mix::levels_db(a);
        ui.horizontal(|ui| {
            asked.play = ui
                .add(egui_bench::key::Key::new("PLAY").outline(egui_bench::theme::VALUE))
                .clicked();
            Line::new()
                .legend("speech")
                .value(format!("{:.1} s", a.seconds()))
                .size(11.0)
                .legend("peak")
                .value(format!("{peak:.0} dBFS"))
                .size(11.0)
                .legend("rms")
                .value(format!("{rms:.0} dBFS"))
                .size(11.0)
                .show(ui);
        });
        ui.add_space(4.0);
    }
    let said: Vec<(&'static str, String)> =
        rec.packet.facts().map(|(_, f)| (f.kind().label(), f.says())).collect();
    if !said.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 14.0;
            for (k, v) in &said {
                Line::new().legend(k).value(v).size(11.0).show(ui);
            }
        });
        ui.add_space(4.0);
    }
    // Anything not verified is open to question: a burst nothing claimed,
    // and a decode from a protocol with no check, which reads framing off
    // whatever carries its sync word and cannot say whose it is.
    let save = sub_save(rec);
    if rec.integrity() != common::packet::Integrity::Passed || save.is_some() {
        ui.horizontal(|ui| {
            if rec.integrity() != common::packet::Integrity::Passed {
                asked.sigid = ui
                    .add(egui_bench::key::Key::new("CHECK SIGID").outline(egui_bench::theme::VALUE))
                    .on_hover_text("what the signal identification wiki lists near this burst")
                    .clicked();
            }
            if let Some(save) = &save {
                let what = match &save.body {
                    decode::subghz::Body::Key { protocol, .. } => {
                        format!("a {protocol} key file a Flipper can replay and edit")
                    }
                    decode::subghz::Body::Raw(p) => {
                        format!("the {} timings of this burst, as heard", p.len() * 2)
                    }
                };
                asked.save_sub = ui
                    .add(egui_bench::key::Key::new("SAVE .SUB").outline(egui_bench::theme::VALUE))
                    .on_hover_text(what)
                    .clicked();
            }
        });
        ui.add_space(4.0);
    }
    hex_dump(ui, rec.bytes());
    asked
}

/// What the burst was measured to be, in the wiki's terms.
fn sigid_query(rec: &Reception) -> datasets::sigid::Query {
    let named = rec.modulation().is_named();
    datasets::sigid::Query {
        center_hz: rec.freq(),
        bandwidth_hz: (rec.channel_hz() > 0.0).then_some(rec.channel_hz()),
        modulation: named.then_some(rec.modulation()),
        period_us: rec
            .packet
            .keying
            .as_ref()
            .map(|k| f64::from(k.params.symbol_period_us))
            .filter(|v| *v > 0.0),
    }
}

/// The same measurements, as a report somebody else can read.
fn sigid_observation(rec: &Reception) -> datasets::sigid::Observation {
    let q = sigid_query(rec);
    // A decoder that named it without a check is worth passing on as the
    // guess it is.
    let notes = if rec.is_known() {
        Some(format!("Read as {} (no integrity check): {}", rec.protocol(), rec.detail()))
    } else {
        Some(rec.detail())
    };
    datasets::sigid::Observation {
        center_hz: rec.freq(),
        modulation: q.modulation,
        bandwidth_hz: q.bandwidth_hz,
        baud: rec.packet.keying.as_ref().map(|k| f64::from(k.params.baud)).filter(|v| *v > 0.0),
        // The samples kept run from lead-in to the silence that ended the
        // burst, so their length is not the burst's; the detail line carries
        // the measured one and goes in the notes.
        duration_ms: None,
        // The framing the slicer found, which is what identifies a device
        // long before anything decodes it.
        sync_hex: framing(rec).map(|f| f.sync.iter().map(|b| format!("{b:02x}")).collect()),
        preamble_bits: framing(rec).map(|f| f.preamble_bits),
        frame_bytes: Some(rec.bytes().len()).filter(|n| *n > 0),
        location: None,
        notes,
    }
}

/// How the frame was found in the burst, where anything found one.
fn framing(rec: &Reception) -> Option<&common::packet::Framing> {
    rec.packet.frame.as_ref().and_then(|f| f.framing.as_ref())
}

/// How many candidates are worth a line. Past the first few the score is
/// a bracketing range plus a keying, which is every pager and cellular
/// entry in the band.
const SIGID_SHOWN: usize = 12;

/// The signal identification modal: the wiki's guesses at an unknown
/// burst, and where to send it when it has none.
///
/// Asking for the database starts its download the first time; until it
/// lands the modal says so rather than nothing, so the operator knows there
/// is something to wait for. Returns whether it was closed.
pub(super) fn sigid_modal(ctx: &egui::Context, rec: &Reception) -> bool {
    let mut close = false;
    let r = egui::containers::Modal::new(egui::Id::unique("sigid"))
        .backdrop_color(Color32::from_black_alpha(150))
        .show(ctx, |ui| {
            ui.set_width(640.0);
            form::modal_title(ui, "Signal identification");
            let q = sigid_query(rec);
            Line::new()
                .legend("burst")
                .value(format!(
                    "{} {} {}",
                    fmt_hz(rec.freq()),
                    rec.modulation(),
                    q.bandwidth_hz.map(|b| format!("{} wide", datasets::sigid::fmt_hz(b))).unwrap_or_default()
                ))
                .show(ui);
            if !rec.detail().is_empty() {
                text::hint(ui, &rec.detail());
            }
            ui.add_space(8.0);
            match crate::data::sigid() {
                None => {
                    Line::new().note("loading the signal identification wiki").show(ui);
                    ui.ctx().request_repaint_after(common::time::Duration::from_millis(500));
                }
                Some(db) => {
                    let m = db.matches(&q);
                    Line::new().note(match m.len() {
                        0 => "nothing listed near this frequency".to_string(),
                        n => format!("{n} entries near {}, best first", datasets::sigid::fmt_hz(q.center_hz)),
                    }).show(ui);
                    ui.add_space(4.0);
                    egui::ScrollArea::vertical().max_height(360.0).auto_shrink([false, true]).show(ui, |ui| {
                        for m in m.iter().take(SIGID_SHOWN) {
                            sigid_row(ui, m);
                        }
                    });
                }
            }
            let o = sigid_observation(rec);
            form::footer(ui, |ui| {
                if ui.add(egui_bench::key::Key::new(crate::i18n::t("ui.close")).solid(egui_bench::theme::READOUT).min_width(100.0)).clicked() {
                    close = true;
                }
                if ui
                    .add(egui_bench::key::Key::new("ADD TO SIGIDWIKI").outline(egui_bench::theme::VALUE))
                    .on_hover_text("open the wiki's unidentified signal form (needs a wiki account)")
                    .clicked()
                {
                    ui.ctx().open_url(egui::OpenUrl::new_tab(o.sigidwiki_form_url()));
                }
                if ui
                    .add(egui_bench::key::Key::new("REPORT TO ARTEMIS").outline(egui_bench::theme::VALUE))
                    .on_hover_text("open a GitHub issue against the Artemis database with these measurements filled in")
                    .clicked()
                {
                    ui.ctx().open_url(egui::OpenUrl::new_tab(o.artemis_issue_url()));
                }
            });
        });
    close || r.should_close()
}

/// One candidate as a card: the name and the wiki's numbers in the header,
/// the rail cyan for a signal the wiki has named and amber for one it is
/// still asking about, and the first sentence of what it says underneath.
fn sigid_row(ui: &mut egui::Ui, m: &datasets::sigid::Match<'_>) {
    let s = m.signal;
    let rail = if s.identified { theme::TRACE } else { theme::READOUT };
    panel::card(
        ui,
        Some(rail),
        |ui| {
            // The name opens the wiki page. A link rather than a label, but
            // still one galley on the row's baseline, so it is drawn as a
            // line and given the click afterwards.
            let drawn = Line::new().value(&s.name).size(12.5).show(ui);
            let link = ui
                .interact(drawn.rect, ui.make_persistent_id(("sigid", &s.url)), Sense::click())
                .on_hover_cursor(egui::CursorIcon::PointingHand);
            if link.hovered() {
                ui.painter().line_segment(
                    [drawn.rect.left_bottom(), drawn.rect.right_bottom()],
                    Stroke::new(1.0, theme::TRACE),
                );
            }
            if link.on_hover_text(&s.url).clicked() {
                ui.ctx().open_url(egui::OpenUrl::new_tab(s.url.clone()));
            }
            if !s.identified {
                Line::new().legend("unid").show(ui);
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                Line::new()
                    .value(&m.why)
                    .size(DENSE)
                    .tint(theme::LEGEND)
                    .gap(6.0)
                    .value(format!("{:.2}", m.score))
                    .size(DENSE)
                    .tint(theme::LEGEND)
                    .show(ui);
            });
        },
        |ui| {
            let blurb = s.blurb();
            if !blurb.is_empty() {
                Line::new().note(&blurb).size(DENSE).wrapped(ui);
            }
            let mut facts: Vec<String> = Vec::new();
            if !s.modulations.is_empty() {
                facts.push(s.modulations.join("/"));
            }
            if !s.modes.is_empty() {
                facts.push(s.modes.join("/"));
            }
            if !s.locations.is_empty() {
                facts.push(s.locations.join(", "));
            }
            if !s.categories.is_empty() && s.identified {
                facts.push(s.categories.join(", "));
            }
            if !facts.is_empty() {
                Line::new().value(facts.join("  ")).size(DENSE).tint(theme::LEGEND).wrapped(ui);
            }
        },
    );
    ui.add_space(4.0);
}

/// One column of the burst view: the loudest sample in the column, and the
/// mean instantaneous frequency across it, in hertz.
///
/// A burst is thousands of samples and the view a few hundred pixels wide,
/// so each column stands for a run of samples. The envelope keeps the peak
/// of the run, since a mark a few samples long has to stay visible, and the
/// frequency is the mean phase step across it, which for a keyed carrier
/// sits at its offset during a mark and wanders during a gap.
pub(super) fn burst_columns(samples: &[common::C32], rate: f64, cols: usize) -> Vec<(f32, f32)> {
    let cols = cols.max(1);
    let n = samples.len();
    (0..cols)
        .map(|c| {
            let a = c * n / cols;
            let b = ((c + 1) * n / cols).max(a + 1).min(n);
            let env = samples[a..b].iter().map(|x| x.norm()).fold(0.0f32, f32::max);
            let mut acc = common::C32::new(0.0, 0.0);
            for i in a.max(1)..b {
                acc += samples[i] * samples[i - 1].conj();
            }
            let hz = if acc.norm_sqr() > 0.0 {
                acc.arg() / std::f32::consts::TAU * rate as f32
            } else {
                0.0
            };
            (env, hz)
        })
        .collect()
}

/// The burst as the front end saw it: its envelope filled from the floor,
/// and its instantaneous frequency drawn over it, against time. What
/// Universal Radio Hacker shows beside a burst's bits, and the view an
/// unknown device is worked out from: a keyed carrier's marks and gaps, a
/// two-tone signal's frequency stepping between its tones, a chirp's
/// frequency ramping across the width.
pub(super) fn burst_view(ui: &mut egui::Ui, iq: &common::IqBurst, height: f32) {
    let secs = iq.samples.len() as f64 / iq.rate.max(1.0);
    let half_span = iq.rate / 2.0;
    Line::new()
        .legend("burst")
        .value(format!("{:.2} ms", secs * 1e3))
        .size(DENSE)
        .value(format!("{} samples at {:.0} kS/s", iq.samples.len(), iq.rate / 1e3))
        .size(DENSE)
        .value(format!("{:.4} MHz +/-{:.0} kHz", iq.center_hz as f64 / 1e6, half_span / 1e3))
        .size(DENSE)
        .show(ui);
    let width = ui.available_width().max(200.0);
    // A strip of envelope under the spectrogram: the two together are the
    // amplitude and the frequency of the burst, which between them show what
    // any of the classes looks like.
    let env_h = (height * 0.22).clamp(18.0, 48.0);
    let spec_h = (height - env_h - 2.0).max(24.0);
    let (resp, p) = ui.allocate_painter(Vec2::new(width, spec_h), Sense::hover());
    let rect = resp.rect;
    p.rect_filled(rect, 2.0, theme::WELL);
    let cols = (rect.width() as usize).max(1);
    // A short transform window: 128 samples, so the time axis resolves the
    // keying rather than averaging a spectrum over many symbols, which is
    // what a long window did and what smeared an on-off burst into a solid
    // band. 128 bins over the extraction's span is ample frequency detail
    // for what this shows. The columns overlap, one per pixel, so the time
    // detail is the panel's width rather than the window.
    let rows = 256usize;
    // A window that is a fixed fraction of the burst, so a fast and a slow
    // extraction of the same signal read alike rather than one crisp and one
    // smeared: about three hundred resolvable time cells across the burst.
    // Capped well under the transform, so a tone is always drawn a few rows
    // thick. A half-second LoRa packet reached the transform's full length
    // and drew each chirp as a one-row hairline, where a 17 ms sensor burst
    // drew as the soft trace this view is meant to be.
    let win = (iq.samples.len() / 300).clamp(8, rows / 8);
    let img = dsp::spectrum::spectrogram(&iq.samples, cols, rows, win);
    let n = img.len() / cols;
    // The floor is the median cell; the top is the peak. A fixed range would
    // wash out a weak burst or clip a strong one, and the burst is all there
    // is on screen so its own range is the right one.
    let mut sorted: Vec<f32> = img.iter().copied().filter(|v| v.is_finite()).collect();
    sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let floor = sorted.get(sorted.len() / 2).copied().unwrap_or(-60.0);
    let span = (0.0 - floor).max(6.0);
    let mut pixels = vec![Color32::BLACK; cols * n];
    for r in 0..n {
        // Reception zero of the transform is the lowest frequency; the screen has
        // the highest at the top, so the image is filled upside down.
        let dst = (n - 1 - r) * cols;
        for c in 0..cols {
            let v = ((img[r * cols + c] - floor) / span).clamp(0.0, 1.0);
            pixels[dst + c] = crate::waterfall::colormap(v);
        }
    }
    let image =
        ColorImage { size: [cols, n], pixels, source_size: egui::Vec2::new(cols as f32, n as f32) };
    // Linear filtering fills the panel height smoothly from the transform's
    // rows, which reads as a spectrogram rather than a grid of cells.
    let tex = ui.ctx().load_texture("burst_spectrogram", image, TextureOptions::LINEAR);
    p.image(tex.id(), rect, Rect::from_min_max(Pos2::ZERO, Pos2::new(1.0, 1.0)), Color32::WHITE);

    let font = theme::legend_font(9.0);
    p.text(
        Pos2::new(rect.left() + 4.0, rect.top() + 2.0),
        Align2::LEFT_TOP,
        format!("+{:.0} kHz", half_span / 1e3),
        font.clone(),
        theme::LEGEND,
    );
    p.text(
        Pos2::new(rect.left() + 4.0, rect.bottom() - 2.0),
        Align2::LEFT_BOTTOM,
        format!("-{:.0} kHz", half_span / 1e3),
        font.clone(),
        theme::LEGEND,
    );
    p.text(
        Pos2::new(rect.right() - 4.0, rect.top() + 2.0),
        Align2::RIGHT_TOP,
        format!("{:.2} ms", secs * 1e3),
        font.clone(),
        theme::LEGEND,
    );
    // DC line, so a reader knows where zero frequency sits.
    let mid = rect.center().y;
    p.line_segment(
        [Pos2::new(rect.left(), mid), Pos2::new(rect.right(), mid)],
        Stroke::new(1.0, Color32::from_rgba_unmultiplied(0x8B, 0x92, 0x9C, 40)),
    );

    // The envelope beneath, filled from its own floor.
    ui.add_space(2.0);
    let (eresp, ep) = ui.allocate_painter(Vec2::new(width, env_h), Sense::hover());
    let erect = eresp.rect;
    ep.rect_filled(erect, 2.0, theme::WELL);
    let env = burst_columns(&iq.samples, iq.rate, erect.width() as usize);
    let peak = env.iter().map(|(e, _)| *e).fold(1e-6f32, f32::max);
    for (c, (e, _)) in env.iter().enumerate() {
        let h = (e / peak) * (erect.height() - 3.0);
        let x = erect.left() + c as f32 + 0.5;
        ep.line_segment(
            [Pos2::new(x, erect.bottom() - 1.0), Pos2::new(x, erect.bottom() - 1.0 - h)],
            Stroke::new(
                1.0,
                Color32::from_rgba_unmultiplied(
                    theme::TRACE.r(),
                    theme::TRACE.g(),
                    theme::TRACE.b(),
                    150,
                ),
            ),
        );
    }
    ep.text(
        Pos2::new(erect.left() + 4.0, erect.top() + 1.0),
        Align2::LEFT_TOP,
        "envelope",
        font,
        theme::LEGEND,
    );

    if let Some(pos) = resp.hover_pos() {
        let t = ((pos.x - rect.left()) / rect.width()).clamp(0.0, 1.0) as f64 * secs;
        let hz = (mid - pos.y) / (rect.height() / 2.0) * half_span as f32;
        resp.on_hover_text(format!("{:.3} ms   {:+.1} kHz", t * 1e3, hz / 1e3));
    }
}

/// Offset, hex, and printable ASCII, sixteen bytes to the line.
///
/// The bytes are what a protocol is worked out from, so they are shown as they
/// are rather than summarised. For an unknown burst these are the bits sliced
/// under a guessed coding, which is a guess about the framing and not about
/// the reception.
pub(super) fn hex_dump(ui: &mut egui::Ui, bytes: &[u8]) {
    if bytes.is_empty() {
        Line::new().note("no bits could be read from this burst").show(ui);
        return;
    }
    egui::ScrollArea::vertical().auto_shrink([false, false]).id_salt("hex").show(ui, |ui| {
        for (i, row) in bytes.chunks(16).enumerate() {
            let hex: String = row
                .iter()
                .enumerate()
                .map(|(k, b)| if k == 7 { format!("{b:02x}  ") } else { format!("{b:02x} ") })
                .collect();
            let ascii: String = row
                .iter()
                .map(|b| if b.is_ascii_graphic() || *b == b' ' { *b as char } else { '.' })
                .collect();
            // One galley for the row: three labels are three galleys, which
            // egui centres against each other, and a hex dump has to read as
            // a grid down the screen.
            Line::new()
                .value(format!("{:04x}", i * 16))
                .size(DENSE)
                .tint(theme::LEGEND)
                .value(format!("{hex:<49}"))
                .size(DENSE)
                .measured(ascii)
                .size(DENSE)
                .show(ui);
        }
    });
}

/// Group a large count so it can be read at a glance rather than counted.
pub(super) fn thousands(n: u64) -> String {
    let s = n.to_string();
    let mut out = String::with_capacity(s.len() + s.len() / 3);
    for (i, c) in s.chars().enumerate() {
        if i > 0 && (s.len() - i).is_multiple_of(3) {
            out.push(' ');
        }
        out.push(c);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What the SAVE .SUB button offers, per packet: the key where a remote
    /// was decoded, the timings where only a burst was heard, and nothing
    /// at all for a protocol that arrived as bytes.
    #[test]
    fn a_decoded_remote_saves_as_a_key_and_a_bare_burst_as_timings() {
        use common::packet::{Entity, Id};
        use decode::subghz::Body;
        let rec = Reception::for_test(433_920_000.0, "ism")
            .of_kind("Princeton")
            .of_bytes(vec![0xa1, 0x3f, 0x08])
            .by(Entity::new("ism", Id::Text("Princeton/660464".into())));
        let save = sub_save(&rec).expect("a decoded remote is a key file");
        assert_eq!(save.frequency, 433_920_000);
        assert_eq!(
            save.body,
            Body::Key { protocol: "Princeton", bit: 24, key: 0x5e_c0_f7, te: Some(400) }
        );

        // The same burst with nothing claiming it: the widths, as heard.
        let pulses = vec![
            common::pulse::Pulse { mark: 350, gap: 350 },
            common::pulse::Pulse { mark: 700, gap: 10_000 },
        ];
        let mut heard = Reception::for_test(433_920_000.0, nodes::UNKNOWN);
        heard.packet = heard.packet.keyed(
            common::packet::Keying::configured(common::Modulation::Ook)
                .with(common::packet::Symbols::Pulses(pulses.clone())),
        );
        match sub_save(&heard).expect("a burst with timings is a raw file").body {
            Body::Raw(p) => assert_eq!(p, pulses),
            other => panic!("expected raw timings, got {other:?}"),
        }

        // A frame protocol with no timings kept has no file to write.
        assert!(sub_save(&Reception::for_test(868_000_000.0, "POCSAG")).is_none());
    }
}
