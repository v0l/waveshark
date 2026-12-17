//! The channel strip: every level that reaches the speaker, and the controls
//! that belong to one channel rather than to the receiver.

use super::state::AudioState;
use super::*;
use crate::chain::derived;
use crate::radio::{SubFile, TxSource};
use dsp::squelch::Coded;
use pipeline::param::ParamValue;

/// What the strip wants done that it cannot do itself.
pub(super) enum Action {
    /// The channel list changed, so the radio needs the whole of it.
    Channels,
    /// Open a dialog.
    Open(Settings),
}

/// The strip, over the levels it sets.
pub(super) struct ChannelTx<'a> {
    pub keyed: Option<(u64, bool)>,
    pub mic: f32,
    pub mic_clipped: bool,
    pub vox: (f32, bool),
    pub keying: &'a mut crate::ui::state::Keying,
    pub cmds: &'a mut Vec<Cmd>,
    pub chain: Option<&'a pipeline::graph::Topology>,
    pub sub_file: Option<&'a SubFile>,
    pub sub_pick: &'a mut super::state::SubPick,
    pub capture: Option<&'a crate::radio::TxCapture>,
    pub capture_pick: &'a mut super::state::CapturePick,
    pub files: &'a mut super::state::FilePick,
    pub air: &'a crate::agent::channel::AgentChannel,
    pub air_fault: Option<&'static str>,
    pub open: bool,
}

pub(super) struct Strip<'a> {
    pub st: &'a mut AudioState,
    pub radio: Option<&'a Radio>,
    /// What the radio is sampling, so a channel it cannot reach is drawn as
    /// such rather than reported as a fault.
    pub center: f64,
    pub rate: f64,
    /// The memory bank a channel is saved into, and the group it goes in.
    pub memory: &'a mut crate::memory::Memory,
    pub memory_group: &'a mut String,
    pub acts: Vec<Action>,
    pub cmds: &'a mut Vec<Cmd>,
    /// The running chain, for the stages a channel's own controls reach
    /// into: the transport stream a television channel transmits is a
    /// setting on the source stage.
    pub chain: Option<&'a pipeline::graph::Topology>,
    pub files: &'a mut super::state::FilePick,
    /// The agent on the air, so the channel it answers on shows what it is
    /// doing where the key would be.
    pub air: &'a crate::agent::channel::AgentChannel,
    /// Why the agent cannot answer, when it cannot: a wake word nobody set,
    /// no speech server, a build with no model. Without it the channel says
    /// "listening" and means "it will never answer you".
    pub air_fault: Option<&'static str>,
    /// The record, which is where the strip's own switch lives: hiding it is
    /// a decision about the window, and it is made once rather than at every
    /// start.
    pub settings: &'a crate::session::Settings,
}

impl Strip<'_> {
    /// The mute on a channel or a bus input: the master's speaker icon, at
    /// row size, so the same control reads the same everywhere on the strip.
    fn mute_button(ui: &mut egui::Ui, muted: bool, tip: &str) -> egui::Response {
        let icon = if muted { crate::icons::Icon::Mute } else { crate::icons::Icon::Sound };
        crate::icons::icon_button_sized(ui, icon, tip, true, muted, 18.0)
    }

    /// The over being played back, as a strip of its own.
    ///
    /// A playback comes out of the same speaker as a channel, so it gets the
    /// same controls: a level against a meter, a mute, and the way to stop
    /// it. It was a line of text, which said what was playing and gave an
    /// operator nothing to do about it. Drawn only while something is
    /// playing: a strip for a stage that is silent is a control for nothing.
    fn playback(
        ui: &mut egui::Ui,
        left_s: f32,
        st: Option<&crate::chain::StripState>,
        cmds: &mut Vec<Cmd>,
    ) {
        egui::Frame::NONE
            .fill(theme::PANEL)
            .stroke(Stroke::new(1.0, theme::ETCH))
            .corner_radius(2.0)
            .inner_margin(egui::Margin::same(8))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    // Cyan: something is running, not something the operator
                    // set.
                    let (r, _) = ui.allocate_exact_size(Vec2::new(3.0, 16.0), Sense::hover());
                    ui.painter().rect_filled(r, 1.0, theme::TRACE);
                    Line::new().legend("playback").show(ui);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .add(
                                egui_bench::key::Key::new("STOP").outline(egui_bench::theme::VALUE),
                            )
                            .on_hover_text("Stop playing this over")
                            .clicked()
                        {
                            cmds.push(Cmd::StopPlaying);
                        }
                        Line::new()
                            .value(format!("{left_s:.1} s left"))
                            .tint(theme::TRACE)
                            .size(11.0)
                            .show(ui);
                    });
                });
                // The level is the replay's own fader, set the way every
                // other level on the strip is. Absent only before the graph
                // has been built, when there is nothing playing either.
                let Some(st) = st else { return };
                ui.add_space(4.0);
                ui.horizontal(|ui| {
                    legend_col(ui, "vol");
                    let mut v = st.volume;
                    if ui.add(Fader::new(&mut v, st.level).width(VU_W)).changed() {
                        cmds.push(Cmd::StageParam(
                            st.stage,
                            "vol".into(),
                            ParamValue::Float(v as f64),
                        ));
                    }
                    if Self::mute_button(ui, st.muted, "Mute playback").clicked() {
                        cmds.push(Cmd::StageParam(
                            st.stage,
                            "mute".into(),
                            ParamValue::Bool(!st.muted),
                        ));
                    }
                });
            });
    }

    fn station_pick(
        ui: &mut egui::Ui,
        id: u64,
        offer: &crate::mix::fader::Offer,
        cmds: &mut Vec<Cmd>,
    ) {
        let (from, p) = offer;
        if p.list.is_empty() {
            return;
        }
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            legend_col(ui, "station");
            let mut picked = p.wanted.clone();
            let options = std::iter::once((p.any.clone(), "first".to_string()))
                .chain(p.list.iter().map(|x| (x.setting.clone(), x.label.clone())))
                .chain(std::iter::once((p.idle.clone(), "off".to_string())));
            if form::choice(ui, ("station", id), &mut picked, options) {
                cmds.push(Cmd::NodeParam(*from, p.param.to_string(), picked));
            }
        });
    }

    fn channel_squelch(ui: &mut egui::Ui, ch: &mut Channel, st: ChannelState) -> bool {
        let mut changed = false;
        let Some(demod) = ch.mode.demod() else {
            return false;
        };
        let Some(default) = demod.default_squelch_db() else {
            return false;
        };
        let (lo, hi, ratio) = demod.squelch_range();
        let mut db = ch.squelch_db.unwrap_or(default);
        ui.horizontal(|ui| {
            legend_col(ui, "sql");
            if ui.add(Threshold::new(&mut db, lo, hi, st.squelch_db, st.squelch_open)).changed() {
                ch.squelch_db = Some(db);
                changed = true;
            }
            let set = if db <= lo + 0.5 {
                "off".to_string()
            } else {
                format!("{db:.0}{}", if ratio { "" } else { " dBFS" })
            };
            Line::new()
                .set(set)
                .size(11.0)
                .gap(6.0)
                .legend("now")
                .measured(format!("{:.0}", st.squelch_db))
                .size(11.0)
                .show(ui);
        });
        changed
    }

    fn channel_receive(ui: &mut egui::Ui, ch: &mut Channel, st: ChannelState) -> bool {
        let mut changed = false;
        section(ui, "receive");
        changed |= Self::channel_bandwidth(ui, ch);
        let Some(demod) = ch.mode.demod() else {
            return changed;
        };
        let wfm = demod == Demod::Wfm;
        ui.add_space(2.0);
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = Vec2::new(6.0, 6.0);
            let flip = |ui: &mut egui::Ui, text: &str, on: bool, tip: &str| {
                egui_bench::panel::toggle(ui, text, on).on_hover_text(tip).clicked()
            };
            if !wfm {
                if flip(ui, "agc", ch.agc, "Hold the audio level steady") {
                    ch.agc = !ch.agc;
                    changed = true;
                }
                if flip(ui, "nr", ch.denoise, "Take the steady hiss out of the audio") {
                    ch.denoise = !ch.denoise;
                    changed = true;
                }
                let blanking = ch.blanker.is_some();
                if flip(ui, "nb", blanking, "Cut ignition, power line and switching supply clicks")
                {
                    ch.blanker = (!blanking).then_some(dsp::blanker::DEFAULT_THRESHOLD_DB);
                    changed = true;
                }
            }
            if demod.has_auto_notch()
                && flip(ui, "notch", ch.notch, "Find and remove steady tones, such as a heterodyne")
            {
                ch.notch = !ch.notch;
                changed = true;
            }
            if flip(
                ui,
                "voice",
                ch.voice,
                "Channel audio is voice and can be recorded and transcribed",
            ) {
                ch.voice = !ch.voice;
                changed = true;
            }
        });
        ui.add_space(2.0);
        if !wfm && ch.agc {
            changed |= Self::channel_agc(ui, ch, demod, st.agc_gain_db);
        }
        if !wfm && ch.denoise {
            changed |= Self::channel_denoise(ui, ch);
        }
        if !wfm && ch.blanker.is_some() {
            changed |= Self::channel_blanker(ui, ch, st.blanked);
        }
        changed |= Self::channel_reads(ui, ch);
        if demod == Demod::Nfm {
            changed |= Self::channel_tone(ui, ch, st.code);
        }
        changed
    }

    fn channel_agc(ui: &mut egui::Ui, ch: &mut Channel, demod: Demod, gain_db: f32) -> bool {
        let mut changed = false;
        let preset = crate::chain::agc_preset(demod).unwrap_or(nodes::AgcPreset::Voice);
        ui.horizontal(|ui| {
            legend_col(ui, "agc");
            Line::new().legend("gain").measured(format!("{gain_db:+.0} dB")).show(ui);
        });
        ui.horizontal(|ui| {
            legend_col(ui, "decay");
            let mut ms = ch.agc_tune.decay_ms.unwrap_or(preset.times().1);
            let r = ui
                .add(
                    egui::DragValue::new(&mut ms)
                        .speed(10.0)
                        .range(nodes::AGC_DECAY_RANGE_MS)
                        .max_decimals(0)
                        .suffix(" ms"),
                )
                .on_hover_text("How quickly the gain climbs back after a loud signal");
            if r.changed() {
                ch.agc_tune.decay_ms = Some(ms);
            }
            changed |= settled(&r);
            Line::new().legend("max").show(ui);
            let r = ui
                .add(
                    egui::DragValue::new(&mut ch.agc_tune.max_gain_db)
                        .speed(0.5)
                        .range(nodes::AGC_MAX_GAIN_RANGE_DB)
                        .max_decimals(0)
                        .suffix(" dB"),
                )
                .on_hover_text(
                    "The most gain it will apply, so a dead channel is not lifted into a roar",
                );
            changed |= settled(&r);
        });
        changed
    }

    fn channel_denoise(ui: &mut egui::Ui, ch: &mut Channel) -> bool {
        let mut changed = false;
        ui.horizontal(|ui| {
            legend_col(ui, "nr");
            let (lo, hi) = dsp::denoise::DEPTH_RANGE_DB.into_inner();
            let mut db = ch.denoise_db;
            Line::new().legend("depth").show(ui);
            if ui
                .add(egui::DragValue::new(&mut db).speed(0.5).range(lo..=hi).suffix(" dB"))
                .on_hover_text("How far the hiss is taken down")
                .changed()
            {
                ch.denoise_db = db;
                changed = true;
            }
        });
        changed
    }

    /// Which group this channel is for, against what is being sent now.
    ///
    /// The receiver reads the tone whether or not the channel is set to one,
    /// so what is heard is offered as the thing to set: an operator on a
    /// repeater does not know its tone, and the radio does.
    fn channel_tone(ui: &mut egui::Ui, ch: &mut Channel, heard: Option<Coded>) -> bool {
        let mut changed = false;
        ui.horizontal(|ui| {
            legend_col(ui, "code");
            let set = ch.tone;
            let mut picked = set;
            let list = egui::ComboBox::from_id_salt(("chan-tone", ch.id))
                .selected_text(set.map(|c| c.label()).unwrap_or_else(|| "ANY".into()))
                .width(78.0)
                .show_ui(ui, |ui| {
                    let tones = (0..dsp::ctcss::TONES.len()).map(Coded::Tone);
                    let codes = dsp::dcs::CODES.iter().map(|d| Coded::Dcs(*d));
                    if ui.selectable_label(set.is_none(), "ANY").clicked() {
                        picked = None;
                    }
                    ui.separator();
                    for want in tones.chain(codes) {
                        if ui.selectable_label(set == Some(want), want.label()).clicked() {
                            picked = Some(want);
                        }
                    }
                });
            list.response.on_hover_text("open only on this CTCSS tone or DCS code");
            if picked != set {
                ch.tone = picked;
                changed = true;
            }
            // What the channel is carrying now, and the way to be set to it.
            let Some(heard) = heard else {
                return;
            };
            Line::new().measured(heard.label()).size(11.0).show(ui);
            if ch.tone != Some(heard)
                && ui
                    .add(egui_bench::key::Key::new("USE").outline(egui_bench::theme::VALUE))
                    .clicked()
            {
                ch.tone = Some(heard);
                changed = true;
            }
        });
        changed
    }

    fn channel_tx_code(
        ui: &mut egui::Ui,
        id: u64,
        tx: &mut crate::radio::TxSpec,
        opens_on: Option<Coded>,
    ) -> bool {
        let mut changed = false;
        ui.horizontal(|ui| {
            legend_col(ui, "code");
            let set = tx.tone;
            let mut picked = set;
            let list = egui::ComboBox::from_id_salt(("chan-tx-tone", id))
                .selected_text(set.map(|c| c.label()).unwrap_or_else(|| "NONE".into()))
                .width(78.0)
                .show_ui(ui, |ui| {
                    let tones = (0..dsp::ctcss::TONES.len()).map(Coded::Tone);
                    let codes = dsp::dcs::CODES.iter().map(|d| Coded::Dcs(*d));
                    if ui.selectable_label(set.is_none(), "NONE").clicked() {
                        picked = None;
                    }
                    ui.separator();
                    for want in tones.chain(codes) {
                        if ui.selectable_label(set == Some(want), want.label()).clicked() {
                            picked = Some(want);
                        }
                    }
                });
            list.response.on_hover_text("send this CTCSS tone or DCS code under the audio");
            if let Some(sql) = opens_on.filter(|c| picked != Some(*c))
                && ui
                    .add(egui_bench::key::Key::new("SAME").outline(egui_bench::theme::VALUE))
                    .on_hover_text("send the code it opens on")
                    .clicked()
            {
                picked = Some(sql);
            }
            if picked != set {
                tx.tone = picked;
                changed = true;
            }
        });
        changed
    }

    /// A decoder on what the channel is playing.
    ///
    /// An alert relayed on a broadcast channel, a picture on the calling
    /// frequency, a chart or a satellite pass are all in the audio of a
    /// channel somebody has already tuned. The list is the registry's, so a
    /// decoder that learns to read audio appears here the day it does.
    fn channel_reads(ui: &mut egui::Ui, ch: &mut Channel) -> bool {
        let mut changed = false;
        let readers = nodes::protocol::audio_readers();
        let selected = ch
            .reads
            .as_deref()
            .and_then(nodes::protocol::by_id)
            .map(|p| p.label().to_uppercase())
            .unwrap_or_else(|| "OFF".into());
        ui.horizontal(|ui| {
            legend_col(ui, "read");
            egui::ComboBox::from_id_salt(("chan-reads", ch.id))
                .selected_text(selected)
                .width(120.0)
                .show_ui(ui, |ui| {
                    if ui.selectable_label(ch.reads.is_none(), "OFF").clicked() {
                        ch.reads = None;
                        changed = true;
                    }
                    for p in readers {
                        let on = ch.reads.as_deref() == Some(p.id());
                        let r = ui.selectable_label(on, p.label().to_uppercase());
                        if r.clicked() && !on {
                            ch.reads = Some(p.id().to_string());
                            changed = true;
                        }
                        r.on_hover_text(format!(
                            "read {} off this channel's audio, without a second front end",
                            p.label()
                        ));
                    }
                });
        });
        changed
    }

    /// The channel's width, for when the mode's own is the wrong one.
    ///
    /// Every mode ships a width that suits what it is usually used for, and
    /// every one of them is wrong somewhere: a 25 kHz repeater clipped by a
    /// 12.5 kHz filter, a CW note buried in a 500 Hz passband next to a
    /// stronger one, an auto channel that should watch the 40 kHz somebody
    /// pointed at rather than a band a scanner block named.
    fn channel_bandwidth(ui: &mut egui::Ui, ch: &mut Channel) -> bool {
        if let Some(d) = ch.mode.demod().filter(|d| d.is_ssb()) {
            return Self::channel_edges(ui, ch, d);
        }
        let mut changed = false;
        let mut khz = ch.passband().width() / 1e3;
        ui.horizontal(|ui| {
            legend_col(ui, "bw");
            // Proportional, so the same drag is a few hundred hertz on a CW
            // filter and a few kilohertz on a broadcast channel.
            let speed = (khz / 200.0).max(0.01);
            let r = ui.add(
                egui::DragValue::new(&mut khz)
                    .speed(speed)
                    .range(0.1..=WIDEST_KHZ)
                    .max_decimals(2)
                    .suffix(" kHz"),
            );
            // The marker on the spectrum follows every frame of the drag,
            // the radio hears about it once at the end. A width change
            // rebuilds the channel, and rebuilding once per frame for as
            // long as the control was held threw away the spectrum's
            // averaging with every frame.
            if r.changed() {
                ch.bandwidth_hz = Some(khz * 1e3);
            }
            if settled(&r) && ch.bandwidth_hz.is_some() {
                changed = true;
            }
            if ch.bandwidth_hz.is_some() {
                if ui
                    .add(egui_bench::key::Key::new("RESET").outline(egui_bench::theme::FAULT))
                    .on_hover_text(format!(
                        "back to the {:.1} kHz {} asks for",
                        ch.mode.bandwidth() / 1e3,
                        ch.mode.label(),
                    ))
                    .clicked()
                {
                    ch.bandwidth_hz = None;
                    changed = true;
                }
            } else {
                Line::new().note("mode default").show(ui);
            }
        });
        changed
    }

    fn channel_blanker(ui: &mut egui::Ui, ch: &mut Channel, blanked: f32) -> bool {
        let mut changed = false;
        ui.horizontal(|ui| {
            legend_col(ui, "nb");
            let Some(db) = &mut ch.blanker else { return };
            let (lo, hi) = dsp::blanker::THRESHOLD_RANGE_DB;
            Line::new().legend("over").show(ui);
            let r = ui
                .add(
                    egui::DragValue::new(db)
                        .speed(0.2)
                        .range(lo..=hi)
                        .max_decimals(0)
                        .suffix(" dB"),
                )
                .on_hover_text("How far over the average a click stands to be cut");
            if settled(&r) {
                changed = true;
            }
            Line::new().measured(format!("{:.1}% cut", blanked * 100.0)).size(11.0).show(ui);
        });
        changed
    }

    fn channel_edges(ui: &mut egui::Ui, ch: &mut Channel, d: Demod) -> bool {
        let mut changed = false;
        let (mut low, mut high) = d.audio_edges(ch.bandwidth_hz, ch.audio_low_hz);
        ui.horizontal(|ui| {
            legend_col(ui, "pass");
            let edge = |ui: &mut egui::Ui, hz: &mut f64| {
                ui.add(
                    egui::DragValue::new(hz)
                        .speed(10.0)
                        .range(common::demod::AUDIO_EDGE_RANGE_HZ)
                        .max_decimals(0)
                        .suffix(" Hz"),
                )
            };
            let lo = edge(ui, &mut low);
            let hi = edge(ui, &mut high);
            if lo.changed() || hi.changed() {
                let (low, high) = common::demod::clamp_audio(low, high);
                ch.audio_low_hz = Some(low);
                ch.bandwidth_hz = Some(high - low);
            }
            if settled(&lo) || settled(&hi) {
                changed = true;
            }
            if ch.bandwidth_hz.is_some() || ch.audio_low_hz.is_some() {
                let (low, high) = d.audio_edges(None, None);
                if ui
                    .add(egui_bench::key::Key::new("RESET").outline(egui_bench::theme::FAULT))
                    .on_hover_text(format!(
                        "back to the {low:.0} to {high:.0} Hz {} asks for",
                        d.label()
                    ))
                    .clicked()
                {
                    ch.bandwidth_hz = None;
                    ch.audio_low_hz = None;
                    changed = true;
                }
            } else {
                Line::new().note("mode default").show(ui);
            }
        });
        changed
    }

    /// What the radio is hearing on the channel being listened to.
    ///
    /// This belongs inside the channel rather than beside the list: a station
    /// name is a property of one tuned frequency, and with several channels
    /// configured a panel-level readout gives no clue which one it describes.
    fn channel_decoding(
        ui: &mut egui::Ui,
        d: &crate::chain::Decoding,
        last: Option<common::time::Duration>,
    ) {
        use pipeline::Acquisition;
        ui.add_space(6.0);
        ui.separator();
        let (word, tint) = match (d.acquisition, last) {
            (Some(Acquisition::Locked), _) => ("locked".to_string(), theme::OK),
            (Some(Acquisition::Acquiring), _) => ("acquiring".to_string(), theme::VALUE),
            (Some(Acquisition::Searching), _) => ("searching".to_string(), theme::LEGEND),
            (None, Some(t)) => (format!("heard {} ago", ago(t)), theme::TRACE),
            (None, None) if d.heard > 0 => ("heard".to_string(), theme::TRACE),
            (None, None) => ("listening".to_string(), theme::LEGEND),
        };
        decoding_row(ui, "decode", &word, tint);
        if d.acquisition.is_none() && d.heard > 0 {
            decoding_row(ui, "frames", &d.heard.to_string(), theme::VALUE);
        }
        for (caption, value) in &d.readings {
            decoding_row(ui, caption, value, theme::VALUE);
        }
    }

    fn channel_rds(ui: &mut egui::Ui, st: &StationInfo, blend: f32) {
        if st.is_empty() && blend <= 0.01 {
            return;
        }
        ui.add_space(6.0);
        ui.separator();
        ui.horizontal(|ui| {
            let mut head = Line::new().legend("rds");
            if let Some(pi) = st.pi {
                head = head.legend(&format!("PI {pi:04X}"));
            }
            head.show(ui);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                // Stereo belongs here too: it is a property of this station,
                // and it fades with the blend because the audio does.
                let t = blend.clamp(0.0, 1.0);
                if t > 0.01 {
                    let c = theme::TRACE.gamma_multiply(0.35 + 0.65 * t);
                    Line::new()
                        .value(if t > 0.99 { "stereo" } else { "blend" })
                        .tint(c)
                        .size(11.0)
                        .show(ui);
                }
            });
        });
        if let Some(n) = &st.name {
            // Cyan, not amber: this is what the radio heard, not something the
            // operator set.
            Line::new().measured(n).size(15.0).show(ui);
        }
        if let Some(p) = st.pty {
            Line::new().legend(p).show(ui);
        }
        if let Some(rt) = &st.radiotext {
            ui.add_space(2.0);
            // Radiotext is up to 64 characters and the strip is narrow, so let
            // it wrap rather than truncating a song title mid-word.
            Line::new().note(rt).wrapped(ui);
        }
    }

    /// The transmit half of a channel.
    ///
    /// Where the key would be on an agent channel: what the agent is doing.
    ///
    /// The same shape as the key so the strip does not jump when a channel is
    /// switched to the agent, and lit the same amber when it is on air, but
    /// it takes no clicks. Every step is named. A model fetching three
    /// gigabytes, a chat server not answering and a card making speech take
    /// wildly different lengths of time, and one word covering all of them is
    /// a readout that cannot be used to decide whether to wait.
    fn agent_key(
        ui: &mut egui::Ui,
        id: u64,
        air: &crate::agent::channel::AgentChannel,
        fault: Option<&'static str>,
    ) {
        use crate::agent::channel::State;
        let mine = air.on == Some(id);
        let state = mine.then_some(air.state);
        let on_air = state == Some(State::OnAir);
        let (rect, r) =
            ui.allocate_exact_size(Vec2::new(ui.available_width(), 30.0), Sense::hover());
        // What the speech model is doing, which is the slow half and the one
        // with a download in it.
        let voice = crate::agent::voice::health();
        let word = match (state, &voice.state) {
            (None, _) => "not the agent's channel".to_string(),
            // It is listening and it will never answer, which is the one
            // state the old readout could not tell from working.
            (Some(State::Listening), _) if fault.is_some() => fault.unwrap_or_default().to_string(),
            (Some(State::Speaking), crate::transcripts::ModelState::Fetching) => {
                match voice.fetch.fraction() {
                    Some(f) => format!("fetching the voice {:.0}%", f * 100.0),
                    None => "fetching the voice".to_string(),
                }
            }
            (Some(State::Speaking), crate::transcripts::ModelState::Loading) => {
                "loading the voice".to_string()
            }
            (Some(s), _) => s.label().to_string(),
        };
        if ui.is_rect_visible(rect) {
            let p = ui.painter();
            let (fill, ink) = match on_air {
                true => (theme::READOUT, theme::PANEL),
                false => (theme::WELL, theme::READOUT),
            };
            p.rect_filled(rect, 3.0, fill);
            p.rect_stroke(rect, 3.0, Stroke::new(1.0, theme::ETCH), egui::StrokeKind::Inside);
            let font = theme::legend_font(13.0);
            let label = match on_air {
                true => "ON AIR".to_string(),
                false => word.to_ascii_uppercase(),
            };
            let galley = p.layout_no_wrap(label, font, ink);
            let icon = 22.0;
            let gap = 8.0;
            let total = icon + gap + galley.size().x;
            let x0 = rect.center().x - total / 2.0;
            crate::icons::Icon::Transmit.paint(
                p,
                Rect::from_center_size(
                    Pos2::new(x0 + icon / 2.0, rect.center().y),
                    Vec2::splat(icon),
                ),
                ink,
            );
            p.galley(
                Pos2::new(x0 + icon + gap, rect.center().y - galley.size().y / 2.0),
                galley,
                ink,
            );
        }
        // What it last heard on this channel, so an operator can see it is
        // being read at all and see how it was read: the name has to survive
        // a squelched FM channel and a small speech model, and "shark" comes
        // back as "sharp" often enough to be worth showing.
        if mine
            && !on_air
            && let Some(h) = &air.last
        {
            let note = match h.passed {
                None => "taken".to_string(),
                Some(p) => p.label().to_string(),
            };
            let mut line = Line::new().legend("heard");
            if let Some(from) = &h.from {
                line = line.value(from.clone()).size(11.0);
            }
            line.measured(h.text.clone()).size(11.0).gap(8.0).legend(&note).size(11.0).elided(ui);
        }
        let why = match (fault, &voice.state, mine) {
            (Some(f), _, _) => format!("the agent cannot answer: {f}. Set it in Agent settings"),
            (_, crate::transcripts::ModelState::Failed(e), _) => {
                format!("the agent cannot speak: {e}")
            }
            (_, _, false) => "Give this channel to the agent in the Agent settings".to_string(),
            (_, _, true) => "The agent keys this channel itself when it has an answer".to_string(),
        };
        r.on_hover_text(why);
    }

    /// The vox: a switch, and a threshold set against the level it is being
    /// compared with.
    ///
    /// The fader's handle is the threshold and the bar behind it is the
    /// audio the vox is deciding on, which is the audio that would go on air
    /// rather than the raw microphone: a threshold set against a different
    /// number than the one being compared is a threshold nobody trusts.
    fn channel_vox(
        ui: &mut egui::Ui,
        tx: &mut crate::radio::TxSpec,
        (level, held): (f32, bool),
    ) -> bool {
        let mut changed = false;
        ui.horizontal(|ui| {
            legend_col(ui, "vox");
            if egui_bench::panel::toggle(ui, "on", tx.vox.on)
                .on_hover_text("Let speech key the channel instead of a hand")
                .clicked()
            {
                tx.vox.on = !tx.vox.on;
                changed = true;
            }
            if !tx.vox.on {
                return;
            }
            let mut t = tx.vox.threshold;
            if ui.add(Fader::new(&mut t, level).width(VU_W - 40.0)).changed() {
                tx.vox.threshold = t.clamp(0.0, 1.0);
                changed = true;
            }
        });
        if !tx.vox.on {
            return changed;
        }
        // What anti-trip is doing right now, in the one place it can be seen.
        // Without it a vox that will not key while a station is being
        // listened to looks broken.
        if held {
            ui.horizontal(|ui| {
                ui.add_space(LEGEND_W);
                Line::new()
                    .value("held up while the receiver is playing")
                    .size(11.0)
                    .tint(theme::TRACE)
                    .show(ui);
            });
        }
        ui.horizontal(|ui| {
            legend_col(ui, "tail");
            let mut ms = tx.vox.tail_ms;
            if ui
                .add(egui::DragValue::new(&mut ms).speed(10.0).range(0.0..=5_000.0).suffix(" ms"))
                .on_hover_text("How long the key stays down after a voice stops")
                .changed()
            {
                tx.vox.tail_ms = ms;
                changed = true;
            }
            if egui_bench::panel::toggle(ui, "anti-trip", tx.vox.anti_trip)
                .on_hover_text("Ignore what the speaker is playing; turn it off for a headset")
                .clicked()
            {
                tx.vox.anti_trip = !tx.vox.anti_trip;
                changed = true;
            }
        });
        changed
    }

    /// The courtesy tone that ends an over, on every channel that transmits
    /// audio rather than only on one with a vox: the key comes up by hand,
    /// by voice or by the agent, and all three end the same over.
    fn channel_roger(ui: &mut egui::Ui, id: u64, tx: &mut crate::radio::TxSpec) -> bool {
        use nodes::RogerStyle;
        let mut changed = false;
        let was = tx.roger_style.sends(tx.roger_ms).then_some(tx.roger_style);
        let mut roger = was;
        let named: Vec<(Option<RogerStyle>, String, &str)> =
            std::iter::once((None, "OFF".to_string(), "Nothing at the end of an over"))
                .chain(
                    RogerStyle::ALL
                        .iter()
                        .map(|s| (Some(*s), s.label().to_uppercase(), s.describe())),
                )
                .collect();
        let options: Vec<(Option<RogerStyle>, &str, &str)> =
            named.iter().map(|(v, label, tip)| (*v, label.as_str(), *tip)).collect();
        ui.horizontal(|ui| {
            legend_col(ui, "roger");
            pick(ui, ("roger", id), &mut roger, &options);
        });
        if roger != was {
            (tx.roger_style, tx.roger_ms) = match roger {
                None => (RogerStyle::Tone, 0.0),
                Some(RogerStyle::Tone) => (RogerStyle::Tone, ROGER_BEEP_MS),
                Some(style) => (style, tx.roger_ms),
            };
            changed = true;
        }
        match roger {
            None => {}
            Some(RogerStyle::Tone) => {
                changed |= number(
                    ui,
                    "beep",
                    &mut tx.roger_ms,
                    5.0,
                    0.0..=nodes::ROGER_MAX_MS,
                    " ms",
                    "How long the courtesy tone lasts",
                );
                changed |= number(
                    ui,
                    "pitch",
                    &mut tx.roger_hz,
                    10.0,
                    300.0..=3_000.0,
                    " Hz",
                    "What pitch the courtesy tone is sent at",
                );
            }
            Some(RogerStyle::Quindar) => {
                changed |= number(
                    ui,
                    "lead",
                    &mut tx.roger_lead_ms,
                    10.0,
                    0.0..=nodes::QUINDAR_LEAD_MAX_MS,
                    " ms",
                    "Carrier alone before the opening tone, so the far radio's squelch is open when it arrives",
                );
            }
            Some(_) => {}
        }
        changed
    }

    /// Drawn on every channel of a radio that can transmit, and on none of a
    /// radio that cannot: a key that always fails is worse than no key, since
    /// the operator learns to press it.
    ///
    /// There is no mode here. A channel is one frequency and one mode, and it
    /// transmits in the mode it receives: a radio that listens in NFM and
    /// keys up in AM cannot be worked by whoever is on the other end.
    fn channel_tx(ui: &mut egui::Ui, ch: &mut Channel, inputs: ChannelTx<'_>) -> bool {
        let ChannelTx {
            keyed,
            mic,
            mic_clipped,
            vox,
            keying,
            cmds,
            chain,
            sub_file,
            sub_pick,
            capture,
            capture_pick,
            files,
            air,
            air_fault,
            open,
        } = inputs;
        let mut changed = false;
        // Nothing to draw for a mode with no modulator behind it. A dead key
        // and a line of apology take as much room as the controls do and
        // offer nothing: a channel that cannot transmit is a receiving
        // channel, which is what the rest of the strip already shows.
        let sends = ch.tx.map(|t| t.source).unwrap_or(crate::radio::TxSource::Tone);
        let Some(mode) = crate::radio::tx_mode_for(&ch.mode, sends) else {
            return false;
        };
        let (id, opens_on) = (ch.id, ch.tone);
        let tx = ch.tx.get_or_insert_with(crate::radio::TxSpec::default);
        let digital = matches!(mode, crate::radio::TxMode::Digital(_));
        let controls = TxControls::of(mode, chain);

        if open {
            let sends_on = format!("{} {:.4} MHz", mode.label(), (ch.freq + tx.shift_hz) / 1e6);
            section_at(ui, "transmit", Some(sends_on));

            // A data mode has no microphone and no test tone: what it sends is
            // whatever the operator put on the stage that holds it, and there is
            // nothing to draw until that stage has been found.
            if !digital {
                ui.horizontal(|ui| {
                    legend_col(ui, "send");
                    changed |= pick(
                        ui,
                        ("tx-source", id),
                        &mut tx.source,
                        &[
                            (TxSource::Mic, "MIC", "What the microphone hears"),
                            (TxSource::Tone, "TONE", "A steady test tone"),
                            (TxSource::Agent, "AGENT", "The agent's own voice, when it answers"),
                            (TxSource::Sub, "SUB", "A Flipper .sub file, replayed"),
                            (TxSource::Capture, "IQ", "A recorded span, sent back out"),
                        ],
                    );
                });
            }
            // Its own row. Right-aligned beside the source buttons it was drawn
            // over them at the strip's default width, and the buttons underneath
            // could not be pressed.
            let mut khz = tx.shift_hz / 1e3;
            if number(
                ui,
                "shift",
                &mut khz,
                0.1,
                -10_000.0..=10_000.0,
                " kHz",
                "Transmit this far off the channel, for a repeater",
            ) {
                tx.shift_hz = khz * 1e3;
                changed = true;
            }
            if matches!(mode, crate::radio::TxMode::Nfm | crate::radio::TxMode::Fm)
                && matches!(tx.source, TxSource::Mic | TxSource::Tone | TxSource::Agent)
            {
                changed |= Self::channel_tx_code(ui, id, tx, opens_on);
            }

            match tx.source {
                // Nothing but the tone that ends its overs: the panel where the
                // key would be says what the agent is doing, which is the same
                // thing said better.
                TxSource::Agent => {
                    changed |= Self::channel_roger(ui, id, tx);
                }
                TxSource::Sub => {
                    // The file is parsed on the interface and handed to the
                    // radio thread whole (`Cmd::SubFile`), so the chain reads
                    // what was checked rather than re-reading a path mid-over.
                    let name = sub_file.map_or_else(
                        || "nothing: choose a .sub".to_string(),
                        |f| {
                            std::path::Path::new(&f.path)
                                .file_name()
                                .map(|n| n.to_string_lossy().into_owned())
                                .unwrap_or_else(|| f.path.clone())
                        },
                    );
                    ui.horizontal(|ui| {
                        legend_col(ui, "file");
                        if ui
                            .add(
                                egui_bench::key::Key::new("OPEN").outline(egui_bench::theme::VALUE),
                            )
                            .on_hover_text("Choose a Flipper .sub file to replay")
                            .clicked()
                        {
                            sub_pick.ask(ui.ctx());
                        }
                        if let Some(f) = sub_file {
                            if ui
                                .add(
                                    egui_bench::key::Key::new("CLEAR")
                                        .outline(egui_bench::theme::FAULT),
                                )
                                .on_hover_text("Transmit nothing")
                                .clicked()
                            {
                                cmds.push(Cmd::SubFile(None));
                                sub_pick.file = None;
                                changed = true;
                            }
                            Line::new()
                                .value(format!(
                                    "{} {:.4} MHz {}",
                                    f.label(),
                                    f.file.frequency as f64 / 1e6,
                                    f.file.preset.label()
                                ))
                                .size(11.0)
                                .show(ui);
                        }
                        Line::new().value(name).size(11.0).elided(ui);
                    });
                    if let Some(f) = sub_file
                        && f.file.frequency != (ch.freq + tx.shift_hz) as u64
                        && ui
                            .add(
                                egui_bench::key::Key::new("TUNE").outline(egui_bench::theme::VALUE),
                            )
                            .on_hover_text("Move the dial to the file's own frequency")
                            .clicked()
                    {
                        cmds.push(Cmd::Center(common::Hz(f.file.frequency)));
                        changed = true;
                    }
                }
                TxSource::Capture => {
                    ui.horizontal(|ui| {
                        legend_col(ui, "iq");
                        if ui
                            .add(
                                egui_bench::key::Key::new("OPEN").outline(egui_bench::theme::VALUE),
                            )
                            .on_hover_text("Choose a recorded span to send back out")
                            .clicked()
                        {
                            capture_pick.ask(ui.ctx());
                        }
                        if capture.is_some()
                            && ui
                                .add(
                                    egui_bench::key::Key::new("CLEAR")
                                        .outline(egui_bench::theme::FAULT),
                                )
                                .on_hover_text("Transmit nothing")
                                .clicked()
                        {
                            cmds.push(Cmd::TxCapture(None));
                            capture_pick.file = None;
                            changed = true;
                        }
                        let name = capture.map_or_else(
                            || "nothing: choose a capture".to_string(),
                            |c| format!("{} ({:.1}s)", c.label(), c.seconds),
                        );
                        Line::new().value(name).size(11.0).elided(ui);
                    });
                    // What is about to be radiated, said before the key is
                    // pressed: a recording is somebody else's transmission, and
                    // in most places sending it back out is an offence.
                    if let Some(c) = capture {
                        let where_at = match c.center {
                            Some(hz) => format!("recorded at {:.4} MHz", hz.as_f64() / 1e6),
                            None => "recorded at an unknown frequency".to_string(),
                        };
                        ui.horizontal(|ui| {
                            ui.add_space(28.0);
                            Line::new()
                                .value(format!(
                                    "{where_at}, sending on {:.4} MHz",
                                    (ch.freq + tx.shift_hz) / 1e6
                                ))
                                .size(11.0)
                                .show(ui);
                        });
                        ui.horizontal(|ui| {
                            ui.add_space(28.0);
                            Line::new()
                                .value("this puts somebody else's signal on the air")
                                .size(11.0)
                                .tint(theme::FAULT)
                                .show(ui);
                        });
                        if c.center.is_some_and(|hz| hz.as_f64() != ch.freq + tx.shift_hz)
                            && ui
                                .add(
                                    egui_bench::key::Key::new("TUNE")
                                        .outline(egui_bench::theme::VALUE),
                                )
                                .on_hover_text("Move the dial to where the capture was made")
                                .clicked()
                        {
                            cmds.push(Cmd::Center(c.center.expect("checked just above")));
                            changed = true;
                        }
                    }
                }
                // A data mode that sends a file gets a picker for it and its
                // remaining fields underneath: a picture has a mode and a pause
                // as well as a picture.
                _ if digital && controls.as_ref().is_some_and(|c| c.file().is_some()) => {
                    let controls = controls.as_ref().expect("the arm matched on it");
                    let carries = controls.file().expect("the arm matched on it");
                    let node = controls.node;
                    let field = controls.param(carries);
                    let path = field
                        .and_then(|p| p.value.as_str().map(str::to_string))
                        .unwrap_or_default();
                    // What the stage calls what it sends, so a multiplex asks
                    // for a stream and a picture asks for a picture.
                    let what = match field.map(|p| p.label.as_str()).unwrap_or_default() {
                        "" => "file".to_string(),
                        label => label.to_lowercase(),
                    };
                    ui.horizontal(|ui| {
                        Line::new().legend(&what).show(ui);
                        let chosen = std::path::Path::new(&path);
                        let name = match path.is_empty() {
                            true => "nothing: the test card".to_string(),
                            false => chosen
                                .file_name()
                                .map(|n| n.to_string_lossy().into_owned())
                                .unwrap_or(path.clone()),
                        };
                        let open = ui
                            .add(
                                egui_bench::key::Key::new("OPEN").outline(egui_bench::theme::VALUE),
                            )
                            .on_hover_text(format!("Choose the {what}"));
                        if open.clicked() {
                            files.ask(ui.ctx(), node, carries, "Choose what to transmit");
                        }
                        // Putting it back to nothing is a transmission too: the
                        // test card, which is what an empty setting means.
                        if !path.is_empty()
                            && ui
                                .add(
                                    egui_bench::key::Key::new("CLEAR")
                                        .outline(egui_bench::theme::FAULT),
                                )
                                .on_hover_text("Transmit the test card instead")
                                .clicked()
                        {
                            cmds.push(Cmd::NodeParam(
                                node,
                                carries.into(),
                                pipeline::param::ParamValue::Text(String::new()),
                            ));
                        }
                        // Cut short: a file name is as long as somebody else
                        // made it, and a strip as wide as the longest one is a
                        // strip nobody can use.
                        Line::new().value(name).size(11.0).elided(ui);
                    });
                    for prm in controls.params.iter().filter(|p| p.name != carries) {
                        if let Some(cmd) = tx_field(ui, node, prm, keying) {
                            cmds.push(cmd);
                        }
                    }
                }
                // What a page, a beacon or an over says. The stage describes its
                // own fields, so a protocol added later is drawn here without
                // this knowing anything about it, exactly as the chain view
                // renders a stage it has never heard of.
                _ if digital => {
                    if let Some(controls) = &controls {
                        for prm in &controls.params {
                            if let Some(cmd) = tx_field(ui, controls.node, prm, keying) {
                                cmds.push(cmd);
                            }
                        }
                    }
                }
                TxSource::Mic => {
                    // The microphone's own fader and meter, read the way the
                    // channel's audio is: the level beside the control that sets
                    // it, so an operator can see they are being heard.
                    ui.horizontal(|ui| {
                        legend_col(ui, "mic");
                        let mut g = tx.mic_gain / nodes::MIC_GAIN_MAX;
                        if ui.add(Fader::new(&mut g, mic).width(VU_W)).changed() {
                            tx.mic_gain = (g * nodes::MIC_GAIN_MAX).clamp(0.0, nodes::MIC_GAIN_MAX);
                            changed = true;
                        }
                        Line::new().value(format!("{:.1}x", tx.mic_gain)).size(11.0).show(ui);
                    });
                    if mic_clipped {
                        ui.horizontal(|ui| {
                            ui.add_space(28.0);
                            Line::new()
                                .value("input clipping: lower the microphone boost")
                                .size(11.0)
                                .tint(theme::FAULT)
                                .show(ui);
                        });
                    }
                    changed |= Self::channel_vox(ui, tx, vox);
                    changed |= Self::channel_roger(ui, id, tx);
                }
                TxSource::Tone => {
                    changed |= number(
                        ui,
                        "tone",
                        &mut tx.tone_hz,
                        10.0,
                        100.0..=5_000.0,
                        " Hz",
                        "The pitch of the test tone",
                    );
                    let mut trim = f64::from(tx.trim_db);
                    if number(
                        ui,
                        "trim",
                        &mut trim,
                        0.5,
                        0.0..=20.0,
                        " dB",
                        "How far under full deviation the tone is sent",
                    ) {
                        tx.trim_db = trim as f32;
                        changed = true;
                    }
                    changed |= Self::channel_roger(ui, id, tx);
                }
            }
        }

        ui.add_space(4.0);
        // An agent channel has no key: the agent decides when to answer and
        // keys it itself, so a key here is a control that either does nothing
        // or transmits silence over the top of the reply. What goes in its
        // place is what the agent is doing, which is the thing an operator
        // watching this channel actually wants to know.
        if tx.source == TxSource::Agent {
            Self::agent_key(ui, ch.id, air, air_fault);
            return changed;
        }
        if let Some(why) = controls.as_ref().and_then(TxControls::missing) {
            ui.add_space(2.0);
            Line::new().note(why).size(11.0).wrapped(ui);
            return changed;
        }
        let keyed_here = keyed.is_some_and(|(k, _)| k == ch.id);
        let ready = keyed.is_none_or(|(_, ready)| ready);
        // The key: the whole width of the strip, the transmit mark and the
        // word together in the middle, lit amber while on air. Sensed as a
        // drag, not a click: a button that only senses clicks reports the
        // press and then stops tracking the pointer, so a key held down came
        // back up on its own after a frame or two.
        let (rect, key) =
            ui.allocate_exact_size(Vec2::new(ui.available_width(), 30.0), Sense::click_and_drag());
        if ui.is_rect_visible(rect) {
            let p = ui.painter();
            let (fill, ink) = if keyed_here && !ready {
                (theme::FAULT, theme::PANEL)
            } else if keyed_here {
                (theme::READOUT, theme::PANEL)
            } else if key.hovered() {
                (theme::ETCH, theme::VALUE)
            } else {
                (theme::WELL, theme::READOUT)
            };
            p.rect_filled(rect, 3.0, fill);
            p.rect_stroke(rect, 3.0, Stroke::new(1.0, theme::ETCH), egui::StrokeKind::Inside);
            let label = match (keyed_here, ready) {
                (true, false) => "WAIT",
                (true, true) => "ON AIR",
                (false, _) => "TRANSMIT",
            };
            let font = theme::legend_font(13.0);
            let galley = p.layout_no_wrap(label.to_string(), font, ink);
            let icon = 22.0;
            let gap = 8.0;
            let total = icon + gap + galley.size().x;
            let x0 = rect.center().x - total / 2.0;
            crate::icons::Icon::Transmit.paint(
                p,
                Rect::from_center_size(
                    Pos2::new(x0 + icon / 2.0, rect.center().y),
                    Vec2::splat(icon),
                ),
                ink,
            );
            p.galley(
                Pos2::new(x0 + icon + gap, rect.center().y - galley.size().y / 2.0),
                galley,
                ink,
            );
        }
        let mine = keying.at == Some(ch.id);
        let latched_here = mine && keying.latched;
        let hint = match latched_here {
            true => "Click to stop transmitting",
            false => "Hold to transmit, or right click to leave it keyed",
        };
        key.clone().on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text(hint);
        // Held from the pointer rather than from the widget. A key that asks
        // the button whether it is still pressed is a key that lets go
        // whenever the panel relaids itself underneath it: on WFM the RDS
        // readout appears the moment a station is identified, everything
        // below it moves, and the carrier dropped mid-word. What is held is
        // the mouse button, and it stays held until it is let go.
        let down = ui.input(|i| i.pointer.primary_down());
        // Right click latches, because a net, a long over or a tuning carrier
        // is not something to hold a mouse button through. A left click while
        // it is latched lets it go, so the same key both starts and stops it.
        let latch = key.secondary_clicked();
        let hold = !mine && down && key.is_pointer_button_down_on();
        let stop = (mine && latch) || (mine && keying.latched && key.clicked());
        if stop || (mine && !keying.latched && !down) {
            *keying = Default::default();
            cmds.push(Cmd::Key(None));
        } else if latch || hold {
            // The radio ignores a key on a radio that is already keyed, so a
            // latch moving to another channel lets the first one go first.
            if keying.at.is_some() {
                cmds.push(Cmd::Key(None));
            }
            *keying =
                crate::ui::state::Keying { at: Some(ch.id), latched: latch, ..Default::default() };
            cmds.push(Cmd::Key(Some(ch.id)));
        }
        changed
    }

    /// Draw the strip, and collect what it wants done.
    pub(super) fn show(mut self, ui: &mut egui::Ui) -> Vec<Action> {
        Panel::right("channels")
            .default_size(285.0)
            // The strip is a fixed column of controls, not a pane that grows
            // to fit a reading: a long name belongs cut short inside it.
            .max_size(360.0)
            .frame(
                egui::Frame::NONE
                    .fill(theme::PANEL)
                    .inner_margin(egui::Margin::symmetric(12, 10)),
            )
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    Line::new().legend("channels").show(ui);
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        // The way out of the strip is on the strip. It comes
                        // back from the panels at the right of the top bar,
                        // which is where everything that appears and
                        // disappears is switched.
                        if crate::icons::icon_button_sized(
                            ui,
                            crate::icons::Icon::Hide,
                            "Hide the channel strip",
                            true,
                            false,
                            18.0,
                        )
                        .clicked()
                        {
                            self.settings.edit(|s| s.strip = false);
                        }
                        ui.add_space(6.0);
                        if ui.add(egui_bench::key::Key::new("BANK").outline(egui_bench::theme::VALUE)).on_hover_text("saved channels").clicked() {
                            self.acts.push(Action::Open(Settings::Memory));
                        }
                    });
                });
                ui.add_space(6.0);

                // The master, which every channel's own level runs into.
                // Call audio has a level of its own and it is set on the
                // calls page: it is not a channel anybody tuned, and a fader
                // for it under the master read as a second master.
                let out_level = self.radio.map(|r| r.status.out_level()).unwrap_or(0.0);
                ui.horizontal(|ui| {
                    Line::new().legend("master").show(ui);
                    if ui.add(Fader::new(&mut self.st.volume, out_level).width(VU_W)).changed() {
                        self.cmds.push(Cmd::StageParam(
                            derived::SPEAKER,
                            "master".into(),
                            ParamValue::Float(self.st.volume as f64),
                        ));
                    }
                    // The master mute is the bus's own, not a sweep over the
                    // channel mutes: muting every channel left calls, replays
                    // and any chain drawn by hand still coming out of the
                    // speaker, which is not what a master mute means.
                    if crate::icons::icon_button(
                        ui,
                        if self.st.muted {
                            crate::icons::Icon::Mute
                        } else {
                            crate::icons::Icon::Sound
                        },
                        "Mute everything",
                        true,
                        self.st.muted,
                    )
                    .clicked()
                    {
                        self.st.muted = !self.st.muted;
                        self.cmds.push(Cmd::StageParam(
                            derived::SPEAKER,
                            "muted".into(),
                            ParamValue::Bool(self.st.muted),
                        ));
                    }
                });
                // What the speaker is mixing is not listed here. Every
                // conversation it carries is a row on the call list, with
                // who, to whom, on what and for how long, and a channel is
                // a strip below: a second list under the master said the
                // same thing in fewer words and moved everything under it
                // whenever somebody spoke.
                let strips = self.radio.map(|r| r.status.strips()).unwrap_or_default();
                // A playback is the one thing with nowhere else to appear,
                // and it has controls rather than a line of text.
                let left = self.radio.map(|r| r.status.replay_left_s()).unwrap_or(0.0);
                if left > 0.0 {
                    ui.add_space(6.0);
                    Self::playback(
                        ui,
                        left,
                        strips.inputs.iter().find(|s| s.stage == derived::REPLAY_FADER),
                        self.cmds,
                    );
                }

                ui.add_space(8.0);

                if self.st.channels.is_empty() {
                    Line::new().note("Click the spectrum to tune a channel.").show(ui);
                }

                let states: Vec<ChannelState> =
                    self.radio.map(|r| r.status.channel_states()).unwrap_or_default();
                // What the radio can do, asked of the radio: an RTL-SDR gets
                // no transmit controls at all rather than controls that fail.
                let can_tx = self
                    .radio
                    .map(|r| r.status.can_transmit.load(std::sync::atomic::Ordering::Relaxed))
                    .unwrap_or(false);
                // What the microphone is hearing, for the meter beside the
                // key.
                let mic = self
                    .radio
                    .map(|r| {
                        f32::from_bits(
                            r.status.mic_level.load(std::sync::atomic::Ordering::Relaxed),
                        )
                    })
                    .unwrap_or(0.0);
                let keyed = self
                    .radio
                    .map(|r| {
                        let o = std::sync::atomic::Ordering::Relaxed;
                        (r.status.keyed.load(o), r.status.talk_ready.load(o))
                    })
                    .filter(|(id, _)| *id != 0);
                let mic_clipped = self
                    .radio
                    .is_some_and(|r| r.status.mic_clipped.load(std::sync::atomic::Ordering::Relaxed));
                // What the vox is deciding on, and whether the receiver's own
                // audio is what is holding the key up.
                let vox = self
                    .radio
                    .map(|r| {
                        let o = std::sync::atomic::Ordering::Relaxed;
                        (
                            f32::from_bits(r.status.vox_level.load(o)),
                            r.status.vox_held.load(o),
                        )
                    })
                    .unwrap_or((0.0, false));
                let mut remove = None;
                let mut tune = None;
                egui::ScrollArea::vertical()
                    .id_salt("strip-channels")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                for (i, ch) in self.st.channels.iter_mut().enumerate() {
                    let active = self.st.listening == Some(i);
                    let open = self.st.unfolded.contains(&ch.id);
                    // Both strips take the panel fill. The selected one used a
                    // lighter wash, which was the exact colour of a slider's
                    // handle and trough, so the volume control disappeared
                    // into the strip it sat on. Selection is carried by the
                    // amber edge and the lit bar instead, which is how it is
                    // marked on a mixing desk: a lamp, not a change of paint.
                    egui::Frame::NONE
                        .fill(theme::PANEL)
                        .stroke(Stroke::new(
                            if active { 1.5 } else { 1.0 },
                            if active { theme::READOUT } else { theme::ETCH },
                        ))
                        .corner_radius(2.0)
                        .inner_margin(egui::Margin::same(8))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                // A lit bar marks the channel you are hearing.
                                let (r, _) = ui.allocate_exact_size(Vec2::new(3.0, 16.0), Sense::hover());
                                ui.painter().rect_filled(
                                    r,
                                    1.0,
                                    if active { theme::READOUT } else { theme::ETCH },
                                );
                                // As wide as what is left after the two
                                // buttons on the right: a satellite channel
                                // is named after its transmitter, and ninety
                                // points cut that off mid-callsign.
                                let room = (ui.available_width() - 60.0).max(90.0);
                                egui_bench::form::clipboard_menu(ui.add(
                                    egui::TextEdit::singleline(&mut ch.label)
                                        .desired_width(room)
                                        .frame(egui::Frame::NONE),
                                ));
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        let more = crate::icons::icon_button_sized(
                                            ui,
                                            crate::icons::Icon::More,
                                            "Save or remove this channel",
                                            true,
                                            false,
                                            18.0,
                                        );
                                        egui::Popup::menu(&more).show(|ui| {
                                            ui.set_min_width(180.0);
                                            Line::new().legend("save to group").show(ui);
                                            let r = egui_bench::form::field(ui, self.memory_group, "group");
                                            let enter = r.lost_focus()
                                                && ui.input(|i| i.key_pressed(egui::Key::Enter));
                                            if enter || ui.add(egui_bench::key::Key::new("SAVE").outline(egui_bench::theme::VALUE)).clicked() {
                                                self.memory.add(crate::memory::Saved {
                                                    group: self.memory_group.clone(),
                                                    label: ch.label.clone(),
                                                    freq: ch.freq,
                                                    mode: ch.mode.clone(),
                                                    bandwidth_hz: ch.bandwidth_hz,
                                                    audio_low_hz: ch.audio_low_hz,
                                                    tx: ch.tx,
                                                    tone: ch.tone,
                                                });
                                                let _ = self.memory.save();
                                                ui.close();
                                            }
                                            ui.add_space(6.0);
                                            if ui.add(egui_bench::key::Key::new("REMOVE").outline(egui_bench::theme::FAULT)).clicked() {
                                                remove = Some(i);
                                                ui.close();
                                            }
                                        });
                                        let (icon, tip) = match open {
                                            true => (crate::icons::Icon::Unfolded, "Fold this channel's settings away"),
                                            false => (crate::icons::Icon::Folded, "Show this channel's settings"),
                                        };
                                        if crate::icons::icon_button_sized(ui, icon, tip, true, open, 18.0)
                                            .clicked()
                                        {
                                            if open {
                                                self.st.unfolded.remove(&ch.id);
                                            } else {
                                                self.st.unfolded.insert(ch.id);
                                            }
                                        }
                                    },
                                );
                            });
                            // Per-digit, like the main tuner: the wheel over a
                            // digit steps that decade, so tuning is repeatable
                            // rather than depending on pointer speed. Not on a
                            // channel a satellite pass is tuning: a digit
                            // typed there is overwritten within the second,
                            // which is a control that appears to do nothing.
                            ui.add_enabled_ui(!ch.doppler, |ui| {
                                let d = self.st.dial.compact(ui, ch.freq, 23.0);
                                if d.changed {
                                    ch.freq = d.hz;
                                    tune = Some(i);
                                }
                            });
                            if ch.doppler {
                                Line::new()
                                    .legend("doppler")
                                    .value("following the pass")
                                    .tint(theme::TRACE)
                                    .size(11.0)
                                    .show(ui);
                            }
                            // A channel the span does not cover is not built,
                            // and says so where the channel is rather than
                            // as an error: a session restored on another
                            // tuning leaves several of these, and they are
                            // waiting for the dial, not wrong.
                            let reach = (ch.freq - self.center).abs() <= self.rate / 2.0;
                            let mut line = Line::new().legend(&bands::where_at(ch.freq));
                            if !reach {
                                line = line.gap(12.0).legend("outside span").tint(theme::FAULT);
                            }
                            line.show(ui);
                            ui.add_space(4.0);
                            // Everything below is about a channel that runs,
                            // and this one cannot until the dial reaches it.
                            ui.add_enabled_ui(reach, |ui| {
                            // One list rather than three rows of buttons.
                            // A channel is in one mode, the modes are a
                            // closed set, and eleven buttons across a narrow
                            // panel spent more space on what a channel is not
                            // doing than on what it is.
                            ui.horizontal(|ui| {
                                let label = ch.mode.label();
                                egui::ComboBox::from_id_salt(("chan-mode", ch.id))
                                    .selected_text(label)
                                    .width(120.0)
                                    .show_ui(ui, |ui| {
                                        for m in [
                                            Demod::Wfm,
                                            Demod::Nfm,
                                            Demod::Am,
                                            Demod::Usb,
                                            Demod::Lsb,
                                            Demod::Cw,
                                        ] {
                                            let want = ChanMode::Audio(m);
                                            let on = ch.mode == want;
                                            if ui.selectable_label(on, m.label()).clicked() && !on {
                                                ch.mode = want;
                                                tune = Some(i);
                                            }
                                        }
                                        ui.separator();
                                        // The scanner table's own front end,
                                        // put where the operator points: it
                                        // finds whatever transmits inside
                                        // this channel's width and gives
                                        // each source the decoder that
                                        // reads it.
                                        let on = ch.mode == ChanMode::Auto;
                                        let r = ui.selectable_label(on, "AUTO");
                                        if r.clicked() && !on {
                                            ch.mode = ChanMode::Auto;
                                            tune = Some(i);
                                        }
                                        r.on_hover_text(
                                            "find and decode everything inside this channel's bandwidth",
                                        );
                                        // Every protocol the registry
                                        // knows, rather than a list kept
                                        // here: picking one runs that
                                        // decoder on this frequency alone,
                                        // which is what makes a single
                                        // channel readable with the scanner
                                        // switched off.
                                        for (kind, width) in crate::chain::channel_fronts() {
                                            let want = ChanMode::Decode(kind.to_string());
                                            let on = ch.mode == want;
                                            let r = ui.selectable_label(
                                                on,
                                                crate::chain::front_label(kind),
                                            );
                                            if r.clicked() && !on {
                                                ch.mode = want;
                                                tune = Some(i);
                                            }
                                            let width = if width >= 1e6 {
                                                format!("{:.1} MHz", width / 1e6)
                                            } else {
                                                format!("{:.1} kHz", width / 1e3)
                                            };
                                            r.on_hover_text(format!(
                                                "decode this frequency as {} in a {width} channel",
                                                crate::chain::front_label(kind),
                                            ));
                                        }
                                    });
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        // Every channel can be on at once and
                                        // they mix, so this is a per channel
                                        // switch rather than a choice of one.
                                        let text = if ch.on { "ON" } else { "OFF" };
                                        if ui.selectable_label(ch.on, text).clicked() {
                                            ch.on = !ch.on;
                                            tune = Some(i);
                                        }
                                    },
                                );
                            });
                            if ch.on {
                                // Its own level, which runs into the master,
                                // read against what it is contributing. The
                                // level is the fader stage's, set by the
                                // same route the chain view uses; what is
                                // held here is a mirror of it.
                                let st = states.iter().find(|s| s.id == ch.id).copied();
                                ui.add_space(4.0);
                                ui.horizontal(|ui| {
                                    legend_col(ui, "vol");
                                    let level = st.map(|s| s.level).unwrap_or(0.0);
                                    let fader = crate::chain::fader_id(ch.id);
                                    if ui.add(Fader::new(&mut ch.volume, level).width(VU_W)).changed() {
                                        self.cmds.push(Cmd::StageParam(
                                            fader,
                                            "vol".into(),
                                            ParamValue::Float(ch.volume as f64),
                                        ));
                                    }
                                    if Self::mute_button(ui, ch.muted, "Mute this channel").clicked() {
                                        ch.muted = !ch.muted;
                                        self.cmds.push(Cmd::StageParam(
                                            fader,
                                            "mute".into(),
                                            ParamValue::Bool(ch.muted),
                                        ));
                                    }
                                });
                                if let Some(st) = st
                                    && Self::channel_squelch(ui, ch, st)
                                {
                                    tune = Some(i);
                                }
                                if let Some(offer) = strips
                                    .inputs
                                    .iter()
                                    .find(|s| s.channel == Some(ch.id))
                                    .and_then(|s| s.offers.as_ref())
                                {
                                    Self::station_pick(ui, ch.id, offer, self.cmds);
                                }
                                if ch.mode == ChanMode::Audio(Demod::Wfm) {
                                    // Each channel's own RDS, not the first
                                    // channel's: two WFM channels are usually
                                    // two different stations.
                                    let station =
                                        self.radio.and_then(|r| r.status.station_for(ch.id));
                                    if let Some(station) = station {
                                        let blend = st.map(|s| s.stereo_blend).unwrap_or(0.0);
                                        Self::channel_rds(ui, &station, blend);
                                    }
                                }
                                if let Some(d) =
                                    self.radio.and_then(|r| r.status.decoding_for(ch.id))
                                {
                                    let last = heard_since(&mut self.st.heard_at, ch.id, d.heard);
                                    Self::channel_decoding(ui, &d, last);
                                }
                                if open
                                    && let Some(st) = st
                                    && Self::channel_receive(ui, ch, st)
                                {
                                    tune = Some(i);
                                }
                            }
                            let sub_file = self.st.sub_pick.file.clone();
                            let capture = self.st.capture_pick.file.clone();
                            if can_tx
                                && Self::channel_tx(
                                    ui,
                                    ch,
                                    ChannelTx {
                                        keyed,
                                        mic,
                                        mic_clipped,
                                        vox,
                                        keying: &mut self.st.keying,
                                        cmds: self.cmds,
                                        chain: self.chain,
                                        sub_file: sub_file.as_ref(),
                                        sub_pick: &mut self.st.sub_pick,
                                        capture: capture.as_ref(),
                                        capture_pick: &mut self.st.capture_pick,
                                        files: self.files,
                                        air: self.air,
                                        air_fault: self.air_fault,
                                        open,
                                    },
                                )
                            {
                                tune = Some(i);
                            }
                            });
                        });
                    ui.add_space(6.0);
                }

                // Faders the operator placed are strips too: nobody tuned
                // them, so there is no dial or mode to show, but each has a
                // level and a meter like everything else that reaches the
                // speaker. Set by the same route the chain view uses.
                {
                    for s in strips
                        .inputs
                        .iter()
                        .filter(|s| s.channel.is_none() && s.stage != derived::REPLAY_FADER)
                    {
                        egui::Frame::NONE
                            .fill(theme::PANEL)
                            .stroke(Stroke::new(1.0, theme::ETCH))
                            .corner_radius(2.0)
                            .inner_margin(egui::Margin::same(8))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    let (r, _) = ui
                                        .allocate_exact_size(Vec2::new(3.0, 16.0), Sense::hover());
                                    ui.painter().rect_filled(r, 1.0, theme::ETCH);
                                    Line::new().value(s.label.clone()).size(12.0).show(ui);
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            Line::new().legend("chain").show(ui);
                                        },
                                    );
                                });
                                ui.add_space(4.0);
                                ui.horizontal(|ui| {
                                    legend_col(ui, "vol");
                                    let mut v = s.volume;
                                    if ui.add(Fader::new(&mut v, s.level).width(VU_W)).changed() {
                                        self.cmds.push(Cmd::StageParam(
                                            s.stage,
                                            "vol".into(),
                                            ParamValue::Float(v as f64),
                                        ));
                                    }
                                    if Self::mute_button(ui, s.muted, "Mute this input").clicked() {
                                        self.cmds.push(Cmd::StageParam(
                                            s.stage,
                                            "mute".into(),
                                            ParamValue::Bool(!s.muted),
                                        ));
                                    }
                                });
                                if let Some(offer) = &s.offers {
                                    Self::station_pick(ui, s.stage, offer, self.cmds);
                                }
                            });
                        ui.add_space(6.0);
                    }
                }
                    });

                if let Some(i) = remove {
                    self.st.channels.remove(i);
                    match self.st.listening {
                        Some(l) if l == i => self.st.listening = None,
                        Some(l) if l > i => self.st.listening = Some(l - 1),
                        _ => {}
                    }
                    self.acts.push(Action::Channels);
                }
                if tune.is_some() {
                    if let Some(i) = tune {
                        self.st.listening = Some(i);
                    }
                    self.acts.push(Action::Channels);
                }

            });
        self.acts
    }
}

const LEGEND_W: f32 = 44.0;

fn legend_col(ui: &mut egui::Ui, text: &str) {
    let w = Line::new().legend(text).show(ui).rect.width();
    ui.add_space((LEGEND_W - w - ui.spacing().item_spacing.x).max(0.0));
}

fn section(ui: &mut egui::Ui, text: &str) {
    section_at(ui, text, None);
}

fn section_at(ui: &mut egui::Ui, text: &str, reading: Option<String>) {
    ui.add_space(8.0);
    ui.horizontal(|ui| {
        Line::new().legend(text).show(ui);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if let Some(reading) = reading {
                Line::new().value(reading).size(11.0).show(ui);
            }
            let (r, _) =
                ui.allocate_exact_size(Vec2::new(ui.available_width(), 12.0), Sense::hover());
            ui.painter().hline(r.x_range(), r.center().y, Stroke::new(1.0, theme::ETCH));
        });
    });
}

const ROGER_BEEP_MS: f64 = 150.0;

fn pick<T: PartialEq + Copy>(
    ui: &mut egui::Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    picked: &mut T,
    options: &[(T, &str, &str)],
) -> bool {
    let mut changed = false;
    let shown = options.iter().find(|(v, _, _)| v == picked).map_or("", |(_, l, _)| *l);
    egui::ComboBox::from_id_salt(id).selected_text(shown).width(120.0).show_ui(ui, |ui| {
        for (v, label, tip) in options {
            let on = picked == v;
            if ui.selectable_label(on, *label).on_hover_text(*tip).clicked() && !on {
                *picked = *v;
                changed = true;
            }
        }
    });
    changed
}

fn number(
    ui: &mut egui::Ui,
    legend: &str,
    value: &mut f64,
    speed: f64,
    range: std::ops::RangeInclusive<f64>,
    suffix: &str,
    tip: &str,
) -> bool {
    ui.horizontal(|ui| {
        legend_col(ui, legend);
        ui.add(egui::DragValue::new(value).speed(speed).range(range).suffix(suffix))
            .on_hover_text(tip)
            .changed()
    })
    .inner
}

/// One of a data mode's fields on the strip, sent to the stage when it is
/// entered. `None` until something is entered.
///
/// A text field is typed into and sent on Enter or on leaving it, because a
/// page half typed is not a page to transmit. A closed list and a number go
/// as soon as they are set: there is no half-chosen speed.
fn tx_field(
    ui: &mut egui::Ui,
    node: usize,
    prm: &pipeline::param::Param,
    keying: &mut crate::ui::state::Keying,
) -> Option<Cmd> {
    use pipeline::param::{ParamRange, ParamValue};
    let legend = match prm.label.is_empty() {
        true => prm.name.clone(),
        false => prm.label.to_lowercase(),
    };
    let mut out = None;
    ui.horizontal(|ui| {
        Line::new().legend(&legend).show(ui);
        match (&prm.value, &prm.range) {
            (ParamValue::Choice(i), ParamRange::Choices(choices)) => {
                let mut pick = *i;
                if form::choice(
                    ui,
                    (node, &prm.name),
                    &mut pick,
                    choices.iter().cloned().enumerate(),
                ) {
                    out = Some(Cmd::NodeParam(node, prm.name.clone(), ParamValue::Choice(pick)));
                }
            }
            (ParamValue::Int(v), ParamRange::Int { range }) => {
                let mut x = *v;
                if ui.add(egui::DragValue::new(&mut x).range(range.clone())).changed() {
                    out = Some(Cmd::NodeParam(node, prm.name.clone(), ParamValue::Int(x)));
                }
            }
            (ParamValue::Text(sent), _) => {
                let key = format!("{node}.{}", prm.name);
                let text = keying.fields.entry(key).or_insert_with(|| sent.clone());
                let r = form::field(ui, text, &legend);
                if r.lost_focus() && text.as_str() != sent.as_str() {
                    out = Some(Cmd::NodeParam(
                        node,
                        prm.name.clone(),
                        ParamValue::Text(text.clone()),
                    ));
                }
            }
            (v, _) => {
                Line::new().value(format!("{v:?}")).size(11.0).elided(ui);
            }
        }
    });
    out
}

fn decoding_row(ui: &mut egui::Ui, caption: &str, value: &str, tint: egui::Color32) {
    ui.horizontal(|ui| {
        Line::new().legend(caption).show(ui);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            Line::new().value(value).tint(tint).size(11.0).show(ui);
        });
    });
}

fn heard_since(
    seen: &mut std::collections::HashMap<u64, (u64, Option<common::time::Instant>)>,
    id: u64,
    heard: u64,
) -> Option<common::time::Duration> {
    let now = common::time::Instant::now();
    let entry = seen.entry(id).or_insert((heard, None));
    if heard > entry.0 {
        entry.1 = Some(now);
    }
    entry.0 = heard;
    entry.1.map(|t| now.duration_since(t))
}

fn ago(t: common::time::Duration) -> String {
    match t.as_secs() {
        0 => "under a second".to_string(),
        s @ 1..=59 => format!("{s} s"),
        s @ 60..=3599 => format!("{} min", s / 60),
        s => format!("{} h", s / 3600),
    }
}

/// What a transmit mode sends, as the protocol declares it.
pub(super) fn tx_sends(mode: crate::radio::TxMode) -> Option<nodes::protocol::Sends> {
    let crate::radio::TxMode::Digital(id) = mode else {
        return None;
    };
    nodes::protocol::all()
        .iter()
        .find(|p| p.id() == id)
        .and_then(|p| p.transmit())
        .map(|tx| tx.sends)
}

/// The controls a data mode's transmit side draws: the stage they are set
/// on, what the protocol said it sends, and the stage's own description of
/// its fields.
///
/// One value rather than three, and only made where all three were found,
/// because a control with no stage behind it is a control that does nothing:
/// a file picker that opens a dialog and drops what comes back, a field
/// typed into that goes nowhere. There is no drawing a half of this.
///
/// The stage is found by the tag the patch drew it under. What the interface
/// is handed is the two graphs merged, with the transmit side's node ids
/// moved up past the receiver's, so a position in that list is not a stage's
/// identity: looking for one there found nothing at all, and every data mode
/// lost its fields and its picker.
///
/// What each mode holds differs, so the stage's parameters are what is
/// drawn: a television multiplex is a file, a page is an address and a
/// message, a beacon is a callsign and a report.
pub(super) struct TxControls {
    pub node: usize,
    pub sends: nodes::protocol::Sends,
    pub params: Vec<pipeline::param::Param>,
}

impl TxControls {
    pub fn of(
        mode: crate::radio::TxMode,
        topo: Option<&pipeline::graph::Topology>,
    ) -> Option<Self> {
        let sends = tx_sends(mode)?;
        let node = topo?.stage(derived::TX_SOURCE)?;
        Some(Self { node: node.id.0, sends, params: node.params.clone() })
    }

    /// The parameter holding the file it sends, for a mode that sends one.
    pub fn file(&self) -> Option<&'static str> {
        match self.sends {
            nodes::protocol::Sends::File(name) => Some(name),
            _ => None,
        }
    }

    pub fn param(&self, name: &str) -> Option<&pipeline::param::Param> {
        self.params.iter().find(|p| p.name == name)
    }

    /// What to say in place of the key where nothing has been entered.
    pub fn missing(&self) -> Option<&'static str> {
        self.sends.missing_in(&self.params)
    }
}

pub(super) const WIDEST_KHZ: f64 = 100_000.0;

fn settled(r: &egui::Response) -> bool {
    r.drag_stopped() || r.lost_focus() || (r.changed() && !r.dragged() && !r.has_focus())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_wheel_over_a_fader_in_the_scrolling_strip_moves_the_fader_and_not_the_list() {
        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(400.0, 200.0));
        let mut volume = 0.5f32;
        let mut scrolled = 0.0f32;
        for frame in 0..60 {
            let mut events = vec![egui::Event::PointerMoved(egui::pos2(100.0, 12.0))];
            if frame == 1 {
                events.push(egui::Event::MouseWheel {
                    unit: egui::MouseWheelUnit::Line,
                    delta: egui::vec2(0.0, 1.0),
                    phase: egui::TouchPhase::Move,
                    modifiers: egui::Modifiers::NONE,
                    source: egui::MouseWheelSource::Wheel,
                });
            }
            let input = egui::RawInput { screen_rect: Some(screen), events, ..Default::default() };
            ctx.run_ui(input, |ui| {
                let out = egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.add(Fader::new(&mut volume, 0.0).width(200.0));
                    ui.add_space(2000.0);
                });
                scrolled = out.state.clamped_offset().y;
            })
            .textures_delta
            .clear();
        }
        assert!(volume > 0.5 && volume < 0.6, "one notch up moved the fader to {volume}");
        assert_eq!(scrolled, 0.0, "the list scrolled under the fader");
    }

    #[test]
    fn a_channel_can_be_as_wide_as_the_widest_span_a_radio_delivers() {
        const { assert!(WIDEST_KHZ * 1e3 >= 61_440_000.0) };
        const { assert!(WIDEST_KHZ * 1e3 >= 30_000_000.0) };
    }
    use crate::chain::{Receiver, Sinks, TxPlan, derived, tests as chain_tests};
    use crate::radio::{ChanMode, ChannelSpec, TxSource, TxSpec};
    use common::Hz;

    /// The strip draws an input for everything this build can key up.
    ///
    /// Every protocol that transmits declares what it sends, and the strip
    /// draws that stage's parameters without knowing one protocol from
    /// another. The two halves have to meet: a lookup that finds no stage is
    /// a channel with no fields, a file picker with no stage to send a file
    /// to, and a key that puts a carrier on the air carrying nothing, and
    /// none of it fails anywhere a test was looking.
    #[test]
    fn every_keyable_protocol_has_its_input_on_the_strip() {
        let _installing = decode::script::test_lock();
        let mut drawn = Vec::new();
        for proto in nodes::protocol::all() {
            let Some(tx) = proto.transmit() else { continue };
            let hz = proto.default_hz();
            let rate = proto.shape().min_rate_hz.max(proto.shape().widths[0] * 4.0).max(2.4e6);
            let mut plan = chain_tests::plan(rate, Hz(hz as u64));
            plan.channels = vec![ChannelSpec {
                id: 1,
                label: "CH1".into(),
                offset_hz: 0.0,
                mode: ChanMode::Decode(proto.id().into()),
                bandwidth_hz: None,
                audio_low_hz: None,
                squelch_db: None,
                agc: true,
                blanker: None,
                denoise: false,
                denoise_db: dsp::denoise::DEFAULT_DEPTH_DB,
                agc_tune: nodes::AgcTune::default(),
                notch: false,
                voice: false,
                reads: None,
                tx: Some(TxSpec::default()),
                tone: None,
            }];
            let mode = crate::radio::tx_mode_for(&plan.channels[0].mode, TxSource::Tone)
                .unwrap_or_else(|| panic!("{}: it transmits but has no mode", proto.id()));
            plan.tx = Some(TxPlan { spec: TxSpec::default(), mode, on_air: Hz(hz as u64) });

            let rx = Receiver::build(&plan, Sinks::default())
                .unwrap_or_else(|e| panic!("{}: {e}", proto.id()));
            let merged = crate::transmit::merged(&rx.topology(), rx.tx_topology().as_ref());
            let controls = TxControls::of(mode, Some(&merged))
                .unwrap_or_else(|| panic!("{}: the strip finds no stage to draw", proto.id()));
            let (node, params) = (controls.node, &controls.params);
            assert!(
                node >= crate::transmit::TX_ID_BASE,
                "{}: {node} is not on the transmit side, so a field set here goes nowhere",
                proto.id()
            );
            assert_eq!(
                merged.nodes.iter().find(|n| n.id.0 == node).and_then(|n| n.tag),
                Some(derived::TX_SOURCE),
                "{}",
                proto.id()
            );
            assert!(!params.is_empty(), "{}: nothing for the operator to fill in", proto.id());
            if let Some(name) = tx.sends.param() {
                assert!(
                    params.iter().any(|p| p.name == name),
                    "{}: {name:?} is what it sends and the strip cannot draw it: {:?}",
                    proto.id(),
                    params.iter().map(|p| p.name.clone()).collect::<Vec<_>>()
                );
            }
            assert_eq!(controls.sends, tx.sends, "{}", proto.id());
            drawn.push(proto.id());
        }
        for id in ["ble", "sstv", "dvbt", "aprs", "pocsag", "rtty"] {
            assert!(drawn.contains(&id), "{id} keys up and has no input on the strip: {drawn:?}");
        }
    }
}
