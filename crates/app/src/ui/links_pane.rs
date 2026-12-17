//! The data links view: who is talking to whom, and what passed between them.
//!
//! Two panes in one, the way a conversation list and a follow window are two
//! panes in Wireshark. The directory is a table of links, most recently heard
//! first; picking one opens its packets underneath, in the order they
//! arrived, with what each carried in the clear.
//!
//! Those packets are the packet log filtered by the pair, not a second copy
//! kept beside it. One list of what arrived, read two ways: a row here and a
//! row in the packet list cannot disagree about the same packet, and
//! following a link reaches as far back as the log does.
//!
//! Nothing here knows a protocol. A row exists because a decode named an end,
//! so a decoder added later appears in this view the day it names its fields
//! the way the rest do. See `crate::links`.

use super::state::LinksState;
use super::*;
use crate::links::Link;
use crate::row::Reception;

pub(super) struct LinksView<'a> {
    pub st: &'a mut LinksState,
    /// The packet log, oldest first, which is where a followed link's
    /// packets come from.
    pub packets: &'a [Reception],
}

pub(super) enum Action {
    /// Throw the directory away.
    Clear,
    /// Read the packet log back into the directory, so it holds what was
    /// heard before the receiver was started as well as since.
    LoadLog,
}

impl LinksView<'_> {
    pub(super) fn show(self, ui: &mut egui::Ui) -> Option<Action> {
        let now = common::time::Instant::now();
        let links: Vec<Link> = self.st.list.active(now).into_iter().cloned().collect();
        let mut act = None;

        ui.add_space(8.0);
        ui.horizontal(|ui| {
            ui.add_space(12.0);
            let live = links.iter().filter(|l| l.live(now)).count();
            Line::new().legend("links").value(format!("{} seen", links.len())).size(11.0).show(ui);
            if live > 0 {
                Line::new()
                    .legend("live")
                    .value(live.to_string())
                    .tint(theme::OK)
                    .size(11.0)
                    .show(ui);
            }
            if !links.is_empty() {
                let filter = &mut self.st.filter;
                ui.add_space(12.0);
                ui.allocate_ui(egui::vec2(200.0, 24.0), |ui| {
                    egui_bench::form::field(ui, filter, "filter");
                });
                if !filter.is_empty()
                    && ui
                        .add(
                            egui_bench::key::Key::new("Clear filter")
                                .outline(egui_bench::theme::VALUE),
                        )
                        .clicked()
                {
                    filter.clear();
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.add_space(12.0);
                    if ui
                        .add(
                            egui_bench::key::Key::new("Clear links")
                                .outline(egui_bench::theme::FAULT),
                        )
                        .clicked()
                    {
                        act = Some(Action::Clear);
                    }
                    if ui
                        .add(
                            egui_bench::key::Key::new("Load from log")
                                .outline(egui_bench::theme::VALUE),
                        )
                        .clicked()
                    {
                        act = Some(Action::LoadLog);
                    }
                });
            }
        });
        if let Some(e) = &self.st.error {
            ui.horizontal(|ui| {
                ui.add_space(12.0);
                Line::new().legend(e).tint(theme::FAULT).size(11.0).show(ui);
            });
        }
        ui.add_space(6.0);

        if links.is_empty() {
            ui.add_space(24.0);
            ui.vertical_centered(|ui| {
                hint(
                    ui,
                    "Nothing has named itself yet. Any decode carrying a from or to field \
                     lands here: an advertiser, a meter, a pager capcode, a radio calling \
                     a talkgroup. Pick a link to follow what passed between its ends.",
                );
                ui.add_space(8.0);
                if ui
                    .add(
                        egui_bench::key::Key::new("Load from log")
                            .outline(egui_bench::theme::VALUE),
                    )
                    .clicked()
                {
                    act = Some(Action::LoadLog);
                }
            });
            return act;
        }

        let needle = self.st.filter.to_lowercase();
        let shown: Vec<&Link> = links
            .iter()
            .filter(|l| needle.is_empty() || l.title().to_lowercase().contains(&needle))
            .collect();

        // The chosen link, if it is still in the directory: a link that aged
        // out while its packets were on screen closes the follow view rather
        // than showing a list that can no longer grow.
        let chosen: Option<&Link> =
            self.st.chosen.as_ref().and_then(|t| links.iter().find(|l| &l.title() == t));

        let height = ui.available_height();
        let table = if chosen.is_some() { height * 0.45 } else { height };
        egui::ScrollArea::vertical()
            .id_salt("links-directory")
            .max_height(table)
            .auto_shrink([false, false])
            .show(ui, |ui| {
                egui::Frame::NONE.inner_margin(egui::Margin::symmetric(12, 0)).show(ui, |ui| {
                    for l in &shown {
                        let picked = self.st.chosen.as_deref() == Some(l.title().as_str());
                        let r = link_row(ui, l, now, picked);
                        if r.clicked() {
                            self.st.chosen = if picked { None } else { Some(l.title()) };
                        }
                    }
                });
                ui.add_space(8.0);
            });

        if let Some(l) = chosen {
            ui.separator();
            ui.horizontal(|ui| {
                ui.add_space(12.0);
                Line::new()
                    .legend("following")
                    .value(l.title())
                    .tint(theme::READOUT)
                    .size(11.0)
                    .value(format!("{} packets", l.packets))
                    .value(format!("{} B", l.bytes))
                    .show(ui);
            });
            ui.add_space(4.0);
            egui::ScrollArea::vertical()
                .id_salt("links-follow")
                .stick_to_bottom(true)
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    egui::Frame::NONE.inner_margin(egui::Margin::symmetric(12, 0)).show(ui, |ui| {
                        let held: Vec<&Reception> =
                            self.packets.iter().filter(|r| l.holds(r)).collect();
                        let first = held.first().map(|r| r.at);
                        if held.is_empty() {
                            Line::new()
                                .legend("no packets in the log for this link")
                                .size(11.0)
                                .show(ui);
                        }
                        for r in held {
                            packet_row(ui, r, first);
                        }
                    });
                    ui.add_space(8.0);
                });
        }
        act
    }
}

/// One link in the directory.
fn link_row(
    ui: &mut egui::Ui,
    l: &Link,
    now: common::time::Instant,
    picked: bool,
) -> egui::Response {
    let tint = if l.live(now) { theme::OK } else { theme::TRACE };
    let inner = panel::card(
        ui,
        Some(if picked { theme::READOUT } else { tint }),
        |ui| {
            Line::new()
                .legend(&l.system)
                .value(crate::links::end_label(&l.from).to_string())
                .tint(theme::READOUT)
                .size(11.0)
                .legend("->")
                .value(crate::links::end_label(&l.to).to_string())
                .size(11.0)
                .show(ui);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                Line::new().legend(&age(l.age(now))).show(ui);
            });
        },
        |ui| {
            let mut line = Line::new()
                .legend("packets")
                .value(l.packets.to_string())
                .size(11.0)
                .legend("bytes")
                .value(l.bytes.to_string())
                .size(11.0)
                .legend("on")
                .value(format!("{:.4} MHz", l.channel_hz / 1e6))
                .size(11.0);
            if l.last_rssi_dbfs.is_finite() {
                line =
                    line.legend("rssi").value(format!("{:.0} dBFS", l.last_rssi_dbfs)).size(11.0);
            }
            // A link whose frames fail their checks is not a link, and the
            // row says so rather than letting the count speak for it.
            if l.crc_failures > 0 {
                line = line
                    .legend("bad crc")
                    .value(l.crc_failures.to_string())
                    .tint(theme::FAULT)
                    .size(11.0);
            }
            line.show(ui);
        },
    );
    ui.interact(inner.response.rect, ui.scope_id().with(l.title()), Sense::click())
}

/// One packet inside a followed link.
/// One packet of a followed link, timed from the first one shown.
fn packet_row(ui: &mut egui::Ui, r: &Reception, first: Option<common::time::Instant>) {
    let t = first.map(|f| r.at.saturating_duration_since(f).as_secs_f64()).unwrap_or(0.0);
    ui.horizontal_wrapped(|ui| {
        Line::new().legend(&format!("{t:>8.3}")).value(r.protocol()).size(11.0).show(ui);
        if r.rssi_dbfs().is_finite() {
            Line::new().legend(&format!("{:.0} dBFS", r.rssi_dbfs())).size(11.0).show(ui);
        }
        if r.integrity() == common::packet::Integrity::Failed {
            Line::new().legend("crc failed").tint(theme::FAULT).size(11.0).show(ui);
        }
        Line::new().legend(&format!("{} B", r.bytes().len())).size(11.0).show(ui);
    });
    // What it said, where it said anything: this is the point of following a
    // link, so it gets a line of its own at full width rather than a column.
    let said = r.to_message(r.at).map(|m| m.text).filter(|t| !t.trim().is_empty());
    if let Some(t) = said {
        ui.horizontal(|ui| {
            ui.add_space(16.0);
            Line::new().value(&t).wrapped(ui);
        });
    } else if !r.detail().is_empty() {
        ui.horizontal(|ui| {
            ui.add_space(16.0);
            Line::new().legend(&r.detail()).size(10.0).show(ui);
        });
    }
}

fn age(d: common::time::Duration) -> String {
    let s = d.as_secs();
    match s {
        0..=59 => format!("{s}s"),
        60..=3599 => format!("{}m", s / 60),
        _ => format!("{}h", s / 3600),
    }
}
