//! F8 vehicle list and watch camera selector.

use std::sync::atomic::Ordering;

use hudhook::imgui::{self, Condition, TableColumnFlags, TableColumnSetup, TableFlags, Ui};

use super::Overlay;
use crate::gui::widgets::*;

impl Overlay {
    /// F8: every vehicle the plugin models, nearest the camera's orbit point first, each with Watch.
    pub(super) fn draw_vehicle_list(&mut self, ui: &Ui) {
        let focus = crate::game::flight::debug_focus();
        let mut rows: Vec<(f64, crate::game::watch::Row)> = crate::game::watch::rows().into_iter().map(|r| (focus.map_or(0.0, |e| (r.com - e).len()), r)).collect();
        rows.sort_by(|a, b| a.0.total_cmp(&b.0));
        let watched = crate::game::watch::watched();
        let fixed = rows.iter().filter(|r| r.1.fixed).count();
        if self.hide_fixed {
            rows.retain(|r| !r.1.fixed || watched == Some(r.1.id));
        }
        let mut hide_fixed = self.hide_fixed;
        let can_watch = crate::game::watch::AVAILABLE.load(Ordering::Relaxed);
        let mut open = self.vehicles;
        ui.window("Vehicles##vehicles")
            .position([12.0, 120.0], Condition::FirstUseEver)
            .flags(imgui::WindowFlags::ALWAYS_AUTO_RESIZE | imgui::WindowFlags::NO_COLLAPSE)
            .opened(&mut open)
            .build(|| {
                match watched {
                    Some(id) => {
                        ui.text_colored(WARN, format!("Watching vehicle {id}"));
                        ui.same_line_with_spacing(0.0, 12.0);
                        if ui.small_button("Return to player") {
                            crate::game::watch::set(None);
                        }
                        ui.text_colored(DIM, "Close this list (F8) to orbit with the mouse.");
                    }
                    None if can_watch => ui.text_colored(DIM, "Select Watch to move the camera to a vehicle. Unloaded vehicles take a moment to appear."),
                    None => ui.text_colored(WARN, "Watch camera unavailable (see aero.log)"),
                }
                if fixed > 0 {
                    ui.checkbox(format!("Hide map assets ({fixed})"), &mut hide_fixed);
                }
                ui.dummy([0.0, 4.0]);
                if rows.is_empty() {
                    ui.text_colored(DIM, if crate::game::flight::setting(crate::game::flight::S_FLY).load(Ordering::Relaxed) { "No vehicles spawned" } else { "Plugin flight model is off (F7, Settings)" });
                    return;
                }
                let cols = [("Vehicle", 1.5), ("Distance", 1.0), ("Speed", 1.0), ("Altitude", 1.0), ("Mass", 0.9), ("Parts", 0.7), ("", 0.9)];
                // Scrolls only past 16 rows; shorter lists size to their rows.
                let scroll = rows.len() > 16;
                let flags = TableFlags::ROW_BG | TableFlags::BORDERS_INNER_H | TableFlags::PAD_OUTER_X | TableFlags::SIZING_STRETCH_PROP | if scroll { TableFlags::SCROLL_Y } else { TableFlags::empty() };
                let h = if scroll { 17.0 * (ui.frame_height() + 4.0) } else { 0.0 };
                let Some(_t) = ui.begin_table_with_sizing("##vehicle_list", cols.len(), flags, [620.0, h], 0.0) else { return };
                ui.table_setup_scroll_freeze(0, 1);
                for &(name, w) in &cols {
                    ui.table_setup_column_with(TableColumnSetup { flags: TableColumnFlags::WIDTH_STRETCH, init_width_or_weight: w, ..TableColumnSetup::new(name) });
                }
                headers(ui, &cols, 1);
                let dist = |d: f64| if d < 1000.0 { format!("{d:.0} m") } else { format!("{:.1} km", d / 1000.0) };
                for (d, r) in &rows {
                    ui.table_next_row();
                    let this = watched == Some(r.id);
                    let col = this.then_some(WARN);
                    ui.table_set_column_index(0);
                    match col {
                        Some(c) => ui.text_colored(c, r.id.to_string()),
                        None => ui.text(r.id.to_string()),
                    }
                    if !r.loaded {
                        ui.same_line();
                        ui.text_colored(DIM, "not loaded");
                    }
                    let known = |s: String| if r.modelled { s } else { "-".into() };
                    let cells = [
                        if focus.is_some() { dist(*d) } else { "-".into() },
                        known(format!("{:.0} km/h", r.vel.len() * 3.6)),
                        format!("{:.0} m", r.com.y),
                        known(if r.mass < 1000.0 { format!("{:.0} kg", r.mass) } else { format!("{:.1} t", r.mass / 1000.0) }),
                        known(r.parts.to_string()),
                    ];
                    for (k, s) in cells.iter().enumerate() {
                        ui.table_set_column_index(k + 1);
                        right(ui, s, col.or((k == 4).then_some(DIM)));
                    }
                    ui.table_set_column_index(6);
                    if this {
                        right(ui, "Watching", Some(WARN));
                    } else if can_watch && right_button(ui, &format!("Watch##w{}", r.id)) {
                        crate::game::watch::set(Some(r.id));
                    }
                }
            });
        self.vehicles = open;
        self.hide_fixed = hide_fixed;
    }
}
