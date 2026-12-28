//! 靜力分析的塑性與大變形：設定、進度、結果說明、載重–位移曲線。

use eframe::egui::{self, Align2, Button, Color32, DragValue, FontId, Grid, Sense, Stroke, Ui, pos2, vec2};
use fem_core::{End, Hardening, Path, Result, Trial};
use serde::{Deserialize, Serialize};

/// 兩個開關都沒開時就是線性分析。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Nonlinear {
    pub plastic: bool,
    /// 每列是 [降伏應力 MPa, 等效塑性應變]，第一列的塑性應變固定是 0。
    pub table: Vec<[f64; 2]>,
    pub large: bool,
    pub increments: usize,
}

impl Default for Nonlinear {
    fn default() -> Self {
        // 一般結構鋼的大概數字。
        Self { plastic: false, table: vec![[250.0, 0.0], [400.0, 0.2]], large: false, increments: 10 }
    }
}

impl Nonlinear {
    pub fn active(&self) -> bool {
        self.plastic || self.large
    }

    pub fn settings(&self) -> Result<fem_core::Nonlinear> {
        let hardening = if self.plastic { Some(Hardening::new(self.table.clone())?) } else { None };
        Ok(fem_core::Nonlinear { hardening, large: self.large, increments: self.increments })
    }

    /// 先顯示哪一段載重的結果：通常是最後一段，但撐不住之後的位移沒有意義，要顯示之前的那一段。
    pub fn first_shown(&self, path: &Path, curve: &[[f64; 2]]) -> usize {
        runaway(curve).filter(|_| self.plastic && path.end == End::Complete).unwrap_or(curve.len() - 1)
    }

    /// 說明結果。`curve` 是載重–位移曲線，`diagonal` 是模型的大小。
    pub fn describe(&self, path: &Path, curve: &[[f64; 2]], diagonal: f64) -> String {
        let (Some(last), Some(&[largest, _])) = (path.increments.last(), curve.last()) else { return String::new() };
        let shown = self.first_shown(path, curve);
        if shown + 1 < curve.len() {
            let [largest, load] = curve[shown];
            return format!("載重超過 {0:.0}% 後位移暴增，零件在這附近就撐不住了。現在顯示的是 {0:.0}% 時，最大位移 {largest:.4} mm", 100.0 * load);
        }
        let percent = 100.0 * last.load;
        let mut out = match path.end {
            End::Complete => format!("計算完成，最大位移 {largest:.4} mm"),
            End::Stuck if self.plastic => format!("只加到載重的 {percent:.1}%：再加就撐不住了，可能整個截面都已降伏。此時最大位移 {largest:.4} mm"),
            End::Stuck => format!("只加到載重的 {percent:.1}%：再加就找不到平衡，請增加段數或縮小元素。此時最大位移 {largest:.4} mm"),
            End::Unstable => format!("只加到載重的 {percent:.1}%：再加就會失去穩定，突然彎折（挫曲）。此時最大位移 {largest:.4} mm"),
        };
        if self.plastic {
            let most = last.nodal_plastic.iter().copied().fold(0.0, f64::max);
            out += &if most > 0.0 { format!("，最大塑性應變 {:.3}%", 100.0 * most) } else { "，沒有降伏".into() };
            if self.table.len() > 1 && self.table.last().is_some_and(|row| most > row[1]) {
                out += "。注意：塑性應變超出表的最後一列，之後當作不再硬化";
            }
        }
        let e = last.energy;
        let hourglass = e.hourglass / (e.elastic + e.plastic + e.hourglass);
        if hourglass > 0.05 {
            out += &format!("。注意：沙漏能量佔 {:.0}%，網格太粗，請縮小元素", 100.0 * hourglass);
        }
        if !self.large {
            out += too_large(largest, diagonal);
        }
        out
    }
}

/// 曲線上從第幾點開始，再加一點力就會變形很多。
///
/// 整個截面都降伏後，元素殘留的一點剛度仍可能讓計算繼續，但那時的位移已經沒有意義。
/// 判斷方式是曲線的斜率剩下不到一開始的 2%。
fn runaway(curve: &[[f64; 2]]) -> Option<usize> {
    let slope = |w: &[[f64; 2]]| (w[1][1] - w[0][1]) / (w[1][0] - w[0][0]);
    let first = curve.windows(2).next().map(slope)?;
    curve.windows(2).position(|w| w[1][0] > w[0][0] && slope(w) < 0.02 * first)
}

/// 沒開大變形，位移卻很大時的提醒。
pub fn too_large(largest: f64, diagonal: f64) -> &'static str {
    if largest > 0.1 * diagonal { "。注意：位移很大，請打開「大變形」再算，並檢查載重與單位" } else { "" }
}

/// 塑性的開關與降伏應力表。有改動時回傳 `true`。
pub fn plasticity(ui: &mut Ui, n: &mut Nonlinear) -> bool {
    let before = n.clone();
    ui.checkbox(&mut n.plastic, "會降伏（塑性）").on_hover_text(
        "沒勾時，材料受再大的力都會彈回原狀。\n勾選後，應力超過降伏應力的地方會留下永久變形，並把力分給旁邊還沒降伏的部分。\n適合：看零件會不會壓壞、還能撐多少。");
    if n.plastic {
        table(ui, &mut n.table);
    }
    before != *n
}

/// 靜力分析的設定：大變形與載重分段。`contact` 是有沒有設定接觸。有改動時回傳 `true`。
pub fn settings(ui: &mut Ui, n: &mut Nonlinear, contact: bool) -> bool {
    let before = n.clone();
    ui.checkbox(&mut n.large, "大變形（NLGEOM）").on_hover_text(
        "沒勾時，用原本的形狀算平衡，只適合變形看不太出來的情況。\n勾選後，用變形後的形狀算，壓力會跟著表面轉向，也能發現細長零件突然彎折（挫曲）。\n適合：薄而長、彎很多、受壓的零件。");
    if n.active() || contact {
        ui.horizontal(|ui| {
            let label = ui.label("載重分成").id;
            ui.add(DragValue::new(&mut n.increments).range(1..=200)).labelled_by(label).on_hover_text(
                "變形和載重不成正比，所以要一段一段加，每段反覆修正到平衡。\n每一段都會存下結果，可以播放。算不出來時程式會自己再細分。");
            ui.label("段慢慢加上");
        });
    }
    before != *n
}

fn table(ui: &mut Ui, rows: &mut Vec<[f64; 2]>) {
    let hint = "由拉伸試驗得到的真實應力，以及扣掉彈性部分後的塑性應變（0.02 就是 2%）。\n第一列是剛開始降伏的應力；只留一列表示降伏後應力不再上升。";
    let mut remove = None;
    Grid::new("hardening").num_columns(3).show(ui, |ui| {
        ui.label("降伏應力").on_hover_text(hint);
        ui.label("塑性應變").on_hover_text(hint);
        ui.end_row();
        for (i, [stress, strain]) in rows.iter_mut().enumerate() {
            let named = |r: egui::Response, name: &str| r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::SpinButton, true, format!("{name} {}", i + 1)));
            named(ui.add(DragValue::new(stress).speed(1.0).range(1e-3..=1e6).suffix(" MPa")), "降伏應力");
            if i == 0 {
                ui.label("0");
            } else {
                named(ui.add(DragValue::new(strain).speed(0.001).range(0.0..=100.0).max_decimals(5)), "塑性應變");
                if ui.small_button("刪除").clicked() {
                    remove = Some(i);
                }
            }
            ui.end_row();
        }
    });
    if let Some(i) = remove {
        rows.remove(i);
    }
    if ui.add(Button::new("加一列").small()).clicked()
        && let Some(&[stress, strain]) = rows.last()
    {
        rows.push([stress, strain + 0.1]);
    }
}

/// 計算中顯示的文字。
pub fn progress(t: &Trial) -> String {
    format!("計算中… 已加到載重的 {:.0}%，正在算 {:.0}%（第 {} 次修正）", 100.0 * t.done, 100.0 * t.target, t.iteration)
}

/// 載重–位移曲線，`points` 是 [最大位移 mm, 載重比例]，`shown` 是目前顯示的一點。
pub fn curve(ui: &mut Ui, points: &[[f64; 2]], shown: usize) {
    let widest = points.iter().map(|p| p[0]).fold(0.0, f64::max);
    let highest = points.iter().map(|p| p[1]).fold(0.0, f64::max);
    if widest <= 0.0 || highest <= 0.0 {
        return;
    }
    ui.label("載重–位移曲線").on_hover_text("直線表示還是彈性；線變平，表示加一點點力就會變形很多，快撐不住了。");
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width().min(260.0), 130.0), Sense::hover());
    let plot = egui::Rect::from_min_max(rect.min + vec2(38.0, 8.0), rect.max - vec2(10.0, 32.0));
    let (painter, font, ink) = (ui.painter(), FontId::proportional(11.0), ui.visuals().text_color());
    painter.rect_filled(plot, 0.0, Color32::WHITE);
    let axis = Stroke::new(1.0, Color32::from_gray(150));
    painter.line_segment([plot.left_top(), plot.left_bottom()], axis);
    painter.line_segment([plot.left_bottom(), plot.right_bottom()], axis);
    painter.text(plot.left_top() - vec2(4.0, 0.0), Align2::RIGHT_CENTER, format!("{:.0}%", 100.0 * highest), font.clone(), ink);
    painter.text(plot.left_bottom() - vec2(4.0, 0.0), Align2::RIGHT_CENTER, "0", font.clone(), ink);
    painter.text(plot.right_bottom() + vec2(0.0, 3.0), Align2::RIGHT_TOP, format!("{widest:.3}"), font.clone(), ink);
    painter.text(plot.center_bottom() + vec2(0.0, 16.0), Align2::CENTER_TOP, "最大位移 (mm)", font, ink);
    let at = |p: &[f64; 2]| pos2(
        plot.left() + (p[0] / widest) as f32 * plot.width(),
        plot.bottom() - (p[1] / highest) as f32 * plot.height(),
    );
    let blue = Color32::from_rgb(30, 100, 180);
    painter.line(points.iter().map(at).collect(), Stroke::new(2.0, blue));
    if let Some(p) = points.get(shown) {
        painter.circle(at(p), 4.0, Color32::from_rgb(230, 80, 20), Stroke::new(1.5, Color32::WHITE));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{click, painted, panel};
    use egui_kittest::kittest::Queryable;

    #[test]
    fn a_flat_curve_means_the_part_gives_way() {
        let bending = [[0.0, 0.0], [1.0, 0.5], [1.4, 0.7], [3.0, 0.9]];
        assert_eq!(runaway(&bending), None);
        assert_eq!(runaway(&[bending.as_slice(), &[[40.0, 1.0]]].concat()), Some(3));
    }

    #[test]
    fn switches_decide_what_the_solver_gets() {
        let mut n = Nonlinear::default();
        assert!(!n.active());
        n.large = true;
        assert_eq!(n.settings().unwrap().hardening, None);
        n.plastic = true;
        assert_eq!(n.settings().unwrap().hardening.unwrap().at(0.1), (325.0, 750.0));
        n.table.push([300.0, 0.3]);
        assert!(n.settings().is_err(), "應力不能往下掉");
    }

    fn path(end: End, load: f64, plastic: f64, hourglass: f64) -> Path {
        let increment = fem_core::Increment {
            load,
            displacement: Vec::new(),
            reaction: Vec::new(),
            nodal_stress: Vec::new(),
            nodal_plastic: vec![0.0, plastic],
            stress: Vec::new(),
            plastic: Vec::new(),
            energy: fem_core::Balance { work: 1.0, elastic: 1.0 - hourglass, plastic: 0.0, hourglass, contact: 0.0 },
            contact_force: Vec::new(),
            contact_pressure: Vec::new(),
        };
        Path { increments: vec![increment], end, iterations: 1 }
    }

    const STRAIGHT: [[f64; 2]; 3] = [[0.0, 0.0], [1.0, 0.5], [2.0, 1.0]];
    /// 最後一段位移暴增。
    const FLAT: [[f64; 2]; 3] = [[0.0, 0.0], [1.0, 0.5], [90.0, 1.0]];

    fn plastic() -> Nonlinear {
        Nonlinear { plastic: true, ..Nonlinear::default() }
    }

    #[test]
    fn default_table_is_valid_but_off() {
        let n = Nonlinear::default();
        assert!(!n.plastic && !n.large && n.increments == 10);
        assert!(plastic().settings().is_ok());
    }

    #[test]
    fn active_when_either_switch_is_on() {
        assert!(!Nonlinear::default().active());
        assert!(plastic().active());
        assert!(Nonlinear { large: true, ..Nonlinear::default() }.active());
    }

    #[test]
    fn first_shown_stops_before_the_collapse() {
        let done = path(End::Complete, 1.0, 0.1, 0.0);
        assert_eq!(plastic().first_shown(&done, &STRAIGHT), 2);
        assert_eq!(plastic().first_shown(&done, &FLAT), 1);
        assert_eq!(Nonlinear::default().first_shown(&done, &FLAT), 2, "沒有塑性時不判斷");
        assert_eq!(plastic().first_shown(&path(End::Stuck, 1.0, 0.1, 0.0), &FLAT), 2, "沒算完時看最後一段");
    }

    #[test]
    fn describe_says_why_it_ended() {
        let large = Nonlinear { large: true, ..Nonlinear::default() };
        let run = |n: &Nonlinear, p: Path| n.describe(&p, &STRAIGHT, 100.0);
        assert_eq!(run(&large, path(End::Complete, 1.0, 0.0, 0.0)), "計算完成，最大位移 2.0000 mm");
        assert!(run(&large, path(End::Stuck, 0.7, 0.0, 0.0)).contains("70.0%：再加就找不到平衡"));
        assert!(run(&plastic(), path(End::Stuck, 0.7, 0.0, 0.0)).contains("撐不住了"));
        assert!(run(&large, path(End::Unstable, 0.7, 0.0, 0.0)).contains("挫曲"));
        assert!(run(&plastic(), path(End::Complete, 1.0, 0.0, 0.0)).ends_with("，沒有降伏"));
        assert!(run(&plastic(), path(End::Complete, 1.0, 0.05, 0.0)).ends_with("，最大塑性應變 5.000%"));
        assert!(run(&plastic(), path(End::Complete, 1.0, 0.3, 0.0)).contains("超出表的最後一列"));
        assert!(run(&large, path(End::Complete, 1.0, 0.0, 0.1)).contains("沙漏能量佔 10%"));
        assert!(plastic().describe(&path(End::Complete, 1.0, 0.1, 0.0), &FLAT, 100.0).starts_with("載重超過 50% 後位移暴增"));
        assert!(plastic().describe(&path(End::Complete, 1.0, 0.1, 0.0), &STRAIGHT, 5.0).contains("請打開「大變形」"));
        assert_eq!(large.describe(&path(End::Complete, 1.0, 0.0, 0.0), &[], 1.0), "");
    }

    #[test]
    fn too_large_beyond_a_tenth_of_the_model() {
        assert_eq!(too_large(10.0, 100.0), "");
        assert!(too_large(10.1, 100.0).contains("大變形"));
    }

    #[test]
    fn plasticity_shows_the_table_when_switched_on() {
        let mut h = panel([800.0, 600.0], |ui, (n, changed): &mut (Nonlinear, bool)| *changed |= plasticity(ui, n), (Nonlinear::default(), false));
        h.run();
        assert!(h.query_by_label("塑性應變").is_none() && !h.state().1);
        click(&mut h, "會降伏（塑性）");
        assert!(h.state().0.plastic && h.state().1);
        h.get_by_label("塑性應變");
        click(&mut h, "會降伏（塑性）");
        assert!(!h.state().0.plastic && h.query_by_label("塑性應變").is_none());
    }

    #[test]
    fn settings_show_increments_when_needed() {
        let mut h = panel([800.0, 600.0], |ui, (n, contact, changed): &mut (Nonlinear, bool, bool)| *changed |= settings(ui, n, *contact), (Nonlinear::default(), false, false));
        h.run();
        assert!(h.query_by_label("段慢慢加上").is_none() && !h.state().2);
        click(&mut h, "大變形（NLGEOM）");
        assert!(h.state().0.large && !h.state().0.plastic && h.state().2);
        h.get_by_label("段慢慢加上");
        *h.state_mut() = (plastic(), false, false);
        h.run();
        h.get_by_label("段慢慢加上");
        *h.state_mut() = (Nonlinear::default(), true, false);
        h.run();
        h.get_by_label("段慢慢加上");
        assert!(!h.state().2, "沒有操作就沒有改動");
    }

    #[test]
    fn table_adds_and_removes_rows() {
        let mut h = panel([800.0, 600.0], table, vec![[250.0, 0.0], [400.0, 0.2]]);
        h.run();
        click(&mut h, "加一列");
        assert_eq!(h.state().len(), 3);
        let [stress, strain] = h.state()[2];
        assert!(stress == 400.0 && (strain - 0.3).abs() < 1e-12, "新的一列要維持遞增");
        h.get_all_by_label("刪除").next().unwrap().click();
        h.run();
        assert_eq!(h.state().iter().map(|r| r[0]).collect::<Vec<_>>(), [250.0, 400.0]);
        click(&mut h, "刪除");
        assert_eq!(*h.state(), [[250.0, 0.0]], "第一列不能刪");
        assert!(h.query_by_label("刪除").is_none());
    }

    #[test]
    fn progress_names_the_trial() {
        let t = Trial { done: 0.2, target: 0.3, iteration: 4 };
        assert_eq!(progress(&t), "計算中… 已加到載重的 20%，正在算 30%（第 4 次修正）");
    }

    #[test]
    fn curve_labels_its_ends() {
        let mut h = panel([800.0, 600.0], |ui, points: &mut Vec<[f64; 2]>| curve(ui, points, 1), STRAIGHT.to_vec());
        h.run();
        h.get_by_label("載重–位移曲線");
        let text = painted(&h);
        assert!(["100%", "2.000", "最大位移 (mm)"].iter().all(|t| text.iter().any(|p| p == t)), "{text:?}");
        *h.state_mut() = vec![[0.0, 0.0]];
        h.run();
        assert!(h.query_by_label("載重–位移曲線").is_none(), "還沒有位移就不畫");
    }
}
