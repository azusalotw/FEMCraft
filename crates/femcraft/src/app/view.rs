//! 3D 畫面上的東西：切換幾何／網格／結果、標準視角、座標軸、切割平面的預覽，以及還沒有模型時的開始畫面。

use super::{App, View, tool::Tool};
use crate::{camera::Standard, files::Purpose, theme};
use eframe::egui::{self, Align2, Button, Color32, FontId, Frame, Margin, Painter, Pos2, Rect, RichText, Stroke, Ui, pos2, vec2};
use fem_core::P3;

impl App {
    pub(super) fn view_tools(&mut self, ui: &mut Ui, rect: Rect) {
        let area = Rect::from_min_max(pos2(rect.left() + 8.0, rect.top() + 8.0), pos2(rect.right() - 8.0, rect.top() + 34.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(area).layout(egui::Layout::right_to_left(egui::Align::Center)), |ui| {
            ui.spacing_mut().item_spacing.x = 3.0;
            for (view, name, ready) in [
                (View::Result, "看結果", self.solved()),
                (View::Mesh, "看網格", self.meshed()),
                (View::Geometry, "看幾何", true),
            ] {
                if ui.add_enabled(ready, Button::selectable(self.view == view, name).frame_when_inactive(true)).clicked() {
                    self.show(view);
                }
            }
            ui.add_space(10.0);
            if ui.button("全部").on_hover_text("移到中央，縮放到剛好看得到整個模型").clicked()
                && let Some(b) = self.scene.bounds()
            {
                self.camera.fit(b);
            }
            for (from, name, help) in [
                (Standard::Right, "右", "從右邊看（沿 -X 方向）"),
                (Standard::Top, "上", "從上面看（沿 -Z 方向）"),
                (Standard::Front, "前", "從前面看（沿 +Y 方向）"),
                (Standard::Free, "斜", "一開始的斜視角度"),
            ] {
                if ui.button(name).on_hover_text(help).clicked() {
                    self.camera.look(from);
                }
            }
        });
    }

    /// 平面切割的位置，畫成一個框。
    pub(super) fn paint_plane(&self, painter: &Painter, to_screen: &impl Fn(P3) -> Pos2) {
        let Some(corners) = self.plane_corners() else { return };
        let points: Vec<Pos2> = corners.into_iter().map(to_screen).collect();
        painter.add(egui::Shape::convex_polygon(points, Color32::from_rgba_unmultiplied(24, 98, 188, 26), Stroke::new(1.5, theme::ACCENT)));
    }

    /// 切割平面在模型外接盒上的範圍，比模型大一點。切不到模型時沒有內容。
    fn plane_corners(&self) -> Option<[P3; 4]> {
        let [lo, hi] = self.scene.bounds()?;
        if !(lo[self.axis]..=hi[self.axis]).contains(&self.offset) {
            return None;
        }
        let (u, v) = ((self.axis + 1) % 3, (self.axis + 2) % 3);
        let margin = 0.04 * self.scene.diagonal();
        Some([(false, false), (true, false), (true, true), (false, true)].map(|(a, b)| {
            let mut p = [self.offset; 3];
            p[u] = if a { hi[u] + margin } else { lo[u] - margin };
            p[v] = if b { hi[v] + margin } else { lo[v] - margin };
            p
        }))
    }

    /// 還沒有模型時，告訴使用者從哪裡開始。
    pub(super) fn welcome(&mut self, ui: &mut Ui) {
        ui.painter().rect_filled(ui.max_rect(), 0.0, Color32::from_rgb(236, 240, 245));
        ui.vertical_centered(|ui| {
            ui.add_space((0.5 * ui.available_height() - 190.0).max(8.0));
            Frame::new().fill(Color32::WHITE).stroke(Stroke::new(1.0, theme::LINE)).corner_radius(10.0).inner_margin(Margin::same(24)).show(ui, |ui| {
                ui.set_width(300.0);
                ui.label(RichText::new("開始一個分析").size(20.0).strong());
                ui.weak("STEP 檔可以從大部分的 3D 軟體匯出");
                ui.add_space(8.0);
                if ui.add(Button::new(RichText::new("選擇 STEP 或專案檔…").color(Color32::WHITE)).fill(theme::ACCENT).min_size(vec2(220.0, 34.0))).clicked() {
                    self.ask_file(Purpose::Open, ui.ctx());
                }
                ui.add_space(4.0);
                if ui.add(Button::new("自己畫零件").min_size(vec2(220.0, 34.0))).on_hover_text("畫草圖，再拉伸或旋轉成實體").clicked() {
                    self.open_tool(Tool::Extrude);
                }
                ui.add_space(12.0);
                ui.label("或打開範例：");
                ui.spacing_mut().button_padding.y = 5.0;
                self.samples(ui);
            });
        });
    }
}

/// 左下角的座標軸，跟著視角轉。
pub(super) fn triad(painter: &Painter, rect: Rect, axes: [P3; 3]) {
    let center = pos2(rect.left() + 44.0, rect.bottom() - 44.0);
    let [right, up, toward] = axes;
    let mut arms: Vec<(usize, &str, Color32)> = vec![
        (0, "X", Color32::from_rgb(200, 50, 40)), (1, "Y", Color32::from_rgb(30, 130, 60)), (2, "Z", Color32::from_rgb(30, 90, 200)),
    ];
    // 遠的先畫，近的蓋在上面。
    arms.sort_by(|a, b| toward[a.0].total_cmp(&toward[b.0]));
    for (i, name, color) in arms {
        let along = vec2(right[i] as f32, -up[i] as f32);
        painter.line_segment([center, center + 26.0 * along], Stroke::new(2.5, color));
        painter.text(center + 35.0 * along, Align2::CENTER_CENTER, name, FontId::proportional(12.0), color);
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{beam, only, solved, x};
    use super::*;
    use crate::testing::{click, painted, panel, window};
    use egui_kittest::kittest::Queryable;

    #[test]
    fn view_tools_switch_and_turn() {
        let show = |ui: &mut Ui, a: &mut App| a.view_tools(ui, Rect::from_min_size(pos2(0.0, 0.0), vec2(600.0, 100.0)));
        let mut h = only(beam().into_state(), show);
        click(&mut h, "看網格");
        assert!(h.state().view == View::Geometry, "還沒有網格");
        click(&mut h, "上");
        assert!(h.state().camera.axes()[2][2] > 0.999);
        h.state_mut().camera.pan(0.5, 0.5);
        click(&mut h, "全部");
        assert!(fem_geom::distance(h.state().camera.target, [50.0, 10.0, 5.0]) < 1e-9);
        let mut h = only(solved().into_state(), show);
        for (name, view) in [("看網格", View::Mesh), ("看結果", View::Result), ("看幾何", View::Geometry)] {
            click(&mut h, name);
            assert!(h.state().view == view);
        }
    }

    #[test]
    fn plane_corners_surround_the_model() {
        let mut a = beam().into_state();
        let [p, q, r, s] = a.plane_corners().unwrap();
        assert!([p, q, r, s].iter().all(|c| c[0] == 50.0));
        assert!(p[1] < 0.0 && p[2] < 0.0 && r[1] > 20.0 && r[2] > 10.0 && q[1] == r[1] && s[2] == r[2]);
        a.offset = 101.0;
        assert!(a.plane_corners().is_none(), "切不到模型");
    }

    #[test]
    fn paint_plane_only_when_it_hits() {
        let count = |a: &App| {
            let mut output = egui::Context::default().run_ui(Default::default(), |ui| a.paint_plane(ui.painter(), &|p| pos2(p[1] as f32, p[2] as f32)));
            output.textures_delta.clear();
            output.shapes.len()
        };
        let mut a = beam().into_state();
        a.cut(x(30.0));
        assert_eq!(count(&a), 1);
        a.offset = -5.0;
        assert_eq!(count(&a), 0);
    }

    #[test]
    fn welcome_opens_a_sample() {
        let mut h = only(window().into_state(), |ui, a| a.welcome(ui));
        h.get_by_label("選擇 STEP 或專案檔…");
        click(&mut h, "階梯軸");
        assert_eq!((h.state().name.as_str(), h.state().scene.parts.len()), ("階梯軸", 1));
        let mut h = only(window().into_state(), |ui, a| a.welcome(ui));
        click(&mut h, "自己畫零件");
        assert_eq!(h.state().tool, Tool::Extrude);
    }

    #[test]
    fn triad_names_every_axis() {
        let mut h = panel([200.0, 200.0], |ui, axes: &mut [P3; 3]| triad(ui.painter(), ui.max_rect(), *axes), crate::camera::Camera::default().axes());
        h.run();
        let mut names = painted(&h);
        names.sort();
        assert_eq!(names, ["X", "Y", "Z"]);
    }
}
