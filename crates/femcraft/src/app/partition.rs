//! 切割工具裡的點切線、線切面、沿線切體（相當於 Abaqus 的 Partition Edge、Face、Cell）。

use super::{App, Pick, View};
use crate::scene::Cut;
use eframe::egui::{Button, Color32, DragValue, Painter, Pos2, Ui};
use fem_core::P3;
use fem_geom::CutPlane;

/// 還沒做切割的線。
const LINE: Color32 = Color32::from_rgb(20, 90, 200);

impl App {
    pub(super) fn partition_tools(&mut self, ui: &mut Ui) {
        ui.horizontal_wrapped(|ui| {
            self.mode(ui, "點切線", "在邊上加點。切網格時這裡一定會有節點，也可以拿來畫線或決定切割平面",
                matches!(self.pick, Pick::Split(..)), Pick::Split(None, 0.5), "請在畫面上點一條邊");
            self.mode(ui, "線切面", "在面的邊界上點兩個點，畫一條線把面分開。常用來限定載重的範圍，或分割殼面",
                matches!(self.pick, Pick::Line(_)), Pick::Line(Vec::new()), "請點同一個面上的兩個點。需要新的點時，先用「點切線」");
            let lines = self.lines().next().is_some();
            ui.add_enabled_ui(lines, |ui| {
                self.mode(ui, "沿線切體", "點一條畫在平面上的線，沿它垂直切開實體。要先用「線切面」畫線",
                    self.pick == Pick::Along, Pick::Along, "請點一條藍色的線");
            });
        });
        let Pick::Split(Some((p, e)), at) = &mut self.pick else { return };
        let solid = &self.scene.parts[*p].solid;
        let length = solid.edge_length(*e);
        let mut add = None;
        ui.horizontal(|ui| {
            let label = ui.label("離箭頭起點").id;
            let mut along = *at * length;
            if ui.add(DragValue::new(&mut along).speed(length / 200.0).range(0.0..=length).max_decimals(4).suffix(" mm")).labelled_by(label).changed() {
                *at = along / length;
            }
            ui.weak(format!("全長 {}", (length * 1e4).round() / 1e4));
        });
        // 分成兩行，選了邊之後側欄才不會變寬、讓模型在滑鼠下移動。
        ui.horizontal(|ui| {
            if ui.button("中點").clicked() {
                *at = 0.5;
            }
            if ui.add(Button::new("加點")).clicked() {
                add = Some(solid.edge_points(*e, &[*at])[0]);
            }
        });
        if let Some(point) = add {
            self.cut(Cut::EdgePoint { point });
        }
    }

    /// 切換點選模式的按鈕。
    fn mode(&mut self, ui: &mut Ui, name: &str, help: &str, on: bool, pick: Pick, message: &str) {
        if ui.selectable_label(on, name).on_hover_text(help).on_disabled_hover_text(help).clicked() {
            self.pick = if on { Pick::Face } else { pick };
            if !on {
                self.show(View::Geometry);
                self.message = message.into();
            }
        }
    }

    /// 加點或刪點之後：邊的編號不變，只有網格要重切。
    pub(super) fn points_changed(&mut self) {
        self.mesh_outdated();
        self.show(View::Geometry);
        if matches!(self.pick, Pick::Split(..)) {
            self.pick = Pick::Split(None, 0.5);
        }
    }

    /// 畫在平面上、可以沿它切體的線。
    fn lines(&self) -> impl Iterator<Item = ((usize, usize), CutPlane)> + '_ {
        self.scene.parts.iter().enumerate()
            .flat_map(|(p, part)| part.lines.iter().map(move |&(e, plane)| ((p, e), plane)))
    }

    pub(super) fn pick_for_partition(&mut self, at: Pos2, to_screen: &impl Fn(P3) -> Pos2) {
        let Some(((p, e), on)) = self.nearest_edge(at, to_screen) else {
            self.message = "這裡沒有邊".into();
            return;
        };
        if self.pick == Pick::Along {
            let plane = self.lines().find(|(id, _)| *id == (p, e)).map(|l| l.1);
            match plane {
                Some(CutPlane { origin, normal }) => self.cut(Cut::Plane { origin, normal }),
                None => self.message = "請點藍色的線".into(),
            }
            return;
        }
        let solid = &self.scene.parts[p].solid;
        // 點到的位置取到全長的 5%，要更準可以輸入數字。
        let fraction = solid.edge_fraction(e, on, f64::INFINITY).unwrap_or(0.5);
        self.pick = Pick::Split(Some((p, e)), (fraction * 20.0).round().clamp(1.0, 19.0) / 20.0);
        self.message = "調整位置後按「加點」".into();
    }

    /// 起點與終點都點好之後畫線。
    pub(super) fn draw_line(&mut self) {
        let Pick::Line(points) = &mut self.pick else { return };
        if let [from, to] = points[..] {
            points.clear();
            self.cut(Cut::FaceLine { from, to });
        } else {
            self.message = "請點線的終點".into();
        }
    }

    pub(super) fn paint_partition(&self, painter: &Painter, to_screen: &impl Fn(P3) -> Pos2, accent: Color32) {
        let line = |(p, e): (usize, usize)| -> Vec<Pos2> { self.scene.parts[p].mesh.edges[e].iter().map(|&q| to_screen(q)).collect() };
        if self.pick == Pick::Along {
            for (id, _) in self.lines() {
                painter.line(line(id), (4.0, LINE));
            }
        }
        if let Pick::Split(edge, at) = &self.pick {
            for q in self.scene.points() {
                painter.circle(to_screen(q), 3.5, Color32::WHITE, (1.0, Color32::BLACK));
            }
            if let Some((p, e)) = *edge {
                painter.line(line((p, e)), (3.0, accent));
                let q = self.scene.parts[p].solid.edge_points(e, &[0.0, 0.12, *at]);
                painter.arrow(to_screen(q[0]), to_screen(q[1]) - to_screen(q[0]), (3.0, LINE));
                painter.circle(to_screen(q[2]), 6.0, accent, (1.5, Color32::WHITE));
            }
        }
    }
}
