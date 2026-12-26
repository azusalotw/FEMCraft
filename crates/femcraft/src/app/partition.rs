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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{BEAM, click, panel, window};
    use eframe::egui::{Shape, pos2};
    use egui_kittest::{Harness, kittest::Queryable};

    const FROM: P3 = [30.0, 0.0, 10.0];
    const TO: P3 = [60.0, 20.0, 10.0];

    fn beam() -> App {
        let mut app = window().into_state();
        app.import("方樑", BEAM);
        app
    }

    /// 上表面已經畫了一條線。
    fn marked() -> App {
        let mut app = beam();
        app.cut(Cut::FaceLine { from: FROM, to: TO });
        app
    }

    /// 由上往下看，1 mm 是 5 點。
    fn above(p: P3) -> Pos2 {
        pos2(5.0 * p[0] as f32, 5.0 * p[1] as f32)
    }

    fn tools(app: App) -> Harness<'static, App> {
        let mut h = panel([400.0, 300.0], |ui, a: &mut App| a.partition_tools(ui), app);
        h.run();
        h
    }

    #[test]
    fn partition_tools_add_a_point_at_the_middle() {
        let mut app = beam();
        let edge = app.scene.edge_at([50.0, 0.0, 10.0]).unwrap();
        app.pick = Pick::Split(Some(edge), 0.2);
        let mut h = tools(app);
        h.get_by_label("全長 100");
        click(&mut h, "中點");
        assert!(h.state().pick == Pick::Split(Some(edge), 0.5));
        click(&mut h, "加點");
        assert_eq!(h.state().scene.points().collect::<Vec<_>>(), [[50.0, 0.0, 10.0]]);
        assert!(h.query_by_label("加點").is_none());
    }

    #[test]
    fn mode_buttons_switch_on_and_off() {
        let mut h = tools(beam());
        click(&mut h, "點切線");
        assert!(h.state().pick == Pick::Split(None, 0.5) && h.state().message == "請在畫面上點一條邊");
        click(&mut h, "線切面");
        assert!(h.state().pick == Pick::Line(Vec::new()));
        click(&mut h, "線切面");
        assert!(h.state().pick == Pick::Face);
        click(&mut h, "沿線切體");
        assert!(h.state().pick == Pick::Face, "還沒有線");
        let mut h = tools(marked());
        click(&mut h, "沿線切體");
        assert!(h.state().pick == Pick::Along);
    }

    #[test]
    fn points_changed_drops_the_mesh_but_keeps_seeds() {
        let mut a = beam();
        a.seeds.size = 5.0;
        a.build_mesh();
        a.seeds.edges.insert((0, 0), 3);
        a.pick = Pick::Split(Some((0, 0)), 0.2);
        a.points_changed();
        assert!(a.mesh.is_none() && a.view == View::Geometry);
        assert!(a.seeds.edges.len() == 1 && a.pick == Pick::Split(None, 0.5));
    }

    #[test]
    fn lines_are_the_drawn_ones() {
        assert_eq!(beam().lines().count(), 0);
        let a = marked();
        let found: Vec<_> = a.lines().collect();
        assert_eq!(found.len(), 1);
        let ((p, e), plane) = found[0];
        assert!(a.scene.parts[p].solid.edge_distance(e, [45.0, 10.0, 10.0]).unwrap() < 1e-6);
        assert!(plane.normal[2].abs() < 1e-9, "垂直於上表面");
    }

    #[test]
    fn pick_for_partition_finds_edges_and_lines() {
        let mut a = beam();
        a.pick = Pick::Split(None, 0.5);
        a.pick_for_partition(pos2(250.0, 50.0), &above);
        assert_eq!(a.message, "這裡沒有邊");
        a.pick_for_partition(pos2(202.0, 0.0), &above);
        let Pick::Split(Some((p, e)), at) = a.pick else { panic!("應該選到邊") };
        // 取到全長的 5%。
        assert!((a.scene.parts[p].solid.edge_points(e, &[at])[0][0] - 40.0).abs() < 1e-9);

        let mut a = marked();
        a.pick = Pick::Along;
        a.pick_for_partition(pos2(250.0, 0.0), &above);
        assert_eq!(a.message, "請點藍色的線");
        a.pick_for_partition(pos2(225.0, 50.0), &above);
        assert_eq!(a.scene.parts.len(), 2);
    }

    #[test]
    fn draw_line_waits_for_the_second_point() {
        let mut a = beam();
        a.pick = Pick::Line(vec![FROM]);
        a.draw_line();
        assert_eq!((a.message.as_str(), a.scene.cuts.len()), ("請點線的終點", 0));
        a.pick = Pick::Line(vec![FROM, TO]);
        a.draw_line();
        assert_eq!(a.scene.cuts, [Cut::FaceLine { from: FROM, to: TO }]);
    }

    #[test]
    fn paint_partition_marks_lines_and_points() {
        let count = |a: &App| {
            let mut output = eframe::egui::Context::default().run_ui(Default::default(), |ui| a.paint_partition(ui.painter(), &above, Color32::RED));
            output.textures_delta.clear();
            let shapes: Vec<_> = output.shapes.into_iter().map(|s| s.shape).collect();
            let circles = shapes.iter().filter(|s| matches!(s, Shape::Circle(_))).count();
            (shapes.len() - circles, circles)
        };
        let mut a = marked();
        assert_eq!(count(&a), (0, 0));
        a.pick = Pick::Along;
        assert_eq!(count(&a).1, 0);
        assert!(count(&a).0 > 0);
        a.cut(Cut::EdgePoint { point: [80.0, 0.0, 10.0] });
        a.pick = Pick::Split(None, 0.5);
        assert_eq!(count(&a), (0, 1), "已經加的點");
        a.pick = Pick::Split(Some((0, 0)), 0.5);
        assert!(count(&a).0 > 0 && count(&a).1 == 2);
    }
}
