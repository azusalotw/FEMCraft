//! 左上角的模型樹：每一步的狀態和內容，點一下就到那一頁。

use super::{App, View, tool::{Tab, Tool}};
use crate::{study::{Condition, Element, Kind}, theme};
use eframe::egui::{self, Align2, Color32, FontId, Response, RichText, Role, ScrollArea, Sense, Stroke, Ui, WidgetInfo, pos2, vec2};

/// 超過這個塊數，沒問題的塊就收起來。
const MANY: usize = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Status {
    Done,
    Todo,
    /// 有問題要處理。
    Problem,
}

impl App {
    pub(super) fn tree(&mut self, ui: &mut Ui) {
        ui.add_space(6.0);
        ui.heading("模型樹");
        ScrollArea::vertical().id_salt("tree").auto_shrink(false).show(ui, |ui| {
            if self.scene.parts.is_empty() {
                ui.weak("還沒有模型");
                ui.weak("畫好的每一步會列在這裡，點一下就能修改");
                return;
            }
            let mut go = None;
            let assembly = self.scene.is_assembly();
            for tab in Tab::ALL.into_iter().filter(|&t| t != Tab::Contact || assembly) {
                let (status, detail) = self.stage(tab);
                if row(ui, tab, status, &detail, self.tool.tab() == tab).clicked() {
                    go = Some(tab);
                }
                match tab {
                    Tab::Model => {
                        self.feature_rows(ui);
                        self.part_rows(ui);
                    }
                    Tab::Load => self.condition_rows(ui),
                    _ => {}
                }
            }
            if let Some(tab) = go {
                self.open_tab(tab);
            }
        });
    }

    /// 這一步做了沒，以及一句話的內容。
    fn stage(&self, tab: Tab) -> (Status, String) {
        let study = &self.study;
        let done = |ok: bool| if ok { Status::Done } else { Status::Todo };
        match tab {
            Tab::Model => {
                let bad = matches!(study.element, Element::Solid(_)) && self.scene.parts.iter().any(|p| p.meshable.is_err())
                    || study.element == Element::B31 && !self.beam.ready();
                (if bad { Status::Problem } else { Status::Done }, format!("{} 塊", self.scene.parts.len()))
            }
            Tab::Material => {
                let plastic = if study.nonlinear.plastic && !study.element.linear_only() { "，會降伏" } else { "" };
                (Status::Done, format!("E {} MPa{plastic}", study.e))
            }
            Tab::Contact => (Status::Done, if study.touching() { format!("接觸，μ = {}", study.contact.friction) } else { "黏在一起".into() }),
            Tab::Mesh => {
                let count = self.mesh.as_ref().map(|m| m.mesh.count())
                    .or_else(|| self.shell.mesh.as_ref().map(|m| m.mesh.count()))
                    .or_else(|| self.beam.mesh.as_ref().map(|m| m.lines.len()));
                (done(count.is_some()), format!("{}，{}", study.element.name(), count.map_or("還沒切".into(), |n| format!("{n} 個元素"))))
            }
            Tab::Load => match study.missing() {
                Some(why) => (Status::Todo, why.into()),
                None => (Status::Done, format!("{} 項", study.conditions.len())),
            },
            Tab::Solve => {
                let name = self.method_tool().name();
                (if study.analysis().is_err() { Status::Problem } else { done(self.solved()) }, if self.busy() { format!("{name}，計算中") } else { name.into() })
            }
            Tab::Result => (done(self.solved()), if self.solved() { "可以看了" } else { "還沒有" }.into()),
        }
    }

    fn part_rows(&self, ui: &mut Ui) {
        // 塊數多時收起來，後面的步驟才不會被擠到看不見；要處理的還是直接列出。
        let folded = |i: usize| self.scene.parts.len() > MANY && !self.needs_work(i) && !self.scene.selection.iter().any(|s| s.id.0 == i);
        ui.indent("parts", |ui| {
            let (rest, first): (Vec<_>, Vec<_>) = (0..self.scene.parts.len()).partition(|&i| folded(i));
            first.into_iter().for_each(|i| self.part_row(ui, i));
            if !rest.is_empty() {
                egui::CollapsingHeader::new(format!("可以切網格的 {} 塊", rest.len())).id_salt("rest").show(ui, |ui| rest.into_iter().for_each(|i| self.part_row(ui, i)));
            }
        });
    }

    /// 這一塊要先處理，才能用目前的元素切網格。
    fn needs_work(&self, i: usize) -> bool {
        match self.study.element {
            Element::Solid(_) => self.scene.parts[i].meshable.is_err(),
            Element::B31 => self.beam.describe(i).is_some_and(|d| !d.1),
            _ => false,
        }
    }

    fn part_row(&self, ui: &mut Ui, i: usize) {
        let p = &self.scene.parts[i];
        let mut label = RichText::new(format!("第 {} 塊：{:.1} mm³", i + 1, p.volume));
        if self.scene.selection.iter().any(|s| s.id.0 == i) {
            label = label.strong();
        }
        ui.label(label);
        let warning = |text: String| RichText::new(text).color(theme::WARN);
        if matches!(self.study.element, Element::Solid(_)) && let Err(why) = &p.meshable {
            ui.label(warning(format!("要再切割：{why}")));
        }
        if self.study.element == Element::B31 && let Some((text, good)) = self.beam.describe(i) {
            ui.label(if good { RichText::new(text) } else { warning(text) });
        }
    }

    fn condition_rows(&mut self, ui: &mut Ui) {
        if self.study.conditions.is_empty() {
            return;
        }
        let (mut remove, mut show) = (None, None);
        ui.indent("conditions", |ui| for (i, c) in self.study.conditions.iter().enumerate() {
            ui.horizontal(|ui| {
                if ui.small_button("刪除").clicked() {
                    remove = Some(i);
                }
                if ui.add(egui::Label::new(c.describe()).truncate().sense(Sense::click())).on_hover_text("點一下，在畫面上標出這些面").clicked() {
                    show = Some(i);
                }
            });
        });
        if let Some(i) = show {
            self.show_condition(i);
        }
        if let Some(i) = remove {
            self.study.conditions.remove(i);
            self.study_changed();
        }
    }

    /// 在畫面上標出第 `i` 個條件的面，並打開同一種條件的設定。
    fn show_condition(&mut self, i: usize) {
        let Condition { kind, faces } = self.study.conditions[i].clone();
        self.scene.select(&faces);
        self.open_tool(match kind {
            Kind::Fix(_) | Kind::Clamp(_) => Tool::Fix,
            Kind::Move(_) => Tool::Move,
            Kind::Pressure(_) => Tool::Pressure,
            Kind::Force(_) => Tool::Force,
            Kind::Velocity(_) => Tool::Velocity,
        });
        self.show(View::Geometry);
        self.message = self.describe_selection();
    }
}

/// 一列：狀態、名稱、右邊是內容。
fn row(ui: &mut Ui, tab: Tab, status: Status, detail: &str, selected: bool) -> Response {
    let (rect, response) = ui.allocate_exact_size(vec2(ui.available_width(), 24.0), Sense::click());
    response.widget_info(|| WidgetInfo::selected(Role::TreeItem, true, selected, format!("{}：{detail}", tab.name())));
    let fill = if selected { theme::ACCENT_SOFT } else if response.hovered() || response.has_focus() { theme::HOVER } else { Color32::TRANSPARENT };
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 5.0, fill);
    mark(&painter, pos2(rect.left() + 13.0, rect.center().y), status);
    let name = painter.text(pos2(rect.left() + 28.0, rect.center().y), Align2::LEFT_CENTER, tab.name(), FontId::proportional(13.0), if selected { theme::ACCENT } else { theme::INK });
    let ink = if status == Status::Problem { theme::WARN } else { theme::FAINT };
    let mut job = egui::text::LayoutJob::simple_singleline(detail.into(), FontId::proportional(12.0), ink);
    job.wrap = egui::text::TextWrapping::truncate_at_width(rect.right() - name.right() - 16.0);
    let text = painter.layout_job(job);
    painter.galley(pos2(rect.right() - 6.0 - text.size().x, rect.center().y - 0.5 * text.size().y), text, ink);
    response
}

/// 打勾是做完了，空心圓是還沒，驚嘆號是有問題。形狀也不同，不只靠顏色。
fn mark(painter: &egui::Painter, center: egui::Pos2, status: Status) {
    match status {
        Status::Done => {
            painter.circle_filled(center, 7.0, theme::GOOD);
            painter.line(vec![center + vec2(-3.2, 0.2), center + vec2(-0.8, 2.6), center + vec2(3.4, -2.4)], Stroke::new(1.6, Color32::WHITE));
        }
        Status::Todo => { painter.circle_stroke(center, 6.3, Stroke::new(1.4, theme::FAINT)); }
        Status::Problem => {
            painter.circle_filled(center, 7.0, theme::WARN);
            painter.line_segment([center + vec2(0.0, -3.8), center + vec2(0.0, 0.8)], Stroke::new(1.8, Color32::WHITE));
            painter.circle_filled(center + vec2(0.0, 3.4), 1.1, Color32::WHITE);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::{LEFT, beam, blocks, loaded, only, select, solved, x};
    use super::*;
    use crate::{dynamic::Method, testing::{SHAFT, click, face, panel, window}};
    use egui_kittest::kittest::{NodeT, Queryable};
    use fem_core::ElementType;

    #[test]
    fn tree_lists_the_steps_and_opens_them() {
        let h = only(window().into_state(), |ui, a| a.tree(ui));
        h.get_by_label("還沒有模型");
        let mut h = only(solved().into_state(), |ui, a| a.tree(ui));
        h.get_by_label("第 1 塊：20000.0 mm³");
        assert!(h.query_by_label_contains("連接：").is_none(), "只有一個零件");
        for (label, tab) in [("材料：E 210000 MPa", Tab::Material), ("網格：C3D8R，160 個元素", Tab::Mesh), ("載重：2 項", Tab::Load), ("分析：靜力", Tab::Solve), ("結果：可以看了", Tab::Result), ("建模：1 塊", Tab::Model)] {
            click(&mut h, label);
            assert_eq!(h.state().tool.tab(), tab);
            assert_eq!(h.get_by_label(label).accesskit_node().toggled(), Some(egui::accesskit::Toggled::True));
        }
        let h = only(blocks(true), |ui, a| a.tree(ui));
        h.get_by_label("連接：接觸，μ = 0");
    }

    #[test]
    fn stage_says_what_is_missing() {
        let mut a = beam().into_state();
        assert_eq!(a.stage(Tab::Mesh), (Status::Todo, "C3D8R，還沒切".into()));
        assert_eq!(a.stage(Tab::Load), (Status::Todo, "還沒設定固定的面".into()));
        assert_eq!((a.stage(Tab::Solve).0, a.stage(Tab::Result).0), (Status::Todo, Status::Todo));
        a.study.nonlinear.plastic = true;
        assert_eq!(a.stage(Tab::Material).1, "E 210000 MPa，會降伏");
        a.study.nonlinear.table.clear();
        assert_eq!(a.stage(Tab::Solve).0, Status::Problem);
        a.study.method = Method::Explicit;
        assert_eq!(a.stage(Tab::Solve), (Status::Todo, "動態".into()));
        a.import("軸", SHAFT);
        assert_eq!(a.stage(Tab::Model), (Status::Problem, "1 塊".into()));
        a.set_element(Element::C3D4);
        assert_eq!(a.stage(Tab::Model).0, Status::Done);
        a.set_element(Element::B31);
        assert_eq!(a.stage(Tab::Model).0, Status::Problem);
        a.set_element(Element::Solid(ElementType::C3D8));
        assert_eq!(a.stage(Tab::Mesh).1, "C3D8，還沒切");
    }

    #[test]
    fn part_rows_explain_problems() {
        let mut h = only(window().into_state(), |ui, a| a.part_rows(ui));
        h.state_mut().import("軸", SHAFT);
        h.run();
        h.get_by_label_contains("要再切割");
        h.state_mut().set_element(Element::B31);
        h.run();
        h.get_by_label_contains("不是等斷面的直桿");
        h.state_mut().import("樑", crate::testing::BEAM);
        h.run();
        h.get_by_label_contains("矩形 ");
    }

    #[test]
    fn many_parts_are_folded_but_problems_stay() {
        let mut h = only(beam().into_state(), |ui, a| a.part_rows(ui));
        for at in [20.0, 40.0, 60.0] {
            h.state_mut().scene.cut(x(at)).unwrap();
        }
        h.run();
        h.get_by_label_contains("第 4 塊：");
        h.state_mut().scene.cut(x(80.0)).unwrap();
        h.run();
        assert!(h.query_by_label_contains("第 5 塊：").is_none());
        click(&mut h, "可以切網格的 5 塊");
        h.get_by_label_contains("第 5 塊：");
        select(h.state_mut(), LEFT);
        h.run();
        h.get_by_label("可以切網格的 4 塊");
        h.state_mut().scene.parts[2].meshable = Err(fem_mesh::Unmeshable::Closed);
        h.run();
        h.get_by_label("可以切網格的 3 塊");
        h.get_by_label("要再切割：有完整的圓，請切過圓心");
    }

    #[test]
    fn needs_work_depends_on_the_element() {
        let mut a = window().into_state();
        a.import("軸", SHAFT);
        assert!(a.needs_work(0));
        a.set_element(Element::C3D10);
        assert!(!a.needs_work(0));
        a.set_element(Element::B31);
        a.find_shapes();
        assert!(a.needs_work(0), "不是等斷面");
    }

    #[test]
    fn part_row_shows_the_volume() {
        only(beam().into_state(), |ui, a| a.part_row(ui, 0)).get_by_label("第 1 塊：20000.0 mm³");
    }

    #[test]
    fn condition_rows_show_and_delete() {
        let mut h = only(loaded().into_state(), |ui, a| a.condition_rows(ui));
        click(&mut h, "固定 XYZ（1 個面）");
        let a = h.state();
        assert_eq!(a.scene.selection.iter().map(|s| s.id).collect::<Vec<_>>(), [face(&a.scene, LEFT)]);
        assert!(a.view == View::Geometry && a.tool == Tool::Fix && a.message.contains("共選 1 個面"));
        h.get_all_by_label("刪除").next().unwrap().click();
        h.run();
        assert_eq!(h.state().study.conditions.len(), 1);
        assert!(h.query_by_label("固定 XYZ（1 個面）").is_none());
    }

    #[test]
    fn show_condition_opens_the_matching_tool() {
        let mut a = loaded().into_state();
        for (kind, tool) in [(Kind::Clamp([true; 3]), Tool::Fix), (Kind::Move([None, None, Some(1.0)]), Tool::Move), (Kind::Pressure(1.0), Tool::Pressure), (Kind::Force([1.0; 3]), Tool::Force), (Kind::Velocity([1.0; 3]), Tool::Velocity)] {
            a.study.conditions[1].kind = kind;
            a.show_condition(1);
            assert_eq!((a.tool, a.scene.selection.len()), (tool, 1));
        }
    }

    #[test]
    fn row_is_named_for_screen_readers() {
        let mut h = panel([300.0, 100.0], |ui, clicked: &mut bool| *clicked |= row(ui, Tab::Mesh, Status::Todo, "還沒切", false).clicked(), false);
        h.run();
        h.get_by_role_and_label(Role::TreeItem, "網格：還沒切").click();
        h.run();
        assert!(*h.state());
    }

    #[test]
    fn marks_differ_in_shape() {
        let kinds = [Status::Done, Status::Todo, Status::Problem].map(|status| {
            let mut output = egui::Context::default().run_ui(Default::default(), |ui| mark(ui.painter(), pos2(20.0, 20.0), status));
            output.textures_delta.clear();
            output.shapes.len()
        });
        assert_eq!(kinds, [2, 1, 3]);
    }
}
