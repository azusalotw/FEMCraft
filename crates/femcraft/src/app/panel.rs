//! 左下角的設定面板：每個工具一個，內容是它的說明、設定和「套用」按鈕。

use super::{App, middle, tool::{Item, Tool}};
use crate::{contact, contour::Field, dynamic::{self, Method}, files::Purpose, motion, nonlinear, scene::Cut, shell, study::{Condition, Element, Kind}, theme};
use eframe::egui::{Button, ComboBox, DragValue, RichText, ScrollArea, Ui};
use fem_core::P3;

impl App {
    pub(super) fn panel(&mut self, ui: &mut Ui) {
        ui.add_space(6.0);
        ui.heading(self.tool.name());
        self.making_footer(ui);
        ScrollArea::vertical().id_salt(self.tool.name()).auto_shrink(false).show(ui, |ui| {
            ui.weak(self.tool.help());
            ui.add_space(4.0);
            if let Some(why) = self.blocked(Item::Tool(self.tool)) {
                ui.label(RichText::new(why).color(theme::WARN));
            } else {
                self.settings(ui);
            }
        });
    }

    fn settings(&mut self, ui: &mut Ui) {
        match self.tool {
            Tool::Extrude | Tool::Revolve | Tool::Block | Tool::Cylinder | Tool::Fillet | Tool::Chamfer => self.model_panel(ui),
            Tool::CutPlane => self.plane_panel(ui),
            Tool::CutPoints | Tool::SplitFace | Tool::SplitBody => {}
            Tool::CutFace => self.cut_face_panel(ui),
            Tool::SplitEdge => self.split_edge_panel(ui),
            Tool::Elastic => self.elastic_panel(ui),
            Tool::Plastic => self.plastic_panel(ui),
            Tool::Density => self.density_panel(ui),
            Tool::Contact => self.contact_panel(ui),
            Tool::Hex | Tool::Tet | Tool::Shell | Tool::Beam => self.element_panel(ui),
            Tool::Size => self.size_panel(ui),
            Tool::EdgeCount => self.edge_count_panel(ui),
            Tool::Fix | Tool::Move | Tool::Pressure | Tool::Force | Tool::Velocity => self.condition_panel(ui),
            Tool::Static | Tool::Explicit => self.solve_panel(ui),
            Tool::Contour => self.contour_panel(ui),
            Tool::Curve => self.curve_panel(ui),
            Tool::Compare => self.compare_panel(ui),
        }
    }

    fn plane_panel(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label("垂直於");
            for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                if ui.selectable_value(&mut self.axis, i, *name).clicked()
                    && let Some(b) = self.scene.bounds()
                {
                    self.offset = middle(b, i);
                }
            }
        });
        ui.horizontal(|ui| {
            let label = ui.label("位置").id;
            ui.add(DragValue::new(&mut self.offset).speed(0.5).suffix(" mm")).labelled_by(label);
        });
        if ui.button("在此切割").clicked() {
            let unit: P3 = std::array::from_fn(|i| f64::from(i == self.axis));
            self.cut(Cut::Plane { origin: unit.map(|u| u * self.offset), normal: unit });
        }
    }

    fn cut_face_panel(&mut self, ui: &mut Ui) {
        let cut = self.scene.cut_along_selection();
        if ui.add_enabled(cut.is_some(), Button::new("沿選取的面切割"))
            .on_disabled_hover_text("先在畫面上點一個平面、圓柱面或圓錐面").clicked()
            && let Some(cut) = cut
        {
            self.cut(cut);
        }
    }

    /// 復原上一次建模、切割或分割。
    pub(super) fn undo(&mut self) {
        let old = self.scene.snapshot();
        let point = self.scene.last_was_a_point();
        self.scene.undo();
        if point {
            self.points_changed();
        } else {
            self.carry_conditions(&old);
            self.geometry_changed();
        }
        self.message = "已復原".into();
    }

    fn elastic_panel(&mut self, ui: &mut Ui) {
        let mut changed = false;
        ui.horizontal(|ui| {
            let label = ui.label("彈性模數 E").id;
            changed |= ui.add(DragValue::new(&mut self.study.e).speed(100.0).suffix(" MPa")).labelled_by(label)
                .on_hover_text("越大越硬。鋼約 210000、鋁約 70000").changed();
        });
        ui.horizontal(|ui| {
            let label = ui.label("蒲松比 ν").id;
            changed |= ui.add(DragValue::new(&mut self.study.nu).speed(0.005).range(0.0..=0.4999).max_decimals(4)).labelled_by(label)
                .on_hover_text("拉長時旁邊縮多少。金屬約 0.3").changed();
        });
        if changed {
            self.study_changed();
        }
    }

    fn plastic_panel(&mut self, ui: &mut Ui) {
        if nonlinear::plasticity(ui, &mut self.study.nonlinear) {
            self.study_changed();
        }
        if self.study.nonlinear.plastic && let Err(why) = self.study.analysis() {
            ui.colored_label(theme::WARN, why.to_string());
        }
        if self.study.method == Method::Explicit {
            ui.weak("現在選的是動態分析，材料會當作不會降伏");
        }
    }

    fn density_panel(&mut self, ui: &mut Ui) {
        if dynamic::density(ui, &mut self.study.dynamic) && self.study.method == Method::Explicit {
            self.study_changed();
        }
    }

    fn contact_panel(&mut self, ui: &mut Ui) {
        match contact::settings(ui, &mut self.study.contact) {
            Some(contact::Changed::Mesh) => self.mesh_outdated(),
            Some(contact::Changed::Friction) => self.study_changed(),
            None => {}
        }
    }

    fn element_panel(&mut self, ui: &mut Ui) {
        let mut chosen = self.study.element;
        for &e in self.tool.elements() {
            ui.radio_value(&mut chosen, e, e.name());
            ui.indent(e.name(), |ui| ui.weak(e.about()));
        }
        if chosen != self.study.element {
            self.set_element(chosen);
        }
        if !self.tool.elements().contains(&chosen) {
            ui.weak(format!("目前用的是 {}，點上面的名稱就會換掉", chosen.name()));
        } else if chosen.is_shell() {
            ui.separator();
            self.shell_panel(ui);
        }
    }

    pub(super) fn set_element(&mut self, element: Element) {
        let before = std::mem::replace(&mut self.study.element, element);
        // 兩種六面體共用網格，其他都要重切。
        if element.linear_only() || before.linear_only() {
            self.mesh_outdated();
        }
        self.study_changed();
        self.dirty = true;
        self.find_shapes();
    }

    /// 用樑或自動抽中面時，先找出桿件或板，模型樹和切網格才知道能不能用。
    pub(super) fn find_shapes(&mut self) {
        if self.study.element == Element::B31 {
            self.beam.find_members(self.scene.parts.iter().map(|p| &p.solid));
        }
        if self.study.element.is_shell() && self.study.shell.middle && self.shell.plates.is_none() {
            self.shell.find_plates(&self.scene.parts.iter().map(|p| &p.solid).collect::<Vec<_>>());
            self.dirty = true;
        }
    }

    fn shell_panel(&mut self, ui: &mut Ui) {
        match self.study.shell.tools(ui, &mut self.scene, self.shell.plates.as_ref(), self.study.element == Element::S3R) {
            Some(shell::Changed::Faces) => self.mesh_outdated(),
            Some(shell::Changed::Section) => self.study_changed(),
            None => return,
        }
        self.dirty = true;
    }

    fn size_panel(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            // 面板的標題也是「元素大小」，所以這裡用別的說法。
            let label = ui.label("邊長").id;
            ui.add(DragValue::new(&mut self.seeds.size).speed(0.1).range(1e-3..=1e6).suffix(" mm")).labelled_by(label);
        });
        self.seeded(ui);
    }

    fn edge_count_panel(&mut self, ui: &mut Ui) {
        if let super::Pick::Edge(edges) = &mut self.pick {
            ui.horizontal(|ui| {
                let label = ui.label("份數").id;
                ui.add(DragValue::new(&mut self.count).range(1..=1000)).labelled_by(label);
                if ui.add_enabled(!edges.is_empty(), Button::new("設定")).on_disabled_hover_text("先在畫面上點邊").clicked() {
                    self.message = format!("{} 條邊各切 {} 份，請重新切網格", edges.len(), self.count);
                    self.seeds.edges.extend(edges.drain(..).map(|e| (e, self.count)));
                }
            });
        }
        self.seeded(ui);
    }

    /// 已經指定份數的邊。
    fn seeded(&mut self, ui: &mut Ui) {
        if !self.seeds.edges.is_empty() {
            ui.horizontal(|ui| {
                ui.label(format!("已指定 {} 條邊", self.seeds.edges.len()));
                if ui.small_button("清除").clicked() {
                    self.seeds.edges.clear();
                }
            });
        }
    }

    fn condition_panel(&mut self, ui: &mut Ui) {
        let turns = self.study.element.turns();
        let vector = |ui: &mut Ui, v: &mut P3, names: [&str; 3], unit: &str, speed: f64| {
            for (c, name) in v.iter_mut().zip(names) {
                ui.horizontal(|ui| {
                    let label = ui.label(name).id;
                    ui.add(DragValue::new(c).speed(speed).suffix(unit)).labelled_by(label);
                });
            }
        };
        let kind = match self.tool {
            Tool::Fix => {
                ui.horizontal(|ui| {
                    for (on, name) in self.fix.iter_mut().zip(["X 向", "Y 向", "Z 向"]) {
                        ui.checkbox(on, name);
                    }
                    if turns {
                        ui.checkbox(&mut self.clamp, "轉角").on_hover_text("勾選是固定端，不勾是鉸接");
                    }
                });
                if turns && self.clamp { Kind::Clamp(self.fix) } else { Kind::Fix(self.fix) }
            }
            Tool::Move => motion::tools(ui, &mut self.motion),
            Tool::Pressure => {
                ui.horizontal(|ui| {
                    let label = ui.label("大小").id;
                    ui.add(DragValue::new(&mut self.pressure).suffix(" MPa")).labelled_by(label);
                });
                Kind::Pressure(self.pressure)
            }
            Tool::Force => {
                vector(ui, &mut self.force, ["Fx", "Fy", "Fz"], " N", 10.0);
                Kind::Force(self.force)
            }
            _ => {
                vector(ui, &mut self.velocity, ["Vx", "Vy", "Vz"], " m/s", 0.1);
                ui.weak("選零件的任何一個面，整個零件都會以這個速度開始移動");
                Kind::Velocity(self.velocity)
            }
        };
        let n = self.scene.selection.len();
        ui.label(if n == 0 { "還沒選面。在畫面上點選，⌘ 或 Ctrl 可選多個".into() } else { format!("已選 {n} 個面") });
        let something = !matches!(kind, Kind::Fix([false, false, false]) | Kind::Move([None, None, None]));
        if ui.add_enabled(n > 0 && something, Button::new("加到選取的面"))
            .on_disabled_hover_text(if something { "先在畫面上點選面" } else { "至少勾選一個方向" }).clicked()
        {
            let faces = self.scene.selection.drain(..).map(|s| s.id).collect();
            self.message = format!("已加上{}，可以在模型樹上刪除", self.tool.name());
            self.study.conditions.push(Condition { kind, faces });
            self.study_changed();
            self.dirty = true;
        }
        if self.study.element == Element::B31 {
            ui.weak("端面的條件作用在桿件的端點，側面的條件分布在那一段");
        } else if turns {
            ui.weak("沒有切網格的面（例如端面），條件會作用在它和殼面的交線上");
        }
    }

    fn solve_panel(&mut self, ui: &mut Ui) {
        if self.study.element.linear_only() {
            ui.weak(format!("{} 目前只能做線性靜力分析", self.study.element.name()));
        } else {
            let moves = self.study.moves();
            let changed = if self.tool == Tool::Explicit {
                dynamic::settings(ui, &mut self.study.dynamic)
            } else {
                nonlinear::settings(ui, &mut self.study.nonlinear, self.study.contact.on, moves)
            };
            if changed {
                self.study_changed();
            }
        }
        if self.busy() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("正在計算");
            });
        } else if let Some(why) = self.unsolvable() {
            ui.label(RichText::new(why).color(theme::WARN));
        } else {
            ui.weak("都準備好了，按上面的「開始分析」");
        }
    }

    fn contour_panel(&mut self, ui: &mut Ui) {
        self.dirty |= self.shell.result_tools(ui, self.study.shell.middle);
        self.dirty |= self.beam.result_tools(ui);
        let Some(r) = &mut self.results else { return };
        let mut field = r.field;
        ComboBox::from_label("顯示").height(400.0).selected_text(field.name()).show_ui(ui, |ui| {
            for f in Field::ALL.into_iter().filter(|f| f.available(&r.states[r.shown])) {
                ui.selectable_value(&mut field, f, f.name());
            }
        });
        if field != r.field {
            r.choose(field);
            self.dirty = true;
        }
        if self.study.touching() {
            let name = |b: Option<usize>| b.map_or("全部".into(), |b| format!("只看第 {} 個", b + 1));
            let before = r.only;
            ComboBox::from_label("零件").selected_text(name(r.only)).show_ui(ui, |ui| {
                let bodies = self.scene.bodies().into_iter().max().map_or(0, |b| b + 1);
                for b in std::iter::once(None).chain((0..bodies).map(Some)) {
                    ui.selectable_value(&mut r.only, b, name(b));
                }
            }).response.on_hover_text("藏起其他零件，才看得到夾在中間的接觸面");
            self.dirty |= r.only != before;
        }
        ui.horizontal(|ui| {
            ui.label("變形放大");
            self.dirty |= ui.add(DragValue::new(&mut r.scale).range(0.0..=1e9).prefix("×")).changed();
        });
        if self.study.touching() && r.scale != 1.0 {
            ui.weak("放大後零件可能看起來重疊或分開，要看真正的位置請設為 1");
        }
    }

    fn curve_panel(&mut self, ui: &mut Ui) {
        if let Some(r) = &self.results {
            nonlinear::curve(ui, &r.curve, &r.pushed, r.shown);
        }
    }

    fn compare_panel(&mut self, ui: &mut Ui) {
        if ui.button("選擇結果檔…").on_hover_text("選 Abaqus 算完的 .dat，或用 odb_to_csv.py 轉出的 .csv").clicked() {
            self.ask_file(Purpose::Compare, ui.ctx());
        }
        match &self.comparison {
            Some(text) => { ui.add(eframe::egui::Label::new(text).wrap()); }
            None => { ui.weak("先到「分析」按「匯出 .inp」，用 Abaqus 算完再回來比對"); }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::{Pick, View, tests::{LEFT, TOP, Window, beam, blocks, loaded, only, select, solved, wait, x}, tool::{Command, Tab}};
    use super::*;
    use crate::testing::{BEAM, click, face};
    use eframe::egui;
    use egui_kittest::kittest::{NodeT, Queryable};

    /// 只顯示某個工具的設定面板。
    fn tool(mut a: App, tool: Tool) -> Window {
        a.open_tool(tool);
        only(a, |ui, a| a.panel(ui))
    }

    #[test]
    fn panel_shows_help_or_why_it_is_blocked() {
        for t in Tab::ALL.into_iter().flat_map(Tab::tools) {
            let h = tool(beam().into_state(), t);
            h.get_by_label(t.help());
            if let Some(why) = h.state().blocked(Item::Tool(t)) {
                h.get_by_label(&why);
            }
        }
    }

    #[test]
    fn plane_panel_cuts() {
        let mut h = tool(beam().into_state(), Tool::CutPlane);
        click(&mut h, "Y");
        assert_eq!((h.state().axis, h.state().offset), (1, 10.0));
        click(&mut h, "在此切割");
        assert_eq!(h.state().scene.parts.len(), 2);
    }

    #[test]
    fn cut_face_panel_needs_one_face() {
        let mut a = beam().into_state();
        a.cut(x(40.0));
        a.scene.undo();
        let mut h = tool(a, Tool::CutFace);
        assert!(h.get_by_label("沿選取的面切割").accesskit_node().is_disabled());
        select(h.state_mut(), TOP);
        h.state_mut().scene.selection[0].point = [50.0, 10.0, 4.0];
        h.run();
        click(&mut h, "沿選取的面切割");
        assert_eq!(h.state().scene.parts.len(), 2);
    }

    #[test]
    fn undo_takes_back_cuts_and_points() {
        let mut a = beam().into_state();
        a.cut(x(30.0));
        a.cut(Cut::EdgePoint { point: [60.0, 0.0, 10.0] });
        a.undo();
        assert_eq!((a.scene.points().count(), a.scene.parts.len()), (0, 2));
        a.undo();
        assert_eq!((a.scene.parts.len(), a.message.as_str()), (1, "已復原"));
    }

    /// 在數字欄位上往右拖。
    fn drag(h: &mut Window, label: &str) {
        let at = h.get_by_role_and_label(egui::Role::SpinButton, label).rect().center();
        h.drag_at(at);
        h.run();
        h.hover_at(at + egui::vec2(30.0, 0.0));
        h.drop_at(at + egui::vec2(30.0, 0.0));
        h.run();
    }

    #[test]
    fn material_panels_change_the_study() {
        let mut h = tool(solved().into_state(), Tool::Elastic);
        drag(&mut h, "彈性模數 E");
        assert!(h.state().study.e > 210_000.0 && !h.state().solved(), "舊結果要消失");
        drag(&mut h, "蒲松比 ν");
        assert!(h.state().study.nu > 0.3);

        let mut h = tool(solved().into_state(), Tool::Density);
        drag(&mut h, "ρ");
        assert!(h.state().study.dynamic.density > 7850.0 && h.state().solved(), "靜力分析不看密度");
        h.state_mut().study.method = Method::Explicit;
        drag(&mut h, "ρ");
        assert!(!h.state().solved());

        let mut h = tool(solved().into_state(), Tool::Plastic);
        click(&mut h, "會降伏（塑性）");
        assert!(h.state().study.nonlinear.plastic && !h.state().solved());
        h.state_mut().study.method = Method::Explicit;
        h.run();
        h.get_by_label_contains("材料會當作不會降伏");
    }

    #[test]
    fn contact_panel_outdates_the_mesh() {
        let mut h = tool(blocks(true), Tool::Contact);
        assert!(h.state().mesh.is_some());
        click(&mut h, "黏在一起");
        assert!(!h.state().study.contact.on && h.state().mesh.is_none(), "網格要重切");
    }

    #[test]
    fn element_panel_changes_only_when_clicked() {
        let mut h = tool(loaded().into_state(), Tool::Shell);
        assert!(h.state().mesh.is_some(), "只是看看，網格要留著");
        h.get_by_label_contains("目前用的是 C3D8R");
        click(&mut h, "S4R");
        assert!(h.state().study.element == Element::S4R && h.state().mesh.is_none(), "換成殼要重切");
        h.get_by_label("已指定 0 個殼面");
        select(h.state_mut(), TOP);
        h.run();
        click(&mut h, "設為殼面");
        assert_eq!(h.state().study.shell.faces.len(), 1);
    }

    #[test]
    fn set_element_keeps_the_mesh_between_hexahedra() {
        let mut a = solved().into_state();
        a.set_element(Element::Solid(fem_core::ElementType::C3D8));
        assert!(a.mesh.is_some() && !a.solved());
        a.set_element(Element::C3D4);
        assert!(a.mesh.is_none());
    }

    #[test]
    fn find_shapes_prepares_beams_and_plates() {
        let mut a = beam().into_state();
        a.find_shapes();
        assert!(!a.beam.ready() && a.shell.plates.is_none(), "六面體不需要");
        a.study.element = Element::B31;
        a.find_shapes();
        assert!(a.beam.ready());
        a.study.element = Element::S4R;
        a.study.shell.middle = true;
        a.find_shapes();
        assert!(a.shell.plates.is_some());
    }

    #[test]
    fn size_and_edge_panels_set_seeds() {
        let mut h = tool(beam().into_state(), Tool::EdgeCount);
        assert!(h.get_by_label("設定").accesskit_node().is_disabled());
        h.state_mut().pick = Pick::Edge(vec![(0, 0)]);
        h.run();
        click(&mut h, "設定");
        assert_eq!(h.state().seeds.edges, [((0, 0), 4)].into());
        let mut h = tool(h.into_state(), Tool::Size);
        h.get_by_label("已指定 1 條邊");
        click(&mut h, "清除");
        assert!(h.state().seeds.edges.is_empty());
        let before = h.state().seeds.size;
        drag(&mut h, "邊長");
        assert!(h.state().seeds.size > before);
    }

    #[test]
    fn condition_panel_adds_every_kind() {
        const ADD: &str = "加到選取的面";
        let mut a = beam().into_state();
        a.study.method = Method::Explicit;
        for (t, want) in [
            (Tool::Fix, Kind::Fix([true, false, true])),
            (Tool::Pressure, Kind::Pressure(10.0)),
            (Tool::Force, Kind::Force([0.0, 0.0, -1000.0])),
            (Tool::Velocity, Kind::Velocity([0.0, 0.0, -1.0])),
        ] {
            let mut h = tool(a, t);
            h.get_by_label_contains("還沒選面");
            assert!(h.get_by_label(ADD).accesskit_node().is_disabled());
            select(h.state_mut(), TOP);
            h.run();
            h.get_by_label("已選 1 個面");
            if t == Tool::Fix {
                click(&mut h, "Y 向");
            }
            click(&mut h, ADD);
            assert_eq!(h.state().study.conditions.last().unwrap().kind, want);
            assert!(h.state().scene.selection.is_empty());
            a = h.into_state();
        }
        // 指定位移只用在靜力分析，至少要勾一個方向。
        a.study.method = Method::Static;
        let mut h = tool(a, Tool::Move);
        select(h.state_mut(), TOP);
        h.run();
        click(&mut h, "Uz");
        assert!(h.get_by_label(ADD).accesskit_node().is_disabled());
        click(&mut h, "Uz");
        click(&mut h, ADD);
        assert_eq!(h.state().study.conditions.last().unwrap().kind, Kind::Move([None, None, Some(-1.0)]));
        a = h.into_state();
        // 殼的固定端預設連轉角一起固定；一個方向都沒勾就不能加。
        a.study.element = Element::S4R;
        let mut h = tool(a, Tool::Fix);
        select(h.state_mut(), TOP);
        h.run();
        ["X 向", "Z 向"].iter().for_each(|t| click(&mut h, t));
        assert!(!h.get_by_label(ADD).accesskit_node().is_disabled());
        click(&mut h, "轉角");
        assert!(h.get_by_label(ADD).accesskit_node().is_disabled());
        click(&mut h, "轉角");
        click(&mut h, ADD);
        assert_eq!(h.state().study.conditions.last().unwrap().kind, Kind::Clamp([false; 3]));
    }

    #[test]
    fn solve_panel_says_what_is_missing() {
        let mut h = tool(beam().into_state(), Tool::Static);
        h.get_by_label("還沒切網格");
        let a = h.state_mut();
        a.seeds.size = 5.0;
        a.build_mesh();
        h.run();
        h.get_by_label("還沒設定固定的面");
        let mut h = tool(loaded().into_state(), Tool::Static);
        h.get_by_label_contains("都準備好了");
        click(&mut h, "大變形（NLGEOM）");
        let ctx = egui::Context::default();
        h.state_mut().run(Command::Solve, &ctx);
        h.run_steps(2);
        h.get_by_label("正在計算");
        h.state_mut().run(Command::Stop, &ctx);
        h.run();
        assert!(h.query_by_label("正在計算").is_none());
        let h = tool(h.into_state(), Tool::Explicit);
        assert!(h.query_all_by_label("分析時間").next().is_some());
        let mut a = h.into_state();
        a.set_element(Element::S4R);
        tool(a, Tool::Static).get_by_label("S4R 目前只能做線性靜力分析");
    }

    #[test]
    fn contour_panel_hides_the_other_parts() {
        let mut a = blocks(true);
        let top = face(&a.scene, [30.0, 30.0, 40.0]);
        a.study.conditions.push(Condition { kind: Kind::Pressure(10.0), faces: vec![top] });
        a.study.nonlinear.increments = 1;
        a.solve(&egui::Context::default());
        wait(&mut a);
        let mut h = tool(a, Tool::Contour);
        click(&mut h, "零件");
        h.state_mut().dirty = false;
        click(&mut h, "只看第 1 個");
        assert!(h.state().results.as_ref().unwrap().only == Some(0) && h.state().dirty);
        // 接觸要一段一段加載重，所以有曲線。
        tool(h.into_state(), Tool::Curve).get_by_label("載重–位移曲線");
    }

    #[test]
    fn contour_panel_switches_the_field() {
        let mut h = tool(solved().into_state(), Tool::Contour);
        click(&mut h, "顯示");
        assert!(h.query_by_label("塑性應變 PEEQ").is_none(), "沒有塑性就不列出來");
        click(&mut h, "位移大小 (mm)");
        assert!(h.state().results.as_ref().unwrap().field == Field::Displacement && h.state().dirty);
    }

    #[test]
    fn compare_panel_shows_the_report() {
        let mut h = tool(solved().into_state(), Tool::Compare);
        h.get_by_label("選擇結果檔…");
        h.get_by_label_contains("先到「分析」按「匯出 .inp」");
        h.state_mut().comparison = Some("位移：最大差 0.10%".into());
        h.run();
        h.get_by_label("位移：最大差 0.10%");
    }

    /// 新元素從面板、切網格、分析到結果畫面都要能用，撓度也要接近樑理論。
    #[test]
    fn every_new_element_reaches_a_result() {
        // 1000·100³/3EI 加上剪力變形，EI = 210000·20·1000/12。
        let want = 0.9524 + 0.0074;
        for (t, element, tolerance) in [
            (Tool::Tet, Element::C3D10, 0.02), (Tool::Tet, Element::C3D4, 0.5), (Tool::Shell, Element::S3R, 0.03), (Tool::Beam, Element::B31, 0.01),
        ] {
            let mut h = tool(loaded().into_state(), t);
            click(&mut h, element.name());
            let a = h.state_mut();
            assert!(a.study.element == element && !a.meshed(), "要重切");
            a.study.shell = shell::Shell { thickness: 10.0, faces: vec![face(&a.scene, TOP)], ..Default::default() };
            a.study.conditions[0] = Condition { kind: Kind::Clamp([true; 3]), faces: vec![face(&a.scene, LEFT)] };
            assert_eq!(a.blocked(Item::Command(Command::Mesh)), None);
            a.build_mesh();
            assert!(a.meshed() && a.view == View::Mesh, "{}", a.message);
            a.redraw();
            assert!(!a.drawing.surface.is_empty());
            a.solve(&egui::Context::default());
            wait(a);
            assert!(a.solved() && a.view == View::Result && a.tool == Tool::Contour, "{}", a.message);
            a.redraw();
            assert!(a.drawing.surface.iter().any(|v| v.value > 0.5));
            let got: f64 = a.message.split("最大位移 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
            assert!((got / want - 1.0).abs() < tolerance, "{} {got} 應為 {want}", element.name());
            // 改成指定位移，需要的力是 1000 N 除以上面的位移。
            a.study.conditions[1].kind = Kind::Move([None, None, Some(-1.0)]);
            a.study_changed();
            a.solve(&egui::Context::default());
            wait(a);
            let force: f64 = a.message.split("需要 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
            assert!((force * got / 1000.0 - 1.0).abs() < 0.05, "{}：{}", element.name(), a.message);
        }
    }

    #[test]
    fn importing_goes_back_to_the_first_tool() {
        let mut a = solved().into_state();
        a.import("樑", BEAM);
        assert!(a.tool == Tool::CutPlane && a.pick == Pick::Face);
    }
}
