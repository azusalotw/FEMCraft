//! 內建建模：方塊、圓柱、拉伸、旋轉、圓角、倒角，以及模型樹上的特徵清單。
//! 草圖本身在 `draft.rs`。做法參考 Abaqus/CAE 的 Part 模組：先選平面，畫草圖，再設定深度。

use super::{App, Making, Pick, draft::Draft, tool::Tool};
use crate::theme;
use eframe::egui::{Button, Color32, ComboBox, DragValue, Label, Painter, Panel, Pos2, RichText, Sense, Ui};
use fem_core::P3;
use fem_geom::{distance, feature::{Action, Axis, Built, Extent, Feature, Frame, Kind, Support}, sketch::{Curve, ORIGIN, P2, Rule, Sketch}};

/// 建模工具的設定，換工具時保留。
pub(super) struct Options {
    /// 草圖平面垂直於哪個軸，以及位置。
    axis: usize,
    offset: f64,
    /// 方塊的長寬高，以及最小的角。
    size: P3,
    corner: P3,
    /// 圓柱的半徑、高度、方向，以及底面圓心。
    radius: f64,
    height: f64,
    along: usize,
    base: P3,
    /// 加料、挖除或新零件。沒有零件時一定是新零件。
    action: Choice,
    /// 要加工第幾個零件。
    target: usize,
    /// 圓角半徑與倒角大小。
    blend: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Choice {
    Join,
    Cut,
    New,
}

impl Default for Options {
    fn default() -> Self {
        Self { axis: 2, offset: 0.0, size: [100.0, 50.0, 20.0], corner: [0.0; 3], radius: 10.0, height: 50.0, along: 2, base: [0.0; 3], action: Choice::Join, target: 0, blend: 5.0 }
    }
}

impl Making {
    pub(super) fn new(feature: Feature, base: Built, editing: Option<usize>) -> Self {
        let mut made = Self { before: feature.kind.clone(), feature, base, editing, shown: None, preview: Vec::new(), problem: None };
        made.refresh();
        made
    }

    /// 設定有變時才重算預覽。
    pub(super) fn refresh(&mut self) {
        if self.shown.as_ref() == Some(&self.feature.kind) {
            return;
        }
        (self.preview, self.problem) = match self.base.preview(&self.feature.kind) {
            Ok(lines) => (lines, None),
            Err(e) => (Vec::new(), Some(e.to_string())),
        };
        self.shown = Some(self.feature.kind.clone());
    }
}

impl App {
    pub(super) fn model_panel(&mut self, ui: &mut Ui) {
        if self.making.is_some() {
            self.making_panel(ui);
            return;
        }
        match self.tool {
            Tool::Block => self.block_panel(ui),
            Tool::Cylinder => self.cylinder_panel(ui),
            Tool::Fillet | Tool::Chamfer => self.blend_panel(ui),
            _ => self.plane_choice(ui),
        }
    }

    /// 選草圖平面。
    fn plane_choice(&mut self, ui: &mut Ui) {
        let face = self.scene.support();
        if face.is_some() {
            ui.label("草圖會畫在選取的平面上");
            if ui.button("改用基準面").clicked() {
                self.scene.selection.clear();
                self.dirty = true;
            }
        } else {
            ui.label("草圖要畫在哪個平面上？");
            ui.horizontal(|ui| {
                for (axis, name) in PLANES {
                    ui.selectable_value(&mut self.options.axis, axis, name);
                }
            });
            number(ui, "平面位置", &mut self.options.offset, " mm");
            if !self.scene.parts.is_empty() {
                ui.weak("也可以在畫面上點零件的一個平面");
            }
        }
        let support = face.unwrap_or(Support::Datum { axis: self.options.axis, offset: self.options.offset });
        if primary(ui, true, "開始畫草圖").clicked() {
            self.start_sketch(support);
        }
    }

    /// 開始畫一個新特徵的草圖。
    pub(super) fn start_sketch(&mut self, support: Support) {
        let revolve = self.tool == Tool::Revolve;
        let action = self.default_action(&support);
        let kind = if revolve {
            Kind::Revolve { support, sketch: Sketch::default(), axis: Axis::Y, angle: 360.0, flip: false, action }
        } else {
            Kind::Extrude { support, sketch: Sketch::default(), extent: Extent::Blind(20.0), flip: false, action }
        };
        let feature = self.named(self.tool.name(), kind);
        self.making = Some(Making::new(feature, self.scene.built().clone(), None));
        self.edit_sketch();
    }

    /// 打開目前特徵的草圖。
    fn edit_sketch(&mut self) {
        let Some(making) = &self.making else { return };
        let Some((support, sketch)) = making.feature.kind.sketch() else { return };
        match support.frame(&making.base) {
            Ok(frame) => {
                let edges = making.base.bodies.iter().flat_map(|(_, s)| s.projected_edges(&frame)).collect();
                self.draft = Some(Draft::new(sketch.clone(), edges));
                self.message = "先選上面的工具，再在格線上點。畫好後按「完成草圖」".into();
            }
            Err(e) => self.message = e.to_string(),
        }
    }

    /// 草圖畫好了，接著設定深度或角度。
    pub(super) fn finish_sketch(&mut self) {
        let Some(draft) = &self.draft else { return };
        if let Err(why) = draft.ready() {
            self.message = why;
            return;
        }
        let sketch = draft.sketch().clone();
        let Some(making) = &mut self.making else { return };
        let first = making.feature.kind.sketch().is_some_and(|(_, s)| s.curves.is_empty());
        // 一開始的深度配合輪廓的大小。
        if first && let Kind::Extrude { extent: Extent::Blind(depth), .. } = &mut making.feature.kind {
            *depth = super::nice(0.5 * size_of(&sketch));
        }
        if let Kind::Revolve { axis, .. } = &mut making.feature.kind {
            let guide = sketch.curves.iter().find(|c| c.guide && matches!(c.curve, Curve::Line { .. })).map(|c| c.id);
            // 畫了中心線，多半就是要拿它當軸。已經選好的軸不動。
            *axis = match *axis {
                Axis::Line(id) if sketch.position(id).is_none() => guide.map_or(Axis::Y, Axis::Line),
                Axis::Y if first => guide.map_or(Axis::Y, Axis::Line),
                axis => axis,
            };
        }
        if let Some(old) = making.feature.kind.sketch_mut() {
            *old = sketch;
        }
        making.refresh();
        if self.scene.parts.is_empty() && let Some(b) = bounds(&making.preview) {
            self.camera.fit(b);
        }
        self.draft = None;
        self.dirty = true;
        self.message = "設定好之後按「完成」，藍線是會做出來的形狀".into();
    }

    /// 放棄這次畫的草圖。還沒畫完第一次的新特徵就整個取消。
    pub(super) fn cancel_sketch(&mut self) {
        let drawn = self.making.as_ref().and_then(|m| m.feature.kind.sketch()).is_some_and(|(_, s)| !s.curves.is_empty());
        if drawn {
            self.draft = None;
            self.message = "草圖維持原狀".into();
        } else {
            self.cancel_making();
        }
    }

    pub(super) fn cancel_making(&mut self) {
        self.draft = None;
        self.making = None;
        self.dirty = true;
        self.message = "已取消".into();
    }

    fn making_panel(&mut self, ui: &mut Ui) {
        let Some(making) = &mut self.making else { return };
        let editing = making.editing.is_some();
        ui.label(RichText::new(&making.feature.name).strong());
        let names: Vec<usize> = making.base.bodies.iter().map(|b| b.0).collect();
        match &mut making.feature.kind {
            Kind::Extrude { extent, flip, action, .. } => {
                action_choice(ui, action, &names, editing);
                extent_choice(ui, extent, matches!(action, Action::Cut(_)));
                if matches!(extent, Extent::Blind(_) | Extent::Through) {
                    ui.checkbox(flip, "換到另一邊");
                }
            }
            Kind::Revolve { sketch, axis, angle, flip, action, .. } => {
                action_choice(ui, action, &names, editing);
                axis_choice(ui, axis, sketch);
                ui.horizontal(|ui| {
                    let label = ui.label("角度").id;
                    ui.add(DragValue::new(angle).range(0.1..=360.0).max_decimals(4).suffix("°")).labelled_by(label);
                });
                if *angle < 360.0 {
                    ui.checkbox(flip, "換到另一邊");
                }
            }
            Kind::Fillet { radius: size, .. } | Kind::Chamfer { size, .. } => {
                number(ui, "大小", size, " mm");
                ui.weak("要換邊的話，請刪除後重做");
            }
        }
        making.refresh();
        if let Some(why) = &making.problem {
            ui.label(RichText::new(why).color(theme::WARN));
        }
        if making.feature.kind.sketch().is_some() && ui.button("修改草圖").clicked() {
            self.edit_sketch();
        }
    }

    /// 完成與取消，固定在面板最下面。
    pub(super) fn making_footer(&mut self, ui: &mut Ui) {
        let Some(making) = &self.making else { return };
        let ready = making.problem.is_none();
        let (done, cancel) = footer(ui, |ui| (primary(ui, ready, "完成").clicked(), ui.button("取消").clicked()));
        if done {
            self.commit();
        } else if cancel {
            self.cancel_making();
        }
    }

    /// 把正在做的特徵放進清單，重做整個模型。
    fn commit(&mut self) {
        let Some(making) = &self.making else { return };
        let mut features = self.scene.features().to_vec();
        let done = match making.editing {
            Some(i) => {
                features[i] = making.feature.clone();
                "已修改"
            }
            None => {
                features.push(making.feature.clone());
                "已加上"
            }
        };
        let done = format!("{done}「{}」", making.feature.name);
        self.change_features(features, done);
    }

    /// 換成新的特徵清單。做不出來時維持原狀，正在改的設定也留著。
    fn change_features(&mut self, features: Vec<Feature>, done: String) -> bool {
        let old = self.scene.snapshot();
        let seeded = !self.seeds.edges.is_empty();
        match self.scene.set_features(features) {
            Ok(lost) => {
                self.making = None;
                let before = self.study.conditions.len();
                self.carry_conditions(&old);
                self.geometry_changed();
                if old.parts.is_empty() && let Some(b) = self.scene.bounds() {
                    self.camera.fit(b);
                    self.offset = super::middle(b, self.axis);
                    self.seeds.size = super::nice(self.scene.diagonal() / 40.0);
                    if self.name.is_empty() {
                        self.name = "新零件".into();
                    }
                }
                self.message = done;
                if lost > 0 {
                    self.message += &format!("。有 {lost} 個切割對不上新的形狀，已拿掉");
                }
                let gone = before - self.study.conditions.len();
                if gone > 0 {
                    self.message += &format!("。有 {gone} 個拘束或載重的面不見了，已拿掉");
                }
                if seeded {
                    self.message += "。指定的邊份數已清除，請重新設定";
                }
                true
            }
            Err(e) => {
                self.message = format!("{e}。模型維持原狀");
                false
            }
        }
    }

    fn block_panel(&mut self, ui: &mut Ui) {
        for (name, value) in ["長（X）", "寬（Y）", "高（Z）"].into_iter().zip(&mut self.options.size) {
            number(ui, name, value, " mm");
        }
        ui.label("最小的角放在");
        for (name, value) in ["X", "Y", "Z"].into_iter().zip(&mut self.options.corner) {
            number(ui, name, value, " mm");
        }
        let action = self.shape_action(ui);
        let ready = self.options.size.iter().all(|&c| c > 0.0);
        if primary(ui, ready, "建立方塊").on_disabled_hover_text("長寬高都要大於 0").clicked() {
            let kind = block(self.options.size, self.options.corner, action);
            self.add_feature(kind);
        }
    }

    fn cylinder_panel(&mut self, ui: &mut Ui) {
        number(ui, "半徑", &mut self.options.radius, " mm");
        number(ui, "高度", &mut self.options.height, " mm");
        ui.horizontal(|ui| {
            ui.label("方向");
            for (axis, name) in ["沿 X", "沿 Y", "沿 Z"].into_iter().enumerate() {
                ui.selectable_value(&mut self.options.along, axis, name);
            }
        });
        ui.label("底面圓心放在");
        for (name, value) in ["X", "Y", "Z"].into_iter().zip(&mut self.options.base) {
            number(ui, name, value, " mm");
        }
        let action = self.shape_action(ui);
        let o = &self.options;
        if primary(ui, o.radius > 0.0 && o.height > 0.0, "建立圓柱").on_disabled_hover_text("半徑和高度都要大於 0").clicked() {
            let kind = cylinder(o.radius, o.height, o.along, o.base, action);
            self.add_feature(kind);
        }
    }

    /// 方塊與圓柱要加到零件、從零件挖掉，還是做成新零件。
    fn shape_action(&mut self, ui: &mut Ui) -> Action {
        let names: Vec<usize> = self.scene.built().bodies.iter().map(|b| b.0).collect();
        let mut action = self.action();
        action_choice(ui, &mut action, &names, false);
        self.remember(action);
        action
    }

    /// 目前選的做法。
    fn action(&self) -> Action {
        let bodies = &self.scene.built().bodies;
        let Some(target) = bodies.get(self.options.target).or(bodies.first()).map(|b| b.0) else { return Action::New(0) };
        match self.options.action {
            Choice::Join => Action::Join(target),
            Choice::Cut => Action::Cut(target),
            Choice::New => Action::New(next_body(self.scene.built())),
        }
    }

    fn remember(&mut self, action: Action) {
        let bodies = &self.scene.built().bodies;
        if bodies.is_empty() {
            return;
        }
        self.options.action = match action {
            Action::Join(_) => Choice::Join,
            Action::Cut(_) => Choice::Cut,
            Action::New(_) => Choice::New,
        };
        if let Some(i) = bodies.iter().position(|b| b.0 == action.body()) {
            self.options.target = i;
        }
    }

    /// 新的草圖預設加到它所在的零件。
    fn default_action(&self, support: &Support) -> Action {
        if self.scene.parts.is_empty() {
            return Action::New(0);
        }
        match (support, self.scene.selection.first()) {
            (Support::Face { .. }, Some(s)) => Action::Join(self.scene.body_id(s.id.0)),
            _ => Action::Join(self.scene.built().bodies[0].0),
        }
    }

    fn blend_panel(&mut self, ui: &mut Ui) {
        let Pick::Edge(edges) = &self.pick else { return };
        let n = edges.len();
        ui.label(if n == 0 { "還沒選邊。在畫面上點選，⌘ 或 Ctrl 可選多條".into() } else { format!("已選 {n} 條邊") });
        let fillet = self.tool == Tool::Fillet;
        number(ui, if fillet { "半徑" } else { "切掉的長度" }, &mut self.options.blend, " mm");
        let ready = n > 0 && self.options.blend > 0.0;
        let made = primary(ui, ready, if fillet { "加上圓角" } else { "加上倒角" }).on_disabled_hover_text("先在畫面上點邊").clicked();
        if made && let Pick::Edge(edges) = &self.pick {
            let edges = edges.iter().map(|&e| self.scene.edge_anchor(e)).collect();
            let size = self.options.blend;
            self.add_feature(if fillet { Kind::Fillet { edges, radius: size } } else { Kind::Chamfer { edges, size } });
        }
    }

    fn add_feature(&mut self, kind: Kind) {
        let feature = self.named(self.tool.name(), kind);
        let done = format!("已加上「{}」", feature.name);
        let mut features = self.scene.features().to_vec();
        features.push(feature);
        self.change_features(features, done);
    }

    /// 給新特徵沒用過的編號與名稱。
    fn named(&self, base: &str, kind: Kind) -> Feature {
        let all = self.scene.features();
        let id = all.iter().map(|f| f.id + 1).max().unwrap_or(0);
        let name = (1..).map(|n| format!("{base} {n}")).find(|n| all.iter().all(|f| f.name != *n)).unwrap_or_default();
        Feature { id, name, kind }
    }

    /// 修改第 `i` 個特徵。
    pub(super) fn edit_feature(&mut self, i: usize) {
        let feature = self.scene.features()[i].clone();
        match self.scene.before(i) {
            Ok(base) => {
                self.open_tool(match feature.kind {
                    Kind::Extrude { .. } => Tool::Extrude,
                    Kind::Revolve { .. } => Tool::Revolve,
                    Kind::Fillet { .. } => Tool::Fillet,
                    Kind::Chamfer { .. } => Tool::Chamfer,
                });
                self.pick = Pick::Face;
                self.message = format!("正在修改「{}」", feature.name);
                self.making = Some(Making::new(feature, base, Some(i)));
            }
            Err(e) => self.message = e.to_string(),
        }
    }

    pub(super) fn delete_feature(&mut self, i: usize) {
        let mut features = self.scene.features().to_vec();
        let gone = features.remove(i);
        if !self.change_features(features, format!("已刪除「{}」，可以復原", gone.name)) {
            self.message = format!("不能刪除「{}」，後面的步驟還要用到它：{}", gone.name, self.message);
        }
    }

    /// 模型樹上的特徵，點一下就能修改。
    pub(super) fn feature_rows(&mut self, ui: &mut Ui) {
        let (mut edit, mut delete) = (None, None);
        let editing = self.making.as_ref().and_then(|m| m.editing);
        ui.indent("features", |ui| for (i, f) in self.scene.features().iter().enumerate() {
            ui.horizontal(|ui| {
                if ui.small_button("刪除").on_hover_text("刪除這一步，後面的會重做").clicked() {
                    delete = Some(i);
                }
                let mut text = RichText::new(format!("{}{}", f.name, summary(&f.kind)));
                if editing == Some(i) {
                    text = text.strong();
                }
                if ui.add(Label::new(text).truncate().sense(Sense::click())).on_hover_text("點一下修改尺寸或草圖").clicked() {
                    edit = Some(i);
                }
            });
        });
        if let Some(i) = edit {
            self.edit_feature(i);
        } else if let Some(i) = delete {
            self.delete_feature(i);
        }
    }

    /// 草圖平面的位置，選平面時畫出來。
    pub(super) fn paint_support(&self, painter: &Painter, to_screen: &impl Fn(P3) -> Pos2) {
        if self.making.is_some() || !matches!(self.tool, Tool::Extrude | Tool::Revolve) || !self.scene.selection.is_empty() {
            return;
        }
        let frame = Frame::datum(self.options.axis, self.options.offset);
        let [lo, hi] = self.scene.bounds().unwrap_or([[-50.0; 3], [50.0; 3]]);
        let corners = (0..8).map(|c| frame.flatten(std::array::from_fn(|i| if c >> i & 1 == 0 { lo[i] } else { hi[i] })).0);
        let [a, b] = corners.fold([[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]], |[a, b], p| [std::array::from_fn(|i| a[i].min(p[i])), std::array::from_fn(|i| b[i].max(p[i]))]);
        let margin = 0.04 * distance(lo, hi);
        let corner = |u: f64, v: f64| to_screen(frame.lift([u, v], 0.0));
        let points = vec![corner(a[0] - margin, a[1] - margin), corner(b[0] + margin, a[1] - margin), corner(b[0] + margin, b[1] + margin), corner(a[0] - margin, b[1] + margin)];
        painter.add(eframe::egui::Shape::convex_polygon(points, Color32::from_rgba_unmultiplied(24, 98, 188, 26), (1.5, theme::ACCENT)));
        // 草圖的水平軸與垂直軸，顏色和畫布上的相同。
        for (end, color) in [([b[0].max(margin), 0.0], Color32::from_rgb(205, 80, 70)), ([0.0, b[1].max(margin)], Color32::from_rgb(60, 150, 80))] {
            painter.line_segment([corner(0.0, 0.0), corner(end[0], end[1])], (2.0, color));
        }
    }

    /// 正在做的特徵會掃過的範圍。
    pub(super) fn paint_making(&self, painter: &Painter, to_screen: &impl Fn(P3) -> Pos2) {
        for line in self.making.iter().flat_map(|m| &m.preview) {
            painter.line(line.iter().map(|&p| to_screen(p)).collect(), (2.0, theme::ACCENT));
        }
    }
}

/// 三個基準面，依照看到的方向命名。
const PLANES: [(usize, &str); 3] = [(2, "XY（上視）"), (1, "XZ（前視）"), (0, "YZ（右視）")];

fn next_body(built: &Built) -> usize {
    built.bodies.iter().map(|b| b.0 + 1).max().unwrap_or(0)
}

/// 固定在面板最下面的一列，設定太長要捲動時也看得到。
pub(super) fn footer<T>(ui: &mut Ui, show: impl FnOnce(&mut Ui) -> T) -> T {
    Panel::bottom("footer").show(ui, |ui| ui.horizontal(show).inner).inner
}

/// 主要的按鈕，用強調色。
pub(super) fn primary(ui: &mut Ui, ready: bool, text: &str) -> eframe::egui::Response {
    let button = if ready { Button::new(RichText::new(text).color(Color32::WHITE)).fill(theme::ACCENT) } else { Button::new(text) };
    ui.add_enabled(ready, button)
}

/// 有名稱的數字欄。
fn number(ui: &mut Ui, name: &str, value: &mut f64, unit: &str) {
    ui.horizontal(|ui| {
        let label = ui.label(name).id;
        ui.add(DragValue::new(value).speed(0.5).max_decimals(4).suffix(unit)).labelled_by(label);
    });
}

/// `bodies` 是可以加工的零件編號。已經做好的新零件不能改成別的，後面的步驟可能要用到它。
fn action_choice(ui: &mut Ui, action: &mut Action, bodies: &[usize], editing: bool) {
    if bodies.is_empty() || editing && matches!(action, Action::New(_)) {
        return;
    }
    let target = if bodies.contains(&action.body()) { action.body() } else { bodies[0] };
    let new = bodies.iter().max().map_or(0, |b| b + 1);
    ui.horizontal(|ui| {
        for (choice, name) in [(Action::Join(target), "加到零件"), (Action::Cut(target), "挖掉"), (Action::New(new), "新零件")] {
            if editing && matches!(choice, Action::New(_)) {
                continue;
            }
            if ui.selectable_label(std::mem::discriminant(action) == std::mem::discriminant(&choice), name).clicked() {
                *action = choice;
            }
        }
    });
    if let (Action::Join(id) | Action::Cut(id), true) = (action, bodies.len() > 1) {
        let name = |id: usize| format!("第 {} 個", bodies.iter().position(|&b| b == id).unwrap_or(0) + 1);
        ComboBox::from_label("零件").selected_text(name(*id)).show_ui(ui, |ui| {
            for &b in bodies {
                ui.selectable_value(id, b, name(b));
            }
        });
    }
}

fn extent_choice(ui: &mut Ui, extent: &mut Extent, cut: bool) {
    let depth = match *extent {
        Extent::Blind(d) | Extent::Middle(d) => d,
        _ => 20.0,
    };
    if !cut && matches!(extent, Extent::Through | Extent::ThroughBoth) {
        *extent = Extent::Blind(depth);
    }
    let choices = [(Extent::Blind(depth), "往一邊"), (Extent::Middle(depth), "兩邊各一半"), (Extent::Through, "貫穿"), (Extent::ThroughBoth, "兩邊都貫穿")];
    for (choice, name) in choices.into_iter().take(if cut { 4 } else { 2 }) {
        if ui.radio(std::mem::discriminant(extent) == std::mem::discriminant(&choice), name).clicked() {
            *extent = choice;
        }
    }
    if let Extent::Blind(d) | Extent::Middle(d) = extent {
        number(ui, "深度", d, " mm");
    }
}

fn axis_choice(ui: &mut Ui, axis: &mut Axis, sketch: &Sketch) {
    let lines: Vec<(usize, bool)> = sketch.curves.iter().filter(|c| matches!(c.curve, Curve::Line { .. })).map(|c| (c.id, c.guide)).collect();
    let name = |a: Axis| match a {
        Axis::X => "草圖的水平軸".into(),
        Axis::Y => "草圖的垂直軸".into(),
        Axis::Line(id) if lines.contains(&(id, true)) => format!("中心線 {}", id + 1),
        Axis::Line(id) => format!("線 {}", id + 1),
    };
    ComboBox::from_label("旋轉軸").selected_text(name(*axis)).show_ui(ui, |ui| {
        for a in [Axis::X, Axis::Y].into_iter().chain(lines.iter().map(|l| Axis::Line(l.0))) {
            ui.selectable_value(axis, a, name(a));
        }
    });
}

/// 模型樹上，名稱後面的主要尺寸。
fn summary(kind: &Kind) -> String {
    let what = |a: &Action| if matches!(a, Action::Cut(_)) { "，挖除" } else { "" };
    match kind {
        Kind::Extrude { extent: Extent::Blind(d) | Extent::Middle(d), action, .. } => format!("：{} mm{}", tidy(*d), what(action)),
        Kind::Extrude { .. } => "：貫穿".into(),
        Kind::Revolve { angle, action, .. } => format!("：{}°{}", tidy(*angle), what(action)),
        Kind::Fillet { radius, edges } => format!("：半徑 {} mm，{} 條邊", tidy(*radius), edges.len()),
        Kind::Chamfer { size, edges } => format!("：{} mm，{} 條邊", tidy(*size), edges.len()),
    }
}

/// 去掉多餘的小數。
pub(super) fn tidy(x: f64) -> f64 {
    let y = (x * 1e4).round() / 1e4;
    if y == 0.0 { 0.0 } else { y }
}

/// 兩邊有尺寸的長方形，左下角離原點的距離也有尺寸，所以之後可以從草圖修改。
fn dimensioned_rectangle([u, v]: P2, w: f64, h: f64) -> Sketch {
    let mut s = Sketch::default();
    let p = if [u, v] == [0.0; 2] { ORIGIN } else { s.add_point([u, v]) };
    let q = s.add_point([u + w, v + h]);
    let lines = s.add_rectangle(p, q);
    s.rules.extend([Rule::Length { line: lines[0], value: w }, Rule::Length { line: lines[1], value: h }]);
    place(&mut s, p);
    s
}

/// 用尺寸固定一點離原點多遠。
fn place(s: &mut Sketch, p: usize) {
    if p == ORIGIN {
        return;
    }
    let [u, v] = s.points[p];
    // 距離是 0 的方向不能用尺寸，改用水平或垂直的中心線對齊會多出線條，所以整點固定。
    if u == 0.0 || v == 0.0 {
        s.rules.push(Rule::Fix { p });
    } else {
        s.rules.extend([Rule::DistanceX { p: ORIGIN, q: p, value: u.abs() }, Rule::DistanceY { p: ORIGIN, q: p, value: v.abs() }]);
    }
}

fn block(size: P3, corner: P3, action: Action) -> Kind {
    let sketch = dimensioned_rectangle([corner[0], corner[1]], size[0], size[1]);
    upward(2, corner[2], sketch, size[2], action)
}

fn cylinder(radius: f64, height: f64, axis: usize, base: P3, action: Action) -> Kind {
    let (at, _) = Frame::datum(axis, base[axis]).flatten(base);
    let mut s = Sketch::default();
    let center = if at == [0.0; 2] { ORIGIN } else { s.add_point(at) };
    let curve = s.add(Curve::Circle { center, radius });
    s.rules.push(Rule::Radius { curve, value: radius });
    place(&mut s, center);
    upward(axis, base[axis], s, height, action)
}

/// 從基準面往軸的正方向拉伸，不管是加料還是挖除。
fn upward(axis: usize, offset: f64, sketch: Sketch, depth: f64, action: Action) -> Kind {
    let backwards = Frame::datum(axis, offset).normal()[axis] < 0.0;
    let flip = backwards != matches!(action, Action::Cut(_));
    Kind::Extrude { support: Support::Datum { axis, offset }, sketch, extent: Extent::Blind(depth), flip, action }
}

/// 草圖的長與寬比較大的那個。
fn size_of(sketch: &Sketch) -> f64 {
    let points: Vec<P2> = (0..sketch.curves.len()).filter(|&c| !sketch.curves[c].guide).flat_map(|c| sketch.curve_samples(c)).collect();
    let range = |i: usize| points.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max) - points.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min);
    range(0).max(range(1))
}

fn bounds(lines: &[Vec<P3>]) -> Option<[P3; 2]> {
    let mut all = lines.iter().flatten();
    let first = *all.next()?;
    let b = all.fold([first; 2], |[lo, hi], p| [std::array::from_fn(|i| lo[i].min(p[i])), std::array::from_fn(|i| hi[i].max(p[i]))]);
    (distance(b[0], b[1]) > 0.0).then_some(b)
}

#[cfg(test)]
mod tests {
    use super::super::tests::{TOP, beam, loaded, only, select};
    use super::*;
    use crate::{scene::Cut, study::{Condition, Kind as Load}, testing::{click, face, painted, panel, window}};
    use eframe::egui::pos2;
    use egui_kittest::kittest::Queryable;
    use fem_geom::feature::Anchor;

    const FLOOR: Support = Support::Datum { axis: 2, offset: 0.0 };

    fn volume(a: &App) -> f64 {
        a.scene.parts.iter().map(|p| p.volume).sum()
    }

    /// 100×50×20 的方塊。
    fn made() -> App {
        let mut a = window().into_state();
        a.open_tool(Tool::Block);
        a.add_feature(block([100.0, 50.0, 20.0], [0.0; 3], Action::New(0)));
        assert_eq!(a.scene.parts.len(), 1, "{}", a.message);
        a
    }

    /// 開始畫，並直接放進一個長方形。
    fn sketched(a: &mut App, tool: Tool, support: Support, sketch: Sketch) {
        a.open_tool(tool);
        a.start_sketch(support);
        a.draft = Some(Draft::new(sketch, Vec::new()));
        a.finish_sketch();
    }

    #[test]
    fn block_and_cylinder_have_the_right_size_and_place() {
        for corner in [[0.0; 3], [5.0, -7.0, 3.0], [0.0, 4.0, -9.0]] {
            let mut a = window().into_state();
            a.add_feature(block([10.0, 20.0, 30.0], corner, Action::New(0)));
            let [lo, hi] = a.scene.bounds().unwrap();
            assert!(distance(lo, corner) < 1e-6 && distance(hi, [corner[0] + 10.0, corner[1] + 20.0, corner[2] + 30.0]) < 1e-6, "{lo:?} {hi:?}");
        }
        for axis in 0..3 {
            let base = [1.0, 2.0, 3.0];
            let mut a = window().into_state();
            a.add_feature(cylinder(4.0, 10.0, axis, base, Action::New(0)));
            let [lo, hi] = a.scene.bounds().unwrap();
            for i in 0..3 {
                let want = if i == axis { [base[i], base[i] + 10.0] } else { [base[i] - 4.0, base[i] + 4.0] };
                assert!((lo[i] - want[0]).abs() < 1e-3 && (hi[i] - want[1]).abs() < 1e-3, "軸 {axis}：{lo:?} {hi:?}");
            }
        }
    }

    /// 挖除時預設方向相反，但方塊與圓柱一律往正方向。
    #[test]
    fn upward_goes_up_for_cuts_too() {
        let mut a = made();
        a.add_feature(cylinder(5.0, 10.0, 2, [50.0, 25.0, 0.0], Action::Cut(0)));
        let hole = 250.0 * std::f64::consts::PI;
        assert!((volume(&a) - (100_000.0 - hole)).abs() < 1e-3, "{}", a.message);
        for (axis, flip) in [(0, false), (1, true), (2, false)] {
            assert!(matches!(upward(axis, 0.0, Sketch::default(), 1.0, Action::New(0)), Kind::Extrude { flip: f, .. } if f == flip));
        }
    }

    #[test]
    fn sketches_are_dimensioned() {
        let s = dimensioned_rectangle([3.0, 4.0], 10.0, 5.0);
        assert_eq!(s.rules.iter().filter_map(Rule::value).collect::<Vec<_>>(), [10.0, 5.0, 3.0, 4.0]);
        assert_eq!(s.clone().solve().unwrap().left, 0);
        assert_eq!(size_of(&s), 10.0);
        let mut s = Sketch::default();
        let p = s.add_point([0.0, 2.0]);
        place(&mut s, ORIGIN);
        assert!(s.rules.is_empty());
        place(&mut s, p);
        assert_eq!(s.rules, [Rule::Fix { p }]);
    }

    #[test]
    fn making_previews_and_reports_problems() {
        let kind = |d: f64| Kind::Extrude { support: FLOOR, sketch: dimensioned_rectangle([0.0; 2], 10.0, 5.0), extent: Extent::Blind(d), flip: false, action: Action::New(0) };
        let mut m = Making::new(Feature { id: 0, name: "a".into(), kind: kind(7.0) }, Built::default(), None);
        assert!(m.problem.is_none());
        let [lo, hi] = bounds(&m.preview).unwrap();
        assert!(distance(lo, [0.0; 3]) < 1e-9 && distance(hi, [10.0, 5.0, 7.0]) < 1e-9);
        m.feature.kind = kind(0.0);
        m.refresh();
        assert!(m.problem.as_ref().unwrap().contains("大於 0") && m.preview.is_empty());
        assert!(bounds(&[]).is_none());
    }

    #[test]
    fn plane_choice_starts_a_sketch() {
        let mut h = only(window().into_state(), |ui, a| a.model_panel(ui));
        h.state_mut().open_tool(Tool::Extrude);
        h.run();
        click(&mut h, "XZ（前視）");
        click(&mut h, "開始畫草圖");
        let m = h.state().making.as_ref().unwrap();
        assert!(matches!(m.feature.kind, Kind::Extrude { support: Support::Datum { axis: 1, offset: 0.0 }, action: Action::New(0), .. }));
        assert!(h.state().draft.is_some() && m.feature.name == "拉伸 1");
        // 選了面就畫在面上，也可以改回基準面。
        let mut a = beam().into_state();
        a.open_tool(Tool::Extrude);
        select(&mut a, TOP);
        let mut h = only(a, |ui, a| a.plane_choice(ui));
        h.get_by_label("草圖會畫在選取的平面上");
        click(&mut h, "改用基準面");
        h.get_by_label("草圖要畫在哪個平面上？");
    }

    #[test]
    fn a_sketch_on_a_face_joins_that_part() {
        let mut a = made();
        select(&mut a, [30.0, 20.0, 20.0]);
        let support = a.scene.support().unwrap();
        sketched(&mut a, Tool::Extrude, support, dimensioned_rectangle([10.0, 10.0], 20.0, 10.0));
        assert_eq!(a.making.as_ref().unwrap().feature.kind.action(), Some(Action::Join(0)));
        assert!(matches!(a.making.as_ref().unwrap().feature.kind, Kind::Extrude { extent: Extent::Blind(10.0), .. }), "深度配合輪廓大小");
        a.commit();
        assert!((volume(&a) - 102_000.0).abs() < 1e-3, "{}", a.message);
        assert_eq!(a.message, "已加上「拉伸 1」");
    }

    #[test]
    fn finish_sketch_takes_the_centre_line_as_axis() {
        let mut a = window().into_state();
        let mut s = dimensioned_rectangle([10.0, 5.0], 5.0, 5.0);
        let p = s.add_point([40.0, 0.0]);
        let line = s.add(Curve::Line { a: ORIGIN, b: p });
        s.curves[line].guide = true;
        sketched(&mut a, Tool::Revolve, FLOOR, s);
        assert!(matches!(a.making.as_ref().unwrap().feature.kind, Kind::Revolve { axis: Axis::Line(4), .. }));
        a.commit();
        assert!((volume(&a) - std::f64::consts::PI * 75.0 * 5.0).abs() < 1e-3, "{}", a.message);
        // 沒封閉就留在草圖。
        let mut a = window().into_state();
        a.open_tool(Tool::Extrude);
        a.start_sketch(FLOOR);
        a.finish_sketch();
        assert!(a.draft.is_some() && a.message.contains("還沒畫"));
    }

    #[test]
    fn cancelling_keeps_what_was_there() {
        let mut a = made();
        let before = volume(&a);
        a.edit_feature(0);
        a.edit_sketch();
        assert!(a.draft.is_some());
        a.cancel_sketch();
        assert!(a.draft.is_none() && a.making.is_some(), "回到尺寸設定");
        a.cancel_making();
        assert!(a.making.is_none() && volume(&a) == before);
        a.start_sketch(FLOOR);
        a.cancel_sketch();
        assert!(a.making.is_none(), "還沒畫過就整個取消");
    }

    #[test]
    fn making_panel_changes_the_settings() {
        let mut a = made();
        sketched(&mut a, Tool::Extrude, Support::Datum { axis: 2, offset: 20.0 }, dimensioned_rectangle([10.0, 10.0], 20.0, 10.0));
        let mut h = only(a, |ui, a| { a.model_panel(ui); a.making_footer(ui) });
        click(&mut h, "挖掉");
        click(&mut h, "貫穿");
        assert!(matches!(h.state().making.as_ref().unwrap().feature.kind, Kind::Extrude { extent: Extent::Through, action: Action::Cut(0), .. }));
        click(&mut h, "加到零件");
        assert!(matches!(h.state().making.as_ref().unwrap().feature.kind, Kind::Extrude { extent: Extent::Blind(_), action: Action::Join(0), .. }), "加料不能貫穿");
        click(&mut h, "換到另一邊");
        click(&mut h, "挖掉");
        h.get_by_label("修改草圖");
        click(&mut h, "取消");
        assert!(h.state().making.is_none());
    }

    #[test]
    fn commit_failure_keeps_the_settings() {
        let mut a = made();
        // 在零件外面挖，挖不到東西。
        sketched(&mut a, Tool::Extrude, FLOOR, dimensioned_rectangle([500.0, 500.0], 20.0, 10.0));
        a.making.as_mut().unwrap().feature.kind = match a.making.as_ref().unwrap().feature.kind.clone() {
            Kind::Extrude { support, sketch, extent, flip, .. } => Kind::Extrude { support, sketch, extent, flip, action: Action::Cut(0) },
            k => k,
        };
        a.commit();
        assert!(a.making.is_some() && a.scene.features().len() == 1 && a.message.contains("沒有挖到材料") && a.message.ends_with("模型維持原狀"));
    }

    /// 改尺寸後，載重要跟著原本的面走，切割也要留著。
    #[test]
    fn editing_carries_loads_and_cuts() {
        let mut a = made();
        a.scene.cut(Cut::Plane { origin: [50.0, 0.0, 0.0], normal: [1.0, 0.0, 0.0] }).unwrap();
        a.study.conditions = vec![Condition { kind: Load::Pressure(1.0), faces: vec![face(&a.scene, [100.0, 25.0, 10.0])] }];
        a.seeds.edges.insert((0, 0), 3);
        a.edit_feature(0);
        assert_eq!(a.message, "正在修改「方塊 1」");
        if let Some(s) = a.making.as_mut().unwrap().feature.kind.sketch_mut() {
            s.set_value(4, 160.0).unwrap();
        }
        a.commit();
        assert_eq!((a.scene.parts.len(), a.scene.features().len()), (2, 1), "{}", a.message);
        assert!((volume(&a) - 160_000.0).abs() < 1e-3);
        assert_eq!(a.study.conditions[0].faces, [face(&a.scene, [160.0, 25.0, 10.0])]);
        assert!(a.message.contains("邊份數已清除"));
        a.undo();
        assert_eq!(a.study.conditions[0].faces, [face(&a.scene, [100.0, 25.0, 10.0])]);
    }

    #[test]
    fn change_features_reports_lost_loads() {
        let mut a = made();
        a.add_feature(cylinder(5.0, 30.0, 2, [50.0, 25.0, 0.0], Action::Join(0)));
        a.study.conditions = vec![Condition { kind: Load::Pressure(1.0), faces: vec![face(&a.scene, [50.0, 25.0, 30.0])] }];
        a.delete_feature(1);
        assert!(a.study.conditions.is_empty() && a.message.contains("已刪除「方塊 2」，可以復原") && a.message.contains("1 個拘束或載重"), "{}", a.message);
        a.delete_feature(0);
        assert!(a.scene.parts.is_empty(), "{}", a.message);
        a.undo();
        assert_eq!(a.scene.parts.len(), 1);
    }

    #[test]
    fn delete_feature_refuses_when_others_need_it() {
        let mut a = made();
        a.add_feature(cylinder(5.0, 30.0, 2, [50.0, 25.0, 0.0], Action::Join(0)));
        a.delete_feature(0);
        assert!(a.message.starts_with("不能刪除「方塊 1」") && a.scene.features().len() == 2, "{}", a.message);
    }

    #[test]
    fn block_panel_builds_and_remembers_the_action() {
        let mut h = only(window().into_state(), |ui, a| a.model_panel(ui));
        h.state_mut().open_tool(Tool::Block);
        h.run();
        assert!(h.query_by_label("挖掉").is_none(), "沒有零件可以挖");
        click(&mut h, "建立方塊");
        assert!((volume(h.state()) - 100_000.0).abs() < 1e-3);
        click(&mut h, "新零件");
        h.state_mut().options.corner = [0.0, 0.0, 100.0];
        h.run();
        click(&mut h, "建立方塊");
        assert_eq!((h.state().scene.parts.len(), h.state().options.action), (2, Choice::New));
        h.state_mut().options.size[0] = 0.0;
        h.run();
        click(&mut h, "建立方塊");
        assert_eq!(h.state().scene.features().len(), 2, "長度 0 不能按");
    }

    #[test]
    fn cylinder_panel_drills_a_hole() {
        let mut a = made();
        a.open_tool(Tool::Cylinder);
        a.options.base = [50.0, 25.0, 0.0];
        let mut h = only(a, |ui, a| a.cylinder_panel(ui));
        click(&mut h, "沿 Z");
        click(&mut h, "挖掉");
        click(&mut h, "建立圓柱");
        assert!((volume(h.state()) - (100_000.0 - 2000.0 * std::f64::consts::PI)).abs() < 1e-3, "{}", h.state().message);
    }

    #[test]
    fn action_falls_back_to_a_part_that_exists() {
        let mut a = window().into_state();
        assert_eq!((a.action(), a.default_action(&FLOOR)), (Action::New(0), Action::New(0)));
        a.remember(Action::Cut(5));
        assert_eq!(a.options.action, Choice::Join, "沒有零件時不記");
        let mut a = made();
        a.options.target = 9;
        a.remember(Action::Cut(9));
        assert_eq!((a.action(), a.default_action(&FLOOR), next_body(a.scene.built())), (Action::Cut(0), Action::Join(0), 1));
        let mut h = only(a, |ui, a| { a.shape_action(ui); });
        click(&mut h, "新零件");
        assert_eq!(h.state().action(), Action::New(1));
    }

    #[test]
    fn action_choice_lists_parts() {
        let mut h = panel([400.0, 200.0], |ui, (action, editing): &mut (Action, bool)| action_choice(ui, action, &[0, 3], *editing), (Action::Join(3), false));
        h.run();
        assert_eq!(h.get_by_label("零件").value().as_deref(), Some("第 2 個"));
        click(&mut h, "新零件");
        assert_eq!(h.state().0, Action::New(4));
        h.state_mut().1 = true;
        h.run();
        assert!(h.query_by_label("挖掉").is_none(), "已經做好的新零件不能改");
    }

    #[test]
    fn extent_and_axis_choices() {
        let mut h = panel([400.0, 300.0], |ui, (extent, cut): &mut (Extent, bool)| extent_choice(ui, extent, *cut), (Extent::Blind(7.0), true));
        h.run();
        click(&mut h, "兩邊各一半");
        assert_eq!(h.state().0, Extent::Middle(7.0));
        click(&mut h, "兩邊都貫穿");
        assert_eq!(h.state().0, Extent::ThroughBoth);
        h.state_mut().1 = false;
        h.run();
        assert!(h.state().0 == Extent::Blind(20.0) && h.query_by_label("貫穿").is_none());
        let sketch = dimensioned_rectangle([1.0, 1.0], 2.0, 2.0);
        let mut h = panel([400.0, 300.0], move |ui, axis: &mut Axis| axis_choice(ui, axis, &sketch), Axis::Y);
        h.run();
        h.get_by_label_contains("旋轉軸").click();
        h.run();
        click(&mut h, "線 2");
        assert_eq!(*h.state(), Axis::Line(1));
    }

    #[test]
    fn blend_panel_rounds_the_chosen_edge() {
        for (tool, button, cut) in [(Tool::Fillet, "加上圓角", 1.0 - std::f64::consts::FRAC_PI_4), (Tool::Chamfer, "加上倒角", 0.5)] {
            let mut a = made();
            a.open_tool(tool);
            let mut h = only(a, |ui, a| a.model_panel(ui));
            h.get_by_label_contains("還沒選邊");
            let edge = h.state().scene.edge_at([100.0, 50.0, 10.0]).unwrap();
            h.state_mut().pick = Pick::Edge(vec![edge]);
            h.run();
            click(&mut h, button);
            assert!((volume(h.state()) - (100_000.0 - cut * 25.0 * 20.0)).abs() < 1e-3, "{}", h.state().message);
            assert!(matches!(&h.state().scene.features()[1].kind, Kind::Fillet { edges, .. } | Kind::Chamfer { edges, .. } if matches!(edges[0], Anchor::Side { .. })));
            // 之後可以改大小。
            h.state_mut().edit_feature(1);
            h.run();
            h.get_by_label_contains("要換邊的話");
            assert_eq!(h.state().tool, tool);
        }
    }

    #[test]
    fn named_avoids_used_names() {
        let mut a = made();
        a.add_feature(block([10.0; 3], [0.0, 0.0, 20.0], Action::Join(0)));
        a.delete_feature(0);
        let kind = block([1.0; 3], [0.0; 3], Action::Join(0));
        let f = a.named("方塊", kind);
        assert_eq!((f.id, f.name.as_str()), (2, "方塊 3"));
    }

    #[test]
    fn feature_rows_edit_and_delete() {
        let mut h = only(made(), |ui, a| a.feature_rows(ui));
        click(&mut h, "方塊 1：20 mm");
        assert_eq!(h.state().making.as_ref().unwrap().editing, Some(0));
        h.state_mut().cancel_making();
        h.run();
        click(&mut h, "刪除");
        assert!(h.state().scene.features().is_empty());
    }

    #[test]
    fn summaries_show_the_main_size() {
        let (support, sketch, flip) = (FLOOR, Sketch::default(), false);
        let extrude = |extent, action| summary(&Kind::Extrude { support, sketch: Sketch::default(), extent, flip, action });
        assert_eq!(extrude(Extent::Blind(5.0), Action::New(0)), "：5 mm");
        assert_eq!(extrude(Extent::Middle(5.5), Action::Cut(0)), "：5.5 mm，挖除");
        assert_eq!(extrude(Extent::Through, Action::Cut(0)), "：貫穿");
        assert_eq!(summary(&Kind::Revolve { support, sketch, axis: Axis::X, angle: 90.0, flip, action: Action::Join(0) }), "：90°");
        assert_eq!(summary(&Kind::Fillet { edges: vec![Anchor::Fixed([0.0; 3])], radius: 2.0 }), "：半徑 2 mm，1 條邊");
        assert_eq!(summary(&Kind::Chamfer { edges: vec![], size: 2.0 }), "：2 mm，0 條邊");
        assert_eq!([tidy(0.1 + 0.2), tidy(-1e-9)], [0.3, 0.0]);
    }

    #[test]
    fn small_widgets_work() {
        let mut h = panel([300.0, 200.0], |ui, n: &mut (usize, f64)| {
            n.0 += usize::from(footer(ui, |ui| primary(ui, true, "做").clicked()));
            n.0 += 10 * usize::from(primary(ui, false, "不能做").clicked());
            number(ui, "寬", &mut n.1, " mm");
        }, (0, 3.0));
        h.run();
        click(&mut h, "做");
        click(&mut h, "不能做");
        assert_eq!(h.state().0, 1);
        h.get_by_role_and_label(eframe::egui::Role::SpinButton, "寬");
    }

    #[test]
    fn paint_shows_the_plane_then_the_shape() {
        let count = |a: &App| {
            let mut output = eframe::egui::Context::default().run_ui(Default::default(), |ui| {
                let to = |p: P3| pos2(p[0] as f32, p[1] as f32);
                a.paint_support(ui.painter(), &to);
                a.paint_making(ui.painter(), &to);
            });
            output.textures_delta.clear();
            output.shapes.len()
        };
        let mut a = window().into_state();
        assert_eq!(count(&a), 0);
        a.open_tool(Tool::Extrude);
        assert_eq!(count(&a), 3, "平面與兩個軸");
        sketched(&mut a, Tool::Extrude, FLOOR, dimensioned_rectangle([0.0; 2], 9.0, 9.0));
        assert_eq!(count(&a), 12, "四條線，各有上下兩端與一條側邊");
    }

    /// 做到一半時，其他功能都不能按，存檔也要先說明。
    #[test]
    fn unfinished_work_is_protected() {
        let mut a = loaded().into_state();
        a.mark_saved();
        a.open_tool(Tool::Extrude);
        a.start_sketch(FLOOR);
        assert!(!a.unsaved(), "還沒畫東西");
        a.draft = Some(Draft::new(dimensioned_rectangle([0.0; 2], 9.0, 9.0), Vec::new()));
        a.finish_sketch();
        assert!(a.unsaved() && a.unfinished());
        a.save_somewhere();
        assert!(a.message.contains("先按「完成」或「取消」"));
        use super::super::tool::{Command, Item};
        assert!(a.blocked(Item::Tool(Tool::Fix)).is_some() && a.blocked(Item::Command(Command::Undo)).is_some() && a.blocked(Item::Tool(Tool::Extrude)).is_none());
        a.import("樑", crate::testing::BEAM);
        assert!(a.making.is_none() && !a.unfinished());
    }

    #[test]
    fn the_whole_window_shows_the_canvas_while_drawing() {
        let mut h = window();
        click(&mut h, "自己畫零件");
        click(&mut h, "開始畫草圖");
        h.get_by_label("草圖畫布");
        assert!(painted(&h).iter().any(|t| t.starts_with("一格")));
        click(&mut h, "取消草圖");
        h.get_by_label("3D 畫面");
    }
}
