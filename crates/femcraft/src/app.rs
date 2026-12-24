//! 主視窗：左邊依序是模型、切割、網格、條件、分析，中間是 3D 畫面。

use crate::{
    camera::Camera,
    contour::{self, Field},
    fonts,
    scene::{PALETTE, Scene},
    study::{self, Condition, Kind, Study},
    viewport::{self, Drawing},
};
use eframe::egui::{self, Align2, Button, Color32, CollapsingHeader, ComboBox, DragValue, FontId, Rect, RichText, Sense, Ui, pos2, vec2};
use fem_core::{ElementType, P3, Solution};
use fem_geom::{CutPlane, FaceKind, read_step};
use fem_mesh::HexMesh;
use std::{path::Path, sync::{Arc, mpsc::{Receiver, TryRecvError}}};

const SAMPLES: &[(&str, &str)] = &[
    ("方樑", include_str!("../../fem-geom/tests/data/beam.step")),
    ("有孔平板", include_str!("../../fem-geom/tests/data/plate_hole.step")),
    ("L 型支架", include_str!("../../fem-geom/tests/data/bracket.step")),
    ("H 型鋼", include_str!("../../fem-geom/tests/data/h_beam.step")),
    ("階梯軸", include_str!("../../fem-geom/tests/data/shaft.step")),
];

#[derive(Clone, Copy, PartialEq, Eq)]
enum View {
    Geometry,
    Mesh,
    Result,
}

struct Results {
    solution: Solution,
    field: Field,
    /// 變形放大倍數。
    scale: f64,
    /// 目前 `field` 的節點值與範圍。
    values: Vec<f64>,
    range: [f64; 2],
}

pub struct App {
    scene: Scene,
    study: Study,
    mesh: Option<HexMesh>,
    boundary: Vec<(usize, usize)>,
    results: Option<Results>,
    solving: Option<Receiver<fem_core::Result<Solution>>>,

    camera: Camera,
    view: View,
    drawing: Arc<Drawing>,
    version: u64,
    /// 畫面內容改變，要重建 `drawing`。
    dirty: bool,

    /// 切割平面垂直於哪個軸，以及位置（mm）。
    axis: usize,
    offset: f64,
    /// 正在點頂點決定切割平面時，已經點的頂點。
    points: Option<Vec<P3>>,
    size: f64,
    fix: [bool; 3],
    pressure: f64,
    force: P3,
    message: String,
}

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        fonts::install(&cc.egui_ctx);
        cc.egui_ctx.set_theme(egui::Theme::Light);
        if let Some(rs) = &cc.wgpu_render_state {
            viewport::install(rs);
        }
        Self {
            scene: Scene::default(),
            study: Study::default(),
            mesh: None,
            boundary: Vec::new(),
            results: None,
            solving: None,
            camera: Camera::default(),
            view: View::Geometry,
            drawing: Arc::default(),
            version: 0,
            dirty: false,
            axis: 0,
            offset: 0.0,
            points: None,
            size: 5.0,
            fix: [true; 3],
            pressure: 10.0,
            force: [0.0, 0.0, -1000.0],
            message: "開啟 STEP 檔，或從範例開始".into(),
        }
    }

    pub fn open(&mut self, path: &Path) {
        // 舊的 STEP 檔可能含有非 UTF-8 的中文註解，不該因此整個讀不進來。
        match std::fs::read(path) {
            Ok(bytes) => {
                let name = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
                self.load(&name, &String::from_utf8_lossy(&bytes));
            }
            Err(e) => self.message = format!("無法開啟 {}：{e}", path.display()),
        }
    }

    fn load(&mut self, name: &str, step: &str) {
        let loaded = read_step(step).and_then(|read| self.scene.load(read.solids).map(|()| read.warnings));
        self.message = match loaded {
            Ok(warnings) => {
                self.geometry_changed();
                if let Some(b) = self.scene.bounds() {
                    self.camera.fit(b);
                    self.offset = middle(b, self.axis);
                    self.size = nice(self.scene.diagonal() / 40.0);
                }
                let mut text = format!("已讀入 {name}，共 {} 個實體", self.scene.parts.len());
                if !warnings.is_empty() {
                    text += &format!("。注意：{}", warnings.join("；"));
                }
                text
            }
            Err(e) => format!("{name}：{e}"),
        };
    }

    // 上游一改，下游就作廢：幾何 → 條件與網格 → 結果。

    /// 切割後面的編號會變，設在面上的條件不再可靠，必須清掉。
    fn geometry_changed(&mut self) {
        self.study.conditions.clear();
        self.points = None;
        self.mesh = None;
        self.study_changed();
        self.show(View::Geometry);
    }

    fn study_changed(&mut self) {
        self.results = None;
        self.solving = None;
        if self.view == View::Result {
            self.show(View::Mesh);
        }
    }

    fn show(&mut self, view: View) {
        self.view = view;
        self.dirty = true;
    }

    fn cut(&mut self, plane: &CutPlane) {
        let had = !self.study.conditions.is_empty();
        self.message = match self.scene.cut(plane) {
            Ok(0) => "這個平面沒有切到任何實體".into(),
            Ok(_) => {
                self.geometry_changed();
                let cleared = if had { "，拘束與載重已清除，請重新設定" } else { "" };
                format!("已切割，現在有 {} 塊{cleared}", self.scene.parts.len())
            }
            Err(e) => format!("切割失敗，模型維持原狀：{e}"),
        };
    }

    fn build_mesh(&mut self) {
        let solids: Vec<_> = self.scene.parts.iter().map(|p| &p.solid).collect();
        self.message = match fem_mesh::mesh(&solids, self.size) {
            Ok(m) => {
                let text = format!("{} 個元素、{} 個節點，最差品質 {:.2}", m.mesh.hexes.len(), m.mesh.nodes.len(), m.worst_quality());
                self.boundary = m.mesh.boundary();
                self.mesh = Some(m);
                self.study_changed();
                self.show(View::Mesh);
                text
            }
            Err(e) => e.to_string(),
        };
    }

    fn solve(&mut self, ctx: &egui::Context) {
        let Some(mesh) = &self.mesh else { return };
        match self.study.model(mesh) {
            Ok(model) => {
                let ctx = ctx.clone();
                self.solving = Some(study::solve(model, move || ctx.request_repaint()));
                self.message = "計算中…".into();
            }
            Err(e) => self.message = e.to_string(),
        }
    }

    fn receive(&mut self) {
        let Some(waiting) = &self.solving else { return };
        let answer = match waiting.try_recv() {
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => {
                self.solving = None;
                self.message = "計算中途停止，可能是記憶體不足。請加大元素再試".into();
                return;
            }
            Ok(answer) => answer,
        };
        self.solving = None;
        match answer {
            Ok(solution) => {
                let largest = contour::range(&Field::Displacement.values(&solution))[1];
                // 放大到最大變形約為模型的 5%，和 Abaqus 的自動倍數做法類似。
                let scale = if largest > 0.0 { nice(0.05 * self.scene.diagonal() / largest) } else { 1.0 };
                let hourglass = solution.hourglass_energy / solution.strain_energy;
                self.message = format!("計算完成，最大位移 {largest:.4} mm");
                if hourglass > 0.05 {
                    self.message += &format!("。注意：沙漏能量佔 {:.0}%，網格太粗，請縮小元素", 100.0 * hourglass);
                }
                let mut r = Results { solution, field: Field::Mises, scale, values: Vec::new(), range: [0.0; 2] };
                r.choose(Field::Mises);
                self.results = Some(r);
                self.show(View::Result);
            }
            Err(e) => self.message = e.to_string(),
        }
    }

    fn redraw(&mut self) {
        self.dirty = false;
        let part = |e: usize| self.mesh.as_ref().map_or([0; 3], |m| PALETTE[m.element_part[e] % PALETTE.len()]);
        let mut d = match (self.view, &self.mesh, &self.results) {
            (View::Mesh, Some(m), _) => contour::draw(&m.mesh, &m.mesh.nodes, &self.boundary, None, part),
            (View::Result, Some(m), Some(r)) => {
                let moved: Vec<P3> = m.mesh.nodes.iter().zip(&r.solution.displacement)
                    .map(|(x, u)| std::array::from_fn(|a| x[a] + r.scale * u[a])).collect();
                contour::draw(&m.mesh, &moved, &self.boundary, Some((&r.values, r.range)), part)
            }
            _ => self.scene.drawing(),
        };
        self.version += 1;
        d.version = self.version;
        self.drawing = Arc::new(d);
    }

    fn tools(&mut self, ui: &mut Ui) {
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            if ui.button("開啟 STEP…").clicked()
                && let Some(path) = rfd::FileDialog::new().add_filter("STEP", &["step", "stp", "STEP", "STP"]).pick_file()
            {
                self.open(&path);
            }
            ui.menu_button("範例", |ui| {
                for (name, step) in SAMPLES {
                    if ui.button(*name).clicked() {
                        self.load(name, step);
                        ui.close();
                    }
                }
            });
        });
        ui.separator();
        egui::ScrollArea::vertical().auto_shrink(false).show(ui, |ui| {
            if self.scene.parts.is_empty() {
                ui.weak("還沒有模型");
                return;
            }
            CollapsingHeader::new("1. 切割").default_open(true).show(ui, |ui| self.cut_tools(ui));
            CollapsingHeader::new("2. 網格").default_open(true).show(ui, |ui| self.mesh_tools(ui));
            CollapsingHeader::new("3. 拘束與載重").default_open(true).show(ui, |ui| self.condition_tools(ui));
            CollapsingHeader::new("4. 分析").default_open(true).show(ui, |ui| self.solve_tools(ui));
        });
    }

    fn cut_tools(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label("垂直於");
            for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                if ui.selectable_value(&mut self.axis, i, *name).clicked()
                    && let Some(b) = self.scene.bounds()
                {
                    self.offset = middle(b, i);
                }
            }
            ui.add(DragValue::new(&mut self.offset).speed(0.5).suffix(" mm"));
        });
        ui.horizontal_wrapped(|ui| {
            if ui.button("在此切割").clicked() {
                let unit: P3 = std::array::from_fn(|i| f64::from(i == self.axis));
                if let Ok(plane) = CutPlane::new(unit.map(|u| u * self.offset), unit) {
                    self.cut(&plane);
                }
            }
            if ui.selectable_label(self.points.is_some(), "點三個頂點切割").clicked() {
                self.points = if self.points.is_some() { None } else { Some(Vec::new()) };
                if self.points.is_some() {
                    self.show(View::Geometry);
                    self.message = "請在畫面上點三個頂點".into();
                }
            }
            let plane = self.scene.selected_plane();
            if ui.add_enabled(plane.is_some(), Button::new("沿選取的平面切割"))
                .on_disabled_hover_text("先在畫面上點一個平面").clicked()
                && let Some(plane) = plane
            {
                self.cut(&plane);
            }
            if ui.add_enabled(self.scene.can_undo(), Button::new("復原切割")).clicked() {
                self.scene.undo();
                self.geometry_changed();
                self.message = "已復原".into();
            }
        });
        for (i, p) in self.scene.parts.iter().enumerate() {
            let mut label = RichText::new(format!("第 {} 塊：{:.1} mm³", i + 1, p.volume));
            if self.scene.selection.iter().any(|s| s.id.0 == i) {
                label = label.strong();
            }
            ui.label(label);
            if let Err(why) = &p.meshable {
                ui.label(RichText::new(format!("　要再切割：{why}")).color(Color32::from_rgb(176, 72, 16)));
            }
        }
    }

    fn mesh_tools(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label("元素大小");
            ui.add(DragValue::new(&mut self.size).speed(0.1).range(1e-3..=1e6).suffix(" mm"));
        });
        ui.horizontal(|ui| {
            ui.label("元素");
            let before = self.study.element;
            ui.selectable_value(&mut self.study.element, ElementType::C3D8R, "C3D8R").on_hover_text("減積分，較快，彎曲時不會過硬；太粗會有沙漏變形");
            ui.selectable_value(&mut self.study.element, ElementType::C3D8, "C3D8").on_hover_text("全積分，沒有沙漏；厚度方向元素太少時，彎曲會過硬");
            if self.study.element != before {
                self.study_changed();
            }
        });
        let ready = self.scene.parts.iter().all(|p| p.meshable.is_ok());
        if ui.add_enabled(ready, Button::new("切網格")).on_disabled_hover_text("上面標示的塊要先再切割").clicked() {
            self.build_mesh();
        }
    }

    fn condition_tools(&mut self, ui: &mut Ui) {
        let n = self.scene.selection.len();
        ui.weak(if n == 0 { "先點選面（⌘ 或 Ctrl 可選多個）".into() } else { format!("已選 {n} 個面") });
        let mut new = None;
        ui.add_enabled_ui(n > 0, |ui| {
            ui.horizontal(|ui| {
                for (on, name) in self.fix.iter_mut().zip(["X 向", "Y 向", "Z 向"]) {
                    ui.checkbox(on, name);
                }
                if ui.add_enabled(self.fix.contains(&true), Button::new("固定")).clicked() {
                    new = Some(Kind::Fix(self.fix));
                }
            });
            ui.horizontal(|ui| {
                ui.add(DragValue::new(&mut self.pressure).suffix(" MPa"));
                if ui.button("加壓力").clicked() {
                    new = Some(Kind::Pressure(self.pressure));
                }
            });
            ui.horizontal(|ui| {
                for (c, name) in self.force.iter_mut().zip(["Fx", "Fy", "Fz"]) {
                    let label = ui.label(name).id;
                    ui.add(DragValue::new(c).speed(10.0)).labelled_by(label);
                }
            });
            ui.horizontal(|ui| {
                ui.label("N，平均分布在選取的面");
                if ui.button("加合力").clicked() {
                    new = Some(Kind::Force(self.force));
                }
            });
        });
        if let Some(kind) = new {
            let faces = self.scene.selection.drain(..).map(|s| s.id).collect();
            self.study.conditions.push(Condition { kind, faces });
            self.study_changed();
            self.dirty = true;
        }
        let mut remove = None;
        for (i, c) in self.study.conditions.iter().enumerate() {
            ui.horizontal(|ui| {
                if ui.small_button("刪除").clicked() {
                    remove = Some(i);
                }
                ui.label(c.describe());
            });
        }
        if let Some(i) = remove {
            self.study.conditions.remove(i);
            self.study_changed();
        }
    }

    fn solve_tools(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let label = ui.label("E").id;
            let e = ui.add(DragValue::new(&mut self.study.e).speed(100.0).suffix(" MPa")).labelled_by(label);
            let label = ui.label("ν").id;
            let nu = ui.add(DragValue::new(&mut self.study.nu).speed(0.005).range(0.0..=0.4999).max_decimals(4)).labelled_by(label);
            if e.changed() || nu.changed() {
                self.study_changed();
            }
        });
        let missing = if self.mesh.is_none() {
            Some("還沒切網格")
        } else if !self.study.conditions.iter().any(|c| matches!(c.kind, Kind::Fix(_))) {
            Some("還沒設定固定的面")
        } else if self.study.conditions.iter().all(|c| matches!(c.kind, Kind::Fix(_))) {
            Some("還沒設定載重")
        } else {
            None
        };
        ui.horizontal(|ui| {
            if ui.add_enabled(missing.is_none() && self.solving.is_none(), Button::new("開始分析")).clicked() {
                self.solve(ui.ctx());
            }
            if self.solving.is_some() {
                ui.spinner();
            } else if let Some(why) = missing {
                ui.weak(why);
            }
        });
        if let Some(r) = &mut self.results {
            let mut field = r.field;
            ComboBox::from_label("顯示").selected_text(field.name()).show_ui(ui, |ui| {
                for f in Field::ALL {
                    ui.selectable_value(&mut field, f, f.name());
                }
            });
            if field != r.field {
                r.choose(field);
                self.dirty = true;
            }
            ui.horizontal(|ui| {
                ui.label("變形放大");
                self.dirty |= ui.add(DragValue::new(&mut r.scale).range(0.0..=1e9).prefix("×")).changed();
            });
        }
    }

    fn viewport(&mut self, ui: &mut Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        if rect.width() < 1.0 || rect.height() < 1.0 {
            return;
        }
        let (w, h) = (f64::from(rect.width()), f64::from(rect.height()));
        let aspect = w / h;
        let drag = response.drag_delta();
        let (dx, dy) = (f64::from(drag.x) / h, f64::from(drag.y) / h);
        // Mac 觸控板沒有中鍵，所以 Shift 加拖曳也能平移。
        if ui.input(|i| i.modifiers.shift) || !response.dragged_by(egui::PointerButton::Primary) {
            self.camera.pan(dx, dy);
        } else {
            self.camera.orbit(dx, dy);
        }
        if response.hovered() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta().y, i.zoom_delta()));
            self.camera.zoom(f64::from(pinch) * (f64::from(scroll) * 0.003).exp());
        }
        let camera = self.camera;
        let to_screen = |p: P3| {
            let [x, y, _] = camera.project(p, aspect);
            pos2(rect.left() + ((x + 1.0) * 0.5 * w) as f32, rect.top() + ((1.0 - y) * 0.5 * h) as f32)
        };
        if response.clicked()
            && let Some(p) = response.interact_pointer_pos()
        {
            if self.points.is_some() {
                self.pick_vertex(p, &to_screen);
            } else {
                // 選的一律是幾何面，所以在網格或結果畫面點選時先切回幾何。
                self.show(View::Geometry);
                let x = 2.0 * f64::from(p.x - rect.left()) / w - 1.0;
                let y = 1.0 - 2.0 * f64::from(p.y - rect.top()) / h;
                let add = ui.input(|i| i.modifiers.command);
                self.scene.pick(&camera.ray(x, y, aspect), add);
                self.message = self.describe_selection();
            }
        }
        if self.dirty {
            self.redraw();
        }
        viewport::paint(ui.painter(), rect, self.drawing.clone(), camera.view_proj(aspect), camera.axes()[2]);
        if let Some(points) = &self.points {
            for v in self.scene.parts.iter().flat_map(|p| p.solid.vertices()) {
                ui.painter().circle(to_screen(*v), 3.5, Color32::WHITE, (1.0, Color32::BLACK));
            }
            for v in points {
                ui.painter().circle_filled(to_screen(*v), 6.0, Color32::from_rgb(230, 80, 20));
            }
        }
        if self.view == View::Result
            && let Some(r) = &self.results
        {
            legend(ui, rect, r);
        }
        self.view_buttons(ui, rect);
    }

    fn view_buttons(&mut self, ui: &mut Ui, rect: Rect) {
        let area = Rect::from_min_size(rect.right_top() + vec2(-190.0, 8.0), vec2(182.0, 24.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(area).layout(egui::Layout::right_to_left(egui::Align::Center)), |ui| {
            for (view, name, ready) in [
                (View::Result, "結果", self.results.is_some()),
                (View::Mesh, "網格", self.mesh.is_some()),
                (View::Geometry, "幾何", true),
            ] {
                if ui.add_enabled(ready, Button::selectable(self.view == view, name)).clicked() {
                    self.show(view);
                }
            }
        });
    }

    fn pick_vertex(&mut self, at: egui::Pos2, to_screen: &impl Fn(P3) -> egui::Pos2) {
        let camera = self.camera;
        // 重疊的頂點選靠近觀看者的。
        let depth = |p: P3| camera.project(p, 1.0)[2];
        let near = self.scene.parts.iter().flat_map(|p| p.solid.vertices()).copied()
            .map(|v| (to_screen(v).distance(at), v)).filter(|(d, _)| *d < 12.0)
            .min_by(|a, b| (a.0.round(), depth(a.1)).partial_cmp(&(b.0.round(), depth(b.1))).unwrap_or(std::cmp::Ordering::Equal));
        let Some(points) = &mut self.points else { return };
        let Some((_, v)) = near else {
            self.message = "這裡沒有頂點，請點白色圓點".into();
            return;
        };
        points.push(v);
        if let [a, b, c] = points[..] {
            points.clear();
            match CutPlane::through(a, b, c) {
                Ok(plane) => self.cut(&plane),
                Err(_) => self.message = "這三點在同一條線上，請重新點三個頂點".into(),
            }
        } else {
            self.message = format!("已點 {} 個頂點，還要 {} 個", points.len(), 3 - points.len());
        }
    }

    fn describe_selection(&self) -> String {
        let Some(s) = self.scene.selection.last() else { return "沒有選到面".into() };
        let kind = match self.scene.face_kind(s.id) {
            FaceKind::Plane => "平面",
            FaceKind::Cylinder => "圓柱面",
            FaceKind::Cone => "圓錐面",
            FaceKind::Sphere => "球面",
            FaceKind::Torus => "圓環面",
            FaceKind::Other => "自由曲面",
        };
        format!("選到第 {} 塊的第 {} 面（{kind}），共選 {} 個面", s.id.0 + 1, s.id.1 + 1, self.scene.selection.len())
    }
}

impl Results {
    fn choose(&mut self, field: Field) {
        self.field = field;
        self.values = field.values(&self.solution);
        self.range = contour::range(&self.values);
    }
}

/// 左上角的色階，最大值在上。
fn legend(ui: &Ui, rect: Rect, r: &Results) {
    let (painter, font, ink) = (ui.painter(), FontId::proportional(12.0), Color32::from_rgb(25, 28, 34));
    let origin = rect.left_top() + vec2(12.0, 12.0);
    painter.text(origin, Align2::LEFT_TOP, r.field.name(), FontId::proportional(14.0), ink);
    let [lo, hi] = r.range;
    for i in 0..=contour::BANDS {
        let y = origin.y + 28.0 + 18.0 * i as f32;
        if i < contour::BANDS {
            let [cr, cg, cb] = contour::color(contour::BANDS - 1 - i);
            painter.rect_filled(Rect::from_min_size(pos2(origin.x, y), vec2(18.0, 18.0)), 0.0, Color32::from_rgb(cr, cg, cb));
        }
        let value = hi - (hi - lo) * i as f64 / contour::BANDS as f64;
        painter.text(pos2(origin.x + 26.0, y), Align2::LEFT_CENTER, number(value, hi.abs().max(lo.abs())), font.clone(), ink);
    }
}

/// 依整體大小決定小數位數，太大或太小時用科學記號。
fn number(v: f64, largest: f64) -> String {
    if largest == 0.0 {
        return "0".into();
    }
    let digits = 3 - largest.log10().floor() as i32;
    if (0..=6).contains(&digits) { format!("{v:.*}", digits as usize) } else { format!("{v:.3e}") }
}

/// 取接近的 1、2、5 倍整數。
fn nice(x: f64) -> f64 {
    let base = 10f64.powf(x.log10().floor());
    [1.0, 2.0, 5.0, 10.0].map(|m| m * base).into_iter().rfind(|m| *m <= x * (1.0 + 1e-9)).unwrap_or(base)
}

fn middle([lo, hi]: [P3; 2], axis: usize) -> f64 {
    0.5 * (lo[axis] + hi[axis])
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        self.receive();
        egui::Panel::left("tools").default_size(280.0).show(ui, |ui| self.tools(ui));
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(&self.message);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.weak("拖曳：旋轉　Shift+拖曳：平移　捲動：縮放");
                });
            });
        });
        egui::CentralPanel::no_frame().show(ui, |ui| self.viewport(ui));
    }
}
