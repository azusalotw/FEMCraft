//! 主視窗：左邊依序是模型、切割、網格、條件、分析，中間是 3D 畫面。

mod guard;
mod partition;

use crate::{
    abaqus,
    camera::Camera,
    contour::{self, Field, State},
    dynamic::{self, Method, Player},
    file::Project,
    fonts,
    nonlinear,
    scene::{Cut, PALETTE, Part, Scene},
    shell,
    study::{self, Condition, Element, Kind, Outcome, Study, Update},
    viewport::{self, Drawing},
};
use eframe::egui::{self, Align2, Button, Color32, CollapsingHeader, ComboBox, DragValue, FontId, Pos2, Rect, RichText, Sense, Ui, pos2, vec2};
use fem_core::{ElementType, P3};
use fem_geom::{CutPlane, FaceKind};
use fem_mesh::{HexMesh, Seeds};
use std::{path::{Path, PathBuf}, sync::{Arc, mpsc::{Receiver, TryRecvError}}};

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

/// 在畫面上點一下會選到什麼。
#[derive(PartialEq)]
enum Pick {
    Face,
    /// (塊, 邊)
    Edge(Vec<(usize, usize)>),
    /// 決定切割平面的頂點。
    Vertex(Vec<P3>),
    /// 要加點的邊，以及位置（弧長比例）。
    Split(Option<(usize, usize)>, f64),
    /// 面上的線的起點。
    Line(Vec<P3>),
    /// 選一條畫好的線來切體。
    Along,
}

struct Results {
    /// 線性靜力分析有一個，其他依時間或載重排列。
    states: Vec<State>,
    /// 目前顯示第幾個。
    shown: usize,
    player: Player,
    field: Field,
    /// 變形放大倍數。
    scale: f64,
    /// 目前顯示的節點值。範圍涵蓋所有時刻，播放時顏色才能互相比較。
    values: Vec<f64>,
    range: [f64; 2],
    /// 非線性分析的 [最大位移, 載重比例]，和 `states` 對應。
    curve: Vec<[f64; 2]>,
    /// 完整的結果，和 Abaqus 比對時要用積分點的值。
    outcome: Outcome,
}

pub struct App {
    scene: Scene,
    study: Study,
    mesh: Option<HexMesh>,
    boundary: Vec<(usize, usize)>,
    results: Option<Results>,
    solving: Option<Receiver<Update>>,
    /// 殼的網格與結果。用殼時，上面四項都是空的。
    shell: shell::Work,

    camera: Camera,
    view: View,
    drawing: Arc<Drawing>,
    version: u64,
    /// 畫面內容改變，要重建 `drawing`。
    dirty: bool,

    /// 切割平面垂直於哪個軸，以及位置（mm）。
    axis: usize,
    offset: f64,
    pick: Pick,
    seeds: Seeds,
    /// 要指定給選取邊的份數。
    count: usize,
    /// 專案檔的位置；還沒存過就沒有。
    path: Option<PathBuf>,
    name: String,
    fix: [bool; 3],
    /// 固定時連轉角一起固定（只有殼有轉角）。
    clamp: bool,
    pressure: f64,
    force: P3,
    message: String,
    /// 和 Abaqus 比對的說明。
    comparison: Option<String>,
    guard: guard::Guard,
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
            shell: shell::Work::default(),
            camera: Camera::default(),
            view: View::Geometry,
            drawing: Arc::default(),
            version: 0,
            dirty: false,
            axis: 0,
            offset: 0.0,
            pick: Pick::Face,
            seeds: Seeds::size(5.0),
            count: 4,
            path: None,
            name: String::new(),
            fix: [true; 3],
            clamp: true,
            pressure: 10.0,
            force: [0.0, 0.0, -1000.0],
            message: "開啟 STEP 檔，或從範例開始".into(),
            comparison: None,
            guard: guard::Guard::default(),
        }
    }

    /// 開 STEP 檔或專案檔。
    pub fn open(&mut self, path: &Path) {
        let name = path.file_stem().unwrap_or_default().to_string_lossy().into_owned();
        let bytes = match std::fs::read(path) {
            Ok(bytes) => bytes,
            Err(e) => {
                self.message = format!("無法開啟 {}：{e}", path.display());
                return;
            }
        };
        if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("femcraft")) {
            match Project::read(&bytes).and_then(|p| p.restore()) {
                Ok((scene, study, seeds, missing)) => {
                    self.name = name;
                    self.path = Some(path.into());
                    self.scene = scene;
                    self.study = study;
                    self.model_replaced();
                    self.seeds = seeds;
                    self.mark_saved();
                    self.message = format!("已開啟 {}", path.display());
                    if missing > 0 {
                        self.message += &format!("。注意：有 {missing} 項設定找不到對應的面或邊，請檢查");
                    }
                }
                Err(e) => self.message = format!("無法開啟 {}：{e}", path.display()),
            }
        } else {
            // 舊的 STEP 檔可能含有非 UTF-8 的中文註解，不該因此整個讀不進來。
            self.import(&name, &String::from_utf8_lossy(&bytes));
        }
    }

    fn import(&mut self, name: &str, step: &str) {
        self.message = match self.scene.load(step) {
            Ok(warnings) => {
                self.name = name.into();
                self.path = None;
                self.study.conditions.clear();
                self.study.shell.faces.clear();
                self.model_replaced();
                self.seeds = Seeds::size(nice(self.scene.diagonal() / 40.0));
                self.mark_saved();
                let mut text = format!("已讀入 {name}，共 {} 個實體", self.scene.parts.len());
                if !warnings.is_empty() {
                    text += &format!("。注意：{}", warnings.join("；"));
                }
                text
            }
            Err(e) => format!("{name}：{e}"),
        };
    }

    pub fn save(&mut self, path: &Path) {
        self.message = match Project::capture(&self.scene, &self.study, &self.seeds).write(path) {
            Ok(()) => {
                self.path = Some(path.into());
                self.mark_saved();
                format!("已存到 {}", path.display())
            }
            Err(e) => format!("存檔失敗：{e}"),
        };
    }

    fn save_somewhere(&mut self) {
        match self.path.clone() {
            Some(path) => self.save(&path),
            None => self.save_as(),
        }
    }

    fn save_as(&mut self) {
        let chosen = rfd::FileDialog::new().add_filter("FEMCraft 專案", &["femcraft"])
            .set_file_name(format!("{}.femcraft", self.name)).save_file();
        if let Some(path) = chosen {
            self.save(&path);
        }
    }

    /// 寫出 Abaqus 輸入檔。檔名就是 job 名稱。
    pub fn export_abaqus(&mut self, path: &Path) {
        let job = path.file_stem().unwrap_or_default().to_string_lossy().into_owned();
        self.message = match abaqus::input(&job, &self.study, self.mesh.as_ref(), self.shell.mesh.as_ref()) {
            Ok(Some(text)) => match std::fs::write(path, text) {
                Ok(()) => format!("已匯出 {}。{}", path.display(), abaqus::next_step(&self.study, &job)),
                Err(e) => format!("匯出失敗：{e}"),
            },
            Ok(None) => "還沒切網格".into(),
            Err(e) => format!("匯出失敗：{e}"),
        };
    }

    /// 和 Abaqus 的 .dat 或 .csv 逐點比對。
    pub fn compare_abaqus(&mut self, path: &Path) {
        let ours = match (&self.results, &self.shell.results) {
            (Some(r), _) => abaqus::frames(&r.outcome),
            (None, Some(r)) => r.frames(),
            (None, None) => {
                self.message = "還沒有分析結果".into();
                return;
            }
        };
        match abaqus::compare(&ours, path) {
            Ok(text) => {
                self.message = "比對完成，結果列在左邊「和 Abaqus 對照」".into();
                self.comparison = Some(text);
            }
            Err(e) => self.message = e,
        }
    }

    // 上游一改，下游就作廢：幾何 → 網格 → 結果。

    fn model_replaced(&mut self) {
        self.geometry_changed();
        if let Some(b) = self.scene.bounds() {
            self.camera.fit(b);
            self.offset = middle(b, self.axis);
        }
    }

    /// 邊的編號會變，指定的份數不再可靠，必須清掉。
    fn geometry_changed(&mut self) {
        self.seeds.edges.clear();
        self.pick = Pick::Face;
        self.mesh_outdated();
        self.show(View::Geometry);
    }

    /// 元素種類或殼面改變，網格要重切。
    fn mesh_outdated(&mut self) {
        self.mesh = None;
        self.shell.mesh = None;
        self.study_changed();
        if self.view == View::Mesh {
            self.show(View::Geometry);
        }
    }

    /// 切割或復原後，把條件與殼面轉到新的面上。
    fn carry_conditions(&mut self, old: &[Part]) {
        for faces in self.study.conditions.iter_mut().map(|c| &mut c.faces).chain([&mut self.study.shell.faces]) {
            *faces = faces.iter().flat_map(|&f| self.scene.successors(old, f)).collect();
            faces.sort_unstable();
            faces.dedup();
        }
        self.study.conditions.retain(|c| !c.faces.is_empty());
    }

    fn study_changed(&mut self) {
        self.results = None;
        self.comparison = None;
        self.solving = None;
        self.shell.forget_results();
        if self.view == View::Result {
            self.show(View::Mesh);
        }
    }

    fn show(&mut self, view: View) {
        self.view = view;
        self.dirty = true;
    }

    fn cut(&mut self, cut: Cut) {
        let old = self.scene.parts.clone();
        let seeded = !self.seeds.edges.is_empty();
        self.message = match self.scene.cut(cut) {
            Ok(false) => "沒有切到任何實體".into(),
            Ok(true) if matches!(cut, Cut::EdgePoint { .. }) => {
                self.points_changed();
                "已在邊上加點，切網格時這裡一定會有節點".into()
            }
            Ok(true) => {
                self.carry_conditions(&old);
                self.geometry_changed();
                let cleared = if seeded { "，指定的邊份數已清除，請重新設定" } else { "" };
                if matches!(cut, Cut::FaceLine { .. }) {
                    format!("已在面上畫線{cleared}")
                } else {
                    format!("已切割，現在有 {} 塊{cleared}", self.scene.parts.len())
                }
            }
            Err(e) => format!("切割失敗，模型維持原狀：{e}"),
        };
    }

    fn build_mesh(&mut self) {
        self.seeds.points = self.scene.points().collect();
        let solids: Vec<_> = self.scene.parts.iter().map(|p| &p.solid).collect();
        if self.study.element == Element::S4R {
            let built = self.shell.build(&solids, &self.study.shell, &self.seeds);
            self.study_changed();
            if built.is_ok() {
                self.show(View::Mesh);
            }
            self.message = built.unwrap_or_else(|e| e.to_string());
            return;
        }
        self.message = match fem_mesh::mesh(&solids, &self.seeds) {
            Ok(m) => {
                let text = format!("{} 個元素、{} 個節點，最差品質 {:.2}", m.mesh.hexes.len(), m.mesh.nodes.len(), m.worst().0);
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
        let Element::Solid(element) = self.study.element else {
            self.message = self.shell.solve(&self.study, ctx).unwrap_or_else(|e| e.to_string());
            return;
        };
        let Some(mesh) = &self.mesh else { return };
        match self.study.model(mesh, element).and_then(|m| Ok((m, self.study.analysis()?))) {
            Ok((model, analysis)) => {
                let ctx = ctx.clone();
                self.solving = Some(study::solve(model, analysis, move || ctx.request_repaint()));
                self.message = "計算中…".into();
            }
            Err(e) => self.message = e.to_string(),
        }
    }

    fn receive(&mut self) {
        if let Some(answer) = self.shell.receive(self.scene.diagonal()) {
            if self.shell.results.is_some() {
                self.show(View::Result);
            }
            self.message = answer;
        }
        let Some(waiting) = &self.solving else { return };
        let answer = match waiting.try_recv() {
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => {
                self.solving = None;
                self.message = study::STOPPED.into();
                return;
            }
            Ok(Update::Progress(done, left)) => {
                self.message = dynamic::progress(done, left);
                return;
            }
            Ok(Update::Loading(trial)) => {
                self.message = nonlinear::progress(&trial);
                return;
            }
            Ok(Update::Done(answer)) => answer,
        };
        self.solving = None;
        match answer {
            Ok(outcome) => {
                self.comparison = None;
                let largest_of = |s: &State| contour::range(&Field::Displacement.values(s))[1];
                let mut curve = Vec::new();
                let (states, shown, largest) = match &outcome {
                    Outcome::Static(s) => {
                        let state = State { title: String::new(), displacement: s.displacement.clone(), nodal_stress: s.nodal_stress.clone(), nodal_plastic: Vec::new() };
                        let largest = largest_of(&state);
                        self.message = format!("計算完成，最大位移 {largest:.4} mm");
                        let hourglass = s.hourglass_energy / s.strain_energy;
                        if hourglass > 0.05 {
                            self.message += &format!("。注意：沙漏能量佔 {:.0}%，網格太粗，請縮小元素", 100.0 * hourglass);
                        }
                        self.message += nonlinear::too_large(largest, self.scene.diagonal());
                        (vec![state], 0, largest)
                    }
                    Outcome::Nonlinear(path) => {
                        let plastic = self.study.nonlinear.plastic;
                        let states: Vec<State> = path.increments.iter().map(|i| State {
                            title: format!("載重 {:.1}%", 100.0 * i.load),
                            displacement: i.displacement.clone(),
                            nodal_stress: i.nodal_stress.clone(),
                            nodal_plastic: if plastic { i.nodal_plastic.clone() } else { Vec::new() },
                        }).collect();
                        curve = states.iter().zip(&path.increments).map(|(s, i)| [largest_of(s), i.load]).collect();
                        let shown = self.study.nonlinear.first_shown(path, &curve);
                        let largest = curve[shown][0];
                        self.message = self.study.nonlinear.describe(path, &curve, self.scene.diagonal());
                        (states, shown, largest)
                    }
                    Outcome::Explicit(h) => {
                        let states: Vec<State> = h.frames.iter().map(|f| State {
                            title: format!("t = {:.4} ms", 1e3 * f.time),
                            displacement: f.displacement.clone(),
                            nodal_stress: f.nodal_stress.clone(),
                            nodal_plastic: Vec::new(),
                        }).collect();
                        // 先顯示位移最大的時刻。
                        let (shown, largest) = states.iter().map(largest_of).enumerate()
                            .fold((0, 0.0), |best, (i, u)| if u > best.1 { (i, u) } else { best });
                        self.message = format!("計算完成，共 {} 步，每步 {:.3} µs。最大位移 {largest:.4} mm，在 t = {:.4} ms{}",
                            h.steps, 1e6 * h.increment, 1e3 * h.frames[shown].time,
                            self.study.dynamic.warnings(h, largest, self.scene.diagonal()));
                        (states, shown, largest)
                    }
                };
                // 放大到最大變形約為模型的 5%，和 Abaqus 的自動倍數做法類似。
                let scale = if largest > 0.0 { nice(0.05 * self.scene.diagonal() / largest) } else { 1.0 };
                // 大變形要看真正的形狀，除非小到看不出來。
                let scale = if curve.is_empty() || !self.study.nonlinear.large || scale >= 5.0 { scale } else { 1.0 };
                let mut r = Results { states, shown, player: Player::default(), field: Field::Mises, scale, values: Vec::new(), range: [0.0; 2], curve, outcome };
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
                let moved: Vec<P3> = m.mesh.nodes.iter().zip(&r.states[r.shown].displacement)
                    .map(|(x, u)| std::array::from_fn(|a| x[a] + r.scale * u[a])).collect();
                contour::draw(&m.mesh, &moved, &self.boundary, Some((&r.values, r.range)), part)
            }
            (View::Mesh, ..) if self.shell.mesh.is_some() => self.shell.draw(false),
            (View::Result, ..) if self.shell.results.is_some() => self.shell.draw(true),
            _ => self.scene.drawing(if self.study.element == Element::S4R { &self.study.shell.faces } else { &[] }),
        };
        self.version += 1;
        d.version = self.version;
        self.drawing = Arc::new(d);
    }

    fn tools(&mut self, ui: &mut Ui) {
        ui.add_space(4.0);
        let save_key = ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::S));
        ui.horizontal(|ui| {
            if ui.button("開啟…").on_hover_text("STEP 檔或 FEMCraft 專案").clicked()
                && let Some(path) = rfd::FileDialog::new()
                    .add_filter("STEP 或 FEMCraft 專案", &["step", "stp", "STEP", "STP", "femcraft"]).pick_file()
            {
                self.replace(guard::Next::Open(path));
            }
            let ready = !self.scene.parts.is_empty();
            if ui.add_enabled(ready, Button::new("存檔")).clicked() || (ready && save_key) {
                self.save_somewhere();
            }
            if ui.add_enabled(ready, Button::new("另存…")).clicked() {
                self.save_as();
            }
            ui.menu_button("範例", |ui| {
                for (name, step) in SAMPLES {
                    if ui.button(*name).clicked() {
                        self.replace(guard::Next::Sample(name, step));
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
            CollapsingHeader::new("和 Abaqus 對照").default_open(true).show(ui, |ui| self.abaqus_tools(ui));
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
                self.cut(Cut::Plane { origin: unit.map(|u| u * self.offset), normal: unit });
            }
            let picking = matches!(self.pick, Pick::Vertex(_));
            if ui.selectable_label(picking, "點三個頂點切割").clicked() {
                self.pick = if picking { Pick::Face } else { Pick::Vertex(Vec::new()) };
                if !picking {
                    self.show(View::Geometry);
                    self.message = "請在畫面上點三個頂點".into();
                }
            }
            let cut = self.scene.cut_along_selection();
            if ui.add_enabled(cut.is_some(), Button::new("沿選取的面切割"))
                .on_hover_text("把選取的平面、圓柱面或圓錐面延伸出去切割")
                .on_disabled_hover_text("先在畫面上點一個平面、圓柱面或圓錐面").clicked()
                && let Some(cut) = cut
            {
                self.cut(cut);
            }
            if ui.add_enabled(self.scene.can_undo(), Button::new("復原切割")).clicked() {
                let old = self.scene.parts.clone();
                if matches!(self.scene.cuts.last(), Some(Cut::EdgePoint { .. })) {
                    self.scene.undo();
                    self.points_changed();
                } else {
                    self.scene.undo();
                    self.carry_conditions(&old);
                    self.geometry_changed();
                }
                self.message = "已復原".into();
            }
        });
        self.partition_tools(ui);
        for (i, p) in self.scene.parts.iter().enumerate() {
            let mut label = RichText::new(format!("第 {} 塊：{:.1} mm³", i + 1, p.volume));
            if self.scene.selection.iter().any(|s| s.id.0 == i) {
                label = label.strong();
            }
            ui.label(label);
            if self.study.element != Element::S4R && let Err(why) = &p.meshable {
                ui.label(RichText::new(format!("　要再切割：{why}")).color(Color32::from_rgb(176, 72, 16)));
            }
        }
    }

    fn mesh_tools(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.label("元素大小");
            ui.add(DragValue::new(&mut self.seeds.size).speed(0.1).range(1e-3..=1e6).suffix(" mm"));
        });
        ui.horizontal(|ui| {
            ui.label("元素");
            let before = self.study.element;
            ui.selectable_value(&mut self.study.element, Element::Solid(ElementType::C3D8R), "C3D8R").on_hover_text("減積分，較快，彎曲時不會過硬；太粗會有沙漏變形");
            ui.selectable_value(&mut self.study.element, Element::Solid(ElementType::C3D8), "C3D8").on_hover_text("全積分，沒有沙漏；厚度方向元素太少時，彎曲會過硬");
            ui.selectable_value(&mut self.study.element, Element::S4R, "S4R").on_hover_text("殼，減積分：用面加厚度代表薄件，每個節點有位移和轉角");
            if self.study.element != before {
                if self.study.element == Element::S4R || before == Element::S4R {
                    self.mesh_outdated();
                }
                self.study_changed();
                self.dirty = true;
            }
        });
        let shell = self.study.element == Element::S4R;
        if shell {
            match self.study.shell.tools(ui, &mut self.scene) {
                Some(shell::Changed::Faces) => {
                    self.mesh_outdated();
                    self.dirty = true;
                }
                Some(shell::Changed::Section) => self.study_changed(),
                None => {}
            }
        }
        ui.horizontal(|ui| {
            let picking = matches!(self.pick, Pick::Edge(_));
            if ui.selectable_label(picking, "選邊指定份數").on_hover_text("對面平行的邊、相鄰塊共用的邊會跟著一樣").clicked() {
                self.pick = if picking { Pick::Face } else { Pick::Edge(Vec::new()) };
                if !picking {
                    self.show(View::Geometry);
                    self.message = "請在畫面上點一條邊（⌘ 或 Ctrl 可選多條）".into();
                }
            }
            if let Pick::Edge(edges) = &mut self.pick {
                let label = ui.label("份數").id;
                ui.add(DragValue::new(&mut self.count).range(1..=1000)).labelled_by(label);
                if ui.add_enabled(!edges.is_empty(), Button::new("設定")).clicked() {
                    self.message = format!("{} 條邊各切 {} 份，請重新切網格", edges.len(), self.count);
                    self.seeds.edges.extend(edges.drain(..).map(|e| (e, self.count)));
                }
            }
        });
        if !self.seeds.edges.is_empty() {
            ui.horizontal(|ui| {
                ui.label(format!("已指定 {} 條邊", self.seeds.edges.len()));
                if ui.small_button("清除").clicked() {
                    self.seeds.edges.clear();
                }
            });
        }
        let (ready, why) = if shell {
            (self.study.shell.ready(&self.scene), "先指定殼面；標示的面要再切割")
        } else {
            (self.scene.parts.iter().all(|p| p.meshable.is_ok()), "上面標示的塊要先再切割")
        };
        if ui.add_enabled(ready, Button::new("切網格")).on_disabled_hover_text(why).clicked() {
            self.build_mesh();
        }
    }

    fn condition_tools(&mut self, ui: &mut Ui) {
        let n = self.scene.selection.len();
        ui.weak(if n == 0 { "先點選面（⌘ 或 Ctrl 可選多個）".into() } else { format!("已選 {n} 個面") });
        let shell = self.study.element == Element::S4R;
        if shell {
            ui.weak("沒有切網格的面，條件會作用在它和殼面的交線上");
        }
        let mut new = None;
        ui.add_enabled_ui(n > 0, |ui| {
            ui.horizontal(|ui| {
                for (on, name) in self.fix.iter_mut().zip(["X 向", "Y 向", "Z 向"]) {
                    ui.checkbox(on, name);
                }
                if shell {
                    ui.checkbox(&mut self.clamp, "轉角").on_hover_text("勾選是固定端，不勾是鉸接");
                }
                let clamp = shell && self.clamp;
                if ui.add_enabled(clamp || self.fix.contains(&true), Button::new("固定")).clicked() {
                    new = Some(if clamp { Kind::Clamp(self.fix) } else { Kind::Fix(self.fix) });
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
        let mut wrong = None;
        if self.study.element == Element::S4R {
            ui.weak("S4R 目前只能做線性靜力分析");
        } else {
            let mut changed = dynamic::settings(ui, &mut self.study.method, &mut self.study.dynamic);
            if self.study.method == Method::Static {
                changed |= nonlinear::settings(ui, &mut self.study.nonlinear);
            }
            if changed {
                self.study_changed();
            }
            // 說明很長，放在按鈕旁邊會擠不下。
            wrong = self.study.analysis().err();
            if let Some(e) = &wrong {
                ui.label(RichText::new(e.to_string()).color(Color32::from_rgb(176, 72, 16)));
            }
        }
        let missing = if self.mesh.is_none() && self.shell.mesh.is_none() {
            Some("還沒切網格")
        } else if !self.study.conditions.iter().any(|c| c.kind.is_support()) {
            Some("還沒設定固定的面")
        } else if self.study.conditions.iter().all(|c| c.kind.is_support()) {
            Some("還沒設定載重")
        } else {
            None
        };
        let solving = self.solving.is_some() || self.shell.solving.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(missing.is_none() && wrong.is_none() && !solving, Button::new("開始分析")).clicked() {
                self.solve(ui.ctx());
            }
            if solving {
                ui.spinner();
                let stoppable = self.study.method == Method::Explicit || self.study.nonlinear.active();
                if self.solving.is_some() && stoppable && ui.button("停止").clicked() {
                    self.solving = None;
                    self.message = "已停止計算".into();
                }
            } else if let Some(why) = missing {
                ui.weak(why);
            }
        });
        self.dirty |= self.shell.result_tools(ui);
        if let Some(r) = &mut self.results {
            let mut field = r.field;
            ComboBox::from_label("顯示").selected_text(field.name()).show_ui(ui, |ui| {
                let plastic = !r.states[r.shown].nodal_plastic.is_empty();
                for f in Field::ALL.into_iter().filter(|&f| plastic || f != Field::Plastic) {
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
            if !r.curve.is_empty() {
                nonlinear::curve(ui, &r.curve, r.shown);
            }
        }
    }

    fn abaqus_tools(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let meshed = self.mesh.is_some() || self.shell.mesh.is_some();
            if ui.add_enabled(meshed, Button::new("匯出 .inp…"))
                .on_hover_text("網格、材料、拘束與載重都和這裡相同").on_disabled_hover_text("還沒切網格").clicked()
                && let Some(path) = rfd::FileDialog::new().add_filter("Abaqus 輸入檔", &["inp"])
                    .set_file_name(format!("{}.inp", abaqus::job_name(&self.name))).save_file()
            {
                self.export_abaqus(&path);
            }
            let solved = self.results.is_some() || self.shell.results.is_some();
            if ui.add_enabled(solved, Button::new("比對結果…"))
                .on_hover_text("選 Abaqus 算完的 .dat，或用 odb_to_csv.py 轉出的 .csv").on_disabled_hover_text("先在這裡算完").clicked()
                && let Some(path) = rfd::FileDialog::new().add_filter("Abaqus 結果", &["dat", "csv"]).pick_file()
            {
                self.compare_abaqus(&path);
            }
        });
        if let Some(text) = &self.comparison {
            ui.add(egui::Label::new(text).wrap());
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
            // 選的一律是幾何，所以在網格或結果畫面點選時先切回幾何。
            self.show(View::Geometry);
            let add = ui.input(|i| i.modifiers.command);
            if matches!(self.pick, Pick::Vertex(_) | Pick::Line(_)) {
                self.pick_vertex(p, &to_screen);
            } else if matches!(self.pick, Pick::Split(..) | Pick::Along) {
                self.pick_for_partition(p, &to_screen);
            } else if matches!(self.pick, Pick::Edge(_)) {
                self.pick_edge(p, &to_screen, add);
            } else {
                let x = 2.0 * f64::from(p.x - rect.left()) / w - 1.0;
                let y = 1.0 - 2.0 * f64::from(p.y - rect.top()) / h;
                self.scene.pick(&camera.ray(x, y, aspect), add);
                self.message = self.describe_selection();
            }
        }
        if self.dirty {
            self.redraw();
        }
        viewport::paint(ui.painter(), rect, self.drawing.clone(), camera.view_proj(aspect), camera.axes()[2]);
        let accent = Color32::from_rgb(230, 80, 20);
        match &self.pick {
            Pick::Face => {}
            Pick::Edge(edges) => {
                let seeded = self.seeds.edges.keys().map(|e| (e, Color32::from_rgb(20, 130, 70)));
                for (&(p, e), color) in seeded.chain(edges.iter().map(|e| (e, accent))) {
                    let line = self.scene.parts[p].mesh.edges[e].iter().map(|&q| to_screen(q)).collect();
                    ui.painter().line(line, (3.0, color));
                }
            }
            Pick::Split(..) | Pick::Along => self.paint_partition(ui.painter(), &to_screen, accent),
            Pick::Vertex(points) | Pick::Line(points) => {
                for v in self.scene.parts.iter().flat_map(|p| p.solid.vertices()).copied().chain(self.scene.points()) {
                    ui.painter().circle(to_screen(v), 3.5, Color32::WHITE, (1.0, Color32::BLACK));
                }
                for v in points {
                    ui.painter().circle_filled(to_screen(*v), 6.0, accent);
                }
            }
        }
        if self.view == View::Result {
            if let Some(r) = &self.results {
                legend(ui, rect, r.field.name(), r.range);
            }
            if let Some(r) = &self.shell.results {
                legend(ui, rect, r.field.name(), r.range);
            }
        }
        self.view_buttons(ui, rect);
    }

    fn view_buttons(&mut self, ui: &mut Ui, rect: Rect) {
        let area = Rect::from_min_size(rect.right_top() + vec2(-190.0, 8.0), vec2(182.0, 24.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(area).layout(egui::Layout::right_to_left(egui::Align::Center)), |ui| {
            for (view, name, ready) in [
                (View::Result, "結果", self.results.is_some() || self.shell.results.is_some()),
                (View::Mesh, "網格", self.mesh.is_some() || self.shell.mesh.is_some()),
                (View::Geometry, "幾何", true),
            ] {
                if ui.add_enabled(ready, Button::selectable(self.view == view, name)).clicked() {
                    self.show(view);
                }
            }
        });
    }

    fn pick_vertex(&mut self, at: Pos2, to_screen: &impl Fn(P3) -> Pos2) {
        let camera = self.camera;
        // 重疊的頂點選靠近觀看者的。
        let depth = |p: P3| camera.project(p, 1.0)[2];
        let near = self.scene.parts.iter().flat_map(|p| p.solid.vertices()).copied().chain(self.scene.points())
            .map(|v| (to_screen(v).distance(at), v)).filter(|(d, _)| *d < 12.0)
            .min_by(|a, b| (a.0.round(), depth(a.1)).partial_cmp(&(b.0.round(), depth(b.1))).unwrap_or(std::cmp::Ordering::Equal));
        let (Pick::Vertex(points) | Pick::Line(points)) = &mut self.pick else { return };
        let Some((_, v)) = near else {
            self.message = "這裡沒有頂點，請點白色圓點".into();
            return;
        };
        points.push(v);
        if matches!(self.pick, Pick::Line(_)) {
            self.draw_line();
            return;
        }
        let Pick::Vertex(points) = &mut self.pick else { return };
        if let [a, b, c] = points[..] {
            points.clear();
            match CutPlane::through(a, b, c) {
                Ok(CutPlane { origin, normal }) => self.cut(Cut::Plane { origin, normal }),
                Err(_) => self.message = "這三點在同一條線上，請重新點三個頂點".into(),
            }
        } else {
            self.message = format!("已點 {} 個頂點，還要 {} 個", points.len(), 3 - points.len());
        }
    }

    /// 畫面上離 `at` 最近的邊，以及邊上最近的點。
    fn nearest_edge(&self, at: Pos2, to_screen: &impl Fn(P3) -> Pos2) -> Option<((usize, usize), P3)> {
        let camera = self.camera;
        // 重疊的邊選靠近觀看者的。
        let mut best: Option<(f32, f64, ((usize, usize), P3))> = None;
        for (p, part) in self.scene.parts.iter().enumerate() {
            for (e, line) in part.mesh.edges.iter().enumerate() {
                for w in line.windows(2) {
                    let (a, b) = (to_screen(w[0]), to_screen(w[1]));
                    let t = ((at - a).dot(b - a) / (b - a).length_sq().max(1e-6)).clamp(0.0, 1.0);
                    let d = (a + t * (b - a)).distance(at).round();
                    let on: P3 = std::array::from_fn(|i| w[0][i] + f64::from(t) * (w[1][i] - w[0][i]));
                    let depth = camera.project(on, 1.0)[2];
                    if d < 8.0 && best.is_none_or(|(d0, z0, _)| d < d0 || d == d0 && depth < z0) {
                        best = Some((d, depth, ((p, e), on)));
                    }
                }
            }
        }
        best.map(|b| b.2)
    }

    fn pick_edge(&mut self, at: Pos2, to_screen: &impl Fn(P3) -> Pos2, add: bool) {
        let nearest = self.nearest_edge(at, to_screen);
        let Pick::Edge(edges) = &mut self.pick else { return };
        if !add {
            edges.clear();
        }
        if let Some((id, _)) = nearest {
            match edges.iter().position(|&e| e == id) {
                Some(i) => { edges.remove(i); }
                None => edges.push(id),
            }
        }
        self.message = format!("已選 {} 條邊", edges.len());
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
        self.values = field.values(&self.states[self.shown]);
        self.range = self.states.iter().map(|s| contour::range(&field.values(s)))
            .fold([f64::INFINITY, f64::NEG_INFINITY], |[l, h], [lo, hi]| [l.min(lo), h.max(hi)]);
    }
}

/// 左上角的色階，最大值在上。
fn legend(ui: &Ui, rect: Rect, name: &str, [lo, hi]: [f64; 2]) {
    let (painter, font, ink) = (ui.painter(), FontId::proportional(12.0), Color32::from_rgb(25, 28, 34));
    let origin = rect.left_top() + vec2(12.0, 12.0);
    painter.text(origin, Align2::LEFT_TOP, name, FontId::proportional(14.0), ink);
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
    // 相減的捨入誤差會讓 0 顯示成 -0.0。
    let v = if v.abs() < 1e-9 * largest { 0.0 } else { v };
    let digits = 3 - largest.log10().floor() as i32;
    if (0..=6).contains(&digits) { format!("{v:.*}", digits as usize) } else { format!("{v:.3e}") }
}

/// 取接近的 1、2、5 倍整數。
pub fn nice(x: f64) -> f64 {
    let base = 10f64.powf(x.log10().floor());
    [1.0, 2.0, 5.0, 10.0].map(|m| m * base).into_iter().rfind(|m| *m <= x * (1.0 + 1e-9)).unwrap_or(base)
}

fn middle([lo, hi]: [P3; 2], axis: usize) -> f64 {
    0.5 * (lo[axis] + hi[axis])
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        self.receive();
        self.guard_window(ui.ctx());
        egui::Panel::left("tools").default_size(280.0).show(ui, |ui| self.tools(ui));
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::TOP), |ui| {
                ui.weak("拖曳：旋轉　Shift+拖曳：平移　捲動：縮放");
                // 說明太長時換行，不要蓋到右邊的字。
                ui.with_layout(egui::Layout::top_down(egui::Align::LEFT), |ui| ui.add(egui::Label::new(&self.message).wrap()));
            });
        });
        if self.view == View::Result
            && let Some(r) = &mut self.results
            && r.states.len() > 1
        {
            egui::Panel::bottom("time").show(ui, |ui| {
                if r.player.show(ui, &r.states, &mut r.shown) {
                    r.values = r.field.values(&r.states[r.shown]);
                    self.dirty = true;
                }
            });
        }
        egui::CentralPanel::no_frame().show(ui, |ui| self.viewport(ui));
    }
}
