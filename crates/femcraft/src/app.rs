//! 主視窗：左邊依序是模型、切割、網格、條件、分析，中間是 3D 畫面。

mod guard;
mod partition;

use crate::{
    abaqus,
    beam,
    camera::Camera,
    contact,
    contour::{self, Field, State},
    dynamic::{self, Method, Player},
    file::Project,
    files::{self, Chosen, Inbox, Purpose},
    fonts,
    nonlinear,
    scene::{Cut, PALETTE, Part, Scene},
    shell,
    study::{self, Condition, Element, Kind, Outcome, Study, Update},
    viewport::{self, Drawing},
};
use eframe::egui::{self, Align2, Button, Color32, CollapsingHeader, ComboBox, DragValue, FontId, Pos2, Rect, RichText, Sense, Ui, pos2, vec2};
use fem_core::{ElementType, End, P3};
use fem_geom::{CutPlane, FaceKind};
use fem_mesh::{HexMesh, Seeds};
use std::{path::{Path, PathBuf}, sync::{Arc, mpsc::{Receiver, TryRecvError}}};

const SAMPLES: &[(&str, &str)] = &[
    ("方樑", include_str!("../../fem-geom/tests/data/beam.step")),
    ("有孔平板", include_str!("../../fem-geom/tests/data/plate_hole.step")),
    ("L 型支架", include_str!("../../fem-geom/tests/data/bracket.step")),
    ("H 型鋼", include_str!("../../fem-geom/tests/data/h_beam.step")),
    ("階梯軸", include_str!("../../fem-geom/tests/data/shaft.step")),
    ("兩個方塊（接觸）", include_str!("../../fem-geom/tests/data/two_blocks.step")),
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
    /// 只畫這個零件。接觸面夾在零件中間，要藏起另一邊才看得到。
    only: Option<usize>,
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
    /// 樑的網格與結果，和殼一樣另外存放。
    beam: beam::Work,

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
    /// 初速度，m/s。
    velocity: P3,
    message: String,
    /// 和 Abaqus 比對的說明。
    comparison: Option<String>,
    guard: guard::Guard,
    inbox: Inbox,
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
            beam: beam::Work::default(),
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
            velocity: [0.0, 0.0, -1.0],
            message: "開啟 STEP 檔，或從範例開始".into(),
            comparison: None,
            guard: guard::Guard::default(),
            inbox: Inbox::default(),
        }
    }

    /// 開 STEP 檔或專案檔。
    pub fn open(&mut self, path: &Path) {
        self.open_file(&path.into());
    }

    fn open_file(&mut self, file: &Chosen) {
        let path = file.path.as_path();
        let name = path.file_stem().unwrap_or_default().to_string_lossy().into_owned();
        let bytes = match file.read() {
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
                self.study.contact = contact::Contact::default();
                self.study.shell.custom.clear();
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
                files::written(path)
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
        if let Some(path) = files::ask_where("FEMCraft 專案", "femcraft", format!("{}.femcraft", self.name)) {
            self.save(&path);
        }
    }

    /// 寫出 Abaqus 輸入檔。檔名就是 job 名稱。
    pub fn export_abaqus(&mut self, path: &Path) {
        let job = path.file_stem().unwrap_or_default().to_string_lossy().into_owned();
        self.message = match abaqus::input(&job, &self.study, self.mesh.as_ref(), self.shell.mesh.as_ref(), self.beam.mesh.as_ref()) {
            Ok(Some(text)) => match files::write(path, text.as_bytes()) {
                Ok(()) => format!("{}。{}", files::written(path), abaqus::next_step(&self.study, &job)),
                Err(e) => format!("匯出失敗：{e}"),
            },
            Ok(None) => "還沒切網格".into(),
            Err(e) => format!("匯出失敗：{e}"),
        };
    }

    /// 和 Abaqus 的 .dat 或 .csv 逐點比對。
    pub fn compare_abaqus(&mut self, path: &Path) {
        self.compare_file(&path.into());
    }

    fn compare_file(&mut self, file: &Chosen) {
        let ours = if let Some(r) = &self.results {
            abaqus::frames(&r.outcome)
        } else if let Some(r) = &self.shell.results {
            r.frames()
        } else if let Some(r) = &self.beam.results {
            r.frames()
        } else {
            self.message = "還沒有分析結果".into();
            return;
        };
        match abaqus::compare(&ours, file) {
            Ok(text) => {
                self.message = "比對完成，結果列在左邊「和 Abaqus 對照」".into();
                self.comparison = Some(text);
            }
            Err(e) => self.message = e,
        }
    }

    fn ask_file(&self, purpose: Purpose, ctx: &egui::Context) {
        let ctx = ctx.clone();
        self.inbox.ask(purpose, move || ctx.request_repaint());
    }

    /// 處理選好的檔案。
    fn take_files(&mut self) {
        while let Some((purpose, file)) = self.inbox.take() {
            match purpose {
                Purpose::Open => self.replace(guard::Next::Open(file)),
                Purpose::Compare => self.compare_file(&file),
            }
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
        self.shell.plates = None;
        self.beam.members = None;
        self.pick = Pick::Face;
        self.mesh_outdated();
        self.show(View::Geometry);
    }

    /// 元素種類或殼面改變，網格要重切。
    fn mesh_outdated(&mut self) {
        self.mesh = None;
        self.shell.mesh = None;
        self.beam.mesh = None;
        self.study_changed();
        if self.view == View::Mesh {
            self.show(View::Geometry);
        }
    }

    /// 切割或復原後，把條件與殼面轉到新的面上。
    fn carry_conditions(&mut self, old: &[Part]) {
        let Study { conditions, shell, .. } = &mut self.study;
        let custom = shell.custom.iter_mut().map(|c| &mut c.faces);
        for faces in conditions.iter_mut().map(|c| &mut c.faces).chain([&mut shell.faces]).chain(custom) {
            *faces = faces.iter().flat_map(|&f| self.scene.successors(old, f)).collect();
            faces.sort_unstable();
            faces.dedup();
        }
        self.study.conditions.retain(|c| !c.faces.is_empty());
        self.study.shell.custom.retain(|c| !c.faces.is_empty());
    }

    fn study_changed(&mut self) {
        self.results = None;
        self.comparison = None;
        self.solving = None;
        self.shell.forget_results();
        self.beam.forget_results();
        if self.view == View::Result {
            self.show(View::Mesh);
        }
    }

    fn meshed(&self) -> bool {
        self.mesh.is_some() || self.shell.mesh.is_some() || self.beam.mesh.is_some()
    }

    fn solved(&self) -> bool {
        self.results.is_some() || self.shell.results.is_some() || self.beam.results.is_some()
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
        if self.study.element.turns() {
            let built = if self.study.element == Element::B31 {
                self.beam.build(&solids, &self.seeds)
            } else {
                self.shell.build(&solids, &self.study.shell, self.study.element == Element::S3R, &self.seeds)
            };
            self.study_changed();
            if built.is_ok() {
                self.show(View::Mesh);
            }
            self.message = built.unwrap_or_else(|e| e.to_string());
            return;
        }
        let (bodies, joined) = (self.scene.bodies(), !self.study.touching());
        let built = if self.study.element.is_tet() {
            fem_mesh::tet_mesh(&solids, &bodies, joined, self.study.element == Element::C3D10, &self.seeds)
        } else {
            fem_mesh::mesh_bodies(&solids, &bodies, joined, &self.seeds)
        };
        self.message = match built {
            Ok(m) => {
                let mut text = format!("{} 個元素、{} 個節點，最差品質 {:.2}", m.mesh.count(), m.mesh.nodes.len(), m.worst().0);
                if self.study.element.is_tet() {
                    text += &too_many(m.mesh.nodes.len(), self.seeds.size);
                }
                self.boundary = m.mesh.boundary();
                self.mesh = Some(m);
                self.study_changed();
                self.show(View::Mesh);
                text
            }
            Err(fem_mesh::Error::PartialContact(a, b)) if self.scene.parts[a].body != self.scene.parts[b].body && !self.study.element.linear_only() => {
                format!("第 {} 塊和第 {} 塊是不同的零件，而且接觸面大小不同，沒辦法黏在一起。請把「零件之間」改成「接觸」，或沿接觸面的邊界切齊", a + 1, b + 1)
            }
            Err(e) => e.to_string(),
        };
    }

    fn solve(&mut self, ctx: &egui::Context) {
        let element = match self.study.element {
            Element::Solid(element) => element,
            // 四面體的網格不看這個值。
            Element::C3D10 | Element::C3D4 => ElementType::C3D8,
            Element::S4R | Element::S3R => {
                self.message = self.shell.solve(&self.study, ctx).unwrap_or_else(|e| e.to_string());
                return;
            }
            Element::B31 => {
                self.message = self.beam.solve(&self.study, ctx).unwrap_or_else(|e| e.to_string());
                return;
            }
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
        let diagonal = self.scene.diagonal();
        if let Some(answer) = self.shell.receive(diagonal).or_else(|| self.beam.receive(diagonal)) {
            if self.solved() {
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
                        let state = State { title: String::new(), displacement: s.displacement.clone(), nodal_stress: s.nodal_stress.clone(), ..State::default() };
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
                            contact_pressure: i.contact_pressure.clone(),
                        }).collect();
                        curve = states.iter().zip(&path.increments).map(|(s, i)| [largest_of(s), i.load]).collect();
                        let shown = self.study.nonlinear.first_shown(path, &curve);
                        let largest = curve[shown][0];
                        self.message = self.study.nonlinear.describe(path, &curve, self.scene.diagonal());
                        self.message += &contact::describe(&states);
                        if self.study.touching() && path.end == End::Stuck {
                            self.message += "。也可能是零件開始滑開了，請固定會滑動的方向，或加大摩擦";
                        }
                        (states, shown, largest)
                    }
                    Outcome::Explicit(h) => {
                        let states: Vec<State> = h.frames.iter().map(|f| State {
                            title: format!("t = {:.4} ms", 1e3 * f.time),
                            displacement: f.displacement.clone(),
                            nodal_stress: f.nodal_stress.clone(),
                            contact_pressure: f.contact_pressure.clone(),
                            ..State::default()
                        }).collect();
                        let (when, largest) = states.iter().map(largest_of).enumerate()
                            .fold((0, 0.0), |best, (i, u)| if u > best.1 { (i, u) } else { best });
                        // 整個零件一起移動不算變形。
                        let moved = self.mesh.as_ref().map_or(largest, |m| contact::distortion(&states, &contact::node_bodies(m)));
                        self.message = format!("計算完成，共 {} 步，每步 {:.3} µs。最大位移 {largest:.4} mm，在 t = {:.4} ms{}",
                            h.steps, 1e6 * h.increment, 1e3 * h.frames[when].time,
                            self.study.dynamic.warnings(h, moved, self.scene.diagonal(), self.study.moving()));
                        self.message += &contact::describe(&states);
                        // 先顯示撞得最用力的時刻；沒有碰撞時是位移最大的時刻。
                        let shown = contact::hardest(&states).map_or(when, |x| x.0);
                        (states, shown, largest)
                    }
                };
                // 放大到最大變形約為模型的 5%，和 Abaqus 的自動倍數做法類似。
                let scale = if largest > 0.0 { nice(0.05 * self.scene.diagonal() / largest) } else { 1.0 };
                // 大變形要看真正的形狀，除非小到看不出來。
                let scale = if curve.is_empty() || !self.study.nonlinear.large || scale >= 5.0 { scale } else { 1.0 };
                // 會撞在一起的零件放大後位置就不對了。
                let scale = if self.study.moving() { 1.0 } else { scale };
                let mut r = Results { states, shown, player: Player::default(), field: Field::Mises, only: None, scale, values: Vec::new(), range: [0.0; 2], curve, outcome };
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
                let shown: Vec<_> = self.boundary.iter().copied()
                    .filter(|f| r.only.is_none_or(|b| m.bodies[m.element_part[f.0]] == b)).collect();
                contour::draw(&m.mesh, &moved, &shown, Some((&r.values, r.range)), part)
            }
            (View::Mesh, ..) if self.shell.mesh.is_some() => self.shell.draw(&self.study.shell, false),
            (View::Result, ..) if self.shell.results.is_some() => self.shell.draw(&self.study.shell, true),
            (View::Mesh, ..) if self.beam.mesh.is_some() => self.beam.draw(false),
            (View::Result, ..) if self.beam.results.is_some() => self.beam.draw(true),
            _ => self.scene.drawing(&if self.study.element.is_shell() { self.study.shell.marked(self.shell.plates.as_ref()) } else { Vec::new() }),
        };
        self.version += 1;
        d.version = self.version;
        self.drawing = Arc::new(d);
    }

    fn tools(&mut self, ui: &mut Ui) {
        ui.add_space(4.0);
        let save_key = ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::S));
        ui.horizontal(|ui| {
            if ui.button("開啟…").on_hover_text("STEP 檔或 FEMCraft 專案").clicked() {
                self.ask_file(Purpose::Open, ui.ctx());
            }
            let ready = !self.scene.parts.is_empty();
            if ui.add_enabled(ready, Button::new("存檔")).clicked() || (ready && save_key) {
                self.save_somewhere();
            }
            // 瀏覽器每次存檔都是下載新的檔案，沒有另存的分別。
            if !cfg!(target_arch = "wasm32") && ui.add_enabled(ready, Button::new("另存…")).clicked() {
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
            let warning = |text: String| RichText::new(text).color(Color32::from_rgb(176, 72, 16));
            if matches!(self.study.element, Element::Solid(_)) && let Err(why) = &p.meshable {
                ui.label(warning(format!("　要再切割：{why}")));
            }
            if self.study.element == Element::B31 && let Some((text, good)) = self.beam.describe(i) {
                let text = format!("　{text}");
                ui.label(if good { RichText::new(text) } else { warning(text) });
            }
        }
    }

    fn mesh_tools(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let label = ui.label("元素大小").id;
            ui.add(DragValue::new(&mut self.seeds.size).speed(0.1).range(1e-3..=1e6).suffix(" mm")).labelled_by(label);
        });
        ui.horizontal(|ui| {
            let label = ui.label("元素").id;
            let before = self.study.element;
            ComboBox::from_id_salt("element").selected_text(before.name()).height(400.0).show_ui(ui, |ui| {
                for e in Element::ALL {
                    ui.selectable_value(&mut self.study.element, e, format!("{}：{}", e.name(), e.about()));
                }
            }).response.on_hover_text(before.about()).labelled_by(label);
            if self.study.element != before {
                // 兩種六面體共用網格，其他都要重切。
                if self.study.element.linear_only() || before.linear_only() {
                    self.mesh_outdated();
                }
                self.study_changed();
                self.dirty = true;
            }
        });
        if self.study.element == Element::B31 {
            self.beam.find_members(self.scene.parts.iter().map(|p| &p.solid));
        }
        let (shell, free) = (self.study.element.is_shell(), self.study.element == Element::S3R);
        if shell {
            if self.study.shell.middle && self.shell.plates.is_none() {
                self.shell.find_plates(&self.scene.parts.iter().map(|p| &p.solid).collect::<Vec<_>>());
                self.dirty = true;
            }
            match self.study.shell.tools(ui, &mut self.scene, self.shell.plates.as_ref(), free) {
                Some(shell::Changed::Faces) => {
                    self.mesh_outdated();
                    self.dirty = true;
                }
                Some(shell::Changed::Section) => {
                    self.study_changed();
                    self.dirty = true;
                }
                None => {}
            }
        }
        if !self.study.element.linear_only() && self.scene.is_assembly() {
            match contact::settings(ui, &mut self.study.contact) {
                Some(contact::Changed::Mesh) => self.mesh_outdated(),
                Some(contact::Changed::Friction) => self.study_changed(),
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
        let (ready, why) = if self.study.element.is_tet() {
            (true, "")
        } else if self.study.element == Element::B31 {
            (self.beam.ready(), "上面標示的塊不能用樑，請切開或改用其他元素")
        } else if shell {
            (self.study.shell.ready(&self.scene, self.shell.plates.as_ref(), free), if self.study.shell.middle { "這個零件還不能自動抽中面" } else { "先指定殼面；標示的面要再切割" })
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
        let turns = self.study.element.turns();
        if self.study.element == Element::B31 {
            ui.weak("端面的條件作用在桿件的端點，側面的條件分布在那一段");
        } else if turns {
            ui.weak("沒有切網格的面（例如端面），條件會作用在它和殼面的交線上");
        }
        let mut new = None;
        ui.add_enabled_ui(n > 0, |ui| {
            ui.horizontal(|ui| {
                for (on, name) in self.fix.iter_mut().zip(["X 向", "Y 向", "Z 向"]) {
                    ui.checkbox(on, name);
                }
                if turns {
                    ui.checkbox(&mut self.clamp, "轉角").on_hover_text("勾選是固定端，不勾是鉸接");
                }
                let clamp = turns && self.clamp;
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
            if !self.study.element.linear_only() && self.study.method == Method::Explicit {
                ui.horizontal(|ui| {
                    for (c, name) in self.velocity.iter_mut().zip(["Vx", "Vy", "Vz"]) {
                        let label = ui.label(name).id;
                        ui.add(DragValue::new(c).speed(0.1)).labelled_by(label);
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("m/s，作用在整個零件");
                    if ui.button("加初速度").on_hover_text("分析開始時零件已經在動，用來模擬碰撞或掉落").clicked() {
                        new = Some(Kind::Velocity(self.velocity));
                    }
                });
            }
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
        if self.study.element.linear_only() {
            ui.weak(format!("{} 目前只能做線性靜力分析", self.study.element.name()));
        } else {
            let mut changed = dynamic::settings(ui, &mut self.study.method, &mut self.study.dynamic);
            if self.study.method == Method::Static {
                changed |= nonlinear::settings(ui, &mut self.study.nonlinear, self.study.contact.on);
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
        let missing = if !self.meshed() {
            Some("還沒切網格")
        } else {
            self.study.missing()
        };
        let solving = self.solving.is_some() || self.shell.solving.is_some() || self.beam.solving.is_some();
        ui.horizontal(|ui| {
            if ui.add_enabled(missing.is_none() && wrong.is_none() && !solving, Button::new("開始分析")).clicked() {
                self.solve(ui.ctx());
            }
            if solving {
                ui.spinner();
                let stoppable = self.study.method == Method::Explicit || self.study.iterates();
                if self.solving.is_some() && stoppable && ui.button("停止").clicked() {
                    self.solving = None;
                    self.message = "已停止計算".into();
                }
            } else if let Some(why) = missing {
                ui.weak(why);
            }
        });
        self.dirty |= self.shell.result_tools(ui, self.study.shell.middle);
        self.dirty |= self.beam.result_tools(ui);
        if let Some(r) = &mut self.results {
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
            if !r.curve.is_empty() {
                nonlinear::curve(ui, &r.curve, r.shown);
            }
        }
    }

    fn abaqus_tools(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            let meshed = self.meshed();
            if ui.add_enabled(meshed, Button::new("匯出 .inp…"))
                .on_hover_text("網格、材料、拘束與載重都和這裡相同").on_disabled_hover_text("還沒切網格").clicked()
                && let Some(path) = files::ask_where("Abaqus 輸入檔", "inp", format!("{}.inp", abaqus::job_name(&self.name)))
            {
                self.export_abaqus(&path);
            }
            let solved = self.solved();
            if ui.add_enabled(solved, Button::new("比對結果…"))
                .on_hover_text("選 Abaqus 算完的 .dat，或用 odb_to_csv.py 轉出的 .csv").on_disabled_hover_text("先在這裡算完").clicked()
            {
                self.ask_file(Purpose::Compare, ui.ctx());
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
            if let Some(r) = &self.beam.results {
                legend(ui, rect, r.field.name(), r.range);
            }
        }
        self.view_buttons(ui, rect);
    }

    fn view_buttons(&mut self, ui: &mut Ui, rect: Rect) {
        let area = Rect::from_min_size(rect.right_top() + vec2(-190.0, 8.0), vec2(182.0, 24.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(area).layout(egui::Layout::right_to_left(egui::Align::Center)), |ui| {
            for (view, name, ready) in [
                (View::Result, "結果", self.solved()),
                (View::Mesh, "網格", self.meshed()),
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
    /// 網頁版離開頁面前，要從外面查有沒有還沒存的修改。
    #[cfg(target_arch = "wasm32")]
    fn as_any_mut(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }

    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        self.receive();
        self.take_files();
        #[cfg(target_arch = "wasm32")]
        crate::web::announce(&self.message);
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

/// 四面體的節點太多時的提醒。實際量過：七萬個節點需要 4.7 GB，而瀏覽器最多只能用 4 GB。
fn too_many(nodes: usize, size: f64) -> String {
    const COMFORTABLE: f64 = 40_000.0;
    if nodes < 60_000 {
        return String::new();
    }
    let better = size * (nodes as f64 / COMFORTABLE).cbrt();
    format!("。注意：節點很多，分析會很久而且可能記憶體不足，建議元素大小用 {} mm 以上", (10.0 * better).ceil() / 10.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{BEAM, BLOCKS, click, face, painted, panel, window};
    use egui_kittest::{Harness, kittest::{NodeT, Queryable}};
    use fem_core::Error;
    use std::sync::mpsc::channel;

    type Window = Harness<'static, App>;

    const TOP: P3 = [50.0, 10.0, 10.0];
    const LEFT: P3 = [0.0, 10.0, 5.0];
    const RIGHT: P3 = [100.0, 10.0, 5.0];

    /// 載入 100×20×10 的方樑。
    fn beam() -> Window {
        let mut h = window();
        h.state_mut().import("方樑", BEAM);
        h.run();
        h
    }

    /// 左端固定、右端受力，元素大小 5。
    fn loaded() -> Window {
        let mut h = beam();
        let a = h.state_mut();
        a.seeds.size = 5.0;
        a.study.conditions = vec![
            Condition { kind: Kind::Fix([true; 3]), faces: vec![face(&a.scene, LEFT)] },
            Condition { kind: Kind::Force([0.0, 0.0, -1000.0]), faces: vec![face(&a.scene, RIGHT)] },
        ];
        a.build_mesh();
        assert!(a.mesh.is_some(), "{}", a.message);
        h.run();
        h
    }

    fn wait(a: &mut App) {
        while a.solving.is_some() || a.shell.solving.is_some() || a.beam.solving.is_some() {
            a.receive();
            std::thread::yield_now();
        }
    }

    fn solved() -> Window {
        let mut h = loaded();
        h.state_mut().solve(&egui::Context::default());
        wait(h.state_mut());
        h.run();
        h
    }

    /// 在工具列外單獨顯示一部分介面，不會捲到看不見。
    fn only(app: App, show: impl FnMut(&mut Ui, &mut App) + 'static) -> Window {
        let mut h = panel([400.0, 900.0], show, app);
        h.run();
        h
    }

    /// 從選單換元素。
    fn choose(h: &mut Window, element: Element) {
        h.get_by_role(egui::accesskit::Role::ComboBox).click();
        h.run();
        click(h, &format!("{}：{}", element.name(), element.about()));
    }

    fn select(a: &mut App, at: P3) {
        let id = face(&a.scene, at);
        a.scene.selection = vec![crate::scene::Selection { id, point: at, normal: [0.0, 0.0, 1.0] }];
    }

    fn x(at: f64) -> Cut {
        Cut::Plane { origin: [at, 0.0, 0.0], normal: [1.0, 0.0, 0.0] }
    }

    /// 由上往下看，1 mm 是 5 點。
    fn above(p: P3) -> Pos2 {
        pos2(5.0 * p[0] as f32, 5.0 * p[1] as f32)
    }

    fn temporary(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!("femcraft-app-{}-{name}", std::process::id()))
    }

    #[test]
    fn new_starts_empty() {
        let h = window();
        assert!(h.state().scene.parts.is_empty() && h.state().view == View::Geometry);
        h.get_by_label("還沒有模型");
        h.get_by_label("開啟 STEP 檔，或從範例開始");
    }

    #[test]
    fn open_reads_step_and_projects() {
        let (step, project) = (temporary("零件.step"), temporary("open.femcraft"));
        std::fs::write(&step, BEAM).unwrap();
        let mut h = loaded();
        h.state_mut().save(&project);
        let mut h2 = window();
        let a = h2.state_mut();
        a.open(&step);
        assert_eq!((a.scene.parts.len(), a.path.is_none(), a.study.conditions.len()), (1, true, 0));
        a.open(&project);
        assert_eq!((a.path.as_ref(), a.study.conditions.len(), a.seeds.size), (Some(&project), 2, 5.0));
        std::fs::write(&project, "壞掉").unwrap();
        a.open(&project);
        assert!(a.message.starts_with("無法開啟") && a.study.conditions.len() == 2, "失敗時維持原狀");
        std::fs::remove_file(&step).unwrap();
        std::fs::remove_file(&project).unwrap();
        a.open(&step);
        assert!(a.message.starts_with("無法開啟"));
    }

    /// 瀏覽器選檔時已經讀好內容，硬碟上沒有這個檔案。`ask_file` 會跳出系統視窗，只測後面的流程。
    #[test]
    fn take_files_opens_and_compares_given_content() {
        let mut h = solved();
        let project = serde_json::to_vec(&Project::capture(&h.state().scene, &h.state().study, &h.state().seeds)).unwrap();
        let file = |name: &str, bytes: &[u8]| Chosen { path: name.into(), bytes: Some(bytes.to_vec()) };
        let a = h.state_mut();
        a.inbox.put(Purpose::Compare, file("a.csv", b"time,component,label,point,section,value\n1.0,U3,1,0,0,5.0\n"));
        a.take_files();
        assert!(a.comparison.is_some(), "{}", a.message);
        a.mark_saved();
        a.inbox.put(Purpose::Open, file("樑.STEP", BEAM.as_bytes()));
        h.run();
        let a = h.state_mut();
        assert_eq!((a.name.as_str(), a.study.conditions.len()), ("樑", 0));
        a.open_file(&file("存檔.femcraft", &project));
        assert_eq!((a.name.as_str(), a.study.conditions.len()), ("存檔", 2));
        a.study.nu = 0.1;
        a.inbox.put(Purpose::Open, file("樑.STEP", BEAM.as_bytes()));
        h.run();
        h.get_by_label("「存檔」有還沒存的修改");
    }

    /// `web/test.mjs` 在瀏覽器裡算同樣的題目，也要得到同樣的說明，所以兩邊的結果一致。
    #[test]
    fn desktop_and_browser_give_the_same_answers() {
        let cases: Vec<serde_json::Value> = serde_json::from_str(include_str!("../../../web/cases.json")).unwrap();
        for mut case in cases {
            case["project"]["step"] = if case["step"] == "two_blocks" { BLOCKS } else { BEAM }.into();
            let mut h = window();
            let a = h.state_mut();
            a.open_file(&Chosen { path: "a.femcraft".into(), bytes: Some(case["project"].to_string().into_bytes()) });
            a.build_mesh();
            a.solve(&egui::Context::default());
            wait(a);
            assert_eq!(a.message, case["expected"], "{}", case["name"]);
        }
    }

    #[test]
    fn import_resets_the_study() {
        let mut h = loaded();
        let a = h.state_mut();
        a.path = Some("舊.femcraft".into());
        a.import("新", BEAM);
        assert_eq!((a.message.as_str(), a.name.as_str()), ("已讀入 新，共 1 個實體", "新"));
        assert!(a.study.conditions.is_empty() && a.path.is_none() && a.mesh.is_none());
        assert_eq!(a.seeds.size, 2.0);
        a.import("壞", "不是 STEP");
        assert!(a.message.starts_with("壞：") && a.name == "新");
    }

    #[test]
    fn save_and_save_somewhere_write_the_file() {
        let path = temporary("save.femcraft");
        let mut h = beam();
        let a = h.state_mut();
        a.save(&path);
        assert!(a.message.starts_with("已存到") && a.path.as_ref() == Some(&path));
        std::fs::remove_file(&path).unwrap();
        a.save_somewhere();
        assert!(path.exists(), "存過的就存到同一個地方");
        std::fs::remove_file(&path).unwrap();
        a.save(&temporary("沒有這個資料夾").join("a.femcraft"));
        assert!(a.message.starts_with("存檔失敗") && a.path.as_ref() == Some(&path));
    }

    #[test]
    fn model_replaced_aims_the_camera() {
        let mut h = beam();
        let a = h.state_mut();
        (a.camera.target, a.offset, a.axis) = ([999.0; 3], 0.0, 1);
        a.model_replaced();
        assert!(fem_geom::distance(a.camera.target, [50.0, 10.0, 5.0]) < 1e-9 && (a.offset - 10.0).abs() < 1e-9);
    }

    #[test]
    fn changes_make_later_steps_outdated() {
        let mut h = solved();
        let a = h.state_mut();
        assert!(a.view == View::Result && a.results.is_some());
        a.study_changed();
        assert!(a.results.is_none() && a.mesh.is_some() && a.view == View::Mesh);
        a.mesh_outdated();
        assert!(a.mesh.is_none() && a.view == View::Geometry);
        a.seeds.edges.insert((0, 0), 3);
        a.pick = Pick::Along;
        a.geometry_changed();
        assert!(a.seeds.edges.is_empty() && a.pick == Pick::Face);
    }

    #[test]
    fn carry_conditions_follows_and_drops_faces() {
        let mut h = loaded();
        let a = h.state_mut();
        a.study.conditions[0].faces = vec![face(&a.scene, TOP)];
        a.study.conditions[1].faces.clear();
        a.study.shell.faces = vec![face(&a.scene, TOP)];
        let old = a.scene.parts.clone();
        a.scene.cut(x(30.0)).unwrap();
        a.carry_conditions(&old);
        assert_eq!(a.study.conditions.iter().map(|c| c.faces.len()).collect::<Vec<_>>(), [2]);
        assert_eq!(a.study.shell.faces.len(), 2);
    }

    #[test]
    fn show_asks_for_a_redraw() {
        let mut h = beam();
        assert!(!h.state().dirty);
        h.state_mut().show(View::Mesh);
        assert!(h.state().dirty && h.state().view == View::Mesh);
    }

    #[test]
    fn cut_explains_what_happened() {
        let mut h = beam();
        let a = h.state_mut();
        a.seeds.edges.insert((0, 0), 3);
        let mut run = |cut: Cut| {
            a.cut(cut);
            a.message.clone()
        };
        assert_eq!(run(x(500.0)), "沒有切到任何實體");
        assert!(run(Cut::EdgePoint { point: [40.0, 0.0, 10.0] }).starts_with("已在邊上加點"));
        assert_eq!(run(x(30.0)), "已切割，現在有 2 塊，指定的邊份數已清除，請重新設定");
        assert_eq!(run(Cut::FaceLine { from: [40.0, 0.0, 10.0], to: [60.0, 20.0, 10.0] }), "已在面上畫線");
        assert!(run(Cut::EdgePoint { point: [10.0, 10.0, 10.0] }).starts_with("切割失敗，模型維持原狀"));
    }

    #[test]
    fn build_mesh_for_solids_and_shells() {
        let mut h = loaded();
        let a = h.state_mut();
        assert_eq!((a.mesh.as_ref().unwrap().mesh.hexes.len(), a.boundary.len()), (160, 2 * (80 + 40 + 8)));
        assert!(a.view == View::Mesh);
        a.seeds.size = 0.0;
        a.build_mesh();
        assert_eq!(a.message, "元素大小必須大於 0");
        a.seeds.size = 5.0;
        a.study.element = Element::S4R;
        a.build_mesh();
        assert_eq!(a.message, "還沒指定要用殼元素的面");
        a.study.shell.faces = vec![face(&a.scene, TOP)];
        a.build_mesh();
        assert!(a.shell.mesh.is_some() && a.message.starts_with("80 個元素"));
    }

    /// 切割後，個別指定的厚度跟著面走；匯入別的零件就清掉。
    #[test]
    fn custom_thickness_follows_cuts_and_is_cleared_on_import() {
        let mut h = loaded();
        let a = h.state_mut();
        let custom = |a: &App| a.study.shell.custom.iter().map(|c| (c.thickness, c.faces.len())).collect::<Vec<_>>();
        a.study.shell.custom = vec![crate::shell::Custom { thickness: 3.0, faces: vec![face(&a.scene, TOP)] }];
        let old = a.scene.parts.clone();
        a.scene.cut(x(30.0)).unwrap();
        a.carry_conditions(&old);
        assert_eq!(custom(a), [(3.0, 2)]);
        a.shell.plates = Some(Err("舊的".into()));
        a.geometry_changed();
        assert!(a.shell.plates.is_none(), "形狀變了，板要重新找");
        a.import("新", BEAM);
        assert_eq!(custom(a), []);
    }

    #[test]
    fn solve_starts_only_with_a_valid_model() {
        let mut h = beam();
        let ctx = egui::Context::default();
        h.state_mut().solve(&ctx);
        assert!(h.state().solving.is_none(), "還沒切網格");
        let mut h = loaded();
        let a = h.state_mut();
        a.study.e = -1.0;
        a.solve(&ctx);
        assert!(a.solving.is_none() && a.message.starts_with("材料參數不合理"));
        a.study.e = 210_000.0;
        a.solve(&ctx);
        assert!(a.solving.is_some() && a.message == "計算中…");
    }

    #[test]
    fn receive_shows_progress_and_failures() {
        let mut h = loaded();
        let a = h.state_mut();
        let (send, receive) = channel();
        a.solving = Some(receive);
        a.message.clear();
        a.receive();
        assert!(a.message.is_empty(), "還沒有消息");
        for (update, text) in [
            (Update::Progress(0.0, std::time::Duration::ZERO), "計算中… 0%"),
            (Update::Loading(fem_core::Trial { done: 0.0, target: 0.1, iteration: 1 }), "計算中… 已加到載重的 0%"),
        ] {
            send.send(update).unwrap();
            a.receive();
            assert!(a.message.starts_with(text) && a.solving.is_some(), "{}", a.message);
        }
        send.send(Update::Done(Err(Error::Singular))).unwrap();
        a.receive();
        assert!(a.solving.is_none() && a.results.is_none() && a.message == Error::Singular.to_string());
        a.solving = Some(channel().1);
        a.receive();
        assert!(a.solving.is_none() && a.message == study::STOPPED);
    }

    /// 三種分析的結果都要整理成可以顯示的樣子。
    #[test]
    fn receive_prepares_every_kind_of_result() {
        let mut h = loaded();
        let a = h.state_mut();
        let ctx = egui::Context::default();
        a.solve(&ctx);
        wait(a);
        let r = a.results.as_ref().unwrap();
        assert!(r.states.len() == 1 && r.curve.is_empty() && r.scale >= 1.0 && a.view == View::Result);
        assert!(a.message.starts_with("計算完成，最大位移 "), "{}", a.message);

        a.study.nonlinear = nonlinear::Nonlinear { plastic: true, large: true, increments: 2, ..Default::default() };
        a.solve(&ctx);
        wait(a);
        let r = a.results.as_ref().unwrap();
        assert_eq!(r.states.iter().map(|s| s.title.as_str()).collect::<Vec<_>>(), ["載重 0.0%", "載重 50.0%", "載重 100.0%"]);
        assert_eq!((r.curve.len(), r.shown, r.states[2].nodal_plastic.len()), (3, 2, r.values.len()));

        a.study.method = Method::Explicit;
        a.study.dynamic.duration = 0.02;
        a.solve(&ctx);
        wait(a);
        let r = a.results.as_ref().unwrap();
        assert!(r.states.len() > 2 && r.states[0].title == "t = 0.0000 ms" && r.curve.is_empty());
        assert!(a.message.contains("步，每步"), "{}", a.message);
    }

    /// 底座底面固定，方塊放在上面。
    fn blocks(contact: bool) -> App {
        let mut a = beam().into_state();
        a.import("blocks", BLOCKS);
        a.seeds.size = 10.0;
        a.study.contact.on = contact;
        a.study.conditions.push(Condition { kind: Kind::Fix([true; 3]), faces: vec![face(&a.scene, [30.0, 30.0, 0.0])] });
        a.build_mesh();
        a
    }

    #[test]
    fn parts_of_different_size_are_meshed_only_with_contact() {
        let a = blocks(false);
        assert!(a.mesh.is_none() && a.message.contains("改成「接觸」"), "{}", a.message);
        let mut a = blocks(true);
        assert_eq!(a.mesh.as_ref().unwrap().mesh.hexes.len(), 6 * 6 * 2 + 8, "{}", a.message);
        // 換零件後要回到預設。
        a.import("beam", BEAM);
        assert!(!a.study.contact.on);
    }

    #[test]
    fn contact_results_have_the_pressure() {
        let mut a = blocks(true);
        let ctx = egui::Context::default();
        let top = face(&a.scene, [30.0, 30.0, 40.0]);
        a.study.conditions.push(Condition { kind: Kind::Pressure(10.0), faces: vec![top] });
        a.study.nonlinear.increments = 2;
        a.solve(&ctx);
        wait(&mut a);
        let r = a.results.as_ref().unwrap_or_else(|| panic!("{}", a.message));
        assert_eq!((r.states.len(), r.shown), (3, 2));
        assert!(Field::Contact.available(&r.states[2]) && a.message.contains("。最大接觸壓力 "), "{}", a.message);

        // 只畫一個零件：方塊每面 4 格，共 24 格。
        a.redraw();
        let all = a.drawing.surface.len();
        a.results.as_mut().unwrap().only = Some(1);
        a.redraw();
        assert_eq!((all, a.drawing.surface.len()), ((6 * 6 * 2 + 4 * 6 * 2 + 24) * 6, 24 * 6));

        // 往旁邊推，沒有摩擦就會滑走。
        a.study.conditions[1].kind = Kind::Force([500.0, 0.0, -100.0]);
        a.solve(&ctx);
        wait(&mut a);
        assert!(a.message.contains("滑"), "{}", a.message);

        // 往下撞，再彈開。
        a.study.conditions[1].kind = Kind::Velocity([0.0, 0.0, -2.0]);
        a.study.method = Method::Explicit;
        a.study.dynamic.duration = 0.05;
        a.solve(&ctx);
        wait(&mut a);
        let r = a.results.as_ref().unwrap_or_else(|| panic!("{}", a.message));
        assert_eq!(r.scale, 1.0);
        assert_eq!(r.shown, contact::hardest(&r.states).unwrap().0);
        assert!(a.message.contains("。最大接觸壓力 ") && !a.message.contains("注意"), "{}", a.message);
    }

    #[test]
    fn redraw_follows_the_view() {
        let mut h = solved();
        let a = h.state_mut();
        let mut run = |view: View| {
            let before = a.version;
            a.show(view);
            a.redraw();
            assert!(!a.dirty && a.version == before + 1 && a.drawing.version == a.version);
            (a.drawing.surface.len(), a.drawing.surface.iter().any(|v| v.value >= 0.0))
        };
        let faces = 2 * (80 + 40 + 8);
        assert_eq!(run(View::Geometry), (12 * 3, false));
        assert_eq!(run(View::Mesh), (6 * faces, false));
        assert_eq!(run(View::Result), (6 * faces, true));
        // 殼的網格。
        a.study.element = Element::S4R;
        a.study.shell.faces = vec![face(&a.scene, TOP)];
        a.mesh_outdated();
        a.build_mesh();
        a.redraw();
        assert_eq!(a.drawing.surface.len(), 80 * 6);
    }

    #[test]
    fn tools_load_samples_and_list_the_steps() {
        let mut h = only(window().into_state(), |ui, a| a.tools(ui));
        h.get_by_label("還沒有模型");
        click(&mut h, "範例");
        click(&mut h, "方樑");
        assert_eq!(h.state().name, "方樑");
        ["1. 切割", "2. 網格", "3. 拘束與載重", "4. 分析"].iter().for_each(|t| { h.get_by_label(t); });
    }

    #[test]
    fn cut_tools_cut_and_undo() {
        let mut h = only(beam().into_state(), |ui, a| a.cut_tools(ui));
        click(&mut h, "Y");
        assert_eq!((h.state().axis, h.state().offset), (1, 10.0));
        click(&mut h, "在此切割");
        assert_eq!(h.state().scene.parts.len(), 2);
        h.get_by_label("第 2 塊：10000.0 mm³");
        click(&mut h, "復原切割");
        assert_eq!((h.state().scene.parts.len(), h.state().message.as_str()), (1, "已復原"));
        click(&mut h, "點三個頂點切割");
        assert!(h.state().pick == Pick::Vertex(Vec::new()));
        click(&mut h, "點三個頂點切割");
        assert!(h.state().pick == Pick::Face);
        let a = h.state_mut();
        a.cut(x(40.0));
        a.scene.undo();
        select(a, TOP);
        a.scene.selection[0].point = [50.0, 10.0, 4.0];
        h.run();
        click(&mut h, "沿選取的面切割");
        assert_eq!(h.state().scene.parts.len(), 2);
    }

    #[test]
    fn mesh_tools_seed_edges_and_mesh() {
        let mut h = only(beam().into_state(), |ui, a| a.mesh_tools(ui));
        h.state_mut().seeds.size = 5.0;
        click(&mut h, "選邊指定份數");
        assert!(h.state().pick == Pick::Edge(Vec::new()));
        h.state_mut().pick = Pick::Edge(vec![(0, 0)]);
        h.run();
        click(&mut h, "設定");
        assert_eq!(h.state().seeds.edges, [((0, 0), 4)].into());
        click(&mut h, "清除");
        assert!(h.state().seeds.edges.is_empty());
        click(&mut h, "切網格");
        assert!(h.state().mesh.is_some());
        choose(&mut h, Element::S4R);
        assert!(h.state().study.element == Element::S4R && h.state().mesh.is_none(), "換成殼要重切");
        h.get_by_label("已指定 0 個殼面");
    }

    /// 新元素從選單、切網格、分析到結果畫面都要能用，撓度也要接近樑理論。
    #[test]
    fn every_new_element_reaches_a_result() {
        // 1000·100³/3EI 加上剪力變形，EI = 210000·20·1000/12。
        let want = 0.9524 + 0.0074;
        for (element, tolerance) in [(Element::C3D10, 0.02), (Element::C3D4, 0.5), (Element::S3R, 0.03), (Element::B31, 0.01)] {
            let mut h = only(loaded().into_state(), |ui, a| a.mesh_tools(ui));
            choose(&mut h, element);
            let a = h.state_mut();
            assert!(a.study.element == element && !a.meshed(), "要重切");
            a.study.shell = shell::Shell { thickness: 10.0, faces: vec![face(&a.scene, TOP)], ..Default::default() };
            a.study.conditions[0].kind = Kind::Clamp([true; 3]);
            h.run();
            click(&mut h, "切網格");
            let a = h.state_mut();
            assert!(a.meshed() && a.view == View::Mesh, "{}", a.message);
            a.redraw();
            assert!(!a.drawing.surface.is_empty());
            a.solve(&egui::Context::default());
            wait(a);
            assert!(a.solved() && a.view == View::Result, "{}", a.message);
            a.redraw();
            assert!(a.drawing.surface.iter().any(|v| v.value > 0.5));
            let got: f64 = a.message.split("最大位移 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
            assert!((got / want - 1.0).abs() < tolerance, "{} {got} 應為 {want}", element.name());
        }
    }

    /// 階梯軸不必切割就能切四面體；當成樑則要說明原因。
    #[test]
    fn free_meshing_and_members_are_explained() {
        let mut h = only(window().into_state(), |ui, a| { a.cut_tools(ui); a.mesh_tools(ui) });
        h.state_mut().import("軸", crate::testing::SHAFT);
        h.run();
        h.get_by_label_contains("要再切割");
        assert!(h.get_by_label("切網格").accesskit_node().is_disabled());
        choose(&mut h, Element::C3D4);
        assert!(h.query_by_label_contains("要再切割").is_none() && !h.get_by_label("切網格").accesskit_node().is_disabled());
        choose(&mut h, Element::B31);
        h.run();
        h.get_by_label_contains("不是等斷面的直桿");
        assert!(h.get_by_label("切網格").accesskit_node().is_disabled());
        h.state_mut().import("樑", BEAM);
        h.run();
        h.get_by_label_contains("矩形 ");
    }

    #[test]
    fn mesh_tools_offer_contact_only_for_several_parts() {
        let h = only(beam().into_state(), |ui, a| a.mesh_tools(ui));
        assert!(h.query_by_label("零件之間").is_none());
        let mut h = only(blocks(true), |ui, a| a.mesh_tools(ui));
        assert!(h.state().mesh.is_some());
        click(&mut h, "黏在一起");
        assert!(!h.state().study.contact.on && h.state().mesh.is_none(), "網格要重切");
        h.state_mut().study.element = Element::S4R;
        h.run();
        assert!(h.query_by_label("零件之間").is_none());
    }

    #[test]
    fn condition_tools_add_and_remove() {
        let mut h = only(beam().into_state(), |ui, a| a.condition_tools(ui));
        h.get_by_label("先點選面（⌘ 或 Ctrl 可選多個）");
        for (button, want) in [
            ("固定", Kind::Fix([true, false, true])),
            ("加壓力", Kind::Pressure(10.0)),
            ("加合力", Kind::Force([0.0, 0.0, -1000.0])),
        ] {
            select(h.state_mut(), TOP);
            h.run();
            if button == "固定" {
                click(&mut h, "Y 向");
            }
            click(&mut h, button);
            assert_eq!(h.state().study.conditions.last().unwrap().kind, want);
            assert!(h.state().scene.selection.is_empty());
        }
        h.get_all_by_label("刪除").nth(1).unwrap().click();
        h.run();
        assert!(h.state().study.conditions.iter().all(|c| !matches!(c.kind, Kind::Pressure(_))));
        // 初速度只用在動態分析。
        select(h.state_mut(), TOP);
        h.run();
        assert!(h.query_by_label("加初速度").is_none());
        h.state_mut().study.method = Method::Explicit;
        h.run();
        click(&mut h, "加初速度");
        assert_eq!(h.state().study.conditions.last().unwrap().kind, Kind::Velocity([0.0, 0.0, -1.0]));
        // 殼的固定端預設連轉角一起固定。
        h.state_mut().study.element = Element::S4R;
        select(h.state_mut(), TOP);
        h.run();
        click(&mut h, "固定");
        assert!(matches!(h.state().study.conditions.last().unwrap().kind, Kind::Clamp(_)));
    }

    #[test]
    fn solve_tools_say_what_is_missing() {
        let mut h = only(beam().into_state(), |ui, a| a.solve_tools(ui));
        h.get_by_label("還沒切網格");
        let a = h.state_mut();
        a.seeds.size = 5.0;
        a.build_mesh();
        h.run();
        h.get_by_label("還沒設定固定的面");
        let a = h.state_mut();
        a.study.conditions.push(Condition { kind: Kind::Fix([true; 3]), faces: vec![face(&a.scene, LEFT)] });
        h.run();
        h.get_by_label("還沒設定載重");
        let a = h.state_mut();
        a.study.conditions.push(Condition { kind: Kind::Pressure(1.0), faces: vec![face(&a.scene, TOP)] });
        a.study.nonlinear = nonlinear::Nonlinear { plastic: true, table: Vec::new(), ..Default::default() };
        h.run();
        h.get_by_label_contains("降伏應力表不合理");
        h.state_mut().study.nonlinear = nonlinear::Nonlinear { large: true, ..Default::default() };
        h.run();
        h.get_by_label("開始分析").click();
        h.run_steps(2);
        assert!(h.state().solving.is_some());
        h.get_by_label("停止").click();
        h.run_steps(2);
        assert!(h.state().solving.is_none() && h.state().message == "已停止計算");
    }

    #[test]
    fn solve_tools_hide_the_other_parts() {
        let mut a = blocks(true);
        let top = face(&a.scene, [30.0, 30.0, 40.0]);
        a.study.conditions.push(Condition { kind: Kind::Pressure(10.0), faces: vec![top] });
        a.study.nonlinear.increments = 1;
        a.solve(&egui::Context::default());
        wait(&mut a);
        let mut h = only(a, |ui, a| a.solve_tools(ui));
        click(&mut h, "零件");
        h.state_mut().dirty = false;
        click(&mut h, "只看第 1 個");
        assert!(h.state().results.as_ref().unwrap().only == Some(0) && h.state().dirty);
    }

    #[test]
    fn solve_tools_switch_the_field() {
        let mut h = only(solved().into_state(), |ui, a| a.solve_tools(ui));
        click(&mut h, "顯示");
        assert!(h.query_by_label("塑性應變 PEEQ").is_none(), "沒有塑性就不列出來");
        click(&mut h, "位移大小 (mm)");
        assert!(h.state().results.as_ref().unwrap().field == Field::Displacement && h.state().dirty);
    }

    #[test]
    fn viewport_picks_and_turns() {
        let mut h = beam();
        let at = pos2(740.0, 330.0);
        h.hover_at(at);
        h.drag_at(at);
        h.drop_at(at);
        h.run();
        assert_eq!(h.state().scene.selection.iter().map(|s| s.id).collect::<Vec<_>>(), [face(&h.state().scene, TOP)]);
        let yaw = h.state().camera.yaw;
        h.hover_at(at);
        h.drag_at(at);
        h.run();
        h.hover_at(at + vec2(80.0, 0.0));
        h.drop_at(at + vec2(80.0, 0.0));
        h.run();
        assert!(h.state().camera.yaw < yaw);
        assert_eq!(h.state().scene.selection.len(), 1, "拖曳不是點選");
    }

    #[test]
    fn view_buttons_wait_for_content() {
        let show = |ui: &mut Ui, a: &mut App| a.view_buttons(ui, Rect::from_min_size(pos2(0.0, 0.0), vec2(300.0, 100.0)));
        let mut h = only(beam().into_state(), show);
        click(&mut h, "網格");
        assert!(h.state().view == View::Geometry, "還沒有網格");
        let mut h = only(solved().into_state(), show);
        click(&mut h, "網格");
        assert!(h.state().view == View::Mesh);
        click(&mut h, "結果");
        assert!(h.state().view == View::Result);
        click(&mut h, "幾何");
        assert!(h.state().view == View::Geometry);
    }

    #[test]
    fn pick_vertex_collects_three_points() {
        let mut h = beam();
        let a = h.state_mut();
        a.pick = Pick::Vertex(Vec::new());
        a.pick_vertex(pos2(250.0, 50.0), &above);
        assert_eq!(a.message, "這裡沒有頂點，請點白色圓點");
        a.pick_vertex(pos2(3.0, 2.0), &above);
        assert!(a.pick == Pick::Vertex(vec![[0.0, 0.0, 10.0]]), "上下重疊時選靠近觀看者的");
        assert_eq!(a.message, "已點 1 個頂點，還要 2 個");
        a.pick_vertex(pos2(0.0, 0.0), &above);
        a.pick_vertex(pos2(500.0, 100.0), &above);
        assert_eq!(a.message, "這三點在同一條線上，請重新點三個頂點");
        // 對角線的鉛直面把樑分成兩半。
        let side = |p: P3| pos2(5.0 * p[0] as f32, 5.0 * p[1] as f32 + 200.0 * p[2] as f32);
        for at in [pos2(0.0, 0.0), pos2(0.0, 2000.0), pos2(500.0, 100.0)] {
            a.pick_vertex(at, &side);
        }
        assert_eq!(a.message, "已切割，現在有 2 塊");
    }

    #[test]
    fn nearest_edge_prefers_the_front() {
        let h = beam();
        let ((p, e), on) = h.state().nearest_edge(pos2(200.0, 3.0), &above).unwrap();
        assert!(fem_geom::distance(on, [40.0, 0.0, 10.0]) < 1e-6);
        assert!(h.state().scene.parts[p].solid.edge_distance(e, on).unwrap() < 1e-9);
        assert!(h.state().nearest_edge(pos2(200.0, 50.0), &above).is_none());
    }

    #[test]
    fn pick_edge_adds_and_toggles() {
        let mut h = beam();
        let a = h.state_mut();
        a.pick = Pick::Edge(Vec::new());
        let count = |a: &App| if let Pick::Edge(e) = &a.pick { e.len() } else { 99 };
        a.pick_edge(pos2(200.0, 0.0), &above, false);
        a.pick_edge(pos2(200.0, 100.0), &above, true);
        assert_eq!((count(a), a.message.as_str()), (2, "已選 2 條邊"));
        a.pick_edge(pos2(200.0, 0.0), &above, true);
        assert_eq!(count(a), 1);
        a.pick_edge(pos2(200.0, 50.0), &above, false);
        assert_eq!(count(a), 0, "點空白處清除");
    }

    #[test]
    fn describe_selection_names_the_last_face() {
        let mut h = beam();
        let a = h.state_mut();
        assert_eq!(a.describe_selection(), "沒有選到面");
        select(a, TOP);
        let f = a.scene.selection[0].id.1 + 1;
        assert_eq!(a.describe_selection(), format!("選到第 1 塊的第 {f} 面（平面），共選 1 個面"));
    }

    /// 色階要涵蓋所有時刻，播放時顏色才能互相比較。
    #[test]
    fn choose_uses_one_range_for_all_states() {
        let state = |u: f64| State { title: String::new(), displacement: vec![[u, 0.0, 0.0]], nodal_stress: vec![[0.0; 6]], ..State::default() };
        let mut h = solved();
        let r = h.state_mut().results.as_mut().unwrap();
        (r.states, r.shown) = (vec![state(1.0), state(5.0), state(3.0)], 2);
        r.choose(Field::Displacement);
        assert_eq!((r.field, r.values.as_slice(), r.range), (Field::Displacement, [3.0].as_slice(), [1.0, 5.0]));
    }

    #[test]
    fn legend_lists_values_from_high_to_low() {
        let mut h = panel([300.0, 400.0], |ui, range: &mut [f64; 2]| legend(ui, ui.max_rect(), "名稱", *range), [0.0, 120.0]);
        h.run();
        let text = painted(&h);
        assert_eq!((text.len(), text[0].as_str(), text[1].as_str(), text[2].as_str()), (2 + contour::BANDS, "名稱", "120.0", "110.0"));
        assert_eq!(text.last().unwrap(), "0.0");
    }

    #[test]
    fn number_chooses_digits_by_size() {
        assert_eq!(number(5.0, 0.0), "0");
        assert_eq!(number(12.3456, 123.0), "12.3");
        assert_eq!(number(0.012345, 0.02), "0.01235");
        assert_eq!(number(-1e-14, 1.0), "0.000");
        assert_eq!(number(12_345.6, 99_999.0), "1.235e4");
    }

    #[test]
    fn nice_rounds_down_to_1_2_5() {
        assert_eq!([1.0, 1.9, 2.0, 4.99, 70.0].map(nice), [1.0, 1.0, 2.0, 2.0, 50.0]);
        assert!((nice(0.003) - 0.002).abs() < 1e-15);
    }

    #[test]
    fn too_many_suggests_a_size() {
        assert_eq!(too_many(59_999, 2.0), "");
        assert!(too_many(320_000, 2.0).contains("用 4 mm 以上"));
    }

    #[test]
    fn middle_of_a_box() {
        assert_eq!(middle([[0.0, 1.0, 2.0], [4.0, 5.0, 10.0]], 2), 6.0);
    }

    #[test]
    fn ui_shows_the_time_bar_only_for_several_states() {
        let mut h = solved();
        assert!(h.query_by_label("播放").is_none());
        let a = h.state_mut();
        let r = a.results.as_mut().unwrap();
        let n = r.values.len();
        r.states.insert(0, State { title: "一開始".into(), displacement: vec![[0.0; 3]; n], nodal_stress: vec![[0.0; 6]; n], ..State::default() });
        r.shown = 1;
        h.run();
        click(&mut h, "上一刻");
        h.get_by_label("一開始");
        assert!(h.state().results.as_ref().unwrap().values.iter().all(|&v| v == 0.0), "換時刻後數值要跟著換");
    }

    #[test]
    fn export_abaqus_writes_the_model() {
        let path = temporary("export.inp");
        let mut h = beam();
        h.state_mut().export_abaqus(&path);
        assert!(h.state().message == "還沒切網格" && !path.exists());
        let mut h = loaded();
        let a = h.state_mut();
        a.export_abaqus(&path);
        assert!(a.message.starts_with("已存到") && a.message.contains(".dat"), "{}", a.message);
        let text = std::fs::read_to_string(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert!(text.contains("TYPE=C3D8R") && text.contains("*BOUNDARY") && text.contains("*CLOAD"));
        a.export_abaqus(&temporary("沒有這個資料夾").join("a.inp"));
        assert!(a.message.starts_with("匯出失敗"));
        a.study.e = -1.0;
        a.export_abaqus(&path);
        assert!(a.message.starts_with("匯出失敗：材料參數不合理") && !path.exists());
    }

    /// 拿自己的位移當作 Abaqus 的結果：一樣時誤差是 0。實體和殼都要能比。
    #[test]
    fn compare_abaqus_reports_the_difference() {
        let path = temporary("compare.csv");
        let mut h = loaded();
        h.state_mut().compare_abaqus(&path);
        assert!(h.state().message == "還沒有分析結果" && h.state().comparison.is_none());
        h.state_mut().solve(&egui::Context::default());
        wait(h.state_mut());
        let a = h.state_mut();
        a.compare_abaqus(&path);
        assert!(a.message.starts_with("無法讀取") && a.comparison.is_none());
        let Outcome::Static(s) = &a.results.as_ref().unwrap().outcome else { panic!("應該是線性靜力") };
        let all: String = s.displacement.iter().enumerate().map(|(i, u)| format!("1.0,U3,{},0,0,{:e}\n", i + 1, u[2])).collect();
        std::fs::write(&path, format!("time,component,label,point,section,value\n{all}")).unwrap();
        a.compare_abaqus(&path);
        assert!(a.comparison.as_ref().unwrap().starts_with("位移：最大差 0.00%"), "{:?}", a.comparison);
        a.study_changed();
        assert!(a.comparison.is_none(), "設定改了，比對就作廢");

        a.study.element = Element::S4R;
        a.study.shell.faces = vec![face(&a.scene, TOP)];
        a.study.conditions = vec![
            Condition { kind: Kind::Clamp([true; 3]), faces: vec![face(&a.scene, LEFT)] },
            Condition { kind: Kind::Pressure(1.0), faces: vec![face(&a.scene, TOP)] },
        ];
        a.build_mesh();
        a.solve(&egui::Context::default());
        wait(a);
        std::fs::write(&path, "time,component,label,point,section,value\n1.0,U3,1,0,0,5.0\n").unwrap();
        a.compare_abaqus(&path);
        assert!(a.comparison.as_ref().is_some_and(|t| t.starts_with("位移：最大差")), "{}", a.message);
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn abaqus_tools_wait_for_a_mesh_and_results() {
        let mut h = only(solved().into_state(), |ui, a| a.abaqus_tools(ui));
        let disabled = |h: &Window, label: &str| h.get_by_label(label).accesskit_node().is_disabled();
        assert!(!disabled(&h, "匯出 .inp…") && !disabled(&h, "比對結果…"));
        h.state_mut().comparison = Some("位移：最大差 0.10%".into());
        h.run();
        h.get_by_label("位移：最大差 0.10%");
        h.state_mut().study_changed();
        h.run();
        assert!(!disabled(&h, "匯出 .inp…") && disabled(&h, "比對結果…"));
        h.state_mut().mesh_outdated();
        h.run();
        assert!(disabled(&h, "匯出 .inp…"));
    }
}
