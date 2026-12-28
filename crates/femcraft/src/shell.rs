//! 殼元素（S4R 與 S3R）：指定哪些面是殼或自動抽中面、截面設定、把條件轉到殼網格，以及結果顯示。

use crate::{
    app::nice,
    background::{self, Job},
    contour::{self, Field},
    motion,
    scene::{PALETTE, Scene},
    study::{self, FaceId, Kind, Study},
    viewport::Drawing,
};
use eframe::egui::{self, Button, Color32, ComboBox, DragValue, RichText, Ui};
use fem_core::{Elastic, P3, Section, ShellLoad, ShellModel, ShellSolution, mises};
use fem_geom::Solid;
use fem_mesh::{Plate, Seeds, ShellMesh, check_face, middle_mesh, plates, shell_mesh, tri_shell_mesh};
use std::{collections::BTreeMap, sync::mpsc::{Receiver, TryRecvError}};

/// 哪些面是殼，以及截面。
#[derive(Clone, Debug, PartialEq)]
pub struct Shell {
    pub thickness: f64,
    /// 選的面是零件的外表面，厚度往實體內長；否則選的面就是中面。
    pub outer: bool,
    pub faces: Vec<FaceId>,
    /// 自動抽中面。這時上面三項都不用，厚度由零件量出來。
    pub middle: bool,
    /// 厚度和其他面不同的面。抽中面時，一塊板的正反兩面都要在同一組裡。
    pub custom: Vec<Custom>,
}

/// 另外指定的厚度。
#[derive(Clone, Debug, PartialEq)]
pub struct Custom {
    pub thickness: f64,
    pub faces: Vec<FaceId>,
}

impl Default for Shell {
    fn default() -> Self {
        Self { thickness: 1.0, outer: true, faces: Vec::new(), middle: false, custom: Vec::new() }
    }
}

/// 介面改了什麼。
pub enum Changed {
    /// 網格要重切。
    Faces,
    /// 只需要重算。
    Section,
}

#[derive(Debug, PartialEq, thiserror::Error)]
pub enum Error {
    #[error("{0}")]
    Core(#[from] fem_core::Error),
    #[error("「{0}」有面沒有接觸到殼面，請刪除後重新選面")]
    Detached(String),
    #[error("「{0}」：壓力只能加在殼面上，邊上請用合力")]
    EdgePressure(String),
    #[error("「{0}」同時選了殼面和只接到邊的面，請分成兩個載重")]
    Mixed(String),
}

/// 抽中面時找到的板；找不到時是要顯示的原因。
pub type Found = Result<Vec<Plate>, String>;

fn plate_faces(plate: &Plate) -> impl Iterator<Item = FaceId> + '_ {
    plate.front.iter().chain(&plate.back).copied()
}

fn warn(ui: &mut Ui, text: impl Into<String>) {
    ui.label(RichText::new(text).color(Color32::from_rgb(176, 72, 16)));
}

fn thickness_input<'a>(value: &'a mut f64) -> DragValue<'a> {
    DragValue::new(value).speed(0.05).range(1e-6..=1e6).max_decimals(4).suffix(" mm")
}

impl Shell {
    /// `free` 是三角形網格，面的形狀沒有限制。
    pub fn ready(&self, scene: &Scene, found: Option<&Found>, free: bool) -> bool {
        if self.middle {
            return matches!(found, Some(Ok(_)));
        }
        !self.faces.is_empty() && (free || self.problems(scene).next().is_none())
    }

    /// 另外指定的厚度。
    pub fn custom_at(&self, face: FaceId) -> Option<f64> {
        self.custom.iter().find(|c| c.faces.contains(&face)).map(|c| c.thickness)
    }

    /// 換掉這些面原本的指定；`None` 是取消。
    pub fn set_custom(&mut self, faces: &[FaceId], thickness: Option<f64>) {
        self.custom.iter_mut().for_each(|c| c.faces.retain(|f| !faces.contains(f)));
        if let Some(thickness) = thickness {
            match self.custom.iter_mut().find(|c| c.thickness == thickness) {
                Some(c) => c.faces.extend(faces),
                None => self.custom.push(Custom { thickness, faces: faces.to_vec() }),
            }
        }
        self.custom.retain(|c| !c.faces.is_empty());
    }

    /// 每個元素的厚度。
    fn thicknesses(&self, mesh: &ShellMesh) -> Vec<f64> {
        let custom: BTreeMap<FaceId, f64> = self.custom.iter().flat_map(|c| c.faces.iter().map(|&f| (f, c.thickness))).collect();
        mesh.element_face.iter().enumerate().map(|(e, f)| {
            custom.get(f).or(mesh.thickness.get(e)).copied().unwrap_or(self.thickness)
        }).collect()
    }

    /// 畫面上要標示成殼的面。
    pub fn marked(&self, found: Option<&Found>) -> Vec<FaceId> {
        match found {
            Some(Ok(plates)) if self.middle => plates.iter().flat_map(plate_faces).collect(),
            _ if self.middle => Vec::new(),
            _ => self.faces.clone(),
        }
    }

    fn problems<'a>(&'a self, scene: &'a Scene) -> impl Iterator<Item = (FaceId, fem_mesh::FaceProblem)> + 'a {
        self.faces.iter().filter_map(|&(p, f)| check_face(&scene.parts[p].solid, f).err().map(|e| ((p, f), e)))
    }

    pub fn tools(&mut self, ui: &mut Ui, scene: &mut Scene, found: Option<&Found>, free: bool) -> Option<Changed> {
        let before = self.middle;
        ui.horizontal(|ui| {
            ui.label("殼面");
            ui.selectable_value(&mut self.middle, false, "自己選面").on_hover_text("選零件的外表面或中面當殼");
            ui.selectable_value(&mut self.middle, true, "自動抽中面")
                .on_hover_text("平板組成的零件，例如 H 型鋼、方管、角鋼：自動量厚度，並把中面接在一起");
        });
        if self.middle != before {
            return Some(Changed::Faces);
        }
        if self.middle { self.plate_tools(ui, scene, found) } else { self.face_tools(ui, scene, free) }
    }

    /// 列出找到的板，厚度可以改。
    fn plate_tools(&mut self, ui: &mut Ui, scene: &Scene, found: Option<&Found>) -> Option<Changed> {
        let plates = match found? {
            Ok(plates) => plates,
            Err(why) => {
                warn(ui, why);
                return None;
            }
        };
        ui.label(format!("找到 {} 塊板。點選零件的面，對應的板會變成粗體", plates.len()));
        let mut changed = None;
        egui::ScrollArea::vertical().id_salt("plates").max_height(160.0).show(ui, |ui| {
            for (i, plate) in plates.iter().enumerate() {
                let faces: Vec<FaceId> = plate_faces(plate).collect();
                let measured = (plate.thickness * 1e4).round() / 1e4;
                let custom = self.custom_at(plate.front[0]);
                ui.horizontal(|ui| {
                    let mut name = RichText::new(format!("板 {}", i + 1));
                    if scene.selection.iter().any(|s| faces.contains(&s.id)) {
                        name = name.strong();
                    }
                    let label = ui.label(name).id;
                    let mut t = custom.unwrap_or(measured);
                    if ui.add(thickness_input(&mut t)).labelled_by(label).changed() {
                        self.set_custom(&faces, (t != measured).then_some(t));
                        changed = Some(Changed::Section);
                    }
                    if custom.is_some() && ui.small_button(format!("改回量到的 {measured} mm")).clicked() {
                        self.set_custom(&faces, None);
                        changed = Some(Changed::Section);
                    }
                });
            }
        });
        changed
    }

    fn face_tools(&mut self, ui: &mut Ui, scene: &mut Scene, free: bool) -> Option<Changed> {
        let mut changed = None;
        ui.horizontal(|ui| {
            if ui.add_enabled(!scene.selection.is_empty(), Button::new("設為殼面"))
                .on_hover_text("把選取的面當成殼").on_disabled_hover_text("先在畫面上點選面（⌘ 或 Ctrl 可選多個）").clicked()
            {
                let new: Vec<FaceId> = scene.selection.drain(..).map(|s| s.id).filter(|id| !self.faces.contains(id)).collect();
                // 第一次指定時量出零件的厚度，省得使用者自己查。
                if self.faces.is_empty()
                    && let Some(t) = new.first().and_then(|&id| scene.thickness_at(id))
                {
                    self.thickness = (t * 1e4).round() / 1e4;
                }
                self.faces.extend(new);
                changed = Some(Changed::Faces);
            }
            ui.label(format!("已指定 {} 個殼面", self.faces.len()));
            if !self.faces.is_empty() && ui.small_button("清除殼面").clicked() {
                self.faces.clear();
                self.custom.clear();
                changed = Some(Changed::Faces);
            }
        });
        for ((p, f), why) in self.problems(scene).filter(|_| !free) {
            warn(ui, format!("　第 {} 塊的第 {} 面{why}", p + 1, f + 1));
        }
        ui.horizontal(|ui| {
            let label = ui.label("厚度").id;
            let mut section = ui.add(thickness_input(&mut self.thickness))
                .on_hover_text("第一次指定殼面時會自動量出零件的厚度").labelled_by(label).changed();
            ui.label("選的面是");
            section |= ui.selectable_value(&mut self.outer, true, "外表面").on_hover_text("厚度往實體內長").changed();
            section |= ui.selectable_value(&mut self.outer, false, "中面").on_hover_text("厚度往兩側各長一半").changed();
            if section && changed.is_none() {
                changed = Some(Changed::Section);
            }
        });
        let chosen: Vec<FaceId> = scene.selection.iter().map(|s| s.id).filter(|id| self.faces.contains(id)).collect();
        if !chosen.is_empty() {
            ui.horizontal(|ui| {
                let label = ui.label(format!("選取的 {} 個殼面厚度", chosen.len())).id;
                let mut t = self.custom_at(chosen[0]).unwrap_or(self.thickness);
                if ui.add(thickness_input(&mut t)).on_hover_text("只改選取的面，其他殼面不變").labelled_by(label).changed() {
                    self.set_custom(&chosen, (t != self.thickness).then_some(t));
                    changed.get_or_insert(Changed::Section);
                }
            });
        }
        for c in &self.custom {
            ui.weak(format!("　{} 個面另外指定為 {} mm", c.faces.len(), c.thickness));
        }
        changed
    }
}

impl Study {
    pub fn shell_model(&self, mesh: &ShellMesh) -> Result<ShellModel, Error> {
        let middle = if self.shell.outer && !self.shell.middle { -0.5 } else { 0.0 };
        let mut m = ShellModel::new(mesh.mesh.clone(), Elastic::new(self.e, self.nu)?, Section { thickness: self.shell.thickness, middle });
        m.sections = self.shell.thicknesses(mesh).into_iter().map(|thickness| Section { thickness, middle }).collect();
        for c in &self.conditions {
            if c.faces.iter().any(|&f| mesh.face_nodes(f).is_empty()) {
                return Err(Error::Detached(c.describe()));
            }
            let elements: Vec<usize> = c.faces.iter().filter_map(|f| mesh.faces.get(f)).flatten().copied().collect();
            let on_edges = c.faces.iter().any(|f| mesh.borders.contains_key(f));
            match c.kind {
                Kind::Fix(d) | Kind::Clamp(d) => {
                    let mut freedoms: Vec<usize> = (0..3).filter(|&a| d[a]).collect();
                    if matches!(c.kind, Kind::Clamp(_)) {
                        freedoms.extend(3..6);
                    }
                    c.faces.iter().for_each(|&f| m.fix(mesh.face_nodes(f), &freedoms));
                }
                // 要等所有的固定都設好，最後一起加。
                Kind::Move(_) => {}
                Kind::Pressure(_) if on_edges => return Err(Error::EdgePressure(c.describe())),
                Kind::Pressure(pressure) => {
                    // 壓力往零件內推；加在背面時，相對於元素的法線是反方向。
                    for f in &c.faces {
                        let pressure = if mesh.back.contains(f) { -pressure } else { pressure };
                        m.loads.extend(mesh.faces.get(f).into_iter().flatten().map(|&element| ShellLoad::Pressure { element, pressure }));
                    }
                }
                Kind::Force(_) if on_edges && !elements.is_empty() => return Err(Error::Mixed(c.describe())),
                Kind::Force(force) if on_edges => {
                    // 相鄰的塊各有一份重合的邊，只算一次。
                    let mut edges: Vec<[usize; 2]> = c.faces.iter().flat_map(|f| mesh.borders[f].iter().copied())
                        .map(|[a, b]| [a.min(b), a.max(b)]).collect();
                    edges.sort_unstable();
                    edges.dedup();
                    // 合力平均分布在端面的面積上，所以厚的板分到比較多。
                    let thick = edge_thickness(mesh, &m.sections);
                    let at = |e: &[usize; 2]| thick.get(e).copied().unwrap_or(0.0);
                    let area: f64 = edges.iter().map(|e| at(e) * fem_geom::distance(mesh.mesh.nodes[e[0]], mesh.mesh.nodes[e[1]])).sum();
                    m.loads.extend(edges.into_iter().map(|nodes| ShellLoad::Edge { nodes, traction: force.map(|c| c * at(&nodes) / area) }));
                }
                Kind::Force(force) => {
                    let area: f64 = elements.iter().map(|&e| mesh.mesh.area(e)).sum();
                    let traction = force.map(|c| c / area);
                    m.loads.extend(elements.into_iter().map(|element| ShellLoad::Traction { element, traction }));
                }
                // 殼只有靜力分析，用不到。
                Kind::Velocity(_) => {}
            }
        }
        for moved in motion::assigned(&self.conditions, |f| mesh.face_nodes(f)) {
            m.fixed.extend(moved);
        }
        Ok(m)
    }
}

/// 每條元素邊的厚度；兩側不同時取較厚的。
fn edge_thickness(mesh: &ShellMesh, sections: &[Section]) -> BTreeMap<[usize; 2], f64> {
    let mut out = BTreeMap::new();
    for (e, s) in sections.iter().enumerate() {
        let q = mesh.mesh.element(e);
        for i in 0..q.len() {
            let (a, b) = (q[i], q[(i + 1) % q.len()]);
            let t = out.entry([a.min(b), a.max(b)]).or_insert(0.0);
            *t = s.thickness.max(*t);
        }
    }
    out
}

impl Results {
    /// 節點的反力，不含反力矩。
    pub fn reaction(&self, node: usize) -> P3 {
        let r = &self.solution.reaction[node];
        [r[0], r[1], r[2]]
    }
}

pub struct Results {
    solution: ShellSolution,
    pub field: Field,
    /// 0 是內側（SNEG），1 是外側（SPOS）。
    side: usize,
    scale: f64,
    /// 每個元素四個角的值；三角形的第四個不用。
    values: Vec<[f64; 4]>,
    pub range: [f64; 2],
}

/// 殼應力是元素局部座標的平面應力，所以只有 11、22、12。
const FIELDS: [Field; 5] = [Field::Mises, Field::Stress(0), Field::Stress(1), Field::Stress(3), Field::Displacement];

fn length(u: &P3) -> f64 {
    u.iter().map(|c| c * c).sum::<f64>().sqrt()
}

impl Results {
    /// 用 Abaqus 的名稱與編號整理的結果。
    pub fn frames(&self) -> Vec<fem_abaqus::Frame> {
        fem_abaqus::Frame::shell(&self.solution)
    }

    fn update(&mut self, mesh: &ShellMesh) {
        let side = self.side;
        self.values = match self.field {
            Field::Mises => self.solution.corner_stress.iter().map(|e| e.map(|c| mises(&c[side]))).collect(),
            Field::Stress(i) => self.solution.corner_stress.iter().map(|e| e.map(|c| c[side][i])).collect(),
            // 殼目前沒有塑性與接觸，選單裡也沒有這些。
            Field::Plastic | Field::Contact | Field::Force(_) => vec![[0.0; 4]; mesh.mesh.count()],
            Field::Displacement => (0..mesh.mesh.count()).map(|e| {
                let q = mesh.mesh.element(e);
                std::array::from_fn(|i| length(&self.solution.displacement[q[i.min(q.len() - 1)]]))
            }).collect(),
        };
        self.range = contour::range(self.values.as_flattened());
    }
}

impl Job for ShellModel {
    type Message = fem_core::Result<ShellSolution>;
    const NAME: &str = "shell";

    fn run(self, send: &(dyn Fn(Self::Message) -> bool + Sync)) {
        // 使用者可能已經改了模型而不再等這個答案，送不出去也沒關係。
        send(self.solve());
    }
}

/// 目前的殼網格與結果。
#[derive(Default)]
pub struct Work {
    pub mesh: Option<ShellMesh>,
    /// 抽中面時找到的板。模型改變後要重找。
    pub plates: Option<Found>,
    pub results: Option<Results>,
    pub solving: Option<Receiver<fem_core::Result<ShellSolution>>>,
}

/// 中面乘厚度應該接近零件的體積，差很多表示有部分沒有抽到。也檢查網格有沒有連在一起。
fn check_middle(m: &ShellMesh, solids: &[&Solid]) -> String {
    let real: f64 = solids.iter().filter_map(|s| s.volume().ok()).sum();
    let ours: f64 = m.thickness.iter().enumerate().map(|(e, t)| t * m.mesh.area(e)).sum();
    let off = 100.0 * (ours / real - 1.0);
    let mut text = format!("。中面乘厚度的體積和零件差 {off:+.1}%");
    if off.abs() > 10.0 {
        text += "，差距偏大，請檢查有沒有漏掉的部分";
    }
    let pieces = m.pieces();
    if pieces > 1 {
        text += &format!("。注意：中面分成 {pieces} 個不相連的部分");
    }
    text
}

impl Work {
    /// 找出零件裡的板；已經找過就不重找。
    pub fn find_plates(&mut self, solids: &[&Solid]) {
        if self.plates.is_none() {
            self.plates = Some(plates(solids).map_err(|e| e.to_string()));
        }
    }

    pub fn forget_results(&mut self) {
        self.results = None;
        self.solving = None;
    }

    pub fn build(&mut self, solids: &[&Solid], shell: &Shell, free: bool, seeds: &Seeds) -> Result<String, fem_mesh::Error> {
        let m = match (shell.middle, free) {
            (true, false) => middle_mesh(solids, seeds)?,
            (true, true) => middle_mesh(solids, seeds)?.into_triangles(),
            (false, false) => shell_mesh(solids, &shell.faces, seeds)?,
            (false, true) => tri_shell_mesh(solids, &shell.faces, seeds)?,
        };
        let mut text = format!("{} 個元素、{} 個節點，最差品質 {:.2}", m.mesh.count(), m.mesh.nodes.len(), m.worst().0);
        if shell.middle {
            text += &check_middle(&m, solids);
        }
        self.mesh = Some(m);
        Ok(text)
    }

    pub fn solve(&mut self, study: &Study, ctx: &egui::Context) -> Result<String, Error> {
        if let Some(mesh) = &self.mesh {
            let model = study.shell_model(mesh)?;
            let ctx = ctx.clone();
            self.solving = Some(background::start(model, move || ctx.request_repaint()));
        }
        Ok("計算中…".into())
    }

    /// 背景計算有答案時，回傳要顯示的訊息。
    pub fn receive(&mut self, diagonal: f64) -> Option<String> {
        let answer = match self.solving.as_ref()?.try_recv() {
            Err(TryRecvError::Empty) => return None,
            Err(TryRecvError::Disconnected) => {
                self.solving = None;
                return Some(study::STOPPED.into());
            }
            Ok(answer) => answer,
        };
        self.solving = None;
        let mesh = self.mesh.as_ref()?;
        let solution = match answer {
            Ok(solution) => solution,
            Err(e) => return Some(e.to_string()),
        };
        let largest = solution.displacement.iter().map(length).fold(0.0, f64::max);
        let mut text = format!("計算完成，最大位移 {largest:.4} mm");
        let artificial = solution.artificial_energy / solution.strain_energy;
        if artificial > 0.05 {
            text += &format!("。注意：沙漏能量佔 {:.0}%，網格太粗，請縮小元素", 100.0 * artificial);
        }
        let scale = if largest > 0.0 { nice(0.05 * diagonal / largest) } else { 1.0 };
        let mut r = Results { solution, field: Field::Mises, side: 1, scale, values: Vec::new(), range: [0.0; 2] };
        r.update(mesh);
        self.results = Some(r);
        Some(text)
    }

    /// 回傳畫面是否要重畫。
    pub fn result_tools(&mut self, ui: &mut Ui, middle: bool) -> bool {
        let (Some(r), Some(mesh)) = (&mut self.results, &self.mesh) else { return false };
        let before = (r.field, r.side);
        ComboBox::from_label("顯示").selected_text(r.field.name()).show_ui(ui, |ui| {
            for f in FIELDS {
                ui.selectable_value(&mut r.field, f, f.name());
            }
        }).response.on_hover_text("S11、S22、S12 是沿著面的局部座標：1 是 X 軸在面上的投影，面垂直於 X 時改用 Z 軸");
        ui.horizontal(|ui| {
            ui.label("應力位置");
            // 中面沒有內外，例如腹板的兩側都在外面。
            let [front, back] = if middle { ["正面 SPOS", "背面 SNEG"] } else { ["外側 SPOS", "內側 SNEG"] };
            ui.selectable_value(&mut r.side, 1, front);
            ui.selectable_value(&mut r.side, 0, back);
        });
        let mut redraw = (r.field, r.side) != before;
        if redraw {
            r.update(mesh);
        }
        ui.horizontal(|ui| {
            ui.label("變形放大");
            redraw |= ui.add(DragValue::new(&mut r.scale).range(0.0..=1e9).prefix("×")).changed();
        });
        redraw
    }

    /// 畫網格，或畫變形後的雲圖。網格有幾種厚度時，每種厚度一個顏色，否則每塊實體一個顏色。
    pub fn draw(&self, shell: &Shell, result: bool) -> Drawing {
        let mut d = Drawing::default();
        let Some(m) = &self.mesh else { return d };
        let results = self.results.as_ref().filter(|_| result);
        let thickness = shell.thicknesses(m);
        let mut kinds = thickness.clone();
        kinds.sort_by(f64::total_cmp);
        kinds.dedup_by(|a, b| (*a - *b).abs() < 1e-6 * *a);
        let color = |e: usize| if kinds.len() > 1 { kinds.partition_point(|k| *k < thickness[e] * (1.0 - 1e-6)) } else { m.element_face[e].0 };
        for e in 0..m.mesh.count() {
            let nodes = m.mesh.element(e);
            let at = |&n: &usize| -> P3 {
                let x = m.mesh.nodes[n];
                results.map_or(x, |r| std::array::from_fn(|a| x[a] + r.scale * r.solution.displacement[n][a]))
            };
            let plain = PALETTE[color(e) % PALETTE.len()];
            let points: Vec<P3> = nodes.iter().map(at).collect();
            contour::polygon(&mut d, &points, plain, results.map(|r| (&r.values[e][..nodes.len()], r.range)));
        }
        d
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{study::Condition, testing::{click, panel}};
    use egui_kittest::kittest::Queryable;
    use std::sync::mpsc::channel;

    /// 100×20×10 的樑，上表面當殼。
    fn beam() -> (Scene, ShellMesh, [FaceId; 3], Study) {
        let mut scene = Scene::default();
        scene.load(include_str!("../../fem-geom/tests/data/beam.step")).unwrap();
        let find = |axis: usize, sign: f64| (0..6).map(|f| (0, f)).find(|&(p, f)| {
            let at = scene.point_on((p, f)).unwrap();
            sign * scene.parts[p].mesh.face_normal(f as u32, at)[axis] > 0.9
        }).unwrap();
        let ids = [find(2, 1.0), find(0, -1.0), find(0, 1.0)];
        assert!((scene.thickness_at(ids[0]).unwrap() - 10.0).abs() < 1e-6);
        let study = Study {
            nu: 0.0,
            element: study::Element::S4R,
            shell: Shell { thickness: 10.0, faces: vec![ids[0]], ..Shell::default() },
            ..Default::default()
        };
        let mesh = shell_mesh(&[&scene.parts[0].solid], &study.shell.faces, &Seeds::size(5.0)).unwrap();
        (scene, mesh, ids, study)
    }

    /// 端面沒切網格，條件要落在它和上表面的交線；厚度往內長，所以端點力不會多出偏心彎矩。
    #[test]
    fn conditions_on_end_faces_act_on_the_shared_edges() {
        let (_, mesh, [top, left, right], mut study) = beam();
        study.conditions = vec![
            Condition { kind: Kind::Clamp([true; 3]), faces: vec![left] },
            Condition { kind: Kind::Force([0.0, 0.0, -1000.0]), faces: vec![right] },
        ];
        let s = study.shell_model(&mesh).unwrap().solve().unwrap();
        assert!((s.reaction.iter().map(|r| r[2]).sum::<f64>() - 1000.0).abs() < 1e-5);
        let (l, i) = (100.0f64, 20.0 * 1000.0 / 12.0);
        let want = 1000.0 * l.powi(3) / (3.0 * 210_000.0 * i) + 1000.0 * l * 2.0 / (5.0 / 6.0 * 200.0 * 210_000.0);
        let got = s.displacement.iter().map(|u| -u[2]).fold(0.0, f64::max);
        assert!((got / want - 1.0).abs() < 2e-3, "{got} 應為 {want}");

        // 壓力往實體內推，也就是往下。
        study.conditions[1] = Condition { kind: Kind::Pressure(2.0), faces: vec![top] };
        let s = study.shell_model(&mesh).unwrap().solve().unwrap();
        assert!((s.reaction.iter().map(|r| r[2]).sum::<f64>() - 2.0 * 2000.0).abs() < 1e-5);
    }

    /// 端面往下移 1 mm：需要的力就是懸臂樑的剛度。
    #[test]
    fn a_moved_end_reports_the_force() {
        let (scene, _, [_, left, right], mut study) = beam();
        study.conditions = vec![
            Condition { kind: Kind::Move([None, None, Some(-1.0)]), faces: vec![right] },
            Condition { kind: Kind::Clamp([true; 3]), faces: vec![left] },
        ];
        let mut w = Work::default();
        w.build(&[&scene.parts[0].solid], &study.shell, false, &Seeds::size(5.0)).unwrap();
        w.solve(&study, &egui::Context::default()).unwrap();
        while w.results.is_none() {
            w.receive(scene.diagonal());
        }
        let (r, m) = (w.results.as_ref().unwrap(), w.mesh.as_ref().unwrap());
        let force = motion::Push::new(&study.conditions, |f| m.face_nodes(f)).unwrap().force(|n| r.reaction(n));
        let (l, i) = (100.0f64, 20.0 * 1000.0 / 12.0);
        let flexibility = l.powi(3) / (3.0 * 210_000.0 * i) + l * 2.0 / (5.0 / 6.0 * 200.0 * 210_000.0);
        assert!((force * flexibility - 1.0).abs() < 2e-3, "{force} 應為 {}", 1.0 / flexibility);
    }

    #[test]
    fn conditions_that_cannot_work_are_refused() {
        let (scene, mesh, [top, left, right], mut study) = beam();
        let bottom = (0..6).map(|f| (0, f)).find(|&f| mesh.face_nodes(f).is_empty()).unwrap();
        assert!(scene.point_on(bottom).unwrap()[2] < 1.0);
        let mut fails = |kind, faces: &[FaceId]| {
            let c = Condition { kind, faces: faces.to_vec() };
            study.conditions = vec![c.clone()];
            (study.shell_model(&mesh).unwrap_err(), c.describe())
        };
        let (e, d) = fails(Kind::Fix([true; 3]), &[bottom]);
        assert_eq!(e, Error::Detached(d));
        let (e, d) = fails(Kind::Pressure(1.0), &[left]);
        assert_eq!(e, Error::EdgePressure(d));
        let (e, d) = fails(Kind::Force([1.0; 3]), &[top, right]);
        assert_eq!(e, Error::Mixed(d));
    }

    /// 上表面受力、左端固定的樑，已經算完。
    fn solved() -> (Work, Study) {
        let (scene, _, [top, left, _], mut study) = beam();
        study.conditions = vec![
            Condition { kind: Kind::Clamp([true; 3]), faces: vec![left] },
            Condition { kind: Kind::Pressure(1.0), faces: vec![top] },
        ];
        let mut w = Work::default();
        w.build(&[&scene.parts[0].solid], &study.shell, false, &Seeds::size(5.0)).unwrap();
        w.solve(&study, &egui::Context::default()).unwrap();
        while w.results.is_none() {
            if let Some(text) = w.receive(scene.diagonal()) {
                assert!(text.starts_with("計算完成，最大位移 "), "{text}");
            }
            std::thread::yield_now();
        }
        (w, study)
    }

    #[test]
    fn default_is_an_outer_surface() {
        assert_eq!(Shell::default(), Shell { thickness: 1.0, outer: true, faces: Vec::new(), middle: false, custom: Vec::new() });
    }

    #[test]
    fn ready_needs_faces_without_problems() {
        let (scene, _, _, study) = beam();
        assert!(!Shell::default().ready(&scene, None, false));
        assert!(study.shell.ready(&scene, None, false) && study.shell.problems(&scene).next().is_none());
        let shaft = crate::testing::scene(crate::testing::SHAFT);
        // 階梯面是有孔的圓環。
        let ring = shaft.face_at([15.0, 3.0, 60.0]).unwrap();
        let shell = Shell { faces: vec![ring], ..Shell::default() };
        assert!(!shell.ready(&shaft, None, false));
        assert!(shell.ready(&shaft, None, true), "三角形可以有孔");
        assert_eq!(shell.problems(&shaft).collect::<Vec<_>>(), [(ring, fem_mesh::FaceProblem::Hole)]);
    }

    #[test]
    fn tools_assign_faces_and_measure_thickness() {
        let (mut scene, _, [top, ..], _) = beam();
        scene.pick(&fem_geom::Ray { origin: [50.0, 10.0, 99.0], direction: [0.0, 0.0, -1.0] }, false);
        let mut h = panel([800.0, 600.0], |ui, (shell, scene, faces, section): &mut (Shell, Scene, bool, bool)| {
            match shell.tools(ui, scene, None, false) {
                Some(Changed::Faces) => *faces = true,
                Some(Changed::Section) => *section = true,
                None => {}
            }
        }, (Shell::default(), scene, false, false));
        h.run();
        click(&mut h, "設為殼面");
        let (shell, scene, faces, section) = h.state();
        assert!((shell.thickness - 10.0).abs() < 1e-4 && shell.faces == [top] && scene.selection.is_empty());
        assert!(*faces && !section);
        h.get_by_label("已指定 1 個殼面");
        click(&mut h, "中面");
        assert!(!h.state().0.outer && h.state().3);
        click(&mut h, "清除殼面");
        assert!(h.state().0.faces.is_empty());
    }

    #[test]
    fn length_of_a_vector() {
        assert_eq!(length(&[2.0, 3.0, 6.0]), 7.0);
    }

    #[test]
    fn build_reports_the_mesh_and_errors() {
        let (scene, _, _, study) = beam();
        let mut w = Work::default();
        let text = w.build(&[&scene.parts[0].solid], &study.shell, false, &Seeds::size(5.0)).unwrap();
        assert_eq!(text, "80 個元素、105 個節點，最差品質 1.00");
        assert!(w.build(&[&scene.parts[0].solid], &Shell::default(), false, &Seeds::size(5.0)).is_err());
        assert!(w.mesh.is_some(), "失敗時留著原本的網格");
    }

    #[test]
    fn solve_and_receive_in_the_background() {
        let (w, mut study) = solved();
        assert!(w.solving.is_none());
        let mut fresh = Work { mesh: w.mesh, ..Work::default() };
        assert_eq!(fresh.receive(1.0), None, "沒有在算");
        study.conditions[0].kind = Kind::Pressure(1.0);
        assert!(matches!(fresh.solve(&study, &egui::Context::default()), Err(Error::EdgePressure(_))));
        // 背景計算意外結束，以及算不出來。
        let (send, receive) = channel();
        fresh.solving = Some(receive);
        assert_eq!(fresh.receive(1.0), None, "還沒算完");
        drop(send);
        assert_eq!(fresh.receive(1.0).as_deref(), Some(study::STOPPED));
        let (send, receive) = channel();
        fresh.solving = Some(receive);
        send.send(Err(fem_core::Error::Singular)).unwrap();
        assert_eq!(fresh.receive(1.0), Some(fem_core::Error::Singular.to_string()));
        assert!(fresh.solving.is_none() && fresh.results.is_none());
    }

    #[test]
    fn forget_results_keeps_the_mesh() {
        let (mut w, _) = solved();
        w.solving = Some(channel().1);
        w.forget_results();
        assert!(w.results.is_none() && w.solving.is_none() && w.mesh.is_some());
    }

    #[test]
    fn update_recomputes_values_and_range() {
        let (mut w, _) = solved();
        let (r, mesh) = (w.results.as_mut().unwrap(), w.mesh.as_ref().unwrap());
        // 往下壓時，上表面受拉、下表面受壓。
        r.field = Field::Stress(0);
        for (side, sign) in [(1, 1.0), (0, -1.0)] {
            r.side = side;
            r.update(mesh);
            let e = (0..r.values.len()).max_by(|&a, &b| r.values[a][0].abs().total_cmp(&r.values[b][0].abs())).unwrap();
            assert!(sign * r.values[e][0] > 0.0);
        }
        r.field = Field::Displacement;
        r.update(mesh);
        assert!(r.range[0] == 0.0 && r.range[1] > 0.0);
        r.field = Field::Mises;
        r.update(mesh);
        assert!(r.values.as_flattened().iter().all(|v| (r.range[0]..=r.range[1]).contains(v)));
        r.field = Field::Plastic;
        r.update(mesh);
        assert_eq!(r.range, [0.0; 2]);
    }

    #[test]
    fn result_tools_switch_sides() {
        let (w, _) = solved();
        let mut h = panel([800.0, 600.0], |ui, (w, redraw): &mut (Work, bool)| *redraw |= w.result_tools(ui, false), (w, false));
        h.run();
        assert!(!h.state().1);
        click(&mut h, "內側 SNEG");
        assert_eq!((h.state().0.results.as_ref().unwrap().side, h.state().1), (0, true));
        let empty = &mut h.state_mut().0;
        empty.forget_results();
        h.run();
        assert!(h.query_by_label("應力位置").is_none());
    }

    #[test]
    fn draw_shows_the_mesh_or_the_deformed_result() {
        assert!(Work::default().draw(&Shell::default(), true).surface.is_empty());
        let (w, study) = solved();
        let (mesh, result) = (w.draw(&study.shell, false), w.draw(&study.shell, true));
        assert_eq!((mesh.surface.len(), result.surface.len()), (80 * 6, 80 * 6));
        assert!(mesh.surface.iter().all(|v| v.value < 0.0 && v.position[2] == 10.0));
        assert!(result.surface.iter().all(|v| (0.0..=1.0).contains(&v.value)));
        assert!(result.surface.iter().any(|v| v.position[2] < 9.0), "往下彎，而且有放大");
    }

    /// 三角形殼：選面與抽中面都要能切、能算、能畫，撓度接近四邊形。
    #[test]
    fn triangles_mesh_solve_and_draw() {
        let (scene, _, [top, left, _], mut study) = beam();
        study.element = study::Element::S3R;
        study.conditions = vec![
            Condition { kind: Kind::Clamp([true; 3]), faces: vec![left] },
            Condition { kind: Kind::Pressure(1.0), faces: vec![top] },
        ];
        let mut w = Work::default();
        w.build(&[&scene.parts[0].solid], &study.shell, true, &Seeds::size(5.0)).unwrap();
        w.solve(&study, &egui::Context::default()).unwrap();
        while w.results.is_none() {
            w.receive(scene.diagonal());
            std::thread::yield_now();
        }
        let tip = |w: &Work| w.results.as_ref().unwrap().solution.displacement.iter().map(|u| u[2]).fold(0.0, f64::min);
        assert!((tip(&w) / tip(&solved().0) - 1.0).abs() < 0.03, "{} {}", tip(&w), tip(&solved().0));
        let (count, r) = (w.mesh.as_ref().unwrap().mesh.count(), w.results.as_mut().unwrap());
        assert!(w.mesh.as_ref().unwrap().mesh.quads.is_empty() && r.values.len() == count);
        r.field = Field::Displacement;
        r.update(w.mesh.as_ref().unwrap());
        assert_eq!(w.draw(&study.shell, true).surface.len(), 3 * count);

        let h = crate::testing::scene(crate::testing::H_BEAM);
        let middle = Shell { middle: true, ..Shell::default() };
        w.build(&[&h.parts[0].solid], &middle, true, &Seeds::size(30.0)).unwrap();
        let m = w.mesh.as_ref().unwrap();
        assert!(m.mesh.quads.is_empty() && m.thickness.len() == m.mesh.tris.len());
    }

    #[test]
    fn frames_use_abaqus_names() {
        let (w, _) = solved();
        let r = w.results.as_ref().unwrap();
        let f = r.frames();
        assert_eq!((f.len(), f[0].time), (1, 1.0));
        assert_eq!(f[0].values["U3"][&(2, 0, 0)], r.solution.displacement[1][2]);
        assert_eq!(f[0].values["S11"][&(1, 1, 5)], r.solution.stress[0][1][0]);
    }

    /// 範例的 H 型鋼，已經抽中面。
    fn h_beam(size: f64) -> (Scene, Work, Study) {
        let scene = crate::testing::scene(crate::testing::H_BEAM);
        let study = Study { element: study::Element::S4R, shell: Shell { middle: true, ..Shell::default() }, ..Default::default() };
        let mut w = Work::default();
        w.find_plates(&[&scene.parts[0].solid]);
        w.build(&[&scene.parts[0].solid], &study.shell, false, &Seeds::size(size)).unwrap();
        (scene, w, study)
    }

    fn plates_of(w: &Work) -> &[Plate] {
        w.plates.as_ref().unwrap().as_ref().unwrap()
    }

    #[test]
    fn custom_thickness_replaces_and_cancels() {
        let mut s = Shell::default();
        s.set_custom(&[(0, 1), (0, 2)], Some(3.0));
        s.set_custom(&[(0, 5)], Some(3.0));
        assert_eq!(s.custom, [Custom { thickness: 3.0, faces: vec![(0, 1), (0, 2), (0, 5)] }]);
        s.set_custom(&[(0, 2)], Some(4.0));
        assert_eq!([1, 2, 5, 9].map(|f| s.custom_at((0, f))), [Some(3.0), Some(4.0), Some(3.0), None]);
        s.set_custom(&[(0, 1), (0, 2), (0, 5)], None);
        assert!(s.custom.is_empty());
    }

    #[test]
    fn plates_are_found_once_and_marked() {
        let (scene, mut w, study) = h_beam(30.0);
        let found = plates_of(&w);
        assert_eq!(found.len(), 3);
        // 上下翼板各有外側一面、內側兩面，腹板兩面。
        assert_eq!(found.iter().map(|p| plate_faces(p).count()).sum::<usize>(), 8);
        assert_eq!(study.shell.marked(w.plates.as_ref()).len(), 8);
        assert!(study.shell.ready(&scene, w.plates.as_ref(), false) && !study.shell.ready(&scene, None, false));
        assert!(study.shell.marked(None).is_empty());
        let chosen = Shell { faces: vec![(0, 1)], ..Shell::default() };
        assert_eq!(chosen.marked(w.plates.as_ref()), [(0, 1)], "自己選面時只看選的面");
        // 找過就不重找，即使給了別的零件。
        let shaft = crate::testing::scene(crate::testing::SHAFT);
        w.find_plates(&[&shaft.parts[0].solid]);
        assert_eq!(plates_of(&w).len(), 3);
        w.plates = None;
        w.find_plates(&[&shaft.parts[0].solid]);
        assert!(w.plates.as_ref().unwrap().as_ref().unwrap_err().contains("找不到薄板"));
        assert!(!study.shell.ready(&shaft, w.plates.as_ref(), false));
    }

    #[test]
    fn build_in_the_middle_checks_the_volume() {
        let (scene, mut w, study) = h_beam(30.0);
        let solids = [&scene.parts[0].solid];
        let text = w.build(&solids, &study.shell, false, &Seeds::size(30.0)).unwrap();
        assert!(text.contains("體積和零件差 +1.") && !text.contains("注意"), "{text}");
        let mut m = w.mesh.unwrap();
        m.thickness.iter_mut().for_each(|t| *t *= 2.0);
        let apart = m.mesh.nodes.len();
        m.mesh.nodes.extend([[0.0; 3]; 4]);
        m.mesh.quads.push([apart, apart + 1, apart + 2, apart + 3]);
        let text = check_middle(&m, &solids);
        assert!(text.contains("差距偏大") && text.contains("2 個不相連"), "{text}");
    }

    #[test]
    fn every_plate_can_have_its_own_thickness() {
        let (scene, w, mut study) = h_beam(30.0);
        let mesh = w.mesh.as_ref().unwrap();
        let top = crate::testing::face(&scene, [100.0, 20.0, 200.0]);
        let kinds = |study: &Study| {
            let mut t: Vec<f64> = study.shell_model(mesh).unwrap().sections.iter().map(|s| (s.thickness * 1e4).round() / 1e4).collect();
            t.sort_by(f64::total_cmp);
            t.dedup();
            t
        };
        assert_eq!(kinds(&study), [5.5, 8.0]);
        study.shell.set_custom(&[top], Some(12.0));
        assert_eq!(kinds(&study), [5.5, 8.0, 12.0]);
        let m = study.shell_model(mesh).unwrap();
        assert!(mesh.faces[&top].iter().all(|&e| m.sections[e] == Section { thickness: 12.0, middle: 0.0 }));
        assert_eq!(study.shell.thicknesses(mesh).len(), mesh.mesh.quads.len());
        // 每種厚度一個顏色。
        let colors = |shell: &Shell| {
            let mut c: Vec<[u8; 4]> = w.draw(shell, false).surface.iter().map(|v| v.color).collect();
            c.sort_unstable();
            c.dedup();
            c.len()
        };
        assert_eq!((colors(&study.shell), colors(&Shell { middle: true, ..Shell::default() })), (3, 2));
    }

    /// 自己選面時也能每個面不同厚度，而且仍然往實體內長。
    #[test]
    fn chosen_faces_can_have_their_own_thickness() {
        let (_, mesh, [top, ..], mut study) = beam();
        study.shell.set_custom(&[top], Some(6.0));
        let m = study.shell_model(&mesh).unwrap();
        assert!(m.sections.iter().all(|s| *s == Section { thickness: 6.0, middle: -0.5 }));
    }

    /// 端面的合力依厚度分配；壓力不論加在哪一側都往零件內推。
    #[test]
    fn loads_on_the_middle_surface() {
        let (scene, w, mut study) = h_beam(30.0);
        let mesh = w.mesh.as_ref().unwrap();
        let at = |p| vec![crate::testing::face(&scene, p)];
        study.conditions = vec![Condition { kind: Kind::Force([0.0, 0.0, -1000.0]), faces: at([500.0, 0.0, 100.0]) }];
        let m = study.shell_model(mesh).unwrap();
        let f = m.nodal_forces().unwrap();
        assert!((f.iter().map(|f| f[2]).sum::<f64>() + 1000.0).abs() < 1e-9);
        let top: f64 = f.iter().zip(&mesh.mesh.nodes).filter(|(_, x)| x[2] > 195.9).map(|(f, _)| f[2]).sum();
        // 翼板佔面積 800 / 2656，另外加上腹板最上面半個元素。
        assert!(top < -1000.0 * 800.0 / 2656.0 && top > -1000.0 * 900.0 / 2656.0, "{top}");

        let push = |p: P3, axis: usize| {
            let study = Study { conditions: vec![Condition { kind: Kind::Pressure(2.0), faces: at(p) }], ..study.clone() };
            let m = study.shell_model(mesh).unwrap();
            m.loads.iter().map(|l| match *l {
                ShellLoad::Pressure { element, pressure } => {
                    let [a, b, c, _] = m.mesh.corners(element)[..] else { panic!("四邊形") };
                    let (u, v): (P3, P3) = (std::array::from_fn(|i| b[i] - a[i]), std::array::from_fn(|i| c[i] - a[i]));
                    -pressure * fem_geom::cross(u, v)[axis].signum() * m.mesh.area(element)
                }
                _ => panic!("只有壓力"),
            }).sum::<f64>()
        };
        assert!((push([100.0, 20.0, 200.0], 2) + 2.0 * 50_000.0).abs() < 1e-6, "上翼板外側往下");
        assert!((push([100.0, 20.0, 192.0], 2) - 2.0 * 25_000.0).abs() < 1e-6, "內側往上，只有一半");
        assert!(push([50.0, 2.75, 50.0], 1) < 0.0 && push([50.0, -2.75, 50.0], 1) > 0.0, "腹板兩側");
    }

    #[test]
    fn edge_thickness_takes_the_thicker_side() {
        let (_, mesh, ..) = beam();
        let mut sections = vec![Section { thickness: 1.0, middle: 0.0 }; mesh.mesh.quads.len()];
        sections[0].thickness = 3.0;
        let t = edge_thickness(&mesh, &sections);
        assert_eq!(t.values().filter(|t| **t == 3.0).count(), 4);
        assert!(t.keys().all(|e| e[0] < e[1]));
    }

    #[test]
    fn tools_list_plates_and_change_their_thickness() {
        let (mut scene, w, study) = h_beam(30.0);
        scene.pick(&fem_geom::Ray { origin: [100.0, 20.0, 999.0], direction: [0.0, 0.0, -1.0] }, false);
        let mut h = panel([800.0, 600.0], |ui, (shell, scene, found, last): &mut (Shell, Scene, Option<Found>, Option<bool>)| {
            if let Some(c) = shell.tools(ui, scene, found.as_ref(), false) {
                *last = Some(matches!(c, Changed::Faces));
            }
        }, (study.shell, scene, w.plates, None));
        h.run();
        h.get_by_label_contains("找到 3 塊板");
        let first = h.state().2.as_ref().unwrap().as_ref().unwrap()[0].clone();
        h.state_mut().0.set_custom(&plate_faces(&first).collect::<Vec<_>>(), Some(20.0));
        h.run();
        let back = format!("改回量到的 {} mm", (first.thickness * 1e4).round() / 1e4);
        click(&mut h, &back);
        assert!(h.state().0.custom.is_empty() && h.state().3 == Some(false));
        h.state_mut().2 = Some(Err("原因".into()));
        h.run();
        h.get_by_label("原因");
        click(&mut h, "自己選面");
        assert!(!h.state().0.middle && h.state().3 == Some(true));
        // 選取的殼面可以另外指定厚度。
        click(&mut h, "設為殼面");
        let face = h.state().0.faces[0];
        h.state_mut().1.pick(&fem_geom::Ray { origin: [100.0, 20.0, 999.0], direction: [0.0, 0.0, -1.0] }, false);
        h.state_mut().0.set_custom(&[face], Some(3.0));
        h.run();
        h.get_by_label("選取的 1 個殼面厚度");
        h.get_by_label("　1 個面另外指定為 3 mm");
        click(&mut h, "清除殼面");
        assert!(h.state().0.custom.is_empty());
    }

    #[test]
    fn thickness_input_and_warning_are_shown() {
        let mut h = panel([400.0, 200.0], |ui, t: &mut f64| {
            ui.add(thickness_input(t));
            warn(ui, "注意");
        }, 2.5);
        h.run();
        h.get_by_label("注意");
        assert_eq!(h.get_by_role(egui::accesskit::Role::SpinButton).value().as_deref(), Some("2.50 mm"));
    }
}
