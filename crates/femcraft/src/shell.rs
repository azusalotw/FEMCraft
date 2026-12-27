//! 殼元素（S4R）：指定哪些面是殼、截面設定、把條件轉到殼網格，以及結果顯示。

use crate::{
    app::nice,
    background::{self, Job},
    contour::{self, Field},
    scene::{PALETTE, Scene},
    study::{self, FaceId, Kind, Study},
    viewport::Drawing,
};
use eframe::egui::{self, Button, Color32, ComboBox, DragValue, RichText, Ui};
use fem_core::{Elastic, P3, Section, ShellLoad, ShellModel, ShellSolution, mises};
use fem_geom::Solid;
use fem_mesh::{Seeds, ShellMesh, check_face, shell_mesh};
use std::sync::mpsc::{Receiver, TryRecvError};

/// 哪些面是殼，以及截面。
#[derive(Clone, Debug, PartialEq)]
pub struct Shell {
    pub thickness: f64,
    /// 選的面是零件的外表面，厚度往實體內長；否則選的面就是中面。
    pub outer: bool,
    pub faces: Vec<FaceId>,
}

impl Default for Shell {
    fn default() -> Self {
        Self { thickness: 1.0, outer: true, faces: Vec::new() }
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

impl Shell {
    pub fn ready(&self, scene: &Scene) -> bool {
        !self.faces.is_empty() && self.problems(scene).next().is_none()
    }

    fn problems<'a>(&'a self, scene: &'a Scene) -> impl Iterator<Item = (FaceId, fem_mesh::FaceProblem)> + 'a {
        self.faces.iter().filter_map(|&(p, f)| check_face(&scene.parts[p].solid, f).err().map(|e| ((p, f), e)))
    }

    pub fn tools(&mut self, ui: &mut Ui, scene: &mut Scene) -> Option<Changed> {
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
                changed = Some(Changed::Faces);
            }
        });
        for ((p, f), why) in self.problems(scene) {
            ui.label(RichText::new(format!("　第 {} 塊的第 {} 面{why}", p + 1, f + 1)).color(Color32::from_rgb(176, 72, 16)));
        }
        ui.horizontal(|ui| {
            let label = ui.label("厚度").id;
            let mut section = ui.add(DragValue::new(&mut self.thickness).speed(0.05).range(1e-6..=1e6).max_decimals(4).suffix(" mm"))
                .on_hover_text("第一次指定殼面時會自動量出零件的厚度").labelled_by(label).changed();
            ui.label("選的面是");
            section |= ui.selectable_value(&mut self.outer, true, "外表面").on_hover_text("厚度往實體內長").changed();
            section |= ui.selectable_value(&mut self.outer, false, "中面").on_hover_text("厚度往兩側各長一半").changed();
            if section && changed.is_none() {
                changed = Some(Changed::Section);
            }
        });
        changed
    }
}

impl Study {
    pub fn shell_model(&self, mesh: &ShellMesh) -> Result<ShellModel, Error> {
        let section = Section { thickness: self.shell.thickness, middle: if self.shell.outer { -0.5 } else { 0.0 } };
        let mut m = ShellModel::new(mesh.mesh.clone(), Elastic::new(self.e, self.nu)?, section);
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
                Kind::Pressure(_) if on_edges => return Err(Error::EdgePressure(c.describe())),
                Kind::Pressure(pressure) => {
                    m.loads.extend(elements.into_iter().map(|element| ShellLoad::Pressure { element, pressure }));
                }
                Kind::Force(_) if on_edges && !elements.is_empty() => return Err(Error::Mixed(c.describe())),
                Kind::Force(force) if on_edges => {
                    // 相鄰的塊各有一份重合的邊，只算一次。
                    let mut edges: Vec<[usize; 2]> = c.faces.iter().flat_map(|f| mesh.borders[f].iter().copied())
                        .map(|[a, b]| [a.min(b), a.max(b)]).collect();
                    edges.sort_unstable();
                    edges.dedup();
                    let length: f64 = edges.iter().map(|e| fem_geom::distance(mesh.mesh.nodes[e[0]], mesh.mesh.nodes[e[1]])).sum();
                    let traction = force.map(|c| c / length);
                    m.loads.extend(edges.into_iter().map(|nodes| ShellLoad::Edge { nodes, traction }));
                }
                Kind::Force(force) => {
                    let area: f64 = elements.iter().map(|&e| mesh.mesh.area(e)).sum();
                    let traction = force.map(|c| c / area);
                    m.loads.extend(elements.into_iter().map(|element| ShellLoad::Traction { element, traction }));
                }
            }
        }
        Ok(m)
    }
}

pub struct Results {
    solution: ShellSolution,
    pub field: Field,
    /// 0 是內側（SNEG），1 是外側（SPOS）。
    side: usize,
    scale: f64,
    /// 每個元素四個角的值。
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
            // 殼目前沒有塑性，選單裡也沒有這一項。
            Field::Plastic => vec![[0.0; 4]; mesh.mesh.quads.len()],
            Field::Displacement => mesh.mesh.quads.iter().map(|q| q.map(|n| length(&self.solution.displacement[n]))).collect(),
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
    pub results: Option<Results>,
    pub solving: Option<Receiver<fem_core::Result<ShellSolution>>>,
}

impl Work {
    pub fn forget_results(&mut self) {
        self.results = None;
        self.solving = None;
    }

    pub fn build(&mut self, solids: &[&Solid], shell: &Shell, seeds: &Seeds) -> Result<String, fem_mesh::Error> {
        let m = shell_mesh(solids, &shell.faces, seeds)?;
        let text = format!("{} 個元素、{} 個節點，最差品質 {:.2}", m.mesh.quads.len(), m.mesh.nodes.len(), m.worst().0);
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
    pub fn result_tools(&mut self, ui: &mut Ui) -> bool {
        let (Some(r), Some(mesh)) = (&mut self.results, &self.mesh) else { return false };
        let before = (r.field, r.side);
        ComboBox::from_label("顯示").selected_text(r.field.name()).show_ui(ui, |ui| {
            for f in FIELDS {
                ui.selectable_value(&mut r.field, f, f.name());
            }
        }).response.on_hover_text("S11、S22、S12 是沿著面的局部座標：1 是 X 軸在面上的投影，面垂直於 X 時改用 Z 軸");
        ui.horizontal(|ui| {
            ui.label("應力位置");
            ui.selectable_value(&mut r.side, 1, "外側 SPOS");
            ui.selectable_value(&mut r.side, 0, "內側 SNEG");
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

    /// 畫網格，或畫變形後的雲圖。
    pub fn draw(&self, result: bool) -> Drawing {
        let mut d = Drawing::default();
        let Some(m) = &self.mesh else { return d };
        let results = self.results.as_ref().filter(|_| result);
        for (e, quad) in m.mesh.quads.iter().enumerate() {
            let at = |n: usize| -> P3 {
                let x = m.mesh.nodes[n];
                results.map_or(x, |r| std::array::from_fn(|a| x[a] + r.scale * r.solution.displacement[n][a]))
            };
            let plain = PALETTE[m.element_face[e].0 % PALETTE.len()];
            contour::quad(&mut d, quad.map(at), plain, results.map(|r| (r.values[e], r.range)));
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
            shell: Shell { thickness: 10.0, outer: true, faces: vec![ids[0]] },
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
        w.build(&[&scene.parts[0].solid], &study.shell, &Seeds::size(5.0)).unwrap();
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
        assert_eq!(Shell::default(), Shell { thickness: 1.0, outer: true, faces: Vec::new() });
    }

    #[test]
    fn ready_needs_faces_without_problems() {
        let (scene, _, _, study) = beam();
        assert!(!Shell::default().ready(&scene));
        assert!(study.shell.ready(&scene) && study.shell.problems(&scene).next().is_none());
        let shaft = crate::testing::scene(crate::testing::SHAFT);
        // 階梯面是有孔的圓環。
        let ring = shaft.face_at([15.0, 3.0, 60.0]).unwrap();
        let shell = Shell { faces: vec![ring], ..Shell::default() };
        assert!(!shell.ready(&shaft));
        assert_eq!(shell.problems(&shaft).collect::<Vec<_>>(), [(ring, fem_mesh::FaceProblem::Hole)]);
    }

    #[test]
    fn tools_assign_faces_and_measure_thickness() {
        let (mut scene, _, [top, ..], _) = beam();
        scene.pick(&fem_geom::Ray { origin: [50.0, 10.0, 99.0], direction: [0.0, 0.0, -1.0] }, false);
        let mut h = panel([800.0, 600.0], |ui, (shell, scene, faces, section): &mut (Shell, Scene, bool, bool)| {
            match shell.tools(ui, scene) {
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
        let text = w.build(&[&scene.parts[0].solid], &study.shell, &Seeds::size(5.0)).unwrap();
        assert_eq!(text, "80 個元素、105 個節點，最差品質 1.00");
        assert!(w.build(&[&scene.parts[0].solid], &Shell::default(), &Seeds::size(5.0)).is_err());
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
        let mut h = panel([800.0, 600.0], |ui, (w, redraw): &mut (Work, bool)| *redraw |= w.result_tools(ui), (w, false));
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
        assert!(Work::default().draw(true).surface.is_empty());
        let (w, _) = solved();
        let (mesh, result) = (w.draw(false), w.draw(true));
        assert_eq!((mesh.surface.len(), result.surface.len()), (80 * 6, 80 * 6));
        assert!(mesh.surface.iter().all(|v| v.value < 0.0 && v.position[2] == 10.0));
        assert!(result.surface.iter().all(|v| (0.0..=1.0).contains(&v.value)));
        assert!(result.surface.iter().any(|v| v.position[2] < 9.0), "往下彎，而且有放大");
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
}
