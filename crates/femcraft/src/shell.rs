//! 殼元素（S4R）：指定哪些面是殼、截面設定、把條件轉到殼網格，以及結果顯示。

use crate::{
    app::nice,
    contour::{self, Field},
    scene::{PALETTE, Scene},
    study::{self, FaceId, Kind, Study},
    viewport::Drawing,
};
use eframe::egui::{self, Button, Color32, ComboBox, DragValue, RichText, Ui};
use fem_core::{Elastic, P3, Section, ShellLoad, ShellModel, ShellSolution, mises};
use fem_geom::Solid;
use fem_mesh::{Seeds, ShellMesh, check_face, shell_mesh};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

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
            let (send, receive) = channel();
            std::thread::spawn(move || {
                // 使用者可能已經改了模型而不再等這個答案，送不出去也沒關係。
                let _ = send.send(model.solve());
                ctx.request_repaint();
            });
            self.solving = Some(receive);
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
    use crate::study::Condition;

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
}
