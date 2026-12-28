//! 樑元素（B31）：把每塊細長的桿件換成一條線，斷面自動量出來；以及把條件轉到樑上，和結果顯示。

use crate::{
    app::nice,
    background::{self, Job},
    contour::{self, Field},
    motion,
    scene::PALETTE,
    study::{self, Kind, Study},
    viewport::{Drawing, Vertex},
};
use eframe::egui::{self, ComboBox, DragValue, Ui};
use fem_core::{BeamLoad, BeamModel, BeamSolution, Elastic, P3, Profile};
use fem_geom::{Solid, cross, distance, dot, sub};
use fem_mesh::{BeamMesh, BeamProblem, Member, Seeds, beam_mesh, member};
use std::sync::mpsc::{Receiver, TryRecvError};

/// 桿件比斷面長不到這個倍數時，提醒樑理論不準。
const SLENDER: f64 = 5.0;

impl Study {
    pub fn beam_model(&self, mesh: &BeamMesh) -> fem_core::Result<BeamModel> {
        let mut m = BeamModel {
            nodes: mesh.nodes.clone(),
            lines: mesh.lines.clone(),
            sections: mesh.element_part.iter().map(|&p| (mesh.members[p].profile, mesh.members[p].n1)).collect(),
            material: Elastic::new(self.e, self.nu)?,
            loads: Vec::new(),
            fixed: Default::default(),
        };
        for c in &self.conditions {
            let on: Vec<_> = c.faces.iter().filter_map(|f| mesh.faces.get(f).map(|on| (f.0, on))).collect();
            match c.kind {
                Kind::Fix(d) | Kind::Clamp(d) => {
                    let mut freedoms: Vec<usize> = (0..3).filter(|&a| d[a]).collect();
                    if matches!(c.kind, Kind::Clamp(_)) {
                        freedoms.extend(3..6);
                    }
                    on.iter().for_each(|(_, on)| m.fix(on.nodes.iter().copied(), &freedoms));
                }
                // 要等所有的固定都設好，最後一起加。
                Kind::Move(_) => {}
                Kind::Pressure(p) => on.iter().for_each(|(part, on)| push(&mut m, mesh, *part, on, on.area.map(|a| -p * a))),
                Kind::Force(force) => {
                    let total: f64 = on.iter().map(|(_, on)| on.size).sum();
                    on.iter().for_each(|(part, on)| push(&mut m, mesh, *part, on, force.map(|c| c * on.size / total)));
                }
                // 樑只有靜力分析，用不到。
                Kind::Velocity(_) => {}
            }
        }
        for moved in motion::assigned(&self.conditions, |f| mesh.face_nodes(f)) {
            m.fixed.extend(moved);
        }
        Ok(m)
    }
}

/// 作用在面形心上的力，換算成作用在樑軸線上的力與偏心力矩。
fn push(m: &mut BeamModel, mesh: &BeamMesh, part: usize, on: &fem_mesh::OnBeam, force: P3) {
    if on.elements.is_empty() {
        let share = 1.0 / on.nodes.len() as f64;
        for &node in &on.nodes {
            let moment = cross(sub(on.centre, m.nodes[node]), force).map(|c| share * c);
            m.loads.push(BeamLoad::Node { node, force: force.map(|c| share * c), moment });
        }
        return;
    }
    let [a, b] = mesh.members[part].ends;
    let along = sub(b, a);
    let r = sub(on.centre, a);
    let s = dot(r, along) / dot(along, along);
    let moment = cross(std::array::from_fn(|k| r[k] - s * along[k]), force);
    for &(element, share) in &on.elements {
        let [p, q] = m.lines[element].map(|n| m.nodes[n]);
        let per = share / distance(p, q);
        m.loads.push(BeamLoad::Line { element, force: force.map(|c| per * c), moment: moment.map(|c| per * c) });
    }
}

const FIELDS: [Field; 8] = [
    Field::Stress(0), Field::Displacement, Field::Force(0), Field::Force(1), Field::Force(2), Field::Force(3), Field::Force(4), Field::Force(5),
];

fn length(u: &P3) -> f64 {
    dot(*u, *u).sqrt()
}

/// 斷面上任一點的應力。應力在斷面上是平面，用四個點的值就能決定。
fn stress_at(profile: &Profile, s: &[f64; 4], x: [f64; 2]) -> f64 {
    let points = profile.points();
    let slope = |a: usize| {
        let (top, bottom) = points.iter().zip(s).fold((0.0, 0.0), |(t, b), (p, s)| (t + p[a] * s, b + p[a] * p[a]));
        top / bottom
    };
    s.iter().sum::<f64>() / 4.0 + slope(0) * x[0] + slope(1) * x[1]
}

pub struct Results {
    solution: BeamSolution,
    pub field: Field,
    scale: f64,
    pub range: [f64; 2],
}

impl Results {
    /// 用 Abaqus 的名稱與編號整理的結果。
    pub fn frames(&self) -> Vec<fem_abaqus::Frame> {
        fem_abaqus::Frame::beam(&self.solution)
    }

    /// 節點的反力，不含反力矩。
    pub fn reaction(&self, node: usize) -> P3 {
        let r = &self.solution.reaction[node];
        [r[0], r[1], r[2]]
    }

    /// 元素 `e` 第 `end` 端、斷面上 `x` 這一點的值。
    fn value(&self, mesh: &BeamMesh, e: usize, end: usize, x: [f64; 2]) -> f64 {
        match self.field {
            Field::Displacement => length(&self.solution.displacement[mesh.lines[e][end]]),
            Field::Force(i) => self.solution.forces[e][i],
            _ => stress_at(&mesh.members[mesh.element_part[e]].profile, &self.solution.stress[e], x),
        }
    }

    fn update(&mut self, mesh: &BeamMesh) {
        let all: Vec<f64> = (0..mesh.lines.len()).flat_map(|e| {
            let points = mesh.members[mesh.element_part[e]].profile.points();
            [0, 1].into_iter().flat_map(move |end| points.map(|x| (e, end, x)))
        }).map(|(e, end, x)| self.value(mesh, e, end, x)).collect();
        self.range = contour::range(&all);
    }
}

impl Job for BeamModel {
    type Message = fem_core::Result<BeamSolution>;
    const NAME: &str = "beam";

    fn run(self, send: &(dyn Fn(Self::Message) -> bool + Sync)) {
        // 使用者可能已經改了模型而不再等這個答案，送不出去也沒關係。
        send(self.solve());
    }
}

/// 目前的樑網格與結果。
#[derive(Default)]
pub struct Work {
    pub mesh: Option<BeamMesh>,
    /// 每塊量出來的斷面。模型改變後要重找。
    pub members: Option<Vec<Result<Member, BeamProblem>>>,
    pub results: Option<Results>,
    pub solving: Option<Receiver<fem_core::Result<BeamSolution>>>,
}

impl Work {
    /// 量出每塊的斷面；已經找過就不重找。
    pub fn find_members<'a>(&mut self, solids: impl Iterator<Item = &'a Solid>) {
        if self.members.is_none() {
            self.members = Some(solids.map(member).collect());
        }
    }

    /// 第 `part` 塊的說明，以及能不能當成樑。
    pub fn describe(&self, part: usize) -> Option<(String, bool)> {
        Some(match self.members.as_ref()?.get(part)? {
            Ok(m) => (format!("{}，長 {}", fem_mesh::describe(&m.profile), tidy(distance(m.ends[0], m.ends[1]))), true),
            Err(e) => (format!("這塊{e}，不能用樑"), false),
        })
    }

    pub fn ready(&self) -> bool {
        self.members.as_ref().is_some_and(|m| m.iter().all(Result::is_ok))
    }

    pub fn forget_results(&mut self) {
        self.results = None;
        self.solving = None;
    }

    pub fn build(&mut self, solids: &[&Solid], seeds: &Seeds) -> Result<String, fem_mesh::Error> {
        let m = beam_mesh(solids, seeds)?;
        let mut text = format!("{} 個元素、{} 個節點", m.lines.len(), m.nodes.len());
        let short = m.members.iter().map(|b| distance(b.ends[0], b.ends[1]) / fem_mesh::depth(&b.profile)).fold(f64::INFINITY, f64::min);
        if short < SLENDER {
            text += &format!("。注意：有桿件的長度只有斷面的 {short:.1} 倍，用樑計算不準，建議改用實體元素");
        }
        let pieces = m.pieces();
        if pieces > 1 {
            text += &format!("。注意：分成 {pieces} 個不相連的部分");
        }
        self.mesh = Some(m);
        Ok(text)
    }

    pub fn solve(&mut self, study: &Study, ctx: &egui::Context) -> fem_core::Result<String> {
        if let Some(mesh) = &self.mesh {
            let model = study.beam_model(mesh)?;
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
        let stress = solution.stress.as_flattened().iter().fold(0.0f64, |m, s| m.max(s.abs()));
        let scale = if largest > 0.0 { nice(0.05 * diagonal / largest) } else { 1.0 };
        let mut r = Results { solution, field: Field::Stress(0), scale, range: [0.0; 2] };
        r.update(mesh);
        self.results = Some(r);
        Some(format!("計算完成，最大位移 {largest:.4} mm，最大軸向應力 {stress:.2} MPa"))
    }

    /// 回傳畫面是否要重畫。
    pub fn result_tools(&mut self, ui: &mut Ui) -> bool {
        let (Some(r), Some(mesh)) = (&mut self.results, &self.mesh) else { return false };
        let before = r.field;
        ComboBox::from_label("顯示").selected_text(r.field.name()).show_ui(ui, |ui| {
            for f in FIELDS {
                ui.selectable_value(&mut r.field, f, f.name());
            }
        }).response.on_hover_text("S11 是沿著桿件的應力；內力的 1、2 是斷面的兩個方向，和 Abaqus 相同");
        let mut redraw = r.field != before;
        if redraw {
            r.update(mesh);
        }
        ui.horizontal(|ui| {
            ui.label("變形放大");
            redraw |= ui.add(DragValue::new(&mut r.scale).range(0.0..=1e9).prefix("×")).changed();
        });
        redraw
    }

    /// 把斷面沿著每個元素拉出來畫；有結果時畫變形後的雲圖。
    pub fn draw(&self, result: bool) -> Drawing {
        let mut d = Drawing::default();
        let Some(m) = &self.mesh else { return d };
        let results = self.results.as_ref().filter(|_| result);
        for (e, line) in m.lines.iter().enumerate() {
            let part = m.element_part[e];
            let Member { profile, n1, .. } = &m.members[part];
            let [a, b] = line.map(|n| m.nodes[n]);
            let t = sub(b, a).map(|c| c / distance(a, b));
            let n2 = cross(t, *n1);
            let outline = profile.outline();
            // 斷面跟著節點移動，也跟著節點轉。
            let ring = |end: usize| -> Vec<P3> {
                let n = line[end];
                outline.iter().map(|&[x, y]| {
                    let r: P3 = std::array::from_fn(|k| x * n1[k] + y * n2[k]);
                    let moved = results.map_or([0.0; 3], |s| {
                        let turn = cross(s.solution.rotation[n], r);
                        std::array::from_fn(|k| s.scale * (s.solution.displacement[n][k] + turn[k]))
                    });
                    std::array::from_fn(|k| m.nodes[n][k] + r[k] + moved[k])
                }).collect()
            };
            let rings = [ring(0), ring(1)];
            let plain = PALETTE[part % PALETTE.len()];
            let shade = |end: usize, i: usize| results.map(|s| contour::shade(s.value(m, e, end, outline[i]), s.range));
            for i in 0..outline.len() {
                let j = (i + 1) % outline.len();
                let corners = [(0, i), (0, j), (1, j), (1, i)];
                let p = corners.map(|(end, k)| rings[end][k]);
                let normal = cross(sub(p[1], p[0]), sub(p[3], p[0]));
                let size = length(&normal).max(f64::MIN_POSITIVE);
                d.surface.extend([0, 1, 2, 0, 2, 3].map(|c| {
                    let mut v = Vertex::new(p[c], normal.map(|x| x / size), plain);
                    if let Some(value) = shade(corners[c].0, corners[c].1) {
                        v.value = value;
                    }
                    v
                }));
            }
            for (end, r) in rings.into_iter().enumerate() {
                let sign = if end == 0 { -1.0 } else { 1.0 };
                d.surface.extend(cap(profile).into_iter().flatten().map(|i| {
                    let mut v = Vertex::new(r[i], t.map(|c| sign * c), plain);
                    if let Some(value) = shade(end, i) {
                        v.value = value;
                    }
                    v
                }));
                contour::border(&mut d, r);
            }
        }
        d
    }
}

/// 用三角形填滿斷面，數字是 `Profile::outline` 的第幾點。空心的斷面不填。
fn cap(p: &Profile) -> Vec<[usize; 3]> {
    let square = |[a, b, c, d]: [usize; 4]| [[a, b, c], [a, c, d]];
    match p {
        Profile::Rect { .. } => square([0, 1, 2, 3]).to_vec(),
        Profile::Circ { .. } => (1..p.outline().len() - 1).map(|i| [0, i, i + 1]).collect(),
        Profile::I { .. } => [[0, 1, 2, 11], [10, 3, 4, 9], [8, 5, 6, 7]].into_iter().flat_map(square).collect(),
        Profile::Pipe { .. } | Profile::Box { .. } => Vec::new(),
    }
}

/// 最多留四位小數。
fn tidy(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{scene::Scene, study::{Condition, Element, FaceId}, testing::{BEAM, H_BEAM, SHAFT, click, face, panel, scene}};
    use egui_kittest::kittest::Queryable;
    use std::sync::mpsc::channel;

    const LEFT: P3 = [0.0, 10.0, 5.0];
    const RIGHT: P3 = [100.0, 10.0, 5.0];
    const TOP: P3 = [50.0, 10.0, 10.0];

    /// 100×20×10 的樑，左端固定。
    fn bar(kind: Kind, at: P3) -> (Scene, Work, Study) {
        let scene = scene(BEAM);
        let on = |p: P3| -> Vec<FaceId> { vec![face(&scene, p)] };
        let study = Study {
            element: Element::B31,
            conditions: vec![Condition { kind: Kind::Clamp([true; 3]), faces: on(LEFT) }, Condition { kind, faces: on(at) }],
            ..Study::default()
        };
        let mut w = Work::default();
        w.build(&[&scene.parts[0].solid], &Seeds::size(5.0)).unwrap();
        (scene, w, study)
    }

    fn solved() -> (Work, Study) {
        let (scene, mut w, study) = bar(Kind::Force([0.0, 0.0, -1000.0]), RIGHT);
        w.solve(&study, &egui::Context::default()).unwrap();
        while w.results.is_none() {
            if let Some(text) = w.receive(scene.diagonal()) {
                assert!(text.starts_with("計算完成，最大位移 ") && text.contains("最大軸向應力"), "{text}");
            }
            std::thread::yield_now();
        }
        (w, study)
    }

    /// 端點受力與均布壓力，撓度都要和樑理論一致，反力要平衡。
    #[test]
    fn beam_model_matches_theory() {
        let i = 20.0 * 1000.0 / 12.0;
        let (e, l, shear) = (210_000.0, 100.0f64, 0.85 * 200.0 * 210_000.0 / 2.6);
        for (kind, at, total, want) in [
            (Kind::Force([0.0, 0.0, -1000.0]), RIGHT, 1000.0, 1000.0 * l.powi(3) / (3.0 * e * i) + 1000.0 * l / shear),
            (Kind::Pressure(2.0), TOP, 4000.0, 40.0 * l.powi(4) / (8.0 * e * i) + 40.0 * l * l / (2.0 * shear)),
        ] {
            let (_, w, study) = bar(kind, at);
            let s = study.beam_model(w.mesh.as_ref().unwrap()).unwrap().solve().unwrap();
            assert!((s.reaction.iter().map(|r| r[2]).sum::<f64>() - total).abs() < 1e-6);
            let got = s.displacement.iter().map(|u| -u[2]).fold(0.0, f64::max);
            assert!((got / want - 1.0).abs() < 5e-3, "{got} 應為 {want}");
        }
    }

    /// 力加在頂面，但往旁邊推：要多出繞軸線的扭矩。
    #[test]
    fn push_keeps_the_eccentric_moment() {
        let (_, w, study) = bar(Kind::Force([0.0, 100.0, 0.0]), TOP);
        let m = study.beam_model(w.mesh.as_ref().unwrap()).unwrap();
        let f = m.nodal_forces().unwrap();
        let total = |a: usize| f.iter().map(|f| f[a]).sum::<f64>();
        // r = (0, 0, 5)，F = (0, 100, 0)，r × F = (-500, 0, 0)。
        assert!((total(1) - 100.0).abs() < 1e-9 && (total(3) + 500.0).abs() < 1e-9);
        let (_, w, study) = bar(Kind::Force([10.0, 0.0, 0.0]), RIGHT);
        let m = study.beam_model(w.mesh.as_ref().unwrap()).unwrap();
        assert!(matches!(m.loads[..], [BeamLoad::Node { force: [10.0, ..], moment, .. }] if length(&moment) < 1e-9));
    }

    /// 指定端點往下 2 mm，需要的力要和樑理論一致。
    #[test]
    fn moving_the_end_needs_the_theoretical_force() {
        let (_, mut w, study) = bar(Kind::Move([None, None, Some(-2.0)]), RIGHT);
        w.solve(&study, &egui::Context::default()).unwrap();
        while w.results.is_none() {
            w.receive(100.0);
            std::thread::yield_now();
        }
        let (mesh, r) = (w.mesh.as_ref().unwrap(), w.results.as_ref().unwrap());
        let push = motion::Push::new(&study.conditions, |f| mesh.face_nodes(f)).unwrap();
        let per_newton = 100f64.powi(3) / (3.0 * 210_000.0 * 20.0 * 1000.0 / 12.0) + 100.0 / (0.85 * 200.0 * 210_000.0 / 2.6);
        assert!((push.force(|n| r.reaction(n)) * per_newton / 2.0 - 1.0).abs() < 0.01);
    }

    #[test]
    fn fixing_without_turning_leaves_the_rotation() {
        let (_, w, mut study) = bar(Kind::Velocity([1.0; 3]), RIGHT);
        study.conditions[0].kind = Kind::Fix([true, false, true]);
        let m = study.beam_model(w.mesh.as_ref().unwrap()).unwrap();
        assert_eq!(m.fixed.keys().map(|k| k.1).collect::<Vec<_>>(), [0, 2]);
        assert!(m.loads.is_empty(), "靜力分析用不到初速度");
        study.nu = 0.9;
        assert!(study.beam_model(w.mesh.as_ref().unwrap()).is_err());
    }

    #[test]
    fn stress_is_linear_over_the_section() {
        for p in [Profile::Rect { a: 4.0, b: 6.0 }, Profile::Circ { r: 3.0 }] {
            let s = p.points().map(|[x, y]| 5.0 + 2.0 * x - 3.0 * y);
            assert!((stress_at(&p, &s, [1.0, -0.5]) - 8.5).abs() < 1e-12);
        }
        assert_eq!((length(&[2.0, 3.0, 6.0]), tidy(1.000_000_1)), (7.0, 1.0));
    }

    #[test]
    fn members_are_described_once() {
        let (h, shaft) = (scene(H_BEAM), scene(SHAFT));
        let mut w = Work::default();
        assert!(w.describe(0).is_none() && !w.ready());
        w.find_members(h.parts.iter().map(|p| &p.solid));
        assert_eq!(w.describe(0), Some(("I 形 高 200、寬 100、翼板 8、腹板 5.5，長 500".into(), true)));
        w.find_members(shaft.parts.iter().map(|p| &p.solid));
        assert!(w.ready(), "找過就不重找");
        w.members = None;
        w.find_members(shaft.parts.iter().map(|p| &p.solid));
        assert!(!w.ready() && w.describe(0).is_some_and(|d| !d.1 && d.0.contains("不是等斷面")));
    }

    #[test]
    fn build_warns_about_short_and_loose_members() {
        let mut w = Work::default();
        let bar = |x: f64, l: f64| Solid::block([x, 0.0, 0.0], [x + 10.0, 10.0, l]).unwrap();
        assert_eq!(w.build(&[&bar(0.0, 100.0)], &Seeds::size(10.0)).unwrap(), "10 個元素、11 個節點");
        let text = w.build(&[&bar(0.0, 100.0), &bar(50.0, 30.0)], &Seeds::size(10.0)).unwrap();
        assert!(text.contains("3.0 倍") && text.contains("2 個不相連"), "{text}");
        assert!(w.build(&[&bar(0.0, 100.0)], &Seeds::size(0.0)).is_err() && w.mesh.is_some(), "失敗時留著原本的網格");
    }

    #[test]
    fn receive_reports_failures() {
        let (_, mut w, mut study) = bar(Kind::Pressure(1.0), TOP);
        assert_eq!(w.receive(1.0), None, "沒有在算");
        study.e = -1.0;
        assert!(w.solve(&study, &egui::Context::default()).is_err());
        let (send, receive) = channel();
        w.solving = Some(receive);
        assert_eq!(w.receive(1.0), None, "還沒算完");
        drop(send);
        assert_eq!(w.receive(1.0).as_deref(), Some(study::STOPPED));
        let (send, receive) = channel();
        w.solving = Some(receive);
        send.send(Err(fem_core::Error::Singular)).unwrap();
        assert_eq!(w.receive(1.0), Some(fem_core::Error::Singular.to_string()));
        w.solving = Some(channel().1);
        w.forget_results();
        assert!(w.solving.is_none() && w.results.is_none());
    }

    #[test]
    fn results_follow_the_chosen_field() {
        let (w, _) = solved();
        let mut h = panel([800.0, 600.0], |ui, (w, redraw): &mut (Work, bool)| *redraw |= w.result_tools(ui), (w, false));
        h.run();
        let range = |w: &Work| w.results.as_ref().unwrap().range;
        // 固定端第一個元素中點的彎矩是 1000 × 97.5。
        let want = 97_500.0 * 5.0 / (20.0 * 1000.0 / 12.0);
        assert!((range(&h.state().0)[1] / want - 1.0).abs() < 1e-3 && (range(&h.state().0)[0] / want + 1.0).abs() < 1e-3);
        click(&mut h, "顯示");
        click(&mut h, "位移大小 (mm)");
        assert!(h.state().1 && range(&h.state().0)[0] == 0.0);
        let w = &mut h.state_mut().0;
        let r = w.results.as_mut().unwrap();
        let shear = [1, 2].map(|i| {
            r.field = Field::Force(i);
            r.update(w.mesh.as_ref().unwrap());
            r.range[0].abs().max(r.range[1].abs())
        });
        assert!((shear[0].max(shear[1]) - 1000.0).abs() < 1e-3, "{shear:?}");
        assert!(r.frames()[0].values.contains_key("SF1"));
        w.forget_results();
        h.run();
        assert!(h.query_by_label("變形放大").is_none());
    }

    /// 填滿的面積要等於斷面積，每個三角形都是逆時針。
    #[test]
    fn cap_fills_solid_sections() {
        for (p, tolerance) in [(Profile::Rect { a: 4.0, b: 6.0 }, 1e-9), (Profile::I { h: 10.0, b: 6.0, tf: 1.0, tw: 0.5 }, 1e-9), (Profile::Circ { r: 3.0 }, 0.05)] {
            let o = p.outline();
            let areas: Vec<f64> = cap(&p).iter().map(|t| {
                let [a, b, c] = t.map(|i| o[i]);
                0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
            }).collect();
            assert!(areas.iter().all(|a| *a > 0.0));
            assert!((areas.iter().sum::<f64>() / p.properties().area - 1.0).abs() <= tolerance, "{p:?}");
        }
        assert!(cap(&Profile::Pipe { r: 3.0, t: 1.0 }).is_empty());
    }

    #[test]
    fn draw_extrudes_the_section() {
        assert!(Work::default().draw(true).surface.is_empty());
        let (w, _) = solved();
        let (mesh, result) = (w.draw(false), w.draw(true));
        assert_eq!((mesh.surface.len(), mesh.lines.len()), (20 * (4 * 6 + 2 * 6), 20 * 2 * 8));
        assert!(mesh.surface.iter().all(|v| v.value < 0.0 && (0.0..=10.0).contains(&v.position[2])));
        // 法線朝外：頂面的點往上。
        assert!(mesh.surface.chunks(3).filter(|q| q.iter().all(|v| v.position[2] > 9.999)).all(|q| q[0].normal[2] > 0.99));
        assert!(result.surface.iter().all(|v| (-1e-6..=1.0 + 1e-6).contains(&v.value)));
        assert!(result.surface.iter().any(|v| v.position[2] < -1.0), "往下彎，而且有放大");
    }
}
