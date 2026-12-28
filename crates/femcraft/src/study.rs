//! 分析設定：材料、元素、拘束、載重。條件設在幾何面上，求解前才轉到網格，
//! 所以重切網格不必重新設定。

use crate::{background::{self, Job}, contact::Contact, dynamic::{Dynamic, Method}, motion, nonlinear::Nonlinear, shell::Shell};
use fem_core::{Elastic, ElementType, Explicit, History, Load, Model, P3, Path, Result, Solution, Trial};
use fem_mesh::HexMesh;
use serde::{Deserialize, Serialize};
use std::{sync::mpsc::Receiver, time::Duration};
use web_time::Instant;

/// (第幾塊, 第幾面)
pub type FaceId = (usize, usize);

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Kind {
    /// 固定的方向。
    Fix([bool; 3]),
    /// 固定的方向，加上全部轉角。實體沒有轉角，等於 `Fix`。
    Clamp([bool; 3]),
    /// 每個方向移動多少 mm；沒有值的方向可以自由移動。
    Move([Option<f64>; 3]),
    /// MPa，正值往內推。
    Pressure(f64),
    /// 平均分布在所有選取面上的合力，N。
    Force(P3),
    /// 選取面所在的整個零件一開始的速度，m/s。只用在動態分析。
    Velocity(P3),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Condition {
    pub kind: Kind,
    pub faces: Vec<FaceId>,
}

impl Kind {
    pub fn is_support(&self) -> bool {
        matches!(self, Self::Fix(_) | Self::Clamp(_) | Self::Move(_))
    }

    /// 會讓靜力分析的零件變形。
    fn is_load(&self) -> bool {
        match self {
            Self::Pressure(_) | Self::Force(_) => true,
            Self::Move(by) => by.iter().flatten().any(|&v| v != 0.0),
            _ => false,
        }
    }
}

/// 使用者選的元素。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Element {
    Solid(ElementType),
    C3D10,
    C3D4,
    S4R,
    S3R,
    B31,
}

impl Element {
    /// 全部的元素，測試用。
    #[cfg(test)]
    pub const ALL: [Self; 7] = [Self::Solid(ElementType::C3D8R), Self::Solid(ElementType::C3D8), Self::C3D10, Self::C3D4, Self::S4R, Self::S3R, Self::B31];

    pub fn name(self) -> &'static str {
        match self {
            Self::Solid(ElementType::C3D8R { .. }) => "C3D8R",
            Self::Solid(ElementType::C3D8) => "C3D8",
            Self::C3D10 => "C3D10",
            Self::C3D4 => "C3D4",
            Self::S4R => "S4R",
            Self::S3R => "S3R",
            Self::B31 => "B31",
        }
    }

    /// 給選單的一句說明。
    pub fn about(self) -> &'static str {
        match self {
            Self::Solid(ElementType::C3D8R { .. }) => "六面體，減積分。較快，彎曲時不會過硬；太粗會有沙漏變形",
            Self::Solid(ElementType::C3D8) => "六面體，全積分。沒有沙漏；厚度方向元素太少時，彎曲會過硬",
            Self::C3D10 => "四面體，10 個節點。形狀複雜的零件不必切割，結果準確",
            Self::C3D4 => "四面體，4 個節點。不必切割，但是過硬，只適合粗略估計",
            Self::S4R => "四邊形殼。用面加厚度代表薄件",
            Self::S3R => "三角形殼。面可以有孔、可以是任何形狀；要切得比 S4R 細",
            Self::B31 => "樑。用一條線代表細長的桿件，斷面自動量出來",
        }
    }

    pub fn is_tet(self) -> bool {
        matches!(self, Self::C3D10 | Self::C3D4)
    }

    pub fn is_shell(self) -> bool {
        matches!(self, Self::S4R | Self::S3R)
    }

    /// 節點有轉角的元素。
    pub fn turns(self) -> bool {
        self.is_shell() || self == Self::B31
    }

    /// 只能做線性靜力分析。
    pub fn linear_only(self) -> bool {
        !matches!(self, Self::Solid(_))
    }
}

impl Condition {
    pub fn describe(&self) -> String {
        let n = self.faces.len();
        match self.kind {
            Kind::Fix(d) | Kind::Clamp(d) => {
                let axes: String = ["X", "Y", "Z"].iter().zip(d).filter(|(_, on)| *on).map(|(a, _)| *a).collect();
                let turn = if matches!(self.kind, Kind::Clamp(_)) { " 轉角" } else { "" };
                format!("固定 {axes}{turn}（{n} 個面）")
            }
            Kind::Move(by) => {
                let parts: Vec<String> = ["X", "Y", "Z"].iter().zip(by).filter_map(|(a, v)| Some(format!("{a} {} mm", v?))).collect();
                format!("移動 {}（{n} 個面）", parts.join("、"))
            }
            Kind::Pressure(p) => format!("壓力 {p} MPa（{n} 個面）"),
            Kind::Force([x, y, z]) => format!("合力 ({x}, {y}, {z}) N（{n} 個面）"),
            Kind::Velocity([x, y, z]) => format!("初速度 ({x}, {y}, {z}) m/s（整個零件）"),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Study {
    pub e: f64,
    pub nu: f64,
    pub element: Element,
    pub shell: Shell,
    pub conditions: Vec<Condition>,
    pub method: Method,
    /// 只用在靜力分析。
    pub nonlinear: Nonlinear,
    pub dynamic: Dynamic,
    /// 只用在實體元素。
    pub contact: Contact,
}

impl Default for Study {
    fn default() -> Self {
        // 一般結構鋼。
        Self {
            e: 210_000.0,
            nu: 0.3,
            element: Element::Solid(ElementType::C3D8R),
            shell: Shell::default(),
            conditions: Vec::new(),
            method: Method::default(),
            nonlinear: Nonlinear::default(),
            dynamic: Dynamic::default(),
            contact: Contact::default(),
        }
    }
}

impl Study {
    /// 靜力分析要不要一段一段加載重並反覆修正。
    pub fn iterates(&self) -> bool {
        !self.element.linear_only() && (self.nonlinear.active() || self.contact.on)
    }

    /// 零件之間用接觸，不是黏在一起。
    pub fn touching(&self) -> bool {
        !self.element.linear_only() && self.contact.on
    }

    /// 有面被指定要移動。
    pub fn moves(&self) -> bool {
        self.conditions.iter().any(|c| matches!(c.kind, Kind::Move(_)))
    }

    /// 有零件一開始就在動。
    pub fn moving(&self) -> bool {
        !self.element.linear_only() && self.method == Method::Explicit && self.conditions.iter().any(|c| matches!(c.kind, Kind::Velocity(v) if v != [0.0; 3]))
    }

    /// 開始分析之前還缺什麼。零件一開始就在動時，不需要固定或載重。
    pub fn missing(&self) -> Option<&'static str> {
        let supports = |c: &Condition| c.kind.is_support();
        let loads = |c: &Condition| c.kind.is_load();
        if self.method == Method::Explicit && !self.element.linear_only() && self.moves() {
            Some("動態分析還不能指定位移，請刪掉它，或改用靜力")
        } else if self.moving() {
            None
        } else if !self.conditions.iter().any(supports) {
            Some("還沒設定固定的面")
        } else if !self.conditions.iter().any(loads) {
            Some("還沒設定載重")
        } else {
            None
        }
    }

    /// 實體模型要用哪一種求解器。
    pub fn analysis(&self) -> Result<Analysis> {
        if self.element.linear_only() {
            return Ok(Analysis::Linear);
        }
        Ok(match self.method {
            Method::Explicit => Analysis::Explicit(self.dynamic.settings()),
            Method::Static if self.iterates() => Analysis::Nonlinear(self.nonlinear.settings()?),
            Method::Static => Analysis::Linear,
        })
    }

    /// 實體模型。四面體的網格不看 `element`。
    pub fn model(&self, mesh: &HexMesh, element: ElementType) -> Result<Model> {
        // Abaqus/Explicit 的沙漏係數和 Abaqus/Standard 不同。
        let element = match (element, self.method) {
            (ElementType::C3D8R { .. }, Method::Explicit) => ElementType::C3D8R_EXPLICIT,
            _ => element,
        };
        let mut m = Model::new(mesh.mesh.clone(), Elastic::new(self.e, self.nu)?, element);
        if self.touching() {
            m.contact = Some(fem_core::Contact { bodies: mesh.element_bodies(), friction: self.contact.friction });
        }
        if self.moving() {
            m.velocity = vec![[0.0; 3]; m.mesh.nodes.len()];
        }
        for c in &self.conditions {
            let on: Vec<_> = c.faces.iter().flat_map(|&(p, f)| mesh.faces[p][f].iter().copied()).collect();
            match c.kind {
                Kind::Fix(d) | Kind::Clamp(d) => {
                    let directions: Vec<usize> = (0..3).filter(|&a| d[a]).collect();
                    for &(p, f) in &c.faces {
                        m.fix(mesh.face_nodes(p, f), &directions);
                    }
                }
                // 要等所有的固定都設好，最後一起加。
                Kind::Move(_) => {}
                Kind::Pressure(pressure) => {
                    m.loads.extend(on.iter().map(|&(element, face)| Load::Pressure { element, face, pressure }));
                }
                Kind::Force(force) => {
                    let area: f64 = on.iter().map(|&f| m.face_area(f)).sum();
                    let traction = force.map(|c| c / area);
                    m.loads.extend(on.iter().map(|&(element, face)| Load::Traction { element, face, traction }));
                }
                Kind::Velocity(v) => {
                    if !self.moving() {
                        continue;
                    }
                    let moving: Vec<usize> = c.faces.iter().map(|f| mesh.bodies[f.0]).collect();
                    for (e, body) in mesh.element_bodies().into_iter().enumerate() {
                        if moving.contains(&body) {
                            // 1 m/s = 1000 mm/s
                            mesh.mesh.hexes[e].iter().for_each(|&n| m.velocity[n] = v.map(|c| 1e3 * c));
                        }
                    }
                }
            }
        }
        for moved in motion::assigned(&self.conditions, |(p, f)| mesh.face_nodes(p, f)) {
            if !self.nonlinear.back {
                m.let_go.extend(moved.keys());
            }
            m.fixed.extend(moved);
        }
        Ok(m)
    }
}

#[derive(Serialize, Deserialize)]
pub enum Analysis {
    Linear,
    Nonlinear(fem_core::Nonlinear),
    Explicit(Explicit),
}

/// 背景計算沒有回傳就結束時的說明。
pub const STOPPED: &str = "計算中途停止，可能是記憶體不足。請加大元素再試";

#[derive(Serialize, Deserialize)]
pub enum Outcome {
    Static(Solution),
    Nonlinear(Path),
    Explicit(History),
}

#[derive(Serialize, Deserialize)]
pub enum Update {
    /// 完成的比例，以及估計還要多久。只有 explicit 會回報。
    Progress(f64, Duration),
    /// 非線性分析的進度。
    Loading(Trial),
    Done(Result<Outcome>),
}

#[derive(Serialize, Deserialize)]
pub struct Solid {
    pub model: Model,
    pub analysis: Analysis,
}

impl Job for Solid {
    type Message = Update;
    const NAME: &str = "solid";

    fn run(self, send: &(dyn Fn(Update) -> bool + Sync)) {
        let Self { model, analysis } = self;
        let answer = match analysis {
            Analysis::Linear => model.solve().map(Outcome::Static),
            Analysis::Nonlinear(settings) => model.solve_nonlinear(&settings, |trial| send(Update::Loading(trial))).map(Outcome::Nonlinear),
            Analysis::Explicit(settings) => {
                let start = Instant::now();
                model.solve_explicit(&settings, |p| {
                    let done = p.step as f64 / p.steps as f64;
                    let left = start.elapsed().mul_f64((1.0 - done) / done.max(1e-3));
                    send(Update::Progress(done, left))
                }).map(Outcome::Explicit)
            }
        };
        // 使用者可能已經改了模型而不再等這個答案，送不出去也沒關係。
        send(Update::Done(answer));
    }
}

/// 在背景求解，介面才不會卡住。每次有新消息就呼叫 `wake`。
/// 丟掉接收端，非線性與動態分析就會停止。
pub fn solve(model: Model, analysis: Analysis, wake: impl Fn() + Send + Sync + 'static) -> Receiver<Update> {
    background::start(Solid { model, analysis }, wake)
}

#[cfg(test)]
mod tests {
    use super::*;
    use fem_geom::Solid;

    #[test]
    fn total_force_is_spread_over_all_chosen_faces() {
        let plane = fem_geom::CutPlane::new([0.0, 6.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let parts = Solid::block([0.0; 3], [50.0, 20.0, 10.0]).unwrap().split(&fem_geom::Cutter::Plane(plane)).unwrap();
        let mesh = fem_mesh::mesh(&parts.iter().collect::<Vec<_>>(), &fem_mesh::Seeds::size(5.0)).unwrap();
        let ends = |x: f64| -> Vec<FaceId> {
            (0..2).flat_map(|p| (0..6).map(move |f| (p, f)))
                .filter(|&(p, f)| mesh.face_nodes(p, f).iter().all(|&n| (mesh.mesh.nodes[n][0] - x).abs() < 1e-9)).collect()
        };
        assert_eq!(ends(50.0).len(), 2);
        let study = Study {
            conditions: vec![
                Condition { kind: Kind::Fix([true; 3]), faces: ends(0.0) },
                Condition { kind: Kind::Force([100.0, -30.0, 7.0]), faces: ends(50.0) },
            ],
            ..Default::default()
        };
        let s = study.model(&mesh, ElementType::C3D8R).unwrap().solve().unwrap();
        for (a, want) in [-100.0, 30.0, -7.0].into_iter().enumerate() {
            let got: f64 = s.reaction.iter().map(|r| r[a]).sum();
            assert!((got - want).abs() < 1e-6, "{got} 應為 {want}");
        }
    }

    fn block() -> HexMesh {
        fem_mesh::mesh(&[&Solid::block([0.0; 3], [2.0, 1.0, 1.0]).unwrap()], &fem_mesh::Seeds::size(1.0)).unwrap()
    }

    /// 一端固定、另一端受力的小模型。
    fn model() -> Model {
        let mut m = Study::default().model(&block(), ElementType::C3D8).unwrap();
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
        let node = m.mesh.nodes_where(|p| p == [2.0, 1.0, 1.0])[0];
        m.loads.push(Load::Force { node, force: [100.0, 0.0, 0.0] });
        m
    }

    #[test]
    fn supports_are_not_loads() {
        let kinds = [Kind::Fix([true; 3]), Kind::Clamp([true; 3]), Kind::Move([None, None, Some(1.0)]), Kind::Pressure(1.0), Kind::Force([1.0; 3]), Kind::Velocity([1.0; 3])];
        assert_eq!(kinds.map(|k| k.is_support()), [true, true, true, false, false, false]);
        assert_eq!(kinds.map(|k| k.is_load()), [false, false, true, true, true, false]);
        assert!(!Kind::Move([Some(0.0), None, None]).is_load(), "移動 0 就是固定");
    }

    #[test]
    fn describe_every_kind() {
        let text = |kind| Condition { kind, faces: vec![(0, 0), (0, 1)] }.describe();
        assert_eq!(text(Kind::Fix([true, false, true])), "固定 XZ（2 個面）");
        assert_eq!(text(Kind::Clamp([false, true, false])), "固定 Y 轉角（2 個面）");
        assert_eq!(text(Kind::Move([Some(0.0), None, Some(-1.5)])), "移動 X 0 mm、Z -1.5 mm（2 個面）");
        assert_eq!(text(Kind::Pressure(2.5)), "壓力 2.5 MPa（2 個面）");
        assert_eq!(text(Kind::Force([1.0, 0.0, -3.0])), "合力 (1, 0, -3) N（2 個面）");
        assert_eq!(text(Kind::Velocity([0.0, 0.0, -3.0])), "初速度 (0, 0, -3) m/s（整個零件）");
    }

    #[test]
    fn elements_have_names_and_limits() {
        assert_eq!(Element::ALL.map(Element::name), ["C3D8R", "C3D8", "C3D10", "C3D4", "S4R", "S3R", "B31"]);
        assert_eq!(Element::ALL.map(Element::is_tet), [false, false, true, true, false, false, false]);
        assert_eq!(Element::ALL.map(Element::is_shell), [false, false, false, false, true, true, false]);
        assert_eq!(Element::ALL.map(Element::turns), [false, false, false, false, true, true, true]);
        assert_eq!(Element::ALL.map(Element::linear_only), [false, false, true, true, true, true, true]);
        let mut about = Element::ALL.map(Element::about).to_vec();
        about.sort_unstable();
        about.dedup();
        assert_eq!(about.len(), 7);
    }

    /// 先設好的動態、非線性、接觸，換成只能線性靜力的元素後都不能有作用。
    #[test]
    fn linear_elements_ignore_the_other_settings() {
        let mut s = Study { conditions: vec![velocity([1.0; 3])], method: Method::Explicit, contact: Contact { on: true, friction: 0.1 }, ..Default::default() };
        s.nonlinear.large = true;
        assert!(s.moving() && s.touching() && s.iterates());
        for element in Element::ALL.into_iter().filter(|e| e.linear_only()) {
            s.element = element;
            assert!(!s.moving() && !s.touching() && !s.iterates() && matches!(s.analysis(), Ok(Analysis::Linear)));
        }
    }

    /// 條件從幾何面轉到四面體網格，合力和反力要平衡。
    #[test]
    fn model_works_with_tetrahedra() {
        let solid = Solid::block([0.0; 3], [20.0, 10.0, 10.0]).unwrap();
        for quadratic in [false, true] {
            let mesh = fem_mesh::tet_mesh(&[&solid], &[0], true, quadratic, &fem_mesh::Seeds::size(5.0)).unwrap();
            let end = |x: f64| (0, (0..6).find(|&f| mesh.face_nodes(0, f).iter().all(|&n| (mesh.mesh.nodes[n][0] - x).abs() < 1e-9)).unwrap());
            let study = Study {
                element: if quadratic { Element::C3D10 } else { Element::C3D4 },
                conditions: vec![
                    Condition { kind: Kind::Fix([true; 3]), faces: vec![end(0.0)] },
                    Condition { kind: Kind::Pressure(2.0), faces: vec![end(20.0)] },
                    Condition { kind: Kind::Force([0.0, 30.0, 0.0]), faces: vec![end(20.0)] },
                ],
                ..Default::default()
            };
            let s = study.model(&mesh, ElementType::C3D8).unwrap().solve().unwrap();
            for (a, want) in [200.0, -30.0, 0.0].into_iter().enumerate() {
                assert!((s.reaction.iter().map(|r| r[a]).sum::<f64>() - want).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn iterates_with_contact_or_nonlinearity() {
        let mut s = Study::default();
        assert!(!s.iterates());
        s.contact.on = true;
        assert!(s.iterates() && matches!(s.analysis(), Ok(Analysis::Nonlinear(n)) if !n.large && n.hardening.is_none()));
        s.contact.on = false;
        s.nonlinear.large = true;
        assert!(s.iterates());
    }

    fn velocity(v: P3) -> Condition {
        Condition { kind: Kind::Velocity(v), faces: vec![(0, 0)] }
    }

    #[test]
    fn moving_needs_a_dynamic_analysis_and_a_speed() {
        let mut s = Study { conditions: vec![velocity([0.0; 3])], method: Method::Explicit, ..Default::default() };
        assert!(!s.moving());
        s.conditions.push(velocity([1.0, 0.0, 0.0]));
        assert!(s.moving());
        s.method = Method::Static;
        assert!(!s.moving());
    }

    #[test]
    fn missing_names_the_next_thing_to_set() {
        let mut s = Study::default();
        assert_eq!(s.missing(), Some("還沒設定固定的面"));
        s.conditions.push(Condition { kind: Kind::Fix([true; 3]), faces: vec![(0, 0)] });
        s.conditions.push(velocity([1.0; 3]));
        assert_eq!(s.missing(), Some("還沒設定載重"), "靜力分析用不到初速度");
        s.method = Method::Explicit;
        assert_eq!(s.missing(), None);
        s.element = Element::S4R;
        assert!(s.missing().is_some());
        s.conditions[1].kind = Kind::Pressure(1.0);
        assert_eq!(s.missing(), None);
        s.conditions[1].kind = Kind::Move([None, None, Some(-1.0)]);
        assert!(s.moves());
        assert_eq!(s.missing(), None, "殼一律用靜力分析");
        s.element = Element::Solid(ElementType::C3D8);
        assert!(s.missing().is_some_and(|why| why.contains("還不能指定位移")));
        s.method = Method::Static;
        assert_eq!(s.missing(), None);
        s.conditions.remove(1);
        assert!(!s.moves());
    }

    /// 移動的面壓縮 0.01：應力是 E × 0.01 / 2，反力要平衡。
    #[test]
    fn model_moves_faces_and_knows_what_to_let_go() {
        let mesh = block();
        let end = |x: f64| (0, (0..6).find(|&f| mesh.face_nodes(0, f).iter().all(|&n| (mesh.mesh.nodes[n][0] - x).abs() < 1e-9)).unwrap());
        let mut s = Study {
            nu: 0.0,
            conditions: vec![
                Condition { kind: Kind::Move([Some(-0.01), None, None]), faces: vec![end(2.0)] },
                Condition { kind: Kind::Fix([true; 3]), faces: vec![end(0.0)] },
            ],
            ..Default::default()
        };
        let m = s.model(&mesh, ElementType::C3D8).unwrap();
        assert_eq!((m.fixed.len(), m.let_go.len()), (4 * 3 + 4, 4));
        assert!(m.let_go.iter().all(|k| m.fixed[k] == -0.01));
        let r = m.solve().unwrap().reaction;
        let push = motion::Push::new(&s.conditions, |(p, f)| mesh.face_nodes(p, f)).unwrap();
        assert!((push.force(|n| r[n]) - 210_000.0 * 0.005).abs() < 1e-6);
        s.nonlinear.back = true;
        assert!(s.model(&mesh, ElementType::C3D8).unwrap().let_go.is_empty());
    }

    /// 兩個零件的接觸與初速度要對應到正確的元素和節點，切開的塊也要一起動。
    #[test]
    fn model_separates_parts_and_moves_a_whole_part() {
        let mut scene = crate::testing::scene(crate::testing::BLOCKS);
        scene.cut(crate::scene::Cut::Plane { origin: [30.0; 3], normal: [1.0, 0.0, 0.0] }).unwrap();
        let solids: Vec<_> = scene.parts.iter().map(|p| &p.solid).collect();
        let mesh = fem_mesh::mesh_bodies(&solids, &scene.bodies(), false, &fem_mesh::Seeds::size(10.0)).unwrap();
        let top = crate::testing::face(&scene, [25.0, 30.0, 40.0]);
        let mut study = Study {
            contact: Contact { on: true, friction: 0.25 },
            conditions: vec![Condition { kind: Kind::Velocity([0.0, 0.0, -2.0]), faces: vec![top] }],
            method: Method::Explicit,
            ..Default::default()
        };
        let m = study.model(&mesh, ElementType::C3D8R).unwrap();
        let contact = m.contact.clone().unwrap();
        assert_eq!((contact.friction, m.contact_pairs().unwrap().len()), (0.25, 1));
        assert_eq!(m.velocity.iter().filter(|v| **v == [0.0, 0.0, -2000.0]).count(), 27);
        assert_eq!(m.velocity.iter().filter(|v| **v == [0.0; 3]).count(), m.mesh.nodes.len() - 27);
        study.method = Method::Static;
        study.contact.on = false;
        let m = study.model(&mesh, ElementType::C3D8R).unwrap();
        assert!(m.velocity.is_empty() && m.contact.is_none());
    }

    #[test]
    fn default_is_linear_static_steel() {
        let s = Study::default();
        assert_eq!((s.e, s.nu, s.element, s.method), (210_000.0, 0.3, Element::Solid(ElementType::C3D8R), Method::Static));
        assert!(s.conditions.is_empty());
    }

    #[test]
    fn analysis_follows_the_settings() {
        let mut s = Study::default();
        assert!(matches!(s.analysis(), Ok(Analysis::Linear)));
        s.nonlinear.large = true;
        assert!(matches!(s.analysis(), Ok(Analysis::Nonlinear(n)) if n.large));
        s.nonlinear.plastic = true;
        s.nonlinear.table.clear();
        assert!(s.analysis().is_err());
        s.method = Method::Explicit;
        assert!(matches!(s.analysis(), Ok(Analysis::Explicit(_))), "動態分析不看塑性的表");
    }

    #[test]
    fn model_turns_pressure_and_clamps_into_the_mesh() {
        let mesh = block();
        let end = (0..6).find(|&f| mesh.face_nodes(0, f).iter().all(|&n| mesh.mesh.nodes[n][0] == 2.0)).unwrap();
        let mut study = Study {
            conditions: vec![
                Condition { kind: Kind::Clamp([true, false, true]), faces: vec![(0, end)] },
                Condition { kind: Kind::Pressure(3.0), faces: vec![(0, end)] },
            ],
            ..Default::default()
        };
        let m = study.model(&mesh, ElementType::C3D8).unwrap();
        assert_eq!(m.fixed.len(), 4 * 2, "實體沒有轉角");
        assert!(matches!(m.loads[..], [Load::Pressure { pressure: 3.0, .. }]));
        study.e = -1.0;
        assert!(study.model(&mesh, ElementType::C3D8).is_err());
    }

    #[test]
    fn solve_answers_from_the_background() {
        use std::sync::{Arc, atomic::{AtomicUsize, Ordering}};
        let nonlinear = fem_core::Nonlinear { hardening: None, large: true, increments: 2, release: true };
        let explicit = Explicit { density: 7.85e-9, duration: 1e-5, amplitude: fem_core::Amplitude::Smooth, frames: 2 };
        for (i, analysis) in [Analysis::Linear, Analysis::Nonlinear(nonlinear), Analysis::Explicit(explicit)].into_iter().enumerate() {
            let woken = Arc::new(AtomicUsize::new(0));
            let count = woken.clone();
            let all: Vec<Update> = solve(model(), analysis, move || { count.fetch_add(1, Ordering::SeqCst); }).into_iter().collect();
            let Some((Update::Done(Ok(answer)), progress)) = all.split_last() else { panic!("第 {i} 種沒有算完") };
            assert!(match i {
                0 => matches!(answer, Outcome::Static(_)) && progress.is_empty(),
                1 => matches!(answer, Outcome::Nonlinear(_)) && progress.iter().all(|u| matches!(u, Update::Loading(_))),
                _ => matches!(answer, Outcome::Explicit(_)) && progress.iter().all(|u| matches!(u, Update::Progress(..))),
            });
            assert!(i == 0 || !progress.is_empty());
            assert!(woken.load(Ordering::SeqCst) >= progress.len());
        }
        let mut free = model();
        free.fixed.clear();
        assert!(matches!(solve(free, Analysis::Linear, || {}).recv(), Ok(Update::Done(Err(fem_core::Error::Singular)))));
    }

    #[test]
    fn explicit_uses_its_own_hourglass_coefficient() {
        let solid = Solid::block([0.0; 3], [10.0; 3]).unwrap();
        let mesh = fem_mesh::mesh(&[&solid], &fem_mesh::Seeds::size(5.0)).unwrap();
        let used = |method, element| Study { method, ..Study::default() }.model(&mesh, element).unwrap().element;
        assert_eq!(used(Method::Static, ElementType::C3D8R), ElementType::C3D8R);
        assert_eq!(used(Method::Explicit, ElementType::C3D8R), ElementType::C3D8R_EXPLICIT);
        assert_eq!(used(Method::Explicit, ElementType::C3D8), ElementType::C3D8);
    }
}
