//! 分析設定：材料、元素、拘束、載重。條件設在幾何面上，求解前才轉到網格，
//! 所以重切網格不必重新設定。

use crate::{dynamic::{Dynamic, Method}, nonlinear::Nonlinear, shell::Shell};
use fem_core::{Elastic, ElementType, Explicit, History, Load, Model, P3, Path, Result, Solution, Trial};
use fem_mesh::HexMesh;
use serde::{Deserialize, Serialize};
use std::{sync::mpsc::{Receiver, channel}, time::{Duration, Instant}};

/// (第幾塊, 第幾面)
pub type FaceId = (usize, usize);

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Kind {
    /// 固定的方向。
    Fix([bool; 3]),
    /// 固定的方向，加上全部轉角。實體沒有轉角，等於 `Fix`。
    Clamp([bool; 3]),
    /// MPa，正值往內推。
    Pressure(f64),
    /// 平均分布在所有選取面上的合力，N。
    Force(P3),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Condition {
    pub kind: Kind,
    pub faces: Vec<FaceId>,
}

impl Kind {
    pub fn is_support(&self) -> bool {
        matches!(self, Self::Fix(_) | Self::Clamp(_))
    }
}

/// 使用者選的元素。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Element {
    Solid(ElementType),
    S4R,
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
            Kind::Pressure(p) => format!("壓力 {p} MPa（{n} 個面）"),
            Kind::Force([x, y, z]) => format!("合力 ({x}, {y}, {z}) N（{n} 個面）"),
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
        }
    }
}

impl Study {
    /// 實體模型要用哪一種求解器。
    pub fn analysis(&self) -> Result<Analysis> {
        Ok(match self.method {
            Method::Explicit => Analysis::Explicit(self.dynamic.settings()),
            Method::Static if self.nonlinear.active() => Analysis::Nonlinear(self.nonlinear.settings()?),
            Method::Static => Analysis::Linear,
        })
    }

    /// 實體模型。
    pub fn model(&self, mesh: &HexMesh, element: ElementType) -> Result<Model> {
        // Abaqus/Explicit 的沙漏係數和 Abaqus/Standard 不同。
        let element = match (element, self.method) {
            (ElementType::C3D8R { .. }, Method::Explicit) => ElementType::C3D8R_EXPLICIT,
            _ => element,
        };
        let mut m = Model::new(mesh.mesh.clone(), Elastic::new(self.e, self.nu)?, element);
        for c in &self.conditions {
            let on: Vec<_> = c.faces.iter().flat_map(|&(p, f)| mesh.faces[p][f].iter().copied()).collect();
            match c.kind {
                Kind::Fix(d) | Kind::Clamp(d) => {
                    let directions: Vec<usize> = (0..3).filter(|&a| d[a]).collect();
                    for &(p, f) in &c.faces {
                        m.fix(mesh.face_nodes(p, f), &directions);
                    }
                }
                Kind::Pressure(pressure) => {
                    m.loads.extend(on.iter().map(|&(element, face)| Load::Pressure { element, face, pressure }));
                }
                Kind::Force(force) => {
                    let area: f64 = on.iter().map(|&f| m.face_area(f)).sum();
                    let traction = force.map(|c| c / area);
                    m.loads.extend(on.iter().map(|&(element, face)| Load::Traction { element, face, traction }));
                }
            }
        }
        Ok(m)
    }
}

pub enum Analysis {
    Linear,
    Nonlinear(fem_core::Nonlinear),
    Explicit(Explicit),
}

/// 背景計算沒有回傳就結束時的說明。
pub const STOPPED: &str = "計算中途停止，可能是記憶體不足。請加大元素再試";

pub enum Outcome {
    Static(Solution),
    Nonlinear(Path),
    Explicit(History),
}

pub enum Update {
    /// 完成的比例，以及估計還要多久。只有 explicit 會回報。
    Progress(f64, Duration),
    /// 非線性分析的進度。
    Loading(Trial),
    Done(Result<Outcome>),
}

/// 在背景求解，介面才不會卡住。每次有新消息就呼叫 `wake`。
/// 丟掉接收端，非線性與動態分析就會停止。
pub fn solve(model: Model, analysis: Analysis, wake: impl Fn() + Send + Sync + 'static) -> Receiver<Update> {
    let (send, receive) = channel();
    std::thread::spawn(move || {
        let answer = match analysis {
            Analysis::Linear => model.solve().map(Outcome::Static),
            Analysis::Nonlinear(settings) => model.solve_nonlinear(&settings, |trial| {
                let wanted = send.send(Update::Loading(trial)).is_ok();
                wake();
                wanted
            }).map(Outcome::Nonlinear),
            Analysis::Explicit(settings) => {
                let start = Instant::now();
                model.solve_explicit(&settings, |p| {
                    let done = p.step as f64 / p.steps as f64;
                    let left = start.elapsed().mul_f64((1.0 - done) / done.max(1e-3));
                    let wanted = send.send(Update::Progress(done, left)).is_ok();
                    wake();
                    wanted
                }).map(Outcome::Explicit)
            }
        };
        // 使用者可能已經改了模型而不再等這個答案，送不出去也沒關係。
        let _ = send.send(Update::Done(answer));
        wake();
    });
    receive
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
