//! 2 節點樑元素 B31，每個節點 3 個位移加 3 個轉角；以及用它組成的線性靜力分析。
//!
//! 位移與轉角都用線性形狀函數，只在中點積分一次（Timoshenko 樑，有考慮橫向剪力變形）。
//! 細長的樑會因此過硬，所以和 Abaqus 一樣把橫向剪力剛度乘上 1 / (1 + 0.25·L²A / 12I)。
//!
//! 斷面的方向和 Abaqus 相同：t 沿著樑，n1 是斷面的 1 方向，n2 = t × n1。
//! 橫向剪力係數 k 取手冊的表：矩形 0.85、圓 0.89、圓管 0.53、方管與 I 形 0.44。

use crate::{Elastic, Error, P3, Result, shell4::{cross, dot, sub}, system::{self, Six}};
use serde::{Deserialize, Serialize};
use std::{collections::BTreeMap, f64::consts::PI};

/// 細長補償係數，Abaqus 的預設值。
const SLENDER: f64 = 0.25;

/// 斷面形狀，尺寸的意義和 Abaqus 的斷面庫相同。形心在原點。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Profile {
    /// 沿 1 方向寬 a，沿 2 方向高 b。
    Rect { a: f64, b: f64 },
    Circ { r: f64 },
    /// 外半徑 r、管壁厚 t。
    Pipe { r: f64, t: f64 },
    /// 外形沿 1 方向寬 a，沿 2 方向高 b，四邊同厚。
    Box { a: f64, b: f64, t: f64 },
    /// 沿 2 方向高 h，翼板沿 1 方向寬 b、厚 tf，腹板厚 tw。
    I { h: f64, b: f64, tf: f64, tw: f64 },
}

/// 斷面性質。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Properties {
    pub area: f64,
    /// 繞 1 軸的慣性矩 ∫x₂² dA。
    pub i1: f64,
    /// 繞 2 軸的慣性矩 ∫x₁² dA。
    pub i2: f64,
    /// 扭轉常數。
    pub j: f64,
    /// 橫向剪力係數。
    pub shear: f64,
}

/// 矩形的扭轉常數。
fn rect_torsion(a: f64, b: f64) -> f64 {
    let (long, short) = (a.max(b), a.min(b));
    let ratio = short / long;
    // 級數解：1/3 − (64/π⁵)·(b/a)·Σ tanh(nπa/2b)/n⁵，n 是奇數。
    let sum: f64 = (0..20).map(|k| f64::from(2 * k + 1)).map(|n| (n * PI / (2.0 * ratio)).tanh() / n.powi(5)).sum();
    long * short.powi(3) * (1.0 / 3.0 - 64.0 / PI.powi(5) * ratio * sum)
}

impl Profile {
    /// 尺寸合理：都大於 0，壁厚放得進去。
    pub fn valid(&self) -> bool {
        let positive = |v: &[f64]| v.iter().all(|v| v.is_finite() && *v > 0.0);
        match *self {
            Self::Rect { a, b } => positive(&[a, b]),
            Self::Circ { r } => positive(&[r]),
            Self::Pipe { r, t } => positive(&[r, t]) && t < r,
            Self::Box { a, b, t } => positive(&[a, b, t]) && 2.0 * t < a.min(b),
            Self::I { h, b, tf, tw } => positive(&[h, b, tf, tw]) && 2.0 * tf < h && tw < b,
        }
    }

    pub fn properties(&self) -> Properties {
        let rect = |a: f64, b: f64| a * b * b * b / 12.0;
        match *self {
            Self::Rect { a, b } => Properties { area: a * b, i1: rect(a, b), i2: rect(b, a), j: rect_torsion(a, b), shear: 0.85 },
            Self::Circ { r } => {
                let i = PI * r.powi(4) / 4.0;
                Properties { area: PI * r * r, i1: i, i2: i, j: 2.0 * i, shear: 0.89 }
            }
            Self::Pipe { r, t } => {
                let q = r - t;
                let i = PI * (r.powi(4) - q.powi(4)) / 4.0;
                Properties { area: PI * (r * r - q * q), i1: i, i2: i, j: 2.0 * i, shear: 0.53 }
            }
            Self::Box { a, b, t } => {
                let (c, d) = (a - 2.0 * t, b - 2.0 * t);
                let (m, n) = (a - t, b - t);
                // 薄壁封閉斷面：4·(中線圍的面積)² / ∮ds/t。
                Properties { area: a * b - c * d, i1: rect(a, b) - rect(c, d), i2: rect(b, a) - rect(d, c), j: 2.0 * t * (m * n).powi(2) / (m + n), shear: 0.44 }
            }
            Self::I { h, b, tf, tw } => {
                let web = h - 2.0 * tf;
                Properties {
                    area: 2.0 * b * tf + web * tw,
                    i1: rect(b, h) - rect(b - tw, web),
                    i2: 2.0 * rect(tf, b) + rect(web, tw),
                    // 薄壁開口斷面：Σ 長·厚³ / 3，腹板算到翼板的中線。
                    j: (2.0 * b * tf.powi(3) + (h - tf) * tw.powi(3)) / 3.0,
                    shear: 0.44,
                }
            }
        }
    }

    /// 應力要看的點，斷面上離形心最遠的地方。
    pub fn points(&self) -> [[f64; 2]; 4] {
        match *self {
            Self::Rect { a, b } | Self::Box { a, b, .. } | Self::I { b: a, h: b, .. } => [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]].map(|[x, y]| [a * x, b * y]),
            Self::Circ { r } | Self::Pipe { r, .. } => [[r, 0.0], [0.0, r], [-r, 0.0], [0.0, -r]],
        }
    }

    /// 斷面的外框，畫圖用。圓用十二邊形。
    pub fn outline(&self) -> Vec<[f64; 2]> {
        match *self {
            Self::Circ { r } | Self::Pipe { r, .. } => (0..12).map(|i| (f64::from(i) * PI / 6.0).sin_cos()).map(|(s, c)| [r * c, r * s]).collect(),
            Self::I { h, b, tf, tw } => {
                let (x, y, w, i) = (b / 2.0, h / 2.0, tw / 2.0, h / 2.0 - tf);
                vec![[-x, -y], [x, -y], [x, -i], [w, -i], [w, i], [x, i], [x, y], [-x, y], [-x, i], [-w, i], [-w, -i], [-x, -i]]
            }
            _ => self.points().to_vec(),
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum BeamLoad {
    /// 節點上的集中力與力矩。
    Node { node: usize, force: P3, moment: P3 },
    /// 整個元素上的均布載重，單位是力（力矩）除以長度。
    Line { element: usize, force: P3, moment: P3 },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BeamModel {
    pub nodes: Vec<P3>,
    pub lines: Vec<[usize; 2]>,
    /// 每個元素的斷面與 n1 方向。
    pub sections: Vec<(Profile, P3)>,
    pub material: Elastic,
    pub loads: Vec<BeamLoad>,
    /// (節點, 自由度) 的指定值；0 到 2 是位移，3 到 5 是轉角（弧度）。
    pub fixed: BTreeMap<(usize, usize), f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BeamSolution {
    pub displacement: Vec<P3>,
    pub rotation: Vec<P3>,
    /// 有拘束的節點才有非零反力；前三個是力，後三個是力矩。
    pub reaction: Vec<[f64; 6]>,
    /// 每個元素中點的內力，和 Abaqus 的順序相同：
    /// SF1 軸力、SF2 與 SF3 是沿 2、1 方向的剪力、SM1 與 SM2 是繞 1、2 軸的彎矩、SM3 扭矩。
    pub forces: Vec<[f64; 6]>,
    /// 每個元素在斷面四個最外側的點的軸向應力 S11，順序和 `Profile::points` 相同。
    pub stress: Vec<[f64; 4]>,
    pub strain_energy: f64,
}

type Row = [f64; 12];

/// 算好的一個元素。
struct Beam {
    length: f64,
    /// 依序是軸向應變、沿 2 與 1 方向的剪應變、繞 1、2 軸的曲率、扭率。
    strain: [Row; 6],
    /// 對應的剛度。
    rigidity: [f64; 6],
    profile: Profile,
    young: f64,
}

impl Beam {
    fn new(x: [P3; 2], (profile, n1): (Profile, P3), material: &Elastic) -> Option<Self> {
        let along = sub(x[1], x[0]);
        let length = dot(along, along).sqrt();
        if !(length.is_finite() && length > 0.0) {
            return None;
        }
        let t = along.map(|c| c / length);
        // n1 只取垂直於樑的部分。
        let side: P3 = std::array::from_fn(|a| n1[a] - dot(n1, t) * t[a]);
        let size = dot(side, side).sqrt();
        if !(size.is_finite() && size > 1e-6) {
            return None;
        }
        let n1 = side.map(|c| c / size);
        let n2 = cross(t, n1);
        let difference = |start: usize, d: P3| -> Row {
            std::array::from_fn(|r| if r % 6 / 3 == start { d[r % 3] * if r < 6 { -1.0 } else { 1.0 } / length } else { 0.0 })
        };
        let mean = |d: P3| -> Row { std::array::from_fn(|r| if r % 6 >= 3 { 0.5 * d[r % 3] } else { 0.0 }) };
        let add = |a: Row, b: Row, sign: f64| -> Row { std::array::from_fn(|r| a[r] + sign * b[r]) };
        let p = profile.properties();
        let shear = |i: f64| p.shear * material.shear() * p.area / (1.0 + SLENDER * length * length * p.area / (12.0 * i));
        let e = material.young();
        Some(Self {
            length,
            strain: [
                difference(0, t),
                add(difference(0, n2), mean(n1), 1.0),
                add(difference(0, n1), mean(n2), -1.0),
                difference(1, n1), difference(1, n2), difference(1, t),
            ],
            rigidity: [e * p.area, shear(p.i1), shear(p.i2), e * p.i1, e * p.i2, material.shear() * p.j],
            profile,
            young: e,
        })
    }

    fn stiffness(&self) -> Vec<f64> {
        let mut k = vec![0.0; 144];
        for (b, c) in self.strain.iter().zip(self.rigidity) {
            for i in 0..12 {
                for j in 0..12 {
                    k[12 * i + j] += self.length * c * b[i] * b[j];
                }
            }
        }
        k
    }

    fn strains(&self, u: &[f64]) -> [f64; 6] {
        self.strain.map(|row| row.iter().zip(u).map(|(b, u)| b * u).sum())
    }

    fn forces(&self, u: &[f64]) -> [f64; 6] {
        let e = self.strains(u);
        std::array::from_fn(|i| self.rigidity[i] * e[i])
    }

    /// 斷面上 (x1, x2) 的軸向應變是 ε + κ1·x2 − κ2·x1。
    fn stresses(&self, u: &[f64]) -> [f64; 4] {
        let e = self.strains(u);
        self.profile.points().map(|[x1, x2]| self.young * (e[0] + e[3] * x2 - e[4] * x1))
    }
}

impl BeamModel {
    /// 固定節點的指定自由度。
    pub fn fix(&mut self, nodes: impl IntoIterator<Item = usize>, freedoms: &[usize]) {
        for n in nodes {
            self.fixed.extend(freedoms.iter().map(|&d| ((n, d), 0.0)));
        }
    }

    fn element(&self, e: usize) -> Result<Beam> {
        Beam::new(self.lines[e].map(|i| self.nodes[i]), self.sections[e], &self.material).ok_or(Error::Distorted(e))
    }

    fn check(&self) -> Result<()> {
        if self.sections.len() != self.lines.len() || !self.sections.iter().all(|s| s.0.valid()) {
            return Err(Error::Profile);
        }
        let loaded = self.loads.iter().flat_map(|l| match l {
            BeamLoad::Node { node, .. } => vec![*node],
            BeamLoad::Line { element, .. } => self.lines.get(*element).map_or(vec![usize::MAX], |l| l.to_vec()),
        });
        let mut all = self.lines.iter().flatten().copied().chain(self.fixed.keys().map(|k| k.0)).chain(loaded);
        all.find(|&i| i >= self.nodes.len()).map_or(Ok(()), |i| Err(Error::NoNode(i)))
    }

    /// 載重換算成的節點力與力矩；均布載重各分一半到兩端。
    pub fn nodal_forces(&self) -> Result<Vec<[f64; 6]>> {
        self.check()?;
        let mut f = vec![[0.0; 6]; self.nodes.len()];
        let mut add = |n: usize, share: f64, force: P3, moment: P3| {
            for a in 0..3 {
                f[n][a] += share * force[a];
                f[n][3 + a] += share * moment[a];
            }
        };
        for load in &self.loads {
            match *load {
                BeamLoad::Node { node, force, moment } => add(node, 1.0, force, moment),
                BeamLoad::Line { element, force, moment } => {
                    let half = 0.5 * self.element(element)?.length;
                    self.lines[element].into_iter().for_each(|n| add(n, half, force, moment));
                }
            }
        }
        Ok(f)
    }

    pub fn solve(&self) -> Result<BeamSolution> {
        let applied = self.nodal_forces()?;
        let elements: Vec<&[usize]> = self.lines.iter().map(|l| &l[..]).collect();
        let answer = Six { fixed: &self.fixed, applied }.solve(&elements, |e| Ok(self.element(e)?.stiffness()))?;
        let (mut forces, mut stress) = (Vec::new(), Vec::new());
        for (e, line) in self.lines.iter().enumerate() {
            let (el, u) = (self.element(e)?, system::gather(&answer.u, line));
            forces.push(el.forces(&u));
            stress.push(el.stresses(&u));
        }
        Ok(BeamSolution {
            displacement: answer.u.iter().map(|v| [v[0], v[1], v[2]]).collect(),
            rotation: answer.u.iter().map(|v| [v[3], v[4], v[5]]).collect(),
            reaction: answer.reaction,
            forces,
            stress,
            strain_energy: answer.strain_energy,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const E: f64 = 210_000.0;

    fn steel() -> Elastic {
        Elastic::new(E, 0.3).unwrap()
    }

    /// 長 1000 的懸臂樑，沿 (0.6, 0.8, 0)，n1 水平、n2 朝上。
    fn cantilever(n: usize, profile: Profile) -> BeamModel {
        let nodes = (0..=n).map(|i| 1000.0 * i as f64 / n as f64).map(|s| [0.6 * s, 0.8 * s, 0.0]).collect();
        let mut m = BeamModel {
            nodes,
            lines: (0..n).map(|i| [i, i + 1]).collect(),
            sections: vec![(profile, [-0.8, 0.6, 0.0]); n],
            material: steel(),
            loads: Vec::new(),
            fixed: BTreeMap::new(),
        };
        m.fix([0], &[0, 1, 2, 3, 4, 5]);
        m
    }

    const RECT: Profile = Profile::Rect { a: 20.0, b: 40.0 };

    #[test]
    fn valid_checks_that_walls_fit() {
        assert!(RECT.valid() && Profile::Pipe { r: 5.0, t: 1.0 }.valid());
        for bad in [Profile::Rect { a: 0.0, b: 1.0 }, Profile::Circ { r: -1.0 }, Profile::Pipe { r: 1.0, t: 1.0 }, Profile::Box { a: 4.0, b: 9.0, t: 2.0 }, Profile::I { h: 10.0, b: 5.0, tf: 5.0, tw: 1.0 }] {
            assert!(!bad.valid(), "{bad:?}");
        }
    }

    #[test]
    fn rect_torsion_matches_the_handbook() {
        assert!((rect_torsion(1.0, 1.0) - 0.140577).abs() < 1e-5);
        assert!((rect_torsion(1.0, 2.0) - 2.0 * 0.228682).abs() < 1e-5);
        assert_eq!(rect_torsion(3.0, 1.0), rect_torsion(1.0, 3.0));
    }

    #[test]
    fn properties_of_every_profile() {
        let p = RECT.properties();
        assert!((p.area, p.shear) == (800.0, 0.85) && (p.i1 - 20.0 * 64000.0 / 12.0).abs() < 1e-9 && (p.i2 - 40.0 * 8000.0 / 12.0).abs() < 1e-9);
        // 沒有孔的管就是實心的。
        let (solid, tube) = (Profile::Circ { r: 5.0 }.properties(), Profile::Pipe { r: 5.0, t: 5.0 - 1e-9 }.properties());
        assert!((solid.i1 / tube.i1 - 1.0).abs() < 1e-9 && (solid.j - 2.0 * solid.i1).abs() < 1e-9);
        let b = Profile::Box { a: 50.0, b: 100.0, t: 2.0 }.properties();
        assert!((b.area - (5000.0 - 46.0 * 96.0)).abs() < 1e-9 && b.i1 > b.i2);
        assert!((b.j - 4.0 * (48.0f64 * 98.0).powi(2) / (2.0 * (48.0 + 98.0) / 2.0)).abs() < 1e-6);
        let i = Profile::I { h: 200.0, b: 100.0, tf: 8.0, tw: 5.5 }.properties();
        assert!((i.area - (1600.0 + 184.0 * 5.5)).abs() < 1e-9);
        let parts = 2.0 * (100.0 * 512.0 / 12.0 + 800.0 * 96.0 * 96.0) + 5.5 * 184f64.powi(3) / 12.0;
        assert!((i.i1 / parts - 1.0).abs() < 1e-12);
        assert!((i.j - (200.0 * 512.0 + 192.0 * 5.5f64.powi(3)) / 3.0).abs() < 1e-9);
    }

    #[test]
    fn points_and_outline_lie_on_the_outside() {
        for p in [RECT, Profile::Circ { r: 5.0 }, Profile::Pipe { r: 5.0, t: 1.0 }, Profile::Box { a: 5.0, b: 9.0, t: 1.0 }, Profile::I { h: 10.0, b: 5.0, tf: 1.0, tw: 1.0 }] {
            let far = |v: &[[f64; 2]], a: usize| v.iter().map(|x| x[a]).fold(0.0, f64::max);
            let (points, outline) = (p.points(), p.outline());
            assert!((0..2).all(|a| (far(&points, a) - far(&outline, a)).abs() < 1e-12), "{p:?}");
        }
        // 外框面積等於斷面積（實心的斷面）。
        let outline = Profile::I { h: 10.0, b: 5.0, tf: 1.0, tw: 0.5 }.outline();
        let area: f64 = 0.5 * (0..12).map(|i| (outline[i], outline[(i + 1) % 12])).map(|(a, b)| a[0] * b[1] - a[1] * b[0]).sum::<f64>();
        assert!((area - 14.0).abs() < 1e-12);
    }

    #[test]
    fn new_builds_an_orthonormal_section() {
        assert!(Beam::new([[0.0; 3]; 2], (RECT, [1.0, 0.0, 0.0]), &steel()).is_none());
        assert!(Beam::new([[0.0; 3], [2.0, 0.0, 0.0]], (RECT, [1.0, 0.0, 0.0]), &steel()).is_none(), "n1 和樑平行");
        let b = Beam::new([[0.0; 3], [2.0, 0.0, 0.0]], (RECT, [5.0, 3.0, 0.0]), &steel()).unwrap();
        assert_eq!(b.length, 2.0);
        // n1 = Y，n2 = Z；繞 Y 的彎矩大（高 40）。
        assert!(b.rigidity[3] > b.rigidity[4]);
        let mut u = [0.0; 12];
        u[10] = 1.0;
        assert_eq!(b.strains(&u)[3], 0.5);
    }

    #[test]
    fn stiffness_ignores_rigid_motion() {
        let m = cantilever(1, RECT);
        let k = m.element(0).unwrap().stiffness();
        let eigen = faer::Mat::<f64>::from_fn(12, 12, |i, j| k[12 * i + j]).self_adjoint_eigenvalues(faer::Side::Lower).unwrap();
        assert_eq!(eigen.iter().filter(|v| v.abs() < 1e-6 * eigen[11]).count(), 6, "{eigen:?}");
        let (t, w) = ([0.1, 0.2, 0.3], [0.03, -0.02, 0.05]);
        let u: Vec<f64> = m.nodes.iter().flat_map(|&x| { let r = cross(w, x); [t[0] + r[0], t[1] + r[1], t[2] + r[2], w[0], w[1], w[2]] }).collect();
        assert!(m.element(0).unwrap().strains(&u).iter().all(|e| e.abs() < 1e-14));
    }

    /// 端點力的位移、內力與應力。每個元素的剪力剛度有細長補償，所以離散後的答案也有公式。
    #[test]
    fn solve_a_cantilever_in_both_directions() {
        let (l, p) = (1000.0, 100.0);
        let s = RECT.properties();
        let g = steel().shear();
        for n in [1, 10, 40] {
            for (force, i) in [([0.0, 0.0, p], s.i1), ([0.8 * p, -0.6 * p, 0.0], s.i2)] {
                let mut m = cantilever(n, RECT);
                m.loads.push(BeamLoad::Node { node: n, force, moment: [0.0; 3] });
                let a = m.solve().unwrap();
                let got = dot(a.displacement[n], force) / p;
                let h = l / n as f64;
                // 中點積分的彎曲少了 PLh²/12EI。
                let bending = p * l / (E * i) * (l * l / 3.0 - h * h / 12.0);
                let shear = p * l * (1.0 + 0.25 * h * h * s.area / (12.0 * i)) / (0.85 * g * s.area);
                assert!((got / (bending + shear) - 1.0).abs() < 1e-9, "{n}: {got}");
                if n == 40 {
                    assert!((got / (p * l.powi(3) / (3.0 * E * i) + p * l / (0.85 * g * s.area)) - 1.0).abs() < 2e-3);
                }
            }
        }
        let mut m = cantilever(10, RECT);
        m.loads.push(BeamLoad::Node { node: 10, force: [0.0, 0.0, p], moment: [0.0; 3] });
        let a = m.solve().unwrap();
        assert!((a.reaction[0][2] + p).abs() < 1e-8 && (a.forces[0][1] - p).abs() < 1e-6);
        assert!((a.forces[0][3].abs() - p * 950.0).abs() < 1e-4, "{:?}", a.forces[0]);
        // 往上彎時，下緣（x2 < 0）受拉。
        let want = p * 950.0 * 20.0 / s.i1;
        assert!((a.stress[0][0] - want).abs() < 1e-6 && (a.stress[0][2] + want).abs() < 1e-6, "{:?}", a.stress[0]);
        assert!((2.0 * a.strain_energy - p * a.displacement[10][2]).abs() < 1e-9);
    }

    #[test]
    fn solve_axial_and_torsion() {
        let mut m = cantilever(3, Profile::Pipe { r: 30.0, t: 3.0 });
        let p = m.sections[0].0.properties();
        m.loads.push(BeamLoad::Node { node: 3, force: [600.0, 800.0, 0.0], moment: [0.6e5, 0.8e5, 0.0] });
        let a = m.solve().unwrap();
        assert!((dot(a.displacement[3], [0.6, 0.8, 0.0]) - 1e6 / (E * p.area)).abs() < 1e-12);
        assert!((dot(a.rotation[3], [0.6, 0.8, 0.0]) - 1e8 / (steel().shear() * p.j)).abs() < 1e-12);
        assert!((a.forces[2][0] - 1000.0).abs() < 1e-8 && (a.forces[2][5] - 1e5).abs() < 1e-6);
        assert!(a.stress[1].iter().all(|s| (s - 1000.0 / p.area).abs() < 1e-9));
    }

    #[test]
    fn nodal_forces_spread_line_loads() {
        let mut m = cantilever(4, RECT);
        m.loads = (0..4).map(|element| BeamLoad::Line { element, force: [0.0, 0.0, -2.0], moment: [1.0, 0.0, 0.0] }).collect();
        let f = m.nodal_forces().unwrap();
        assert!((f[0][2] + 250.0).abs() < 1e-9 && (f[2][2] + 500.0).abs() < 1e-9 && (f[4][3] - 125.0).abs() < 1e-9);
        let a = m.solve().unwrap();
        let want = 2.0 * 1e12 / (8.0 * E * RECT.properties().i1);
        assert!((-a.displacement[4][2] / want - 1.0).abs() < 0.04);
        m.loads.push(BeamLoad::Line { element: 9, force: [0.0; 3], moment: [0.0; 3] });
        assert!(matches!(m.nodal_forces(), Err(Error::NoNode(_))));
    }

    #[test]
    fn check_finds_bad_input() {
        let mut m = cantilever(1, Profile::Circ { r: 0.0 });
        assert_eq!(m.check(), Err(Error::Profile));
        m = cantilever(1, RECT);
        m.fix([7], &[0]);
        assert_eq!(m.check(), Err(Error::NoNode(7)));
        assert_eq!(cantilever(2, RECT).check(), Ok(()));
        m = cantilever(1, RECT);
        m.fixed.clear();
        assert_eq!(m.solve().err(), Some(Error::Singular));
    }
}
