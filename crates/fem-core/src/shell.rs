//! 殼（S4R 與 S3R）的線性靜力分析，每個節點 6 個自由度。

use crate::{Elastic, Error, P3, Result, Voigt, shell3::Shell3, shell4::{HOURGLASS, Shell4, cross, sub}, system::{self, Six}};
use std::collections::BTreeMap;
use serde::{Deserialize, Serialize};

pub use crate::shell4::Section;

/// 四邊形與三角形的網格，元素編號先四邊形再三角形。節點順序決定法線（右手定則），法線指向正面（SPOS）。
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct QuadMesh {
    pub nodes: Vec<P3>,
    pub quads: Vec<[usize; 4]>,
    pub tris: Vec<[usize; 3]>,
}

impl QuadMesh {
    /// 元素數量。
    pub fn count(&self) -> usize {
        self.quads.len() + self.tris.len()
    }

    /// 元素的節點，4 個或 3 個。
    pub fn element(&self, element: usize) -> &[usize] {
        match element.checked_sub(self.quads.len()) {
            None => &self.quads[element],
            Some(t) => &self.tris[t],
        }
    }

    pub fn corners(&self, element: usize) -> Vec<P3> {
        self.element(element).iter().map(|&i| self.nodes[i]).collect()
    }

    /// 每個節點分到的 (有方向的面積, 面積)。
    pub fn weights(&self, element: usize) -> Vec<(P3, f64)> {
        match self.corners(element)[..] {
            [a, b, c] => {
                let sixth = cross(sub(b, a), sub(c, a)).map(|c| c / 6.0);
                vec![(sixth, sixth.iter().map(|c| c * c).sum::<f64>().sqrt()); 3]
            }
            [a, b, c, d] => system::quad_weights(&[a, b, c, d]).to_vec(),
            _ => Vec::new(),
        }
    }

    pub fn area(&self, element: usize) -> f64 {
        self.weights(element).iter().map(|w| w.1).sum()
    }

    pub fn nodes_where(&self, keep: impl Fn(P3) -> bool) -> Vec<usize> {
        (0..self.nodes.len()).filter(|&i| keep(self.nodes[i])).collect()
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ShellLoad {
    /// 節點上的集中力與力矩。
    Node { node: usize, force: P3, moment: P3 },
    /// 壓在正面上的壓力，正值是往法線的反方向推。
    Pressure { element: usize, pressure: f64 },
    /// 面上的分布力，單位是力除以面積。
    Traction { element: usize, traction: P3 },
    /// 兩個節點之間的邊上的分布力，單位是力除以長度。
    Edge { nodes: [usize; 2], traction: P3 },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ShellModel {
    pub mesh: QuadMesh,
    pub material: Elastic,
    /// 每個元素的截面，順序和元素相同。
    pub sections: Vec<Section>,
    /// 沙漏剛度係數，沒有單位，等於 Abaqus 手冊的 r_F；轉角的係數跟著等比例改變。
    pub hourglass: f64,
    pub loads: Vec<ShellLoad>,
    /// (節點, 自由度) 的指定值；0 到 2 是位移，3 到 5 是轉角（弧度）。
    pub fixed: BTreeMap<(usize, usize), f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ShellSolution {
    pub displacement: Vec<P3>,
    pub rotation: Vec<P3>,
    /// 有拘束的節點才有非零反力；前三個是力，後三個是力矩。
    pub reaction: Vec<[f64; 6]>,
    /// 每個元素中心在背面（SNEG）與正面（SPOS）的應力，分量是元素局部座標。
    /// 元素中心就是 S4R 與 S3R 的積分點，可以直接和 Abaqus 的積分點應力比較。
    pub stress: Vec<[Voigt; 2]>,
    /// 每個元素四個角的應力，三角形的第四個和第三個相同。同一節點上方向相近的元素取平均。
    /// 折角兩側的局部座標不同，不能平均，所以不是以節點儲存。
    pub corner_stress: Vec<[[Voigt; 2]; 4]>,
    pub strain_energy: f64,
    /// 沙漏與繞法線轉角的人工剛度吸收的能量。
    pub artificial_energy: f64,
}

/// 四邊形或三角形的元素。
enum Element {
    Quad(Box<Shell4>),
    Tri(Box<Shell3>),
}

impl Element {
    fn stiffness(&self, material: &Elastic) -> Vec<f64> {
        match self {
            Self::Quad(q) => q.stiffness(material).concat(),
            Self::Tri(t) => t.stiffness(material),
        }
    }

    fn stresses(&self, material: &Elastic, u: &[f64]) -> [[f64; 3]; 2] {
        match self {
            Self::Quad(q) => q.stresses(material, &std::array::from_fn(|i| u[i])),
            Self::Tri(t) => t.stresses(material, u),
        }
    }

    fn artificial_energy(&self, material: &Elastic, u: &[f64]) -> f64 {
        match self {
            Self::Quad(q) => q.artificial_energy(material, &std::array::from_fn(|i| u[i])),
            Self::Tri(t) => t.artificial_energy(material, u),
        }
    }

    fn axes(&self) -> [P3; 3] {
        match self {
            Self::Quad(q) => q.frame.axes,
            Self::Tri(t) => t.axes,
        }
    }
}

impl ShellModel {
    /// 全部元素用同一個截面；要不同時再改 `sections`。
    pub fn new(mesh: QuadMesh, material: Elastic, section: Section) -> Self {
        let sections = vec![section; mesh.count()];
        Self { mesh, material, sections, hourglass: HOURGLASS, loads: Vec::new(), fixed: BTreeMap::new() }
    }

    /// 固定節點的指定自由度。
    pub fn fix(&mut self, nodes: impl IntoIterator<Item = usize>, freedoms: &[usize]) {
        for n in nodes {
            self.fixed.extend(freedoms.iter().map(|&d| ((n, d), 0.0)));
        }
    }

    pub fn solve(&self) -> Result<ShellSolution> {
        let usable = |s: &Section| s.thickness.is_finite() && s.thickness > 0.0 && s.middle.is_finite();
        if self.sections.len() != self.mesh.count() || !self.sections.iter().all(usable) {
            return Err(Error::Thickness);
        }
        let n = self.mesh.nodes.len();
        self.check_nodes(n)?;

        let elements: Vec<&[usize]> = (0..self.mesh.count()).map(|e| self.mesh.element(e)).collect();
        let answer = Six { fixed: &self.fixed, applied: self.load_vector() }.solve(&elements, |e| Ok(self.element(e)?.stiffness(&self.material)))?;
        self.recover(answer)
    }

    fn element(&self, e: usize) -> Result<Element> {
        match self.mesh.corners(e)[..] {
            [a, b, c] => Shell3::new(&[a, b, c], self.sections[e]).map(|s| Element::Tri(Box::new(s))),
            [a, b, c, d] => Shell4::new(&[a, b, c, d], self.sections[e], self.hourglass).map(|s| Element::Quad(Box::new(s))),
            _ => None,
        }.ok_or(Error::Distorted(e))
    }

    fn check_nodes(&self, n: usize) -> Result<()> {
        let loaded = self.loads.iter().flat_map(|l| match *l {
            ShellLoad::Node { node, .. } => vec![node],
            ShellLoad::Edge { nodes, .. } => nodes.to_vec(),
            _ => Vec::new(),
        });
        let mut all = self.mesh.quads.iter().flatten().chain(self.mesh.tris.iter().flatten()).copied().chain(self.fixed.keys().map(|k| k.0)).chain(loaded);
        all.find(|&i| i >= n).map_or(Ok(()), |i| Err(Error::NoNode(i)))
    }

    /// 壓力以外的載重換算成的節點力與力矩。
    pub fn nodal_forces(&self) -> Result<Vec<[f64; 6]>> {
        self.check_nodes(self.mesh.nodes.len())?;
        let mut m = self.clone();
        m.loads.retain(|l| !matches!(l, ShellLoad::Pressure { .. }));
        Ok(m.load_vector())
    }

    fn load_vector(&self) -> Vec<[f64; 6]> {
        let mut f = vec![[0.0; 6]; self.mesh.nodes.len()];
        let mut add = |node: usize, v: P3| (0..3).for_each(|a| f[node][a] += v[a]);
        let mut moments = Vec::new();
        for load in &self.loads {
            match *load {
                ShellLoad::Node { node, force, moment } => {
                    add(node, force);
                    moments.push((node, moment));
                }
                ShellLoad::Pressure { element, pressure } => {
                    for (&i, (area, _)) in self.mesh.element(element).iter().zip(self.mesh.weights(element)) {
                        add(i, area.map(|c| -pressure * c));
                    }
                }
                ShellLoad::Traction { element, traction } => {
                    for (&i, (_, w)) in self.mesh.element(element).iter().zip(self.mesh.weights(element)) {
                        add(i, traction.map(|c| c * w));
                    }
                }
                ShellLoad::Edge { nodes, traction } => {
                    let [a, b] = nodes.map(|i| self.mesh.nodes[i]);
                    let half = 0.5 * (0..3).map(|k| (b[k] - a[k]).powi(2)).sum::<f64>().sqrt();
                    nodes.into_iter().for_each(|i| add(i, traction.map(|c| c * half)));
                }
            }
        }
        for (node, m) in moments {
            (0..3).for_each(|a| f[node][3 + a] += m[a]);
        }
        f
    }

    fn recover(&self, answer: system::Answer) -> Result<ShellSolution> {
        let u = &answer.u;
        let (mut stress, mut axes) = (Vec::new(), Vec::new());
        let mut artificial_energy = 0.0;
        for e in 0..self.mesh.count() {
            let el = self.element(e)?;
            let mine = system::gather(u, self.mesh.element(e));
            stress.push(el.stresses(&self.material, &mine).map(|[s11, s22, s12]| [s11, s22, 0.0, s12, 0.0, 0.0]));
            artificial_energy += el.artificial_energy(&self.material, &mine);
            axes.push(el.axes());
        }
        Ok(ShellSolution {
            displacement: u.iter().map(|v| [v[0], v[1], v[2]]).collect(),
            rotation: u.iter().map(|v| [v[3], v[4], v[5]]).collect(),
            reaction: answer.reaction,
            corner_stress: self.average(&stress, &axes),
            stress,
            strain_energy: answer.strain_energy,
            artificial_energy,
        })
    }

    /// 節點四周的元素，局部座標相差 30 度以內、截面也相同的才一起平均。
    /// 厚度改變的地方應力本來就不連續，平均會把較高的一側蓋掉。
    fn average(&self, stress: &[[Voigt; 2]], axes: &[[P3; 3]]) -> Vec<[[Voigt; 2]; 4]> {
        let mut around = vec![Vec::new(); self.mesh.nodes.len()];
        for e in 0..self.mesh.count() {
            self.mesh.element(e).iter().for_each(|&i| around[i].push(e));
        }
        let limit = 30f64.to_radians().cos();
        let close = |a: usize, b: usize| [0, 2].iter().all(|&k| (0..3).map(|i| axes[a][k][i] * axes[b][k][i]).sum::<f64>() >= limit);
        (0..self.mesh.count()).map(|e| [0, 1, 2, 3].map(|corner| {
            let nodes = self.mesh.element(e);
            let node = nodes[corner.min(nodes.len() - 1)];
            let same: Vec<usize> = around[node].iter().copied().filter(|&o| close(e, o) && self.sections[e] == self.sections[o]).collect();
            std::array::from_fn(|side| std::array::from_fn(|r| {
                same.iter().map(|&o| stress[o][side][r]).sum::<f64>() / same.len() as f64
            }))
        })).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 4×1 的板，切成兩個正面朝上的元素。E = 100，ν = 0，厚度 0.5。
    fn plate() -> ShellModel {
        let nodes = (0..2).flat_map(|j| (0..3).map(move |i| [2.0 * f64::from(i), f64::from(j), 0.0])).collect();
        let mesh = QuadMesh { nodes, quads: vec![[0, 1, 4, 3], [1, 2, 5, 4]], tris: Vec::new() };
        ShellModel::new(mesh, Elastic::new(100.0, 0.0).unwrap(), Section { thickness: 0.5, middle: 0.0 })
    }

    fn total(m: &ShellModel) -> [f64; 6] {
        let f = m.load_vector();
        std::array::from_fn(|d| f.iter().map(|v| v[d]).sum())
    }

    fn close(got: &[f64], want: &[f64]) {
        assert!(got.len() == want.len() && got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-9), "得到 {got:?}，應為 {want:?}");
    }

    /// 同一塊板，右半改成兩個三角形。
    fn mixed() -> ShellModel {
        let mut m = plate();
        let [a, b, c, d] = m.mesh.quads.pop().unwrap();
        m.mesh.tris = vec![[a, b, c], [a, c, d]];
        m.sections = vec![m.sections[0]; 3];
        m
    }

    #[test]
    fn elements_count_quads_before_triangles() {
        let m = mixed().mesh;
        assert_eq!((m.count(), m.element(0), m.element(2)), (3, &[0, 1, 4, 3][..], &[1, 5, 4][..]));
        assert_eq!(m.corners(1).len(), 3);
        assert!((0..3).zip([2.0, 1.0, 1.0]).all(|(e, want)| (m.area(e) - want).abs() < 1e-12));
        assert!(m.weights(2).iter().all(|w| (w.0[2] - 1.0 / 3.0).abs() < 1e-12));
    }

    /// 四邊形和三角形混用時，均勻拉伸與純彎曲都精確。
    #[test]
    fn quads_and_triangles_work_together() {
        let mut m = mixed();
        m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 1, 2, 3, 4, 5]);
        m.loads.push(ShellLoad::Edge { nodes: [2, 5], traction: [5.0, 0.0, 0.0] });
        let s = m.solve().unwrap();
        // 應力 5 / 0.5 = 10，伸長 10 / 100 × 4。
        assert!((s.displacement[2][0] - 0.4).abs() < 1e-9 && s.stress.len() == 3);
        for e in 0..3 {
            assert!(s.stress[e].iter().all(|v| (v[0] - 10.0).abs() < 1e-9));
            assert_eq!(s.corner_stress[e][3], if e == 0 { s.corner_stress[e][3] } else { s.corner_stress[e][2] });
        }
        assert!(s.artificial_energy < 1e-12 * s.strain_energy);
        let el = [0, 1].map(|e| m.element(e).unwrap());
        assert_eq!([el[0].stiffness(&m.material).len(), el[1].stiffness(&m.material).len()], [24 * 24, 18 * 18]);
        assert_eq!(el[0].axes(), el[1].axes());
        for (e, el) in el.iter().enumerate() {
            let u: Vec<f64> = m.mesh.corners(e).iter().flat_map(|x| [0.1 * x[0], 0.0, 0.0, 0.0, 0.0, 0.0]).collect();
            assert!((el.stresses(&m.material, &u)[1][0] - 10.0).abs() < 1e-12);
            assert!(el.artificial_energy(&m.material, &u) < 1e-20);
        }
    }

    #[test]
    fn corners_follow_the_node_order() {
        assert_eq!(plate().mesh.corners(1), [[2.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 1.0, 0.0], [2.0, 1.0, 0.0]]);
    }

    #[test]
    fn area_of_one_element() {
        assert!((plate().mesh.area(0) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn nodes_where_returns_matching_ids() {
        assert_eq!(plate().mesh.nodes_where(|p| p[0] == 4.0), [2, 5]);
    }

    #[test]
    fn new_uses_the_default_hourglass_stiffness() {
        let m = plate();
        assert_eq!(m.hourglass, HOURGLASS);
        assert_eq!(m.sections, [Section { thickness: 0.5, middle: 0.0 }; 2]);
        assert!(m.loads.is_empty() && m.fixed.is_empty());
    }

    #[test]
    fn fix_adds_only_the_given_freedoms() {
        let mut m = plate();
        m.fix([1], &[2, 4]);
        assert_eq!(m.fixed, BTreeMap::from([((1, 2), 0.0), ((1, 4), 0.0)]));
    }

    /// 右端拉 2：應力 2 / (1 × 0.5) = 4，伸長 4 / 100 × 4 = 0.16。
    #[test]
    fn solve_a_plate_in_tension() {
        let mut m = plate();
        m.fix([0, 3], &[0, 1, 2, 3, 4, 5]);
        m.loads.push(ShellLoad::Edge { nodes: [2, 5], traction: [2.0, 0.0, 0.0] });
        let s = m.solve().unwrap();
        close(&s.displacement[5], &[0.16, 0.0, 0.0]);
        s.stress.iter().flatten().for_each(|v| close(v, &[4.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
        assert!((s.reaction[0][0] + s.reaction[3][0] + 2.0).abs() < 1e-9);

        m.sections[1].thickness = 0.0;
        assert_eq!(m.solve().unwrap_err(), Error::Thickness);
        m.sections.pop();
        assert_eq!(m.solve().unwrap_err(), Error::Thickness, "少一個元素的截面");
    }

    /// 兩段厚度不同：同樣的拉力，應力和伸長都與厚度成反比，而且交界不互相平均。
    #[test]
    fn each_element_has_its_own_thickness() {
        let mut m = plate();
        m.sections[1].thickness = 0.25;
        m.fix([0, 3], &[0, 1, 2, 3, 4, 5]);
        m.loads.push(ShellLoad::Edge { nodes: [2, 5], traction: [2.0, 0.0, 0.0] });
        let s = m.solve().unwrap();
        close(&[s.displacement[1][0], s.displacement[2][0]], &[0.08, 0.08 + 0.16]);
        close(&[s.stress[0][1][0], s.stress[1][1][0]], &[4.0, 8.0]);
        for (e, want) in [(0, 4.0), (1, 8.0)] {
            s.corner_stress[e].iter().for_each(|c| close(&[c[0][0], c[1][0]], &[want; 2]));
        }
    }

    #[test]
    fn element_names_the_distorted_one() {
        let mut m = plate();
        assert!((m.element(1).unwrap().axes()[2][2] - 1.0).abs() < 1e-12);
        m.mesh.quads[1] = [1, 2, 4, 5];
        assert_eq!(m.element(1).err(), Some(Error::Distorted(1)));
    }

    #[test]
    fn check_nodes_finds_the_missing_one() {
        assert_eq!(plate().check_nodes(6), Ok(()));
        assert_eq!(plate().check_nodes(5), Err(Error::NoNode(5)));
        let mut m = plate();
        m.fix([10], &[0]);
        assert_eq!(m.check_nodes(6), Err(Error::NoNode(10)));
        for load in [ShellLoad::Node { node: 11, force: [0.0; 3], moment: [0.0; 3] }, ShellLoad::Edge { nodes: [0, 11], traction: [0.0; 3] }] {
            let mut m = plate();
            m.loads.push(load);
            assert_eq!(m.check_nodes(6), Err(Error::NoNode(11)));
        }
    }

    #[test]
    fn load_vector_keeps_the_total() {
        let sum = |load| {
            let mut m = plate();
            m.loads.push(load);
            total(&m)
        };
        close(&sum(ShellLoad::Node { node: 2, force: [1.0, 2.0, 3.0], moment: [4.0, 5.0, 6.0] }), &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
        // 壓在正面上，往法線的反方向推。
        close(&sum(ShellLoad::Pressure { element: 0, pressure: 3.0 }), &[0.0, 0.0, -6.0, 0.0, 0.0, 0.0]);
        close(&sum(ShellLoad::Traction { element: 0, traction: [1.0, 0.0, 2.0] }), &[2.0, 0.0, 4.0, 0.0, 0.0, 0.0]);
        close(&sum(ShellLoad::Edge { nodes: [0, 1], traction: [0.0, 5.0, 0.0] }), &[0.0, 10.0, 0.0, 0.0, 0.0, 0.0]);
    }

    /// 給定均勻拉伸的位移，不經過求解，直接檢查整理出來的結果。
    #[test]
    fn recover_turns_displacement_into_results() {
        let mut m = plate();
        m.fix([0, 3], &[0]);
        let u: Vec<[f64; 6]> = m.mesh.nodes.iter().map(|p| [0.01 * p[0], 0.0, 0.0, 0.0, 0.0, 0.0]).collect();
        let s = m.recover(system::Answer { u, reaction: vec![[7.0; 6]; 6], strain_energy: 3.0 }).unwrap();
        close(&s.displacement[2], &[0.04, 0.0, 0.0]);
        assert!(s.rotation.iter().flatten().all(|&r| r == 0.0));
        s.corner_stress.iter().flatten().flatten().for_each(|v| close(v, &[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
        close(&[s.reaction[5][5], s.strain_energy, s.artificial_energy], &[7.0, 3.0, 0.0]);
    }

    #[test]
    fn average_stops_at_a_fold() {
        let m = plate();
        let stress = [[[1.0; 6]; 2], [[3.0; 6]; 2]];
        let flat = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let same = m.average(&stress, &[flat, flat]);
        // 第 0 個元素的角依序是節點 0、1、4、3，中間兩個和鄰居共用。
        assert_eq!(same[0].map(|c| c[1][0]), [1.0, 2.0, 2.0, 1.0]);
        let upright = [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]];
        let fold = m.average(&stress, &[flat, upright]);
        assert_eq!((fold[0].map(|c| c[0][0]), fold[1].map(|c| c[0][0])), ([1.0; 4], [3.0; 4]));
    }

    #[test]
    fn nodal_forces_leave_out_pressure() {
        let mut m = plate();
        m.loads = vec![
            ShellLoad::Pressure { element: 0, pressure: 3.0 },
            ShellLoad::Node { node: 4, force: [1.0, 2.0, 3.0], moment: [4.0, 5.0, 6.0] },
        ];
        let f = m.nodal_forces().unwrap();
        assert!(f.iter().enumerate().all(|(i, f)| *f == if i == 4 { [1.0, 2.0, 3.0, 4.0, 5.0, 6.0] } else { [0.0; 6] }));
        m.loads.push(ShellLoad::Node { node: 99, force: [0.0; 3], moment: [0.0; 3] });
        assert_eq!(m.nodal_forces(), Err(Error::NoNode(99)));
    }
}
