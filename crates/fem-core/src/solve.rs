//! 線性靜力分析：組裝 K u = f、處理拘束、直接法求解、算應力與反力。

use crate::{Contact, Elastic, ElementType, Error, Mesh, P3, Result, Voigt, hex8::Hex8, system, tet::{self, Tet}};
use faer::{Mat, sparse::Triplet};
use std::collections::{BTreeMap, BTreeSet};
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Load {
    /// 節點上的集中力。
    Force { node: usize, force: P3 },
    /// 元素面上的壓力，正值是往元素內推。
    Pressure { element: usize, face: usize, pressure: f64 },
    /// 元素面上的分布力，單位是力除以面積。
    Traction { element: usize, face: usize, traction: P3 },
    /// 整個模型的體積力，單位是力除以體積；重力就是密度乘以重力加速度。
    Body { force: P3 },
}

/// 一個線性靜力分析。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Model {
    pub mesh: Mesh,
    pub material: Elastic,
    pub element: ElementType,
    pub loads: Vec<Load>,
    /// (節點, 方向 0/1/2) 的指定位移，0 就是固定。
    pub fixed: BTreeMap<(usize, usize), f64>,
    /// `fixed` 之中，非線性分析放開時要放手的。其他的留著，指定位移慢慢回到 0。
    pub let_go: BTreeSet<(usize, usize)>,
    /// 沒有時，零件之間互不影響。
    pub contact: Option<Contact>,
    /// 每個節點的初速度，只用在動態分析。空的就是從靜止開始。
    pub velocity: Vec<P3>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Solution {
    pub displacement: Vec<P3>,
    /// 有拘束的節點才有非零反力。
    pub reaction: Vec<P3>,
    /// 每個元素各積分點的應力。
    pub stress: Vec<Vec<Voigt>>,
    /// 外插到節點後，相鄰元素取平均。
    pub nodal_stress: Vec<Voigt>,
    pub strain_energy: f64,
    pub hourglass_energy: f64,
}

/// von Mises 等效應力。
pub fn mises(s: &Voigt) -> f64 {
    let d = (s[0] - s[1]).powi(2) + (s[1] - s[2]).powi(2) + (s[2] - s[0]).powi(2);
    (0.5 * d + 3.0 * (s[3] * s[3] + s[4] * s[4] + s[5] * s[5])).sqrt()
}

impl Model {
    pub fn new(mesh: Mesh, material: Elastic, element: ElementType) -> Self {
        Self { mesh, material, element, loads: Vec::new(), fixed: BTreeMap::new(), let_go: BTreeSet::new(), contact: None, velocity: Vec::new() }
    }

    /// 元素面的面積。
    pub fn face_area(&self, (element, face): (usize, usize)) -> f64 {
        self.face_weights(element, face).iter().map(|w| w.2).sum()
    }

    /// 固定節點的指定方向。
    pub fn fix(&mut self, nodes: impl IntoIterator<Item = usize>, directions: &[usize]) {
        for n in nodes {
            self.fixed.extend(directions.iter().map(|&d| ((n, d), 0.0)));
        }
    }

    pub fn solve(&self) -> Result<Solution> {
        if self.contact.is_some() {
            return Err(Error::NeedsNonlinear);
        }
        let n = self.mesh.nodes.len();
        self.check_nodes(n)?;
        let (elements, tets) = (self.hexes()?, self.tets()?);

        let mut u = vec![[0.0; 3]; n];
        for (&(i, d), &v) in &self.fixed {
            u[i][d] = v;
        }
        let (unknown, count) = self.unknowns();
        let applied = self.load_vector(&elements);
        let mut rhs = Mat::<f64>::zeros(count, 1);
        for i in 0..n {
            for d in 0..3 {
                if unknown[i][d] != usize::MAX {
                    rhs[(unknown[i][d], 0)] = applied[i][d];
                }
            }
        }
        let mut triplets = Vec::with_capacity(300 * elements.len() + 465 * tets.len());
        let mut add = |nodes: &[usize], k: &[f64]| {
            let size = 3 * nodes.len();
            for r in 0..size {
                let row = unknown[nodes[r / 3]][r % 3];
                if row == usize::MAX {
                    continue;
                }
                for c in 0..size {
                    let (node, d, k) = (nodes[c / 3], c % 3, k[r * size + c]);
                    let col = unknown[node][d];
                    if col == usize::MAX {
                        rhs[(row, 0)] -= k * u[node][d];
                    } else if row >= col {
                        // 對稱，只存下三角。
                        triplets.push(Triplet::new(row, col, k));
                    }
                }
            }
        };
        for (hex, el) in self.mesh.hexes.iter().zip(&elements) {
            add(hex, el.stiffness(&self.material).as_flattened());
        }
        for (e, el) in tets.iter().enumerate() {
            add(self.mesh.element(elements.len() + e), &el.stiffness(&self.material));
        }
        if count > 0 {
            let x = system::solve(count, triplets, &rhs)?;
            for i in 0..n {
                for d in 0..3 {
                    if unknown[i][d] != usize::MAX {
                        u[i][d] = x[(unknown[i][d], 0)];
                    }
                }
            }
        }
        Ok(self.recover(&elements, &tets, u, &applied))
    }

    /// 每個節點三個方向的未知數編號，以及總數；有拘束的是 `usize::MAX`。
    /// 不屬於任何元素的節點沒有剛度，也不放進方程式。
    pub(crate) fn unknowns(&self) -> (Vec<[usize; 3]>, usize) {
        let mut used = vec![false; self.mesh.nodes.len()];
        self.connected().for_each(|i| used[i] = true);
        let mut unknown = vec![[usize::MAX; 3]; used.len()];
        let mut count = 0;
        for i in (0..used.len()).filter(|&i| used[i]) {
            for d in (0..3).filter(|&d| !self.fixed.contains_key(&(i, d))) {
                unknown[i][d] = count;
                count += 1;
            }
        }
        (unknown, count)
    }

    /// 所有元素用到的節點，會重複。
    fn connected(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.mesh.count()).flat_map(|e| self.mesh.element(e).iter().copied())
    }

    pub(crate) fn check_nodes(&self, n: usize) -> Result<()> {
        let forced = self.loads.iter().filter_map(|l| if let Load::Force { node, .. } = l { Some(*node) } else { None });
        let mut all = self.connected().chain(self.fixed.keys().map(|k| k.0)).chain(forced);
        all.find(|&i| i >= n).map_or(Ok(()), |i| Err(Error::NoNode(i)))
    }

    /// 只有六面體元素能做的分析用這個；有四面體時會說明不支援。
    pub(crate) fn elements(&self) -> Result<Vec<Hex8>> {
        if self.mesh.count() > self.mesh.hexes.len() {
            return Err(Error::TetNeedsLinear);
        }
        self.hexes()
    }

    /// 四面體，依元素編號排列。
    fn tets(&self) -> Result<Vec<Tet>> {
        (self.mesh.hexes.len()..self.mesh.count()).map(|e| Tet::new(&self.positions(self.mesh.element(e))).ok_or(Error::Distorted(e))).collect()
    }

    fn positions(&self, nodes: &[usize]) -> Vec<P3> {
        nodes.iter().map(|&i| self.mesh.nodes[i]).collect()
    }

    fn hexes(&self) -> Result<Vec<Hex8>> {
        self.mesh.hexes.iter().enumerate().map(|(e, hex)| {
            Hex8::new(self.element, &hex.map(|i| self.mesh.nodes[i]), self.material.shear()).ok_or(Error::Distorted(e))
        }).collect()
    }

    /// 壓力以外的載重換算成的節點力。
    pub fn nodal_forces(&self) -> Result<Vec<P3>> {
        self.check_nodes(self.mesh.nodes.len())?;
        let mut m = self.clone();
        m.loads.retain(|l| !matches!(l, Load::Pressure { .. }));
        Ok(m.load_vector(&m.hexes()?))
    }

    pub(crate) fn load_vector(&self, elements: &[Hex8]) -> Vec<P3> {
        let mut f = vec![[0.0; 3]; self.mesh.nodes.len()];
        let mut add = |node: usize, v: P3| (0..3).for_each(|a| f[node][a] += v[a]);
        for load in &self.loads {
            match *load {
                Load::Force { node, force } => add(node, force),
                Load::Pressure { element, face, pressure } => {
                    for (node, area, _) in self.face_weights(element, face) {
                        add(node, area.map(|c| -pressure * c));
                    }
                }
                Load::Traction { element, face, traction } => {
                    for (node, _, w) in self.face_weights(element, face) {
                        add(node, traction.map(|c| c * w));
                    }
                }
                Load::Body { force } => {
                    for (hex, el) in self.mesh.hexes.iter().zip(elements) {
                        for (node, w) in hex.iter().zip(el.node_volumes(&hex.map(|i| self.mesh.nodes[i]))) {
                            add(*node, force.map(|c| c * w));
                        }
                    }
                    for e in self.mesh.hexes.len()..self.mesh.count() {
                        let nodes = self.mesh.element(e);
                        // 形狀不合格的元素在建立時就會回報。
                        let shares = Tet::new(&self.positions(nodes)).map(|t| t.node_volumes()).unwrap_or_default();
                        for (node, w) in nodes.iter().zip(shares) {
                            add(*node, force.map(|c| c * w));
                        }
                    }
                }
            }
        }
        f
    }

    /// 面上每個節點分到的 (節點, 有方向的面積, 面積)，用高斯積分。
    fn face_weights(&self, element: usize, face: usize) -> Vec<(usize, P3, f64)> {
        let ids = self.mesh.facet((element, face));
        let x = self.positions(&ids);
        let weights = match x[..] {
            [a, b, c, d] => system::quad_weights(&[a, b, c, d]).to_vec(),
            _ => tet::face_weights(&x),
        };
        ids.into_iter().zip(weights).map(|(i, (directed, area))| (i, directed, area)).collect()
    }

    pub(crate) fn recover(&self, elements: &[Hex8], tets: &[Tet], displacement: Vec<P3>, applied: &[P3]) -> Solution {
        let n = displacement.len();
        let mut internal = vec![[0.0; 3]; n];
        let mut nodal_stress = vec![[0.0; 6]; n];
        let mut shared = vec![0u32; n];
        let mut stress = Vec::with_capacity(elements.len());
        let mut hourglass_energy = 0.0;
        for (hex, el) in self.mesh.hexes.iter().zip(elements) {
            let u = hex.map(|i| displacement[i]);
            let (force, _) = el.force(&self.material, &u, &[[0.0; 3]; 8], 0.0);
            for (&i, f) in hex.iter().zip(force) {
                (0..3).for_each(|a| internal[i][a] += f[a]);
            }
            let s = el.stresses(&self.material, &u);
            for (&i, v) in hex.iter().zip(el.to_nodes(&s)) {
                (0..6).for_each(|r| nodal_stress[i][r] += v[r]);
                shared[i] += 1;
            }
            hourglass_energy += el.hourglass_energy(&u);
            stress.push(s);
        }
        for (e, el) in tets.iter().enumerate() {
            let nodes = self.mesh.element(elements.len() + e);
            let u: Vec<P3> = nodes.iter().map(|&i| displacement[i]).collect();
            for (&i, f) in nodes.iter().zip(el.force(&self.material, &u)) {
                (0..3).for_each(|a| internal[i][a] += f[a]);
            }
            let s = el.stresses(&self.material, &u);
            for (&i, v) in nodes.iter().zip(el.to_nodes(&s)) {
                (0..6).for_each(|r| nodal_stress[i][r] += v[r]);
                shared[i] += 1;
            }
            stress.push(s);
        }
        for (s, &c) in nodal_stress.iter_mut().zip(&shared) {
            s.iter_mut().for_each(|v| *v /= f64::from(c.max(1)));
        }
        let mut reaction = vec![[0.0; 3]; n];
        for &(i, d) in self.fixed.keys() {
            reaction[i][d] = internal[i][d] - applied[i][d];
        }
        let strain_energy = 0.5 * internal.iter().zip(&displacement).map(|(f, u)| (0..3).map(|a| f[a] * u[a]).sum::<f64>()).sum::<f64>();
        Solution { displacement, reaction, stress, nodal_stress, strain_energy, hourglass_energy }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 4×1×1 的桿，切成兩個元素。ν = 0，E = 100。
    fn bar() -> Model {
        let mesh = Mesh::block([0.0; 3], [4.0, 1.0, 1.0], [2, 1, 1]);
        Model::new(mesh, Elastic::new(100.0, 0.0).unwrap(), ElementType::C3D8)
    }

    fn total(f: &[P3]) -> P3 {
        std::array::from_fn(|a| f.iter().map(|v| v[a]).sum())
    }

    fn close(got: P3, want: P3) {
        assert!((0..3).all(|a| (got[a] - want[a]).abs() < 1e-9), "得到 {got:?}，應為 {want:?}");
    }

    #[test]
    fn mises_of_simple_states() {
        assert_eq!(mises(&[-7.0, 0.0, 0.0, 0.0, 0.0, 0.0]), 7.0);
        assert_eq!(mises(&[5.0, 5.0, 5.0, 0.0, 0.0, 0.0]), 0.0);
        for i in 3..6 {
            let mut s = [0.0; 6];
            s[i] = 2.0;
            assert!((mises(&s) - 2.0 * 3f64.sqrt()).abs() < 1e-12, "純剪");
        }
    }

    #[test]
    fn new_starts_without_loads_or_supports() {
        let m = bar();
        assert!(m.loads.is_empty() && m.fixed.is_empty() && m.let_go.is_empty());
        assert_eq!((m.element, m.mesh.hexes.len()), (ElementType::C3D8, 2));
    }

    #[test]
    fn face_area_of_side_and_end() {
        assert!((bar().face_area((0, 5)) - 1.0).abs() < 1e-12);
        assert!((bar().face_area((0, 1)) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn fix_adds_only_the_given_directions() {
        let mut m = bar();
        m.fix([3, 5], &[0, 2]);
        assert_eq!(m.fixed.keys().copied().collect::<Vec<_>>(), [(3, 0), (3, 2), (5, 0), (5, 2)]);
        assert!(m.fixed.values().all(|&v| v == 0.0));
    }

    /// 右端拉開 0.04：應變 0.01，應力 1，每單位截面的反力也是 1。
    #[test]
    fn solve_with_a_prescribed_displacement() {
        let mut m = bar();
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
        let right = m.mesh.nodes_where(|p| p[0] == 4.0);
        m.fixed.extend(right.iter().map(|&n| ((n, 0), 0.04)));
        let s = m.solve().unwrap();
        for (x, u) in m.mesh.nodes.iter().zip(&s.displacement) {
            close(*u, [0.01 * x[0], 0.0, 0.0]);
        }
        assert!((right.iter().map(|&n| s.reaction[n][0]).sum::<f64>() - 1.0).abs() < 1e-9);
        assert!((s.strain_energy - 0.5 * 0.04).abs() < 1e-9);
    }

    #[test]
    fn solve_reports_missing_supports() {
        let mut m = bar();
        m.loads.push(Load::Force { node: 0, force: [1.0, 0.0, 0.0] });
        assert_eq!(m.solve().unwrap_err(), Error::Singular);
    }

    #[test]
    fn unknowns_skip_supports_and_unused_nodes() {
        let mut m = bar();
        m.mesh.nodes.push([9.0; 3]);
        m.fix([0], &[1]);
        let (id, count) = m.unknowns();
        assert_eq!(count, 12 * 3 - 1);
        assert_eq!(id[0], [0, usize::MAX, 1]);
        assert_eq!(id[1], [2, 3, 4]);
        assert_eq!(id[12], [usize::MAX; 3]);
    }

    #[test]
    fn check_nodes_finds_the_missing_one() {
        assert_eq!(bar().check_nodes(12), Ok(()));
        let mut m = bar();
        m.fix([40], &[0]);
        assert_eq!(m.check_nodes(12), Err(Error::NoNode(40)));
        let mut m = bar();
        m.loads.push(Load::Force { node: 50, force: [0.0; 3] });
        assert_eq!(m.check_nodes(12), Err(Error::NoNode(50)));
        assert!(matches!(bar().check_nodes(3), Err(Error::NoNode(_))), "元素用到的節點");
    }

    /// 同一根桿改用兩種四面體。
    fn tets() -> [Model; 2] {
        let mesh = bar().mesh.into_tet4();
        [mesh.clone(), mesh.into_tet10()].map(|mesh| Model { mesh, ..bar() })
    }

    /// 載重的總和與每種元素無關，拉伸的答案也相同。
    #[test]
    fn tetrahedra_carry_the_same_loads() {
        for mut m in tets() {
            assert_eq!(m.elements().err(), Some(Error::TetNeedsLinear));
            assert_eq!((m.hexes().unwrap().len(), m.tets().unwrap().len()), (0, 12));
            assert_eq!(m.connected().max(), Some(m.mesh.nodes.len() - 1));
            let area: f64 = m.mesh.boundary().iter().map(|&f| m.face_area(f)).sum();
            assert!((area - 18.0).abs() < 1e-12);
            m.loads.push(Load::Body { force: [0.0, 0.0, -3.0] });
            close(total(&m.load_vector(&[])), [0.0, 0.0, -12.0]);
            m.loads.clear();
            m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
            for (element, face) in m.mesh.boundary() {
                if m.positions(&m.mesh.facet((element, face))).iter().all(|p| p[0] == 4.0) {
                    m.loads.push(Load::Pressure { element, face, pressure: -1.0 });
                }
            }
            let s = m.solve().unwrap();
            for (x, u) in m.mesh.nodes.iter().zip(&s.displacement) {
                close(*u, [0.01 * x[0], 0.0, 0.0]);
            }
            assert!(s.stress.iter().flatten().chain(&s.nodal_stress).all(|s| (s[0] - 1.0).abs() < 1e-9));
            close(total(&s.reaction), [-1.0, 0.0, 0.0]);
            m.mesh.tet4.iter_mut().for_each(|t| t.swap(0, 1));
            m.mesh.tet10.iter_mut().for_each(|t| t.swap(0, 1));
            assert_eq!(m.solve().unwrap_err(), Error::Distorted(0));
        }
    }

    #[test]
    fn elements_names_the_distorted_one() {
        assert_eq!(bar().elements().unwrap().len(), 2);
        let mut m = bar();
        m.mesh.hexes[1].rotate_left(4);
        assert_eq!(m.elements().err(), Some(Error::Distorted(1)));
    }

    #[test]
    fn load_vector_keeps_the_total_force() {
        let sum = |load: Load| {
            let mut m = bar();
            m.loads.push(load);
            total(&m.load_vector(&m.elements().unwrap()))
        };
        close(sum(Load::Force { node: 4, force: [1.0, 2.0, 3.0] }), [1.0, 2.0, 3.0]);
        // 頂面面積 2，壓力往下推。
        close(sum(Load::Pressure { element: 0, face: 1, pressure: 5.0 }), [0.0, 0.0, -10.0]);
        close(sum(Load::Traction { element: 0, face: 1, traction: [1.0, 2.0, 3.0] }), [2.0, 4.0, 6.0]);
        close(sum(Load::Body { force: [0.0, 0.0, -3.0] }), [0.0, 0.0, -12.0]);
    }

    #[test]
    fn face_weights_name_the_nodes_of_the_face() {
        let m = bar();
        let w = m.face_weights(1, 3);
        assert_eq!(w.iter().map(|w| w.0).collect::<Vec<_>>(), m.mesh.face_nodes((1, 3)));
        for (node, directed, area) in w {
            assert_eq!(m.mesh.nodes[node][0], 4.0);
            close(directed, [0.25, 0.0, 0.0]);
            assert!((area - 0.25).abs() < 1e-12);
        }
    }

    /// 給定均勻拉伸的位移，不經過求解，直接檢查整理出來的結果。
    #[test]
    fn recover_turns_displacement_into_results() {
        let mut m = bar();
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0]);
        let u: Vec<P3> = m.mesh.nodes.iter().map(|p| [0.01 * p[0], 0.0, 0.0]).collect();
        let s = m.recover(&m.elements().unwrap(), &[], u.clone(), &vec![[0.0; 3]; u.len()]);
        assert_eq!(s.displacement, u);
        close(total(&s.reaction), [-1.0, 0.0, 0.0]);
        assert_eq!(s.stress.iter().map(Vec::len).collect::<Vec<_>>(), [8, 8]);
        assert!(s.nodal_stress.iter().all(|v| (v[0] - 1.0).abs() < 1e-12), "共用的節點要取平均，不是相加");
        assert!((s.strain_energy - 0.02).abs() < 1e-12);
        assert_eq!(s.hourglass_energy, 0.0);
    }

    #[test]
    fn nodal_forces_leave_out_pressure() {
        let mut m = bar();
        m.loads = vec![
            Load::Pressure { element: 1, face: 1, pressure: 3.0 },
            Load::Force { node: 2, force: [1.0, 2.0, 3.0] },
        ];
        let f = m.nodal_forces().unwrap();
        assert!(f.iter().enumerate().all(|(i, f)| *f == if i == 2 { [1.0, 2.0, 3.0] } else { [0.0; 3] }));
        assert_eq!(m.loads.len(), 2, "模型本身不變");
        m.loads.push(Load::Force { node: 99, force: [0.0; 3] });
        assert_eq!(m.nodal_forces(), Err(Error::NoNode(99)));
    }
}
