//! 線性靜力分析：組裝 K u = f、處理拘束、直接法求解、算應力與反力。

use crate::{Elastic, ElementType, Error, HEX_FACES, Mesh, P3, Result, Voigt, hex8::Hex8};
use faer::{Mat, Side, linalg::solvers::Solve, sparse::{SparseColMat, Triplet}};
use std::collections::BTreeMap;

#[derive(Clone, Debug, PartialEq)]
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
#[derive(Clone, Debug)]
pub struct Model {
    pub mesh: Mesh,
    pub material: Elastic,
    pub element: ElementType,
    pub loads: Vec<Load>,
    /// (節點, 方向 0/1/2) 的指定位移，0 就是固定。
    pub fixed: BTreeMap<(usize, usize), f64>,
}

#[derive(Clone, Debug)]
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
        Self { mesh, material, element, loads: Vec::new(), fixed: BTreeMap::new() }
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
        let n = self.mesh.nodes.len();
        self.check_nodes(n)?;
        let elements = self.elements()?;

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
        let mut triplets = Vec::with_capacity(300 * elements.len());
        for (hex, el) in self.mesh.hexes.iter().zip(&elements) {
            let k = el.stiffness(&self.material);
            for r in 0..24 {
                let row = unknown[hex[r / 3]][r % 3];
                if row == usize::MAX {
                    continue;
                }
                for c in 0..24 {
                    let (node, d) = (hex[c / 3], c % 3);
                    let col = unknown[node][d];
                    if col == usize::MAX {
                        rhs[(row, 0)] -= k[r][c] * u[node][d];
                    } else if row >= col {
                        // 對稱，只存下三角。
                        triplets.push(Triplet::new(row, col, k[r][c]));
                    }
                }
            }
        }
        if count > 0 {
            let k = SparseColMat::<usize, f64>::try_new_from_triplets(count, count, &triplets).map_err(|_| Error::Singular)?;
            drop(triplets);
            let x = k.sp_cholesky(Side::Lower).map_err(|_| Error::Singular)?.solve(&rhs);
            // 拘束不足時，捨入誤差可能讓分解勉強通過，所以要看答案是否真的滿足方程式且大小合理。
            if !self.trustworthy(&k, &x, &rhs) {
                return Err(Error::Singular);
            }
            for i in 0..n {
                for d in 0..3 {
                    if unknown[i][d] != usize::MAX {
                        u[i][d] = x[(unknown[i][d], 0)];
                    }
                }
            }
        }
        Ok(self.recover(&elements, u, &applied))
    }

    /// 每個節點三個方向的未知數編號，以及總數；有拘束的是 `usize::MAX`。
    /// 不屬於任何元素的節點沒有剛度，也不放進方程式。
    pub(crate) fn unknowns(&self) -> (Vec<[usize; 3]>, usize) {
        let mut used = vec![false; self.mesh.nodes.len()];
        self.mesh.hexes.iter().flatten().for_each(|&i| used[i] = true);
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

    pub(crate) fn check_nodes(&self, n: usize) -> Result<()> {
        let forced = self.loads.iter().filter_map(|l| if let Load::Force { node, .. } = l { Some(*node) } else { None });
        let mut all = self.mesh.hexes.iter().flatten().copied().chain(self.fixed.keys().map(|k| k.0)).chain(forced);
        all.find(|&i| i >= n).map_or(Ok(()), |i| Err(Error::NoNode(i)))
    }

    pub(crate) fn elements(&self) -> Result<Vec<Hex8>> {
        self.mesh.hexes.iter().enumerate().map(|(e, hex)| {
            Hex8::new(self.element, &hex.map(|i| self.mesh.nodes[i]), self.material.shear()).ok_or(Error::Distorted(e))
        }).collect()
    }

    /// 殘差要小，而且以剛度對角線衡量，剛體運動造成的假位移不能蓋過實際變形。
    pub(crate) fn trustworthy(&self, k: &SparseColMat<usize, f64>, x: &Mat<f64>, rhs: &Mat<f64>) -> bool {
        let n = x.nrows();
        let (mut ax, mut diagonal) = (vec![0.0; n], vec![0.0; n]);
        for t in k.triplet_iter() {
            ax[t.row] += t.val * x[(t.col, 0)];
            if t.row == t.col {
                diagonal[t.row] = *t.val;
            } else {
                ax[t.col] += t.val * x[(t.row, 0)];
            }
        }
        let energy: f64 = (0..n).map(|i| ax[i] * x[(i, 0)]).sum();
        let scale: f64 = (0..n).map(|i| diagonal[i] * x[(i, 0)].powi(2)).sum();
        let residual = (0..n).map(|i| (ax[i] - rhs[(i, 0)]).powi(2)).sum::<f64>().sqrt();
        let size = (0..n).map(|i| rhs[(i, 0)].powi(2)).sum::<f64>().sqrt();
        scale.is_finite() && residual <= 1e-6 * size && (scale == 0.0 || energy > 1e-13 * scale)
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
                }
            }
        }
        f
    }

    /// 面上每個節點分到的 (節點, 有方向的面積, 面積)，用 2×2 高斯積分。
    fn face_weights(&self, element: usize, face: usize) -> [(usize, P3, f64); 4] {
        let ids = HEX_FACES[face].map(|i| self.mesh.hexes[element][i]);
        let x = ids.map(|i| self.mesh.nodes[i]);
        const S: [[f64; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let mut out = ids.map(|i| (i, [0.0; 3], 0.0));
        for g in S.map(|s| s.map(|c| c / 3f64.sqrt())) {
            let sum = |w: [f64; 4]| -> P3 { std::array::from_fn(|a| (0..4).map(|i| w[i] * x[i][a]).sum()) };
            let t1 = sum(S.map(|s| s[0] * (1.0 + g[1] * s[1]) / 4.0));
            let t2 = sum(S.map(|s| s[1] * (1.0 + g[0] * s[0]) / 4.0));
            let normal = [t1[1] * t2[2] - t1[2] * t2[1], t1[2] * t2[0] - t1[0] * t2[2], t1[0] * t2[1] - t1[1] * t2[0]];
            let area = normal.iter().map(|c| c * c).sum::<f64>().sqrt();
            for (o, s) in out.iter_mut().zip(S) {
                let n = (1.0 + g[0] * s[0]) * (1.0 + g[1] * s[1]) / 4.0;
                (0..3).for_each(|a| o.1[a] += n * normal[a]);
                o.2 += n * area;
            }
        }
        out
    }

    pub(crate) fn recover(&self, elements: &[Hex8], displacement: Vec<P3>, applied: &[P3]) -> Solution {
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
