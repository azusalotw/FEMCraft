//! 殼的線性靜力分析，每個節點 6 個自由度。

use crate::{Elastic, Error, P3, Result, Voigt, shell4::{HOURGLASS, Shell4}, system};
use faer::{Mat, sparse::Triplet};
use std::collections::BTreeMap;

pub use crate::shell4::Section;

/// 四邊形網格。節點順序決定法線（右手定則），法線指向正面（SPOS）。
#[derive(Clone, Debug, Default)]
pub struct QuadMesh {
    pub nodes: Vec<P3>,
    pub quads: Vec<[usize; 4]>,
}

impl QuadMesh {
    pub fn corners(&self, element: usize) -> [P3; 4] {
        self.quads[element].map(|i| self.nodes[i])
    }

    pub fn area(&self, element: usize) -> f64 {
        system::quad_weights(&self.corners(element)).iter().map(|w| w.1).sum()
    }

    pub fn nodes_where(&self, keep: impl Fn(P3) -> bool) -> Vec<usize> {
        (0..self.nodes.len()).filter(|&i| keep(self.nodes[i])).collect()
    }
}

#[derive(Clone, Debug, PartialEq)]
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

#[derive(Clone, Debug)]
pub struct ShellModel {
    pub mesh: QuadMesh,
    pub material: Elastic,
    pub section: Section,
    /// 沙漏剛度係數，沒有單位，等於 Abaqus 手冊的 r_F；轉角的係數跟著等比例改變。
    pub hourglass: f64,
    pub loads: Vec<ShellLoad>,
    /// (節點, 自由度) 的指定值；0 到 2 是位移，3 到 5 是轉角（弧度）。
    pub fixed: BTreeMap<(usize, usize), f64>,
}

#[derive(Clone, Debug)]
pub struct ShellSolution {
    pub displacement: Vec<P3>,
    pub rotation: Vec<P3>,
    /// 有拘束的節點才有非零反力；前三個是力，後三個是力矩。
    pub reaction: Vec<[f64; 6]>,
    /// 每個元素中心在背面（SNEG）與正面（SPOS）的應力，分量是元素局部座標。
    /// 元素中心就是 S4R 的積分點，可以直接和 Abaqus 的積分點應力比較。
    pub stress: Vec<[Voigt; 2]>,
    /// 每個元素四個角的應力，同一節點上方向相近的元素取平均。
    /// 折角兩側的局部座標不同，不能平均，所以不是以節點儲存。
    pub corner_stress: Vec<[[Voigt; 2]; 4]>,
    pub strain_energy: f64,
    /// 沙漏與繞法線轉角的人工剛度吸收的能量。
    pub artificial_energy: f64,
}

impl ShellModel {
    pub fn new(mesh: QuadMesh, material: Elastic, section: Section) -> Self {
        Self { mesh, material, section, hourglass: HOURGLASS, loads: Vec::new(), fixed: BTreeMap::new() }
    }

    /// 固定節點的指定自由度。
    pub fn fix(&mut self, nodes: impl IntoIterator<Item = usize>, freedoms: &[usize]) {
        for n in nodes {
            self.fixed.extend(freedoms.iter().map(|&d| ((n, d), 0.0)));
        }
    }

    pub fn solve(&self) -> Result<ShellSolution> {
        let t = self.section.thickness;
        if !(t.is_finite() && t > 0.0 && self.section.middle.is_finite()) {
            return Err(Error::Thickness);
        }
        let n = self.mesh.nodes.len();
        self.check_nodes(n)?;

        // 未知數編號；不屬於任何元素的節點沒有剛度，不放進方程式。
        let mut used = vec![false; n];
        self.mesh.quads.iter().flatten().for_each(|&i| used[i] = true);
        let mut u = vec![[0.0; 6]; n];
        for (&(i, d), &v) in &self.fixed {
            u[i][d] = v;
        }
        let mut unknown = vec![[None; 6]; n];
        let mut count = 0;
        for i in (0..n).filter(|&i| used[i]) {
            for d in 0..6 {
                if !self.fixed.contains_key(&(i, d)) {
                    unknown[i][d] = Some(count);
                    count += 1;
                }
            }
        }

        let applied = self.load_vector();
        let mut rhs = Mat::<f64>::zeros(count, 1);
        for (row, f) in unknown.as_flattened().iter().zip(applied.as_flattened()) {
            if let Some(row) = *row {
                rhs[(row, 0)] = *f;
            }
        }
        let mut triplets = Vec::with_capacity(300 * self.mesh.quads.len());
        for (e, quad) in self.mesh.quads.iter().enumerate() {
            let k = self.element(e)?.stiffness(&self.material);
            for r in 0..24 {
                let Some(row) = unknown[quad[r / 6]][r % 6] else { continue };
                for c in 0..24 {
                    let (node, d) = (quad[c / 6], c % 6);
                    match unknown[node][d] {
                        None => rhs[(row, 0)] -= k[r][c] * u[node][d],
                        // 對稱，只存下三角。
                        Some(col) if row >= col => triplets.push(Triplet::new(row, col, k[r][c])),
                        Some(_) => {}
                    }
                }
            }
        }
        if count > 0 {
            let x = system::solve(count, triplets, &rhs)?;
            for (u, row) in u.as_flattened_mut().iter_mut().zip(unknown.as_flattened()) {
                if let Some(row) = *row {
                    *u = x[(row, 0)];
                }
            }
        }
        self.recover(&u, &applied)
    }

    fn element(&self, e: usize) -> Result<Shell4> {
        Shell4::new(&self.mesh.corners(e), self.section, self.hourglass).ok_or(Error::Distorted(e))
    }

    fn check_nodes(&self, n: usize) -> Result<()> {
        let loaded = self.loads.iter().flat_map(|l| match *l {
            ShellLoad::Node { node, .. } => vec![node],
            ShellLoad::Edge { nodes, .. } => nodes.to_vec(),
            _ => Vec::new(),
        });
        let mut all = self.mesh.quads.iter().flatten().copied().chain(self.fixed.keys().map(|k| k.0)).chain(loaded);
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
                    for (&i, (area, _)) in self.mesh.quads[element].iter().zip(system::quad_weights(&self.mesh.corners(element))) {
                        add(i, area.map(|c| -pressure * c));
                    }
                }
                ShellLoad::Traction { element, traction } => {
                    for (&i, (_, w)) in self.mesh.quads[element].iter().zip(system::quad_weights(&self.mesh.corners(element))) {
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

    fn recover(&self, u: &[[f64; 6]], applied: &[[f64; 6]]) -> Result<ShellSolution> {
        let n = u.len();
        let mut internal = vec![[0.0; 6]; n];
        let (mut stress, mut axes) = (Vec::new(), Vec::new());
        let mut artificial_energy = 0.0;
        for (e, quad) in self.mesh.quads.iter().enumerate() {
            let el = self.element(e)?;
            let mine: [f64; 24] = std::array::from_fn(|r| u[quad[r / 6]][r % 6]);
            for (r, row) in el.stiffness(&self.material).iter().enumerate() {
                internal[quad[r / 6]][r % 6] += row.iter().zip(&mine).map(|(k, u)| k * u).sum::<f64>();
            }
            stress.push(el.stresses(&self.material, &mine).map(|[s11, s22, s12]| [s11, s22, 0.0, s12, 0.0, 0.0]));
            artificial_energy += el.artificial_energy(&self.material, &mine);
            axes.push(el.frame.axes);
        }
        let mut reaction = vec![[0.0; 6]; n];
        for &(i, d) in self.fixed.keys() {
            reaction[i][d] = internal[i][d] - applied[i][d];
        }
        let strain_energy = 0.5 * internal.as_flattened().iter().zip(u.as_flattened()).map(|(f, u)| f * u).sum::<f64>();
        Ok(ShellSolution {
            displacement: u.iter().map(|v| [v[0], v[1], v[2]]).collect(),
            rotation: u.iter().map(|v| [v[3], v[4], v[5]]).collect(),
            reaction,
            corner_stress: self.average(&stress, &axes),
            stress,
            strain_energy,
            artificial_energy,
        })
    }

    /// 節點四周的元素，局部座標相差 30 度以內的才一起平均。
    fn average(&self, stress: &[[Voigt; 2]], axes: &[[P3; 3]]) -> Vec<[[Voigt; 2]; 4]> {
        let mut around = vec![Vec::new(); self.mesh.nodes.len()];
        for (e, quad) in self.mesh.quads.iter().enumerate() {
            quad.iter().for_each(|&i| around[i].push(e));
        }
        let limit = 30f64.to_radians().cos();
        let close = |a: usize, b: usize| [0, 2].iter().all(|&k| (0..3).map(|i| axes[a][k][i] * axes[b][k][i]).sum::<f64>() >= limit);
        self.mesh.quads.iter().enumerate().map(|(e, quad)| quad.map(|node| {
            let same: Vec<usize> = around[node].iter().copied().filter(|&o| close(e, o)).collect();
            std::array::from_fn(|side| std::array::from_fn(|r| {
                same.iter().map(|&o| stress[o][side][r]).sum::<f64>() / same.len() as f64
            }))
        })).collect()
    }
}
