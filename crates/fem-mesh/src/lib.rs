//! 實體的六面體網格，以及殼用的四邊形網格（見 `shell_mesh`）。
//!
//! 六面體網格（相當於 Abaqus 的 structured 與部分 sweep mesh）。
//!
//! 可以切的形狀有兩種：
//! - 變形的長方體：6 個面、每面 4 條邊，直接切成規則網格。
//! - 柱體：兩端是三、五或六邊形，側面都是四邊形。端面從中心連到各邊中點，分成幾個四邊形再切。
//!
//! 其他形狀要先切割，`check` 會說明原因。相鄰的塊共用同樣的邊界節點，網格是連續的。

mod contact;
mod grid;
mod seeds;
mod shape;
mod surface;

pub use shape::{Unmeshable, check};
pub use surface::{FaceId, FaceProblem, ShellMesh, check_face, shell_mesh};

use fem_core::Mesh;
use fem_geom::{P3, Solid, distance};
use shape::Shape;
use std::collections::{BTreeMap, HashMap};

#[derive(Clone, Debug, Default)]
pub struct HexMesh {
    pub mesh: Mesh,
    /// 每個元素屬於第幾塊實體。
    pub element_part: Vec<usize>,
    /// `faces[塊][幾何面]` 是貼在那個面上的 (元素, 元素面)，用來把載重與拘束從幾何轉到網格。
    pub faces: Vec<Vec<Vec<(usize, usize)>>>,
}

impl HexMesh {
    /// 貼在某個幾何面上的節點。
    pub fn face_nodes(&self, part: usize, face: usize) -> Vec<usize> {
        let mut nodes: Vec<_> = self.faces[part][face].iter().flat_map(|&f| self.mesh.face_nodes(f)).collect();
        nodes.sort_unstable();
        nodes.dedup();
        nodes
    }

    /// 最差的元素品質與它的編號：1 是長方體，0 以下不能分析。
    pub fn worst(&self) -> (f64, usize) {
        self.mesh.hexes.iter().enumerate()
            .map(|(e, h)| (fem_core::hex8::quality(&h.map(|i| self.mesh.nodes[i])), e))
            .fold((f64::INFINITY, 0), |a, b| if b.0 < a.0 { b } else { a })
    }
}

/// 網格疏密。
#[derive(Clone, Debug)]
pub struct Seeds {
    /// 希望的元素邊長。
    pub size: f64,
    /// 指定 (塊, 邊) 切幾份。和它平行、對應的邊會跟著一樣。
    pub edges: BTreeMap<(usize, usize), usize>,
    /// 邊上的點，這些位置一定要有節點。
    pub points: Vec<P3>,
}

impl Seeds {
    pub fn size(size: f64) -> Self {
        Self { size, edges: BTreeMap::new(), points: Vec::new() }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("元素大小必須大於 0")]
    Size,
    /// (第幾塊, 原因)
    #[error("有 {} 塊的形狀還不能切網格，請再切割", .0.len())]
    Unmeshable(Vec<(usize, Unmeshable)>),
    #[error("第 {} 塊和第 {} 塊只有部分接觸，節點接不起來。請沿接觸面的邊界切齊", .0 + 1, .1 + 1)]
    PartialContact(usize, usize),
    #[error("這個設定會產生 {0} 個元素，超過上限 {MAX_ELEMENTS}，請加大元素")]
    TooMany(usize),
    #[error("第 {} 塊切出來的元素太扭曲，請再切割或改變元素大小", .0 + 1)]
    Distorted(usize),
    #[error("幾何核心無法處理這個零件：{0}")]
    Geometry(String),
    #[error("還沒指定要用殼元素的面")]
    NoFaces,
    #[error("第 {} 塊的第 {} 面{}", .0.0 + 1, .0.1 + 1, .1)]
    Face(FaceId, FaceProblem),
    #[error("第 {} 塊的第 {} 面和第 {} 塊的第 {} 面是同一個面，只能選一個", .0.0 + 1, .0.1 + 1, .1.0 + 1, .1.1 + 1)]
    SameFace(FaceId, FaceId),
}

/// 避免打錯元素大小時把記憶體用光。
pub const MAX_ELEMENTS: usize = 500_000;

pub fn mesh(solids: &[&Solid], seeds: &Seeds) -> Result<HexMesh, Error> {
    if !(seeds.size.is_finite() && seeds.size > 0.0) {
        return Err(Error::Size);
    }
    let checked: Vec<_> = solids.iter().map(|s| shape::classify(s)).collect();
    let bad: Vec<_> = checked.iter().enumerate().filter_map(|(i, c)| c.as_ref().err().map(|e| (i, *e))).collect();
    if !bad.is_empty() {
        return Err(Error::Unmeshable(bad));
    }
    if let Some((a, b)) = contact::partial(solids) {
        return Err(Error::PartialContact(a, b));
    }
    build(solids, &checked.into_iter().flatten().collect::<Vec<_>>(), seeds)
}

fn build(solids: &[&Solid], shapes: &[Shape], seeds: &Seeds) -> Result<HexMesh, Error> {
    let divisions = seeds::divide(solids, shapes, seeds);
    let total = shapes.iter().zip(&divisions).map(|(s, d)| s.element_count(d)).fold(0, usize::saturating_add);
    if total > MAX_ELEMENTS {
        return Err(Error::TooMany(total));
    }
    let mut out = HexMesh::default();
    for (part, ((solid, shape), d)) in solids.iter().zip(shapes).zip(&divisions).enumerate() {
        out.faces.push(vec![Vec::new(); solid.faces().len()]);
        for block in grid::blocks(solid, shape, d) {
            grid::append(&mut out, part, block);
        }
    }
    let shortest = grid::shortest_side(&out.mesh);
    let new_id = merge_nodes(&mut out.mesh.nodes, 1e-3 * shortest);
    out.mesh.hexes.iter_mut().flatten().for_each(|i| *i = new_id[*i]);
    match out.worst() {
        (q, e) if q <= 0.0 => Err(Error::Distorted(out.element_part[e])),
        _ => Ok(out),
    }
}

/// 判斷兩個點是同一點的距離，隨零件大小調整。
fn tolerance(s: &Solid) -> f64 {
    let v = s.vertices();
    1e-6 * v.iter().map(|p| distance(*p, v[0])).fold(1.0, f64::max)
}

/// 合併重疊的節點，相鄰的塊因此連在一起。回傳每個舊節點的新編號。
fn merge_nodes(nodes: &mut Vec<P3>, tol: f64) -> Vec<usize> {
    // 格子比容許值大，只需要看相鄰的格子。
    let cell = 4.0 * tol;
    let key = |p: P3| p.map(|c| (c / cell).floor() as i64);
    let mut cells = HashMap::<[i64; 3], Vec<usize>>::new();
    let mut kept: Vec<P3> = Vec::new();
    let new_id = nodes.iter().map(|&p| {
        let k = key(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let near = cells.get(&[k[0] + dx, k[1] + dy, k[2] + dz]).into_iter().flatten();
                    if let Some(&i) = near.into_iter().find(|&&i| distance(kept[i], p) <= tol) {
                        return i;
                    }
                }
            }
        }
        kept.push(p);
        cells.entry(k).or_default().push(kept.len() - 1);
        kept.len() - 1
    }).collect();
    *nodes = kept;
    new_id
}
