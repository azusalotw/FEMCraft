//! 六面體網格（相當於 Abaqus 的 structured mesh）。
//!
//! 每一塊實體必須是「變形的長方體」：6 個面、每面 4 條邊。形狀不符的要先切割，
//! `check` 會說明是哪裡不符。相鄰的塊共用同樣的邊界節點，網格是連續的。

mod block;
mod grid;

pub use block::{Unmeshable, check};
use block::Block;
use fem_core::Mesh;
use fem_geom::{P3, Solid, distance, same_edge};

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

    /// 最差的元素品質：1 是長方體，接近 0 是嚴重扭曲，負值不能分析。
    pub fn worst_quality(&self) -> f64 {
        self.mesh.hexes.iter().map(|h| fem_core::hex8::quality(&h.map(|i| self.mesh.nodes[i]))).fold(1.0, f64::min)
    }
}

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("元素大小必須大於 0")]
    Size,
    /// (第幾塊, 原因)
    #[error("有 {} 塊的形狀還不能切網格，請再切割", .0.len())]
    Unmeshable(Vec<(usize, Unmeshable)>),
    #[error("這個元素大小會產生 {0} 個元素，超過上限 {MAX_ELEMENTS}，請加大元素")]
    TooMany(usize),
}

/// 避免打錯元素大小時把記憶體用光。
pub const MAX_ELEMENTS: usize = 500_000;

/// 切網格，`size` 是希望的元素邊長。
pub fn mesh(solids: &[&Solid], size: f64) -> Result<HexMesh, Error> {
    if !(size.is_finite() && size > 0.0) {
        return Err(Error::Size);
    }
    let checked: Vec<_> = solids.iter().map(|s| block::check(s)).collect();
    let bad: Vec<_> = checked.iter().enumerate().filter_map(|(i, c)| c.as_ref().err().map(|e| (i, *e))).collect();
    if !bad.is_empty() {
        return Err(Error::Unmeshable(bad));
    }
    let blocks: Vec<Block> = checked.into_iter().flatten().collect();
    let counts = seeds(solids, &blocks, size);
    let total = counts.iter().map(|n| n.iter().product::<usize>()).fold(0, usize::saturating_add);
    if total > MAX_ELEMENTS {
        return Err(Error::TooMany(total));
    }

    let mut out = HexMesh::default();
    let mut shortest = f64::INFINITY;
    for (p, ((solid, block), n)) in solids.iter().zip(&blocks).zip(counts).enumerate() {
        let points = grid::points(solid, block, n);
        grid::append(&mut out, p, solid.faces().len(), block, n, points, &mut shortest);
    }
    merge_nodes(&mut out.mesh, 1e-3 * shortest);
    Ok(out)
}

/// 決定每一塊三個方向各切幾份。同一塊裡平行的 4 條邊，以及相鄰塊共用的邊，份數必須相同，
/// 所以先把有關聯的邊歸成同一組，再用組內最長的邊決定份數。
fn seeds(solids: &[&Solid], blocks: &[Block], size: f64) -> Vec<[usize; 3]> {
    // 全部塊的邊排成一列，start[p] 是第 p 塊的起點。
    let mut start = vec![0];
    for s in solids {
        start.push(start[start.len() - 1] + s.edges().len());
    }
    let mut group: Vec<usize> = (0..start[solids.len()]).collect();
    fn root(group: &mut [usize], mut i: usize) -> usize {
        while group[i] != i {
            group[i] = group[group[i]];
            i = group[i];
        }
        i
    }
    let mut join = |a: usize, b: usize| {
        let (a, b) = (root(&mut group, a), root(&mut group, b));
        group[a] = b;
    };
    for (p, block) in blocks.iter().enumerate() {
        for axis in &block.edges {
            (1..4).for_each(|i| join(start[p] + axis[0].edge, start[p] + axis[i].edge));
        }
    }
    for p in 0..solids.len() {
        for q in p + 1..solids.len() {
            let tol = tolerance(solids[p]).max(tolerance(solids[q]));
            for a in 0..solids[p].edges().len() {
                for b in 0..solids[q].edges().len() {
                    if same_edge(solids[p], a, solids[q], b, tol) {
                        join(start[p] + a, start[q] + b);
                    }
                }
            }
        }
    }
    let mut longest = vec![0.0f64; group.len()];
    for (p, s) in solids.iter().enumerate() {
        for e in 0..s.edges().len() {
            let r = root(&mut group, start[p] + e);
            longest[r] = longest[r].max(s.edge_length(e));
        }
    }
    blocks.iter().enumerate().map(|(p, block)| {
        // 減一點點，避免 10 / 2 因捨入變成 5.0000001 而多切一份。
        std::array::from_fn(|a| (longest[root(&mut group, start[p] + block.edges[a][0].edge)] / size - 1e-6).ceil().max(1.0) as usize)
    }).collect()
}

/// 判斷兩個點是同一點的距離，隨零件大小調整。
fn tolerance(s: &Solid) -> f64 {
    let v = s.vertices();
    1e-6 * v.iter().map(|p| distance(*p, v[0])).fold(1.0, f64::max)
}

/// 合併重疊的節點，相鄰的塊因此連在一起。
fn merge_nodes(mesh: &mut Mesh, tol: f64) {
    // 格子比容許值大，只需要看相鄰的格子。
    let cell = 4.0 * tol;
    let key = |p: P3| p.map(|c| (c / cell).floor() as i64);
    let mut cells = std::collections::HashMap::<[i64; 3], Vec<usize>>::new();
    let mut kept: Vec<P3> = Vec::new();
    let new_id: Vec<usize> = mesh.nodes.iter().map(|&p| {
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
    mesh.nodes = kept;
    mesh.hexes.iter_mut().flatten().for_each(|i| *i = new_id[*i]);
}
