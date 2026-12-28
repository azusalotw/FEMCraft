//! 實體的六面體與四面體網格、殼的四邊形與三角形網格（見 `shell_mesh`、`tri_shell_mesh`），以及樑的線網格（見 `beam_mesh`）。
//!
//! 六面體網格（相當於 Abaqus 的 structured 與部分 sweep mesh）。
//!
//! 可以切的形狀有兩種：
//! - 變形的長方體：6 個面、每面 4 條邊，直接切成規則網格。
//! - 柱體：兩端是三、五或六邊形，側面都是四邊形。端面從中心連到各邊中點，分成幾個四邊形再切。
//!
//! 四面體網格（`tet_mesh`）不限形狀，見 `free`。
//!
//! 其他形狀要切六面體時要先切割，`check` 會說明原因。相鄰的塊共用同樣的邊界節點，網格是連續的。

mod beam;
mod body;
mod cells;
mod contact;
mod delaunay;
mod free;
mod grid;
mod middle;
mod remesh;
mod seeds;
mod shape;
mod sizing;
mod surface;
mod tet;
#[cfg(test)]
mod testing;

pub use beam::{BeamMesh, BeamProblem, Member, OnBeam, beam_mesh, depth, describe, member};
pub use free::{tet_mesh, tri_shell_mesh};
pub use middle::{Plate, middle_mesh, plates};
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
    /// 每塊實體屬於哪個零件。
    pub bodies: Vec<usize>,
}

impl HexMesh {
    /// 每個元素屬於哪個零件。
    pub fn element_bodies(&self) -> Vec<usize> {
        self.element_part.iter().map(|&p| self.bodies[p]).collect()
    }

    /// 貼在某個幾何面上的節點。
    pub fn face_nodes(&self, part: usize, face: usize) -> Vec<usize> {
        let mut nodes: Vec<_> = self.faces[part][face].iter().flat_map(|&f| self.mesh.facet(f)).collect();
        nodes.sort_unstable();
        nodes.dedup();
        nodes
    }

    /// 最差的元素品質與它的編號：1 是長方體或正四面體，0 以下不能分析。
    pub fn worst(&self) -> (f64, usize) {
        (0..self.mesh.count()).map(|e| {
            let at = |i: usize| self.mesh.nodes[self.mesh.element(e)[i]];
            let hex = self.mesh.element(e).len() == 8;
            (if hex { fem_core::hex8::quality(&std::array::from_fn(at)) } else { fem_core::tet::quality(&std::array::from_fn(at)) }, e)
        })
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
    #[error("第 {} 塊找不到薄板：要有兩個平行的平面，距離比面的寬度小很多。曲面還不能自動抽中面", .0 + 1)]
    NoPlate(usize),
    #[error("第 {} 塊的第 {} 面，背後的厚度不只一種，中面不在同一個高度，還不能自動抽中面", .0.0 + 1, .0.1 + 1)]
    Stepped(FaceId),
    #[error("第 {} 塊的第 {} 面和第 {} 面抽出中面後接不起來，還不能自動抽中面", .0.0 + 1, .0.1 + 1, .1.1 + 1)]
    Loose(FaceId, FaceId),
    #[error("第 {} 塊{}，不能用樑元素", .0 + 1, .1)]
    Beam(usize, BeamProblem),
    #[error("第 {} 塊的第 {} 面切不出三角形，請縮小元素或再切割", .0.0 + 1, .0.1 + 1)]
    Triangles(FaceId),
    #[error("切不出四面體：{0}。請縮小元素或再切割")]
    Tets(tet::Problem),
    #[error("板和孔太多，中面分得太細，請先把零件切成幾段")]
    Crowded,
}

/// 避免打錯元素大小時把記憶體用光。
pub const MAX_ELEMENTS: usize = 500_000;

/// 貼在一起的塊全部連起來。
pub fn mesh(solids: &[&Solid], seeds: &Seeds) -> Result<HexMesh, Error> {
    mesh_bodies(solids, &(0..solids.len()).collect::<Vec<_>>(), true, seeds)
}

/// `bodies` 是每塊屬於哪個零件。`joined` 為 `false` 時，不同零件即使貼在一起也不共用節點，
/// 接觸面不必切齊；同一個零件切開的塊仍然連在一起。
pub fn mesh_bodies(solids: &[&Solid], bodies: &[usize], joined: bool, seeds: &Seeds) -> Result<HexMesh, Error> {
    if !(seeds.size.is_finite() && seeds.size > 0.0) {
        return Err(Error::Size);
    }
    let checked: Vec<_> = solids.iter().map(|s| shape::classify(s)).collect();
    let bad: Vec<_> = checked.iter().enumerate().filter_map(|(i, c)| c.as_ref().err().map(|e| (i, *e))).collect();
    if !bad.is_empty() {
        return Err(Error::Unmeshable(bad));
    }
    let groups = if joined { vec![0; solids.len()] } else { bodies.to_vec() };
    if let Some((a, b)) = partial_within(solids, &groups) {
        return Err(Error::PartialContact(a, b));
    }
    let built = build(solids, &checked.into_iter().flatten().collect::<Vec<_>>(), &groups, seeds)?;
    Ok(HexMesh { bodies: bodies.to_vec(), ..built })
}

/// 同一組的塊之中，只有部分接觸的兩塊。
fn partial_within(solids: &[&Solid], groups: &[usize]) -> Option<(usize, usize)> {
    let mut members = BTreeMap::<usize, Vec<usize>>::new();
    groups.iter().enumerate().for_each(|(p, &g)| members.entry(g).or_default().push(p));
    members.values().find_map(|parts| {
        let (a, b) = contact::partial(&parts.iter().map(|&p| solids[p]).collect::<Vec<_>>())?;
        Some((parts[a], parts[b]))
    })
}

/// 同一組（`groups`）的塊共用節點。
fn build(solids: &[&Solid], shapes: &[Shape], groups: &[usize], seeds: &Seeds) -> Result<HexMesh, Error> {
    let divisions = seeds::divide(solids, shapes, seeds);
    let total = shapes.iter().zip(&divisions).map(|(s, d)| s.element_count(d)).fold(0, usize::saturating_add);
    if total > MAX_ELEMENTS {
        return Err(Error::TooMany(total));
    }
    let mut out = HexMesh::default();
    let mut owner = Vec::new();
    for (part, ((solid, shape), d)) in solids.iter().zip(shapes).zip(&divisions).enumerate() {
        out.faces.push(vec![Vec::new(); solid.faces().len()]);
        for block in grid::blocks(solid, shape, d) {
            grid::append(&mut out, part, block);
        }
        owner.resize(out.mesh.nodes.len(), groups[part]);
    }
    let shortest = grid::shortest_side(&out.mesh);
    let new_id = merge_owned(&mut out.mesh.nodes, 1e-3 * shortest, |i| owner[i]);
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
    merge_owned(nodes, tol, |_| 0)
}

/// 和 `merge_nodes` 相同，但只合併 `owner` 相同的節點。
fn merge_owned(nodes: &mut Vec<P3>, tol: f64, owner: impl Fn(usize) -> usize) -> Vec<usize> {
    // 格子比容許值大，只需要看相鄰的格子。
    let cell = 4.0 * tol;
    let key = |p: P3| p.map(|c| (c / cell).floor() as i64);
    let mut cells = HashMap::<(usize, [i64; 3]), Vec<usize>>::new();
    let mut kept: Vec<P3> = Vec::new();
    let new_id = nodes.iter().enumerate().map(|(i, &p)| {
        let (own, k) = (owner(i), key(p));
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let near = cells.get(&(own, [k[0] + dx, k[1] + dy, k[2] + dz])).into_iter().flatten();
                    if let Some(&i) = near.into_iter().find(|&&i| distance(kept[i], p) <= tol) {
                        return i;
                    }
                }
            }
        }
        kept.push(p);
        cells.entry((own, k)).or_default().push(kept.len() - 1);
        kept.len() - 1
    }).collect();
    *nodes = kept;
    new_id
}

#[cfg(test)]
mod tests {
    use super::*;
    use testing::{brick, cut, face_at};

    fn halves() -> Vec<Solid> {
        cut(&[brick()], [2.0, 0.0, 0.0], [1.0, 0.0, 0.0])
    }

    fn run(parts: &[Solid], size: f64) -> Result<HexMesh, Error> {
        mesh(&parts.iter().collect::<Vec<_>>(), &Seeds::size(size))
    }

    #[test]
    fn face_nodes_are_unique_and_on_the_face() {
        let m = run(&[brick()], 1.0).unwrap();
        let nodes = m.face_nodes(0, face_at(&brick(), [4.0, 1.0, 0.5]));
        assert_eq!(nodes.len(), 3 * 2);
        assert!(nodes.is_sorted_by(|a, b| a < b) && nodes.iter().all(|&n| m.mesh.nodes[n][0] == 4.0));
    }

    #[test]
    fn worst_names_the_most_distorted_element() {
        let mut m = run(&[brick()], 1.0).unwrap();
        assert!((m.worst().0 - 1.0).abs() < 1e-9);
        let top = m.mesh.hexes[7][6];
        m.mesh.nodes[top][0] += 0.3;
        let (quality, e) = m.worst();
        assert!(quality < 0.97 && m.mesh.hexes[e].contains(&top));
        assert_eq!(HexMesh::default().worst(), (f64::INFINITY, 0));
    }

    #[test]
    fn seeds_size_has_no_other_wishes() {
        let s = Seeds::size(2.5);
        assert!(s.size == 2.5 && s.edges.is_empty() && s.points.is_empty());
    }

    #[test]
    fn mesh_joins_parts_and_refuses_bad_input() {
        let m = run(&halves(), 1.0).unwrap();
        assert_eq!((m.mesh.hexes.len(), m.mesh.nodes.len()), (8, 5 * 3 * 2));
        assert_eq!((m.element_part[0], m.element_part[7], m.faces.len()), (0, 1, 2));
        assert!([0.0, -1.0, f64::NAN].iter().all(|&s| matches!(run(&[brick()], s), Err(Error::Size))));
        assert!(matches!(run(&[brick(), testing::plate_hole()], 1.0), Err(Error::Unmeshable(v)) if v[0].0 == 1));
        let small = Solid::block([4.0, 0.0, 0.0], [5.0, 1.0, 1.0]).unwrap();
        assert!(matches!(run(&[brick(), small], 1.0), Err(Error::PartialContact(0, 1))));
    }

    #[test]
    fn mesh_bodies_keeps_nodes_of_other_bodies_apart() {
        let mut parts = halves();
        parts.push(Solid::block([4.0, 0.0, 0.0], [5.0, 1.0, 1.0]).unwrap());
        let refs: Vec<_> = parts.iter().collect();
        let m = mesh_bodies(&refs, &[0, 0, 1], false, &Seeds::size(1.0)).unwrap();
        assert_eq!(m.mesh.nodes.len(), 5 * 3 * 2 + 8, "切開的兩半相連，另一個零件分開");
        assert_eq!(m.bodies, [0, 0, 1]);
        assert!(matches!(mesh_bodies(&refs, &[0, 0, 1], true, &Seeds::size(1.0)), Err(Error::PartialContact(_, 2))));
    }

    #[test]
    fn element_bodies_follow_the_parts() {
        let parts = halves();
        let m = mesh_bodies(&parts.iter().collect::<Vec<_>>(), &[1, 0], true, &Seeds::size(2.0)).unwrap();
        assert_eq!(m.mesh.nodes.len(), 12, "相連");
        assert_eq!(m.element_bodies(), m.element_part.iter().map(|p| 1 - p).collect::<Vec<_>>());
    }

    #[test]
    fn partial_within_only_looks_inside_a_group() {
        let (b, small) = (brick(), Solid::block([4.0, 0.0, 0.0], [5.0, 1.0, 1.0]).unwrap());
        let far = Solid::block([9.0, 0.0, 0.0], [10.0, 1.0, 1.0]).unwrap();
        let solids = [&far, &b, &small];
        assert_eq!(partial_within(&solids, &[0, 0, 0]), Some((1, 2)));
        assert_eq!(partial_within(&solids, &[0, 3, 3]), Some((1, 2)));
        assert_eq!(partial_within(&solids, &[0, 0, 3]), None);
    }

    #[test]
    fn build_limits_the_element_count() {
        let b = brick();
        let shape = || [shape::classify(&b).ok().unwrap()];
        assert_eq!(build(&[&b], &shape(), &[0], &Seeds::size(0.5)).unwrap().mesh.hexes.len(), 8 * 4 * 2);
        assert!(matches!(build(&[&b], &shape(), &[0], &Seeds::size(1e-3)), Err(Error::TooMany(8_000_000_000))));
    }

    #[test]
    fn tolerance_grows_with_the_part() {
        let small = Solid::block([0.0; 3], [0.1; 3]).unwrap();
        assert_eq!(tolerance(&small), 1e-6, "小零件有下限");
        let long = Solid::block([0.0; 3], [300.0, 400.0, 0.1]).unwrap();
        assert!((tolerance(&long) / 5e-4 - 1.0).abs() < 1e-6);
    }

    #[test]
    fn merge_nodes_joins_only_close_points() {
        // 第 0、2 點差距在容許值內，但落在不同的格子。
        let mut nodes = vec![[0.0; 3], [1.0, 0.0, 0.0], [-1e-4, 1e-4, 0.0], [1.0, 2e-3, 0.0]];
        assert_eq!(merge_nodes(&mut nodes, 1e-3), [0, 1, 0, 2]);
        assert_eq!(nodes, [[0.0; 3], [1.0, 0.0, 0.0], [1.0, 2e-3, 0.0]]);
    }

    #[test]
    fn merge_owned_needs_the_same_owner() {
        let mut nodes = vec![[0.0; 3]; 4];
        assert_eq!(merge_owned(&mut nodes, 1e-3, |i| i % 2), [0, 1, 0, 1]);
        assert_eq!(nodes.len(), 2);
    }
}
