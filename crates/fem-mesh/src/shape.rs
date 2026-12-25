//! 判斷實體是哪一種可以切網格的形狀，並定出各邊的位置。

use crate::{Seeds, build, seeds::Divisions};
use fem_core::{HEX_FACES, hex8::CORNERS};
use fem_geom::{OrientedEdge, P3, Solid};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum Unmeshable {
    #[error("第 {} 面中間有孔或凸起，請切過它的中心，或沿它的面切割", .0 + 1)]
    Hole(usize),
    #[error("有完整的圓，請切過圓心")]
    Closed,
    #[error("第 {} 面和第 {} 面之間有一條線，請沿線切體", .0 + 1, .1 + 1)]
    Line(usize, usize),
    #[error("不是六面體，也不是三、五、六邊形的柱體（有 {0} 個面）")]
    Shape(usize),
    #[error("形狀太扭曲，切出的元素不能用")]
    Distorted,
}

/// 變形的長方體。
pub struct Block {
    /// `edges[軸][i]`：平行於該軸的 4 條邊，i 的兩個位元是另外兩軸（依序）在 0 或 1 側。
    /// `forward` 表示邊的方向和軸相同。
    pub edges: [[OrientedEdge; 4]; 3],
    /// 幾何面的編號，順序和 `HEX_FACES` 相同。
    pub faces: [usize; 6],
}

/// n 邊形柱體。第 i 條底邊從角 i 走到角 i+1，從上往下看是逆時針。
pub struct Prism {
    pub bottom: Vec<OrientedEdge>,
    pub top: Vec<OrientedEdge>,
    /// 從底面的角 i 到頂面的角 i。
    pub sides: Vec<OrientedEdge>,
    /// 含第 i 條底邊的側面。
    pub side_faces: Vec<usize>,
    /// 底面、頂面。
    pub ends: [usize; 2],
}

pub enum Shape {
    Block(Block),
    Prism(Prism),
}

impl Shape {
    pub fn element_count(&self, d: &Divisions) -> usize {
        match self {
            Self::Block(b) => b.edges.iter().map(|e| d.count(e[0])).fold(1, usize::saturating_mul),
            Self::Prism(p) => {
                let n = p.bottom.len();
                let section = (0..n).map(|i| d.halves(p.bottom[i])[0].saturating_mul(d.halves(p.bottom[(i + n - 1) % n])[1]));
                section.fold(0, usize::saturating_add).saturating_mul(d.count(p.sides[0]))
            }
        }
    }
}

/// 能不能切網格；不能時說明原因。除了看形狀，也試切一次粗網格確認元素能用。
pub fn check(solid: &Solid) -> Result<(), Unmeshable> {
    try_mesh(solid).map_err(|why| {
        if matches!(why, Unmeshable::Hole(_) | Unmeshable::Closed) {
            return why;
        }
        // 面上有線時，說明怎麼處理比說形狀不對有用。
        let line = (0..solid.edges().len()).find(|&e| solid.line_plane(e).is_some());
        line.map_or(why, |e| {
            let f = solid.edge_faces(e);
            Unmeshable::Line(f[0], f[1])
        })
    })
}

fn try_mesh(solid: &Solid) -> Result<(), Unmeshable> {
    let shape = classify(solid)?;
    let longest = (0..solid.edges().len()).map(|e| solid.edge_length(e)).fold(0.0, f64::max);
    match build(&[solid], &[shape], &Seeds::size(longest / 6.0)) {
        Ok(m) if m.worst().0 > 0.05 => Ok(()),
        _ => Err(Unmeshable::Distorted),
    }
}

pub fn classify(solid: &Solid) -> Result<Shape, Unmeshable> {
    let faces = solid.faces();
    if solid.edges().iter().any(|e| e.vertices[0] == e.vertices[1]) {
        // 圓孔最常見，指出是哪一面最能幫使用者決定切哪裡。
        return Err(faces.iter().position(|f| f.loops.len() > 1).map_or(Unmeshable::Closed, Unmeshable::Hole));
    }
    if let Some(i) = faces.iter().position(|f| f.loops.len() > 1) {
        return Err(Unmeshable::Hole(i));
    }
    block(solid).map(Shape::Block).or_else(|| prism(solid).map(Shape::Prism)).ok_or(Unmeshable::Shape(faces.len()))
}

fn ends(solid: &Solid, e: OrientedEdge) -> [usize; 2] {
    let [a, b] = solid.edges()[e.edge].vertices;
    if e.forward { [a, b] } else { [b, a] }
}

/// 面的頂點，依迴圈順序。
fn ring(solid: &Solid, f: usize) -> Vec<usize> {
    solid.faces()[f].loops[0].iter().map(|&e| ends(solid, e)[0]).collect()
}

fn sorted([a, b]: [usize; 2]) -> [usize; 2] {
    [a.min(b), a.max(b)]
}

/// 頂點對 → 邊。兩點之間有兩條邊時不是我們能處理的形狀。
fn edges_between(solid: &Solid) -> Option<BTreeMap<[usize; 2], usize>> {
    let map: BTreeMap<_, _> = solid.edges().iter().enumerate().map(|(i, e)| (sorted(e.vertices), i)).collect();
    (map.len() == solid.edges().len()).then_some(map)
}

fn edge_from(solid: &Solid, between: &BTreeMap<[usize; 2], usize>, from: usize, to: usize) -> Option<OrientedEdge> {
    let edge = *between.get(&sorted([from, to]))?;
    Some(OrientedEdge { edge, forward: solid.edges()[edge].vertices[0] == from })
}

/// `bottom` 每個頂點沿側邊連到的另一端。
fn opposite(between: &BTreeMap<[usize; 2], usize>, bottom: &[usize]) -> Option<Vec<usize>> {
    bottom.iter().map(|&v| {
        between.keys().find_map(|&[a, b]| {
            let other = if a == v { b } else if b == v { a } else { return None };
            (!bottom.contains(&other)).then_some(other)
        })
    }).collect()
}

fn face_with(solid: &Solid, vertices: &[usize]) -> Option<usize> {
    let sort = |mut v: Vec<usize>| {
        v.sort_unstable();
        v
    };
    let want = sort(vertices.to_vec());
    (0..solid.faces().len()).find(|&f| sort(ring(solid, f)) == want)
}

fn block(solid: &Solid) -> Option<Block> {
    if solid.faces().len() != 6 || solid.edges().len() != 12 || solid.faces().iter().any(|f| f.loops[0].len() != 4) {
        return None;
    }
    let between = edges_between(solid)?;
    let bottom = ring(solid, 0);
    let top = opposite(&between, &bottom)?;
    let mut corner: [usize; 8] = [bottom, top].concat().try_into().ok()?;
    // 節點順序相反時對調上下，元素體積才會是正的。
    if fem_core::hex8::signed_volume(&corner.map(|v| solid.vertices()[v])) < 0.0 {
        corner.rotate_left(4);
    }
    let at = |bits: [usize; 3]| {
        let c = bits.map(|b| if b == 1 { 1.0 } else { -1.0 });
        CORNERS.iter().position(|k| *k == c).map(|i| corner[i])
    };
    let mut edges = [[OrientedEdge { edge: 0, forward: true }; 4]; 3];
    for (axis, row) in edges.iter_mut().enumerate() {
        for (i, slot) in row.iter_mut().enumerate() {
            let mut bits = [0; 3];
            let [b, c] = others(axis);
            (bits[b], bits[c]) = (i & 1, i >> 1);
            let from = at(bits)?;
            bits[axis] = 1;
            *slot = edge_from(solid, &between, from, at(bits)?)?;
        }
    }
    let mut faces = [0; 6];
    for (slot, local) in faces.iter_mut().zip(HEX_FACES) {
        *slot = face_with(solid, &local.map(|i| corner[i]))?;
    }
    Some(Block { edges, faces })
}

fn prism(solid: &Solid) -> Option<Prism> {
    let n = solid.faces().len().checked_sub(2)?;
    if ![3, 5, 6].contains(&n) || solid.edges().len() != 3 * n {
        return None;
    }
    let between = edges_between(solid)?;
    let end = (0..n + 2).find(|&f| solid.faces()[f].loops[0].len() == n)?;
    let mut bottom = ring(solid, end);
    let mut top = opposite(&between, &bottom)?;
    if upward_area(solid, &bottom, &top) < 0.0 {
        bottom.reverse();
        top.reverse();
    }
    let next = |i: usize| (i + 1) % n;
    let edges = |r: &[usize]| (0..n).map(|i| edge_from(solid, &between, r[i], r[next(i)])).collect::<Option<Vec<_>>>();
    Some(Prism {
        ends: [end, face_with(solid, &top)?],
        side_faces: (0..n).map(|i| face_with(solid, &[bottom[i], bottom[next(i)], top[next(i)], top[i]])).collect::<Option<_>>()?,
        sides: (0..n).map(|i| edge_from(solid, &between, bottom[i], top[i])).collect::<Option<_>>()?,
        bottom: edges(&bottom)?,
        top: edges(&top)?,
    })
}

/// 底面的有向面積在往頂面方向的分量；從頂面看是逆時針時為正。
fn upward_area(solid: &Solid, bottom: &[usize], top: &[usize]) -> f64 {
    let p = |v: usize| solid.vertices()[v];
    let minus = |a: P3, b: P3| -> P3 { std::array::from_fn(|i| a[i] - b[i]) };
    let mut area = [0.0; 3];
    for w in bottom[1..].windows(2) {
        let (a, b) = (minus(p(w[0]), p(bottom[0])), minus(p(w[1]), p(bottom[0])));
        (0..3).for_each(|i| area[i] += a[(i + 1) % 3] * b[(i + 2) % 3] - a[(i + 2) % 3] * b[(i + 1) % 3]);
    }
    bottom.iter().zip(top).map(|(&b, &t)| {
        let up = minus(p(t), p(b));
        (0..3).map(|i| area[i] * up[i]).sum::<f64>()
    }).sum()
}

/// 另外兩個軸，由小到大。
pub fn others(axis: usize) -> [usize; 2] {
    [[1, 2], [0, 2], [0, 1]][axis]
}
