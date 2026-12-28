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
    match build(&[solid], &[shape], &[0], &Seeds::size(longest / 6.0)) {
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{seeds::divide, testing::{brick, cut, edge_at, face_at, plate_hole, shaft, wedge}};
    use fem_geom::CutPlane;

    fn vertex(s: &Solid, p: P3) -> usize {
        s.vertices().iter().position(|q| fem_geom::distance(*q, p) < 1e-9).unwrap()
    }

    /// 上表面畫了一條線的長方體。
    fn marked() -> Solid {
        let b = brick();
        b.split_face(face_at(&b, [2.0, 1.0, 1.0]), CutPlane::new([1.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap()).unwrap()
    }

    #[test]
    fn element_count_agrees_with_the_mesh() {
        for s in [brick(), wedge()] {
            let shape = [classify(&s).ok().unwrap()];
            let seeds = Seeds::size(0.5);
            let count = shape[0].element_count(&divide(&[&s], &shape, &seeds)[0]);
            assert_eq!(count, build(&[&s], &shape, &[0], &seeds).unwrap().mesh.hexes.len());
        }
    }

    #[test]
    fn check_explains_what_to_cut() {
        assert_eq!(check(&brick()), Ok(()));
        assert_eq!(check(&wedge()), Ok(()));
        assert!(matches!(check(&plate_hole()), Err(Unmeshable::Hole(_))));
        let s = marked();
        let Err(Unmeshable::Line(a, b)) = check(&s) else { panic!("應該提醒沿線切體") };
        assert!([a, b].iter().all(|&f| s.face_contains(f, [1.0, 1.0, 1.0], 1e-6)));
    }

    #[test]
    fn try_mesh_does_not_look_for_lines() {
        assert_eq!(try_mesh(&brick()), Ok(()));
        // 線的兩端多了頂點，看起來像五邊形柱體，但有一個角是平的，切出來的網格太差。
        assert_eq!(try_mesh(&marked()), Err(Unmeshable::Distorted));
    }

    #[test]
    fn classify_recognises_blocks_and_prisms() {
        assert!(matches!(classify(&brick()), Ok(Shape::Block(_))));
        assert!(matches!(classify(&wedge()), Ok(Shape::Prism(p)) if p.bottom.len() == 3));
        assert!(matches!(classify(&shaft()), Err(Unmeshable::Hole(_) | Unmeshable::Closed)));
    }

    #[test]
    fn ends_follow_the_direction() {
        let b = brick();
        let [p, q] = b.edges()[4].vertices;
        assert_eq!(ends(&b, OrientedEdge { edge: 4, forward: true }), [p, q]);
        assert_eq!(ends(&b, OrientedEdge { edge: 4, forward: false }), [q, p]);
    }

    #[test]
    fn ring_lists_neighbouring_corners() {
        let b = brick();
        let f = face_at(&b, [2.0, 1.0, 1.0]);
        let r = ring(&b, f);
        assert_eq!(r.len(), 4);
        let between = edges_between(&b).unwrap();
        for i in 0..4 {
            assert_eq!(b.vertices()[r[i]][2], 1.0);
            assert!(between.contains_key(&sorted([r[i], r[(i + 1) % 4]])));
        }
    }

    #[test]
    fn sorted_puts_the_smaller_first() {
        assert_eq!((sorted([5, 2]), sorted([2, 5])), ([2, 5], [2, 5]));
    }

    #[test]
    fn edges_between_refuses_double_edges() {
        let b = brick();
        let map = edges_between(&b).unwrap();
        assert_eq!(map.len(), 12);
        assert!(map.iter().all(|(&k, &e)| sorted(b.edges()[e].vertices) == k));
        // 半個圓盤的弧與弦，兩端是同樣的兩個頂點。
        let half = cut(&[shaft()], [0.0; 3], [1.0, 0.0, 0.0]).remove(0);
        assert!(edges_between(&half).is_none());
    }

    #[test]
    fn edge_from_sets_the_direction() {
        let b = brick();
        let between = edges_between(&b).unwrap();
        let (p, q) = (vertex(&b, [0.0; 3]), vertex(&b, [4.0, 0.0, 0.0]));
        let e = edge_from(&b, &between, p, q).unwrap();
        assert_eq!((e.edge, ends(&b, e)), (edge_at(&b, [2.0, 0.0, 0.0]), [p, q]));
        assert_eq!(ends(&b, edge_from(&b, &between, q, p).unwrap()), [q, p]);
        assert!(edge_from(&b, &between, p, vertex(&b, [4.0, 2.0, 1.0])).is_none(), "對角之間沒有邊");
    }

    #[test]
    fn opposite_walks_up_the_sides() {
        let b = brick();
        let bottom = ring(&b, face_at(&b, [2.0, 1.0, 0.0]));
        let top = opposite(&edges_between(&b).unwrap(), &bottom).unwrap();
        for (d, u) in bottom.iter().zip(top) {
            let [x, y, _] = b.vertices()[*d];
            assert_eq!(b.vertices()[u], [x, y, 1.0]);
        }
        let all: Vec<usize> = (0..8).collect();
        assert!(opposite(&edges_between(&b).unwrap(), &all).is_none());
    }

    #[test]
    fn face_with_ignores_the_order() {
        let b = brick();
        let mut r = ring(&b, 3);
        r.swap(0, 2);
        r.rotate_left(1);
        assert_eq!(face_with(&b, &r), Some(3));
        assert_eq!(face_with(&b, &[0, 1, 2]), None);
    }

    #[test]
    fn block_orders_edges_and_faces() {
        let b = brick();
        let found = block(&b).unwrap();
        for row in found.edges {
            let along = row.map(|e| {
                let [p, q] = ends(&b, e).map(|v| b.vertices()[v]);
                std::array::from_fn::<_, 3, _>(|a| q[a] - p[a])
            });
            assert!(along.iter().all(|d| *d == along[0]), "同一軸的邊要平行同向：{along:?}");
        }
        let mut faces = found.faces;
        faces.sort_unstable();
        assert_eq!(faces, [0, 1, 2, 3, 4, 5]);
        assert!(block(&wedge()).is_none());
    }

    #[test]
    fn prism_orders_edges_and_faces() {
        let w = wedge();
        let p = prism(&w).unwrap();
        for i in 0..3 {
            let next = (i + 1) % 3;
            let [from, to] = ends(&w, p.bottom[i]);
            assert_eq!(ends(&w, p.sides[i])[0], from);
            assert_eq!(ends(&w, p.sides[next])[0], to);
            assert_eq!([ends(&w, p.sides[i])[1], ends(&w, p.sides[next])[1]], ends(&w, p.top[i]));
            assert!(w.edge_faces(p.bottom[i].edge).contains(&p.side_faces[i]));
        }
        assert!(w.edge_faces(p.top[0].edge).contains(&p.ends[1]) && p.ends[0] != p.ends[1]);
        assert!(prism(&brick()).is_none());
    }

    #[test]
    fn upward_area_tells_the_winding() {
        let b = brick();
        let bottom = [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 2.0, 0.0], [0.0, 2.0, 0.0]].map(|p| vertex(&b, p));
        let top = bottom.map(|v| vertex(&b, [b.vertices()[v][0], b.vertices()[v][1], 1.0]));
        let up = upward_area(&b, &bottom, &top);
        // 兩倍面積乘高度，四個角各算一次。
        assert!((up - 2.0 * 8.0 * 4.0).abs() < 1e-9, "{up}");
        let (mut bottom, mut top) = (bottom, top);
        bottom.reverse();
        top.reverse();
        assert!((upward_area(&b, &bottom, &top) + up).abs() < 1e-9);
    }

    #[test]
    fn others_in_increasing_order() {
        assert_eq!([0, 1, 2].map(others), [[1, 2], [0, 2], [0, 1]]);
    }
}
