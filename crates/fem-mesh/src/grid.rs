//! 節點位置：邊上依弧長分割，面與內部用超限內插（transfinite interpolation）。

use crate::{HexMesh, body::Body, seeds::Divisions, shape::{Block, Prism, Shape, others}};
use fem_core::Mesh;
use fem_geom::{FaceKind, OrientedEdge, P3, Solid, distance};

/// 一個面上的節點，`[i][j]`。
pub type Sheet = Vec<Vec<P3>>;

/// 一個規則的六面體區塊。
pub struct Lattice {
    n: [usize; 3],
    points: Vec<P3>,
    /// `[軸][側]` 貼著哪個幾何面；內部的面沒有。
    faces: [[Option<usize>; 2]; 3],
}

impl Lattice {
    fn id(n: [usize; 3], [i, j, k]: [usize; 3]) -> usize {
        i + (n[0] + 1) * (j + (n[1] + 1) * k)
    }

    /// 由六個面 `sheets[軸][側]` 填滿內部。`t` 是各軸節點的參數，由 0 到 1。
    /// 面的兩個方向是另外兩軸，由小到大。
    fn fill(sheets: &[[Sheet; 2]; 3], t: &[Vec<f64>; 3], faces: [[Option<usize>; 2]; 3]) -> Self {
        let n = [0, 1, 2].map(|a| t[a].len() - 1);
        let on = |axis: usize, side: usize, at: [usize; 3]| {
            let [b, c] = others(axis);
            sheets[axis][side][at[b]][at[c]]
        };
        let mut points = Vec::with_capacity((n[0] + 1) * (n[1] + 1) * (n[2] + 1));
        for k in 0..=n[2] {
            for j in 0..=n[1] {
                for i in 0..=n[0] {
                    let at = [i, j, k];
                    if let Some(axis) = (0..3).find(|&a| at[a] == 0 || at[a] == n[a]) {
                        points.push(on(axis, usize::from(at[axis] > 0), at));
                        continue;
                    }
                    // 六個面減去十二條邊再加回八個角。每個軸選：內部 (0)、起點 (1)、終點 (2)。
                    let mut terms = Vec::with_capacity(26);
                    for code in 1..27usize {
                        let pick = [code % 3, code / 3 % 3, code / 9];
                        let (mut from, mut w, mut axis) = (at, -1.0, 0);
                        for a in 0..3 {
                            if pick[a] > 0 {
                                axis = a;
                                from[a] = (pick[a] - 1) * n[a];
                                w *= if pick[a] == 1 { t[a][at[a]] - 1.0 } else { -t[a][at[a]] };
                            }
                        }
                        terms.push((w, on(axis, pick[axis] - 1, from)));
                    }
                    points.push(combine(&terms));
                }
            }
        }
        Self { n, points, faces }
    }
}

pub fn combine(terms: &[(f64, P3)]) -> P3 {
    std::array::from_fn(|a| terms.iter().map(|(w, p)| w * p[a]).sum())
}

/// 四條邊圍成的面：`u0`、`u1` 沿第一個方向，`v0`、`v1` 沿第二個方向（Coons 內插）。
/// 給了幾何面而且是曲面時，內部的點投影回曲面。
pub fn sheet(on: Option<(&Solid, usize)>, [u0, u1]: [&[P3]; 2], [v0, v1]: [&[P3]; 2], tu: &[f64], tv: &[f64]) -> Sheet {
    let (n, m) = (tu.len() - 1, tv.len() - 1);
    let mut out: Sheet = (0..=n).map(|i| (0..=m).map(|j| {
        let (u, v) = (tu[i], tv[j]);
        if j == 0 { u0[i] } else if j == m { u1[i] } else if i == 0 { v0[j] } else if i == n { v1[j] } else {
            combine(&[
                (1.0 - v, u0[i]), (v, u1[i]), (1.0 - u, v0[j]), (u, v1[j]),
                (-(1.0 - u) * (1.0 - v), u0[0]), (-u * (1.0 - v), u0[n]), (-(1.0 - u) * v, u1[0]), (-u * v, u1[n]),
            ])
        }
    }).collect()).collect();
    if let Some((solid, face)) = on
        && solid.faces()[face].kind != FaceKind::Plane && n > 1 && m > 1
    {
        let inner: Vec<P3> = (1..n).flat_map(|i| out[i][1..m].to_vec()).collect();
        for (k, p) in solid.project(face, &inner).into_iter().enumerate() {
            out[1 + k / (m - 1)][1 + k % (m - 1)] = p;
        }
    }
    out
}

pub fn curve<B: Body>(solid: &B, d: &Divisions, e: OrientedEdge) -> Vec<P3> {
    // 一律沿邊本身的方向計算再反轉，正反兩種走法的點才會完全相同。
    let mut p = solid.edge_points(e.edge, &d.positions(OrientedEdge { forward: true, ..e }));
    if !e.forward {
        p.reverse();
    }
    p
}

/// 幾條相對的邊的平均參數。共用的面在兩塊各算一次，只能用那個面自己的邊，結果才會一樣。
pub fn average(d: &Divisions, edges: &[OrientedEdge]) -> Vec<f64> {
    let mut t = d.positions(edges[0]);
    for e in &edges[1..] {
        t.iter_mut().zip(d.positions(*e)).for_each(|(a, b)| *a += b);
    }
    t.iter_mut().for_each(|a| *a /= edges.len() as f64);
    t
}

pub fn blocks(solid: &Solid, shape: &Shape, d: &Divisions) -> Vec<Lattice> {
    match shape {
        Shape::Block(b) => vec![block(solid, b, d)],
        Shape::Prism(p) => prism(solid, p, d),
    }
}

/// (軸, 側) 對應 `HEX_FACES` 的第幾面。
const SIDE: [[usize; 2]; 3] = [[5, 3], [2, 4], [0, 1]];

fn block(solid: &Solid, b: &Block, d: &Divisions) -> Lattice {
    let t: [Vec<f64>; 3] = std::array::from_fn(|a| average(d, &b.edges[a]));
    let edges = b.edges.map(|axis| axis.map(|e| curve(solid, d, e)));
    let faces = SIDE.map(|s| s.map(|f| b.faces[f]));
    let sheets = std::array::from_fn(|axis| std::array::from_fn(|side| {
        let [u, v] = others(axis);
        // 沿 `along` 的邊：兩個位元是另外兩軸由小到大各在哪一側。
        let at = |along: usize, other: usize, s: usize| {
            let bit = |ax: usize, s: usize| if others(along)[0] == ax { s } else { 2 * s };
            bit(axis, side) + bit(other, s)
        };
        let edge = |along: usize, other: usize, s: usize| edges[along][at(along, other, s)].as_slice();
        let t = |along: usize, other: usize| average(d, &[0, 1].map(|s| b.edges[along][at(along, other, s)]));
        sheet(Some((solid, faces[axis][side])), [edge(u, v, 0), edge(u, v, 1)], [edge(v, u, 0), edge(v, u, 1)], &t(u, v), &t(v, u))
    }));
    Lattice::fill(&sheets, &t, faces.map(|f| f.map(Some)))
}

pub fn even(n: usize) -> Vec<f64> {
    (0..=n).map(|i| i as f64 / n as f64).collect()
}

pub fn mean(points: impl Iterator<Item = P3> + Clone) -> P3 {
    let n = points.clone().count() as f64;
    points.fold([0.0; 3], |s, p| std::array::from_fn(|a| s[a] + p[a] / n))
}

/// 每個角一個區塊：u 沿第 i 條底邊的前半，v 沿第 i-1 條底邊反向的後半，w 往頂面。
fn prism(solid: &Solid, p: &Prism, d: &Divisions) -> Vec<Lattice> {
    let n = p.bottom.len();
    let prev = |i: usize| (i + n - 1) % n;
    let next = |i: usize| (i + 1) % n;
    let tw = average(d, &p.sides);
    let k_top = tw.len() - 1;
    let upright: Vec<Vec<P3>> = p.sides.iter().map(|&e| curve(solid, d, e)).collect();
    let sides: Vec<Sheet> = (0..n).map(|i| {
        let (b, t) = (curve(solid, d, p.bottom[i]), curve(solid, d, p.top[i]));
        sheet(Some((solid, p.side_faces[i])), [&b, &t], [&upright[i], &upright[next(i)]],
            &average(d, &[p.bottom[i], p.top[i]]), &average(d, &[p.sides[i], p.sides[next(i)]]))
    }).collect();
    let middle: Vec<usize> = (0..n).map(|i| d.halves(p.bottom[i])[0]).collect();

    // 各高度的中心，是各側面中線的平均。端面的中心因此只和端面的邊界有關，
    // 上下相鄰的兩塊會算出同一點。
    let mut centre: Vec<P3> = (0..=k_top).map(|k| mean((0..n).map(|i| sides[i][middle[i]][k]))).collect();
    for (k, face) in [(0, p.ends[0]), (k_top, p.ends[1])] {
        if solid.faces()[face].kind != FaceKind::Plane {
            centre[k] = solid.project(face, &[centre[k]])[0];
        }
    }
    // 輻面：從第 i 邊中線到中心線，[s][k]。
    let spokes: Vec<Sheet> = (0..n).map(|i| {
        let t = even(d.halves(p.bottom[next(i)])[0]);
        let line = |k: usize| -> Vec<P3> {
            let points: Vec<P3> = t.iter().map(|&s| combine(&[(1.0 - s, sides[i][middle[i]][k]), (s, centre[k])])).collect();
            let face = p.ends[usize::from(k > 0)];
            if solid.faces()[face].kind == FaceKind::Plane { return points }
            let mut on = solid.project(face, &points);
            // 兩端已經在曲面上，保留原值才能和相鄰的面完全一致。
            let last = on.len() - 1;
            (on[0], on[last]) = (points[0], centre[k]);
            on
        };
        let column: Vec<P3> = sides[i][middle[i]].clone();
        sheet(None, [&line(0), &line(k_top)], [&column, &centre], &t, &tw)
    }).collect();

    (0..n).map(|i| {
        let before = &sides[prev(i)];
        let last = before.len() - 1;
        let along_u: Sheet = sides[i][..=middle[i]].to_vec();
        let along_v: Sheet = (middle[prev(i)]..=last).rev().map(|a| before[a].clone()).collect();
        let (tu, tv) = (even(along_u.len() - 1), even(along_v.len() - 1));
        let end = |k: usize| {
            let row = |s: &Sheet| -> Vec<P3> { s.iter().map(|c| c[k]).collect() };
            let face = p.ends[usize::from(k > 0)];
            sheet(Some((solid, face)), [&row(&along_u), &row(&spokes[prev(i)])], [&row(&along_v), &row(&spokes[i])], &tu, &tv)
        };
        let sheets = [
            [along_v.clone(), spokes[i].clone()],
            [along_u.clone(), spokes[prev(i)].clone()],
            [end(0), end(k_top)],
        ];
        let faces = [[Some(p.side_faces[prev(i)]), None], [Some(p.side_faces[i]), None], [Some(p.ends[0]), Some(p.ends[1])]];
        Lattice::fill(&sheets, &[tu, tv, tw.clone()], faces)
    }).collect()
}

pub fn append(out: &mut HexMesh, part: usize, block: Lattice) {
    let base = out.mesh.nodes.len();
    let n = block.n;
    for k in 0..n[2] {
        for j in 0..n[1] {
            for i in 0..n[0] {
                let element = out.mesh.hexes.len();
                for (axis, at) in [i, j, k].into_iter().enumerate() {
                    for (side, edge) in [0, n[axis] - 1].into_iter().enumerate() {
                        if at == edge && let Some(face) = block.faces[axis][side] {
                            out.faces[part][face].push((element, SIDE[axis][side]));
                        }
                    }
                }
                out.mesh.hexes.push([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]]
                    .map(|[a, b, c]| base + Lattice::id(n, [i + a, j + b, k + c])));
                out.element_part.push(part);
            }
        }
    }
    out.mesh.nodes.extend(block.points);
}

pub fn shortest_side(mesh: &Mesh) -> f64 {
    const SIDES: [[usize; 2]; 12] = [[0, 1], [1, 2], [2, 3], [3, 0], [4, 5], [5, 6], [6, 7], [7, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
    mesh.hexes.iter().flat_map(|h| SIDES.map(|[a, b]| distance(mesh.nodes[h[a]], mesh.nodes[h[b]]))).fold(f64::INFINITY, f64::min)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Seeds, seeds::divide, shape::classify, testing::{brick, edge_at, face_at, quarter, wedge}};
    use fem_core::hex8::signed_volume;

    fn divided(s: &Solid, size: f64) -> (Shape, Divisions) {
        let shape = classify(s).ok().unwrap();
        let d = divide(&[s], std::slice::from_ref(&shape), &Seeds::size(size)).remove(0);
        (shape, d)
    }

    /// 三個區塊合起來的網格。
    fn meshed(s: &Solid, blocks: Vec<Lattice>) -> HexMesh {
        let mut out = HexMesh { faces: vec![vec![Vec::new(); s.faces().len()]], ..Default::default() };
        blocks.into_iter().for_each(|b| append(&mut out, 0, b));
        out
    }

    fn volume(m: &HexMesh) -> f64 {
        m.mesh.hexes.iter().map(|h| signed_volume(&h.map(|i| m.mesh.nodes[i]))).sum()
    }

    fn close(got: P3, want: P3) {
        assert!(distance(got, want) < 1e-9, "得到 {got:?}，應為 {want:?}");
    }

    #[test]
    fn lattice_id_counts_x_first() {
        let n = [2, 3, 1];
        assert_eq!([[0, 0, 0], [2, 0, 0], [0, 1, 0], [0, 0, 1], [2, 3, 1]].map(|at| Lattice::id(n, at)), [0, 2, 3, 12, 23]);
    }

    /// 六個面都取自同一個三線性函數時，內部也要還原出這個函數。
    #[test]
    fn lattice_fill_reproduces_a_trilinear_map() {
        let map = |p: P3| [2.0 * p[0] + 0.3 * p[1] * p[2], p[1] - 0.2 * p[0], 3.0 * p[2] + 0.1 * p[0] * p[1] * p[2]];
        let t = [vec![0.0, 0.3, 1.0], vec![0.0, 0.5, 0.8, 1.0], vec![0.0, 0.6, 1.0]];
        let sheets: [[Sheet; 2]; 3] = std::array::from_fn(|axis| [0.0, 1.0].map(|side| {
            let [b, c] = others(axis);
            t[b].iter().map(|&u| t[c].iter().map(|&v| {
                let mut p = [side; 3];
                (p[b], p[c]) = (u, v);
                map(p)
            }).collect()).collect()
        }));
        let l = Lattice::fill(&sheets, &t, [[Some(1), None]; 3]);
        assert_eq!((l.n, l.points.len(), l.faces[2]), ([2, 3, 2], 36, [Some(1), None]));
        for k in 0..3 {
            for j in 0..4 {
                for i in 0..3 {
                    close(l.points[Lattice::id(l.n, [i, j, k])], map([t[0][i], t[1][j], t[2][k]]));
                }
            }
        }
    }

    #[test]
    fn combine_is_a_weighted_sum() {
        assert_eq!(combine(&[(0.5, [2.0, 4.0, 6.0]), (-1.0, [1.0, 0.0, 1.0])]), [0.0, 2.0, 2.0]);
        assert_eq!(combine(&[]), [0.0; 3]);
    }

    #[test]
    fn sheet_keeps_the_edges_and_fills_the_inside() {
        let t = [0.0, 0.25, 1.0];
        let line = |from: P3, to: P3| -> Vec<P3> { t.iter().map(|&s| combine(&[(1.0 - s, from), (s, to)])).collect() };
        let [a, b, c, d] = [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 2.0, 1.0], [0.0, 2.0, 0.0]];
        let s = sheet(None, [&line(a, b), &line(d, c)], [&line(a, d), &line(b, c)], &t, &t);
        close(s[0][0], a);
        close(s[2][0], b);
        close(s[2][2], c);
        close(s[0][2], d);
        close(s[1][1], [1.0, 0.5, 0.0625]);
    }

    #[test]
    fn sheet_projects_onto_curved_faces() {
        let q = quarter();
        let (_, d) = divided(&q, 8.0);
        let face = (0..q.faces().len()).find(|&f| q.faces()[f].kind == FaceKind::Cylinder).unwrap();
        let ring = &q.faces()[face].loops[0];
        let p: Vec<Vec<P3>> = ring.iter().map(|&e| curve(&q, &d, e)).collect();
        let back = |v: &Vec<P3>| v.iter().rev().copied().collect::<Vec<_>>();
        let (c, e) = (back(&p[2]), back(&p[3]));
        let (tu, tv) = (even(c.len() - 1), even(e.len() - 1));
        let s = sheet(Some((&q, face)), [&p[0], &c], [&e, &p[1]], &tu, &tv);
        assert!(tu.len() > 2 && tv.len() > 2);
        assert!(s.iter().flatten().all(|p| (p[0].hypot(p[1]) - 20.0).abs() < 1e-6));
    }

    #[test]
    fn curve_reverses_with_the_direction() {
        let b = brick();
        let (_, d) = divided(&b, 1.0);
        let edge = edge_at(&b, [2.0, 0.0, 0.0]);
        let mut there = curve(&b, &d, OrientedEdge { edge, forward: true });
        let back = curve(&b, &d, OrientedEdge { edge, forward: false });
        assert_eq!(there.len(), 5);
        close(there[0], b.vertices()[b.edges()[edge].vertices[0]]);
        there.reverse();
        assert_eq!(there, back);
    }

    #[test]
    fn average_of_opposite_edges() {
        let b = brick();
        let shape = classify(&b).ok().unwrap();
        // 只在一條邊上加點，那條邊分成 1 + 2 份，對邊照著分成相等的 3 份。
        let seeds = Seeds { points: vec![[1.0, 0.0, 0.0]], ..Seeds::size(2.0) };
        let d = divide(&[&b], &[shape], &seeds).remove(0);
        let start = |edge: usize| OrientedEdge { edge, forward: b.vertices()[b.edges()[edge].vertices[0]][0] == 0.0 };
        let (one, two) = (start(edge_at(&b, [2.0, 0.0, 0.0])), start(edge_at(&b, [2.0, 2.0, 0.0])));
        assert_eq!(average(&d, &[one]), [0.0, 0.25, 0.625, 1.0]);
        for (got, want) in average(&d, &[one, two]).into_iter().zip([0.0, 7.0 / 24.0, 31.0 / 48.0, 1.0]) {
            assert!((got - want).abs() < 1e-12);
        }
    }

    #[test]
    fn blocks_depend_on_the_shape() {
        for (s, count) in [(brick(), 1), (wedge(), 3)] {
            let (shape, d) = divided(&s, 1.0);
            assert_eq!(blocks(&s, &shape, &d).len(), count);
        }
    }

    #[test]
    fn block_fills_the_solid() {
        let b = brick();
        let (shape, d) = divided(&b, 0.5);
        let Shape::Block(found) = &shape else { panic!("應該是長方體") };
        let l = block(&b, found, &d);
        assert!(l.faces.iter().flatten().all(Option::is_some));
        let m = meshed(&b, vec![l]);
        assert_eq!(m.mesh.hexes.len(), 8 * 4 * 2);
        assert!((volume(&m) - 8.0).abs() < 1e-9);
    }

    #[test]
    fn prism_fills_the_solid() {
        let w = wedge();
        let (shape, d) = divided(&w, 1.0);
        let Shape::Prism(found) = &shape else { panic!("應該是柱體") };
        let blocks = prism(&w, found, &d);
        assert!(blocks.iter().all(|b| b.faces.iter().flatten().flatten().count() == 4), "內側的兩個面不貼著幾何");
        let m = meshed(&w, blocks);
        assert!((volume(&m) - 6.0).abs() < 1e-9);
        assert!(m.worst().0 > 0.2);
    }

    #[test]
    fn even_and_mean() {
        assert_eq!(even(4), [0.0, 0.25, 0.5, 0.75, 1.0]);
        close(mean([[0.0, 0.0, 3.0], [3.0, 0.0, 0.0], [0.0, 6.0, 0.0]].into_iter()), [1.0, 2.0, 1.0]);
    }

    /// 貼在幾何面上的元素面，節點真的要在那個面上。
    #[test]
    fn append_links_element_faces_to_the_geometry() {
        let b = brick();
        let (shape, d) = divided(&b, 1.0);
        let mut m = meshed(&b, blocks(&b, &shape, &d));
        let top = face_at(&b, [2.0, 1.0, 1.0]);
        assert_eq!(m.faces[0][top].len(), 8);
        for (f, on) in m.faces[0].iter().enumerate() {
            assert!(on.iter().flat_map(|&e| m.mesh.face_nodes(e)).all(|n| b.face_contains(f, m.mesh.nodes[n], 1e-6)));
        }
        // 再加一塊，編號要接在後面。
        m.faces.push(vec![Vec::new(); 6]);
        append(&mut m, 1, blocks(&b, &shape, &d).remove(0));
        assert_eq!((m.element_part[7], m.element_part[8]), (0, 1));
        assert!(m.mesh.hexes[8].iter().all(|&n| n >= m.mesh.nodes.len() / 2));
        assert!(m.faces[1][top].iter().all(|f| f.0 >= 8));
    }

    #[test]
    fn shortest_side_of_a_mesh() {
        assert!((shortest_side(&Mesh::block([0.0; 3], [4.0, 2.0, 1.0], [2, 2, 5])) - 0.2).abs() < 1e-12);
    }
}
