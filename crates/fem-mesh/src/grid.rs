//! 一塊實體裡的節點位置：邊上等弧長，面與內部用超限內插（transfinite interpolation）。

use crate::{HexMesh, block::{Block, others}};
use fem_geom::{FaceKind, OrientedEdge, P3, Solid, distance};

/// 節點 (i, j, k) 在第幾個位置。
fn id(n: [usize; 3], [i, j, k]: [usize; 3]) -> usize {
    i + (n[0] + 1) * (j + (n[1] + 1) * k)
}

/// (軸, 側) 對應 `HEX_FACES` 的第幾面。
const SIDE: [[usize; 2]; 3] = [[5, 3], [2, 4], [0, 1]];

fn combine(terms: &[(f64, P3)]) -> P3 {
    std::array::from_fn(|a| terms.iter().map(|(w, p)| w * p[a]).sum())
}

pub fn points(solid: &Solid, block: &Block, n: [usize; 3]) -> Vec<P3> {
    let along = |e: &OrientedEdge, n: usize| {
        let mut p = solid.edge_points(e.edge, n);
        if !e.forward {
            p.reverse();
        }
        p
    };
    let edges: [[Vec<P3>; 4]; 3] = std::array::from_fn(|a| std::array::from_fn(|i| along(&block.edges[a][i], n[a])));
    let mut out = vec![[0.0; 3]; (n[0] + 1) * (n[1] + 1) * (n[2] + 1)];

    // 面：四條邊的 Coons 內插；曲面再投影回去。
    for axis in 0..3 {
        let [b, c] = others(axis);
        for side in 0..2 {
            // 邊的索引：兩個位元是「另外兩軸」由小到大各在哪一側。
            let edge = |along: usize, other: usize, s: usize| {
                let bit = |ax: usize, s: usize| if others(along)[0] == ax { s } else { 2 * s };
                &edges[along][bit(axis, side) + bit(other, s)]
            };
            let mut inner = Vec::new();
            for i in 0..=n[b] {
                for j in 0..=n[c] {
                    let (u, v) = (i as f64 / n[b] as f64, j as f64 / n[c] as f64);
                    let p = if j == 0 || j == n[c] {
                        edge(b, c, usize::from(j > 0))[i]
                    } else if i == 0 || i == n[b] {
                        edge(c, b, usize::from(i > 0))[j]
                    } else {
                        let corner = |s: usize, t: usize| edge(b, c, t)[s * n[b]];
                        combine(&[
                            (1.0 - v, edge(b, c, 0)[i]), (v, edge(b, c, 1)[i]),
                            (1.0 - u, edge(c, b, 0)[j]), (u, edge(c, b, 1)[j]),
                            (-(1.0 - u) * (1.0 - v), corner(0, 0)), (-u * (1.0 - v), corner(1, 0)),
                            (-(1.0 - u) * v, corner(0, 1)), (-u * v, corner(1, 1)),
                        ])
                    };
                    let mut at = [0; 3];
                    (at[axis], at[b], at[c]) = (side * n[axis], i, j);
                    if i > 0 && i < n[b] && j > 0 && j < n[c] {
                        inner.push(id(n, at));
                    }
                    out[id(n, at)] = p;
                }
            }
            let face = block.faces[SIDE[axis][side]];
            if solid.faces()[face].kind != FaceKind::Plane && !inner.is_empty() {
                let flat: Vec<P3> = inner.iter().map(|&i| out[i]).collect();
                for (i, p) in inner.into_iter().zip(solid.project(face, &flat)) {
                    out[i] = p;
                }
            }
        }
    }

    // 內部：六個面減去十二條邊再加回八個角。
    for k in 1..n[2] {
        for j in 1..n[1] {
            for i in 1..n[0] {
                let at = [i, j, k];
                let t: P3 = std::array::from_fn(|a| at[a] as f64 / n[a] as f64);
                let mut terms = Vec::with_capacity(26);
                // 每個軸選：內部 (0)、起點 (1)、終點 (2)。
                for code in 1..27usize {
                    let pick = [code % 3, code / 3 % 3, code / 9];
                    let mut from = at;
                    let mut w = -1.0;
                    for a in 0..3 {
                        if pick[a] > 0 {
                            from[a] = (pick[a] - 1) * n[a];
                            w *= if pick[a] == 1 { t[a] - 1.0 } else { -t[a] };
                        }
                    }
                    terms.push((w, out[id(n, from)]));
                }
                out[id(n, at)] = combine(&terms);
            }
        }
    }
    out
}

pub fn append(out: &mut HexMesh, part: usize, face_count: usize, block: &Block, n: [usize; 3], points: Vec<P3>, shortest: &mut f64) {
    let base = out.mesh.nodes.len();
    let mut faces = vec![Vec::new(); face_count];
    for k in 0..n[2] {
        for j in 0..n[1] {
            for i in 0..n[0] {
                let hex = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]]
                    .map(|[a, b, c]| id(n, [i + a, j + b, k + c]));
                for (a, b) in [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)] {
                    *shortest = shortest.min(distance(points[hex[a]], points[hex[b]]));
                }
                let element = out.mesh.hexes.len();
                for (axis, at) in [i, j, k].into_iter().enumerate() {
                    for (side, edge) in [0, n[axis] - 1].into_iter().enumerate() {
                        if at == edge {
                            let local = SIDE[axis][side];
                            faces[block.faces[local]].push((element, local));
                        }
                    }
                }
                out.mesh.hexes.push(hex.map(|i| base + i));
                out.element_part.push(part);
            }
        }
    }
    out.mesh.nodes.extend(points);
    out.faces.push(faces);
}
