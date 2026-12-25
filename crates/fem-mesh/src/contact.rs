//! 找出只有部分接觸的塊。這種介面兩邊的節點對不上，若不提醒，模型會在那裡悄悄裂開。

use crate::tolerance;
use fem_geom::{Face, P3, Solid, TriMesh, same_edge};

pub fn partial(solids: &[&Solid]) -> Option<(usize, usize)> {
    if solids.len() < 2 {
        return None;
    }
    let info: Vec<Option<([P3; 2], TriMesh)>> = solids.iter().map(|s| {
        let b = s.bounds().ok()?;
        Some((b, s.display_mesh(1e-3 * fem_geom::distance(b[0], b[1])).ok()?))
    }).collect();
    for p in 0..solids.len() {
        for q in p + 1..solids.len() {
            let (Some((bp, mp)), Some((bq, mq))) = (&info[p], &info[q]) else { continue };
            let tol = tolerance(solids[p]).max(tolerance(solids[q]));
            if (0..3).any(|a| bp[0][a] > bq[1][a] + tol || bq[0][a] > bp[1][a] + tol) {
                continue;
            }
            if one_way(solids[p], mp, solids[q], bq, tol) || one_way(solids[q], mq, solids[p], bp, tol) {
                return Some((p, q));
            }
        }
    }
    None
}

/// `a` 有某個面疊在 `b` 的面上，但兩個面的邊界不同。
fn one_way(a: &Solid, mesh: &TriMesh, b: &Solid, bounds: &[P3; 2], tol: f64) -> bool {
    a.faces().iter().enumerate().any(|(i, fa)| {
        let inside: Vec<P3> = a.face_samples(mesh, i, 64).into_iter()
            .filter(|p| (0..3).all(|k| p[k] >= bounds[0][k] - tol && p[k] <= bounds[1][k] + tol)).collect();
        !inside.is_empty() && b.faces().iter().enumerate().any(|(j, fb)| {
            fa.kind == fb.kind && !same_boundary(a, fa, b, fb, tol) && inside.iter().any(|p| b.face_contains(j, *p, tol))
        })
    })
}

fn same_boundary(a: &Solid, fa: &Face, b: &Solid, fb: &Face, tol: f64) -> bool {
    let ids = |f: &Face| -> Vec<usize> { f.loops.iter().flatten().map(|e| e.edge).collect() };
    let (ea, eb) = (ids(fa), ids(fb));
    ea.len() == eb.len() && ea.iter().all(|&x| eb.iter().any(|&y| same_edge(a, x, b, y, tol).is_some()))
}
