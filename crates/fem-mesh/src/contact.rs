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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{brick, face_at};

    /// 貼在 `brick` 右端、寬 `wide` 的塊。
    fn next(x: f64, wide: f64) -> Solid {
        Solid::block([x, 0.0, 0.0], [x + 1.0, wide, 1.0]).unwrap()
    }

    #[test]
    fn partial_finds_the_pair_that_does_not_match() {
        let (b, full, half, apart) = (brick(), next(4.0, 2.0), next(4.0, 1.0), next(4.5, 1.0));
        assert_eq!(partial(&[&b]), None);
        assert_eq!(partial(&[&b, &full]), None);
        assert_eq!(partial(&[&b, &apart]), None);
        assert_eq!(partial(&[&next(9.0, 1.0), &b, &half]), Some((1, 2)));
        assert_eq!(partial(&[&half, &b]), Some((0, 1)), "順序不影響");
    }

    #[test]
    fn one_way_needs_a_face_lying_on_another() {
        let b = brick();
        let run = |other: &Solid| one_way(other, &other.display_mesh(0.01).unwrap(), &b, &b.bounds().unwrap(), 1e-6);
        assert!(run(&next(4.0, 1.0)));
        assert!(!run(&next(4.0, 2.0)), "邊界相同就接得起來");
        assert!(!run(&next(4.5, 1.0)));
    }

    #[test]
    fn same_boundary_compares_all_edges() {
        let b = brick();
        let run = |other: &Solid| {
            let (fa, fb) = (face_at(&b, [4.0, 0.5, 0.5]), face_at(other, [4.0, 0.5, 0.5]));
            same_boundary(&b, &b.faces()[fa], other, &other.faces()[fb], 1e-6)
        };
        assert!(run(&next(4.0, 2.0)));
        assert!(!run(&next(4.0, 1.0)));
    }
}
