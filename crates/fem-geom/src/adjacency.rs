//! 找出兩塊實體共用的面。切割後每一塊是獨立的實體，核心不保留「共用面」，
//! 但相鄰兩塊的節點必須對齊，所以在這裡用幾何比對找回來。

use crate::{P3, Solid, distance};

/// `a` 的第 `face_a` 面與 `b` 的第 `face_b` 面是同一個面。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SharedFace {
    pub face_a: usize,
    pub face_b: usize,
    /// 對應的邊：(a 的邊, b 的邊)。
    pub edges: Vec<(usize, usize)>,
}

/// 比對依據：種類相同，而且邊界的每一條邊都能在另一面找到重合的邊（兩端與內部取樣點都重合）。
/// 平面的邊界相同就是同一個面。曲面的邊界相同不保證面相同，所以只接受平面；平面切割產生的
/// 共用面一定是平面。
pub fn shared_faces(a: &Solid, b: &Solid, tol: f64) -> Vec<SharedFace> {
    let mut out = Vec::new();
    for (i, fa) in a.faces().iter().enumerate() {
        if fa.kind != crate::FaceKind::Plane {
            continue;
        }
        for (j, fb) in b.faces().iter().enumerate() {
            if fb.kind != fa.kind || edge_ids(fa).len() != edge_ids(fb).len() {
                continue;
            }
            if let Some(edges) = match_edges(a, &edge_ids(fa), b, &edge_ids(fb), tol) {
                out.push(SharedFace { face_a: i, face_b: j, edges });
            }
        }
    }
    out
}

fn edge_ids(f: &crate::Face) -> Vec<usize> {
    f.loops.iter().flatten().map(|e| e.edge).collect()
}

fn match_edges(a: &Solid, ea: &[usize], b: &Solid, eb: &[usize], tol: f64) -> Option<Vec<(usize, usize)>> {
    let mut free = eb.to_vec();
    let mut pairs = Vec::new();
    for &x in ea {
        let at = free.iter().position(|&y| same_edge(a, x, b, y, tol).is_some())?;
        pairs.push((x, free.swap_remove(at)));
    }
    Some(pairs)
}

/// 兩條邊重合時，回傳方向是否相同。
pub fn same_edge(a: &Solid, x: usize, b: &Solid, y: usize, tol: f64) -> Option<bool> {
    let ends = |s: &Solid, e: usize| s.edges()[e].vertices.map(|v| s.vertices()[v]);
    let ([p0, p1], [q0, q1]) = (ends(a, x), ends(b, y));
    let near = |p, q| distance(p, q) <= tol;
    // 先比端點，絕大多數的邊在這裡就排除了。
    let (same, opposite) = (near(p0, q0) && near(p1, q1), near(p0, q1) && near(p1, q0));
    if !same && !opposite {
        return None;
    }
    if a.edges()[x].straight && b.edges()[y].straight {
        return Some(same);
    }
    // 比弧長比例相同的點，因為兩邊的參數化可能不同。
    let at = [0.25, 0.5, 0.75];
    let (p, mut q) = (a.edge_points(x, &at), b.edge_points(y, &at));
    // 弧長是用折線估計的，容許值要放寬到估計誤差以上。
    let loose = tol.max(1e-5 * a.edge_length(x));
    let matches = |q: &[P3]| p.iter().zip(q).all(|(m, n)| distance(*m, *n) <= loose);
    if same && matches(&q) {
        return Some(true);
    }
    q.reverse();
    (opposite && matches(&q)).then_some(false)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{CutPlane, Cutter, FaceKind, read_step};

    /// 兩塊在 x = 1 相接；`wide` 是第二塊的寬度。
    fn pair(wide: f64) -> [Solid; 2] {
        [Solid::block([0.0; 3], [1.0; 3]).unwrap(), Solid::block([1.0, 0.0, 0.0], [3.0, wide, 1.0]).unwrap()]
    }

    fn face_at(s: &Solid, p: P3) -> usize {
        (0..s.faces().len()).find(|&f| s.face_contains(f, p, 1e-6)).unwrap()
    }

    fn edge_at(s: &Solid, p: P3) -> usize {
        (0..s.edges().len()).find(|&e| s.edge_distance(e, p).is_some_and(|d| d < 1e-6)).unwrap()
    }

    #[test]
    fn shared_faces_need_the_same_boundary() {
        let [a, b] = pair(1.0);
        let found = shared_faces(&a, &b, 1e-6);
        assert_eq!(found.len(), 1);
        assert_eq!((found[0].face_a, found[0].face_b), (face_at(&a, [1.0, 0.5, 0.5]), face_at(&b, [1.0, 0.5, 0.5])));
        assert_eq!(found[0].edges.len(), 4);
        let [a, b] = pair(2.0);
        assert!(shared_faces(&a, &b, 1e-6).is_empty(), "只有部分接觸");
    }

    /// 曲面的邊界相同不保證面相同，所以圓柱面不算。
    #[test]
    fn shared_faces_are_only_planes() {
        let shaft = read_step(include_str!("../tests/data/shaft.step")).unwrap().solids.remove(0);
        assert!(shaft.faces().iter().any(|f| f.kind == FaceKind::Cylinder));
        let found = shared_faces(&shaft, &shaft, 1e-6);
        assert!(!found.is_empty() && found.iter().all(|s| shaft.faces()[s.face_a].kind == FaceKind::Plane));
    }

    #[test]
    fn edge_ids_lists_the_boundary() {
        let [a, _] = pair(1.0);
        let mut ids = edge_ids(&a.faces()[0]);
        assert_eq!(ids.len(), 4);
        ids.sort_unstable();
        ids.dedup();
        assert!(ids.len() == 4 && ids.iter().all(|&e| a.edge_faces(e).contains(&0)));
    }

    #[test]
    fn match_edges_pairs_each_edge_once() {
        let [a, b] = pair(1.0);
        let on = |s: &Solid, p: P3| edge_ids(&s.faces()[face_at(s, p)]);
        let (ea, eb) = (on(&a, [1.0, 0.5, 0.5]), on(&b, [1.0, 0.5, 0.5]));
        let pairs = match_edges(&a, &ea, &b, &eb, 1e-6).unwrap();
        assert_eq!(pairs.iter().map(|p| p.0).collect::<Vec<_>>(), ea);
        assert!(pairs.iter().all(|&(x, y)| same_edge(&a, x, &b, y, 1e-6).is_some()));
        assert!(match_edges(&a, &ea, &b, &on(&b, [3.0, 0.5, 0.5]), 1e-6).is_none());
    }

    #[test]
    fn same_edge_reports_the_direction() {
        let [a, b] = pair(1.0);
        let (x, y) = (edge_at(&a, [1.0, 0.0, 0.5]), edge_at(&b, [1.0, 0.0, 0.5]));
        let start = |s: &Solid, e: usize| s.vertices()[s.edges()[e].vertices[0]];
        assert_eq!(same_edge(&a, x, &b, y, 1e-6), Some(distance(start(&a, x), start(&b, y)) < 1e-6));
        assert_eq!(same_edge(&a, x, &a, x, 1e-6), Some(true));
        assert_eq!(same_edge(&a, x, &b, edge_at(&b, [1.0, 1.0, 0.5]), 1e-6), None);
    }

    /// 圓切成兩半後，兩條弧的端點相同，但不是同一條邊；弦也不是弧。
    #[test]
    fn same_edge_compares_the_inside_of_curves() {
        let shaft = read_step(include_str!("../tests/data/shaft.step")).unwrap().solids.remove(0);
        let halves = shaft.split(&Cutter::Plane(CutPlane::new([0.0; 3], [1.0, 0.0, 0.0]).unwrap())).unwrap();
        let bottom = |s: &Solid, straight: bool| -> Vec<usize> {
            (0..s.edges().len()).filter(|&e| {
                s.edges()[e].straight == straight && s.edge_points(e, &[0.0, 0.5, 1.0]).iter().all(|p| p[2].abs() < 1e-9)
                    && s.edge_points(e, &[0.0, 1.0]).iter().all(|p| (p[0].hypot(p[1]) - 20.0).abs() < 1e-6)
            }).collect()
        };
        let (arcs, others) = (bottom(&halves[0], false), bottom(&halves[1], false));
        assert!(!arcs.is_empty() && !others.is_empty());
        for &x in &arcs {
            assert_eq!(same_edge(&halves[0], x, &halves[0], x, 1e-6), Some(true));
            assert!(others.iter().all(|&y| same_edge(&halves[0], x, &halves[1], y, 1e-6).is_none()));
            assert!(bottom(&halves[1], true).iter().all(|&y| same_edge(&halves[0], x, &halves[1], y, 1e-6).is_none()));
        }
    }
}
