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
