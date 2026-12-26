//! 切面網格時需要知道的幾何。實體的面和抽出來的中面都用同一套切法。

use crate::tolerance;
use fem_geom::{FaceKind, P3, Solid, same_edge};

pub trait Body {
    fn edge_count(&self) -> usize;
    fn edge_ends(&self, edge: usize) -> [P3; 2];
    fn edge_length(&self, edge: usize) -> f64;
    /// 邊上的點，`at` 是弧長比例。
    fn edge_points(&self, edge: usize, at: &[f64]) -> Vec<P3>;
    /// 點在邊上的弧長比例；離邊超過 `tol` 時沒有答案。
    fn edge_fraction(&self, edge: usize, point: P3, tol: f64) -> Option<f64>;
    /// 和另一個物體的邊重合時，回傳方向是否相同。
    fn same_edge(&self, edge: usize, other: &Self, its: usize, tol: f64) -> Option<bool>;
    /// 判斷兩個點是同一點的距離。
    fn tolerance(&self) -> f64;
    /// 曲面要把內部的點投影回去；平面沒有。
    fn curved(&self, face: usize) -> Option<(&Solid, usize)>;
}

impl Body for Solid {
    fn edge_count(&self) -> usize {
        self.edges().len()
    }

    fn edge_ends(&self, edge: usize) -> [P3; 2] {
        self.edges()[edge].vertices.map(|v| self.vertices()[v])
    }

    fn edge_length(&self, edge: usize) -> f64 {
        self.edge_length(edge)
    }

    fn edge_points(&self, edge: usize, at: &[f64]) -> Vec<P3> {
        self.edge_points(edge, at)
    }

    fn edge_fraction(&self, edge: usize, point: P3, tol: f64) -> Option<f64> {
        self.edge_fraction(edge, point, tol)
    }

    fn same_edge(&self, edge: usize, other: &Self, its: usize, tol: f64) -> Option<bool> {
        same_edge(self, edge, other, its, tol)
    }

    fn tolerance(&self) -> f64 {
        tolerance(self)
    }

    fn curved(&self, face: usize) -> Option<(&Solid, usize)> {
        (self.faces()[face].kind != FaceKind::Plane).then_some((self, face))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{brick, edge_at, face_at, quarter};

    /// 介面要和實體自己的方法給出一樣的答案。
    #[test]
    fn a_solid_answers_through_the_trait() {
        let b = brick();
        let e = edge_at(&b, [2.0, 0.0, 0.0]);
        let body: &dyn Fn() -> (usize, f64, f64) = &|| (Body::edge_count(&b), Body::edge_length(&b, e), Body::tolerance(&b));
        assert_eq!(body(), (12, 4.0, tolerance(&b)));
        let ends = Body::edge_ends(&b, e);
        assert_eq!(Body::edge_points(&b, e, &[0.0, 1.0]), ends);
        assert_eq!(Body::edge_fraction(&b, e, ends[1], 1e-6), Some(1.0));
        assert_eq!(Body::edge_fraction(&b, e, [2.0, 1.0, 0.0], 1e-6), None);
        assert_eq!((Body::same_edge(&b, e, &b, e, 1e-6), Body::same_edge(&b, e, &b, (e + 1) % 12, 1e-6)), (Some(true), None));
    }

    #[test]
    fn curved_names_only_curved_faces() {
        assert!((0..6).all(|f| Body::curved(&brick(), f).is_none()));
        let q = quarter();
        let c = 20.0 * 0.5f64.sqrt();
        let [lo, hi] = q.bounds().unwrap();
        let wall = face_at(&q, [c * (lo[0] + hi[0]).signum(), c * (lo[1] + hi[1]).signum(), 30.0]);
        assert_eq!(Body::curved(&q, wall).map(|c| c.1), Some(wall));
    }
}
