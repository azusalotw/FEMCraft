//! 滑鼠點選：射線打到顯示網格的哪一個面。

use crate::{P3, TriMesh, cross, distance, dot, sub};

#[derive(Clone, Copy, Debug)]
pub struct Ray {
    pub origin: P3,
    pub direction: P3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub face: u32,
    pub point: P3,
    /// 以射線方向長度為單位的距離。
    pub t: f64,
}

impl TriMesh {
    /// 最靠近射線起點的面。
    pub fn pick(&self, ray: &Ray) -> Option<Hit> {
        let mut best: Option<Hit> = None;
        for (tri, &face) in self.triangles.iter().zip(&self.tri_face) {
            let [p, q, r] = tri.map(|i| self.positions[i as usize]);
            if let Some(t) = intersect(ray, p, q, r)
                && best.is_none_or(|b| t < b.t)
            {
                let point = std::array::from_fn(|i| ray.origin[i] + t * ray.direction[i]);
                best = Some(Hit { face, point, t });
            }
        }
        best
    }

    /// 某個面上最靠近 `point` 的網格點的單位法線。
    pub fn face_normal(&self, face: u32, point: P3) -> P3 {
        self.triangles.iter().zip(&self.tri_face)
            .filter(|&(_, &f)| f == face)
            .flat_map(|(t, _)| t)
            .map(|&i| i as usize)
            .min_by(|&i, &j| distance(self.positions[i], point).total_cmp(&distance(self.positions[j], point)))
            .map_or([0.0; 3], |i| self.normals[i])
    }
}

/// Möller–Trumbore 演算法。
fn intersect(ray: &Ray, p: P3, q: P3, r: P3) -> Option<f64> {
    let (e1, e2) = (sub(q, p), sub(r, p));
    let h = cross(ray.direction, e2);
    let det = dot(e1, h);
    if det == 0.0 {
        return None;
    }
    let s = sub(ray.origin, p);
    let u = dot(s, h) / det;
    let c = cross(s, e1);
    let w = dot(ray.direction, c) / det;
    let t = dot(e2, c) / det;
    let eps = 1e-12;
    (u >= -eps && w >= -eps && u + w <= 1.0 + eps && t > 0.0).then_some(t)
}

#[cfg(test)]
mod tests {
    use super::*;

    const DOWN: P3 = [0.0, 0.0, -1.0];

    /// z = 0 與 z = 1 各一個三角形，分屬第 0 面與第 1 面。
    fn layers() -> TriMesh {
        let at = |z: f64| [[0.0, 0.0, z], [2.0, 0.0, z], [0.0, 2.0, z]];
        TriMesh {
            positions: [at(0.0), at(1.0)].concat(),
            normals: vec![DOWN, DOWN, DOWN, [0.0, 0.0, 1.0], [0.6, 0.0, 0.8], [0.0, 0.6, 0.8]],
            triangles: vec![[0, 1, 2], [3, 4, 5]],
            tri_face: vec![0, 1],
            edges: Vec::new(),
        }
    }

    #[test]
    fn pick_returns_the_first_face_hit() {
        let m = layers();
        let down = m.pick(&Ray { origin: [0.5, 0.5, 5.0], direction: DOWN }).unwrap();
        assert_eq!(down, Hit { face: 1, point: [0.5, 0.5, 1.0], t: 4.0 });
        // 方向長度是 2，距離以它為單位。
        let up = m.pick(&Ray { origin: [0.5, 0.5, -4.0], direction: [0.0, 0.0, 2.0] }).unwrap();
        assert_eq!((up.face, up.t), (0, 2.0));
        assert!(m.pick(&Ray { origin: [5.0, 5.0, 5.0], direction: DOWN }).is_none());
    }

    #[test]
    fn face_normal_uses_the_nearest_node_of_that_face() {
        let m = layers();
        assert_eq!(m.face_normal(1, [1.9, 0.0, 1.0]), [0.6, 0.0, 0.8]);
        assert_eq!(m.face_normal(0, [1.9, 0.0, 1.0]), DOWN);
        assert_eq!(m.face_normal(7, [0.0; 3]), [0.0; 3], "沒有這個面");
    }

    #[test]
    fn intersect_handles_edges_and_misses() {
        let hit = |x: f64, y: f64, z: f64, direction: P3| {
            intersect(&Ray { origin: [x, y, z], direction }, [0.0; 3], [2.0, 0.0, 0.0], [0.0, 2.0, 0.0])
        };
        assert_eq!(hit(0.5, 0.5, 3.0, DOWN), Some(3.0));
        assert_eq!(hit(1.0, 0.0, 3.0, DOWN), Some(3.0), "邊上也算");
        assert_eq!(hit(1.5, 1.5, 3.0, DOWN), None, "三角形外");
        assert_eq!(hit(0.5, 0.5, -3.0, DOWN), None, "在射線後方");
        assert_eq!(hit(0.5, 0.5, 3.0, [1.0, 0.0, 0.0]), None, "平行");
    }
}
