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
