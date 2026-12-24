//! 正投影的環繞相機。正投影沒有近大遠小，尺寸好比較，點選也只要一條平行射線。

use fem_geom::{P3, Ray};

#[derive(Clone, Copy, Debug)]
pub struct Camera {
    /// 繞 Z 軸的角度與仰角（弧度）。
    pub yaw: f64,
    pub pitch: f64,
    pub target: P3,
    /// 畫面高度的一半代表多少 mm。
    pub half_height: f64,
    /// 模型外接球半徑，決定深度範圍。
    radius: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Self { yaw: -0.9, pitch: 0.5, target: [0.0; 3], half_height: 100.0, radius: 100.0 }
    }
}

impl Camera {
    /// 對準外接盒，方向不變。
    pub fn fit(&mut self, [lo, hi]: [P3; 2]) {
        self.target = std::array::from_fn(|i| 0.5 * (lo[i] + hi[i]));
        let d: f64 = (0..3).map(|i| (hi[i] - lo[i]).powi(2)).sum::<f64>().sqrt();
        self.radius = (0.5 * d).max(1e-6);
        self.half_height = 1.1 * self.radius;
    }

    /// (右, 上, 朝觀看者) 三個單位向量。
    pub fn axes(&self) -> [P3; 3] {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        [[-sy, cy, 0.0], [-sp * cy, -sp * sy, cp], [cp * cy, cp * sy, sp]]
    }

    /// 滑鼠拖曳，`dx`、`dy` 以畫面高度為 1。
    pub fn orbit(&mut self, dx: f64, dy: f64) {
        self.yaw -= dx * std::f64::consts::PI;
        self.pitch = (self.pitch + dy * std::f64::consts::PI).clamp(-1.55, 1.55);
    }

    pub fn pan(&mut self, dx: f64, dy: f64) {
        let [r, u, _] = self.axes();
        let s = 2.0 * self.half_height;
        for i in 0..3 {
            self.target[i] += s * (dy * u[i] - dx * r[i]);
        }
    }

    /// `factor` 大於 1 是放大。
    pub fn zoom(&mut self, factor: f64) {
        self.half_height = (self.half_height / factor).clamp(1e-4 * self.radius, 20.0 * self.radius);
    }

    /// 世界座標到裁切座標，欄優先（WGSL 的順序）。
    pub fn view_proj(&self, aspect: f64) -> [[f32; 4]; 4] {
        let [r, u, f] = self.axes();
        let depth = self.depth();
        // 深度 0 最近、1 最遠。
        let rows = [
            r.map(|c| c / (self.half_height * aspect)),
            u.map(|c| c / self.half_height),
            f.map(|c| -0.5 * c / depth),
        ];
        let mut m = [[0.0f32; 4]; 4];
        for (i, row) in rows.iter().enumerate() {
            for j in 0..3 {
                m[j][i] = row[j] as f32;
            }
            m[3][i] = (-(0..3).map(|j| row[j] * self.target[j]).sum::<f64>() + if i == 2 { 0.5 } else { 0.0 }) as f32;
        }
        m[3][3] = 1.0;
        m
    }

    /// 畫面上一點的射線；`x`、`y` 是裁切座標（-1 到 1，y 向上）。
    pub fn ray(&self, x: f64, y: f64, aspect: f64) -> Ray {
        let [r, u, f] = self.axes();
        let h = self.half_height;
        let depth = self.depth();
        let origin = std::array::from_fn(|i| self.target[i] + x * h * aspect * r[i] + y * h * u[i] + depth * f[i]);
        Ray { origin, direction: f.map(|c| -c) }
    }

    /// 世界座標的一點在裁切座標的位置，(x, y, 深度)。
    pub fn project(&self, p: P3, aspect: f64) -> P3 {
        let m = self.view_proj(aspect);
        std::array::from_fn(|i| (0..3).map(|j| f64::from(m[j][i]) * p[j]).sum::<f64>() + f64::from(m[3][i]))
    }

    /// 目標點前後各看多深；平移後模型仍要在範圍內，所以留餘裕。
    fn depth(&self) -> f64 {
        20.0 * self.radius
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ray_passes_through_the_point_drawn_at_its_pixel() {
        let mut c = Camera::default();
        c.fit([[0.0, 0.0, 0.0], [100.0, 20.0, 10.0]]);
        c.orbit(0.13, 0.07);
        c.pan(0.05, -0.02);
        let p = [31.0, 7.0, 4.0];
        let [x, y, z] = c.project(p, 1.6);
        assert!((0.0..=1.0).contains(&z));
        let ray = c.ray(x, y, 1.6);
        let t: f64 = (0..3).map(|i| (p[i] - ray.origin[i]) * ray.direction[i]).sum();
        for i in 0..3 {
            assert!((ray.origin[i] + t * ray.direction[i] - p[i]).abs() < 1e-3);
        }
    }

    #[test]
    fn nearer_points_have_smaller_depth() {
        let c = Camera::default();
        let near = c.axes()[2].map(|v| 10.0 * v);
        assert!(c.project(near, 1.0)[2] < c.project([0.0; 3], 1.0)[2]);
    }
}
