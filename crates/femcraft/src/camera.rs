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

/// 標準視角。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Standard {
    /// 一開始的斜視角度。
    Free,
    /// 從 -Y 往 +Y 看。
    Front,
    /// 從上往下看。
    Top,
    /// 從 +X 往 -X 看。
    Right,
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

    /// 換到標準的方向，位置與大小不變。
    pub fn look(&mut self, from: Standard) {
        use std::f64::consts::FRAC_PI_2;
        (self.yaw, self.pitch) = match from {
            Standard::Free => (Self::default().yaw, Self::default().pitch),
            Standard::Front => (-FRAC_PI_2, 0.0),
            Standard::Top => (-FRAC_PI_2, FRAC_PI_2),
            Standard::Right => (0.0, 0.0),
        };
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

    #[test]
    fn look_faces_the_model_and_keeps_the_place() {
        let mut c = Camera::default();
        (c.target, c.half_height) = ([1.0, 2.0, 3.0], 7.0);
        for (from, right, up) in [
            (Standard::Front, [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            (Standard::Top, [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            (Standard::Right, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        ] {
            c.look(from);
            close(c.axes()[0], right);
            close(c.axes()[1], up);
        }
        c.look(Standard::Free);
        assert_eq!((c.yaw, c.pitch), (Camera::default().yaw, Camera::default().pitch));
        assert_eq!((c.target, c.half_height), ([1.0, 2.0, 3.0], 7.0));
    }

    fn close(got: P3, want: P3) {
        assert!((0..3).all(|i| (got[i] - want[i]).abs() < 1e-9), "得到 {got:?}，應為 {want:?}");
    }

    #[test]
    fn fit_centres_the_box_and_keeps_the_direction() {
        let mut c = Camera { yaw: 0.3, ..Camera::default() };
        c.fit([[0.0, 0.0, 0.0], [6.0, 8.0, 0.0]]);
        assert_eq!((c.target, c.yaw, c.radius), ([3.0, 4.0, 0.0], 0.3, 5.0));
        assert!((c.half_height - 5.5).abs() < 1e-12);
        c.fit([[1.0; 3]; 2]);
        assert!(c.half_height > 0.0, "大小是 0 也不能除以 0");
    }

    #[test]
    fn axes_are_a_right_handed_frame() {
        let [r, u, f] = Camera { yaw: 0.7, pitch: -0.4, ..Camera::default() }.axes();
        close([r[1] * u[2] - r[2] * u[1], r[2] * u[0] - r[0] * u[2], r[0] * u[1] - r[1] * u[0]], f);
        assert_eq!(r[2], 0.0, "水平線保持水平");
        // 從 -Y 方向平視時，右邊是 +X、上面是 +Z。
        let [r, u, f] = Camera { yaw: -std::f64::consts::FRAC_PI_2, pitch: 0.0, ..Camera::default() }.axes();
        close(r, [1.0, 0.0, 0.0]);
        close(u, [0.0, 0.0, 1.0]);
        close(f, [0.0, -1.0, 0.0]);
    }

    #[test]
    fn orbit_turns_half_a_circle_per_height_and_stops_at_the_poles() {
        let mut c = Camera { yaw: 0.0, pitch: 0.0, ..Camera::default() };
        c.orbit(1.0, 0.1);
        assert!((c.yaw + std::f64::consts::PI).abs() < 1e-12 && (c.pitch - 0.1 * std::f64::consts::PI).abs() < 1e-12);
        c.orbit(0.0, 9.0);
        assert_eq!(c.pitch, 1.55);
        c.orbit(0.0, -9.0);
        assert_eq!(c.pitch, -1.55);
    }

    /// 平移時，抓住的點要跟著滑鼠走。
    #[test]
    fn pan_follows_the_mouse() {
        let mut c = Camera::default();
        let before = c.project([5.0, 6.0, 7.0], 1.0);
        c.pan(0.1, 0.2);
        let after = c.project([5.0, 6.0, 7.0], 1.0);
        // 裁切座標的高度是 2，y 向上。
        assert!((after[0] - before[0] - 0.2).abs() < 1e-6 && (after[1] - before[1] + 0.4).abs() < 1e-6);
    }

    #[test]
    fn zoom_is_limited() {
        let mut c = Camera::default();
        c.zoom(2.0);
        assert_eq!(c.half_height, 50.0);
        c.zoom(1e9);
        assert!((c.half_height - 0.01).abs() < 1e-12);
        c.zoom(1e-12);
        assert_eq!(c.half_height, 2000.0);
    }

    #[test]
    fn view_proj_maps_the_screen_edges() {
        let c = Camera { target: [1.0, 2.0, 3.0], ..Camera::default() };
        let [r, u, _] = c.axes();
        // 寬高比 2：畫面右上角在目標右方 200、上方 100。
        let corner: P3 = std::array::from_fn(|i| c.target[i] + 200.0 * r[i] + 100.0 * u[i]);
        let m = c.view_proj(2.0);
        let clip: [f32; 4] = std::array::from_fn(|i| (0..3).map(|j| m[j][i] * corner[j] as f32).sum::<f32>() + m[3][i]);
        for (got, want) in clip.into_iter().zip([1.0, 1.0, 0.5, 1.0]) {
            assert!((got - want).abs() < 1e-5, "{clip:?}");
        }
    }

    #[test]
    fn depth_leaves_room_around_the_model() {
        let mut c = Camera::default();
        assert_eq!(c.depth(), 2000.0);
        c.zoom(4.0);
        assert_eq!(c.depth(), 2000.0, "和縮放無關");
    }
}
