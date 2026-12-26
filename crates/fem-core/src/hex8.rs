//! 8 節點六面體元素 C3D8 與 C3D8R。
//!
//! 形狀函數：N_i = (1 + ξ ξ_i)(1 + η η_i)(1 + ζ ζ_i) / 8。
//!
//! - C3D8：2×2×2 高斯積分。體積應變用元素平均值（B-bar），材料接近不可壓縮時才不會過硬。
//! - C3D8R：只在中心積分一次，使用整個元素的平均梯度。這樣有 12 種變形不產生應變（沙漏模式），
//!   所以加上 Flanagan–Belytschko 的人工剛度壓制，大小對齊 Abaqus 的 total stiffness 法，見 `Hourglass`。

use crate::{Elastic, P3, Voigt};

/// 分析使用的元素。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ElementType {
    C3D8,
    C3D8R {
        /// 沙漏剛度係數，沒有單位，等於 Abaqus 手冊的 r_F。太小會出現鋸齒狀變形，太大會過硬。
        hourglass: f64,
    },
}

impl ElementType {
    /// Abaqus/Standard 的預設值。
    pub const C3D8R: Self = Self::C3D8R { hourglass: 0.005 };
    /// 動態分析用的值：Abaqus 理論手冊在殼的章節說 Explicit 用 0.05，這裡假設實體也一樣。
    pub const C3D8R_EXPLICIT: Self = Self::C3D8R { hourglass: 0.05 };
}

/// 節點的自然座標，順序和 Abaqus 相同。
pub const CORNERS: [P3; 8] = [
    [-1.0, -1.0, -1.0], [1.0, -1.0, -1.0], [1.0, 1.0, -1.0], [-1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0], [1.0, -1.0, 1.0], [1.0, 1.0, 1.0], [-1.0, 1.0, 1.0],
];

/// 24×24，自由度順序是節點 1 的 x、y、z，節點 2 的 x、y、z……
pub type Stiffness = [[f64; 24]; 24];
/// 每個節點的 ∂N/∂x、∂N/∂y、∂N/∂z。
type Gradient = [P3; 8];

pub fn shape(p: P3) -> [f64; 8] {
    CORNERS.map(|c| (0..3).map(|a| 1.0 + p[a] * c[a]).product::<f64>() / 8.0)
}

/// ∂N/∂ξ、∂N/∂η、∂N/∂ζ。
pub fn shape_derivative(p: P3) -> Gradient {
    CORNERS.map(|c| {
        let t: P3 = std::array::from_fn(|a| 1.0 + p[a] * c[a]);
        [c[0] * t[1] * t[2] / 8.0, t[0] * c[1] * t[2] / 8.0, t[0] * t[1] * c[2] / 8.0]
    })
}

/// 八個高斯點，順序和 `CORNERS` 對應。
pub fn gauss_points() -> [P3; 8] {
    CORNERS.map(|c| c.map(|x| x / 3f64.sqrt()))
}

/// 對實際座標的梯度與 Jacobian 行列式；元素翻面或過度扭曲時沒有答案。
fn gradient(x: &[P3; 8], p: P3) -> Option<(Gradient, f64)> {
    let d = shape_derivative(p);
    // j[a][b] = ∂x_b/∂ξ_a
    let j: [P3; 3] = std::array::from_fn(|a| std::array::from_fn(|b| (0..8).map(|i| d[i][a] * x[i][b]).sum()));
    let minor = |r: [usize; 2], c: [usize; 2]| j[r[0]][c[0]] * j[r[1]][c[1]] - j[r[0]][c[1]] * j[r[1]][c[0]];
    const NEXT: [[usize; 2]; 3] = [[1, 2], [2, 0], [0, 1]];
    let det: f64 = (0..3).map(|b| j[0][b] * minor(NEXT[0], NEXT[b])).sum();
    if !(det.is_finite() && det > 0.0) {
        return None;
    }
    // inv[b][a] = ∂ξ_a/∂x_b
    let inv: [P3; 3] = std::array::from_fn(|b| std::array::from_fn(|a| minor(NEXT[a], NEXT[b]) / det));
    Some((d.map(|di| std::array::from_fn(|b| (0..3).map(|a| inv[b][a] * di[a]).sum())), det))
}

/// 三向量的混合積除以長度：正交時為 1，共面時為 0，翻面時為負。
fn corner_jacobian(x: &[P3; 8], c: usize, scaled: bool) -> f64 {
    // 每個角沿三個軸的鄰居，順序保證正常元素為正。
    const NEXT: [[usize; 3]; 8] = [[1, 3, 4], [2, 0, 5], [3, 1, 6], [0, 2, 7], [7, 5, 0], [4, 6, 1], [5, 7, 2], [6, 4, 3]];
    let [a, b, d]: [P3; 3] = NEXT[c].map(|n| std::array::from_fn(|k| x[n][k] - x[c][k]));
    let det = a[0] * (b[1] * d[2] - b[2] * d[1]) - a[1] * (b[0] * d[2] - b[2] * d[0]) + a[2] * (b[0] * d[1] - b[1] * d[0]);
    if !scaled {
        return det;
    }
    let len = |v: P3| v.iter().map(|c| c * c).sum::<f64>().sqrt();
    let size = len(a) * len(b) * len(d);
    if size > 0.0 { det / size } else { 0.0 }
}

/// 元素品質（scaled Jacobian）：1 是長方體，0 以下不能分析。
pub fn quality(x: &[P3; 8]) -> f64 {
    (0..8).map(|c| corner_jacobian(x, c, true)).fold(1.0, f64::min)
}

/// 有正負號的概略體積，節點順序相反時為負。
pub fn signed_volume(x: &[P3; 8]) -> f64 {
    (0..8).map(|c| corner_jacobian(x, c, false)).sum::<f64>() / 8.0
}

/// 某一點的應變計算方式：一般梯度，加上（C3D8 才有的）體積應變修正。
pub(crate) struct Point {
    pub(crate) grad: Gradient,
    /// 平均梯度減去該點梯度，除以 3。
    volumetric: Gradient,
    pub(crate) weight: f64,
}

impl Point {
    /// B 矩陣中第 `node` 節點的三欄。
    fn b(&self, node: usize) -> [[f64; 3]; 6] {
        let ([x, y, z], v) = (self.grad[node], self.volumetric[node]);
        [
            [x + v[0], v[1], v[2]],
            [v[0], y + v[1], v[2]],
            [v[0], v[1], z + v[2]],
            [y, x, 0.0],
            [z, 0.0, x],
            [0.0, z, y],
        ]
    }

    fn strain(&self, u: &[P3; 8]) -> Voigt {
        let mut e = [0.0; 6];
        let mut volumetric = 0.0;
        for ((&[u, v, w], [x, y, z]), m) in u.iter().zip(self.grad).zip(self.volumetric) {
            e[0] += x * u;
            e[1] += y * v;
            e[2] += z * w;
            e[3] += y * u + x * v;
            e[4] += z * u + x * w;
            e[5] += z * v + y * w;
            volumetric += m[0] * u + m[1] * v + m[2] * w;
        }
        (0..3).for_each(|a| e[a] += volumetric);
        e
    }
}

/// 沙漏剛度：第 α 種模式的大小是向量 q_i = Σ_I γ_αI u_iI，抵抗它的力是 K q，
/// K_ij = r G V (√2/6) Σ_I b_iI b_jI，b 是平均梯度，V 是體積。
///
/// 手冊給了 r = 0.005 與「G b b V q」的形式，但沒說 γ 怎麼正規化、b b 怎麼加總。√2/6 與「只用位移方向的梯度」
/// 是由手冊公布的三組數字反推的（`tests/abaqus.rs`）：單一正方體的最低自然頻率、Getting Started 與 Benchmarks 的懸臂樑。
/// 這些題目只用到沿位移方向彎曲的模式，其他模式與歪斜元素沿用同一個式子，還沒有 Abaqus 的結果可以確認。
pub(crate) struct Hourglass {
    pub(crate) gamma: [[f64; 8]; 4],
    pub(crate) stiffness: [P3; 3],
}

/// `Hourglass` 說明的 √2/6。
const HOURGLASS_SCALE: f64 = std::f64::consts::SQRT_2 / 6.0;

impl Hourglass {
    /// 各模式的大小 q。
    pub(crate) fn amplitudes(&self, u: &[P3; 8]) -> [P3; 4] {
        self.gamma.map(|g| std::array::from_fn(|a| (0..8).map(|i| g[i] * u[i][a]).sum()))
    }

    /// K q
    pub(crate) fn resist(&self, q: P3) -> P3 {
        self.stiffness.map(|row| (0..3).map(|a| row[a] * q[a]).sum())
    }
}

/// 算好的一個元素。
pub struct Hex8 {
    pub(crate) points: Vec<Point>,
    /// C3D8 沒有。
    pub(crate) hourglass: Option<Hourglass>,
    kind: ElementType,
}

impl Hex8 {
    /// 形狀不合格時回傳 `None`。
    pub fn new(kind: ElementType, x: &[P3; 8], shear: f64) -> Option<Self> {
        let at = gauss_points().map(|p| gradient(x, p));
        let mut volume = 0.0;
        let mut mean = [[0.0; 3]; 8];
        for g in &at {
            let (g, det) = g.as_ref()?;
            volume += det;
            for (m, g) in mean.iter_mut().zip(g) {
                (0..3).for_each(|a| m[a] += det * g[a]);
            }
        }
        mean.iter_mut().flatten().for_each(|m| *m /= volume);
        Some(match kind {
            ElementType::C3D8 => Self {
                points: at.into_iter().flatten().map(|(grad, weight)| Point {
                    volumetric: std::array::from_fn(|i| std::array::from_fn(|a| (mean[i][a] - grad[i][a]) / 3.0)),
                    grad,
                    weight,
                }).collect(),
                hourglass: None,
                kind,
            },
            ElementType::C3D8R { hourglass } => {
                let c = hourglass * shear * volume * HOURGLASS_SCALE;
                let stiffness = std::array::from_fn(|a| std::array::from_fn(|b| c * mean.iter().map(|g| g[a] * g[b]).sum::<f64>()));
                Self {
                    points: vec![Point { grad: mean, volumetric: [[0.0; 3]; 8], weight: volume }],
                    hourglass: Some(Hourglass { gamma: hourglass_vectors(x, &mean), stiffness }),
                    kind,
                }
            }
        })
    }

    pub fn stiffness(&self, material: &Elastic) -> Stiffness {
        let mut k = [[0.0; 24]; 24];
        for p in &self.points {
            for j in 0..8 {
                let bj = p.b(j);
                for b in 0..3 {
                    let s = material.stress(&bj.map(|row| row[b]));
                    for i in 0..8 {
                        let bi = p.b(i);
                        for a in 0..3 {
                            k[3 * i + a][3 * j + b] += p.weight * (0..6).map(|r| bi[r][a] * s[r]).sum::<f64>();
                        }
                    }
                }
            }
        }
        if let Some(h) = &self.hourglass {
            for i in 0..8 {
                for j in 0..8 {
                    let v = h.gamma.iter().map(|g| g[i] * g[j]).sum::<f64>();
                    for a in 0..3 {
                        (0..3).for_each(|b| k[3 * i + a][3 * j + b] += v * h.stiffness[a][b]);
                    }
                }
            }
        }
        k
    }

    /// 節點內力，等於剛度乘以位移，但不必組剛度矩陣。
    ///
    /// `viscosity` 是體積黏性：積分點另外承受「黏性 × 體積應變率」的均勻拉力，
    /// 應變率由節點速度 `v` 算。第二個回傳值是黏性消耗的功率。
    pub fn force(&self, material: &Elastic, u: &[P3; 8], v: &[P3; 8], viscosity: f64) -> ([P3; 8], f64) {
        let mut f = [[0.0; 3]; 8];
        let mut dissipated = 0.0;
        for p in &self.points {
            let mut s = material.stress(&p.strain(u));
            let rate: f64 = (0..8).map(|i| (0..3).map(|a| v[i][a] * (p.grad[i][a] + 3.0 * p.volumetric[i][a])).sum::<f64>()).sum();
            (0..3).for_each(|a| s[a] += viscosity * rate);
            dissipated += p.weight * viscosity * rate * rate;
            let pressure = s[0] + s[1] + s[2];
            for ((f, [x, y, z]), v) in f.iter_mut().zip(p.grad).zip(p.volumetric) {
                f[0] += p.weight * (x * s[0] + y * s[3] + z * s[4] + v[0] * pressure);
                f[1] += p.weight * (y * s[1] + x * s[3] + z * s[5] + v[1] * pressure);
                f[2] += p.weight * (z * s[2] + x * s[4] + y * s[5] + v[2] * pressure);
            }
        }
        if let Some(h) = &self.hourglass {
            for (g, q) in h.gamma.iter().zip(h.amplitudes(u)) {
                let s = h.resist(q);
                for (g, f) in g.iter().zip(&mut f) {
                    (0..3).for_each(|a| f[a] += s[a] * g);
                }
            }
        }
        (f, dissipated)
    }

    /// 各積分點的應力：C3D8 有 8 個，C3D8R 有 1 個。
    pub fn stresses(&self, material: &Elastic, u: &[P3; 8]) -> Vec<Voigt> {
        self.points.iter().map(|p| material.stress(&p.strain(u))).collect()
    }

    /// 把積分點的值外插到八個節點。
    pub fn to_nodes(&self, values: &[Voigt]) -> [Voigt; 8] {
        match self.kind {
            ElementType::C3D8R { .. } => [values[0]; 8],
            // 高斯點本身構成一個小六面體，節點在它的 √3 倍處。
            ElementType::C3D8 => CORNERS.map(|c| {
                let n = shape(c.map(|x| x * 3f64.sqrt()));
                std::array::from_fn(|r| (0..8).map(|q| n[q] * values[q][r]).sum())
            }),
        }
    }

    /// 每個節點分到的體積 ∫N dV，用來分配體積力。
    pub fn node_volumes(&self, x: &[P3; 8]) -> [f64; 8] {
        let mut out = [0.0; 8];
        for p in gauss_points() {
            // 建立元素時已確認過每個高斯點的 Jacobian 為正。
            let det = gradient(x, p).map_or(0.0, |g| g.1);
            out.iter_mut().zip(shape(p)).for_each(|(o, n)| *o += n * det);
        }
        out
    }

    pub fn volume(&self) -> f64 {
        self.points.iter().map(|p| p.weight).sum()
    }

    /// 沙漏剛度吸收的能量。佔總應變能的比例偏高時，表示網格太粗。
    pub fn hourglass_energy(&self, u: &[P3; 8]) -> f64 {
        self.hourglass.as_ref().map_or(0.0, |h| {
            h.amplitudes(u).into_iter().map(|q| 0.5 * h.resist(q).iter().zip(q).map(|(s, q)| s * q).sum::<f64>()).sum()
        })
    }
}

/// γ = h − Σ_a (h·x_a) b_a。扣掉線性部分後，等應變與剛體運動都不會引發沙漏剛度。
fn hourglass_vectors(x: &[P3; 8], mean: &Gradient) -> [[f64; 8]; 4] {
    let modes: [fn(P3) -> f64; 4] = [|c| c[1] * c[2], |c| c[0] * c[2], |c| c[0] * c[1], |c| c[0] * c[1] * c[2]];
    modes.map(|mode| {
        let h = CORNERS.map(mode);
        let hx: P3 = std::array::from_fn(|a| (0..8).map(|i| h[i] * x[i][a]).sum());
        std::array::from_fn(|i| h[i] - (0..3).map(|a| hx[a] * mean[i][a]).sum::<f64>())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const BOX: P3 = [4.0, 2.0, 1.0];

    fn element(kind: ElementType) -> Hex8 {
        Hex8::new(kind, &CORNERS.map(|c| std::array::from_fn(|a| 0.5 * BOX[a] * c[a])), 80_000.0).unwrap()
    }

    /// 長方體的 Σ b_x² 是 1/2a²，不同方向互不影響；γ 就是 ±1 的模式本身。
    #[test]
    fn hourglass_stiffness_of_a_box() {
        let el = element(ElementType::C3D8R);
        let h = el.hourglass.as_ref().unwrap();
        for a in 0..3 {
            for b in 0..3 {
                let want = if a == b { 0.005 * 80_000.0 * 8.0 * 2f64.sqrt() / 12.0 / (BOX[a] * BOX[a]) } else { 0.0 };
                assert!((h.stiffness[a][b] - want).abs() < 1e-9 * 80_000.0);
            }
        }
        let u = CORNERS.map(|c| [0.1 * c[0] * c[1], 0.0, 0.2 * c[0] * c[1] * c[2]]);
        let q = h.amplitudes(&u);
        assert!((q[2][0] - 0.8).abs() < 1e-12 && (q[3][2] - 1.6).abs() < 1e-12 && q[0] == [0.0; 3], "{q:?}");
        assert!((h.resist([1.0, 0.0, 2.0])[2] - 2.0 * h.stiffness[2][2]).abs() < 1e-9);
        let energy = 0.5 * (h.stiffness[0][0] * 0.64 + h.stiffness[2][2] * 2.56);
        assert!((el.hourglass_energy(&u) / energy - 1.0).abs() < 1e-12);
        assert_eq!(element(ElementType::C3D8).hourglass_energy(&u), 0.0);
    }

    /// 歪斜元素的等應變位移不會引發沙漏力。
    #[test]
    fn hourglass_vectors_ignore_linear_motion() {
        let x: [P3; 8] = std::array::from_fn(|i| std::array::from_fn(|a| CORNERS[i][a] + 0.2 * ((3 * i + a) as f64).sin()));
        let el = Hex8::new(ElementType::C3D8R, &x, 1.0).unwrap();
        let u = x.map(|p| [p[0] - 2.0 * p[1] + 3.0, 0.5 * p[2], p[0] + p[1] + p[2]]);
        assert!(el.hourglass.unwrap().amplitudes(&u).iter().flatten().all(|q| q.abs() < 1e-12));
    }
}
