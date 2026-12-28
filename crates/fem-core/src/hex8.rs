//! 8 節點六面體元素 C3D8 與 C3D8R。
//!
//! 形狀函數：N_i = (1 + ξ ξ_i)(1 + η η_i)(1 + ζ ζ_i) / 8。
//!
//! - C3D8：2×2×2 高斯積分。體積應變用元素平均值（B-bar），材料接近不可壓縮時才不會過硬。
//! - C3D8R：只在中心積分一次，使用整個元素的平均梯度。這樣有 12 種變形不產生應變（沙漏模式），
//!   所以加上 Flanagan–Belytschko 的人工剛度壓制，大小對齊 Abaqus 的 total stiffness 法，見 `Hourglass`。

use crate::{Elastic, P3, Voigt};
use serde::{Deserialize, Serialize};

/// 分析使用的元素。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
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

    /// 不是長方體的元素。
    const X: [P3; 8] = [[0.0, 0.0, 0.0], [1.1, 0.1, 0.0], [1.0, 1.2, 0.1], [-0.1, 0.9, 0.0], [0.0, 0.1, 1.0], [1.0, 0.0, 1.1], [1.2, 1.0, 0.9], [0.0, 1.0, 1.0]];
    const KINDS: [ElementType; 2] = [ElementType::C3D8, ElementType::C3D8R];

    fn material() -> Elastic {
        Elastic::new(200.0, 0.25).unwrap()
    }

    fn element(kind: ElementType) -> Hex8 {
        Hex8::new(kind, &X, material().shear()).unwrap()
    }

    /// 2×3×4 的長方體。
    fn brick() -> [P3; 8] {
        CORNERS.map(|c| [c[0] + 1.0, 1.5 * (c[1] + 1.0), 2.0 * (c[2] + 1.0)])
    }

    fn wiggle() -> [P3; 8] {
        std::array::from_fn(|i| std::array::from_fn(|a| ((3 * i + a) as f64 * 1.7 + 0.4).sin()))
    }

    /// 位移 u = 梯度 · x，應變處處相同。
    fn linear(x: &[P3; 8]) -> ([P3; 8], Voigt) {
        const G: [P3; 3] = [[0.01, 0.02, -0.01], [0.03, -0.02, 0.04], [0.02, 0.01, 0.03]];
        let u = x.map(|p| G.map(|row| (0..3).map(|a| row[a] * p[a]).sum()));
        (u, [G[0][0], G[1][1], G[2][2], G[0][1] + G[1][0], G[0][2] + G[2][0], G[1][2] + G[2][1]])
    }

    fn close(got: &[f64], want: &[f64], tol: f64) {
        assert_eq!(got.len(), want.len());
        for (g, w) in got.iter().zip(want) {
            assert!((g - w).abs() <= tol, "得到 {got:?}，應為 {want:?}");
        }
    }

    #[test]
    fn shape_is_one_at_its_own_node_and_sums_to_one() {
        for (i, c) in CORNERS.into_iter().enumerate() {
            close(&shape(c), &std::array::from_fn::<_, 8, _>(|j| f64::from(i == j)), 1e-15);
        }
        assert!((shape([0.3, -0.7, 0.2]).iter().sum::<f64>() - 1.0).abs() < 1e-15);
    }

    #[test]
    fn shape_derivative_matches_finite_differences() {
        let p = [0.3, -0.7, 0.2];
        for a in 0..3 {
            let at = |d: f64| {
                let mut p = p;
                p[a] += d;
                shape(p)
            };
            let (plus, minus) = (at(1e-5), at(-1e-5));
            for (i, d) in shape_derivative(p).iter().enumerate() {
                assert!((d[a] - (plus[i] - minus[i]) / 2e-5).abs() < 1e-9);
            }
        }
    }

    /// 2×2×2 高斯積分在每個方向要能精確積分三次式。
    #[test]
    fn gauss_points_integrate_cubics() {
        for a in 0..3 {
            let sum = |power: i32| gauss_points().iter().map(|p| p[a].powi(power)).sum::<f64>();
            close(&[sum(0), sum(1), sum(2), sum(3)], &[8.0, 0.0, 8.0 / 3.0, 0.0], 1e-14);
        }
    }

    #[test]
    fn gradient_recovers_a_linear_field() {
        let (d, det) = gradient(&brick(), [0.2, -0.4, 0.6]).unwrap();
        assert!((det - 1.0 * 1.5 * 2.0).abs() < 1e-12);
        assert!((d[0][0] + shape_derivative([0.2, -0.4, 0.6])[0][0].abs()).abs() < 1e-12, "x 方向半長是 1");
        let (d, _) = gradient(&X, [0.2, -0.4, 0.6]).unwrap();
        for a in 0..3 {
            for b in 0..3 {
                let got: f64 = (0..8).map(|i| X[i][a] * d[i][b]).sum();
                assert!((got - f64::from(a == b)).abs() < 1e-12);
            }
        }
        let mut turned = X;
        turned.rotate_left(4);
        assert!(gradient(&turned, [0.0; 3]).is_none(), "翻面的元素沒有答案");
    }

    #[test]
    fn corner_jacobian_is_the_edge_triple_product() {
        for c in 0..8 {
            assert!((corner_jacobian(&brick(), c, false) - 24.0).abs() < 1e-12);
            assert!((corner_jacobian(&brick(), c, true) - 1.0).abs() < 1e-12);
        }
        // 邊長為 0 時不能除以 0。
        assert_eq!(corner_jacobian(&[[0.0; 3]; 8], 0, true), 0.0);
    }

    #[test]
    fn quality_drops_with_distortion() {
        assert!((quality(&brick()) - 1.0).abs() < 1e-12);
        let q = quality(&X);
        assert!(q > 0.0 && q < 1.0);
        let mut flat = brick();
        flat[4] = [0.0, 0.0, -1.0];
        assert!(quality(&flat) < 0.0, "有一個角翻面");
    }

    #[test]
    fn signed_volume_tells_the_node_order() {
        assert!((signed_volume(&brick()) - 24.0).abs() < 1e-12);
        let mut turned = brick();
        turned.rotate_left(4);
        assert!((signed_volume(&turned) + 24.0).abs() < 1e-12);
    }

    #[test]
    fn point_b_matrix_agrees_with_strain() {
        let u = wiggle();
        for kind in KINDS {
            for p in &element(kind).points {
                let mut e = [0.0; 6];
                for (i, u) in u.iter().enumerate() {
                    let b = p.b(i);
                    (0..6).for_each(|r| e[r] += (0..3).map(|a| b[r][a] * u[a]).sum::<f64>());
                }
                close(&p.strain(&u), &e, 1e-12);
            }
        }
    }

    #[test]
    fn point_strain_is_exact_for_linear_displacement() {
        let (u, want) = linear(&X);
        for kind in KINDS {
            element(kind).points.iter().for_each(|p| close(&p.strain(&u), &want, 1e-14));
        }
    }

    #[test]
    fn new_picks_the_integration_rule_and_refuses_bad_shapes() {
        let (full, reduced) = (element(ElementType::C3D8), element(ElementType::C3D8R));
        assert_eq!((full.points.len(), full.hourglass.is_none()), (8, true));
        assert_eq!((reduced.points.len(), reduced.hourglass.is_some()), (1, true));
        let mut turned = X;
        turned.rotate_left(4);
        assert!(KINDS.iter().all(|&k| Hex8::new(k, &turned, 1.0).is_none()));
    }

    #[test]
    fn stiffness_is_symmetric_and_gives_the_same_force() {
        let u = wiggle();
        for kind in KINDS {
            let el = element(kind);
            let k = el.stiffness(&material());
            let (f, _) = el.force(&material(), &u, &[[0.0; 3]; 8], 0.0);
            for r in 0..24 {
                assert!((0..24).all(|c| (k[r][c] - k[c][r]).abs() < 1e-10));
                let ku: f64 = (0..24).map(|c| k[r][c] * u[c / 3][c % 3]).sum();
                assert!((ku - f[r / 3][r % 3]).abs() < 1e-10, "{kind:?}");
            }
        }
    }

    /// 均勻膨脹時，體積黏性是均勻的拉力，消耗的功率是 黏性 × 體積應變率² × 體積。
    #[test]
    fn force_includes_bulk_viscosity() {
        let v = X.map(|p| p.map(|c| 0.1 * c));
        for kind in KINDS {
            let el = element(kind);
            let (f, power) = el.force(&material(), &[[0.0; 3]; 8], &v, 2.0);
            assert!((power - 2.0 * 0.3 * 0.3 * el.volume()).abs() < 1e-12);
            let work: f64 = f.iter().flatten().zip(v.iter().flatten()).map(|(f, v)| f * v).sum();
            assert!((work - power).abs() < 1e-12);
            assert!(f.iter().all(|f| f.iter().any(|c| c.abs() > 1e-3)));
        }
    }

    #[test]
    fn stresses_are_uniform_for_linear_displacement() {
        let (u, strain) = linear(&X);
        for (kind, count) in KINDS.into_iter().zip([8, 1]) {
            let s = element(kind).stresses(&material(), &u);
            assert_eq!(s.len(), count);
            s.iter().for_each(|s| close(s, &material().stress(&strain), 1e-11));
        }
    }

    #[test]
    fn to_nodes_extrapolates_linearly() {
        let field = |p: P3| [p[0], 2.0 * p[1], 3.0 * p[2], 1.0, p[0] - p[1], 0.0];
        let nodes = element(ElementType::C3D8).to_nodes(&gauss_points().map(field));
        nodes.iter().zip(CORNERS).for_each(|(n, c)| close(n, &field(c), 1e-13));
        // C3D8R 只有一個值，每個節點都一樣。
        assert_eq!(element(ElementType::C3D8R).to_nodes(&[[7.0; 6]]), [[7.0; 6]; 8]);
    }

    #[test]
    fn node_volumes_share_the_element_volume() {
        let el = Hex8::new(ElementType::C3D8R, &brick(), 1.0).unwrap();
        close(&el.node_volumes(&brick()), &[3.0; 8], 1e-12);
        let el = element(ElementType::C3D8);
        assert!((el.node_volumes(&X).iter().sum::<f64>() - el.volume()).abs() < 1e-12);
    }

    #[test]
    fn volume_of_a_brick() {
        for kind in KINDS {
            assert!((Hex8::new(kind, &brick(), 1.0).unwrap().volume() - 24.0).abs() < 1e-12);
        }
    }

    #[test]
    fn hourglass_energy_ignores_uniform_strain() {
        let el = element(ElementType::C3D8R);
        assert!(el.hourglass_energy(&linear(&X).0).abs() < 1e-20);
        // 沙漏能量加上中心點的應變能，等於節點力作的功的一半。
        let u = wiggle();
        let (f, _) = el.force(&material(), &u, &[[0.0; 3]; 8], 0.0);
        let total: f64 = 0.5 * f.iter().flatten().zip(u.iter().flatten()).map(|(f, u)| f * u).sum::<f64>();
        let strain = el.points[0].strain(&u);
        let centre: f64 = 0.5 * el.volume() * strain.iter().zip(material().stress(&strain)).map(|(e, s)| e * s).sum::<f64>();
        assert!(el.hourglass_energy(&u) > 0.0);
        assert!((el.hourglass_energy(&u) + centre - total).abs() < 1e-10 * total);
        assert_eq!(element(ElementType::C3D8).hourglass_energy(&u), 0.0);
    }

    #[test]
    fn hourglass_vectors_are_orthogonal_to_linear_fields() {
        let el = element(ElementType::C3D8R);
        for g in hourglass_vectors(&X, &el.points[0].grad) {
            assert!(g.iter().sum::<f64>().abs() < 1e-14, "平移");
            for a in 0..3 {
                assert!((0..8).map(|i| g[i] * X[i][a]).sum::<f64>().abs() < 1e-14, "線性變形");
            }
            assert!(g.iter().any(|v| v.abs() > 0.1));
        }
    }

    const BOX: P3 = [4.0, 2.0, 1.0];

    fn boxed(kind: ElementType) -> Hex8 {
        Hex8::new(kind, &CORNERS.map(|c| std::array::from_fn(|a| 0.5 * BOX[a] * c[a])), 80_000.0).unwrap()
    }

    /// 長方體的 Σ b_x² 是 1/2a²，不同方向互不影響；γ 就是 ±1 的模式本身。
    #[test]
    fn hourglass_stiffness_of_a_box() {
        let el = boxed(ElementType::C3D8R);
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
        assert_eq!(boxed(ElementType::C3D8).hourglass_energy(&u), 0.0);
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
