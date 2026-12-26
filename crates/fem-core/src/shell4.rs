//! 4 節點減積分殼元素 S4R，每個節點 3 個位移加 3 個轉角。
//!
//! 形狀函數：N_i = (1 + ξ ξ_i)(1 + η η_i) / 4，位移與轉角都用它內插（Reissner–Mindlin 理論，
//! 薄殼與中等厚度的殼都能用）。
//!
//! - 只在元素中心積分一次；厚度方向在線彈性下直接積分，不需要取點。
//! - 橫向剪應變取各邊中點的值再內插（MITC4），薄板才不會過硬。
//! - 一點積分看不到的變形分三種處理，做法和係數對齊 Abaqus 的 S4R：
//!   - 位移和轉角的沙漏模式用很小的人工剛度壓制（手冊的 0.005 G 與 0.00375 G）。
//!   - 橫向剪應變的「蝴蝶」模式用真實剛度，「麥田圈」模式用很小的剛度（手冊只說一強一弱）。
//!   - 薄殼的橫向剪力剛度乘上 1/(1 + 0.25e-4 A/t²)。
//! - 繞法線的轉角（drilling）沒有自己的應變：平均值綁在面內的實際轉動上，彎矩才能在方向不同的
//!   相鄰元素之間傳遞；四個節點之間的差異只用很小的剛度抵抗。
//! - 四個節點不共面時，先投影到平均平面計算，節點與投影點之間視為剛性連接。
//!
//! 手冊沒給的係數（沙漏模式的正規化、麥田圈、繞法線轉角）是用手冊公布的標準題結果定出來的，見 `tests/abaqus.rs`。

use crate::{Elastic, P3};

/// 位移的沙漏剛度係數，等於 Abaqus 手冊的 r_F（Abaqus/Standard 的預設值）。
pub const HOURGLASS: f64 = 0.005;
/// 轉角與位移的沙漏剛度係數的比例，手冊的 0.00375 / 0.005。
const BENDING: f64 = 0.75;
/// γ 的正規化：位移是 (1/4)²，由手冊的 CPS4R 懸臂樑定出，每一位數都相同；轉角是 (1/2)²，由斜板定出。
const NORMAL: [f64; 2] = [1.0 / 16.0, 1.0 / 4.0];
/// 麥田圈模式的剛度佔真實剛度的比例。
const CROP_CIRCLE: f64 = 0.005;
/// 繞法線轉角的剛度，相對於 G·厚度·面積：平均值、沙漏模式、節點之間的其他差異。
/// 最後一項只是讓方程式解得出來。
const DRILLING: [f64; 3] = [0.1, 0.01, 1e-4];
/// 沙漏模式的形狀。
const PATTERN: [f64; 4] = [1.0, -1.0, 1.0, -1.0];
/// 橫向剪力修正係數。
const SHEAR_FACTOR: f64 = 5.0 / 6.0;

/// 節點的自然座標，順序和 Abaqus 相同；從正面（SPOS）看是逆時針。
const CORNERS: [[f64; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];

/// 殼的截面。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    pub thickness: f64,
    /// 中面離網格所在的面多遠，以厚度為單位，沿法線為正（和 Abaqus 的 offset 正負相反）。
    /// 0 表示網格就是中面；-0.5 表示網格是正面（SPOS）的表面。
    pub middle: f64,
}

/// 依序是中面應變 11、22、12，曲率 11、22、12，橫向剪應變 13、23，對 24 個自由度的係數。
type Strain = [[f64; 24]; 8];
/// 一個被抵抗的變形量對 24 個自由度的係數。
type Row = [f64; 24];
/// 自由度順序是節點 1 的 ux、uy、uz、θx、θy、θz，節點 2……
pub type Stiffness = [[f64; 24]; 24];

/// 元素的局部座標系。
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    /// 局部 1、2 方向與法線。1 是全域 X 在面上的投影；X 幾乎垂直於面時改用 Z（和 Abaqus 相同）。
    pub axes: [P3; 3],
    /// 節點在局部座標的面內位置。
    flat: [[f64; 2]; 4],
    /// 節點離平均平面的高度。
    height: [f64; 4],
}

fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: P3, b: P3) -> P3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn unit(a: P3) -> Option<P3> {
    let len = dot(a, a).sqrt();
    (len.is_finite() && len > 0.0).then(|| a.map(|c| c / len))
}

fn sub(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] - b[i])
}

impl Frame {
    fn new(x: &[P3; 4]) -> Option<Self> {
        let n = unit(cross(sub(x[2], x[0]), sub(x[3], x[1])))?;
        let along = |a: P3| -> P3 { std::array::from_fn(|i| a[i] - dot(a, n) * n[i]) };
        // 0.1 度以內算垂直。
        let e1 = if n[0].abs() < 0.1f64.to_radians().cos() { along([1.0, 0.0, 0.0]) } else { along([0.0, 0.0, 1.0]) };
        let e1 = unit(e1)?;
        let e2 = cross(n, e1);
        let centre: P3 = std::array::from_fn(|a| x.iter().map(|p| p[a]).sum::<f64>() / 4.0);
        let local = x.map(|p| sub(p, centre));
        Some(Self { axes: [e1, e2, n], flat: local.map(|p| [dot(p, e1), dot(p, e2)]), height: local.map(|p| dot(p, n)) })
    }

    /// 把局部自由度的係數（每個節點 6 個）換成全域自由度的係數。
    fn global(&self, local: &[[f64; 6]; 4]) -> [f64; 24] {
        let mut out = [0.0; 24];
        for (i, c) in local.iter().enumerate() {
            // 剛性連接：投影點的位移是 (u - hθy, v + hθx)。
            let h = self.height[i];
            let turn = [c[3] + h * c[1], c[4] - h * c[0], c[5]];
            for a in 0..3 {
                for (k, axis) in self.axes.iter().enumerate() {
                    out[6 * i + a] += c[k] * axis[a];
                    out[6 * i + 3 + a] += turn[k] * axis[a];
                }
            }
        }
        out
    }

    /// ∂(x, y)/∂(ξ, η)，`j[a][b]` = ∂x_b/∂ξ_a。
    fn jacobian(&self, p: [f64; 2]) -> [[f64; 2]; 2] {
        let d = shape_derivative(p);
        std::array::from_fn(|a| std::array::from_fn(|b| (0..4).map(|i| d[i][a] * self.flat[i][b]).sum()))
    }

    /// 元素中心的梯度 ∂N/∂x、∂N/∂y，自然座標對位置的微分（`inv[b][a]` = ∂ξ_a/∂x_b），與 Jacobian 行列式。
    fn gradient(&self) -> Option<([[f64; 2]; 4], [[f64; 2]; 2], f64)> {
        let j = self.jacobian([0.0; 2]);
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if !(det.is_finite() && det > 0.0) {
            return None;
        }
        let inv = [[j[1][1] / det, -j[0][1] / det], [-j[1][0] / det, j[0][0] / det]];
        let g = shape_derivative([0.0; 2]).map(|d| [0, 1].map(|b| inv[b][0] * d[0] + inv[b][1] * d[1]));
        Some((g, inv, det))
    }

    /// 自然座標的橫向剪應變：沿 ξ 的取 η = ±1 兩邊中點，沿 η 的取 ξ = ±1 兩邊中點。
    /// 回傳 `[沿哪個方向][平均、兩邊差的一半]`。
    fn shears(&self) -> [[[[f64; 6]; 4]; 2]; 2] {
        std::array::from_fn(|a| {
            let mut out = [[[0.0; 6]; 4]; 2];
            for side in [-1.0, 1.0] {
                let mut at = [0.0; 2];
                at[1 - a] = side;
                let (n, dn, t) = (shape(at), shape_derivative(at), self.jacobian(at)[a]);
                for i in 0..4 {
                    for (row, v) in [(2, dn[i][a]), (3, -n[i] * t[1]), (4, n[i] * t[0])] {
                        out[0][i][row] += 0.5 * v;
                        out[1][i][row] += 0.5 * side * v;
                    }
                }
            }
            out
        })
    }

    /// 中心的應變係數。面內位移是 u + zθy、v - zθx。
    fn strain(&self, g: &[[f64; 2]; 4], inv: &[[f64; 2]; 2], shears: &[[[[f64; 6]; 4]; 2]; 2]) -> Strain {
        let mut rows = [[[0.0; 6]; 4]; 8];
        for (i, &[x, y]) in g.iter().enumerate() {
            (rows[0][i][0], rows[1][i][1], rows[2][i][0], rows[2][i][1]) = (x, y, y, x);
            (rows[3][i][4], rows[4][i][3], rows[5][i][4], rows[5][i][3]) = (x, -y, y, -x);
            for b in 0..2 {
                rows[6 + b][i] = std::array::from_fn(|d| (0..2).map(|a| inv[b][a] * shears[a][0][i][d]).sum());
            }
        }
        rows.map(|r| self.global(&r))
    }

    /// 沙漏模式：中面位移 u、v，再來是轉角 θx、θy。`middle` 是中面到網格的距離。
    fn hourglass(&self, g: &[[f64; 2]; 4], middle: f64) -> [Row; 4] {
        // 扣掉線性部分，等應變與等曲率才不受影響。
        let along: [f64; 2] = std::array::from_fn(|b| (0..4).map(|i| PATTERN[i] * self.flat[i][b]).sum());
        let gamma: [f64; 4] = std::array::from_fn(|i| PATTERN[i] - along[0] * g[i][0] - along[1] * g[i][1]);
        [[(0, 1.0), (4, middle)], [(1, 1.0), (3, -middle)], [(3, 1.0), (3, 0.0)], [(4, 1.0), (4, 0.0)]].map(|parts| {
            self.global(&gamma.map(|c| {
                let mut row = [0.0; 6];
                parts.iter().for_each(|&(d, v)| row[d] += c * v);
                row
            }))
        })
    }

    /// 繞法線轉角的係數：第一列是平均值減去元素中心的面內轉動 ½(∂v/∂x - ∂u/∂y)，
    /// 第二列是沙漏模式，其餘是各節點減去平均值。
    fn drilling(&self, g: &[[f64; 2]; 4]) -> [Row; 6] {
        let mut rows = [[[0.0; 6]; 4]; 6];
        for (i, &[x, y]) in g.iter().enumerate() {
            (rows[0][i][0], rows[0][i][1], rows[0][i][5]) = (0.5 * y, -0.5 * x, 0.25);
            rows[1][i][5] = 0.25 * PATTERN[i];
            for node in 0..4 {
                rows[2 + node][i][5] = if node == i { 0.75 } else { -0.25 };
            }
        }
        rows.map(|r| self.global(&r))
    }
}

pub fn shape(p: [f64; 2]) -> [f64; 4] {
    CORNERS.map(|c| (1.0 + p[0] * c[0]) * (1.0 + p[1] * c[1]) / 4.0)
}

/// ∂N/∂ξ、∂N/∂η。
pub fn shape_derivative(p: [f64; 2]) -> [[f64; 2]; 4] {
    CORNERS.map(|c| [c[0] * (1.0 + p[1] * c[1]) / 4.0, (1.0 + p[0] * c[0]) * c[1] / 4.0])
}

/// 元素品質（scaled Jacobian）：1 是長方形，0 以下不能分析。
pub fn quality(x: &[P3; 4]) -> f64 {
    let Some(n) = unit(cross(sub(x[2], x[0]), sub(x[3], x[1]))) else { return 0.0 };
    (0..4).map(|i| {
        let (a, b) = (sub(x[(i + 1) % 4], x[i]), sub(x[(i + 3) % 4], x[i]));
        let size = (dot(a, a) * dot(b, b)).sqrt();
        if size > 0.0 { dot(cross(a, b), n) / size } else { 0.0 }
    }).fold(1.0, f64::min)
}

/// 算好的一個元素。
pub struct Shell4 {
    pub frame: Frame,
    section: Section,
    area: f64,
    centre: Strain,
    /// 橫向剪力剛度的折減，避免薄殼過硬。
    thin: f64,
    /// 蝴蝶模式，以及除以剪力模數的剛度。
    butterfly: (Row, f64),
    /// 人工剛度：位移與轉角的沙漏、麥田圈、繞法線轉角。
    artificial: [(Row, f64); 11],
}

impl Shell4 {
    /// 形狀不合格時回傳 `None`。`hourglass` 是位移的沙漏剛度係數。
    pub fn new(x: &[P3; 4], section: Section, hourglass: f64) -> Option<Self> {
        let frame = Frame::new(x)?;
        // 中心正常時，凹四邊形的角仍可能翻面，所以要看角的品質。
        if quality(x) <= 0.0 {
            return None;
        }
        let (g, inv, det) = frame.gradient()?;
        let (t, area, middle) = (section.thickness, 4.0 * det, section.middle * section.thickness);
        let shears = frame.shears();
        let mut centre = frame.strain(&g, &inv, &shears);
        // 中面應變 = 網格面的應變 + 距離 × 曲率。
        for r in 0..3 {
            for c in 0..24 {
                centre[r][c] += middle * centre[r + 3][c];
            }
        }

        let thin = 1.0 / (1.0 + 0.25e-4 * area / (t * t));
        // 兩邊剪應變的差換成實際長度，在元素上的平方平均是 1/3。
        let shear = SHEAR_FACTOR * t * thin * area * inv.iter().flatten().map(|v| v * v).sum::<f64>() / 3.0;
        let mode = |sign: f64| {
            frame.global(&std::array::from_fn(|i| std::array::from_fn(|d| 0.5 * (shears[0][1][i][d] + sign * shears[1][1][i][d]))))
        };
        let slope = hourglass * area * g.iter().flatten().map(|v| v * v).sum::<f64>();
        let (membrane, bending) = (slope * t * NORMAL[0], BENDING * slope * t * t * t * NORMAL[1]);
        let [u, v, tx, ty] = frame.hourglass(&g, middle);
        let [mean, pattern, a, b, c, d] = frame.drilling(&g);
        let [k_mean, k_pattern, each] = DRILLING.map(|k| k * t * area);
        Some(Self {
            section, area, centre, thin,
            butterfly: (mode(1.0), shear),
            artificial: [
                (u, membrane), (v, membrane), (tx, bending), (ty, bending),
                (mode(-1.0), CROP_CIRCLE * shear),
                (mean, k_mean), (pattern, k_pattern), (a, each / 4.0), (b, each / 4.0), (c, each / 4.0), (d, each / 4.0),
            ],
            frame,
        })
    }

    /// 單位面積的內力：軸力、彎矩、橫向剪力。
    fn resultant(&self, material: &Elastic, e: [f64; 8]) -> [f64; 8] {
        let h = self.section.thickness;
        let n = material.plane_stress([e[0], e[1], e[2]]).map(|s| s * h);
        let m = material.plane_stress([e[3], e[4], e[5]]).map(|s| s * h * h * h / 12.0);
        let q = SHEAR_FACTOR * self.thin * material.shear() * h;
        [n[0], n[1], n[2], m[0], m[1], m[2], q * e[6], q * e[7]]
    }

    pub fn stiffness(&self, material: &Elastic) -> Stiffness {
        let mut k = [[0.0; 24]; 24];
        for j in 0..24 {
            let s = self.resultant(material, self.centre.map(|row| row[j]));
            for (i, row) in k.iter_mut().enumerate() {
                row[j] += self.area * (0..8).map(|r| self.centre[r][i] * s[r]).sum::<f64>();
            }
        }
        for (d, c) in self.artificial.iter().chain([&self.butterfly]) {
            for (i, row) in k.iter_mut().enumerate() {
                row.iter_mut().zip(d).for_each(|(k, dj)| *k += material.shear() * c * d[i] * dj);
            }
        }
        k
    }

    /// 中心在背面（SNEG）與正面（SPOS）的應力 11、22、12，局部座標。
    pub fn stresses(&self, material: &Elastic, u: &[f64; 24]) -> [[f64; 3]; 2] {
        let e = apply(&self.centre, u);
        [-0.5, 0.5].map(|side| {
            let z = side * self.section.thickness;
            material.plane_stress([e[0] + z * e[3], e[1] + z * e[4], e[2] + z * e[5]])
        })
    }

    /// 人工剛度（沙漏與繞法線轉角）吸收的能量。
    pub fn artificial_energy(&self, material: &Elastic, u: &[f64; 24]) -> f64 {
        self.artificial.iter().map(|(d, c)| 0.5 * material.shear() * c * d.iter().zip(u).map(|(d, u)| d * u).sum::<f64>().powi(2)).sum()
    }
}

fn apply(b: &Strain, u: &[f64; 24]) -> [f64; 8] {
    b.map(|row| row.iter().zip(u).map(|(b, u)| b * u).sum())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 4×2 的長方形，中心在原點，局部座標就是全域座標。
    fn element(section: Section) -> Shell4 {
        Shell4::new(&CORNERS.map(|[x, y]| [2.0 * x, y, 0.0]), section, HOURGLASS).unwrap()
    }

    fn motion(at: impl Fn([f64; 2]) -> [f64; 6]) -> [f64; 24] {
        let u = CORNERS.map(at);
        std::array::from_fn(|r| u[r / 6][r % 6])
    }

    fn value(row: &Row, u: &[f64; 24]) -> f64 {
        row.iter().zip(u).map(|(a, b)| a * b).sum()
    }

    #[test]
    fn hourglass_stiffness_of_a_rectangle() {
        let el = element(Section { thickness: 0.5, middle: 0.0 });
        // Σ b² = 1/4² + 1/2²
        let slope = 0.005 * 8.0 * (1.0 / 16.0 + 1.0 / 4.0);
        assert!((el.artificial[0].1 / (slope * 0.5 / 16.0) - 1.0).abs() < 1e-12);
        assert!((el.artificial[2].1 / (0.75 * slope * 0.125 / 4.0) - 1.0).abs() < 1e-12);
        let u = motion(|[x, y]| [x * y, 0.0, 0.0, 0.0, 2.0 * x * y, 0.0]);
        assert!((value(&el.artificial[0].0, &u) - 4.0).abs() < 1e-12);
        assert!((value(&el.artificial[3].0, &u) - 8.0).abs() < 1e-12);
        // 網格在正面時，中面的位移還要加上轉角的部分。
        let offset = element(Section { thickness: 0.5, middle: -0.5 });
        assert!((value(&offset.artificial[0].0, &u) - (4.0 - 0.25 * 8.0)).abs() < 1e-12);
    }

    /// 馬鞍形的撓度是蝴蝶模式，繞法線打轉的轉角是麥田圈模式，彼此不干擾。
    #[test]
    fn shear_modes_are_separate() {
        let el = Shell4::new(&CORNERS.map(|[x, y]| [x, y, 0.0]), Section { thickness: 0.5, middle: 0.0 }, HOURGLASS).unwrap();
        let (butterfly, crop) = (&el.butterfly.0, &el.artificial[4].0);
        let saddle = motion(|[x, y]| [0.0, 0.0, x * y, 0.0, 0.0, 0.0]);
        assert!((value(butterfly, &saddle) - 1.0).abs() < 1e-12 && value(crop, &saddle).abs() < 1e-12);
        // γ_ξ = θy = y，γ_η = -θx = -x
        let swirl = motion(|[x, y]| [0.0, 0.0, 0.0, x, y, 0.0]);
        assert!((value(crop, &swirl) - 1.0).abs() < 1e-12 && value(butterfly, &swirl).abs() < 1e-12);
        assert!((el.artificial[4].1 / el.butterfly.1 - CROP_CIRCLE).abs() < 1e-15);
    }

    #[test]
    fn thin_shells_have_reduced_shear_stiffness() {
        let steel = Elastic::new(200.0, 0.25).unwrap();
        let t = 0.002;
        let el = element(Section { thickness: t, middle: 0.0 });
        let q = el.resultant(&steel, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0])[6];
        let want = 5.0 / 6.0 * 80.0 * t / (1.0 + 0.25e-4 * 8.0 / (t * t));
        assert!((q / want - 1.0).abs() < 1e-12);
    }

    /// 整片在面內轉動時，節點跟著轉就不耗能；節點不轉才會被抵抗。
    #[test]
    fn drilling_follows_the_plane() {
        let steel = Elastic::new(200.0, 0.25).unwrap();
        let el = element(Section { thickness: 0.5, middle: 0.0 });
        let turned = |spin: f64| motion(|[x, y]| [-0.1 * y, 0.2 * x, 0.0, 0.0, 0.0, spin]);
        assert!(el.artificial_energy(&steel, &turned(0.1)) < 1e-20);
        let want = 0.5 * 80.0 * 0.1 * 0.5 * 8.0 * 0.01;
        assert!((el.artificial_energy(&steel, &turned(0.0)) / want - 1.0).abs() < 1e-12);
    }
}
