//! 4 節點減積分殼元素 S4R，每個節點 3 個位移加 3 個轉角。
//!
//! 形狀函數：N_i = (1 + ξ ξ_i)(1 + η η_i) / 4，位移與轉角都用它內插（Reissner–Mindlin 理論，
//! 薄殼與中等厚度的殼都能用）。
//!
//! - 只在元素中心積分一次；厚度方向在線彈性下直接積分，不需要取點。
//! - 橫向剪應變取各邊中點的值再內插（MITC4），薄板才不會過硬。
//! - 一點積分看不到的變形（沙漏模式）用人工剛度壓制：取 2×2 高斯點的應變和中心應變的差，
//!   以真實剛度的一小部分抵抗。常應變與剛體運動沒有這個差，所以不受影響。
//! - 繞法線的轉角（drilling）沒有自己的應變：平均值綁在面內的實際轉動上，彎矩才能在方向不同的
//!   相鄰元素之間傳遞；四個節點之間的差異只用很小的剛度抵抗。
//! - 四個節點不共面時，先投影到平均平面計算，節點與投影點之間視為剛性連接。
//!
//! 係數是本程式自己選的，和 Abaqus 的預設值不同。

use crate::{Elastic, P3};

/// 沙漏剛度佔真實剛度的比例。
pub const HOURGLASS: f64 = 0.05;
/// 繞法線轉角的剛度，相對於 G·厚度·面積：平均值、節點之間的差異。
const DRILLING: [f64; 2] = [1.0, 1e-3];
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

    /// 某一點的應變係數與 Jacobian 行列式。
    fn strain(&self, p: [f64; 2]) -> Option<(Strain, f64)> {
        let j = self.jacobian(p);
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        if !(det.is_finite() && det > 0.0) {
            return None;
        }
        // inv[b][a] = ∂ξ_a/∂x_b
        let inv = [[j[1][1] / det, -j[0][1] / det], [-j[1][0] / det, j[0][0] / det]];
        let d = shape_derivative(p);
        let g = d.map(|di| [0, 1].map(|b| inv[b][0] * di[0] + inv[b][1] * di[1]));
        let mut rows = [[[0.0; 6]; 4]; 8];
        for (i, [x, y]) in g.into_iter().enumerate() {
            // 面內位移是 u + zθy、v - zθx。
            (rows[0][i][0], rows[1][i][1], rows[2][i][0], rows[2][i][1]) = (x, y, y, x);
            (rows[3][i][4], rows[4][i][3], rows[5][i][4], rows[5][i][3]) = (x, -y, y, -x);
        }
        // 自然座標的剪應變：沿 ξ 的取 η = ±1 兩邊中點，沿 η 的取 ξ = ±1 兩邊中點。
        for a in 0..2 {
            let across = p[1 - a];
            for side in [-1.0, 1.0] {
                let mut at = [0.0; 2];
                at[1 - a] = side;
                let (n, dn, t) = (shape(at), shape_derivative(at), self.jacobian(at)[a]);
                let w = 0.5 * (1.0 + side * across);
                for i in 0..4 {
                    for (b, row) in [6, 7].into_iter().enumerate() {
                        let c = &mut rows[row][i];
                        c[2] += inv[b][a] * w * dn[i][a];
                        c[3] -= inv[b][a] * w * n[i] * t[1];
                        c[4] += inv[b][a] * w * n[i] * t[0];
                    }
                }
            }
        }
        Some((rows.map(|r| self.global(&r)), det))
    }

    /// 繞法線轉角的係數：第一列是平均值減去元素中心的面內轉動 ½(∂v/∂x - ∂u/∂y)，
    /// 其餘是各節點減去平均值。
    fn drilling(&self) -> [[f64; 24]; 5] {
        let j = self.jacobian([0.0; 2]);
        let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
        let d = shape_derivative([0.0; 2]);
        let mut rows = [[[0.0; 6]; 4]; 5];
        for i in 0..4 {
            rows[0][i][0] = 0.5 * (j[0][0] * d[i][1] - j[1][0] * d[i][0]) / det;
            rows[0][i][1] = -0.5 * (j[1][1] * d[i][0] - j[0][1] * d[i][1]) / det;
            rows[0][i][5] = 0.25;
            for node in 0..4 {
                rows[1 + node][i][5] = if node == i { 0.75 } else { -0.25 };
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
    /// 四個高斯點的應變減去中心應變，以及各點的面積。
    varying: [(Strain, f64); 4],
    hourglass: f64,
}

impl Shell4 {
    /// 形狀不合格時回傳 `None`。
    pub fn new(x: &[P3; 4], section: Section, hourglass: f64) -> Option<Self> {
        let frame = Frame::new(x)?;
        // 高斯點都正常時，凹四邊形的角仍可能翻面，所以要看角的品質。
        if quality(x) <= 0.0 {
            return None;
        }
        let middle = section.middle * section.thickness;
        let at = |p| -> Option<(Strain, f64)> {
            let (mut b, det) = frame.strain(p)?;
            // 中面應變 = 網格面的應變 + 距離 × 曲率。
            for r in 0..3 {
                for c in 0..24 {
                    b[r][c] += middle * b[r + 3][c];
                }
            }
            Some((b, det))
        };
        let (centre, det) = at([0.0; 2])?;
        let mut varying = [([[0.0; 24]; 8], 0.0); 4];
        for (v, c) in varying.iter_mut().zip(CORNERS) {
            let (mut b, det) = at(c.map(|x| x / 3f64.sqrt()))?;
            b.iter_mut().flatten().zip(centre.iter().flatten()).for_each(|(b, c)| *b -= c);
            *v = (b, det);
        }
        Some(Self { frame, section, area: 4.0 * det, centre, varying, hourglass })
    }

    /// 單位面積的內力：軸力、彎矩、橫向剪力。
    fn resultant(&self, material: &Elastic, e: [f64; 8]) -> [f64; 8] {
        let h = self.section.thickness;
        let n = material.plane_stress([e[0], e[1], e[2]]).map(|s| s * h);
        let m = material.plane_stress([e[3], e[4], e[5]]).map(|s| s * h * h * h / 12.0);
        let q = SHEAR_FACTOR * material.shear() * h;
        [n[0], n[1], n[2], m[0], m[1], m[2], q * e[6], q * e[7]]
    }

    /// 各組應變係數、權重：中心一點、沙漏四點。
    fn terms(&self) -> impl Iterator<Item = (&Strain, f64)> {
        std::iter::once((&self.centre, self.area)).chain(self.varying.iter().map(|(b, w)| (b, self.hourglass * w)))
    }

    /// `Frame::drilling` 各列的剛度。
    fn drilling_stiffness(&self, material: &Elastic) -> [f64; 5] {
        let c = material.shear() * self.section.thickness * self.area;
        let [mean, each] = DRILLING;
        [mean * c, each * c / 4.0, each * c / 4.0, each * c / 4.0, each * c / 4.0]
    }

    pub fn stiffness(&self, material: &Elastic) -> Stiffness {
        let mut k = [[0.0; 24]; 24];
        for (b, w) in self.terms() {
            for j in 0..24 {
                let s = self.resultant(material, b.map(|row| row[j]));
                for (i, row) in k.iter_mut().enumerate() {
                    row[j] += w * (0..8).map(|r| b[r][i] * s[r]).sum::<f64>();
                }
            }
        }
        for (d, c) in self.frame.drilling().iter().zip(self.drilling_stiffness(material)) {
            for (i, row) in k.iter_mut().enumerate() {
                row.iter_mut().zip(d).for_each(|(k, dj)| *k += c * d[i] * dj);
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
        let hourglass: f64 = self.terms().skip(1).map(|(b, w)| {
            let e = apply(b, u);
            0.5 * w * e.iter().zip(self.resultant(material, e)).map(|(e, s)| e * s).sum::<f64>()
        }).sum();
        let drilling: f64 = self.frame.drilling().iter().zip(self.drilling_stiffness(material))
            .map(|(d, c)| 0.5 * c * d.iter().zip(u).map(|(d, u)| d * u).sum::<f64>().powi(2)).sum();
        hourglass + drilling
    }
}

fn apply(b: &Strain, u: &[f64; 24]) -> [f64; 8] {
    b.map(|row| row.iter().zip(u).map(|(b, u)| b * u).sum())
}
