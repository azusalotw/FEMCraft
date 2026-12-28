//! 3 節點殼元素 S3R，每個節點 3 個位移加 3 個轉角。
//!
//! 位移與轉角用線性形狀函數內插，所以膜應變和曲率在元素內都是常數，彎曲時要比 S4R 切得細。
//!
//! 手冊說 S3R 是把 S4R 的兩個節點併在一起的結果，並且：
//! - 不加沙漏的人工剛度，因為三角形沒有沙漏模式。
//! - 橫向剪應變只有平均值用真實剛度；繞著元素打轉的「麥田圈」模式只用很小的剛度，否則薄板會鎖死。
//!
//! 這裡由三條邊的剪應變直接算出這兩部分，結果和節點從哪一個開始編號無關。
//! 其他係數和 `shell4` 相同，並和手冊公布的標準題比較，見 `tests/abaqus.rs`。

use crate::{Elastic, P3, shell4::{CROP_CIRCLE, DRILLING, SHEAR_FACTOR, Section, cross, directions, dot, sub}};

/// 三個節點、每點 6 個自由度的係數。
type Row = [f64; 18];

/// 算好的一個元素。
pub struct Shell3 {
    /// 局部 1、2 方向與法線，規則和 S4R 相同。
    pub axes: [P3; 3],
    section: Section,
    pub area: f64,
    /// 依序是中面應變 11、22、12，曲率 11、22、12，橫向剪應變 13、23。
    strain: [Row; 8],
    thin: f64,
    /// 人工剛度：麥田圈，以及繞法線的轉角。係數要再乘剪力模數。
    artificial: [(Row, f64); 5],
}

/// 品質：1 是正三角形，0 是攤平。
pub fn quality(x: &[P3; 3]) -> f64 {
    let n = cross(sub(x[1], x[0]), sub(x[2], x[0]));
    let sides: f64 = (0..3).map(|i| sub(x[(i + 1) % 3], x[i])).map(|e| dot(e, e)).sum();
    if sides > 0.0 { 2.0 * 3f64.sqrt() * dot(n, n).sqrt() / sides } else { 0.0 }
}

impl Shell3 {
    /// 三點共線時沒有答案。
    pub fn new(x: &[P3; 3], section: Section) -> Option<Self> {
        let normal = cross(sub(x[1], x[0]), sub(x[2], x[0]));
        let area = 0.5 * dot(normal, normal).sqrt();
        if !(area.is_finite() && quality(x) > 1e-6) {
            return None;
        }
        let axes = directions(normal)?;
        let centre: P3 = std::array::from_fn(|a| x.iter().map(|p| p[a]).sum::<f64>() / 3.0);
        let flat = x.map(|p| [dot(sub(p, centre), axes[0]), dot(sub(p, centre), axes[1])]);
        let side = |i: usize, j: usize| [flat[j][0] - flat[i][0], flat[j][1] - flat[i][1]];
        // 形狀函數的梯度：對邊轉 90 度，除以兩倍面積。
        let slope: [[f64; 2]; 3] = std::array::from_fn(|i| {
            let [dx, dy] = side((i + 1) % 3, (i + 2) % 3);
            [-dy / (2.0 * area), dx / (2.0 * area)]
        });

        let mut rows = [[[0.0; 6]; 3]; 8];
        for (i, &[gx, gy]) in slope.iter().enumerate() {
            (rows[0][i][0], rows[1][i][1], rows[2][i][0], rows[2][i][1]) = (gx, gy, gy, gx);
            (rows[3][i][4], rows[4][i][3], rows[5][i][4], rows[5][i][3]) = (gx, -gy, gy, -gx);
        }
        // 沿著第 e 條邊的剪應變乘以邊長：撓度差加上轉角的平均。
        let edges: [[[f64; 6]; 3]; 3] = std::array::from_fn(|e| {
            let (i, j) = (e, (e + 1) % 3);
            let [dx, dy] = side(i, j);
            let mut out = [[0.0; 6]; 3];
            (out[i][2], out[j][2]) = (-1.0, 1.0);
            for n in [i, j] {
                (out[n][3], out[n][4]) = (-0.5 * dy, 0.5 * dx);
            }
            out
        });
        // 繞一圈的總和；常數剪應變時是 0。
        let around: [[f64; 6]; 3] = std::array::from_fn(|n| std::array::from_fn(|d| edges.iter().map(|e| e[n][d]).sum()));
        // 扣掉打轉的部分，剩下的剛好是常數剪應變 γ，滿足 γ·邊 = 邊的值。
        let (a, b) = (side(0, 1), side(1, 2));
        let det = a[0] * b[1] - a[1] * b[0];
        for n in 0..3 {
            for d in 0..6 {
                let (p, q) = (edges[0][n][d] - around[n][d] / 3.0, edges[1][n][d] - around[n][d] / 3.0);
                rows[6][n][d] = (b[1] * p - a[1] * q) / det;
                rows[7][n][d] = (a[0] * q - b[0] * p) / det;
            }
        }
        let global = |local: [[f64; 6]; 3]| -> Row {
            std::array::from_fn(|r| {
                let (node, part, a) = (r / 6, r % 6 / 3, r % 3);
                (0..3).map(|k| local[node][3 * part + k] * axes[k][a]).sum()
            })
        };
        let mut strain = rows.map(global);
        // 中面應變 = 網格面的應變 + 距離 × 曲率。
        let middle = section.middle * section.thickness;
        for r in 0..3 {
            for c in 0..18 {
                strain[r][c] += middle * strain[r + 3][c];
            }
        }

        let t = section.thickness;
        let thin = 1.0 / (1.0 + 0.25e-4 * area / (t * t));
        // 打轉的剪應變大小和離中心的距離成正比，在元素上的平方平均。
        let spread = flat.iter().flatten().map(|c| c * c).sum::<f64>() / 12.0 / (4.0 * area * area);
        let mut turning = [[[0.0; 6]; 3]; 4];
        for (i, &[gx, gy]) in slope.iter().enumerate() {
            (turning[0][i][0], turning[0][i][1], turning[0][i][5]) = (0.5 * gy, -0.5 * gx, 1.0 / 3.0);
            for node in 0..3 {
                turning[1 + node][i][5] = if node == i { 2.0 / 3.0 } else { -1.0 / 3.0 };
            }
        }
        let [mean, p, q, r] = turning.map(global);
        let [k_mean, _, each] = DRILLING.map(|k| k * t * area);
        Some(Self {
            axes, section, area, strain, thin,
            artificial: [
                (global(around), CROP_CIRCLE * SHEAR_FACTOR * t * thin * area * spread),
                (mean, k_mean), (p, each / 3.0), (q, each / 3.0), (r, each / 3.0),
            ],
        })
    }

    /// 剛度矩陣，一列接一列。
    pub fn stiffness(&self, material: &Elastic) -> Vec<f64> {
        let mut k = vec![0.0; 18 * 18];
        for j in 0..18 {
            let s = self.section.resultant(material, self.thin, self.strain.map(|row| row[j]));
            for i in 0..18 {
                k[18 * i + j] = self.area * (0..8).map(|r| self.strain[r][i] * s[r]).sum::<f64>()
                    + material.shear() * self.artificial.iter().map(|(d, c)| c * d[i] * d[j]).sum::<f64>();
            }
        }
        k
    }

    /// 背面（SNEG）與正面（SPOS）的應力 11、22、12，局部座標。
    pub fn stresses(&self, material: &Elastic, u: &[f64]) -> [[f64; 3]; 2] {
        let e = self.strain.map(|row| row.iter().zip(u).map(|(b, u)| b * u).sum::<f64>());
        self.section.stresses(material, &e)
    }

    /// 人工剛度吸收的能量。
    pub fn artificial_energy(&self, material: &Elastic, u: &[f64]) -> f64 {
        self.artificial.iter().map(|(d, c)| 0.5 * material.shear() * c * d.iter().zip(u).map(|(d, u)| d * u).sum::<f64>().powi(2)).sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const X: [P3; 3] = [[0.0, 0.0, 0.0], [2.0, 0.1, 0.0], [0.4, 1.5, 0.0]];
    const SECTION: Section = Section { thickness: 0.5, middle: 0.0 };

    fn material() -> Elastic {
        Elastic::new(200.0, 0.25).unwrap()
    }

    fn field(x: &[P3; 3], at: impl Fn(P3) -> [f64; 6]) -> Vec<f64> {
        x.iter().flat_map(|&p| at(p)).collect()
    }

    fn times(row: &Row, u: &[f64]) -> f64 {
        row.iter().zip(u).map(|(a, b)| a * b).sum()
    }

    #[test]
    fn quality_is_one_for_equilateral() {
        assert!((quality(&[[0.0; 3], [2.0, 0.0, 0.0], [1.0, 3f64.sqrt(), 0.0]]) - 1.0).abs() < 1e-12);
        assert_eq!(quality(&[[0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]), 0.0);
        assert_eq!(quality(&[[0.0; 3]; 3]), 0.0);
    }

    #[test]
    fn new_measures_and_refuses_flat_triangles() {
        let el = Shell3::new(&X, SECTION).unwrap();
        assert!((el.area - 0.5 * (2.0 * 1.5 - 0.1 * 0.4)).abs() < 1e-12);
        assert_eq!(el.axes[2], [0.0, 0.0, 1.0]);
        assert!(Shell3::new(&[[0.0; 3], [1.0; 3], [2.0; 3]], SECTION).is_none());
    }

    /// 常應變、常曲率、常剪應變都精確，剛體運動沒有應變。
    #[test]
    fn strain_is_exact_for_constant_states() {
        let el = Shell3::new(&X, SECTION).unwrap();
        let cases: [(fn(P3) -> [f64; 6], [f64; 8]); 4] = [
            (|[x, y, _]| [0.1 * x + 0.2 * y, 0.3 * x - 0.4 * y, 0.0, 0.0, 0.0, 0.0], [0.1, -0.4, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (|_| [0.0, 0.0, 0.0, 0.2, 0.3, 0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.3, -0.2]),
            (|[x, y, _]| [0.0, 0.0, 0.2 * x + 0.1 * y, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.2, 0.1]),
            (|[x, y, _]| [0.0, 0.0, 0.2 * x + 0.1 * y, 0.1, -0.2, 0.0], [0.0; 8]),
        ];
        for (u, want) in cases {
            let u = field(&X, u);
            for (row, want) in el.strain.iter().zip(want) {
                assert!((times(row, &u) - want).abs() < 1e-14);
            }
            assert!(times(&el.artificial[0].0, &u).abs() < 1e-14, "常數剪應變不算打轉");
        }
        let bent = field(&X, |[x, y, _]| [0.0, 0.0, 0.0, -0.2 * y, 0.3 * x, 0.0]);
        assert!((times(&el.strain[3], &bent) - 0.3).abs() < 1e-14 && (times(&el.strain[4], &bent) - 0.2).abs() < 1e-14);
        // 網格在正面時，中面在下方半個厚度。
        let offset = Shell3::new(&X, Section { thickness: 0.5, middle: -0.5 }).unwrap();
        assert!((times(&offset.strain[0], &bent) + 0.25 * 0.3).abs() < 1e-14);
    }

    /// 對稱、剛體運動不耗能、其他變形都有剛度，而且和從哪個節點開始編號無關。
    #[test]
    fn stiffness_has_only_rigid_modes_and_no_first_node() {
        let x = X.map(|[x, y, _]| [x, 0.8 * y, 0.6 * y]);
        let k = Shell3::new(&x, SECTION).unwrap().stiffness(&material());
        let eigen = faer::Mat::<f64>::from_fn(18, 18, |i, j| k[18 * i + j]).self_adjoint_eigenvalues(faer::Side::Lower).unwrap();
        assert_eq!(eigen.iter().filter(|v| v.abs() < 1e-11).count(), 6, "{eigen:?}");
        let turned = Shell3::new(&[x[1], x[2], x[0]], SECTION).unwrap().stiffness(&material());
        let from = |i: usize| (i + 12) % 18;
        assert!((0..18).all(|i| (0..18).all(|j| (k[18 * i + j] - k[18 * j + i]).abs() < 1e-11 && (k[18 * i + j] - turned[18 * from(i) + from(j)]).abs() < 1e-10)));
    }

    #[test]
    fn stresses_on_both_sides() {
        let el = Shell3::new(&X, SECTION).unwrap();
        let u = field(&X, |[x, _, _]| [0.01 * x, 0.0, 0.0, 0.0, 0.02 * x, 0.0]);
        for (got, strain) in el.stresses(&material(), &u).iter().zip([0.005, 0.015]) {
            assert!(got.iter().zip(material().plane_stress([strain, 0.0, 0.0])).all(|(a, b)| (a - b).abs() < 1e-12));
        }
    }

    #[test]
    fn artificial_energy_resists_only_extra_modes() {
        let el = Shell3::new(&X, SECTION).unwrap();
        assert!(el.artificial_energy(&material(), &field(&X, |[x, _, _]| [0.01 * x, 0.0, 0.0, 0.0, 0.0, 0.0])) < 1e-25);
        // 面不動、節點繞法線轉 0.1：½·G·0.1·t·A·0.1²。
        let spin = field(&X, |_| [0.0, 0.0, 0.0, 0.0, 0.0, 0.1]);
        let want = 0.5 * 80.0 * 0.1 * 0.5 * el.area * 0.01;
        assert!((el.artificial_energy(&material(), &spin) / want - 1.0).abs() < 1e-12);
    }
}
