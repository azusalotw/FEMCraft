//! 實體與殼共用的部分：解對稱稀疏方程式、把面上的分布力分給節點。

use crate::{Error, P3, Result};
use faer::{Mat, Side, linalg::solvers::Solve, sparse::{SparseColMat, Triplet}};

/// 解 K x = f；`triplets` 只放下三角。
pub fn solve(n: usize, triplets: Vec<Triplet<usize, usize, f64>>, rhs: &Mat<f64>) -> Result<Mat<f64>> {
    let k = SparseColMat::<usize, f64>::try_new_from_triplets(n, n, &triplets).map_err(|_| Error::Singular)?;
    drop(triplets);
    let x = k.sp_cholesky(Side::Lower).map_err(|_| Error::Singular)?.solve(rhs);
    // 拘束不足時，捨入誤差可能讓分解勉強通過，所以要看答案是否真的滿足方程式且大小合理。
    if trustworthy(&k, &x, rhs) { Ok(x) } else { Err(Error::Singular) }
}

/// 殘差要小，而且以剛度對角線衡量，剛體運動造成的假位移不能蓋過實際變形。
pub fn trustworthy(k: &SparseColMat<usize, f64>, x: &Mat<f64>, rhs: &Mat<f64>) -> bool {
    let n = x.nrows();
    let (mut ax, mut diagonal) = (vec![0.0; n], vec![0.0; n]);
    for t in k.triplet_iter() {
        ax[t.row] += t.val * x[(t.col, 0)];
        if t.row == t.col {
            diagonal[t.row] = *t.val;
        } else {
            ax[t.col] += t.val * x[(t.row, 0)];
        }
    }
    let energy: f64 = (0..n).map(|i| ax[i] * x[(i, 0)]).sum();
    let scale: f64 = (0..n).map(|i| diagonal[i] * x[(i, 0)].powi(2)).sum();
    let residual = (0..n).map(|i| (ax[i] - rhs[(i, 0)]).powi(2)).sum::<f64>().sqrt();
    let size = (0..n).map(|i| rhs[(i, 0)].powi(2)).sum::<f64>().sqrt();
    scale.is_finite() && residual <= 1e-6 * size && (scale == 0.0 || energy > 1e-13 * scale)
}

/// 四邊形每個節點分到的 (有方向的面積, 面積)，用 2×2 高斯積分。
pub fn quad_weights(x: &[P3; 4]) -> [(P3, f64); 4] {
    const S: [[f64; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
    let mut out = [([0.0; 3], 0.0); 4];
    for g in S.map(|s| s.map(|c| c / 3f64.sqrt())) {
        let sum = |w: [f64; 4]| -> P3 { std::array::from_fn(|a| (0..4).map(|i| w[i] * x[i][a]).sum()) };
        let t1 = sum(S.map(|s| s[0] * (1.0 + g[1] * s[1]) / 4.0));
        let t2 = sum(S.map(|s| s[1] * (1.0 + g[0] * s[0]) / 4.0));
        let normal = [t1[1] * t2[2] - t1[2] * t2[1], t1[2] * t2[0] - t1[0] * t2[2], t1[0] * t2[1] - t1[1] * t2[0]];
        let area = normal.iter().map(|c| c * c).sum::<f64>().sqrt();
        for (o, s) in out.iter_mut().zip(S) {
            let n = (1.0 + g[0] * s[0]) * (1.0 + g[1] * s[1]) / 4.0;
            (0..3).for_each(|a| o.0[a] += n * normal[a]);
            o.1 += n * area;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn column(v: &[f64]) -> Mat<f64> {
        Mat::from_fn(v.len(), 1, |i, _| v[i])
    }

    /// 兩個串聯的彈簧，剛度 2 與 3，一端固定。
    fn springs() -> Vec<Triplet<usize, usize, f64>> {
        vec![Triplet::new(0, 0, 2.0), Triplet::new(0, 0, 3.0), Triplet::new(1, 0, -3.0), Triplet::new(1, 1, 3.0)]
    }

    #[test]
    fn solve_uses_only_the_lower_triangle() {
        let x = solve(2, springs(), &column(&[0.0, 6.0])).unwrap();
        assert!((x[(0, 0)] - 3.0).abs() < 1e-12 && (x[(1, 0)] - 5.0).abs() < 1e-12);
    }

    #[test]
    fn solve_refuses_a_structure_that_can_still_move() {
        // 彈簧兩端都沒有固定。
        let free = vec![Triplet::new(0, 0, 3.0), Triplet::new(1, 0, -3.0), Triplet::new(1, 1, 3.0)];
        assert_eq!(solve(2, free, &column(&[1.0, 0.0])).unwrap_err(), Error::Singular);
    }

    #[test]
    fn trustworthy_checks_the_residual_and_rigid_motion() {
        let k = SparseColMat::try_new_from_triplets(2, 2, &springs()).unwrap();
        let rhs = column(&[0.0, 6.0]);
        assert!(trustworthy(&k, &column(&[3.0, 5.0]), &rhs));
        assert!(trustworthy(&k, &column(&[0.0, 0.0]), &column(&[0.0, 0.0])));
        assert!(!trustworthy(&k, &column(&[3.0, 5.1]), &rhs), "不滿足方程式");
        assert!(!trustworthy(&k, &column(&[f64::NAN, 5.0]), &rhs));
        // 滿足方程式，但位移幾乎全是剛體運動。
        let free = SparseColMat::try_new_from_triplets(2, 2, &[Triplet::new(0, 0, 3.0), Triplet::new(1, 0, -3.0), Triplet::new(1, 1, 3.0)]).unwrap();
        assert!(!trustworthy(&free, &column(&[1e9, 1e9]), &column(&[0.0, 0.0])));
    }

    #[test]
    fn quad_weights_add_up_to_the_area() {
        // 2×3 的長方形，法線朝 +z：每個節點分到四分之一。
        let flat = quad_weights(&[[0.0, 0.0, 1.0], [2.0, 0.0, 1.0], [2.0, 3.0, 1.0], [0.0, 3.0, 1.0]]);
        for (directed, area) in flat {
            assert!((area - 1.5).abs() < 1e-12 && (directed[2] - 1.5).abs() < 1e-12);
            assert!(directed[0].abs() < 1e-12 && directed[1].abs() < 1e-12);
        }
        // 梯形：總面積 3，靠長邊的節點分到比較多。
        let tapered = quad_weights(&[[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [2.0, 1.0, 0.0], [0.0, 1.0, 0.0]]);
        assert!((tapered.iter().map(|w| w.1).sum::<f64>() - 3.0).abs() < 1e-12);
        assert!(tapered[0].1 > tapered[3].1);
    }
}
