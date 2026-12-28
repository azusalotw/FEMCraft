//! 對稱稀疏方程式。形狀只分析一次，之後每次只換數值。

use crate::{Error, Result};
use faer::{
    Mat, MatMut, Side,
    dyn_stack::{MemBuffer, MemStack},
    sparse::{
        SparseColMat, SymbolicSparseColMat,
        linalg::cholesky::{LltRef, SymbolicCholesky, factorize_symbolic_cholesky},
    },
};

/// GMRES 最多迭代幾次。解得不夠準時，外層的 Newton 迭代會再修正。
const GMRES: usize = 40;

/// 已經分解好的正定矩陣，可以解很多次。
struct Factor<'a> {
    symbolic: &'a SymbolicCholesky<usize>,
    values: Vec<f64>,
}

impl Factor<'_> {
    fn solve(&self, rhs: &mut Mat<f64>) {
        let par = faer::get_global_parallelism();
        let mut memory = MemBuffer::new(self.symbolic.solve_in_place_scratch::<f64>(1, par));
        LltRef::<usize, f64>::new(self.symbolic, &self.values).solve_in_place_with_conj(faer::Conj::No, MatMut::from(rhs.as_mut()), par, MemStack::new(&mut memory));
    }
}

/// 分析過形狀的矩陣，只用下三角。
pub struct Symmetric(SymbolicCholesky<usize>);

impl Symmetric {
    pub fn new(pattern: &SymbolicSparseColMat<usize>) -> Result<Self> {
        factorize_symbolic_cholesky(pattern.as_ref(), Side::Lower, Default::default(), Default::default()).map(Self).map_err(|_| Error::Singular)
    }

    /// 矩陣正定時才有答案。剛度矩陣不正定，表示平衡不穩定（例如已經挫曲）。
    pub fn solve_positive(&self, k: &SparseColMat<usize, f64>, rhs: &mut Mat<f64>) -> bool {
        self.factor(k).map(|f| f.solve(rhs)).is_some()
    }

    fn factor(&self, k: &SparseColMat<usize, f64>) -> Option<Factor<'_>> {
        let par = faer::get_global_parallelism();
        let mut values = vec![0.0; self.0.len_val()];
        let mut memory = MemBuffer::new(self.0.factorize_numeric_llt_scratch::<f64>(par, Default::default()));
        self.0.factorize_numeric_llt(&mut values, k.as_ref(), Side::Lower, Default::default(), par, MemStack::new(&mut memory), Default::default()).ok()?;
        Some(Factor { symbolic: &self.0, values })
    }

    /// 解 (K + C) x = f：K 對稱正定，`coupling` 算 C x，C 可以不對稱但影響不大（例如摩擦力隨壓力的變化）。
    ///
    /// 用 GMRES 迭代，每次用 K 的分解當作近似，通常幾次就夠。K 不正定時回傳 `false`。
    pub fn solve_coupled(&self, k: &SparseColMat<usize, f64>, coupling: impl Fn(&Mat<f64>) -> Mat<f64>, rhs: &mut Mat<f64>) -> bool {
        let Some(factor) = self.factor(k) else { return false };
        let size = rhs.norm_l2();
        if size == 0.0 {
            return true;
        }
        let mut basis = vec![&*rhs * faer::Scale(1.0 / size)];
        // 每一欄是 Hessenberg 矩陣經過 Givens 旋轉後的上三角。
        let (mut columns, mut turns, mut left) = (Vec::<Vec<f64>>::new(), Vec::<[f64; 2]>::new(), vec![size]);
        for i in 0..GMRES {
            let mut x = basis[i].clone();
            factor.solve(&mut x);
            let mut w = &basis[i] + coupling(&x);
            let mut h: Vec<f64> = basis.iter().map(|b| {
                let along = (b.transpose() * &w)[(0, 0)];
                w -= b * faer::Scale(along);
                along
            }).collect();
            let rest = w.norm_l2();
            for (j, [c, s]) in turns.iter().enumerate() {
                (h[j], h[j + 1]) = (c * h[j] + s * h[j + 1], c * h[j + 1] - s * h[j]);
            }
            let r = h[i].hypot(rest);
            let [c, s] = [h[i] / r, rest / r];
            h[i] = r;
            turns.push([c, s]);
            columns.push(h);
            left.push(-s * left[i]);
            left[i] *= c;
            if left[i + 1].abs() <= 1e-9 * size {
                break;
            }
            basis.push(w * faer::Scale(1.0 / rest));
        }
        let mut y = left[..columns.len()].to_vec();
        for i in (0..y.len()).rev() {
            y[i] = (y[i] - (i + 1..y.len()).map(|j| columns[j][i] * y[j]).sum::<f64>()) / columns[i][i];
        }
        *rhs = Mat::zeros(rhs.nrows(), 1);
        y.iter().zip(&basis).for_each(|(y, b)| *rhs += b * faer::Scale(*y));
        factor.solve(rhs);
        true
    }

    /// 不正定也能解，但比較慢。矩陣奇異時，答案會是無限大或 NaN。
    pub fn solve_any(&self, k: &SparseColMat<usize, f64>, rhs: &mut Mat<f64>) {
        let par = faer::get_global_parallelism();
        let n = k.nrows();
        let (mut values, mut below) = (vec![0.0; self.0.len_val()], vec![0.0; n]);
        let (mut order, mut inverse) = (vec![0; n], vec![0; n]);
        let mut memory = MemBuffer::new(self.0.factorize_numeric_intranode_lblt_scratch::<f64>(par, Default::default()).or(self.0.solve_in_place_scratch::<f64>(1, par)));
        let stack = MemStack::new(&mut memory);
        self.0.factorize_numeric_intranode_lblt(&mut values, &mut below, &mut order, &mut inverse, k.as_ref(), Side::Lower, par, stack, Default::default())
            .solve_in_place_with_conj(faer::Conj::No, rhs.as_mut(), par, stack);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use faer::sparse::Triplet;

    #[test]
    fn indefinite_systems_are_noticed_and_solved() {
        // 夠大才會用到分塊的算法。
        for (n, shift) in [(5, 0.0), (400, 0.0), (5, 1.5), (400, 1.5)] {
            let entries: Vec<_> = (0..n).flat_map(|i| {
                [(i, 2.0 - shift), (i + 1, -1.0), (i + 20, -0.3)].into_iter().filter(move |e| e.0 < n)
                    .map(move |(r, v)| Triplet::new(r, i, if r == i { v + 0.6 } else { v }))
            }).collect();
            let k = SparseColMat::try_new_from_triplets(n, n, &entries).unwrap();
            let want = Mat::from_fn(n, 1, |i, _| ((i * i) as f64).sin());
            let mut rhs = Mat::<f64>::zeros(n, 1);
            for t in &entries {
                rhs[(t.row, 0)] += t.val * want[(t.col, 0)];
                if t.row != t.col {
                    rhs[(t.col, 0)] += t.val * want[(t.row, 0)];
                }
            }
            let s = Symmetric::new(&k.symbolic().to_owned().unwrap()).unwrap();
            let mut x = rhs.clone();
            // 加上不對稱的一小部分，答案要滿足整個方程式。
            let coupling = |x: &Mat<f64>| Mat::from_fn(n, 1, |i, _| if i + 3 < n { 0.4 * x[(i + 3, 0)] } else { 0.0 });
            let mut y = &rhs + coupling(&want);
            assert_eq!(s.solve_coupled(&k, coupling, &mut y), shift == 0.0);
            if shift == 0.0 {
                (0..n).for_each(|i| assert!((y[(i, 0)] - want[(i, 0)]).abs() < 1e-6, "{n}"));
            }
            assert_eq!(s.solve_positive(&k, &mut x), shift == 0.0);
            if shift > 0.0 {
                x = rhs;
                s.solve_any(&k, &mut x);
            }
            (0..n).for_each(|i| assert!((x[(i, 0)] - want[(i, 0)]).abs() < 1e-8, "{n} {shift}"));
        }
    }

    #[test]
    fn factor_solves_repeatedly() {
        let k = SparseColMat::try_new_from_triplets(2, 2, &[Triplet::new(0, 0, 4.0), Triplet::new(1, 0, 1.0), Triplet::new(1, 1, 3.0)]).unwrap();
        let s = Symmetric::new(&k.symbolic().to_owned().unwrap()).unwrap();
        let f = s.factor(&k).unwrap();
        for scale in [1.0, 2.0] {
            let mut x = Mat::from_fn(2, 1, |i, _| scale * [6.0, 7.0][i]);
            f.solve(&mut x);
            assert!((x[(0, 0)] - scale).abs() < 1e-12 && (x[(1, 0)] - 2.0 * scale).abs() < 1e-12);
        }
    }
}
