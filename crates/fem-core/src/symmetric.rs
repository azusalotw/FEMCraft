//! 對稱稀疏方程式。形狀只分析一次，之後每次只換數值。

use crate::{Error, Result};
use faer::{
    Mat, MatMut, Side,
    dyn_stack::{MemBuffer, MemStack},
    sparse::{
        SparseColMat, SymbolicSparseColMat,
        linalg::cholesky::{SymbolicCholesky, factorize_symbolic_cholesky},
    },
};

/// 分析過形狀的矩陣，只用下三角。
pub struct Symmetric(SymbolicCholesky<usize>);

impl Symmetric {
    pub fn new(pattern: &SymbolicSparseColMat<usize>) -> Result<Self> {
        factorize_symbolic_cholesky(pattern.as_ref(), Side::Lower, Default::default(), Default::default()).map(Self).map_err(|_| Error::Singular)
    }

    /// 矩陣正定時才有答案。剛度矩陣不正定，表示平衡不穩定（例如已經挫曲）。
    pub fn solve_positive(&self, k: &SparseColMat<usize, f64>, rhs: &mut Mat<f64>) -> bool {
        let par = faer::get_global_parallelism();
        let mut values = vec![0.0; self.0.len_val()];
        let mut memory = MemBuffer::new(self.0.factorize_numeric_llt_scratch::<f64>(par, Default::default()).or(self.0.solve_in_place_scratch::<f64>(1, par)));
        let stack = MemStack::new(&mut memory);
        let factor = self.0.factorize_numeric_llt(&mut values, k.as_ref(), Side::Lower, Default::default(), par, stack, Default::default());
        factor.map(|f| f.solve_in_place_with_conj(faer::Conj::No, MatMut::from(rhs.as_mut()), par, stack)).is_ok()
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
            assert_eq!(s.solve_positive(&k, &mut x), shift == 0.0);
            if shift > 0.0 {
                x = rhs;
                s.solve_any(&k, &mut x);
            }
            (0..n).for_each(|i| assert!((x[(i, 0)] - want[(i, 0)]).abs() < 1e-8, "{n} {shift}"));
        }
    }
}
