//! 金屬塑性：von Mises 降伏條件、等向硬化。
//!
//! 每個積分點的算法：先假設這一段的變形全是彈性，算出試探應力；沒超過降伏應力就成立，
//! 超過時把多出來的部分變成塑性應變，讓應力剛好回到降伏面上（radial return）。
//! 切線剛度由同一套公式微分而來，Newton 迭代才會快速收斂。

use crate::{Elastic, Error, Result, Voigt};
use serde::{Deserialize, Serialize};

/// 降伏應力隨等效塑性應變的變化，各點之間是直線，超出最後一點後不再硬化。
///
/// 和 Abaqus 的 `*PLASTIC` 相同：大變形時應填真實應力與對數塑性應變。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Hardening(Vec<[f64; 2]>);

impl Hardening {
    /// `points` 是 [降伏應力, 等效塑性應變]，第一點的塑性應變必須是 0。
    pub fn new(points: Vec<[f64; 2]>) -> Result<Self> {
        let first = points.first().is_some_and(|p| p[0] > 0.0 && p[1] == 0.0);
        let rising = points.windows(2).all(|w| w[1][0] >= w[0][0] && w[1][1] > w[0][1]);
        if first && rising && points.iter().flatten().all(|v| v.is_finite()) { Ok(Self(points)) } else { Err(Error::Hardening) }
    }

    /// 建立時給的 [降伏應力, 等效塑性應變]。
    pub fn points(&self) -> &[[f64; 2]] {
        &self.0
    }

    /// 降伏應力，以及它對塑性應變的斜率。
    pub fn at(&self, strain: f64) -> (f64, f64) {
        match self.0.windows(2).find(|w| strain < w[1][1]) {
            Some(w) => {
                let slope = (w[1][0] - w[0][0]) / (w[1][1] - w[0][1]);
                (w[0][0] + slope * (strain - w[0][1]), slope)
            }
            None => (self.0[self.0.len() - 1][0], 0.0),
        }
    }

    /// 塑性應變從 `from` 開始增加，解出增加多少後應力剛好回到降伏面：
    /// `trial` − 3G Δ = 降伏應力(from + Δ)。
    fn increment(&self, trial: f64, shear: f64, from: f64) -> f64 {
        // 每一段都是直線，逐段找解落在哪一段，不必迭代。
        let mut start = from;
        loop {
            let (yields, slope) = self.at(start);
            let left = trial - 3.0 * shear * (start - from) - yields;
            let step = left / (3.0 * shear + slope);
            match self.0.iter().map(|p| p[1]).find(|&s| s > start) {
                Some(end) if start + step > end => start = end,
                _ => return start + step - from,
            }
        }
    }
}

/// 6×6 切線剛度，對應工程剪應變。
pub type Tangent = [Voigt; 6];

/// 積分點在一段加載之後的狀態。只含偏量，體積部分永遠是彈性的，由元素另外處理。
pub struct Response {
    /// 偏應力。
    pub stress: Voigt,
    pub tangent: Tangent,
    /// 新增的塑性應變，剪應變用工程剪應變。
    pub flow: Voigt,
    /// 等效塑性應變的增量。
    pub increment: f64,
}

/// 由試探彈性應變求應力。`strain` 不必先扣掉體積部分，`plastic` 是目前的等效塑性應變。
pub fn respond(material: &Elastic, hardening: Option<&Hardening>, strain: &Voigt, plastic: f64) -> Response {
    let g = material.shear();
    let mean = (strain[0] + strain[1] + strain[2]) / 3.0;
    let mut stress: Voigt = std::array::from_fn(|i| if i < 3 { 2.0 * g * (strain[i] - mean) } else { g * strain[i] });
    let norm = (0..6).map(|i| if i < 3 { 1.0 } else { 2.0 } * stress[i] * stress[i]).sum::<f64>().sqrt();
    let trial = 1.5f64.sqrt() * norm;

    let (mut flow, mut increment) = ([0.0; 6], 0.0);
    // β 是應力縮小的比例，γ 是沿流動方向再少掉的剛度；彈性時是 1 與 0。
    let (mut beta, mut gamma, mut n) = (1.0, 0.0, [0.0; 6]);
    if let Some(h) = hardening
        // 剛好在降伏面上時，捨入誤差不能算成降伏，否則一開始卸載會用到降伏後的剛度。
        && trial > h.at(plastic).0 * (1.0 + 1e-10)
    {
        increment = h.increment(trial, g, plastic);
        n = stress.map(|s| s / norm);
        beta = 1.0 - 3.0 * g * increment / trial;
        gamma = 1.0 / (1.0 + h.at(plastic + increment).1 / (3.0 * g)) - (1.0 - beta);
        flow = std::array::from_fn(|i| if i < 3 { 1.0 } else { 2.0 } * 1.5f64.sqrt() * increment * n[i]);
        stress.iter_mut().for_each(|s| *s *= beta);
    }
    let tangent = std::array::from_fn(|i| std::array::from_fn(|j| {
        let elastic = match (i, j) {
            _ if i < 3 && j < 3 => 2.0 * g * (f64::from(i == j) - 1.0 / 3.0),
            _ if i == j => g,
            _ => 0.0,
        };
        beta * elastic - 2.0 * g * gamma * n[i] * n[j]
    }));
    Response { stress, tangent, flow, increment }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steel() -> Elastic {
        Elastic::new(210_000.0, 0.3).unwrap()
    }

    #[test]
    fn stress_returns_to_the_yield_surface_across_several_segments() {
        let h = Hardening::new(vec![[250.0, 0.0], [300.0, 0.001], [320.0, 0.01], [320.0, 0.02]]).unwrap();
        for size in [1e-3, 2e-3, 5e-3, 2e-2, 5e-2] {
            let r = respond(&steel(), Some(&h), &[size, -0.4 * size, 0.1 * size, 0.5 * size, 0.2 * size, -0.3 * size], 2e-4);
            let q = crate::mises(&r.stress);
            if r.increment > 0.0 {
                assert!((q - h.at(2e-4 + r.increment).0).abs() < 1e-9, "{size}: {q}");
            } else {
                assert!(q <= h.at(2e-4).0);
            }
            assert!((r.flow[0] + r.flow[1] + r.flow[2]).abs() < 1e-15, "塑性變形不改變體積");
        }
    }

    #[test]
    fn tangent_is_the_derivative_of_stress() {
        let h = Hardening::new(vec![[250.0, 0.0], [400.0, 0.1]]).unwrap();
        for size in [5e-4, 4e-3] {
            let e = [size, -0.4 * size, 0.1 * size, 0.5 * size, 0.2 * size, -0.3 * size];
            let r = respond(&steel(), Some(&h), &e, 0.0);
            for j in 0..6 {
                let at = |d: f64| {
                    let mut e = e;
                    e[j] += d;
                    respond(&steel(), Some(&h), &e, 0.0).stress
                };
                let (a, b) = (at(1e-8), at(-1e-8));
                for i in 0..6 {
                    let want = (a[i] - b[i]) / 2e-8;
                    assert!((r.tangent[i][j] - want).abs() < 1.0, "{size} {i}{j}: {} {want}", r.tangent[i][j]);
                }
            }
        }
    }

    #[test]
    fn bad_tables_are_rejected() {
        for bad in [vec![], vec![[250.0, 0.1]], vec![[0.0, 0.0]], vec![[250.0, 0.0], [200.0, 0.1]], vec![[250.0, 0.0], [300.0, 0.0]], vec![[f64::NAN, 0.0]]] {
            assert_eq!(Hardening::new(bad), Err(Error::Hardening));
        }
    }

    #[test]
    fn at_interpolates_and_then_stays_flat() {
        let h = Hardening::new(vec![[250.0, 0.0], [300.0, 0.01], [320.0, 0.03]]).unwrap();
        assert_eq!(h.at(0.0), (250.0, 5000.0));
        let (stress, slope) = h.at(0.02);
        assert!((stress - 310.0).abs() < 1e-9 && (slope - 1000.0).abs() < 1e-9);
        assert_eq!(h.at(0.5), (320.0, 0.0));
    }

    #[test]
    fn increment_lands_on_the_yield_surface() {
        let h = Hardening::new(vec![[250.0, 0.0], [300.0, 0.01], [320.0, 0.03]]).unwrap();
        // 3G = 10000，一段之內可以手算：(290 − 250) / (10000 + 5000)。
        let g = 10_000.0 / 3.0;
        assert!((h.increment(290.0, g, 0.0) - 40.0 / 15_000.0).abs() < 1e-12);
        // 跨過好幾段、從已經有塑性應變的地方開始。
        for (trial, from) in [(450.0, 0.0), (900.0, 0.0), (900.0, 0.005), (900.0, 0.2)] {
            let d = h.increment(trial, g, from);
            assert!(d > 0.0 && (trial - 3.0 * g * d - h.at(from + d).0).abs() < 1e-9, "{trial} {from}");
        }
    }

    /// 從降伏面上開始卸載，要用彈性的剛度。
    #[test]
    fn respond_is_elastic_exactly_on_the_yield_surface() {
        let h = Hardening::new(vec![[250.0, 0.0], [400.0, 0.1]]).unwrap();
        let shear = 250.0 / 3f64.sqrt() / steel().shear();
        let at = |size: f64| respond(&steel(), Some(&h), &[0.0, 0.0, 0.0, size * shear, 0.0, 0.0], 0.0);
        let r = at(1.0 + 1e-13);
        assert_eq!((r.increment, r.tangent[3][3]), (0.0, steel().shear()));
        assert!(at(1.0 + 1e-6).increment > 0.0);
    }

    #[test]
    fn respond_is_elastic_without_hardening() {
        let e = [0.02, -0.01, 0.03, 0.01, 0.02, 0.03];
        let r = respond(&steel(), None, &e, 0.0);
        let full = steel().stress(&e);
        let mean = (full[0] + full[1] + full[2]) / 3.0;
        for i in 0..6 {
            let want = if i < 3 { full[i] - mean } else { full[i] };
            assert!((r.stress[i] - want).abs() < 1e-9);
        }
        assert_eq!((r.increment, r.flow), (0.0, [0.0; 6]));
    }

    #[test]
    fn points_return_the_input() {
        let table = vec![[250.0, 0.0], [400.0, 0.1]];
        assert_eq!(Hardening::new(table.clone()).unwrap().points(), table);
    }
}
