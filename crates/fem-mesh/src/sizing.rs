//! 各處的元素大小：平常是使用者給的大小，彎得厲害或指定了份數的地方較小，離開後逐漸變大。

use fem_geom::{P3, TriMesh, distance};
use std::collections::HashMap;

/// 每離開 1 mm，元素最多變大多少。
const GROWTH: f64 = 0.4;
/// 彎曲處最小是整體大小的幾倍，和 Abaqus 的 curvature control 預設值相同。
const SMALLEST: f64 = 0.1;
/// 弧的半徑乘上它就是元素邊長，一整圈 8 個（和 Abaqus 的預設值相同）。
const ARC: f64 = 0.765_366_864_730_179_6;

/// 這一點的元素要這麼小。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Source {
    pub at: P3,
    pub size: f64,
}

pub struct Sizing {
    base: f64,
    sources: Vec<Source>,
    /// 每一格裡會受哪些來源影響，格子的邊長是 `base`。
    cells: HashMap<[i64; 3], Vec<usize>>,
}

impl Sizing {
    /// `base` 是平常的大小。
    pub fn new(base: f64, mut wanted: Vec<Source>) -> Self {
        let mut out = Self { base, sources: Vec::new(), cells: HashMap::new() };
        wanted.retain(|s| s.size < 0.95 * base);
        wanted.sort_by(|a, b| a.size.total_cmp(&b.size));
        for s in wanted {
            // 附近已經有差不多小的來源時不必再加。
            if out.at(s.at) > 1.3 * s.size {
                out.add(s);
            }
        }
        out
    }

    fn key(&self, p: P3) -> [i64; 3] {
        p.map(|c| (c / self.base).floor() as i64)
    }

    fn add(&mut self, s: Source) {
        let reach = (self.base - s.size) / GROWTH;
        let (lo, hi) = (self.key(s.at.map(|c| c - reach)), self.key(s.at.map(|c| c + reach)));
        for i in lo[0]..=hi[0] {
            for j in lo[1]..=hi[1] {
                for k in lo[2]..=hi[2] {
                    self.cells.entry([i, j, k]).or_default().push(self.sources.len());
                }
            }
        }
        self.sources.push(s);
    }

    pub fn at(&self, p: P3) -> f64 {
        let near = self.cells.get(&self.key(p)).into_iter().flatten().map(|&i| self.sources[i]);
        near.map(|s| s.size + GROWTH * distance(s.at, p)).fold(self.base, f64::min)
    }

    /// 沿著折線切成元素時，節點的弧長比例（含 0 和 1）。`least` 是最少幾份。
    pub fn along(&self, line: &[P3], least: usize) -> Vec<f64> {
        // 需要的份數是 ∫ ds / 大小。
        let (mut total, mut reached) = (0.0, vec![[0.0, 0.0]]);
        for w in line.windows(2) {
            let length = distance(w[0], w[1]);
            let steps = (4.0 * length / self.at(w[0]).min(self.at(w[1])).min(self.base)).ceil().clamp(1.0, 1e5) as usize;
            for i in 0..steps {
                let t = (i as f64 + 0.5) / steps as f64;
                let p = std::array::from_fn(|a| w[0][a] + t * (w[1][a] - w[0][a]));
                let part = length / steps as f64;
                total += part;
                let count = reached[reached.len() - 1][1] + part / self.at(p);
                reached.push([total, count]);
            }
        }
        let all = reached[reached.len() - 1][1];
        // 減一點點，避免剛好整除時因捨入多切一份。
        let n = ((all - 1e-6).ceil().max(1.0) as usize).max(least);
        let mut out = vec![0.0];
        for i in 1..n {
            let want = all * i as f64 / n as f64;
            let k = reached.partition_point(|r| r[1] < want).clamp(1, reached.len() - 1);
            let (a, b) = (reached[k - 1], reached[k]);
            out.push((a[0] + (b[0] - a[0]) * (want - a[1]) / (b[1] - a[1])) / total);
        }
        out.push(1.0);
        out
    }
}

/// 由顯示用的三角網格找出彎曲的地方。
pub fn curved(mesh: &TriMesh, base: f64) -> Vec<Source> {
    let mut out = Vec::new();
    for t in &mesh.triangles {
        for (i, j) in [(0, 1), (1, 2), (2, 0)] {
            let [a, b] = [t[i], t[j]].map(|v| v as usize);
            if a > b {
                continue;
            }
            let turn = distance(mesh.normals[a], mesh.normals[b]);
            let length = distance(mesh.positions[a], mesh.positions[b]);
            // 平面，或幾乎不彎。
            if turn < 1e-3 {
                continue;
            }
            // 三角形可能很長，只有兩端有點，所以對面的頂點也要放。
            let size = (ARC * length / turn).max(SMALLEST * base);
            if size < base {
                let c = t[3 - i - j] as usize;
                let far = distance(mesh.positions[c], mesh.positions[a]);
                let steps = (far / size).ceil().clamp(1.0, 1000.0) as usize;
                out.extend((0..=steps).map(|k| Source {
                    at: std::array::from_fn(|x| mesh.positions[a][x] + (mesh.positions[c][x] - mesh.positions[a][x]) * k as f64 / steps as f64),
                    size,
                }));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn one() -> Sizing {
        Sizing::new(10.0, vec![Source { at: [0.0; 3], size: 2.0 }])
    }

    #[test]
    fn new_drops_sources_that_change_nothing() {
        let at = |x: f64, size: f64| Source { at: [x, 0.0, 0.0], size };
        let s = Sizing::new(10.0, vec![at(0.0, 9.9), at(1.0, 2.2), at(0.0, 2.0), at(9.0, 2.0)]);
        assert_eq!(s.sources, [at(0.0, 2.0), at(9.0, 2.0)]);
        assert_eq!(s.at([500.0; 3]), 10.0);
    }

    #[test]
    fn at_grows_with_distance_up_to_the_base() {
        let s = one();
        assert_eq!(s.at([0.0; 3]), 2.0);
        assert!((s.at([0.0, 5.0, 0.0]) - 4.0).abs() < 1e-12);
        assert_eq!(s.at([0.0, 0.0, -30.0]), 10.0);
    }

    /// 影響範圍內的每一格都要登記。
    #[test]
    fn add_covers_every_cell_in_reach() {
        let s = one();
        assert_eq!(s.key([-0.1, 0.0, 19.9]), [-1, 0, 1]);
        for x in -19..=19 {
            let p = [f64::from(x), 0.0, 0.0];
            assert!((s.at(p) - (2.0 + 0.4 * p[0].abs())).abs() < 1e-12);
        }
    }

    #[test]
    fn along_divides_evenly_without_sources() {
        let s = Sizing::new(5.0, Vec::new());
        let line = [[0.0; 3], [20.0, 0.0, 0.0]];
        for (got, want) in s.along(&line, 1).into_iter().zip([0.0, 0.25, 0.5, 0.75, 1.0]) {
            assert!((got - want).abs() < 1e-9);
        }
        assert_eq!(s.along(&line, 6).len(), 7);
        assert_eq!(s.along(&[[0.0; 3], [1.0, 0.0, 0.0]], 1), [0.0, 1.0]);
    }

    #[test]
    fn along_is_finer_near_a_source() {
        let at = one().along(&[[0.0; 3], [100.0, 0.0, 0.0]], 1);
        let first = 100.0 * at[1];
        let last = 100.0 * (1.0 - at[at.len() - 2]);
        assert!((1.5..3.5).contains(&first) && (8.0..=10.5).contains(&last), "{first} {last}");
        assert!(at.is_sorted());
    }

    #[test]
    fn curved_measures_the_radius() {
        // 半徑 3 的圓柱面上，相隔 0.1 弧度的長條。
        let (r, d) = (3.0, 0.1f64);
        let mesh = TriMesh {
            positions: vec![[r, 0.0, 0.0], [r * d.cos(), r * d.sin(), 0.0], [r, 0.0, 20.0]],
            normals: vec![[1.0, 0.0, 0.0], [d.cos(), d.sin(), 0.0], [1.0, 0.0, 0.0]],
            triangles: vec![[0, 1, 2]],
            ..Default::default()
        };
        let found = curved(&mesh, 10.0);
        assert!(found.iter().any(|s| (s.size - ARC * r).abs() < 0.01 && s.at[2] == 20.0));
        assert!(curved(&mesh, 2.0).is_empty(), "本來就夠小");
        assert!(curved(&mesh, 100.0).iter().all(|s| s.size >= 10.0));
        let flat = TriMesh { normals: vec![[0.0, 0.0, 1.0]; 3], ..mesh };
        assert!(curved(&flat, 10.0).is_empty());
    }
}
