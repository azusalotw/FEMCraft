//! 決定每條邊切幾份。
//!
//! 長方體裡平行的 4 條邊、相鄰塊共用的邊，份數必須相同，所以先把有關聯的邊歸成同一組。
//! 柱體的端面從各邊中點分開，兩半可以不同份，因此分組以「半條邊」為單位：
//! 端面第 i-1 邊的後半，和第 i+1 邊的前半，中間隔著第 i 條輻線，份數必須相同。

use crate::{Seeds, shape::Shape, tolerance};
use fem_geom::{OrientedEdge, P3, Solid, same_edge};

/// 一塊實體每條邊的分割。
pub struct Divisions(Vec<Edge>);

struct Edge {
    /// 前半與後半的份數。
    halves: [usize; 2],
    /// 節點的弧長比例，由 0 到 1。
    at: Vec<f64>,
}

impl Divisions {
    pub fn count(&self, e: OrientedEdge) -> usize {
        self.0[e.edge].halves.iter().sum()
    }

    /// 前半與後半的份數，依 `e` 的方向。
    pub fn halves(&self, e: OrientedEdge) -> [usize; 2] {
        let [a, b] = self.0[e.edge].halves;
        if e.forward { [a, b] } else { [b, a] }
    }

    /// 節點位置的弧長比例，依 `e` 的方向由 0 到 1。
    pub fn positions(&self, e: OrientedEdge) -> Vec<f64> {
        let at = &self.0[e.edge].at;
        if e.forward { at.clone() } else { at.iter().rev().map(|t| 1.0 - t).collect() }
    }
}

/// 一條邊上必須有節點的位置。
struct Breaks {
    /// 弧長比例，含 0 和 1。
    at: Vec<f64>,
    /// 分成兩半的位置是 `at` 的第幾個；不需要分的邊沒有。
    middle: Option<usize>,
    length: f64,
    /// 從哪一端開始分配。相鄰兩塊看同一條邊的方向可能相反，要用位置決定才會分得一樣。
    from_start: bool,
}

impl Breaks {
    fn new(solid: &Solid, edge: usize, points: &[P3], split: bool) -> Self {
        let tol = tolerance(solid);
        let mut at: Vec<f64> = points.iter().filter_map(|&p| solid.edge_fraction(edge, p, 10.0 * tol)).chain([0.0, 1.0]).collect();
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| *a - *b < 1e-6);
        *at.last_mut().unwrap_or(&mut 1.0) = 1.0;
        let middle = split.then(|| {
            // 中央附近已經有點時就用它，否則加上中點。
            let near = |t: f64| (t - 0.5).abs();
            let best = (1..at.len() - 1).min_by(|&a, &b| near(at[a]).total_cmp(&near(at[b])));
            best.filter(|&i| near(at[i]) < 0.25).unwrap_or_else(|| {
                let i = at.partition_point(|&t| t < 0.5);
                at.insert(i, 0.5);
                i
            })
        });
        let [p, q] = solid.edges()[edge].vertices.map(|v| solid.vertices()[v]);
        let from_start = (0..3).map(|i| p[i] - q[i]).find(|d| d.abs() > tol).is_none_or(|d| d < 0.0);
        Self { at, middle, length: solid.edge_length(edge), from_start }
    }

    /// 前半、後半（或整條、空）各段的長度。
    fn segments(&self) -> [Vec<f64>; 2] {
        let all: Vec<f64> = self.at.windows(2).map(|w| (w[1] - w[0]) * self.length).collect();
        let (a, b) = all.split_at(self.middle.unwrap_or(all.len()));
        [a.to_vec(), b.to_vec()]
    }

    /// 兩半的份數分別分給各段，算出所有節點位置。
    fn place(&self, counts: [usize; 2]) -> Vec<f64> {
        let [a, b] = self.segments();
        let shares = [share(counts[0], &a, self.from_start), share(counts[1], &b, self.from_start)].concat();
        let mut out = vec![0.0];
        for (w, n) in self.at.windows(2).zip(shares) {
            out.extend((1..=n).map(|i| if i == n { w[1] } else { w[0] + (w[1] - w[0]) * i as f64 / n as f64 }));
        }
        out
    }
}

/// 把 `n` 份分給各段：每段至少一份，其餘逐份給目前元素最長的那段。
fn share(n: usize, lengths: &[f64], from_start: bool) -> Vec<usize> {
    let mut out = vec![1; lengths.len()];
    let order: Vec<usize> = if from_start { (0..lengths.len()).collect() } else { (0..lengths.len()).rev().collect() };
    for _ in lengths.len()..n {
        let mut best = order[0];
        for &i in &order[1..] {
            // 差異在捨入誤差內視為一樣長，保留先看到的。
            if lengths[i] / out[i] as f64 > lengths[best] / out[best] as f64 * (1.0 + 1e-9) {
                best = i;
            }
        }
        out[best] += 1;
    }
    out
}

struct Groups(Vec<usize>);

impl Groups {
    fn new(n: usize) -> Self {
        Self((0..n).collect())
    }

    fn root(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }

    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.root(a), self.root(b));
        self.0[a] = b;
    }
}

/// 從第幾條邊開始編號、整條邊的分組、半條邊的分組。
struct Links {
    start: Vec<usize>,
    whole: Groups,
    half: Groups,
    /// 中點必須有節點的邊。
    must_split: Vec<usize>,
}

impl Links {
    /// 兩條邊的分割必須完全相同。
    fn same(&mut self, (p, e): (usize, OrientedEdge), (q, f): (usize, OrientedEdge)) {
        let (a, b) = (self.start[p] + e.edge, self.start[q] + f.edge);
        self.whole.join(a, b);
        for h in 0..2 {
            self.half.join(2 * a + usize::from((h == 1) == e.forward), 2 * b + usize::from((h == 1) == f.forward));
        }
    }

    fn half_id(&self, p: usize, e: OrientedEdge, second: bool) -> usize {
        2 * (self.start[p] + e.edge) + usize::from(second == e.forward)
    }

    /// n 邊形從各邊中點分成 n 個四邊形；`ring` 是依序的邊。
    fn polygon(&mut self, p: usize, ring: &[OrientedEdge]) {
        let n = ring.len();
        for i in 0..n {
            let (before, after) = (self.half_id(p, ring[(i + n - 1) % n], true), self.half_id(p, ring[(i + 1) % n], false));
            self.half.join(before, after);
            self.must_split.push(self.start[p] + ring[i].edge);
        }
    }

    fn new(solids: &[&Solid]) -> Self {
        let mut start = vec![0];
        for s in solids {
            start.push(start[start.len() - 1] + s.edges().len());
        }
        let total = start[solids.len()];
        Self { start, whole: Groups::new(total), half: Groups::new(2 * total), must_split: Vec::new() }
    }
}

/// 實體網格的份數。
pub fn divide(solids: &[&Solid], shapes: &[Shape], seeds: &Seeds) -> Vec<Divisions> {
    let mut links = Links::new(solids);
    for (p, shape) in shapes.iter().enumerate() {
        match shape {
            Shape::Block(b) => {
                for axis in &b.edges {
                    (1..4).for_each(|i| links.same((p, axis[0]), (p, axis[i])));
                }
            }
            Shape::Prism(s) => {
                links.polygon(p, &s.bottom);
                for i in 0..s.bottom.len() {
                    links.same((p, s.bottom[i]), (p, s.top[i]));
                    links.same((p, s.sides[0]), (p, s.sides[i]));
                }
            }
        }
    }
    settle(solids, links, seeds)
}

/// 面網格的份數；`rings` 是 (塊, 依序的邊)。四邊形的對邊要相同，其他多邊形從中點分開。
pub fn divide_faces(solids: &[&Solid], rings: &[(usize, Vec<OrientedEdge>)], seeds: &Seeds) -> Vec<Divisions> {
    let mut links = Links::new(solids);
    for (p, ring) in rings {
        if let &[a, b, c, d] = ring.as_slice() {
            let back = |e: OrientedEdge| OrientedEdge { forward: !e.forward, ..e };
            links.same((*p, a), (*p, back(c)));
            links.same((*p, b), (*p, back(d)));
        } else {
            links.polygon(*p, ring);
        }
    }
    settle(solids, links, seeds)
}

/// 加上相鄰塊共用的邊，再決定每一組的份數。
fn settle(solids: &[&Solid], mut links: Links, seeds: &Seeds) -> Vec<Divisions> {
    let total = links.start[solids.len()];
    let forward = |edge: usize| OrientedEdge { edge, forward: true };
    for p in 0..solids.len() {
        for q in p + 1..solids.len() {
            let tol = tolerance(solids[p]).max(tolerance(solids[q]));
            for a in 0..solids[p].edges().len() {
                for b in 0..solids[q].edges().len() {
                    if let Some(same) = same_edge(solids[p], a, solids[q], b, tol) {
                        links.same((p, forward(a)), (q, OrientedEdge { edge: b, forward: same }));
                    }
                }
            }
        }
    }

    let mut split = vec![false; total];
    for e in std::mem::take(&mut links.must_split) {
        split[links.whole.root(e)] = true;
    }
    let breaks: Vec<Vec<Breaks>> = solids.iter().enumerate().map(|(p, s)| {
        (0..s.edges().len()).map(|e| {
            let split = split[links.whole.root(links.start[p] + e)];
            Breaks::new(s, e, &seeds.points, split)
        }).collect()
    }).collect();
    // 每一組取需要最多份的邊，元素才不會大於指定大小；有指定份數時以指定的為準，但每段至少一份。
    // 減一點點，避免 10 / 2 因捨入變成 5.0000001 而多切一份。
    let by_size = |l: &f64| (l / seeds.size - 1e-6).ceil().max(1.0) as usize;
    let sum = |lengths: &[f64]| lengths.iter().map(by_size).fold(0, usize::saturating_add);
    #[derive(Clone, Copy, Default)]
    struct Want {
        asked: usize,
        sized: usize,
        least: usize,
    }
    impl Want {
        fn count(self) -> usize {
            if self.asked > 0 { self.asked.max(self.least) } else { self.sized }
        }
    }
    let raise = |w: &mut Want, asked: usize, lengths: &[f64]| {
        w.asked = w.asked.max(asked);
        w.sized = w.sized.max(sum(lengths));
        w.least = w.least.max(lengths.len());
    };
    let (mut whole, mut half) = (vec![Want::default(); total], vec![Want::default(); 2 * total]);
    for (p, edges) in breaks.iter().enumerate() {
        for (e, b) in edges.iter().enumerate() {
            let id = links.start[p] + e;
            let asked = seeds.edges.get(&(p, e)).copied().unwrap_or(0);
            let segments = b.segments();
            if b.middle.is_some() {
                for (h, lengths) in segments.iter().enumerate() {
                    raise(&mut half[links.half.root(2 * id + h)], asked.div_ceil(2), lengths);
                }
            } else {
                raise(&mut whole[links.whole.root(id)], asked, &segments[0]);
            }
        }
    }
    breaks.iter().enumerate().map(|(p, edges)| {
        Divisions(edges.iter().enumerate().map(|(e, b)| {
            let id = links.start[p] + e;
            let counts = if b.middle.is_some() {
                [0, 1].map(|h| half[links.half.root(2 * id + h)].count())
            } else {
                [whole[links.whole.root(id)].count(), 0]
            };
            // 份數大到會被拒絕時不必真的排節點，避免先把記憶體用光。
            let at = if counts[0].saturating_add(counts[1]) > crate::MAX_ELEMENTS { Vec::new() } else { b.place(counts) };
            Edge { halves: counts, at }
        }).collect())
    }).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shares_do_not_depend_on_direction() {
        assert_eq!(share(5, &[10.0, 10.0], true), [3, 2]);
        assert_eq!(share(5, &[10.0, 10.0], false), [2, 3]);
        assert_eq!(share(6, &[30.0, 10.0, 20.0], true), [3, 1, 2]);
        assert_eq!(share(1, &[7.0], true), [1]);
        assert!(share(0, &[], true).is_empty());
    }
}
