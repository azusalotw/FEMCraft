//! 決定每條邊切幾份。
//!
//! 長方體裡平行的 4 條邊、相鄰塊共用的邊，份數必須相同，所以先把有關聯的邊歸成同一組。
//! 柱體的端面從各邊中點分開，兩半可以不同份，因此分組以「半條邊」為單位：
//! 端面第 i-1 邊的後半，和第 i+1 邊的前半，中間隔著第 i 條輻線，份數必須相同。

use crate::{Seeds, shape::Shape, tolerance};
use fem_geom::{OrientedEdge, Solid, same_edge};

/// 一塊實體每條邊的分割。
pub struct Divisions(Vec<Edge>);

#[derive(Clone, Copy)]
struct Edge {
    halves: [usize; 2],
    /// 中點必須有節點，兩半各自均分；否則整條均分。
    split: bool,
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
        let [a, b] = self.halves(e);
        if self.0[e.edge].split {
            (0..=a).map(|i| 0.5 * i as f64 / a as f64).chain((1..=b).map(|i| 0.5 + 0.5 * i as f64 / b as f64)).collect()
        } else {
            (0..=a + b).map(|i| i as f64 / (a + b) as f64).collect()
        }
    }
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
    // 每一組取最長的邊，元素才不會大於指定大小；有指定份數時以指定的為準。
    let (mut length, mut asked) = (vec![0.0f64; total], vec![0usize; total]);
    let mut half_asked = vec![0usize; 2 * total];
    let mut half_length = vec![0.0f64; 2 * total];
    for (p, s) in solids.iter().enumerate() {
        for e in 0..s.edges().len() {
            let id = links.start[p] + e;
            let (root, l) = (links.whole.root(id), s.edge_length(e));
            let want = seeds.edges.get(&(p, e)).copied().unwrap_or(0);
            length[root] = length[root].max(l);
            asked[root] = asked[root].max(want);
            for h in 0..2 {
                let r = links.half.root(2 * id + h);
                half_length[r] = half_length[r].max(0.5 * l);
                half_asked[r] = half_asked[r].max(want.div_ceil(2));
            }
        }
    }
    // 減一點點，避免 10 / 2 因捨入變成 5.0000001 而多切一份。
    let by_size = |l: f64| (l / seeds.size - 1e-6).ceil().max(1.0) as usize;
    solids.iter().enumerate().map(|(p, s)| {
        Divisions((0..s.edges().len()).map(|e| {
            let id = links.start[p] + e;
            let root = links.whole.root(id);
            let split = split[root];
            let halves = if split {
                [0, 1].map(|h| {
                    let r = links.half.root(2 * id + h);
                    if half_asked[r] > 0 { half_asked[r] } else { by_size(half_length[r]) }
                })
            } else {
                let n = if asked[root] > 0 { asked[root] } else { by_size(length[root]) };
                [n.div_ceil(2), n / 2]
            };
            Edge { halves, split }
        }).collect())
    }).collect()
}
