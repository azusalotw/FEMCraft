//! 決定每條邊切幾份。
//!
//! 長方體裡平行的 4 條邊、相鄰塊共用的邊，份數必須相同，所以先把有關聯的邊歸成同一組。
//! 柱體的端面從各邊中點分開，兩半可以不同份，因此分組以「半條邊」為單位：
//! 端面第 i-1 邊的後半，和第 i+1 邊的前半，中間隔著第 i 條輻線，份數必須相同。

use crate::{Seeds, body::Body, shape::Shape};
use fem_geom::{OrientedEdge, P3, Solid};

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
    fn new<B: Body>(solid: &B, edge: usize, points: &[P3], split: bool) -> Self {
        let tol = solid.tolerance();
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
        let [p, q] = solid.edge_ends(edge);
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

/// 有關聯的編號歸成同一組。
pub struct Groups(Vec<usize>);

impl Groups {
    pub fn new(n: usize) -> Self {
        Self((0..n).collect())
    }

    pub fn root(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }

    pub fn join(&mut self, a: usize, b: usize) {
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

    fn new<B: Body>(solids: &[&B]) -> Self {
        let mut start = vec![0];
        for s in solids {
            start.push(start[start.len() - 1] + s.edge_count());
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
pub fn divide_faces<B: Body>(solids: &[&B], rings: &[(usize, Vec<OrientedEdge>)], seeds: &Seeds) -> Vec<Divisions> {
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
fn settle<B: Body>(solids: &[&B], mut links: Links, seeds: &Seeds) -> Vec<Divisions> {
    let total = links.start[solids.len()];
    let forward = |edge: usize| OrientedEdge { edge, forward: true };
    for p in 0..solids.len() {
        for q in p + 1..solids.len() {
            let tol = solids[p].tolerance().max(solids[q].tolerance());
            for a in 0..solids[p].edge_count() {
                for b in 0..solids[q].edge_count() {
                    if let Some(same) = solids[p].same_edge(a, solids[q], b, tol) {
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
        (0..s.edge_count()).map(|e| {
            let split = split[links.whole.root(links.start[p] + e)];
            Breaks::new(*s, e, &seeds.points, split)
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
    use crate::{shape::classify, testing::{brick, cut, edge_at, face_at, triangle, wedge}};

    #[test]
    fn shares_do_not_depend_on_direction() {
        assert_eq!(share(5, &[10.0, 10.0], true), [3, 2]);
        assert_eq!(share(5, &[10.0, 10.0], false), [2, 3]);
        assert_eq!(share(6, &[30.0, 10.0, 20.0], true), [3, 1, 2]);
        assert_eq!(share(1, &[7.0], true), [1]);
        assert!(share(0, &[], true).is_empty());
    }

    fn forward(edge: usize) -> OrientedEdge {
        OrientedEdge { edge, forward: true }
    }

    fn back(edge: usize) -> OrientedEdge {
        OrientedEdge { edge, forward: false }
    }

    fn uneven() -> Divisions {
        Divisions(vec![Edge { halves: [2, 1], at: vec![0.0, 0.2, 0.5, 1.0] }])
    }

    #[test]
    fn divisions_count_both_halves() {
        assert_eq!((uneven().count(forward(0)), uneven().count(back(0))), (3, 3));
    }

    #[test]
    fn divisions_swap_with_the_direction() {
        assert_eq!((uneven().halves(forward(0)), uneven().halves(back(0))), ([2, 1], [1, 2]));
        assert_eq!(uneven().positions(forward(0)), [0.0, 0.2, 0.5, 1.0]);
        assert_eq!(uneven().positions(back(0)), [0.0, 0.5, 0.8, 1.0]);
    }

    /// `brick` 沿 x 的邊，長 4；回傳各點的 x 座標。
    fn breaks(points: &[f64], split: bool) -> (Breaks, Vec<f64>) {
        let b = brick();
        let e = edge_at(&b, [2.0, 0.0, 0.0]);
        let points: Vec<P3> = points.iter().map(|&x| [x, 0.0, 0.0]).collect();
        let found = Breaks::new(&b, e, &points, split);
        let mut x: Vec<f64> = b.edge_points(e, &found.at).iter().map(|p| p[0]).collect();
        x.sort_by(f64::total_cmp);
        (found, x)
    }

    fn close(got: &[f64], want: &[f64]) {
        assert!(got.len() == want.len() && got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-9), "得到 {got:?}，應為 {want:?}");
    }

    #[test]
    fn breaks_new_collects_points_on_the_edge() {
        let (b, x) = breaks(&[1.0, 1.0, 9.0], false);
        close(&x, &[0.0, 1.0, 4.0]);
        assert!(b.middle.is_none() && (b.length - 4.0).abs() < 1e-9);
        // 需要分成兩半時，沒有靠近中央的點就加上中點。
        let (b, x) = breaks(&[0.5], true);
        close(&x, &[0.0, 0.5, 2.0, 4.0]);
        assert_eq!(b.at[b.middle.unwrap()], 0.5);
        let (b, x) = breaks(&[1.8], true);
        close(&x, &[0.0, 1.8, 4.0]);
        assert_eq!(b.middle, Some(1));
    }

    #[test]
    fn breaks_segments_split_at_the_middle() {
        let b = |middle| Breaks { at: vec![0.0, 0.25, 0.5, 1.0], middle, length: 8.0, from_start: true };
        assert_eq!(b(None).segments(), [vec![2.0, 2.0, 4.0], vec![]]);
        assert_eq!(b(Some(2)).segments(), [vec![2.0, 2.0], vec![4.0]]);
    }

    #[test]
    fn breaks_place_divides_each_segment_evenly() {
        let b = Breaks { at: vec![0.0, 0.5, 1.0], middle: Some(1), length: 8.0, from_start: true };
        assert_eq!(b.place([1, 2]), [0.0, 0.5, 0.75, 1.0]);
        let b = Breaks { middle: None, ..b };
        assert_eq!(b.place([3, 0]), [0.0, 0.25, 0.5, 1.0]);
    }

    #[test]
    fn groups_join_transitively() {
        let mut g = Groups::new(5);
        assert!((0..5).all(|i| g.root(i) == i));
        g.join(0, 1);
        g.join(3, 4);
        g.join(1, 3);
        assert!([1, 3, 4].iter().all(|&i| g.root(i) == g.root(0)));
        assert_ne!(g.root(2), g.root(0));
    }

    #[test]
    fn links_new_numbers_edges_across_parts() {
        let (a, b) = (brick(), wedge());
        let l = Links::new(&[&a, &b]);
        assert_eq!((l.start, l.whole.0.len(), l.half.0.len()), (vec![0, 12, 21], 21, 42));
    }

    #[test]
    fn links_half_id_follows_the_direction() {
        let (a, b) = (brick(), wedge());
        let l = Links::new(&[&a, &b]);
        assert_eq!([forward(3), back(3)].map(|e| [l.half_id(1, e, false), l.half_id(1, e, true)]), [[30, 31], [31, 30]]);
    }

    #[test]
    fn links_same_matches_halves_by_direction() {
        let b = brick();
        let mut l = Links::new(&[&b]);
        l.same((0, forward(0)), (0, forward(1)));
        l.same((0, forward(0)), (0, back(2)));
        assert!(l.whole.root(0) == l.whole.root(1) && l.whole.root(0) == l.whole.root(2));
        assert!(l.half.root(0) == l.half.root(2) && l.half.root(0) == l.half.root(5), "方向相反時前後半對調");
        assert_ne!(l.half.root(0), l.half.root(1));
    }

    #[test]
    fn links_polygon_joins_across_each_spoke() {
        let b = brick();
        let mut l = Links::new(&[&b]);
        l.polygon(0, &[forward(0), forward(1), forward(2)]);
        assert_eq!(l.must_split, [0, 1, 2]);
        // 第 1 邊的輻線：第 0 邊後半與第 2 邊前半。
        assert_eq!(l.half.root(1), l.half.root(4));
        assert_ne!(l.half.root(0), l.half.root(1));
    }

    #[test]
    fn divide_gives_parallel_edges_the_same_count() {
        let b = brick();
        let shapes = [classify(&b).ok().unwrap()];
        let mut seeds = Seeds::size(1.0);
        let count = |d: &Divisions, p: P3| d.count(forward(edge_at(&b, p)));
        let d = divide(&[&b], &shapes, &seeds).remove(0);
        assert_eq!([[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 0.5]].map(|p| count(&d, p)), [4, 2, 1]);
        seeds.edges.insert((0, edge_at(&b, [2.0, 0.0, 0.0])), 7);
        let d = divide(&[&b], &shapes, &seeds).remove(0);
        assert_eq!((count(&d, [2.0, 2.0, 1.0]), count(&d, [0.0, 1.0, 0.0])), (7, 2));
    }

    #[test]
    fn divide_splits_prism_ends_in_halves() {
        let w = wedge();
        let d = divide(&[&w], &[classify(&w).ok().unwrap()], &Seeds::size(1.0)).remove(0);
        // 高度 3，不必從中點分開；底邊分成兩半，而且每半至少一份。
        assert_eq!(d.halves(forward(edge_at(&w, [2.0, 2.0, 1.5]))), [3, 0]);
        let base = d.halves(forward(edge_at(&w, [1.0, 1.0, 0.0])));
        assert!(base.iter().all(|&n| n >= 2), "斜邊長 2.83：{base:?}");
    }

    #[test]
    fn divide_faces_only_links_the_given_rings() {
        let b = brick();
        let top = b.faces()[face_at(&b, [2.0, 1.0, 1.0])].loops[0].clone();
        let mut seeds = Seeds::size(1.0);
        seeds.edges.insert((0, edge_at(&b, [2.0, 0.0, 1.0])), 6);
        let d = divide_faces(&[&b], &[(0, top)], &seeds).remove(0);
        let count = |p: P3| d.count(forward(edge_at(&b, p)));
        assert_eq!([[2.0, 2.0, 1.0], [2.0, 0.0, 0.0]].map(count), [6, 4]);
        // 三角形的面從中點分開。
        let w = wedge();
        let end = w.faces()[triangle(&w)].loops[0].clone();
        let d = divide_faces(&[&w], &[(0, end.clone())], &Seeds::size(1.0)).remove(0);
        assert!(end.iter().all(|&e| d.halves(e).iter().all(|&n| n > 0)));
    }

    #[test]
    fn settle_links_edges_shared_by_neighbours() {
        let parts = cut(&[brick()], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let solids: Vec<&Solid> = parts.iter().collect();
        let shared = [1.0, 1.0, 0.0];
        let mut seeds = Seeds::size(1.0);
        seeds.edges.insert((0, edge_at(&parts[0], shared)), 5);
        let d = settle(&solids, Links::new(&solids), &seeds);
        assert_eq!(d[1].count(forward(edge_at(&parts[1], shared))), 5);
        // 指定的份數比必要的段數少時，以段數為準。
        let seeds = Seeds { points: vec![[1.0, 0.5, 0.0], [1.0, 1.5, 0.0]], edges: [((0, edge_at(&parts[0], shared)), 1)].into(), ..Seeds::size(9.0) };
        let d = settle(&solids, Links::new(&solids), &seeds);
        assert_eq!(d[0].count(forward(edge_at(&parts[0], shared))), 3);
    }
}
