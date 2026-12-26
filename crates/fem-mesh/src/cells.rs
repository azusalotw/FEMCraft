//! 把平面上的區域用直線切成一格一格：抽中面後，每塊板都是一個平面區域。
//!
//! 區域的邊界和切過整個區域的直線先在所有交點斷開，再沿著每條線的左側走一圈，圍出每一格。

use fem_geom::OrientedEdge;

pub type P2 = [f64; 2];

pub fn minus(a: P2, b: P2) -> P2 {
    [a[0] - b[0], a[1] - b[1]]
}

pub fn dot(a: P2, b: P2) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

pub fn cross(a: P2, b: P2) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

pub fn gap(a: P2, b: P2) -> f64 {
    minus(a, b)[0].hypot(minus(a, b)[1])
}

pub fn blend(a: P2, b: P2, t: f64) -> P2 {
    [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
}

/// 無限長的直線。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    pub at: P2,
    /// 單位向量。
    pub along: P2,
}

impl Line {
    pub fn new(at: P2, along: P2) -> Self {
        let len = along[0].hypot(along[1]);
        Self { at, along: along.map(|c| c / len) }
    }

    /// 點在線的左側為正。
    pub fn side(&self, p: P2) -> f64 {
        cross(self.along, minus(p, self.at))
    }

    pub fn position(&self, p: P2) -> f64 {
        dot(self.along, minus(p, self.at))
    }

    pub fn point(&self, t: f64) -> P2 {
        [self.at[0] + t * self.along[0], self.at[1] + t * self.along[1]]
    }

    /// 平行時沒有交點。
    pub fn meet(&self, other: &Line) -> Option<P2> {
        let sin = cross(self.along, other.along);
        (sin.abs() > 1e-9).then(|| self.point(cross(minus(other.at, self.at), other.along) / sin))
    }

    pub fn perpendicular(&self, at: P2) -> Self {
        Self { at, along: [-self.along[1], self.along[0]] }
    }
}

/// 折線。直線只有兩個點，曲線用很多點近似。
pub type Path = Vec<P2>;

/// 點在折線上的位置（第幾段加上段內比例）與距離。
pub fn locate(path: &[P2], p: P2) -> (f64, f64) {
    path.windows(2).enumerate().map(|(i, w)| {
        let d = minus(w[1], w[0]);
        let t = (dot(minus(p, w[0]), d) / dot(d, d)).clamp(0.0, 1.0);
        (i as f64 + t, gap(p, blend(w[0], w[1], t)))
    }).fold((0.0, f64::INFINITY), |a, b| if b.1 < a.1 { b } else { a })
}

pub fn at(path: &[P2], t: f64) -> P2 {
    let i = (t.floor() as usize).min(path.len() - 2);
    blend(path[i], path[i + 1], t - i as f64)
}

/// 折線從位置 `a` 到 `b` 的一段。
fn part(path: &[P2], a: f64, b: f64) -> Path {
    let mut out = vec![at(path, a)];
    let inner = (a.floor() as usize + 1)..(b.ceil() as usize);
    out.extend(inner.filter(|&i| i as f64 - a > 1e-6 && b - i as f64 > 1e-6).map(|i| path[i]));
    out.push(at(path, b));
    out
}

/// 折線和直線的交點位置。
fn crossings(path: &[P2], line: &Line, tol: f64) -> Vec<f64> {
    path.windows(2).enumerate().filter_map(|(i, w)| {
        let (a, b) = (line.side(w[0]), line.side(w[1]));
        // 沿著線走的一段沒有單一交點，它的端點由別的線段處理。
        if (a - b).abs() <= tol || a.min(b) > tol || a.max(b) < -tol { None } else { Some(i as f64 + (a / (a - b)).clamp(0.0, 1.0)) }
    }).collect()
}

/// 用射線穿過邊界的次數判斷點是否在區域內。共用的邊出現兩次會抵消。
pub fn inside(outline: &[Path], p: P2) -> bool {
    let hits = outline.iter().flat_map(|path| path.windows(2))
        .filter(|w| (w[0][1] > p[1]) != (w[1][1] > p[1]) && p[0] < w[0][0] + (p[1] - w[0][1]) / (w[1][1] - w[0][1]) * (w[1][0] - w[0][0]))
        .count();
    hits % 2 == 1
}

/// 切好的結果。
#[derive(Clone, Debug, Default)]
pub struct Cells {
    pub vertices: Vec<P2>,
    /// 兩端的頂點，以及中間的形狀。
    pub edges: Vec<([usize; 2], Path)>,
    /// 每一格的邊，逆時針。
    pub rings: Vec<Vec<OrientedEdge>>,
}

impl Cells {
    fn vertex(&mut self, p: P2, tol: f64) -> usize {
        self.vertices.iter().position(|&q| gap(p, q) <= 4.0 * tol).unwrap_or_else(|| {
            self.vertices.push(p);
            self.vertices.len() - 1
        })
    }

    fn add(&mut self, path: Path, tol: f64) {
        let ends = [path[0], path[path.len() - 1]].map(|p| self.vertex(p, tol));
        let middle = at(&path, (path.len() - 1) as f64 / 2.0);
        let known = self.edges.iter().any(|(e, q)| (*e == ends || *e == [ends[1], ends[0]]) && locate(q, middle).1 <= 4.0 * tol);
        if !known && (ends[0] != ends[1] || path.len() > 2) {
            self.edges.push((ends, path));
        }
    }

    /// 沿著 `e` 的方向走的折線。
    pub fn path(&self, e: OrientedEdge) -> Path {
        let mut p = self.edges[e.edge].1.clone();
        if !e.forward {
            p.reverse();
        }
        p
    }

    /// 一格的邊界，首尾相接成一條折線。
    pub fn outline(&self, ring: &[OrientedEdge]) -> Path {
        ring.iter().flat_map(|&e| self.path(e)).collect()
    }

    /// 第 `i` 個角的內角（弧度）。
    pub fn angle(&self, ring: &[OrientedEdge], i: usize) -> f64 {
        let (into, out) = (self.path(ring[(i + ring.len() - 1) % ring.len()]), self.path(ring[i]));
        let (a, b) = (minus(out[1], out[0]), minus(into[into.len() - 2], into[into.len() - 1]));
        cross(a, b).atan2(dot(a, b)).rem_euclid(std::f64::consts::TAU)
    }

    /// 沿每條邊的左側走，圍出所有的格子。
    fn trace(&mut self, keep: impl Fn(P2) -> bool, tol: f64) {
        let half = |i: usize| OrientedEdge { edge: i / 2, forward: i % 2 == 0 };
        let n = 2 * self.edges.len();
        let from = |i: usize| self.edges[i / 2].0[i % 2];
        // 每個頂點出發的半邊，依角度排序。
        let mut leaving = vec![Vec::new(); self.vertices.len()];
        for i in 0..n {
            let p = self.path(half(i));
            let d = minus(p[1], p[0]);
            leaving[from(i)].push((d[1].atan2(d[0]), i));
        }
        leaving.iter_mut().for_each(|l| l.sort_by(|a, b| a.0.total_cmp(&b.0)));
        // 走到頂點後，取回頭那條邊順時針方向的下一條，左側才會是同一格。
        let next = |i: usize| {
            let around = &leaving[from(i ^ 1)];
            let back = around.iter().position(|l| l.1 == i ^ 1).unwrap_or(0);
            around[(back + around.len() - 1) % around.len()].1
        };
        let mut seen = vec![false; n];
        let mut rings = Vec::new();
        for start in 0..n {
            let (mut ring, mut i) = (Vec::new(), start);
            while !seen[i] {
                seen[i] = true;
                ring.push(half(i));
                i = next(i);
            }
            if ring.is_empty() || area(&self.outline(&ring)) <= 0.0 {
                continue;
            }
            // 緊鄰左側的一點在不在區域裡，可以分辨格子和孔。
            let p = self.path(ring[0]);
            let (a, b) = (p[(p.len() - 1) / 2], p[(p.len() - 1) / 2 + 1]);
            let (m, d) = (blend(a, b, 0.5), minus(b, a));
            let step = 100.0 * tol / d[0].hypot(d[1]);
            if keep([m[0] - step * d[1], m[1] + step * d[0]]) {
                rings.push(ring);
            }
        }
        self.rings = rings;
    }
}

/// 封閉折線的面積，逆時針為正。
pub fn area(path: &[P2]) -> f64 {
    (0..path.len()).map(|i| 0.5 * cross(path[i], path[(i + 1) % path.len()])).sum()
}

/// 讓相接的端點完全相同。差一點點時，射線可能剛好從縫隙穿過，內外就會判斷錯。
fn snap(outline: &[Path], tol: f64) -> Vec<Path> {
    let mut known: Vec<P2> = Vec::new();
    let mut fix = |p: &mut P2| match known.iter().find(|&&q| gap(*p, q) <= 4.0 * tol) {
        Some(&q) => *p = q,
        None => known.push(*p),
    };
    let mut out = outline.to_vec();
    for path in &mut out {
        let last = path.len() - 1;
        fix(&mut path[0]);
        fix(&mut path[last]);
    }
    out
}

/// 用 `lines` 把 `outline` 圍成的區域切開。`breaks` 是邊上一定要斷開的點。
pub fn arrange(outline: &[Path], lines: &[Line], breaks: &[P2], tol: f64) -> Cells {
    let outline = &snap(outline, tol)[..];
    let mut out = Cells::default();
    for path in outline {
        let last = (path.len() - 1) as f64;
        let closed = path.len() > 2 && gap(path[0], path[path.len() - 1]) <= tol;
        let on = |p: P2| Some(locate(path, p)).filter(|l| l.1 <= tol).map(|l| l.0);
        let mut cuts: Vec<f64> = lines.iter().flat_map(|l| crossings(path, l, tol)).collect();
        cuts.extend(breaks.iter().filter_map(|&p| on(p)));
        cuts.extend(outline.iter().filter(|o| *o != path).flat_map(|o| [o[0], o[o.len() - 1]]).filter_map(on));
        if !closed || cuts.len() < 2 {
            cuts.extend([0.0, last]);
        }
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|a, b| gap(at(path, *a), at(path, *b)) <= 4.0 * tol && *a - *b < 0.5 * last);
        for w in cuts.windows(2) {
            out.add(part(path, w[0], w[1]), tol);
        }
        // 封閉曲線的起點是任意的，跨過它的一段要接起來。
        if closed && cuts[0] > 0.0 || closed && cuts[cuts.len() - 1] < last {
            let mut p = part(path, cuts[cuts.len() - 1], last);
            p.pop();
            p.extend(part(path, 0.0, cuts[0]));
            p.dedup_by(|a, b| gap(*a, *b) <= tol);
            if p.len() > 1 {
                out.add(p, tol);
            }
        }
    }
    for (i, line) in lines.iter().enumerate() {
        let mut cuts: Vec<f64> = lines.iter().enumerate().filter(|o| o.0 != i).filter_map(|(_, o)| line.meet(o)).map(|p| line.position(p)).collect();
        for path in outline {
            cuts.extend(crossings(path, line, tol).into_iter().map(|t| line.position(at(path, t))));
            cuts.extend(path.iter().filter(|p| line.side(**p).abs() <= tol).map(|p| line.position(*p)));
        }
        cuts.extend(breaks.iter().filter(|p| line.side(**p).abs() <= tol).map(|p| line.position(*p)));
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|a, b| *a - *b <= 4.0 * tol);
        for w in cuts.windows(2) {
            let middle = line.point(0.5 * (w[0] + w[1]));
            if inside(outline, middle) && outline.iter().all(|p| locate(p, middle).1 > 4.0 * tol) {
                out.add(vec![line.point(w[0]), line.point(w[1])], tol);
            }
        }
    }
    out.trace(|p| inside(outline, p), tol);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    const TOL: f64 = 1e-6;

    fn square(size: f64) -> Vec<Path> {
        let c = [[0.0, 0.0], [size, 0.0], [size, size], [0.0, size]];
        (0..4).map(|i| vec![c[i], c[(i + 1) % 4]]).collect()
    }

    /// 順時針的圓，起點在角度 `start`。
    fn circle(centre: P2, r: f64, start: f64) -> Path {
        (0..=128).map(|i| start - TAU * f64::from(i) / 128.0).map(|a| [centre[0] + r * a.cos(), centre[1] + r * a.sin()]).collect()
    }

    fn total(c: &Cells) -> f64 {
        c.rings.iter().map(|r| area(&c.outline(r))).sum()
    }

    #[test]
    fn plane_vectors() {
        let (a, b) = ([3.0, 4.0], [1.0, -2.0]);
        assert_eq!((minus(a, b), dot(a, b), cross(a, b)), ([2.0, 6.0], -5.0, -10.0));
        assert_eq!((gap(a, [0.0; 2]), blend(a, b, 0.25)), (5.0, [2.5, 2.5]));
    }

    #[test]
    fn lines_measure_and_meet() {
        let l = Line::new([1.0, 1.0], [0.0, 5.0]);
        assert_eq!((l.along, l.side([0.0, 9.0]), l.position([7.0, 3.0]), l.point(2.0)), ([0.0, 1.0], 1.0, 2.0, [1.0, 3.0]));
        assert_eq!(l.meet(&Line::new([0.0, 4.0], [1.0, 0.0])), Some([1.0, 4.0]));
        assert_eq!(l.meet(&Line::new([5.0, 0.0], [0.0, -1.0])), None);
        assert_eq!(l.perpendicular([2.0, 2.0]), Line { at: [2.0, 2.0], along: [-1.0, 0.0] });
    }

    #[test]
    fn paths_are_located_and_divided() {
        let p = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0]];
        assert_eq!(locate(&p, [3.0, 1.0]), (1.5, 1.0));
        assert_eq!((at(&p, 0.5), at(&p, 2.0)), ([1.0, 0.0], [2.0, 2.0]));
        assert_eq!(part(&p, 0.5, 1.5), [[1.0, 0.0], [2.0, 0.0], [2.0, 1.0]]);
        assert_eq!(part(&p, 0.0, 1.0), [[0.0, 0.0], [2.0, 0.0]]);
    }

    #[test]
    fn crossings_ignore_segments_along_the_line() {
        let p = [[0.0, 0.0], [2.0, 0.0], [2.0, 2.0]];
        assert_eq!(crossings(&p, &Line::new([0.0, 0.5], [1.0, 0.0]), TOL), [1.25]);
        assert_eq!(crossings(&p, &Line::new([0.0, 0.0], [1.0, 0.0]), TOL), [1.0]);
        assert!(crossings(&p, &Line::new([0.0, 3.0], [1.0, 0.0]), TOL).is_empty());
    }

    #[test]
    fn inside_excludes_holes_and_ignores_shared_edges() {
        let mut o = square(10.0);
        o.push(circle([5.0, 5.0], 2.0, 0.0));
        o = snap(&o, TOL);
        assert!(inside(&o, [1.0, 1.0]) && !inside(&o, [5.0, 5.0]) && !inside(&o, [11.0, 5.0]));
        let mut two = square(10.0);
        let line = vec![[4.0, 0.0], [4.0, 10.0]];
        two.extend([line.clone(), line]);
        assert!(inside(&two, [1.0, 1.0]) && inside(&two, [9.0, 1.0]));
    }

    #[test]
    fn snap_closes_tiny_gaps() {
        let o = snap(&[vec![[0.0, 0.0], [1.0, TOL]], vec![[1.0, 0.0], [TOL, 0.0]], vec![[5.0, 5.0], [6.0, 5.0]]], TOL);
        assert_eq!(o, [vec![[0.0, 0.0], [1.0, TOL]], vec![[1.0, TOL], [0.0, 0.0]], vec![[5.0, 5.0], [6.0, 5.0]]]);
    }

    #[test]
    fn vertices_and_edges_are_not_repeated() {
        let mut c = Cells::default();
        c.add(vec![[0.0, 0.0], [1.0, 0.0]], TOL);
        c.add(vec![[1.0, TOL], [0.0, 0.0]], TOL);
        assert_eq!((c.vertices.len(), c.edges.len()), (2, 1));
        // 兩端相同但走弧線，是另一條邊。
        c.add(vec![[0.0, 0.0], [0.5, 0.5], [1.0, 0.0]], TOL);
        assert_eq!((c.vertices.len(), c.edges.len()), (2, 2));
        assert_eq!(c.vertex([2.0, 0.0], TOL), 2);
        assert_eq!(c.path(OrientedEdge { edge: 0, forward: false }), [[1.0, 0.0], [0.0, 0.0]]);
    }

    #[test]
    fn angles_and_outline_of_a_ring() {
        let c = arrange(&square(2.0), &[], &[[1.0, 0.0]], TOL);
        assert_eq!(c.rings.len(), 1);
        let ring = &c.rings[0];
        assert!((area(&c.outline(ring)) - 4.0).abs() < 1e-12);
        let mut angles: Vec<f64> = (0..5).map(|i| c.angle(ring, i)).collect();
        angles.sort_by(f64::total_cmp);
        assert!(angles[..4].iter().all(|a| (a - FRAC_PI_2).abs() < 1e-9) && (angles[4] - PI).abs() < 1e-9);
    }

    #[test]
    fn area_is_positive_counter_clockwise() {
        let p = [[0.0, 0.0], [3.0, 0.0], [3.0, 2.0], [0.0, 2.0]];
        assert_eq!(area(&p), 6.0);
        assert_eq!(area(&[p[3], p[2], p[1], p[0]]), -6.0);
    }

    #[test]
    fn trace_keeps_only_wanted_cells() {
        let mut c = arrange(&square(2.0), &[Line::new([1.0, 0.0], [0.0, 1.0])], &[], TOL);
        assert_eq!(c.rings.len(), 2);
        c.trace(|p| p[0] < 1.0, TOL);
        assert_eq!(c.rings.len(), 1);
        assert!((total(&c) - 2.0).abs() < 1e-12);
    }

    #[test]
    fn arrange_cuts_across_the_region() {
        let lines = [Line::new([3.0, 0.0], [0.0, 1.0]), Line::new([0.0, 4.0], [1.0, 0.0]), Line::new([0.0, 0.0], [1.0, 0.0])];
        let c = arrange(&square(10.0), &lines, &[], TOL);
        assert_eq!((c.rings.len(), c.vertices.len(), c.edges.len()), (4, 9, 12), "和邊界重合的線不能多出邊");
        assert!(c.rings.iter().all(|r| r.len() == 4));
        assert!((total(&c) - 100.0).abs() < 1e-9);
    }

    /// 圓孔切十字後是四個五邊形，不論圓從哪裡開始。
    #[test]
    fn arrange_opens_holes() {
        for start in [0.0, 0.3, FRAC_PI_2, 4.0] {
            let mut o = square(10.0);
            o.push(circle([5.0, 5.0], 2.0, start));
            let c = arrange(&o, &[Line::new([5.0, 5.0], [1.0, 0.0]), Line::new([5.0, 5.0], [0.0, 1.0])], &[], TOL);
            assert_eq!(c.rings.iter().map(Vec::len).collect::<Vec<_>>(), [5; 4], "{start}");
            assert!((total(&c) - (100.0 - 4.0 * PI)).abs() < 0.02);
        }
    }
}
