//! 四面體的拓撲：Delaunay 插點、換掉一小群四面體，以及繞著邊與點的查詢。
//!
//! 插點用 Bowyer–Watson 法：拿掉外接球包住新點的四面體，再把空洞的每個面和新點連起來。
//! 正負號用 `robust` 精確判斷。共面或共球的點很常見（平面、規則格子），所以判斷時每個點先挪動極小的距離，
//! `points` 仍保留原本的位置。

use fem_geom::P3;
use robust::{Coord3D, insphere, orient3d};
use std::collections::{HashMap, HashSet};

/// 最前面四個點是包住整個模型的大四面體，不屬於模型。
pub const GHOSTS: usize = 4;
const NONE: usize = usize::MAX;
/// 四面體的四個面，第 i 個面在第 i 個頂點對面。從外側看是逆時針。
pub const FACES: [[usize; 3]; 4] = [[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]];
pub const EDGES: [[usize; 2]; 6] = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];

pub struct Delaunay {
    pub points: Vec<P3>,
    /// 判斷用的位置。
    nudged: Vec<Coord3D<f64>>,
    /// 頂點；已經刪掉的第一個是 `NONE`。
    tets: Vec<[usize; 4]>,
    /// 隔著每個面的鄰居。
    next: Vec<[usize; 4]>,
    free: Vec<usize>,
    /// 每個點的其中一個四面體。
    near: Vec<usize>,
    /// 從哪裡開始找。
    last: usize,
    nudge: f64,
}

pub fn sorted<const N: usize>(mut v: [usize; N]) -> [usize; N] {
    v.sort_unstable();
    v
}

/// 體積的六倍，頂點順序相反時為負。
pub fn volume6(x: [P3; 4]) -> f64 {
    let d = |i: usize| -> P3 { std::array::from_fn(|a| x[i][a] - x[0][a]) };
    let (a, b, c) = (d(1), d(2), d(3));
    a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])
}

impl Delaunay {
    /// `bounds` 要包住之後所有的點，`nudge` 是判斷時挪動的距離。
    pub fn new([lo, hi]: [P3; 2], nudge: f64) -> Self {
        let size = 40.0 * (0..3).map(|a| hi[a] - lo[a]).fold(0.0, f64::max);
        let corners = [[-1.0, -1.0, -1.0], [1.0, 1.0, -1.0], [-1.0, 1.0, 1.0], [1.0, -1.0, 1.0]];
        let mut out = Self {
            points: Vec::new(), nudged: Vec::new(), tets: vec![[0, 1, 2, 3]], next: vec![[NONE; 4]],
            free: Vec::new(), near: vec![0; GHOSTS], last: 0, nudge: 0.0,
        };
        for c in corners {
            out.push(std::array::from_fn(|a| 0.5 * (lo[a] + hi[a]) + size * c[a]));
        }
        if volume6(out.points[..].try_into().unwrap_or([[0.0; 3]; 4])) < 0.0 {
            out.tets[0].swap(0, 1);
        }
        out.nudge = nudge;
        out
    }

    fn push(&mut self, p: P3) {
        // 用編號決定挪動的方向，每次執行的結果都相同。
        let mut seed = (self.points.len() as u64).wrapping_add(1).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let q = p.map(|c| {
            seed = (seed ^ (seed >> 29)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            seed ^= seed >> 32;
            c + self.nudge * ((seed >> 11) as f64 / (1u64 << 52) as f64 - 1.0)
        });
        self.points.push(p);
        self.nudged.push(Coord3D { x: q[0], y: q[1], z: q[2] });
    }

    pub fn alive(&self) -> impl Iterator<Item = usize> + '_ {
        (0..self.tets.len()).filter(|&t| self.tets[t][0] != NONE)
    }

    /// 四面體編號的上限，配置每個四面體的資料時使用。
    pub fn slots(&self) -> usize {
        self.tets.len()
    }

    pub fn tet(&self, t: usize) -> [usize; 4] {
        self.tets[t]
    }

    pub fn corners(&self, t: usize) -> [P3; 4] {
        self.tets[t].map(|i| self.points[i])
    }

    pub fn is_ghost(&self, t: usize) -> bool {
        self.tets[t].iter().any(|&i| i < GHOSTS)
    }

    pub fn face(&self, t: usize, f: usize) -> [usize; 3] {
        FACES[f].map(|i| self.tets[t][i])
    }

    pub fn neighbour(&self, t: usize, f: usize) -> Option<usize> {
        Some(self.next[t][f]).filter(|&n| n != NONE)
    }

    /// 正值表示 `p` 在面的內側（`face` 從外側看是逆時針）。
    fn side(&self, face: [usize; 3], p: usize) -> f64 {
        let [a, b, c] = face.map(|i| self.nudged[i]);
        orient3d(a, b, c, self.nudged[p])
    }

    fn in_sphere(&self, t: usize, p: usize) -> bool {
        let [a, b, c, d] = self.tets[t].map(|i| self.nudged[i]);
        insphere(b, a, c, d, self.nudged[p]) > 0.0
    }

    /// 包住第 `p` 點的四面體。
    fn locate(&self, p: usize) -> Option<usize> {
        let mut t = self.last;
        for step in 0..self.tets.len() + 10 {
            // 每一步從不同的面開始看，才不會繞圈。
            match (0..4).map(|i| (i + step) % 4).find(|&f| self.side(self.face(t, f), p) < 0.0) {
                None => return Some(t),
                Some(f) => t = self.neighbour(t, f)?,
            }
        }
        self.alive().find(|&t| (0..4).all(|f| self.side(self.face(t, f), p) >= 0.0))
    }

    /// 包住某個位置的四面體。
    pub fn find(&mut self, p: P3) -> Option<usize> {
        self.push(p);
        let found = self.locate(self.points.len() - 1);
        self.points.pop();
        self.nudged.pop();
        self.last = found.unwrap_or(self.last);
        found
    }

    /// 加入一個點並維持 Delaunay。落在模型外或和現有的點重合時不加入。
    pub fn insert(&mut self, p: P3) -> Option<usize> {
        self.insert_if(p, |_| false, |_, _, _| true).map(|(id, _)| id)
    }

    /// `wall` 是不能破壞的面，插點只影響同一側。`accept` 看過要拿掉的四面體，以及空洞邊界的面（從外側看是逆時針）後，決定要不要加入。
    /// 回傳新的點與新的四面體。
    pub fn insert_if(&mut self, p: P3, wall: impl Fn([usize; 3]) -> bool, accept: impl FnOnce(&Self, &[usize], &[[usize; 3]]) -> bool) -> Option<(usize, Vec<usize>)> {
        let id = self.points.len();
        self.push(p);
        let hole = self.locate(id).and_then(|start| self.hole(start, id, wall)).filter(|(old, faces)| accept(self, old, faces));
        let Some((old, faces)) = hole else {
            self.points.pop();
            self.nudged.pop();
            return None;
        };
        self.near.push(NONE);
        let new: Vec<_> = faces.into_iter().map(|[a, b, c]| [a, c, b, id]).collect();
        Some((id, self.replace(&old, &new)))
    }

    /// 加入第 `id` 點時要拿掉的四面體，以及留下的空洞的邊界。
    fn hole(&self, start: usize, id: usize, wall: impl Fn([usize; 3]) -> bool) -> Option<(Vec<usize>, Vec<[usize; 3]>)> {
        let mut cavity = vec![start];
        let mut inside = HashSet::from([start]);
        let mut at = 0;
        while at < cavity.len() {
            let t = cavity[at];
            at += 1;
            for f in 0..4 {
                let n = self.next[t][f];
                // 和新點共面的面不能留在空洞的邊界上。
                if n != NONE && !inside.contains(&n) && (self.in_sphere(n, id) || self.side(self.face(t, f), id) <= 0.0) && !wall(self.face(t, f)) {
                    cavity.push(n);
                    inside.insert(n);
                }
            }
        }
        let mut faces = Vec::with_capacity(2 * cavity.len() + 2);
        for &t in &cavity {
            for f in 0..4 {
                let face = self.face(t, f);
                if !inside.contains(&self.next[t][f]) || wall(face) {
                    if self.side(face, id) <= 0.0 {
                        return None;
                    }
                    faces.push(face);
                }
            }
        }
        Some((cavity, faces))
    }

    /// 用 `new` 換掉 `old`，兩者要占同一塊空間。回傳新的編號。
    pub fn replace(&mut self, old: &[usize], new: &[[usize; 4]]) -> Vec<usize> {
        // 每個面目前只有一側：外面的鄰居，或先建立的新四面體。
        let mut open = HashMap::<[usize; 3], (usize, usize)>::with_capacity(2 * new.len());
        let gone: HashSet<usize> = old.iter().copied().collect();
        for &t in old {
            for f in 0..4 {
                let n = self.next[t][f];
                if n != NONE && !gone.contains(&n) {
                    let back = self.next[n].iter().position(|&b| b == t).unwrap_or(0);
                    open.insert(sorted(self.face(t, f)), (n, back));
                }
            }
        }
        for &t in old {
            self.tets[t] = [NONE; 4];
            self.free.push(t);
        }
        let ids: Vec<usize> = new.iter().map(|&v| {
            let t = self.free.pop().unwrap_or_else(|| {
                self.tets.push([NONE; 4]);
                self.next.push([NONE; 4]);
                self.tets.len() - 1
            });
            self.tets[t] = v;
            self.next[t] = [NONE; 4];
            v.iter().for_each(|&i| self.near[i] = t);
            for f in 0..4 {
                let key = sorted(self.face(t, f));
                match open.remove(&key) {
                    Some((n, back)) => {
                        self.next[t][f] = n;
                        self.next[n][back] = t;
                    }
                    None => { open.insert(key, (t, f)); }
                }
            }
            t
        }).collect();
        self.last = ids[0];
        ids
    }

    /// 用到某個點的四面體。
    pub fn star(&self, v: usize) -> Vec<usize> {
        let mut out = vec![self.near[v]];
        let mut at = 0;
        while at < out.len() {
            let t = out[at];
            at += 1;
            for f in 0..4 {
                let n = self.next[t][f];
                if n != NONE && self.tets[t][f] != v && !out.contains(&n) {
                    out.push(n);
                }
            }
        }
        out
    }

    /// 繞著 a–b 邊的四面體，以及依序的外圈頂點；第 i 個四面體在外圈第 i、i+1 點之間。
    /// 從 a 往 b 看，外圈是順時針。
    pub fn ring(&self, t: usize, a: usize, b: usize) -> Option<(Vec<usize>, Vec<usize>)> {
        let others = |t: usize| {
            let v = self.tets[t];
            let mut rest = v.into_iter().filter(|&i| i != a && i != b);
            Some((rest.next()?, rest.next()?))
        };
        let (mut p, mut q) = others(t)?;
        // 讓 (a, b, p, q) 的順序和四面體相同。
        let place = |i: usize| self.tets[t].iter().position(|&v| v == i);
        if odd([place(a)?, place(b)?, place(p)?, place(q)?]) {
            (p, q) = (q, p);
        }
        let (first, mut now) = (p, t);
        let (mut tets, mut ring) = (Vec::new(), Vec::new());
        loop {
            tets.push(now);
            ring.push(p);
            if q == first {
                return Some((tets, ring));
            }
            let f = self.tets[now].iter().position(|&v| v == p)?;
            now = self.neighbour(now, f)?;
            let (x, y) = others(now)?;
            (p, q) = (q, if x == q { y } else { x });
            if tets.len() > 200 {
                return None;
            }
        }
    }
}

/// 排列是否為奇排列。
fn odd(p: [usize; 4]) -> bool {
    (0..4).flat_map(|i| (i + 1..4).map(move |j| (i, j))).filter(|&(i, j)| p[i] > p[j]).count() % 2 == 1
}

#[cfg(test)]
mod tests {
    use super::*;

    const BOX: [P3; 2] = [[0.0; 3], [4.0; 3]];

    /// 5×5×5 的規則格子，共面與共球的情形最多。
    fn grid() -> Delaunay {
        let mut d = Delaunay::new(BOX, 1e-6);
        for i in 0..125usize {
            assert_eq!(d.insert([(i % 5) as f64, (i / 5 % 5) as f64, (i / 25) as f64]), Some(i + GHOSTS));
        }
        d
    }

    /// 鄰居要互相認得，而且共用同一個面；頂點順序都是正的。
    fn check(d: &Delaunay) {
        for t in d.alive() {
            for f in 0..4 {
                if let Some(n) = d.neighbour(t, f) {
                    let back = (0..4).find(|&g| d.neighbour(n, g) == Some(t)).unwrap();
                    assert_eq!(sorted(d.face(t, f)), sorted(d.face(n, back)));
                }
                assert!(d.side(d.face(t, f), d.tet(t)[f]) > 0.0);
            }
        }
    }

    #[test]
    fn sorted_orders_the_ids() {
        assert_eq!(sorted([3, 1, 2]), [1, 2, 3]);
    }

    #[test]
    fn volume_is_signed() {
        let x = [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        assert_eq!(volume6(x), 1.0);
        assert_eq!(volume6([x[1], x[0], x[2], x[3]]), -1.0);
    }

    #[test]
    fn new_and_push_start_with_one_big_tetrahedron() {
        let mut d = Delaunay::new(BOX, 0.5);
        assert!(d.alive().eq([0]) && d.is_ghost(0) && d.slots() == 1);
        assert!(volume6(d.corners(0)) > 0.0);
        assert!((0..4).all(|f| d.neighbour(0, f).is_none()));
        d.push([1.0; 3]);
        assert_eq!(d.points[4], [1.0; 3]);
        let q = d.nudged[4];
        assert!([q.x, q.y, q.z].iter().all(|c| (c - 1.0).abs() <= 0.5 && *c != 1.0));
    }

    #[test]
    fn insert_fills_the_whole_box() {
        let d = grid();
        check(&d);
        let volume: f64 = d.alive().filter(|&t| !d.is_ghost(t)).map(|t| volume6(d.corners(t)) / 6.0).sum();
        assert!((volume - 64.0).abs() < 1e-3, "{volume}");
    }

    /// 每個四面體的外接球裡都沒有別的點。
    #[test]
    fn insert_keeps_the_delaunay_property() {
        let d = grid();
        assert!(d.alive().all(|t| (GHOSTS..d.points.len()).all(|p| d.tet(t).contains(&p) || !d.in_sphere(t, p))));
    }

    #[test]
    fn insert_refuses_points_outside() {
        let mut d = grid();
        let before = d.points.len();
        assert_eq!(d.insert([1e4; 3]), None);
        assert_eq!((d.points.len(), d.nudged.len()), (before, before));
        check(&d);
    }

    #[test]
    fn locate_finds_the_tetrahedron_around_a_point() {
        let mut d = grid();
        d.push([1.3, 2.6, 0.2]);
        let p = d.points.len() - 1;
        let t = d.locate(p).unwrap();
        assert!((0..4).all(|f| d.side(d.face(t, f), p) >= 0.0));
        assert!(d.in_sphere(t, p));
    }

    #[test]
    fn find_leaves_the_points_alone() {
        let mut d = grid();
        let before = d.points.len();
        let t = d.find([1.3, 2.6, 0.2]).unwrap();
        assert!(!d.is_ghost(t) && (d.points.len(), d.nudged.len()) == (before, before));
        assert!(d.find([30.0; 3]).is_some_and(|t| d.is_ghost(t)));
        assert_eq!(d.find([1e6; 3]), None);
    }

    #[test]
    fn hole_is_everything_that_sees_the_new_point() {
        let mut d = grid();
        d.push([1.3, 2.6, 0.2]);
        let p = d.points.len() - 1;
        let (old, faces) = d.hole(d.locate(p).unwrap(), p, |_| false).unwrap();
        assert!(d.alive().all(|t| old.contains(&t) == d.in_sphere(t, p)));
        // 封閉的表面：每條邊剛好屬於兩個面。
        let mut edges: Vec<_> = faces.iter().flat_map(|&[a, b, c]| [[a, b], [b, c], [c, a]]).collect();
        assert!(edges.iter().all(|&[a, b]| edges.contains(&[b, a])));
        edges.sort_unstable();
        edges.dedup();
        assert_eq!(edges.len(), 3 * faces.len());
    }

    #[test]
    fn insert_if_asks_before_changing_anything() {
        let mut d = grid();
        let before = (d.points.len(), d.alive().count());
        assert!(d.insert_if([1.3, 2.6, 0.2], |_| false, |_, _, _| false).is_none());
        assert_eq!((d.points.len(), d.alive().count()), before);
        let (id, new) = d.insert_if([1.3, 2.6, 0.2], |_| false, |_, old, faces| faces.len() >= 4 && !old.is_empty()).unwrap();
        assert!(d.star(id).iter().all(|t| new.contains(t)) && new.len() == d.star(id).len());
        check(&d);
    }

    #[test]
    fn replace_swaps_two_tetrahedra_for_three() {
        let mut d = Delaunay::new(BOX, 0.0);
        d.insert([2.0; 3]);
        // 隔著面 (a, b, c) 的兩個四面體，改成繞著兩個頂點的連線。
        let t = d.alive().next().unwrap();
        let v = d.tet(t);
        let f = (0..4).find(|&f| v[f] != 4).unwrap();
        let n = d.neighbour(t, f).unwrap();
        let p = v[f];
        let q = *d.tet(n).iter().find(|i| !v.contains(i)).unwrap();
        let [a, b, c] = d.face(t, f);
        let ids = d.replace(&[t, n], &[[a, b, q, p], [b, c, q, p], [c, a, q, p]]);
        assert_eq!((ids.len(), d.alive().count()), (3, 5));
        for t in d.alive() {
            for f in 0..4 {
                if let Some(n) = d.neighbour(t, f) {
                    assert!((0..4).any(|g| d.neighbour(n, g) == Some(t)));
                }
            }
        }
    }

    #[test]
    fn star_lists_every_tetrahedron_of_a_point() {
        let d = grid();
        for v in [GHOSTS, GHOSTS + 62] {
            let mut star = d.star(v);
            star.sort_unstable();
            assert!(d.alive().filter(|&t| d.tet(t).contains(&v)).eq(star));
        }
    }

    #[test]
    fn ring_goes_once_around_an_edge() {
        let d = grid();
        let t = d.alive().find(|&t| d.tet(t).contains(&(GHOSTS + 62)) && !d.is_ghost(t)).unwrap();
        let [a, b, ..] = d.tet(t);
        let (tets, ring) = d.ring(t, a, b).unwrap();
        assert_eq!(tets.len(), d.alive().filter(|&t| d.tet(t).contains(&a) && d.tet(t).contains(&b)).count());
        for (i, &t) in tets.iter().enumerate() {
            let (p, q) = (ring[i], ring[(i + 1) % ring.len()]);
            assert_eq!(sorted(d.tet(t)), sorted([a, b, p, q]));
            // 規則格子裡有體積幾乎是 0 的四面體，所以用挪動過的位置判斷。
            assert!(d.side([a, p, b], q) > 0.0);
        }
    }

    #[test]
    fn odd_permutations() {
        assert!(!odd([0, 1, 2, 3]) && odd([1, 0, 2, 3]) && !odd([1, 0, 3, 2]));
    }
}
