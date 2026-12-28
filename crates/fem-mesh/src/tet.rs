//! 把三角形圍成的封閉表面填滿四面體。
//!
//! 1. 用表面的點做 Delaunay，缺少的表面三角形用對調對角線或加點補回來，直到整個表面都是四面體的面。
//! 2. 從表面往內標出每個四面體屬於哪一塊，外面的不要。
//! 3. 依元素大小在內部放體心立方排列的點，這種排列的四面體接近正四面體。
//! 4. 移動內部的點、改變連接方式，消除扁平的四面體。

use crate::delaunay::{Delaunay, EDGES, GHOSTS, sorted, volume6};
use fem_geom::{P3, cross, distance, dot, sub};
use std::collections::{HashMap, HashSet};

/// 表面的一個三角形。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Triangle {
    /// 從 `parts[1]` 那一側看是逆時針。
    pub nodes: [usize; 3],
    /// 所在的幾何面。
    pub face: usize,
    /// 背後與前面各是第幾塊；外面是 `None`。
    pub parts: [Option<usize>; 2],
}

/// 圍住所有塊的三角形，相鄰的塊共用中間的三角形。
#[derive(Clone, Debug, Default)]
pub struct Surface {
    pub points: Vec<P3>,
    pub triangles: Vec<Triangle>,
    /// 幾何的邊：(兩端節點，由小到大) 是第幾條邊。
    pub curves: HashMap<[usize; 2], usize>,
}

/// 新的節點要放在真正的邊與曲面上。
pub trait Shape {
    /// 邊上兩點之間的中點。
    fn between(&self, curve: usize, a: P3, b: P3) -> P3;
    /// 曲面上最近的點。
    fn onto(&self, face: usize, points: &[P3]) -> Vec<P3>;
}

#[derive(Clone, Copy, Debug, PartialEq, thiserror::Error)]
pub enum Problem {
    #[error("表面太薄或夾角太尖，補了很多點仍然填不起來")]
    Thin,
    #[error("表面沒有完全封閉")]
    Leak,
    #[error("元素太多")]
    TooMany,
    #[error("有元素太扁，無法分析")]
    Flat,
}

pub struct Filled {
    /// 前面的點和表面的點順序相同。
    pub points: Vec<P3>,
    pub tets: Vec<[usize; 4]>,
    /// 每個四面體屬於哪一塊。
    pub part: Vec<usize>,
    /// 表面可能為了配合四面體而多了點，或對調過對角線。
    pub surface: Surface,
}

/// 元素品質，和 Abaqus 的 shape factor 相同：體積除以外接球相同的正四面體的體積。
/// 正四面體是 1，攤平是 0，翻面是負的。
pub fn quality(x: [P3; 4]) -> f64 {
    let v6 = volume6(x);
    let d = |i: usize, j: usize| distance(x[i], x[j]);
    // 外接球半徑：三組對邊乘積當成三角形的邊，面積除以體積的六倍。
    let (p, q, r) = (d(0, 1) * d(2, 3), d(0, 2) * d(1, 3), d(0, 3) * d(1, 2));
    let area = ((p + q + r) * (p + q - r) * (q + r - p) * (r + p - q)).max(0.0).sqrt() / 4.0;
    // 正四面體的體積是 8 / (9√3) 乘以半徑的三次方。
    let ideal = 8.0 / (9.0 * 3f64.sqrt()) * area.powi(3);
    if v6 == 0.0 || ideal == 0.0 { 0.0 } else { v6.signum() * v6.abs().powi(4) / 6.0 / ideal }
}

/// 可以加幾次點：表面三角形數量的倍數，超過就是零件太薄或太尖。
const GROWTH: usize = 12;
/// 內部的點離其他點至少是元素大小的幾倍。
const APART: f64 = 0.62;
/// 內部的點離表面至少是元素大小的幾倍。
const DEPTH: f64 = 0.45;
/// 低於這個品質就嘗試改善。
const POOR: f64 = 0.35;

/// 三角形的法線，長度是面積的兩倍。
pub fn normal([a, b, c]: [P3; 3]) -> P3 {
    cross(sub(b, a), sub(c, a))
}

pub fn middle(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| 0.5 * (a[i] + b[i]))
}

/// 三角形在 `edge` 對面的頂點。
fn opposite(t: &Triangle, edge: [usize; 2]) -> usize {
    t.nodes.into_iter().find(|v| !edge.contains(v)).unwrap_or(t.nodes[0])
}

fn edges(t: &Triangle) -> [[usize; 2]; 3] {
    let [a, b, c] = t.nodes;
    [[a, b], [b, c], [c, a]]
}

impl Surface {
    pub fn corners(&self, t: usize) -> [P3; 3] {
        self.triangles[t].nodes.map(|i| self.points[i])
    }

    fn length(&self, [a, b]: [usize; 2]) -> f64 {
        distance(self.points[a], self.points[b])
    }

    /// 每條邊旁邊的三角形。
    pub fn around(&self) -> HashMap<[usize; 2], Vec<usize>> {
        let mut out = HashMap::<_, Vec<usize>>::with_capacity(2 * self.triangles.len());
        for (i, t) in self.triangles.iter().enumerate() {
            edges(t).into_iter().for_each(|e| out.entry(sorted(e)).or_default().push(i));
        }
        out
    }

    /// 可以對調對角線時，回傳兩個三角形對調後的頂點。
    fn swapped(&self, edge: [usize; 2], beside: &[usize]) -> Option<[[usize; 3]; 2]> {
        let &[s, t] = beside else { return None };
        if self.curves.contains_key(&edge) || self.triangles[s].face != self.triangles[t].face {
            return None;
        }
        let (c, d) = (opposite(&self.triangles[s], edge), opposite(&self.triangles[t], edge));
        // a → b 的方向和三角形 s 相同。
        let [a, b] = edges(&self.triangles[s]).into_iter().find(|&e| sorted(e) == edge)?;
        if c == d {
            return None;
        }
        let new = [[c, a, d], [d, b, c]];
        let before = std::array::from_fn(|i| normal(self.corners(s))[i] + normal(self.corners(t))[i]);
        let fine = |n: [usize; 3]| {
            let n = normal(n.map(|i| self.points[i]));
            dot(n, before) > 0.2 * (dot(n, n) * dot(before, before)).sqrt()
        };
        new.iter().all(|&n| fine(n)).then_some(new)
    }

    /// 對調對角線，讓三角形盡量不狹長（兩個對角的和不超過 180 度）。
    pub fn relax(&mut self) {
        for _ in 0..20 {
            let around = self.around();
            let mut order: Vec<_> = around.iter().filter(|(_, b)| b.len() == 2).collect();
            order.sort_unstable();
            let mut touched = HashSet::new();
            for (&edge, beside) in order {
                let angle = |t: usize| {
                    let at = self.points[opposite(&self.triangles[t], edge)];
                    let (a, b) = (sub(self.points[edge[0]], at), sub(self.points[edge[1]], at));
                    dot(cross(a, b), cross(a, b)).sqrt().atan2(dot(a, b))
                };
                if beside.iter().any(|t| touched.contains(t)) || beside.iter().map(|&t| angle(t)).sum::<f64>() < std::f64::consts::PI + 1e-6 {
                    continue;
                }
                let Some(new) = self.swapped(edge, beside) else { continue };
                if around.contains_key(&sorted([new[0][0], new[0][2]])) {
                    continue;
                }
                for (&t, n) in beside.iter().zip(new) {
                    self.triangles[t].nodes = n;
                    touched.insert(t);
                }
            }
            if touched.is_empty() {
                return;
            }
        }
    }

    /// 在邊的中間加一個點，兩旁的三角形各分成兩個。
    pub fn split(&mut self, edge: [usize; 2], beside: &[usize], at: P3) -> usize {
        let m = self.points.len();
        self.points.push(at);
        for &t in beside {
            let old = self.triangles[t];
            self.triangles[t].nodes = old.nodes.map(|v| if v == edge[0] { m } else { v });
            self.triangles.push(Triangle { nodes: old.nodes.map(|v| if v == edge[1] { m } else { v }), ..old });
        }
        if let Some(c) = self.curves.remove(&edge) {
            self.curves.insert(sorted([edge[0], m]), c);
            self.curves.insert(sorted([edge[1], m]), c);
        }
        m
    }

    fn middle(&self, edge: [usize; 2], face: usize, shape: &impl Shape) -> P3 {
        let [a, b] = edge.map(|i| self.points[i]);
        match self.curves.get(&edge) {
            Some(&c) => shape.between(c, a, b),
            None => shape.onto(face, &[middle(a, b)])[0],
        }
    }
}

struct Filler<'a, S: Shape> {
    d: Delaunay,
    surface: Surface,
    /// 表面三角形的節點（由小到大）是第幾個。
    walls: HashMap<[usize; 3], usize>,
    /// 每個四面體屬於哪一塊。
    part: Vec<Option<usize>>,
    shape: &'a S,
    size: &'a dyn Fn(P3) -> f64,
}

/// `size` 是各處希望的元素邊長。最多 `most` 個元素。
pub fn fill(surface: Surface, shape: &impl Shape, size: &dyn Fn(P3) -> f64, most: usize) -> Result<Filled, Problem> {
    let bounds = surface.points.iter().fold([[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]], |[lo, hi], p| {
        [std::array::from_fn(|a| lo[a].min(p[a])), std::array::from_fn(|a| hi[a].max(p[a]))]
    });
    let shortest = surface.triangles.iter().flat_map(edges).map(|e| surface.length(e)).fold(f64::INFINITY, f64::min);
    let mut f = Filler { d: Delaunay::new(bounds, 1e-5 * shortest), surface, walls: HashMap::new(), part: Vec::new(), shape, size };
    f.recover(1e-2 * shortest)?;
    f.colour()?;
    f.scatter(bounds, most)?;
    f.improve();
    f.finish()
}

impl<S: Shape> Filler<'_, S> {
    /// 表面的第 i 點在 `d` 裡是第 i + GHOSTS 點。
    fn key(nodes: [usize; 3]) -> [usize; 3] {
        sorted(nodes.map(|i| i + GHOSTS))
    }

    /// 插入表面的點，並補齊缺少的表面三角形。
    fn recover(&mut self, shortest: f64) -> Result<(), Problem> {
        let limit = GROWTH * self.surface.triangles.len() + 1000;
        self.surface.relax();
        for i in 0..self.surface.points.len() {
            self.d.insert(self.surface.points[i]).ok_or(Problem::Leak)?;
        }
        loop {
            let faces: HashSet<[usize; 3]> = self.d.alive().flat_map(|t| (0..4).map(move |f| (t, f))).map(|(t, f)| sorted(self.d.face(t, f))).collect();
            let missing: Vec<usize> = (0..self.surface.triangles.len()).filter(|&t| !faces.contains(&Self::key(self.surface.triangles[t].nodes))).collect();
            if missing.is_empty() {
                break;
            }
            let lines: HashSet<[usize; 2]> = faces.iter().flat_map(|&[a, b, c]| [[a, b], [a, c], [b, c]]).collect();
            let around = self.surface.around();
            let mut touched = HashSet::new();
            let mut wanted = Vec::new();
            for t in missing {
                if touched.contains(&t) {
                    continue;
                }
                let mine = edges(&self.surface.triangles[t]).map(sorted);
                let swap = mine.iter().find_map(|e| {
                    let beside = &around[e];
                    let new = self.surface.swapped(*e, beside).filter(|_| !beside.iter().any(|b| touched.contains(b)))?;
                    new.iter().all(|&n| faces.contains(&Self::key(n))).then_some((beside, new))
                });
                if let Some((beside, new)) = swap {
                    for (&b, n) in beside.iter().zip(new) {
                        self.surface.triangles[b].nodes = n;
                        touched.insert(b);
                    }
                    continue;
                }
                // 先補缺少的邊；邊都在時，切最長的。
                let absent = |e: &[usize; 2]| !lines.contains(&e.map(|i| i + GHOSTS));
                let Some(edge) = mine.into_iter().max_by(|a, b| {
                    (absent(a), self.surface.length(*a)).partial_cmp(&(absent(b), self.surface.length(*b))).unwrap_or(std::cmp::Ordering::Equal)
                }) else { continue };
                if around[&edge].iter().any(|b| touched.contains(b)) {
                    continue;
                }
                if self.surface.length(edge) < shortest {
                    return Err(Problem::Thin);
                }
                touched.extend(&around[&edge]);
                wanted.push((edge, self.surface.triangles[t].face));
            }
            for (edge, face) in wanted {
                let at = self.surface.middle(edge, face, self.shape);
                self.surface.split(edge, &around[&edge], at);
                self.d.insert(at).ok_or(Problem::Thin)?;
            }
            if self.surface.triangles.len() > limit {
                return Err(Problem::Thin);
            }
            self.surface.relax();
        }
        self.walls = self.surface.triangles.iter().enumerate().map(|(i, t)| (Self::key(t.nodes), i)).collect();
        Ok(())
    }

    /// 標出每個四面體屬於哪一塊。
    fn colour(&mut self) -> Result<(), Problem> {
        let mut found: Vec<Option<Option<usize>>> = vec![None; self.d.slots()];
        let mut queue = Vec::new();
        for t in self.d.alive() {
            for f in 0..4 {
                let face = self.d.face(t, f);
                let Some(&w) = self.walls.get(&sorted(face)) else { continue };
                let wall = &self.surface.triangles[w];
                // 從四面體外側看和三角形同方向，表示四面體在三角形背後。
                let turn = wall.nodes.iter().position(|&n| n + GHOSTS == face[0]).unwrap_or(0);
                let behind = wall.nodes[(turn + 1) % 3] + GHOSTS == face[1];
                queue.push((t, wall.parts[usize::from(!behind)]));
            }
        }
        while let Some((t, part)) = queue.pop() {
            match found[t] {
                Some(p) if p == part => continue,
                Some(_) => return Err(Problem::Leak),
                None => found[t] = Some(part),
            }
            if part.is_some() && self.d.is_ghost(t) {
                return Err(Problem::Leak);
            }
            for f in 0..4 {
                if let Some(n) = self.d.neighbour(t, f)
                    && !self.walls.contains_key(&sorted(self.d.face(t, f)))
                {
                    queue.push((n, part));
                }
            }
        }
        self.part = found.into_iter().map(Option::flatten).collect();
        Ok(())
    }

    /// 換掉四面體，新的屬於同一塊。
    fn replace(&mut self, old: &[usize], new: &[[usize; 4]]) -> Vec<usize> {
        let part = self.part[old[0]];
        let ids = self.d.replace(old, new);
        self.paint(&ids, part);
        ids
    }

    fn paint(&mut self, ids: &[usize], part: Option<usize>) {
        self.part.resize(self.d.slots(), None);
        ids.iter().for_each(|&t| self.part[t] = part);
    }

    /// 在內部放點。
    fn scatter(&mut self, [lo, hi]: [P3; 2], most: usize) -> Result<(), Problem> {
        // 體心立方的四面體邊長是格子的 1 倍與 0.87 倍，格子放大一點，平均才是要的大小。
        let top = 1.08 * (self.size)([f64::INFINITY; 3]);
        let count: [usize; 3] = std::array::from_fn(|a| ((hi[a] - lo[a]) / top).ceil().max(1.0) as usize);
        if count.iter().map(|&n| n as f64).product::<f64>() > most as f64 {
            return Err(Problem::TooMany);
        }
        let start: P3 = std::array::from_fn(|a| 0.5 * (lo[a] + hi[a] - top * count[a] as f64));
        let mut points = Vec::new();
        for i in 0..=count[0] {
            for j in 0..=count[1] {
                for k in 0..=count[2] {
                    let n = [i, j, k];
                    self.cell(std::array::from_fn(|a| start[a] + n[a] as f64 * top), top, 0, &mut points);
                    // 每個內部的點大約多出 6 個元素；格子有一部分在零件外面，所以放寬。
                    if points.len() > 4 * most {
                        return Err(Problem::TooMany);
                    }
                }
            }
        }
        // 打散順序，空洞才會很快變小；照順序放時，每個點都會牽動一大片表面。
        let mut seed = 1u64;
        for i in (1..points.len()).rev() {
            seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            points.swap(i, (seed >> 33) as usize % (i + 1));
        }
        for (p, side) in points {
            self.add_inside(p, side);
            if self.d.slots() > 4 * most {
                return Err(Problem::TooMany);
            }
        }
        Ok(())
    }

    /// 體心立方格子的點與格子大小。需要更小的元素時，把格子分成八個。
    fn cell(&self, low: P3, side: f64, depth: usize, out: &mut Vec<(P3, f64)>) {
        let centre = low.map(|c| c + 0.5 * side);
        if depth < 5 && 1.08 * (self.size)(centre) < 0.7 * side {
            for i in 0..8 {
                self.cell(std::array::from_fn(|a| low[a] + if i >> a & 1 == 1 { 0.5 * side } else { 0.0 }), 0.5 * side, depth + 1, out);
            }
        } else {
            out.extend([(low, side), (centre, side)]);
        }
    }

    /// 在內部加一個點；太靠近其他點或表面時不加。
    fn add_inside(&mut self, p: P3, side: f64) {
        // 零件外面的點很多，先排除才快。
        if self.d.find(p).is_none_or(|t| self.part[t].is_none()) {
            return;
        }
        let wanted = side.min((self.size)(p));
        let (walls, part) = (&self.walls, &self.part);
        let mut colour = None;
        let added = self.d.insert_if(p, |f| walls.contains_key(&sorted(f)), |d, old, faces| {
            colour = part[old[0]];
            faces.iter().all(|f| {
                let x = f.map(|i| d.points[i]);
                let long = (0..3).map(|i| distance(x[i], x[(i + 1) % 3])).fold(0.0, f64::max);
                let n = normal(x);
                x.iter().all(|&q| distance(p, q) > APART * wanted)
                    && (!walls.contains_key(&sorted(*f)) || dot(sub(x[0], p), n) > DEPTH * wanted.min(long) * dot(n, n).sqrt())
            })
        });
        if let Some((_, new)) = added {
            self.paint(&new, colour);
        }
    }

    fn quality(&self, v: [usize; 4]) -> f64 {
        quality(v.map(|i| self.d.points[i]))
    }

    /// 屬於某一塊、而且品質低於 `limit` 的四面體，由差到好。
    fn poor(&self, limit: f64) -> Vec<(f64, usize)> {
        let mut out: Vec<(f64, usize)> = self.d.alive().filter(|&t| self.part[t].is_some())
            .map(|t| (self.quality(self.d.tet(t)), t)).filter(|q| q.0 < limit).collect();
        out.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        out
    }

    fn improve(&mut self) {
        for _ in 0..12 {
            let mut changed = 0;
            for (q, t) in self.poor(POOR) {
                let v = self.d.tet(t);
                // 前面的改動可能已經換掉它。
                if v[0] == usize::MAX || self.part[t].is_none() || self.quality(v) != q {
                    continue;
                }
                changed += usize::from(self.peel(t) || self.reconnect(t) || self.shift(v) || (q < 0.5 * POOR && self.punch(t)));
            }
            if changed == 0 {
                return;
            }
        }
    }

    /// 四個點都在同一個面上、貼著外面的扁四面體直接拿掉，表面改用它的另外兩個面。
    fn peel(&mut self, t: usize) -> bool {
        let v = self.d.tet(t);
        let walls: Vec<(usize, usize)> = (0..4).filter_map(|f| Some((f, *self.walls.get(&sorted(self.d.face(t, f)))?))).collect();
        let [(f, a), (g, b)] = walls[..] else { return false };
        let shared = sorted(<[usize; 2]>::try_from((0..4).filter(|&i| i != f && i != g).map(|i| v[i] - GHOSTS).collect::<Vec<_>>()).unwrap_or([0; 2]));
        let outside = |f: usize| self.d.neighbour(t, f).is_some_and(|n| self.part[n].is_none());
        if self.surface.triangles[a].face != self.surface.triangles[b].face || self.surface.curves.contains_key(&shared) || !outside(f) || !outside(g) || self.quality(v) > 0.02 {
            return false;
        }
        let Some(new) = self.surface.swapped(shared, &[a, b]) else { return false };
        for (i, n) in [a, b].into_iter().zip(new) {
            self.walls.remove(&Self::key(self.surface.triangles[i].nodes));
            self.surface.triangles[i].nodes = n;
        }
        for i in [a, b] {
            self.walls.insert(Self::key(self.surface.triangles[i].nodes), i);
        }
        self.part[t] = None;
        true
    }

    /// 在扁平的四面體中央加一個點，重新連接四周。上下兩面的網格相同時，中間會有攤平成矩形的四面體，只能這樣消除。
    fn punch(&mut self, t: usize) -> bool {
        let x = self.d.corners(t);
        let before = quality(x);
        let part = self.part[t];
        let walls = &self.walls;
        let centre = std::array::from_fn(|a| x.iter().map(|p| p[a]).sum::<f64>() / 4.0);
        for p in [centre].into_iter().chain(EDGES.map(|[i, j]| middle(x[i], x[j]))) {
            let added = self.d.insert_if(p, |f| walls.contains_key(&sorted(f)), |d, old, faces| {
                old.contains(&t) && faces.iter().all(|&[a, b, c]| quality([d.points[a], d.points[c], d.points[b], p]) > 1.5 * before.max(0.0) + 0.02)
            });
            if let Some((_, new)) = added {
                self.paint(&new, part);
                return true;
            }
        }
        false
    }

    fn on_wall(&self, a: usize, b: usize, tets: &[usize]) -> bool {
        tets.iter().any(|&t| (0..4).any(|f| {
            let face = self.d.face(t, f);
            face.contains(&a) && face.contains(&b) && self.walls.contains_key(&sorted(face))
        }))
    }

    /// 換一種連接方式，最差的品質要變好才換。
    fn reconnect(&mut self, t: usize) -> bool {
        let v = self.d.tet(t);
        // 拿掉一條邊：外圈的多邊形改分成三角形，再分別接到邊的兩端。
        for [i, j] in EDGES {
            let (a, b) = (v[i], v[j]);
            let Some((tets, ring)) = self.d.ring(t, a, b) else { continue };
            if ring.len() > 8 || self.on_wall(a, b, &tets) {
                continue;
            }
            let worst = tets.iter().map(|&t| self.quality(self.d.tet(t))).fold(f64::INFINITY, f64::min);
            if let Some((better, triangles)) = self.best_fan(a, b, &ring)
                && better > worst * 1.02 + 1e-4
            {
                let new: Vec<[usize; 4]> = triangles.iter().flat_map(|&[p, q, r]| [[p, q, r, b], [q, p, r, a]]).collect();
                self.replace(&tets, &new);
                return true;
            }
        }
        // 拿掉一個面：改成繞著兩個對頂點的連線。
        for f in 0..4 {
            let [a, b, c] = self.d.face(t, f);
            let Some(n) = self.d.neighbour(t, f) else { continue };
            if self.part[n] != self.part[t] || self.walls.contains_key(&sorted([a, b, c])) {
                continue;
            }
            let Some(q) = self.d.tet(n).into_iter().find(|i| !v.contains(i)) else { continue };
            let new = [[a, b, q, v[f]], [b, c, q, v[f]], [c, a, q, v[f]]];
            let worst = self.quality(v).min(self.quality(self.d.tet(n)));
            if new.iter().map(|&n| self.quality(n)).fold(f64::INFINITY, f64::min) > worst * 1.02 + 1e-4 {
                self.replace(&[t, n], &new);
                return true;
            }
        }
        false
    }

    /// 外圈多邊形的最佳三角形分法，使最差的四面體最好。
    fn best_fan(&self, a: usize, b: usize, ring: &[usize]) -> Option<(f64, Vec<[usize; 3]>)> {
        let n = ring.len();
        if n < 3 {
            return None;
        }
        // best[i][j]：第 i 到 j 點之間的多邊形，最差品質的最大值，以及第三個頂點。
        let mut best = vec![vec![(f64::INFINITY, 0); n]; n];
        for gap in 2..n {
            for i in 0..n - gap {
                let j = i + gap;
                best[i][j] = (i + 1..j).map(|k| {
                    let (p, q, r) = (ring[i], ring[k], ring[j]);
                    let own = self.quality([p, q, r, b]).min(self.quality([q, p, r, a]));
                    (own.min(best[i][k].0).min(best[k][j].0), k)
                }).fold((f64::NEG_INFINITY, 0), |x, y| if y.0 > x.0 { y } else { x });
            }
        }
        let mut out = Vec::with_capacity(n - 2);
        let mut open = vec![(0, n - 1)];
        while let Some((i, j)) = open.pop() {
            if j - i >= 2 {
                let k = best[i][j].1;
                out.push([ring[i], ring[k], ring[j]]);
                open.extend([(i, k), (k, j)]);
            }
        }
        Some((best[0][n - 1].0, out))
    }

    /// 移動一個內部的頂點，使周圍最差的四面體變好。
    fn shift(&mut self, v: [usize; 4]) -> bool {
        let inside = GHOSTS + self.surface.points.len();
        v.into_iter().any(|i| i >= inside && self.shift_one(i))
    }

    fn shift_one(&mut self, i: usize) -> bool {
        let star = self.d.star(i).into_iter().map(|t| self.d.tet(t)).collect::<Vec<_>>();
        let worst = |d: &Delaunay| star.iter().map(|v| quality(v.map(|k| d.points[k]))).fold(f64::INFINITY, f64::min);
        let before = worst(&self.d);
        let mut now = before;
        let others: HashSet<usize> = star.iter().flatten().copied().filter(|&k| k != i).collect();
        let mut sum = [0.0; 3];
        let mut far: f64 = 0.0;
        for &k in &others {
            let p = self.d.points[k];
            (0..3).for_each(|a| sum[a] += p[a] / others.len() as f64);
            far = far.max(distance(p, self.d.points[i]));
        }
        let mut try_at = |d: &mut Delaunay, p: P3| {
            let old = std::mem::replace(&mut d.points[i], p);
            let q = worst(d);
            if q > now + 1e-6 { now = q; true } else { d.points[i] = old; false }
        };
        try_at(&mut self.d, sum);
        let mut step = 0.2 * far;
        while step > 0.01 * far {
            let mut moved = false;
            for a in 0..3 {
                for sign in [-1.0, 1.0] {
                    let mut p = self.d.points[i];
                    p[a] += sign * step;
                    moved |= try_at(&mut self.d, p);
                }
            }
            if !moved {
                step *= 0.5;
            }
        }
        now > before * 1.01 + 1e-4
    }

    fn finish(self) -> Result<Filled, Problem> {
        if self.poor(1e-4).iter().any(|_| true) {
            return Err(Problem::Flat);
        }
        let (mut tets, mut part) = (Vec::new(), Vec::new());
        for t in self.d.alive() {
            if let Some(p) = self.part[t] {
                tets.push(self.d.tet(t).map(|i| i - GHOSTS));
                part.push(p);
            }
        }
        Ok(Filled { points: self.d.points[GHOSTS..].to_vec(), tets, part, surface: self.surface })
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;
    use crate::delaunay::FACES;

    /// 平面和直線：點本來就在上面。
    pub struct Flat;

    impl Shape for Flat {
        fn between(&self, _: usize, a: P3, b: P3) -> P3 {
            middle(a, b)
        }

        fn onto(&self, _: usize, points: &[P3]) -> Vec<P3> {
            points.to_vec()
        }
    }

    /// 長方體的表面，每個方向切 `n` 份；第 2a、2a + 1 面垂直於第 a 軸。
    fn block(size: P3, n: [usize; 3]) -> Surface {
        let mut s = Surface::default();
        let mut ids = HashMap::<[usize; 3], usize>::new();
        for face in 0..6 {
            let (a, high) = (face / 2, face % 2);
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            for i in 0..n[b] {
                for j in 0..n[c] {
                    let mut q = [[i, j], [i + 1, j], [i + 1, j + 1], [i, j + 1]].map(|[u, v]| {
                        let mut k = [0; 3];
                        (k[a], k[b], k[c]) = (high * n[a], u, v);
                        *ids.entry(k).or_insert_with(|| {
                            s.points.push(std::array::from_fn(|x| size[x] * k[x] as f64 / n[x] as f64));
                            s.points.len() - 1
                        })
                    });
                    if high == 0 {
                        q.reverse();
                    }
                    s.triangles.extend([[q[0], q[1], q[2]], [q[0], q[2], q[3]]].map(|nodes| Triangle { nodes, face, parts: [Some(0), None] }));
                }
            }
        }
        for (e, b) in s.around() {
            let [f, g] = [0, 1].map(|i| s.triangles[b[i]].face);
            if f != g {
                s.curves.insert(e, 6 * f.min(g) + f.max(g));
            }
        }
        s
    }

    /// 兩個三角形拼成的四邊形，對角線是 0–2。
    fn kite(points: [P3; 4]) -> Surface {
        let t = |nodes| Triangle { nodes, face: 0, parts: [Some(0), None] };
        Surface { points: points.to_vec(), triangles: vec![t([0, 1, 2]), t([0, 2, 3])], curves: HashMap::new() }
    }

    const SQUARE: [P3; 4] = [[0.0; 3], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]];

    fn filler(s: Surface, size: &dyn Fn(P3) -> f64) -> Filler<'_, Flat> {
        let hi = s.points.iter().fold([0.0f64; 3], |h, p| std::array::from_fn(|a| h[a].max(p[a])));
        Filler { d: Delaunay::new([[0.0; 3], hi], 1e-6), surface: s, walls: HashMap::new(), part: Vec::new(), shape: &Flat, size }
    }

    /// 表面已經補齊、標好內外的 4×4×4 方塊。
    fn ready(size: &dyn Fn(P3) -> f64) -> Filler<'_, Flat> {
        let mut f = filler(block([4.0; 3], [4; 3]), size);
        f.recover(1e-3).unwrap();
        f.colour().unwrap();
        f
    }

    fn volume<S: Shape>(f: &Filler<S>) -> f64 {
        f.d.alive().filter(|&t| f.part[t].is_some()).map(|t| volume6(f.d.corners(t)) / 6.0).sum()
    }

    fn worst<S: Shape>(f: &Filler<S>) -> f64 {
        f.poor(f64::INFINITY)[0].0
    }

    fn inside<S: Shape>(f: &Filler<S>) -> Vec<usize> {
        (GHOSTS + f.surface.points.len()..f.d.points.len()).collect()
    }

    #[test]
    fn normal_and_middle() {
        let (x, y) = ([2.0, 0.0, 0.0], [0.0, 3.0, 0.0]);
        assert_eq!(normal([[0.0; 3], x, y]), [0.0, 0.0, 6.0]);
        assert_eq!(middle(x, y), [1.0, 1.5, 0.0]);
    }

    #[test]
    fn quality_matches_the_solver() {
        let regular = [[1.0, 1.0, 1.0], [1.0, -1.0, -1.0], [-1.0, 1.0, -1.0], [-1.0, -1.0, 1.0]];
        let skew = [[0.0; 3], [2.0, 0.1, 0.0], [0.3, 1.0, 0.0], [0.2, 0.4, 0.7]];
        for x in [regular, skew] {
            assert!((quality(x) - fem_core::tet::quality(&x)).abs() < 1e-12);
        }
        assert!((quality(regular).abs() - 1.0).abs() < 1e-12);
        assert_eq!(quality([[0.0; 3]; 4]), 0.0);
    }

    #[test]
    fn opposite_and_edges_of_a_triangle() {
        let t = kite(SQUARE).triangles[1];
        assert_eq!(edges(&t), [[0, 2], [2, 3], [3, 0]]);
        assert_eq!((opposite(&t, [0, 2]), opposite(&t, [3, 0])), (3, 2));
    }

    #[test]
    fn surface_measures_and_neighbours() {
        let s = kite(SQUARE);
        assert_eq!(s.corners(1), [SQUARE[0], SQUARE[2], SQUARE[3]]);
        assert!((s.length([0, 2]) - 2f64.sqrt()).abs() < 1e-12);
        let around = s.around();
        assert_eq!((around.len(), &around[&[0, 2]], &around[&[0, 1]]), (5, &vec![0, 1], &vec![0]));
        assert!(block([1.0; 3], [2; 3]).around().values().all(|b| b.len() == 2), "封閉的表面");
    }

    #[test]
    fn swapped_keeps_direction_and_respects_curves() {
        let mut s = kite(SQUARE);
        let new = s.swapped([0, 2], &[0, 1]).unwrap();
        for n in new {
            assert!(n.contains(&1) && n.contains(&3) && normal(n.map(|i| SQUARE[i]))[2] > 0.0);
        }
        assert_eq!(s.swapped([0, 1], &[0]), None, "邊界");
        s.curves.insert([0, 2], 7);
        assert_eq!(s.swapped([0, 2], &[0, 1]), None, "幾何的邊");
        // 凹四邊形對調後會翻面。
        let dart = kite([[0.0; 3], [2.0, -1.0, 0.0], [0.5, 0.0, 0.0], [2.0, 1.0, 0.0]]);
        assert_eq!(dart.swapped([0, 2], &[0, 1]), None);
    }

    #[test]
    fn relax_chooses_the_shorter_diagonal() {
        let mut s = kite([[0.0; 3], [2.0, -0.5, 0.0], [4.0, 0.0, 0.0], [2.0, 0.5, 0.0]]);
        s.relax();
        assert!(s.triangles.iter().all(|t| t.nodes.contains(&1) && t.nodes.contains(&3)));
        let before = s.clone();
        s.relax();
        assert_eq!(s.triangles, before.triangles);
    }

    #[test]
    fn split_and_middle_add_a_node_on_the_edge() {
        let mut s = kite(SQUARE);
        s.curves.insert([0, 2], 7);
        let at = s.middle([0, 2], 0, &Flat);
        assert_eq!((at, s.middle([0, 1], 0, &Flat)), ([0.5, 0.5, 0.0], [0.5, 0.0, 0.0]));
        assert_eq!(s.split([0, 2], &[0, 1], at), 4);
        assert_eq!(s.triangles.len(), 4);
        let areas: Vec<f64> = (0..4).map(|t| normal(s.corners(t))[2]).collect();
        assert!(areas.iter().all(|a| (a - 0.5).abs() < 1e-12));
        assert_eq!(s.curves, HashMap::from([([0, 4], 7), ([2, 4], 7)]));
    }

    /// 體積剛好、形狀好，表面都在。
    #[test]
    fn fill_covers_the_whole_box() {
        for (size, n) in [([4.0; 3], [4; 3]), ([8.0, 8.0, 0.6], [8, 8, 1]), ([3.0; 3], [1; 3])] {
            let h = size[0] / n[0] as f64;
            let f = fill(block(size, n), &Flat, &|_| h, 100_000).unwrap();
            let at = |t: &[usize; 4]| t.map(|i| f.points[i]);
            let volume: f64 = f.tets.iter().map(|t| volume6(at(t)) / 6.0).sum();
            assert!((volume / size.iter().product::<f64>() - 1.0).abs() < 1e-9, "{volume}");
            assert!(f.tets.iter().all(|t| quality(at(t)) > 0.1), "{size:?}");
            assert_eq!((f.part.len(), f.part.iter().max()), (f.tets.len(), Some(&0)));
            let faces: HashSet<_> = f.tets.iter().flat_map(|t| FACES.map(|s| sorted(s.map(|i| t[i])))).collect();
            assert!(f.surface.triangles.iter().all(|t| faces.contains(&sorted(t.nodes))));
        }
    }

    #[test]
    fn fill_reports_what_is_wrong() {
        let mut open = block([4.0; 3], [4; 3]);
        open.triangles.pop();
        assert_eq!(fill(open, &Flat, &|_| 1.0, 100_000).err(), Some(Problem::Leak));
        assert_eq!(fill(block([4.0; 3], [4; 3]), &Flat, &|_| 0.01, 1000).err(), Some(Problem::TooMany));
    }

    #[test]
    fn key_counts_from_the_first_real_point() {
        assert_eq!(Filler::<Flat>::key([2, 0, 1]), [GHOSTS, GHOSTS + 1, GHOSTS + 2]);
    }

    /// 上下很近、表面三角形很大：直接做 Delaunay 時會穿過表面，要加點才補得齊。
    #[test]
    fn recover_brings_back_every_triangle() {
        let mut f = filler(block([10.0, 10.0, 0.5], [2, 2, 1]), &|_| 5.0);
        f.recover(1e-3).unwrap();
        let faces: HashSet<_> = f.d.alive().flat_map(|t| (0..4).map(move |k| (t, k))).map(|(t, k)| sorted(f.d.face(t, k))).collect();
        assert_eq!(f.walls.len(), f.surface.triangles.len());
        assert!(f.walls.keys().all(|w| faces.contains(w)));
    }

    #[test]
    fn colour_marks_the_inside_and_finds_leaks() {
        let f = ready(&|_| 1.0);
        assert!((volume(&f) - 64.0).abs() < 1e-9);
        assert!(f.d.alive().filter(|&t| f.d.is_ghost(t)).all(|t| f.part[t].is_none()));
        let mut leaking = filler(block([4.0; 3], [4; 3]), &|_| 1.0);
        leaking.recover(1e-3).unwrap();
        let hole = *leaking.walls.keys().next().unwrap();
        leaking.walls.remove(&hole);
        assert_eq!(leaking.colour(), Err(Problem::Leak));
    }

    #[test]
    fn replace_and_paint_keep_the_part() {
        let mut f = ready(&|_| 1.0);
        let t = f.d.alive().find(|&t| f.part[t].is_some()).unwrap();
        let v = f.d.tet(t);
        f.paint(&[t], Some(3));
        let new = f.replace(&[t], &[v]);
        assert_eq!((new.len(), f.part[new[0]], f.d.tet(new[0])), (1, Some(3), v));
    }

    #[test]
    fn scatter_fills_the_inside_evenly() {
        let mut f = ready(&|_| 1.0);
        f.scatter([[0.0; 3], [4.0; 3]], 10_000).unwrap();
        let added = inside(&f);
        assert!((30..90).contains(&added.len()), "{}", added.len());
        assert!((volume(&f) - 64.0).abs() < 1e-9);
        for (k, &i) in added.iter().enumerate() {
            let p = f.d.points[i];
            assert!(p.iter().all(|&c| c > 0.3 && c < 3.7));
            assert!(added[..k].iter().all(|&j| distance(p, f.d.points[j]) > APART));
        }
        assert_eq!(ready(&|_| 0.1).scatter([[0.0; 3], [4.0; 3]], 100), Err(Problem::TooMany));
    }

    #[test]
    fn cell_divides_where_elements_are_small() {
        let small = |p: P3| if p[0] < 1.0 { 0.5 } else { 2.0 };
        let f = filler(block([2.0; 3], [1; 3]), &small);
        let (mut coarse, mut fine) = (Vec::new(), Vec::new());
        f.cell([2.0, 0.0, 0.0], 2.0, 0, &mut coarse);
        f.cell([-1.5, 0.0, 0.0], 2.0, 0, &mut fine);
        assert_eq!(coarse, [([2.0, 0.0, 0.0], 2.0), ([3.0, 1.0, 1.0], 2.0)]);
        assert!(fine.len() > 16 && fine.iter().all(|(_, side)| *side < 1.0));
    }

    #[test]
    fn add_inside_keeps_its_distance() {
        let mut f = ready(&|_| 1.0);
        let count = |f: &Filler<Flat>| inside(f).len();
        f.add_inside([9.0; 3], 1.0);
        f.add_inside([2.0, 2.0, 0.1], 1.0);
        assert_eq!(count(&f), 0, "外面與太靠近表面的點不加");
        f.add_inside([2.0; 3], 1.0);
        f.add_inside([2.1, 2.0, 2.0], 1.0);
        assert_eq!(count(&f), 1, "太靠近其他點的不加");
        assert!((volume(&f) - 64.0).abs() < 1e-9);
    }

    #[test]
    fn poor_lists_the_worst_first() {
        let f = ready(&|_| 1.0);
        let all = f.poor(f64::INFINITY);
        assert_eq!(all.len(), f.part.iter().flatten().count());
        assert!(all.is_sorted_by(|a, b| a.0 <= b.0));
        assert!(all.iter().all(|&(q, t)| q == f.quality(f.d.tet(t))));
        assert!(f.poor(0.2).iter().all(|q| q.0 < 0.2));
    }

    #[test]
    fn improve_raises_the_worst_quality() {
        let mut f = ready(&|_| 1.0);
        f.scatter([[0.0; 3], [4.0; 3]], 10_000).unwrap();
        let before = worst(&f);
        f.improve();
        assert!(worst(&f) > before.max(0.25), "{before} {}", worst(&f));
        assert!((volume(&f) - 64.0).abs() < 1e-9);
    }

    /// 四個點共面的四面體貼在表面上，拿掉後體積不變，表面仍然封閉。
    #[test]
    fn peel_removes_flat_tetrahedra_on_the_surface() {
        let mut f = ready(&|_| 1.0);
        let flat: Vec<usize> = f.poor(1e-6).into_iter().map(|q| q.1).collect();
        let done = flat.iter().filter(|&&t| f.peel(t)).count();
        assert!(done > 0, "{} 個扁的", flat.len());
        assert!((volume(&f) - 64.0).abs() < 1e-9);
        assert!(f.surface.around().values().all(|b| b.len() == 2));
        assert!(f.surface.triangles.iter().all(|t| f.walls.contains_key(&Filler::<Flat>::key(t.nodes))));
        let good = f.poor(f64::INFINITY).last().unwrap().1;
        assert!(!f.peel(good));
    }

    #[test]
    fn punch_adds_a_point_only_if_it_helps() {
        // 上下兩面的格子相同的薄板。
        let mut f = filler(block([6.0, 6.0, 0.7], [6, 6, 1]), &|_| 1.0);
        f.recover(1e-3).unwrap();
        f.colour().unwrap();
        let before = f.d.points.len();
        let flat: Vec<(f64, usize)> = f.poor(0.05);
        let hit = flat.iter().any(|&(_, t)| f.punch(t));
        assert_eq!(f.d.points.len(), before + usize::from(hit));
        assert!(hit && (volume(&f) - 6.0 * 6.0 * 0.7).abs() < 1e-9);
        let mut good = filler(Surface::default(), &|_| 1.0);
        good.d = Delaunay::new([[0.0; 3], [1.0; 3]], 0.0);
        good.part = vec![Some(0)];
        assert!(!good.punch(0), "正四面體不需要");
    }

    #[test]
    fn on_wall_knows_edges_of_the_surface() {
        let mut f = ready(&|_| 1.0);
        f.add_inside([2.0; 3], 1.0);
        let t = f.d.alive().find(|&t| f.part[t].is_some() && (0..4).any(|k| f.walls.contains_key(&sorted(f.d.face(t, k))))).unwrap();
        let k = (0..4).find(|&k| f.walls.contains_key(&sorted(f.d.face(t, k)))).unwrap();
        let [a, b, _] = f.d.face(t, k);
        assert!(f.on_wall(a, b, &[t]));
        let centre = inside(&f)[0];
        let near = f.d.star(centre)[0];
        let other = f.d.tet(near).into_iter().find(|&i| i != centre).unwrap();
        assert!(!f.on_wall(centre, other, &[near]));
    }

    #[test]
    fn reconnect_improves_the_worst_around() {
        let mut f = ready(&|_| 1.0);
        f.scatter([[0.0; 3], [4.0; 3]], 10_000).unwrap();
        let sum = |f: &Filler<Flat>| f.poor(f64::INFINITY).iter().map(|q| q.0).fold(0.0, |s, q| s + 1.0 / (q.max(0.0) + 0.05));
        let mut changed = 0;
        for (q, t) in f.poor(0.6) {
            if f.d.tet(t)[0] != usize::MAX && f.part[t].is_some() && f.quality(f.d.tet(t)) == q {
                let before = sum(&f);
                if f.reconnect(t) {
                    changed += 1;
                    assert!(sum(&f) < before + 20.0);
                }
            }
        }
        assert!(changed > 0);
        assert!((volume(&f) - 64.0).abs() < 1e-9);
    }

    /// 壓扁的八面體：中軸很短，三個四面體的分法比四個更差或更好由品質決定。
    #[test]
    fn best_fan_triangulates_the_ring() {
        let mut f = filler(Surface::default(), &|_| 1.0);
        f.d = Delaunay::new([[-2.0; 3], [2.0; 3]], 0.0);
        let ids = [[0.0, 0.0, 1.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0], [0.0, 1.5, 0.0], [-1.0, 0.0, 0.0], [0.0, -1.5, 0.0]].map(|p| f.d.insert(p).unwrap());
        let ring = [ids[2], ids[3], ids[4], ids[5]];
        let (q, triangles) = f.best_fan(ids[1], ids[0], &ring).unwrap();
        assert_eq!(triangles.len(), 2);
        // 較短的對角線是第 0 與第 2 點之間。
        assert!(triangles.iter().all(|t| t.contains(&ids[2]) && t.contains(&ids[4])));
        let worst = triangles.iter().flat_map(|&[p, q, r]| [[p, q, r, ids[0]], [q, p, r, ids[1]]]).map(|v| f.quality(v)).fold(f64::INFINITY, f64::min);
        assert!(q > 0.0 && (q - worst).abs() < 1e-12);
        assert!(f.best_fan(ids[0], ids[1], &ring[..2]).is_none());
    }

    #[test]
    fn shift_moves_only_inner_points() {
        let mut f = ready(&|_| 1.0);
        f.add_inside([2.0; 3], 1.0);
        let i = inside(&f)[0];
        f.d.points[i] = [2.0, 2.0, 0.4];
        let star: Vec<[usize; 4]> = f.d.star(i).into_iter().map(|t| f.d.tet(t)).collect();
        let worst = |f: &Filler<Flat>| star.iter().map(|&v| f.quality(v)).fold(f64::INFINITY, f64::min);
        let before = worst(&f);
        let surface: Vec<P3> = f.d.points[..i].to_vec();
        assert!(f.shift_one(i) && worst(&f) > before);
        assert_eq!(f.d.points[..i], surface);
        let v = f.surface.triangles[0].nodes.map(|n| n + GHOSTS);
        assert!(!f.shift([v[0], v[1], v[2], v[0]]), "表面的點不能動");
        f.d.points[i] = [2.0, 2.0, 0.4];
        assert!(f.shift(star[0]));
    }

    #[test]
    fn finish_drops_the_outside() {
        let f = ready(&|_| 1.0);
        assert_eq!(f.finish().err(), Some(Problem::Flat), "還沒改善前有扁的");
        let mut f = ready(&|_| 1.0);
        f.scatter([[0.0; 3], [4.0; 3]], 10_000).unwrap();
        f.improve();
        let (points, count) = (f.d.points.len() - GHOSTS, f.poor(f64::INFINITY).len());
        let done = f.finish().unwrap();
        assert_eq!((done.points.len(), done.tets.len(), done.part.len()), (points, count, count));
        assert!(done.tets.iter().flatten().all(|&n| n < points));
    }
}
