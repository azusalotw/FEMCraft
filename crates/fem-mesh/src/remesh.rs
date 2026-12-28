//! 把任意三角網格改成大小均勻、接近正三角形的網格，邊界照指定的點。
//!
//! 反覆做四件事：切開太長的邊、收掉太短的邊、對調對角線、把點移到鄰居的中央再放回曲面。
//! 不需要曲面的參數，所以平面、圓柱面、球面和自由曲面都用同一套做法，中間有孔也可以。

use crate::{delaunay::sorted, tet::{Shape, Surface, Triangle, middle, normal}};
use fem_geom::{P3, distance, dot};
use std::collections::{HashMap, HashSet};

/// 一條邊界：原本三角網格上依序的點，以及改完後要有的點（弧長比例與位置，不含兩端）。
pub struct Chain {
    pub curve: usize,
    pub nodes: Vec<usize>,
    pub wanted: Vec<(f64, P3)>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    /// 邊界上要保留的點。
    Fixed,
    /// 邊界上要拿掉的點。
    Extra,
    /// 內部的點，可以移動。
    Free,
}

struct Remesher<'a, S: Shape> {
    s: Surface,
    kind: Vec<Kind>,
    shape: &'a S,
    size: &'a dyn Fn(P3) -> f64,
}

/// 邊界的點拿不乾淨時沒有答案。`triangles` 的方向會保留。
pub fn remesh(points: Vec<P3>, triangles: Vec<[usize; 3]>, face: usize, chains: &[Chain], shape: &impl Shape, size: &dyn Fn(P3) -> f64) -> Option<Surface> {
    let kind = vec![Kind::Free; points.len()];
    let triangles = triangles.into_iter().map(|nodes| Triangle { nodes, face, parts: [None; 2] }).collect();
    let mut r = Remesher { s: Surface { points, triangles, curves: HashMap::new() }, kind, shape, size };
    for c in chains {
        r.pin(c)?;
    }
    for round in 0..40 {
        r.split_long();
        r.collapse_short();
        r.s.relax();
        r.smooth();
        if round >= 9 && !r.kind_used(Kind::Extra) {
            break;
        }
    }
    r.s.relax();
    if r.kind_used(Kind::Extra) {
        return None;
    }
    r.compact();
    Some(r.s)
}

impl<S: Shape> Remesher<'_, S> {
    /// 在邊界上放好要保留的點，其餘標成要拿掉。
    fn pin(&mut self, chain: &Chain) -> Option<()> {
        let mut nodes = chain.nodes.clone();
        for w in nodes.windows(2) {
            self.s.curves.insert(sorted([w[0], w[1]]), chain.curve);
        }
        let mut reached = vec![0.0];
        for w in nodes.windows(2) {
            reached.push(reached[reached.len() - 1] + distance(self.s.points[w[0]], self.s.points[w[1]]));
        }
        let total = *reached.last()?;
        reached.iter_mut().for_each(|r| *r /= total);
        for &n in &nodes {
            if self.kind[n] != Kind::Fixed {
                self.kind[n] = Kind::Extra;
            }
        }
        self.kind[nodes[0]] = Kind::Fixed;
        self.kind[*nodes.last()?] = Kind::Fixed;
        for &(t, p) in &chain.wanted {
            let k = reached.partition_point(|&r| r < t).clamp(1, nodes.len() - 1);
            // 剛好已經有點時直接用它。
            let gap = 1e-3 * (reached[k] - reached[k - 1]);
            let near = [k - 1, k].into_iter().find(|&i| (reached[i] - t).abs() <= gap && self.kind[nodes[i]] == Kind::Extra);
            let node = near.map(|i| nodes[i]).or_else(|| {
                let edge = sorted([nodes[k - 1], nodes[k]]);
                let beside = self.s.around().remove(&edge)?;
                let m = self.s.split(edge, &beside, p);
                self.kind.push(Kind::Fixed);
                nodes.insert(k, m);
                reached.insert(k, t);
                Some(m)
            })?;
            self.kind[node] = Kind::Fixed;
            self.s.points[node] = p;
        }
        Some(())
    }

    fn kind_used(&self, kind: Kind) -> bool {
        self.s.triangles.iter().flat_map(|t| t.nodes).any(|n| self.kind[n] == kind)
    }

    fn split_long(&mut self) {
        for _ in 0..40 {
            let around = self.s.around();
            let mut long: Vec<(f64, [usize; 2])> = around.keys().filter(|e| !self.s.curves.contains_key(*e)).filter_map(|&e| {
                let [a, b] = e.map(|i| self.s.points[i]);
                let ratio = distance(a, b) / (self.size)(middle(a, b));
                (ratio > 4.0 / 3.0).then_some((ratio, e))
            }).collect();
            if long.is_empty() {
                return;
            }
            long.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
            let mut touched = HashSet::new();
            long.retain(|(_, e)| {
                let free = around[e].iter().all(|t| !touched.contains(t));
                if free {
                    touched.extend(around[e].iter().copied());
                }
                free
            });
            let face = self.s.triangles[0].face;
            let at = self.shape.onto(face, &long.iter().map(|(_, e)| middle(self.s.points[e[0]], self.s.points[e[1]])).collect::<Vec<_>>());
            for ((_, e), p) in long.into_iter().zip(at) {
                self.s.split(e, &around[&e], p);
                self.kind.push(Kind::Free);
            }
        }
    }

    /// 每個點四周的三角形。
    fn fans(&self) -> Vec<Vec<usize>> {
        let mut out = vec![Vec::new(); self.s.points.len()];
        for (i, t) in self.s.triangles.iter().enumerate() {
            t.nodes.iter().for_each(|&n| out[n].push(i));
        }
        out
    }

    fn collapse_short(&mut self) {
        for _ in 0..10 {
            let fans = self.fans();
            let mut wanted: Vec<(f64, usize, usize)> = Vec::new();
            for &[a, b] in self.s.around().keys() {
                let on_line = self.s.curves.contains_key(&[a, b]);
                let ratio = distance(self.s.points[a], self.s.points[b]) / (self.size)(self.s.points[a]);
                for (v, to) in [(a, b), (b, a)] {
                    match self.kind[v] {
                        Kind::Extra if on_line => wanted.push((ratio - 1e6, v, to)),
                        Kind::Free if ratio < 0.8 => wanted.push((ratio, v, to)),
                        _ => {}
                    }
                }
            }
            wanted.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let mut touched = HashSet::new();
            let mut dead = HashSet::new();
            for (_, v, to) in wanted {
                if fans[v].iter().chain(&fans[to]).any(|t| touched.contains(t)) || !self.can_collapse(v, to, &fans) {
                    continue;
                }
                touched.extend(fans[v].iter().chain(&fans[to]).copied());
                for &t in &fans[v] {
                    if self.s.triangles[t].nodes.contains(&to) {
                        dead.insert(t);
                    } else {
                        self.s.triangles[t].nodes = self.s.triangles[t].nodes.map(|n| if n == v { to } else { n });
                    }
                }
                if self.kind[v] == Kind::Extra {
                    let lines: Vec<([usize; 2], usize)> = self.s.curves.iter().filter(|(e, _)| e.contains(&v)).map(|(e, c)| (*e, *c)).collect();
                    for (e, c) in lines {
                        self.s.curves.remove(&e);
                        let new = sorted(e.map(|n| if n == v { to } else { n }));
                        if new[0] != new[1] {
                            self.s.curves.insert(new, c);
                        }
                    }
                }
            }
            if dead.is_empty() {
                return;
            }
            let mut i = 0;
            self.s.triangles.retain(|_| { i += 1; !dead.contains(&(i - 1)) });
        }
    }

    /// 把 `v` 併到 `to` 時，不能翻面、不能讓表面黏在一起，也不能產生太長的邊。
    fn can_collapse(&self, v: usize, to: usize, fans: &[Vec<usize>]) -> bool {
        let ring = |n: usize| -> HashSet<usize> { fans[n].iter().flat_map(|&t| self.s.triangles[t].nodes).filter(|&m| m != n).collect() };
        let shared: HashSet<usize> = fans[v].iter().copied().filter(|&t| self.s.triangles[t].nodes.contains(&to)).collect();
        if ring(v).intersection(&ring(to)).count() != shared.len() {
            return false;
        }
        let extra = self.kind[v] == Kind::Extra;
        // 曲線上另一側的鄰居如果就是 `to`，曲線會消失。
        if extra && self.s.curves.keys().filter(|e| e.contains(&v)).any(|e| !e.contains(&to) && self.s.curves.contains_key(&sorted([to, e[0] + e[1] - v]))) {
            return false;
        }
        fans[v].iter().filter(|t| !shared.contains(t)).all(|&t| {
            let old = self.s.corners(t);
            let new = self.s.triangles[t].nodes.map(|n| self.s.points[if n == v { to } else { n }]);
            let (a, b) = (normal(old), normal(new));
            let long = new.iter().map(|&p| distance(p, self.s.points[to])).fold(0.0, f64::max);
            let flat = dot(a, a) == 0.0;
            // 狹長的三角形面積接近 0，再收下去會翻面。
            let area = dot(b, b).sqrt();
            let side = (0..3).map(|i| distance(new[i], new[(i + 1) % 3])).fold(0.0, f64::max);
            area > 1e-3 * side * side && (flat || dot(a, b) > 0.3 * (dot(a, a) * dot(b, b)).sqrt())
                && (extra || long < 4.0 / 3.0 * (self.size)(self.s.points[to]))
        })
    }

    /// 內部的點移到四周三角形的重心，再放回曲面上。
    fn smooth(&mut self) {
        let fans = self.fans();
        let free: Vec<usize> = (0..self.s.points.len()).filter(|&v| self.kind[v] == Kind::Free && !fans[v].is_empty()).collect();
        if free.is_empty() {
            return;
        }
        for _ in 0..3 {
            let goals: Vec<P3> = free.iter().map(|&v| {
                let (mut sum, mut total) = ([0.0; 3], 0.0);
                for &t in &fans[v] {
                    let x = self.s.corners(t);
                    let n = normal(x);
                    let centre: P3 = std::array::from_fn(|a| (x[0][a] + x[1][a] + x[2][a]) / 3.0);
                    // 目標較小的地方，重心的份量較大，點才會往那裡集中。
                    let w = dot(n, n).sqrt() / (self.size)(centre).powi(2);
                    (0..3).for_each(|a| sum[a] += w * centre[a]);
                    total += w;
                }
                if total > 0.0 { sum.map(|c| c / total) } else { self.s.points[v] }
            }).collect();
            let goals = self.shape.onto(self.s.triangles[0].face, &goals);
            for (&v, goal) in free.iter().zip(goals) {
                let before: Vec<P3> = fans[v].iter().map(|&t| normal(self.s.corners(t))).collect();
                let old = std::mem::replace(&mut self.s.points[v], goal);
                let fine = fans[v].iter().zip(before).all(|(&t, b)| {
                    let n = normal(self.s.corners(t));
                    dot(n, n) > 0.0 && (dot(b, b) == 0.0 || dot(n, b) > 0.3 * (dot(n, n) * dot(b, b)).sqrt())
                });
                if !fine {
                    self.s.points[v] = old;
                }
            }
        }
    }

    /// 丟掉沒有用到的點。
    fn compact(&mut self) {
        let mut new = vec![usize::MAX; self.s.points.len()];
        let mut kept = Vec::new();
        for n in self.s.triangles.iter_mut().flat_map(|t| &mut t.nodes) {
            if new[*n] == usize::MAX {
                new[*n] = kept.len();
                kept.push(self.s.points[*n]);
            }
            *n = new[*n];
        }
        self.s.points = kept;
        self.s.curves = std::mem::take(&mut self.s.curves).into_iter().map(|(e, c)| (sorted(e.map(|n| new[n])), c)).collect();
    }
}

/// 三角形的品質：1 是正三角形，0 是攤平。
#[cfg(test)]
pub fn quality(x: [P3; 3]) -> f64 {
    let n = normal(x);
    let sum: f64 = (0..3).map(|i| distance(x[i], x[(i + 1) % 3]).powi(2)).sum();
    if sum > 0.0 { 2.0 * 3f64.sqrt() * dot(n, n).sqrt() / sum } else { 0.0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tet::tests::Flat;

    /// 半徑 1 的圓柱面，展開成平面時 x 是角度。
    struct Round;

    impl Shape for Round {
        fn between(&self, _: usize, a: P3, b: P3) -> P3 {
            self.onto(0, &[middle(a, b)])[0]
        }

        fn onto(&self, _: usize, points: &[P3]) -> Vec<P3> {
            points.iter().map(|p| {
                let r = p[0].hypot(p[1]);
                [p[0] / r, p[1] / r, p[2]]
            }).collect()
        }
    }

    const SQUARE: [P3; 4] = [[0.0; 3], [4.0, 0.0, 0.0], [4.0, 4.0, 0.0], [0.0, 4.0, 0.0]];

    /// 正方形的四條邊界，各切 `n` 份。
    fn sides(n: usize) -> Vec<Chain> {
        (0..4).map(|c| {
            let (a, b) = (SQUARE[c], SQUARE[(c + 1) % 4]);
            let wanted = (1..n).map(|i| i as f64 / n as f64).map(|t| (t, std::array::from_fn(|k| a[k] + t * (b[k] - a[k])))).collect();
            Chain { curve: c, nodes: vec![c, (c + 1) % 4], wanted }
        }).collect()
    }

    fn start(size: &dyn Fn(P3) -> f64) -> Remesher<'_, Flat> {
        let triangles = [[0, 1, 2], [0, 2, 3]].map(|nodes| Triangle { nodes, face: 0, parts: [None; 2] }).to_vec();
        Remesher { s: Surface { points: SQUARE.to_vec(), triangles, curves: HashMap::new() }, kind: vec![Kind::Free; 4], shape: &Flat, size }
    }

    fn pinned(n: usize, size: &dyn Fn(P3) -> f64) -> Remesher<'_, Flat> {
        let mut r = start(size);
        sides(n).iter().for_each(|c| r.pin(c).unwrap());
        r
    }

    fn area(s: &Surface) -> f64 {
        (0..s.triangles.len()).map(|t| 0.5 * normal(s.corners(t))[2]).sum()
    }

    #[test]
    fn quality_is_one_for_equilateral() {
        assert!((quality([[0.0; 3], [2.0, 0.0, 0.0], [1.0, 3f64.sqrt(), 0.0]]) - 1.0).abs() < 1e-12);
        assert_eq!(quality([[0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]), 0.0);
        assert_eq!(quality([[0.0; 3]; 3]), 0.0);
    }

    #[test]
    fn remesh_fills_a_square_with_good_triangles() {
        let s = remesh(SQUARE.to_vec(), vec![[0, 1, 2], [0, 2, 3]], 5, &sides(8), &Flat, &|_| 0.5).unwrap();
        assert!((area(&s) - 16.0).abs() < 1e-9);
        assert!((100..220).contains(&s.triangles.len()), "{}", s.triangles.len());
        assert!((0..s.triangles.len()).all(|t| quality(s.corners(t)) > 0.5));
        assert!(s.triangles.iter().all(|t| t.face == 5));
        assert_eq!(s.curves.len(), 32);
        // 邊界的節點剛好是指定的。
        let border = s.points.iter().filter(|p| p[0] == 0.0 || p[1] == 0.0 || p[0] == 4.0 || p[1] == 4.0).count();
        assert_eq!(border, 32);
    }

    /// 切成 16 份的半圓柱面，改成 4 份：多出來的邊界點要拿掉，內部的點留在曲面上。
    #[test]
    fn remesh_follows_a_curved_face() {
        let n = 16;
        let at = |i: usize, z: f64| { let a = std::f64::consts::PI * i as f64 / n as f64; [a.cos(), a.sin(), z] };
        let points: Vec<P3> = (0..=n).map(|i| at(i, 0.0)).chain((0..=n).map(|i| at(i, 3.0))).collect();
        let triangles = (0..n).flat_map(|i| [[i, i + 1, n + 2 + i], [i, n + 2 + i, n + 1 + i]]).collect();
        let arc = |curve: usize, first: usize, z: f64| Chain { curve, nodes: (first..=first + n).collect(), wanted: (1..4).map(|k| (f64::from(k) / 4.0, at(4 * k as usize, z))).collect() };
        let line = |curve: usize, a: usize, x: f64| Chain { curve, nodes: vec![a, a + n + 1], wanted: (1..4).map(|k| (f64::from(k) / 4.0, [x, 0.0, 0.75 * f64::from(k)])).collect() };
        let s = remesh(points, triangles, 0, &[arc(0, 0, 0.0), arc(1, n + 1, 3.0), line(2, 0, 1.0), line(3, n, -1.0)], &Round, &|_| 0.75).unwrap();
        assert_eq!(s.curves.len(), 16);
        assert!(s.points.iter().all(|p| (p[0].hypot(p[1]) - 1.0).abs() < 1e-9));
        assert!((0..s.triangles.len()).all(|t| quality(s.corners(t)) > 0.4));
    }

    #[test]
    fn pin_marks_wanted_and_extra_points() {
        let mut r = start(&|_| 1.0);
        r.pin(&sides(4)[0]).unwrap();
        assert_eq!(r.s.points.len(), 7);
        assert_eq!(r.kind, [Kind::Fixed, Kind::Fixed, Kind::Free, Kind::Free, Kind::Fixed, Kind::Fixed, Kind::Fixed]);
        assert_eq!(r.s.curves.len(), 4);
        // 原本就有的點只有位置剛好時才保留。
        let mut r = start(&|_| 1.0);
        r.s.split([0, 1], &[0], [1.0, 0.0, 0.0]);
        r.kind.push(Kind::Free);
        r.pin(&Chain { curve: 0, nodes: vec![0, 4, 1], wanted: vec![(0.5, [2.0, 0.0, 0.0])] }).unwrap();
        assert_eq!((r.kind[4], r.kind[5]), (Kind::Extra, Kind::Fixed));
    }

    #[test]
    fn kind_used_looks_only_at_triangles() {
        let mut r = pinned(2, &|_| 1.0);
        assert!(r.kind_used(Kind::Fixed) && !r.kind_used(Kind::Extra));
        r.kind.push(Kind::Extra);
        r.s.points.push([9.0; 3]);
        assert!(!r.kind_used(Kind::Extra));
    }

    #[test]
    fn split_long_leaves_the_border_alone() {
        let mut r = pinned(4, &|_| 1.0);
        r.split_long();
        assert_eq!(r.s.curves.len(), 16);
        assert_eq!(r.kind.len(), r.s.points.len());
        assert!(r.s.around().keys().all(|&[a, b]| distance(r.s.points[a], r.s.points[b]) <= 4.0 / 3.0 + 1e-9));
        assert!((area(&r.s) - 16.0).abs() < 1e-9);
    }

    #[test]
    fn fans_list_the_triangles_of_each_point() {
        assert_eq!(start(&|_| 1.0).fans(), [vec![0, 1], vec![0], vec![0, 1], vec![1]]);
    }

    #[test]
    fn collapse_short_removes_crowded_and_extra_points() {
        let mut r = pinned(4, &|_| 0.3);
        r.split_long();
        let before = r.s.triangles.len();
        r.size = &|_| 1.0;
        r.collapse_short();
        assert!(r.s.triangles.len() < before / 2);
        assert!((area(&r.s) - 16.0).abs() < 1e-9 && r.s.curves.len() == 16);
        // 邊界上不要的點。
        let mut r = pinned(4, &|_| 1.0);
        r.split_long();
        let edge = r.s.curves.keys().copied().next().unwrap();
        let (beside, at) = (r.s.around().remove(&edge).unwrap(), middle(r.s.points[edge[0]], r.s.points[edge[1]]));
        r.s.split(edge, &beside, at);
        r.kind.push(Kind::Extra);
        r.collapse_short();
        assert!(!r.kind_used(Kind::Extra) && r.s.curves.len() == 16);
    }

    #[test]
    fn can_collapse_refuses_to_turn_triangles_over() {
        // 中央一個點，四個三角形。
        let mut r = start(&|_| 5.0);
        r.s.split([0, 2], &[0, 1], [2.0, 2.0, 0.0]);
        r.kind.push(Kind::Free);
        assert!(r.can_collapse(4, 0, &r.fans()));
        // 1 和 3 沒有直接相連，併起來兩側會黏在一起。
        assert!(!r.can_collapse(3, 1, &r.fans()));
        r.size = &|_| 1.0;
        assert!(!r.can_collapse(4, 0, &r.fans()), "會產生太長的邊");
    }

    #[test]
    fn smooth_centres_inner_points() {
        let mut r = start(&|_| 1.0);
        r.s.split([0, 2], &[0, 1], [0.5, 1.0, 0.0]);
        r.kind = vec![Kind::Fixed, Kind::Fixed, Kind::Fixed, Kind::Fixed, Kind::Free];
        for _ in 0..20 {
            r.smooth();
        }
        assert!(distance(r.s.points[4], [2.0, 2.0, 0.0]) < 1e-3);
        assert_eq!(r.s.points[..4], SQUARE);
    }

    #[test]
    fn compact_drops_unused_points() {
        let mut r = pinned(1, &|_| 1.0);
        r.s.points.insert(0, [9.0; 3]);
        r.s.triangles.iter_mut().for_each(|t| t.nodes = t.nodes.map(|n| n + 1));
        r.s.curves = r.s.curves.iter().map(|(e, c)| (e.map(|n| n + 1), *c)).collect();
        r.compact();
        assert_eq!(r.s.points.len(), 4);
        assert!((area(&r.s) - 16.0).abs() < 1e-12);
        assert!(r.s.curves.keys().flatten().all(|&n| n < 4));
    }
}
