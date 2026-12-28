//! 樑用的線網格：把每塊等斷面的直桿換成一條通過形心的線，並量出斷面。
//!
//! 斷面的面積和慣性矩直接由端面的輪廓積分，再和矩形、圓、圓管、方管、I 形比較，取最接近的。
//! I 形根部的圓角會忽略，所以容許差幾個百分點。
//!
//! 兩根桿件接在一起時，端點延伸到另一根的中心線，兩條線才會共用節點。

use crate::{Error, FaceId, MAX_ELEMENTS, Seeds, merge_nodes, seeds::Groups, tolerance};
use fem_core::Profile;
use fem_geom::{OrientedEdge, P3, Solid, TriMesh, cross, distance, dot, sub};
use std::collections::BTreeMap;

/// 斷面性質和標準形狀最多差多少。
const CLOSE: f64 = 0.06;
/// 桿件的體積和斷面積 × 長度最多差多少；小孔可以忽略。
const HOLES: f64 = 0.1;

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum BeamProblem {
    #[error("不是等斷面的直桿")]
    NotPrismatic,
    #[error("的斷面不是矩形、圓、圓管、方管或 I 形")]
    Section,
}

/// 一根桿件。
#[derive(Clone, Debug, PartialEq)]
pub struct Member {
    /// 兩端的形心。
    pub ends: [P3; 2],
    pub profile: Profile,
    /// 斷面的 1 方向。
    pub n1: P3,
}

/// 幾何面在樑上的位置，用來轉換拘束與載重。
#[derive(Clone, Debug, PartialEq)]
pub struct OnBeam {
    /// 面涵蓋的節點；端面只有一個。
    pub nodes: Vec<usize>,
    /// 側面涵蓋的元素，以及各分到多少（總和是 1）。端面是空的。
    pub elements: Vec<(usize, f64)>,
    /// 面的形心。
    pub centre: P3,
    /// 有方向的面積，朝外。
    pub area: P3,
    /// 面積的大小；曲面的 `area` 會互相抵消，這個不會。
    pub size: f64,
}

#[derive(Clone, Debug, Default)]
pub struct BeamMesh {
    pub nodes: Vec<P3>,
    pub lines: Vec<[usize; 2]>,
    /// 每個元素來自第幾塊。
    pub element_part: Vec<usize>,
    /// 每塊一根。
    pub members: Vec<Member>,
    pub faces: BTreeMap<FaceId, OnBeam>,
}

impl BeamMesh {
    /// 面涵蓋的節點，端面只有一個。
    pub fn face_nodes(&self, face: FaceId) -> Vec<usize> {
        self.faces.get(&face).map_or(Vec::new(), |on| on.nodes.clone())
    }

    /// 分成幾個不相連的部分。
    pub fn pieces(&self) -> usize {
        let mut links = Groups::new(self.nodes.len());
        self.lines.iter().for_each(|&[a, b]| links.join(a, b));
        let mut roots: Vec<usize> = self.lines.iter().map(|l| links.root(l[0])).collect();
        roots.sort_unstable();
        roots.dedup();
        roots.len()
    }
}

/// 端面的輪廓，用形心與兩個互相垂直的方向表示。
struct Outline {
    centre: P3,
    axes: [P3; 2],
    loops: Vec<Vec<[f64; 2]>>,
    area: f64,
    /// ∫y²、∫x²、∫xy。
    second: [f64; 3],
}

/// 多邊形的面積、一次矩與二次矩：∫1、∫x、∫y、∫y²、∫x²、∫xy。逆時針為正。
fn moments(p: &[[f64; 2]]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for i in 0..p.len() {
        let ([x0, y0], [x1, y1]) = (p[i], p[(i + 1) % p.len()]);
        let c = x0 * y1 - x1 * y0;
        let terms = [
            c / 2.0, c * (x0 + x1) / 6.0, c * (y0 + y1) / 6.0,
            c * (y0 * y0 + y0 * y1 + y1 * y1) / 12.0, c * (x0 * x0 + x0 * x1 + x1 * x1) / 12.0,
            c * (x0 * y1 + 2.0 * x0 * y0 + 2.0 * x1 * y1 + x1 * y0) / 24.0,
        ];
        out.iter_mut().zip(terms).for_each(|(o, t)| *o += t);
    }
    out
}

impl Outline {
    /// `faces` 是同一個平面上的面，合起來是整個端面。
    fn new(solid: &Solid, faces: &[usize]) -> Option<Self> {
        let normal = solid.plane_normal(*faces.first()?)?;
        let points = |ring: &Vec<OrientedEdge>| -> Vec<P3> {
            ring.iter().flat_map(|e| {
                let n = if solid.edges()[e.edge].straight { 1 } else { 48 };
                let at: Vec<f64> = (0..=n).map(|i| f64::from(i) / f64::from(n)).collect();
                let mut points = solid.edge_points(e.edge, &at);
                if !e.forward {
                    points.reverse();
                }
                points.pop();
                points
            }).collect()
        };
        let rings: Vec<Vec<Vec<P3>>> = faces.iter().map(|&f| solid.faces()[f].loops.iter().map(points).collect()).collect();
        // 1 方向沿著最長的直線邊；沒有直線邊（圓）時任意取。
        let longest = faces.iter().flat_map(|&f| solid.faces()[f].loops.iter().flatten()).filter(|e| solid.edges()[e.edge].straight)
            .max_by(|a, b| solid.edge_length(a.edge).total_cmp(&solid.edge_length(b.edge)));
        let along = match longest {
            Some(e) => {
                let [a, b] = solid.edges()[e.edge].vertices.map(|v| solid.vertices()[v]);
                sub(b, a)
            }
            None => {
                let least = (0..3).min_by(|&a, &b| normal[a].abs().total_cmp(&normal[b].abs()))?;
                cross(normal, std::array::from_fn(|a| f64::from(a == least)))
            }
        };
        let u = along.map(|c| c / dot(along, along).sqrt());
        let axes = [u, cross(normal, u)];
        let origin = *rings.first()?.first()?.first()?;
        let flat = |l: &[P3], from: P3| -> Vec<[f64; 2]> { l.iter().map(|&p| axes.map(|a| dot(sub(p, from), a))).collect() };
        let total = |from: P3| {
            let mut sum = [0.0; 6];
            for face in &rings {
                let all: Vec<[f64; 6]> = face.iter().map(|l| moments(&flat(l, from))).collect();
                // 每個面中面積最大的是外圈，其他是孔。
                let outer = all.iter().map(|m| m[0].abs()).fold(0.0, f64::max);
                for m in all {
                    let sign = m[0].signum() * if m[0].abs() == outer { 1.0 } else { -1.0 };
                    sum.iter_mut().zip(m).for_each(|(s, m)| *s += sign * m);
                }
            }
            sum
        };
        let first = total(origin);
        let centre = std::array::from_fn(|a| origin[a] + (first[1] * axes[0][a] + first[2] * axes[1][a]) / first[0]);
        let m = total(centre);
        let loops = rings.iter().flatten().map(|l| flat(l, centre)).collect();
        Some(Self { centre, axes, loops, area: m[0], second: [m[3], m[4], m[5]] })
    }

    /// 沿第 `axis` 方向、另一個座標是 `at` 的直線，穿過材料的總長度。
    fn chord(&self, axis: usize, at: f64) -> f64 {
        let mut hits: Vec<f64> = self.loops.iter().flat_map(|l| (0..l.len()).filter_map(|i| {
            let (p, q) = (l[i], l[(i + 1) % l.len()]);
            let (a, b) = (p[1 - axis] - at, q[1 - axis] - at);
            ((a > 0.0) != (b > 0.0)).then(|| p[axis] + (q[axis] - p[axis]) * a / (a - b))
        })).collect();
        hits.sort_by(f64::total_cmp);
        hits.chunks_exact(2).map(|h| h[1] - h[0]).sum()
    }

    /// 最接近的標準斷面，以及它的 1 方向。
    fn profile(&self) -> Option<(Profile, P3)> {
        let extent = |a: usize| self.loops.iter().flatten().fold([f64::INFINITY, f64::NEG_INFINITY], |[l, h], p| [l.min(p[a]), h.max(p[a])]);
        let [x, y] = [extent(0), extent(1)];
        let size = [x[1] - x[0], y[1] - y[0]];
        // 形心不在正中央，或主軸是斜的，都不是這裡的形狀。
        let centred = [x, y].iter().zip(size).all(|(e, s)| (e[0] + e[1]).abs() < 0.02 * s);
        if !centred || self.second[2].abs() > 0.02 * (self.second[0] * self.second[1]).sqrt() {
            return None;
        }
        let walls = [self.chord(0, 0.0), self.chord(1, 0.0)];
        let mut found: Option<(f64, Profile, P3)> = None;
        // 第 `h` 方向是高度方向。
        for h in [1, 0] {
            let b = 1 - h;
            let flange = self.chord(h, 0.375 * size[b]) / 2.0;
            for p in [
                Profile::Circ { r: size[b] / 2.0 },
                Profile::Pipe { r: size[b] / 2.0, t: walls[b] / 2.0 },
                Profile::Rect { a: size[b], b: size[h] },
                Profile::Box { a: size[b], b: size[h], t: walls[b] / 2.0 },
                Profile::I { h: size[h], b: size[b], tf: flange, tw: walls[b] },
            ] {
                if !p.valid() {
                    continue;
                }
                let q = p.properties();
                let off = [q.area / self.area, q.i1 / self.second[b], q.i2 / self.second[h]].into_iter().map(|r| (r - 1.0).abs()).fold(0.0, f64::max);
                if off < found.as_ref().map_or(CLOSE, |f| f.0 - 1e-9) {
                    found = Some((off, p, self.axes[b]));
                }
            }
        }
        // 量出來的尺寸有捨入誤差，取到 0.0001 mm。
        found.map(|(_, p, n1)| (tidy(p), n1))
    }
}

fn tidy(p: Profile) -> Profile {
    let r = |v: f64| (v * 1e4).round() / 1e4;
    match p {
        Profile::Rect { a, b } => Profile::Rect { a: r(a), b: r(b) },
        Profile::Circ { r: x } => Profile::Circ { r: r(x) },
        Profile::Pipe { r: x, t } => Profile::Pipe { r: r(x), t: r(t) },
        Profile::Box { a, b, t } => Profile::Box { a: r(a), b: r(b), t: r(t) },
        Profile::I { h, b, tf, tw } => Profile::I { h: r(h), b: r(b), tf: r(tf), tw: r(tw) },
    }
}

/// 斷面最遠的點離形心多遠。
fn reach(p: &Profile) -> f64 {
    p.points().iter().map(|q| q[0].hypot(q[1])).fold(0.0, f64::max)
}

/// 找出桿件的兩端與斷面。端面被線分成好幾個面也可以。
pub fn member(solid: &Solid) -> Result<Member, BeamProblem> {
    let volume = solid.volume().map_err(|_| BeamProblem::NotPrismatic)?;
    let tol = 1e-6 * solid.bounds().map(|[lo, hi]| distance(lo, hi)).map_err(|_| BeamProblem::NotPrismatic)?;
    // 每個平面上的一點，用面的邊界頂點。
    let on = |f: usize| solid.vertices()[solid.edges()[solid.faces()[f].loops[0][0].edge].vertices[0]];
    let flat: Vec<(usize, P3)> = (0..solid.faces().len()).filter_map(|f| Some((f, solid.plane_normal(f)?))).collect();
    let mut best: Option<(f64, Outline, P3)> = None;
    for &(f, n) in &flat {
        let depth = |p: P3| dot(sub(p, on(f)), n);
        let [low, high] = solid.vertices().iter().fold([0.0f64; 2], |[l, h], &v| [l.min(depth(v)), h.max(depth(v))]);
        // 整個零件都在這個面的同一側，它才是端面。
        let length = if low > -tol { high } else if high < tol { low } else { continue };
        if best.as_ref().is_some_and(|b| length.abs() <= b.0 + tol) {
            continue;
        }
        let end = |place: f64| -> Option<Outline> {
            let faces: Vec<usize> = flat.iter().filter(|(g, m)| (dot(n, *m).abs() - 1.0).abs() < 1e-6 && (depth(on(*g)) - place).abs() < tol).map(|g| g.0).collect();
            Outline::new(solid, &faces)
        };
        let (Some(a), Some(b)) = (end(0.0), end(length)) else { continue };
        let full = volume / (a.area * length.abs());
        // 另一端的形心要在正對面，面積也要相同，否則是斜的或有錐度。
        let far = at(a.centre, n, length);
        if (1.0 - HOLES..1.02).contains(&full) && (b.area / a.area - 1.0).abs() < 1e-3 && distance(b.centre, far) < 1e-3 * length.abs() {
            best = Some((length.abs(), a, far));
        }
    }
    let (_, end, far) = best.ok_or(BeamProblem::NotPrismatic)?;
    let (profile, n1) = end.profile().ok_or(BeamProblem::Section)?;
    Ok(Member { ends: [end.centre, far], profile, n1 })
}

/// 兩條直線最接近的位置，用各自從起點量的距離表示。平行時沒有答案。
fn nearest(p: P3, u: P3, q: P3, v: P3) -> Option<[f64; 2]> {
    let (b, w) = (dot(u, v), sub(p, q));
    let det = 1.0 - b * b;
    if det < 1e-6 {
        return None;
    }
    let (d, e) = (dot(u, w), dot(v, w));
    Some([(b * e - d) / det, (e - b * d) / det])
}

fn at(p: P3, u: P3, s: f64) -> P3 {
    std::array::from_fn(|a| p[a] + s * u[a])
}

/// 每根桿件的端點延伸到相接桿件的中心線。回傳每根的起點、方向，以及上面一定要有節點的位置（由小到大）。
fn joints(members: &[Member]) -> Vec<(P3, P3, Vec<f64>)> {
    let lines: Vec<(P3, P3, f64)> = members.iter().map(|m| {
        let along = sub(m.ends[1], m.ends[0]);
        let length = dot(along, along).sqrt();
        (m.ends[0], along.map(|c| c / length), length)
    }).collect();
    let mut stops: Vec<Vec<f64>> = lines.iter().map(|l| vec![0.0, l.2]).collect();
    for (i, &(p, u, length)) in lines.iter().enumerate() {
        for (j, &(q, v, other)) in lines.iter().enumerate().filter(|(j, _)| *j != i) {
            let Some([s, t]) = nearest(p, u, q, v) else { continue };
            let (mine, theirs) = (1.05 * reach(&members[i].profile), 1.05 * reach(&members[j].profile));
            if distance(at(p, u, s), at(q, v, t)) > 0.02 * mine.min(theirs) || t < -mine || t > other + mine {
                continue;
            }
            // 端點在另一根的斷面範圍內，就移到交點。
            for (end, place) in [(0, 0.0), (1, length)] {
                if (s - place).abs() <= theirs {
                    stops[i][end] = s;
                    // 另一根在交點也要有節點；它自己的端點如果也在附近，會移到同一點。
                    if t > mine && t < other - mine {
                        stops[j].push(t);
                    }
                }
            }
        }
    }
    lines.into_iter().zip(stops).map(|((p, u, _), mut s)| {
        s.sort_by(f64::total_cmp);
        (p, u, s)
    }).collect()
}

/// 每塊換成一根樑。
pub fn beam_mesh(solids: &[&Solid], seeds: &Seeds) -> Result<BeamMesh, Error> {
    if !(seeds.size.is_finite() && seeds.size > 0.0) {
        return Err(Error::Size);
    }
    let members = solids.iter().enumerate().map(|(p, s)| member(s).map_err(|e| Error::Beam(p, e))).collect::<Result<Vec<_>, _>>()?;
    let mut out = BeamMesh::default();
    let axes = joints(&members);
    for (part, ((start, along, stops), m)) in axes.iter().zip(&members).enumerate() {
        let length = distance(m.ends[0], m.ends[1]);
        // 沿著桿件的邊有指定份數時，照份數切。
        let wanted = seeds.edges.iter().filter(|((p, e), _)| {
            let [a, b] = solids[part].edges()[*e].vertices.map(|v| solids[part].vertices()[v]);
            *p == part && solids[part].edges()[*e].straight && (dot(sub(b, a), *along).abs() / length - 1.0).abs() < 1e-6
        }).map(|(_, &n)| n).max();
        let size = wanted.map_or(seeds.size, |n| length / n.max(1) as f64);
        let base = out.nodes.len();
        out.nodes.push(at(*start, *along, stops[0]));
        for w in stops.windows(2) {
            let n = ((w[1] - w[0]) / size - 1e-6).ceil().max(1.0);
            if out.lines.len() as f64 + n > MAX_ELEMENTS as f64 {
                return Err(Error::TooMany(out.lines.len() + n as usize));
            }
            out.nodes.extend((1..=n as usize).map(|i| at(*start, *along, w[0] + (w[1] - w[0]) * i as f64 / n)));
        }
        out.lines.extend((base..out.nodes.len() - 1).map(|i| [i, i + 1]));
        out.element_part.resize(out.lines.len(), part);
    }
    let shortest = out.lines.iter().map(|l| distance(out.nodes[l[0]], out.nodes[l[1]])).fold(f64::INFINITY, f64::min);
    let new = merge_nodes(&mut out.nodes, (1e-3 * shortest).max(solids.iter().map(|s| tolerance(s)).fold(0.0, f64::max)));
    out.lines.iter_mut().flatten().for_each(|n| *n = new[*n]);
    out.lines.iter().position(|l| l[0] == l[1]).map_or(Ok(()), |e| Err(Error::Distorted(out.element_part[e])))?;
    out.members = members;
    for (p, solid) in solids.iter().enumerate() {
        let [lo, hi] = solid.bounds().map_err(|e| Error::Geometry(e.to_string()))?;
        let display = solid.display_mesh(1e-3 * distance(lo, hi)).map_err(|e| Error::Geometry(e.to_string()))?;
        for f in 0..solid.faces().len() {
            let on = place(&out, p, f, &display);
            out.faces.insert((p, f), on);
        }
    }
    Ok(out)
}

/// 幾何面落在桿件的哪一段。
fn place(mesh: &BeamMesh, part: usize, face: usize, display: &TriMesh) -> OnBeam {
    let m = &mesh.members[part];
    let along = sub(m.ends[1], m.ends[0]);
    let length = dot(along, along).sqrt();
    let along = along.map(|c| c / length);
    let depth = |p: P3| dot(sub(p, m.ends[0]), along);
    let (mut centre, mut area, mut total) = ([0.0; 3], [0.0; 3], 0.0);
    let mut span = [f64::INFINITY, f64::NEG_INFINITY];
    for (t, _) in display.triangles.iter().zip(&display.tri_face).filter(|(_, f)| **f as usize == face) {
        let x = t.map(|i| display.positions[i as usize]);
        let n = cross(sub(x[1], x[0]), sub(x[2], x[0])).map(|c| 0.5 * c);
        let up = display.normals[t[0] as usize];
        let size = dot(n, n).sqrt();
        let sign = if dot(n, up) < 0.0 { -1.0 } else { 1.0 };
        for a in 0..3 {
            area[a] += sign * n[a];
            centre[a] += size * (x[0][a] + x[1][a] + x[2][a]) / 3.0;
        }
        total += size;
        x.iter().for_each(|&p| span = [span[0].min(depth(p)), span[1].max(depth(p))]);
    }
    let centre = centre.map(|c| c / total);
    let mine: Vec<usize> = (0..mesh.lines.len()).filter(|&e| mesh.element_part[e] == part).collect();
    let mut nodes: Vec<usize> = mine.iter().flat_map(|&e| mesh.lines[e]).collect();
    nodes.sort_unstable();
    nodes.dedup();
    let closest = |to: f64| nodes.iter().copied().min_by(|&a, &b| (depth(mesh.nodes[a]) - to).abs().total_cmp(&(depth(mesh.nodes[b]) - to).abs()));
    let tol = 1e-6 * length;
    // 沒有長度的面是端面。
    if span[1] - span[0] < tol {
        return OnBeam { nodes: closest(span[0]).into_iter().collect(), elements: Vec::new(), centre, area, size: total };
    }
    // 端點可能因為接到別根而延伸，最外面的元素算到原本的端面為止。
    let mut elements: Vec<(usize, f64)> = mine.iter().filter_map(|&e| {
        let [a, b] = mesh.lines[e].map(|n| depth(mesh.nodes[n]));
        let overlap = b.min(span[1]) - a.max(span[0]);
        (overlap > tol).then_some((e, overlap))
    }).collect();
    let covered: f64 = elements.iter().map(|e| e.1).sum();
    elements.iter_mut().for_each(|e| e.1 /= covered);
    let mut on: Vec<usize> = nodes.iter().copied().filter(|&n| (span[0] - tol..=span[1] + tol).contains(&depth(mesh.nodes[n]))).collect();
    if on.is_empty() {
        on.extend(closest(0.5 * (span[0] + span[1])));
    }
    OnBeam { nodes: on, elements, centre, area, size: total }
}

/// 斷面的說明，給介面顯示。
pub fn describe(p: &Profile) -> String {
    match *p {
        Profile::Rect { a, b } => format!("矩形 {a} × {b}"),
        Profile::Circ { r } => format!("圓 半徑 {r}"),
        Profile::Pipe { r, t } => format!("圓管 外半徑 {r}、厚 {t}"),
        Profile::Box { a, b, t } => format!("方管 {a} × {b}、厚 {t}"),
        Profile::I { h, b, tf, tw } => format!("I 形 高 {h}、寬 {b}、翼板 {tf}、腹板 {tw}"),
    }
}

/// 斷面最大的外形尺寸，用來判斷桿件夠不夠細長。
pub fn depth(p: &Profile) -> f64 {
    let [x, y] = p.points().iter().fold([0.0f64; 2], |m, q| [m[0].max(q[0].abs()), m[1].max(q[1].abs())]);
    2.0 * x.max(y)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{brick, cut, face_at, h_beam, rolled, shaft, tube};
    use std::f64::consts::PI;

    fn near(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} 應為 {b}");
    }

    fn block(lo: P3, hi: P3) -> Solid {
        Solid::block(lo, hi).unwrap()
    }

    #[test]
    fn moments_of_a_rectangle() {
        let m = moments(&[[1.0, 0.0], [4.0, 0.0], [4.0, 2.0], [1.0, 2.0]]);
        for (got, want) in m.into_iter().zip([6.0, 15.0, 6.0, 8.0, 42.0, 15.0]) {
            near(got, want, 1e-12);
        }
    }

    #[test]
    fn outline_measures_the_end_face() {
        let s = rolled(200.0, 100.0, 5.5, 8.0, 0.0, 500.0);
        let o = Outline::new(&s, &[face_at(&s, [0.0, 0.0, 0.0])]).unwrap();
        let want = Profile::I { h: 200.0, b: 100.0, tf: 8.0, tw: 5.5 }.properties();
        near(o.area, want.area, 1e-6);
        assert!(o.centre.iter().all(|c| c.abs() < 1e-9) && o.second[2].abs() < 1e-3);
        let mut second = [o.second[0], o.second[1]];
        second.sort_by(f64::total_cmp);
        near(second[1] / want.i1, 1.0, 1e-9);
        near(second[0] / want.i2, 1.0, 1e-9);
        assert!(Outline::new(&shaft(), &[(0..).find(|&f| shaft().faces()[f].kind != fem_geom::FaceKind::Plane).unwrap()]).is_none());
    }

    #[test]
    fn chord_adds_the_pieces_inside() {
        let s = tube(50.0, 100.0, 2.0, 300.0);
        let o = Outline::new(&s, &[face_at(&s, [0.0, 1.0, 50.0])]).unwrap();
        let mut both = [o.chord(0, 0.0), o.chord(1, 0.0)];
        both.sort_by(f64::total_cmp);
        near(both[0], 4.0, 1e-9);
        near(both[1], 4.0, 1e-9);
        near(o.chord(0, 1e3), 0.0, 0.0);
    }

    #[test]
    fn member_recognises_standard_sections() {
        let m = member(&rolled(200.0, 100.0, 5.5, 8.0, 0.0, 500.0)).unwrap();
        assert_eq!(m.profile, Profile::I { h: 200.0, b: 100.0, tf: 8.0, tw: 5.5 });
        near(m.n1[1].abs(), 1.0, 1e-12);
        near(distance(m.ends[0], m.ends[1]), 500.0, 1e-9);
        // 根部圓角與螺栓孔可以忽略。
        assert_eq!(member(&rolled(200.0, 100.0, 5.5, 8.0, 6.0, 500.0)).unwrap().profile, m.profile);
        assert_eq!(member(&h_beam()).unwrap().profile, m.profile);
        // 轉 90 度再對調兩邊是同一個斷面，所以用 1 方向分辨。
        let hollow = member(&tube(50.0, 100.0, 2.0, 800.0)).unwrap();
        let a = if hollow.n1[1].abs() > 0.5 { 50.0 } else { 100.0 };
        assert_eq!(hollow.profile, Profile::Box { a, b: 150.0 - a, t: 2.0 });
        let rect = member(&brick()).unwrap();
        assert!(matches!(rect.profile, Profile::Rect { a, b } if a.min(b) == 1.0 && a.max(b) == 2.0));
        near(distance(rect.ends[0], rect.ends[1]), 4.0, 1e-9);
    }

    #[test]
    fn member_recognises_round_bars() {
        let part = cut(&[shaft()], [0.0, 0.0, 60.0], [0.0, 0.0, 1.0]).into_iter().find(|p| p.bounds().unwrap()[1][2] < 61.0).unwrap();
        // 端面多了半徑 12 的線，分成兩個面，仍然要看得出是圓柱。
        let bar = member(&part).unwrap();
        assert_eq!(bar.profile, Profile::Circ { r: 20.0 });
        near(distance(bar.ends[0], bar.ends[1]), 60.0, 1e-9);
    }

    #[test]
    fn member_refuses_other_shapes() {
        assert_eq!(member(&shaft()), Err(BeamProblem::NotPrismatic));
        assert_eq!(member(&crate::testing::wedge()), Err(BeamProblem::Section), "三角形斷面");
        // T 形的形心不在中央。
        let tee = Solid::union(&[block([0.0; 3], [100.0, 20.0, 2.0]), block([0.0, 9.0, 2.0], [100.0, 11.0, 20.0])]).unwrap();
        assert_eq!(member(&tee), Err(BeamProblem::Section));
    }

    #[test]
    fn tidy_and_describe_the_profile() {
        assert_eq!(tidy(Profile::Pipe { r: 5.000_000_01, t: 0.999_999_9 }), Profile::Pipe { r: 5.0, t: 1.0 });
        for (p, text, size) in [
            (Profile::Rect { a: 2.0, b: 3.5 }, "矩形 2 × 3.5", 3.5),
            (Profile::Circ { r: 4.0 }, "圓 半徑 4", 8.0),
            (Profile::Pipe { r: 5.0, t: 1.0 }, "圓管 外半徑 5、厚 1", 10.0),
            (Profile::Box { a: 5.0, b: 6.0, t: 1.0 }, "方管 5 × 6、厚 1", 6.0),
            (Profile::I { h: 9.0, b: 5.0, tf: 1.0, tw: 0.5 }, "I 形 高 9、寬 5、翼板 1、腹板 0.5", 9.0),
        ] {
            assert_eq!((tidy(p), describe(&p).as_str(), depth(&p)), (p, text, size));
        }
        near(reach(&Profile::Rect { a: 6.0, b: 8.0 }), 5.0, 1e-12);
        near(reach(&Profile::Circ { r: PI }), PI, 0.0);
    }

    #[test]
    fn nearest_points_of_two_lines() {
        let [s, t] = nearest([0.0; 3], [1.0, 0.0, 0.0], [3.0, -2.0, 1.0], [0.0, 1.0, 0.0]).unwrap();
        near(s, 3.0, 1e-12);
        near(t, 2.0, 1e-12);
        assert_eq!(at([1.0; 3], [0.0, 1.0, 0.0], 2.0), [1.0, 3.0, 1.0]);
        assert!(nearest([0.0; 3], [1.0, 0.0, 0.0], [0.0, 5.0, 0.0], [1.0, 0.0, 0.0]).is_none());
    }

    /// 柱子頂著橫樑：柱頂延伸到橫樑的中心線，橫樑在那裡多一個節點。
    #[test]
    fn joints_extend_to_the_other_centre_line() {
        let (beam, post) = (block([0.0, -5.0, 100.0], [200.0, 5.0, 120.0]), block([75.0, -5.0, 0.0], [85.0, 5.0, 100.0]));
        let members = [member(&beam).unwrap(), member(&post).unwrap()];
        let j = joints(&members);
        assert_eq!((j[0].2.len(), j[1].2.len()), (3, 2));
        near(at(j[0].0, j[0].1, j[0].2[1])[0], 80.0, 1e-9);
        assert!(j[1].2.iter().any(|&s| (at(j[1].0, j[1].1, s)[2] - 110.0).abs() < 1e-9));
        let m = beam_mesh(&[&beam, &post], &Seeds::size(1e3)).unwrap();
        assert_eq!((m.nodes.len(), m.lines.len(), m.pieces()), (4, 3, 1));
        // 轉角：兩根的端點都移到交點。
        let corner = beam_mesh(&[&beam, &block([0.0, -5.0, 0.0], [10.0, 5.0, 100.0])], &Seeds::size(1e3)).unwrap();
        assert_eq!((corner.nodes.len(), corner.lines.len()), (3, 2));
        assert!(corner.nodes.iter().any(|n| distance(*n, [5.0, 0.0, 110.0]) < 1e-9));
        // 離太遠就不相連。
        assert_eq!(beam_mesh(&[&beam, &block([75.0, -5.0, 0.0], [85.0, 5.0, 80.0])], &Seeds::size(50.0)).unwrap().pieces(), 2);
    }

    #[test]
    fn beam_mesh_follows_size_and_seeds() {
        let b = block([0.0; 3], [100.0, 10.0, 20.0]);
        let run = |seeds: &Seeds| beam_mesh(&[&b], seeds).map(|m| (m.lines.len(), m.nodes.len()));
        assert_eq!(run(&Seeds::size(9.0)).unwrap(), (12, 13));
        let mut seeds = Seeds::size(9.0);
        seeds.edges.insert((0, crate::testing::edge_at(&b, [50.0, 0.0, 0.0])), 5);
        assert_eq!(run(&seeds).unwrap(), (5, 6));
        assert!(matches!(run(&Seeds::size(0.0)), Err(Error::Size)));
        assert!(matches!(run(&Seeds::size(1e-5)), Err(Error::TooMany(_))));
        assert!(matches!(beam_mesh(&[&b, &shaft()], &Seeds::size(9.0)), Err(Error::Beam(1, BeamProblem::NotPrismatic))));
        // 切成兩段的桿件在切口相連。
        let halves = cut(&[b.clone()], [40.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let m = beam_mesh(&halves.iter().collect::<Vec<_>>(), &Seeds::size(10.0)).unwrap();
        assert_eq!((m.lines.len(), m.nodes.len(), m.pieces()), (10, 11, 1));
    }

    #[test]
    fn place_maps_faces_to_nodes_and_elements() {
        let b = block([0.0; 3], [100.0, 10.0, 20.0]);
        let m = beam_mesh(&[&b], &Seeds::size(10.0)).unwrap();
        let on = |p: P3| &m.faces[&(0, face_at(&b, p))];
        let end = on([100.0, 5.0, 10.0]);
        assert!(end.elements.is_empty() && end.nodes.len() == 1 && m.nodes[end.nodes[0]][0] == 100.0);
        near(end.area[0], 200.0, 1e-9);
        let top = on([50.0, 5.0, 20.0]);
        assert_eq!((top.nodes.len(), top.elements.len()), (11, 10));
        assert_eq!(m.face_nodes((0, face_at(&b, [50.0, 5.0, 20.0]))), top.nodes);
        assert!(m.face_nodes((9, 9)).is_empty());
        near(top.elements.iter().map(|e| e.1).sum(), 1.0, 1e-12);
        assert!(distance(top.centre, [50.0, 5.0, 20.0]) < 1e-9 && (top.area[2] - 1000.0).abs() < 1e-9 && (top.size - 1000.0).abs() < 1e-9);
        // 只涵蓋一段的面。
        let line = fem_geom::CutPlane::new([25.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
        let split = b.split_face(face_at(&b, [50.0, 5.0, 20.0]), line).unwrap();
        let m = beam_mesh(&[&split], &Seeds::size(10.0)).unwrap();
        let part = &m.faces[&(0, face_at(&split, [10.0, 5.0, 20.0]))];
        assert_eq!((part.nodes.len(), part.elements.len()), (3, 3));
        near(part.elements.iter().map(|e| e.1).fold(1.0, f64::min), 0.2, 1e-9);
    }
}
