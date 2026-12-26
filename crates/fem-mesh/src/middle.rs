//! 自動抽中面：把薄板組成的實體（H 型鋼、方管、角鋼、加勁板）變成接在一起的中面。
//!
//! 1. 找出成對的平行平面，兩面的距離就是板厚，中間的平面就是中面。
//! 2. 板的邊碰到另一塊板時，延伸或縮短到對方的中面，例如腹板要延伸到翼板厚度的一半。圓角視為直角相交。
//! 3. 沿著相接的線把板切開，再切過孔的中心，得到三到六邊形的格子，相鄰的格子都共用整條邊。
//! 4. 每一格切成四邊形，做法和直接切在實體的面上相同。

use crate::{
    Error, Seeds, ShellMesh,
    body::Body,
    cells::{self, Cells, Line, P2, Path, arrange, at, gap, locate, minus},
    seeds,
    surface::{FaceId, Quads, Ring, quads},
};
use fem_geom::{FaceKind, OrientedEdge, P3, Solid, cross, distance, dot, sub};
use std::{collections::BTreeMap, f64::consts::PI};

/// 一塊等厚的平板。
#[derive(Clone, Debug, PartialEq)]
pub struct Plate {
    pub thickness: f64,
    /// 正面（SPOS）由哪些面組成。一般是面積較大的一側，例如翼板的外側。
    pub front: Vec<FaceId>,
    pub back: Vec<FaceId>,
}

/// 寬度至少是厚度的幾倍才算薄板。
const SLENDER: f64 = 1.5;
/// 曲線邊界用幾段折線表示。
const SMOOTH: usize = 128;
/// 切割線的上限，避免格子互相影響而無止境地切下去。
const MAX_LINES: usize = 1000;

fn unit(p: P3) -> P3 {
    let len = dot(p, p).sqrt();
    p.map(|c| c / len)
}

fn step(p: P3, along: P3, t: f64) -> P3 {
    std::array::from_fn(|i| p[i] + t * along[i])
}

fn tolerance(solids: &[&Solid]) -> f64 {
    solids.iter().map(|s| crate::tolerance(s)).fold(1e-6, f64::max)
}

/// 實體上的一個平面。
struct Side {
    id: FaceId,
    /// 朝外的單位法線，以及平面到原點的有向距離。
    normal: P3,
    height: f64,
    area: f64,
    width: f64,
    /// 面內部的點。
    samples: Vec<P3>,
}

/// 面的邊界上的邊，不重複。
fn face_edges(solid: &Solid, face: usize) -> Vec<usize> {
    let mut out: Vec<usize> = solid.faces()[face].loops.iter().flatten().map(|e| e.edge).collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// 最長的直線邊的方向。
fn longest(solid: &Solid, faces: &[usize]) -> Option<P3> {
    faces.iter().flat_map(|&f| face_edges(solid, f)).filter(|&e| solid.edges()[e].straight).map(|e| {
        let [a, b] = solid.edge_ends(e);
        sub(b, a)
    }).fold(None, |best: Option<P3>, d| if best.is_some_and(|b| dot(b, b) >= dot(d, d) * (1.0 - 1e-9)) { best } else { Some(d) }).map(unit)
}

fn sides(solids: &[&Solid]) -> Result<Vec<Side>, Error> {
    let mut out = Vec::new();
    for (p, solid) in solids.iter().enumerate() {
        let size = crate::tolerance(solid) * 1e6;
        let mesh = solid.display_mesh(1e-3 * size).map_err(|e| Error::Geometry(e.to_string()))?;
        for f in (0..solid.faces().len()).filter(|&f| solid.faces()[f].kind == FaceKind::Plane) {
            let samples = solid.face_samples(&mesh, f, 20);
            let (Some(normal), Some(&on)) = (solid.plane_normal(f), samples.first()) else { continue };
            let normal = if dot(normal, mesh.face_normal(f as u32, on)) < 0.0 { normal.map(|c| -c) } else { normal };
            let area = mesh.triangles.iter().zip(&mesh.tri_face).filter(|(_, g)| **g as usize == f).map(|(t, _)| {
                let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
                let n = cross(sub(b, a), sub(c, a));
                0.5 * dot(n, n).sqrt()
            }).sum::<f64>();
            let long = longest(solid, &[f]).map_or(area.sqrt(), |d| {
                let along = face_edges(solid, f).into_iter().flat_map(|e| solid.edge_points(e, &[0.0, 0.25, 0.5, 0.75, 1.0])).map(|q| dot(q, d));
                let [lo, hi] = along.fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], x| [lo.min(x), hi.max(x)]);
                hi - lo
            });
            out.push(Side { id: (p, f), normal, height: dot(normal, on), area, width: area / long, samples });
        }
    }
    Ok(out)
}

/// 背對背、中間是薄薄一層材料的兩個面，以及厚度。
fn pairs(solids: &[&Solid], sides: &[Side], tol: f64) -> Vec<(usize, usize, f64)> {
    let covers = |a: &Side, b: &Side, t: f64| {
        let solid = solids[a.id.0];
        b.samples.iter().any(|&p| solid.face_contains(a.id.1, step(p, a.normal, t), 10.0 * tol))
    };
    let mut found = Vec::new();
    for (i, a) in sides.iter().enumerate() {
        for (j, b) in sides.iter().enumerate().skip(i + 1) {
            let t = a.height + b.height;
            if a.id.0 == b.id.0 && dot(a.normal, b.normal) < -1.0 + 1e-9 && t > 10.0 * tol && (covers(a, b, t) || covers(b, a, t)) {
                found.push((i, j, t));
            }
        }
    }
    // 只留最靠近的一對，否則兩塊翼板的外側也會被當成一塊很厚的板。
    let nearest = |i: usize| found.iter().filter(|f| f.0 == i || f.1 == i).map(|f| f.2).fold(f64::INFINITY, f64::min);
    found.iter().copied().filter(|&(i, j, t)| {
        t <= nearest(i).max(nearest(j)) + 10.0 * tol && sides[i].width.min(sides[j].width) >= SLENDER * t
    }).collect()
}

/// 找出所有薄板。每塊實體至少要有一塊。
pub fn plates(solids: &[&Solid]) -> Result<Vec<Plate>, Error> {
    let tol = tolerance(solids);
    let all = sides(solids)?;
    let pairs = pairs(solids, &all, tol);
    // 同一塊板的一側可能分成幾個面，例如翼板內側被腹板隔開。
    let mut groups: Vec<(f64, Vec<usize>)> = Vec::new();
    for &(i, j, t) in &pairs {
        let mut merged = (t, vec![i, j]);
        for g in std::mem::take(&mut groups) {
            if !g.1.iter().any(|k| merged.1.contains(k)) {
                groups.push(g);
            } else if (g.0 - t).abs() > 10.0 * tol {
                return Err(Error::Stepped(all[if g.1.contains(&i) { i } else { j }].id));
            } else {
                merged.1.extend(g.1);
            }
        }
        merged.1.sort_unstable();
        merged.1.dedup();
        groups.push(merged);
    }
    if let Some(p) = (0..solids.len()).find(|&p| !groups.iter().any(|g| all[g.1[0]].id.0 == p)) {
        return Err(Error::NoPlate(p));
    }
    Ok(groups.into_iter().map(|(thickness, members)| {
        let up = all[members[0]].normal;
        let (a, b): (Vec<usize>, Vec<usize>) = members.iter().partition(|&&m| dot(all[m].normal, up) > 0.0);
        let area = |s: &[usize]| s.iter().map(|&m| all[m].area).sum::<f64>();
        // 兩側一樣大時，取朝向座標軸正向的一側。
        let positive = up.iter().find(|c| c.abs() > 1e-6).is_some_and(|c| *c > 0.0);
        let (x, y) = (area(&a), area(&b));
        let (front, back) = if (x - y).abs() <= 1e-6 * x { if positive { (a, b) } else { (b, a) } } else if x > y { (a, b) } else { (b, a) };
        let ids = |s: Vec<usize>| s.into_iter().map(|m| all[m].id).collect();
        Plate { thickness, front: ids(front), back: ids(back) }
    }).collect())
}

/// 中面所在的平面，用兩個座標表示上面的點。
#[derive(Clone, Copy)]
struct Plane {
    origin: P3,
    /// 平面上的兩個方向，以及朝正面的法線。
    axes: [P3; 3],
}

impl Plane {
    fn new(solids: &[&Solid], plate: &Plate) -> Option<Self> {
        let solid = solids[plate.front[0].0];
        let on = solid.edge_ends(face_edges(solid, plate.front[0].1)[0])[0];
        let normal = |face: usize| solid.plane_normal(face);
        let n = normal(plate.front[0].1)?;
        // 背面在法線的反方向。
        let behind = solid.edge_ends(face_edges(solid, plate.back[0].1)[0])[0];
        let n = if dot(sub(on, behind), n) < 0.0 { n.map(|c| -c) } else { n };
        let faces: Vec<usize> = plate.front.iter().map(|f| f.1).collect();
        let u = longest(solid, &faces).unwrap_or_else(|| unit(cross(n, if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] })));
        Some(Self { origin: step(on, n, -0.5 * plate.thickness), axes: [u, cross(n, u), n] })
    }

    fn flat(&self, p: P3) -> P2 {
        let d = sub(p, self.origin);
        [dot(d, self.axes[0]), dot(d, self.axes[1])]
    }

    fn height(&self, p: P3) -> f64 {
        dot(sub(p, self.origin), self.axes[2])
    }

    fn lift(&self, p: P2) -> P3 {
        step(step(self.origin, self.axes[0], p[0]), self.axes[1], p[1])
    }

    /// 和另一個平面的交線；平行時沒有。
    fn meet(&self, other: &Plane) -> Option<Line> {
        // 另一個平面在這個平面上的方程式：a·x = b。
        let n = other.axes[2];
        let a = [dot(n, self.axes[0]), dot(n, self.axes[1])];
        let size = a[0].hypot(a[1]);
        (size > 0.17).then(|| {
            let b = -other.height(self.origin) / (size * size);
            Line::new([a[0] * b, a[1] * b], [-a[1], a[0]])
        })
    }
}

/// 板的邊界上的一段。
#[derive(Clone)]
struct Piece {
    path: Path,
    curved: bool,
    /// 使用者畫的線，兩側是同一塊板。
    drawn: bool,
    /// 原本是實體的哪一條邊，以及屬於哪個面。曲線合併後只記第一條。
    edge: usize,
    face: FaceId,
    /// 要移到這條線上，也就是和哪一塊板相接。
    joined: Option<(usize, Line)>,
}

impl Piece {
    fn line(&self) -> Option<Line> {
        self.joined.map(|j| j.1).or_else(|| (!self.curved).then(|| Line::new(self.path[0], minus(self.path[1], self.path[0]))))
    }
}

/// 一圈邊界。
#[derive(Clone)]
struct Loop {
    pieces: Vec<Piece>,
    hole: bool,
}

fn loops(solids: &[&Solid], plate: &Plate, plane: &Plane) -> Vec<Loop> {
    let mut out = Vec::new();
    for &(p, f) in &plate.front {
        let solid = solids[p];
        for (k, ring) in solid.faces()[f].loops.iter().enumerate() {
            let mut pieces: Vec<Piece> = ring.iter().map(|e| {
                let curved = !solid.edges()[e.edge].straight;
                let n = if curved { SMOOTH } else { 1 };
                let mut path: Path = solid.edge_points(e.edge, &crate::grid::even(n)).into_iter().map(|q| plane.flat(q)).collect();
                if !e.forward {
                    path.reverse();
                }
                let drawn = solid.edge_faces(e.edge).iter().all(|&g| plate.front.contains(&(p, g)));
                Piece { path, curved, drawn, edge: e.edge, face: (p, f), joined: None }
            }).collect();
            // 正面朝上時外圈要是逆時針。
            let whole: Path = pieces.iter().flat_map(|q| q.path.iter().copied()).collect();
            if (cells::area(&whole) < 0.0) == (k == 0) {
                pieces.reverse();
                pieces.iter_mut().for_each(|q| q.path.reverse());
            }
            out.push(Loop { pieces: smooth(pieces), hole: k > 0 });
        }
    }
    out
}

/// 圓常被分成幾段弧，平順相接的曲線合成一段。
fn smooth(pieces: Vec<Piece>) -> Vec<Piece> {
    let follows = |a: &Piece, b: &Piece| {
        let (p, q) = (&a.path, &b.path);
        let (x, y) = (minus(p[p.len() - 1], p[p.len() - 2]), minus(q[1], q[0]));
        a.curved && b.curved && !a.drawn && !b.drawn && cells::dot(x, y) > 0.99 * gap(x, [0.0; 2]) * gap(y, [0.0; 2])
    };
    let mut out: Vec<Piece> = Vec::new();
    for piece in pieces {
        match out.last_mut() {
            Some(last) if follows(last, &piece) => last.path.extend(&piece.path[1..]),
            _ => out.push(piece),
        }
    }
    if out.len() > 1 && follows(&out[out.len() - 1], &out[0]) {
        let first = out.remove(0);
        if let Some(last) = out.last_mut() {
            last.path.extend(&first.path[1..]);
        }
    }
    out
}

/// 點到板的正面範圍的距離；在範圍內是 0。
fn away(solids: &[&Solid], faces: &[FaceId], p: P3, tol: f64) -> f64 {
    faces.iter().map(|&(s, f)| {
        if solids[s].face_contains(f, p, tol) {
            return 0.0;
        }
        face_edges(solids[s], f).into_iter().filter_map(|e| solids[s].edge_distance(e, p)).fold(f64::INFINITY, f64::min)
    }).fold(f64::INFINITY, f64::min)
}

/// 第 `me` 塊板的直線邊 `piece` 接到哪一塊板的中面。
fn joint(solids: &[&Solid], plates: &[Plate], planes: &[Plane], me: usize, piece: &Piece, tol: f64) -> Option<(usize, Line)> {
    let own = piece.line().filter(|_| !piece.curved && !piece.drawn)?;
    let middle = at(&piece.path, 0.5);
    // 圓角不屬於任何一塊板，板的邊要多走圓角的寬度才碰得到對方。
    let solid = solids[piece.face.0];
    let fillet = solid.edge_faces(piece.edge).into_iter().filter(|&g| solid.faces()[g].kind != FaceKind::Plane)
        .flat_map(|g| face_edges(solid, g)).flat_map(|e| solid.edge_ends(e))
        .map(|p| -own.side(planes[me].flat(p))).fold(0.0, f64::max);
    let mut best: Option<(f64, usize, Line)> = None;
    for q in (0..plates.len()).filter(|&q| q != me) {
        let Some(line) = planes[me].meet(&planes[q]) else { continue };
        let line = if cells::dot(line.along, own.along) < 0.0 { Line { along: line.along.map(|c| -c), ..line } } else { line };
        if cells::cross(line.along, own.along).abs() > 1e-6 {
            continue;
        }
        // 內部在邊的左側，所以往右是往外。
        let out = -own.side(line.at);
        let cos = dot(planes[me].axes[2], planes[q].axes[2]).abs();
        let sin = (1.0 - cos * cos).sqrt();
        let reach = 0.5 * (plates[q].thickness + cos * plates[me].thickness) / sin + 10.0 * tol;
        if out < -reach || out > reach + fillet {
            continue;
        }
        let foot = planes[me].lift(line.point(line.position(middle)));
        let on = step(foot, planes[q].axes[2], 0.5 * plates[q].thickness);
        if away(solids, &plates[q].front, on, 10.0 * tol) <= 0.5 * plates[me].thickness / sin + fillet + 10.0 * tol
            && best.is_none_or(|b| out.abs() < b.0)
        {
            best = Some((out.abs(), q, line));
        }
    }
    best.map(|b| (b.1, b.2))
}

/// 邊移動之後，重新決定相鄰兩段的交點。
fn close(ring: &mut Loop, tol: f64) {
    let n = ring.pieces.len();
    let old = ring.pieces.clone();
    let mut extra = Vec::new();
    for i in 0..n {
        let (before, now) = (&old[(i + n - 1) % n], &old[i]);
        if before.joined.is_none() && now.joined.is_none() {
            continue;
        }
        let corner = now.path[0];
        let foot = |p: &Piece| p.joined.map_or(corner, |(_, l)| l.point(l.position(corner)));
        let met = before.line().zip(now.line()).and_then(|(a, b)| a.meet(&b));
        let [end, start] = met.map_or_else(|| [foot(before), foot(now)], |p| [p, p]);
        if let Some(p) = ring.pieces[(i + n - 1) % n].path.last_mut() {
            *p = end;
        }
        ring.pieces[i].path[0] = start;
        if gap(end, start) > 4.0 * tol {
            // 接到不同位置的兩段之間，補上一小段直線。
            extra.push((i, Piece { path: vec![end, start], curved: false, drawn: false, joined: None, ..now.clone() }));
        }
    }
    for (i, piece) in extra.into_iter().rev() {
        ring.pieces.insert(i, piece);
    }
}

/// 一塊板的中面，以及要切開它的線。
struct Sheet {
    plane: Plane,
    loops: Vec<Loop>,
    outline: Vec<Path>,
    lines: Vec<Line>,
    /// 邊上一定要有頂點的位置。
    breaks: Vec<P2>,
}

impl Sheet {
    /// 已經有同樣的線時不重複加。
    fn cut(&mut self, line: Line, tol: f64) -> bool {
        let same = |l: &Line| cells::cross(l.along, line.along).abs() < 1e-6 && l.side(line.at).abs() <= 4.0 * tol;
        let new = !self.lines.iter().any(same);
        if new {
            self.lines.push(line);
        }
        new
    }

    /// 從 `from` 往 `along` 走，超過 `beyond` 之後第一次碰到邊界或線的距離。
    fn room(&self, from: P2, along: P2, beyond: f64) -> f64 {
        let ray = Line::new(from, along);
        let edges = self.outline.iter().flat_map(|p| p.windows(2)).filter_map(|w| {
            let (a, b) = (ray.side(w[0]), ray.side(w[1]));
            ((a > 0.0) != (b > 0.0)).then(|| ray.position(cells::blend(w[0], w[1], a / (a - b))))
        });
        edges.chain(self.lines.iter().filter_map(|l| l.meet(&ray)).map(|p| ray.position(p)))
            .filter(|&t| t > beyond).fold(f64::INFINITY, f64::min)
    }

    /// 切過孔的中心，孔的四周才會是四邊形可以處理的形狀。
    /// 板很長時，再把孔附近圍成一塊，否則元素會從孔一路拉長到板的盡頭。
    fn open(&mut self, hole: &[P2], tol: f64) {
        let bound = |a: usize| hole.iter().map(|p| p[a]).fold([f64::INFINITY, f64::NEG_INFINITY], |[lo, hi], x| [lo.min(x), hi.max(x)]);
        let [x, y] = [bound(0), bound(1)];
        let centre = [0.5 * (x[0] + x[1]), 0.5 * (y[0] + y[1])];
        let half = [0.5 * (x[1] - x[0]), 0.5 * (y[1] - y[0])];
        const AXES: [P2; 2] = [[1.0, 0.0], [0.0, 1.0]];
        let rooms = [0, 1].map(|a| [1.0, -1.0].map(|s| self.room(centre, AXES[a].map(|c| s * c), 1.01 * half[a])));
        for a in 0..2 {
            // 已經有線差不多從中間穿過時就用它。
            let used = self.lines.iter().any(|l| cells::cross(l.along, AXES[a]).abs() < 1e-6 && l.side(centre).abs() < 0.3 * half[1 - a]);
            if !used {
                self.cut(Line::new(centre, AXES[a]), tol);
            }
        }
        for a in 0..2 {
            let beside = rooms[1 - a].iter().copied().fold(f64::INFINITY, f64::min).max(2.0 * half[a]);
            for (room, sign) in rooms[a].into_iter().zip([1.0, -1.0]) {
                if room.is_finite() && room > 2.0 * beside {
                    self.cut(Line::new(Line::new(centre, AXES[a]).point(sign * beside), AXES[1 - a]), tol);
                }
            }
        }
    }
}

/// 每塊板的中面，已經延伸到互相接觸，也標出要切開的線。
fn sheets(solids: &[&Solid], plates: &[Plate], points: &[P3], tol: f64) -> Result<Vec<Sheet>, Error> {
    let planes: Vec<Plane> = plates.iter().map(|p| Plane::new(solids, p).ok_or(Error::NoPlate(p.front[0].0))).collect::<Result<_, _>>()?;
    let mut out: Vec<Sheet> = Vec::new();
    for (i, plate) in plates.iter().enumerate() {
        let mut found = loops(solids, plate, &planes[i]);
        for ring in &mut found {
            for piece in &mut ring.pieces {
                piece.joined = joint(solids, plates, &planes, i, piece, tol);
            }
            close(ring, tol);
        }
        let outline = found.iter().flat_map(|l| &l.pieces).filter(|p| p.curved || !p.drawn).map(|p| p.path.clone())
            .filter(|p| p.len() > 2 || gap(p[0], p[1]) > 4.0 * tol).collect();
        out.push(Sheet { plane: planes[i], loops: found, outline, lines: Vec::new(), breaks: Vec::new() });
    }
    // 別的板接上來的線。
    for i in 0..out.len() {
        let pieces: Vec<Piece> = out[i].loops.iter().flat_map(|l| l.pieces.clone()).collect();
        for piece in pieces {
            if let Some((q, _)) = piece.joined {
                let [a, b] = [piece.path[0], piece.path[piece.path.len() - 1]].map(|p| planes[q].flat(planes[i].lift(p)));
                if gap(a, b) > 4.0 * tol {
                    out[q].cut(Line::new(a, minus(b, a)), tol);
                }
            }
        }
    }
    let thickest = plates.iter().map(|p| p.thickness).fold(0.0, f64::max);
    for (plate, sheet) in plates.iter().zip(&mut out) {
        // 使用者畫在正面或背面的線。
        for &(p, f) in plate.front.iter().chain(&plate.back) {
            for e in face_edges(solids[p], f).into_iter().filter(|&e| solids[p].line_plane(e).is_some()) {
                let [a, b] = solids[p].edge_ends(e).map(|q| sheet.plane.flat(q));
                sheet.cut(Line::new(a, minus(b, a)), tol);
            }
        }
        for ring in sheet.loops.clone() {
            if ring.hole {
                sheet.open(&ring.pieces.iter().flat_map(|p| p.path.iter().copied()).collect::<Path>(), tol);
                continue;
            }
            // 切割過孔中心之後，孔會變成邊上的缺口。
            for p in ring.pieces.iter().filter(|p| p.curved) {
                let (a, b, middle) = (p.path[0], p.path[p.path.len() - 1], at(&p.path, 0.5 * (p.path.len() - 1) as f64));
                let chord = gap(a, b);
                if chord > tol && Line::new(a, minus(b, a)).side(middle).abs() > 0.4 * chord {
                    sheet.cut(Line::new(a, minus(b, a)).perpendicular(middle), tol);
                }
            }
        }
        for &p in points.iter().filter(|p| sheet.plane.height(**p).abs() <= 0.5 * plate.thickness + 10.0 * tol) {
            let p = sheet.plane.flat(p);
            let nearest = sheet.outline.iter().map(|path| (locate(path, p), path)).min_by(|a, b| a.0.1.total_cmp(&b.0.1));
            if let Some(((t, _), path)) = nearest.filter(|n| n.0.1 <= 0.75 * thickest) {
                sheet.breaks.push(at(path, t));
            }
        }
    }
    Ok(out)
}

/// 一格需要再切開時，回傳切割線。
fn improve(cells: &Cells, ring: &[OrientedEdge]) -> Option<Line> {
    for i in 0..ring.len() {
        let angle = cells.angle(ring, i);
        if angle < 0.9 * PI {
            continue;
        }
        let into = cells.path(ring[(i + ring.len() - 1) % ring.len()]);
        let (corner, from) = (into[into.len() - 1], into[into.len() - 2]);
        let along = Line::new(corner, minus(corner, from));
        // 平的角垂直切開；凹進去的角沿著原本的邊延伸。
        return Some(if angle > 1.1 * PI { along } else { along.perpendicular(corner) });
    }
    if ring.len() <= 6 {
        return None;
    }
    let long = ring.iter().map(|&e| cells.path(e)).max_by(|a, b| gap(a[0], a[a.len() - 1]).total_cmp(&gap(b[0], b[b.len() - 1])))?;
    let (a, b) = (long[0], long[long.len() - 1]);
    Some(Line::new(a, minus(b, a)).perpendicular(cells::blend(a, b, 0.5)))
}

/// 把所有的板切成格子，直到相鄰的格子都共用整條邊，而且每一格都能切四邊形。
fn divide(sheets: &mut [Sheet], tol: f64) -> Result<Vec<Cells>, Error> {
    loop {
        let all: Vec<Cells> = sheets.iter().map(|s| arrange(&s.outline, &s.lines, &s.breaks, tol)).collect();
        let mut changed = false;
        for i in 0..sheets.len() {
            // 別塊板的頂點落在這塊板的邊上時，這裡也要有頂點。
            for q in (0..sheets.len()).filter(|&q| q != i) {
                for &v in &all[q].vertices {
                    let p = sheets[q].plane.lift(v);
                    if sheets[i].plane.height(p).abs() > 4.0 * tol {
                        continue;
                    }
                    let p = sheets[i].plane.flat(p);
                    if all[i].vertices.iter().chain(&sheets[i].breaks).all(|&o| gap(o, p) > 4.0 * tol)
                        && let Some(on) = all[i].edges.iter().map(|e| locate(&e.1, p)).zip(&all[i].edges).find(|l| l.0.1 <= 4.0 * tol)
                    {
                        sheets[i].breaks.push(at(&on.1.1, on.0.0));
                        changed = true;
                    }
                }
            }
        }
        if !changed {
            for (sheet, cells) in sheets.iter_mut().zip(&all) {
                for line in cells.rings.iter().filter_map(|r| improve(cells, r)) {
                    changed |= sheet.cut(line, tol);
                }
            }
        }
        if !changed {
            return Ok(all);
        }
        if sheets.iter().map(|s| s.lines.len()).sum::<usize>() > MAX_LINES {
            return Err(Error::Crowded);
        }
    }
}

/// 接在一起的中面。
struct Middle {
    vertices: Vec<P3>,
    edges: Vec<Edge>,
    tolerance: f64,
}

struct Edge {
    ends: [usize; 2],
    path: Vec<P3>,
    /// 走到每個點的長度。
    reached: Vec<f64>,
}

impl Edge {
    fn new(ends: [usize; 2], path: Vec<P3>) -> Self {
        let mut reached = vec![0.0];
        for w in path.windows(2) {
            reached.push(reached[reached.len() - 1] + distance(w[0], w[1]));
        }
        Self { ends, path, reached }
    }

    fn length(&self) -> f64 {
        self.reached[self.reached.len() - 1]
    }

    fn point(&self, t: f64) -> P3 {
        let want = t * self.length();
        let k = self.reached.partition_point(|&r| r < want).clamp(1, self.path.len() - 1);
        let s = (want - self.reached[k - 1]) / (self.reached[k] - self.reached[k - 1]);
        std::array::from_fn(|i| self.path[k - 1][i] + s * (self.path[k][i] - self.path[k - 1][i]))
    }
}

impl Middle {
    /// 不同的板算出來的同一條邊只留一條。回傳編號與方向是否相同。
    fn add(&mut self, path: Vec<P3>) -> (usize, bool) {
        let tol = 8.0 * self.tolerance;
        let ends = [path[0], path[path.len() - 1]].map(|p| {
            self.vertices.iter().position(|&q| distance(p, q) <= tol).unwrap_or_else(|| {
                self.vertices.push(p);
                self.vertices.len() - 1
            })
        });
        let new = Edge::new(ends, path);
        let middle = new.point(0.5);
        let same = |e: &Edge| (e.ends == ends || e.ends == [ends[1], ends[0]]) && distance(e.point(0.5), middle) <= tol.max(1e-3 * new.length());
        if let Some(i) = self.edges.iter().position(same) {
            return (i, self.edges[i].ends == ends);
        }
        self.edges.push(new);
        (self.edges.len() - 1, true)
    }
}

impl Body for Middle {
    fn edge_count(&self) -> usize {
        self.edges.len()
    }

    fn edge_ends(&self, edge: usize) -> [P3; 2] {
        self.edges[edge].ends.map(|v| self.vertices[v])
    }

    fn edge_length(&self, edge: usize) -> f64 {
        self.edges[edge].length()
    }

    fn edge_points(&self, edge: usize, at: &[f64]) -> Vec<P3> {
        let ends = self.edge_ends(edge);
        // 兩端用共同的頂點，不同的邊才會完全接在一起。
        at.iter().map(|&t| if t <= 0.0 { ends[0] } else if t >= 1.0 { ends[1] } else { self.edges[edge].point(t) }).collect()
    }

    fn edge_fraction(&self, edge: usize, point: P3, tol: f64) -> Option<f64> {
        let e = &self.edges[edge];
        let (mut best, mut at) = (f64::INFINITY, 0.0);
        for (w, r) in e.path.windows(2).zip(&e.reached) {
            let d = sub(w[1], w[0]);
            let t = (dot(sub(point, w[0]), d) / dot(d, d)).clamp(0.0, 1.0);
            let far = distance(point, step(w[0], d, t));
            if far < best {
                (best, at) = (far, (r + t * dot(d, d).sqrt()) / e.length());
            }
        }
        (best <= tol).then_some(at)
    }

    /// 全部的板已經合成一個物體，沒有第二個可以比。
    fn same_edge(&self, _: usize, _: &Self, _: usize, _: f64) -> Option<bool> {
        None
    }

    fn tolerance(&self) -> f64 {
        self.tolerance
    }

    fn curved(&self, _: usize) -> Option<(&Solid, usize)> {
        None
    }
}

/// 使用者指定份數的實體邊，換算成附近平行的中面邊各要幾份。
fn counts(solids: &[&Solid], middle: &Middle, wanted: &BTreeMap<(usize, usize), usize>, near: f64) -> BTreeMap<(usize, usize), usize> {
    let mut out = BTreeMap::new();
    for (&(p, e), &n) in wanted {
        let length = solids[p].edge_length(e);
        for i in 0..middle.edges.len() {
            let [Some(a), Some(b)] = middle.edge_ends(i).map(|q| solids[p].edge_fraction(e, q, near)) else { continue };
            let share = (a - b).abs();
            if share * length > 0.5 * middle.edge_length(i) {
                let count = out.entry((0, i)).or_insert(1);
                *count = (*count).max((n as f64 * share).round() as usize);
            }
        }
    }
    out
}

/// 同一塊實體的板抽出中面後還要連在一起。
fn check_joined(plates: &[Plate], used: &[Vec<usize>]) -> Result<(), Error> {
    let mut piece: Vec<usize> = (0..plates.len()).collect();
    for i in 0..plates.len() {
        for j in i + 1..plates.len() {
            if piece[i] != piece[j] && used[i].iter().any(|e| used[j].contains(e)) {
                let (from, to) = (piece[j], piece[i]);
                piece.iter_mut().filter(|p| **p == from).for_each(|p| *p = to);
            }
        }
    }
    for i in 0..plates.len() {
        for j in i + 1..plates.len() {
            let (a, b) = (plates[i].front[0], plates[j].front[0]);
            if a.0 == b.0 && piece[i] != piece[j] {
                return Err(Error::Loose(a, b));
            }
        }
    }
    Ok(())
}

/// 自動抽中面並切網格。
pub fn middle_mesh(solids: &[&Solid], seeds: &Seeds) -> Result<ShellMesh, Error> {
    if !(seeds.size.is_finite() && seeds.size > 0.0) {
        return Err(Error::Size);
    }
    let tol = tolerance(solids);
    let plates = plates(solids)?;
    let mut sheets = sheets(solids, &plates, &seeds.points, tol)?;
    let cells = divide(&mut sheets, tol)?;

    let mut middle = Middle { vertices: Vec::new(), edges: Vec::new(), tolerance: tol };
    let (mut rings, mut owner, mut used) = (Vec::new(), Vec::new(), Vec::new());
    for (i, (sheet, cells)) in sheets.iter().zip(&cells).enumerate() {
        let map: Vec<(usize, bool)> = cells.edges.iter().map(|e| middle.add(e.1.iter().map(|&p| sheet.plane.lift(p)).collect())).collect();
        used.push(map.iter().map(|m| m.0).collect::<Vec<_>>());
        for ring in &cells.rings {
            if !(3..=6).contains(&ring.len()) {
                return Err(Error::Face(plates[i].front[0], crate::FaceProblem::Sides(ring.len())));
            }
            let edges = ring.iter().map(|e| OrientedEdge { edge: map[e.edge].0, forward: e.forward == map[e.edge].1 }).collect();
            rings.push(Ring { part: 0, face: rings.len(), edges });
            owner.push(i);
        }
    }
    check_joined(&plates, &used)?;

    let thickest = plates.iter().map(|p| p.thickness).fold(0.0, f64::max);
    let seeds = Seeds { size: seeds.size, edges: counts(solids, &middle, &seeds.edges, 0.75 * thickest), points: Vec::new() };
    let links: Vec<_> = rings.iter().map(|r| (0, r.edges.clone())).collect();
    let divisions = seeds::divide_faces(&[&middle], &links, &seeds);
    let Quads { mesh, elements, segments } = quads(&[&middle], &rings, &divisions, |i| plates[owner[i]].front[0])?;

    let mut out = ShellMesh { mesh, ..Default::default() };
    for (&i, mine) in owner.iter().zip(elements) {
        let plate = &plates[i];
        let x = out.mesh.corners(mine[mine.len() / 2]);
        let centre: P3 = std::array::from_fn(|a| x.iter().map(|q| q[a]).sum::<f64>() / 4.0);
        // 一格不會跨過使用者畫的線，所以整格屬於同一個面。
        let nearest = |faces: &[FaceId], side: f64| {
            let p = step(centre, sheets[i].plane.axes[2], side * plate.thickness);
            let far = |f: &FaceId| if faces.len() == 1 { 0.0 } else { away(solids, &[*f], p, 10.0 * tol) };
            faces.iter().copied().map(|f| (far(&f), f)).fold((f64::INFINITY, faces[0]), |a, b| if b.0 < a.0 { b } else { a }).1
        };
        let (front, back) = (nearest(&plate.front, 0.5), nearest(&plate.back, -0.5));
        out.faces.entry(front).or_default().extend(&mine);
        out.faces.entry(back).or_default().extend(&mine);
        out.element_face.resize(out.element_face.len() + mine.len(), front);
        out.thickness.resize(out.element_face.len(), plate.thickness);
    }
    out.back = plates.iter().flat_map(|p| p.back.iter().copied()).collect();

    // 端面、板邊、孔壁：中面的邊落在它們上面。
    let flat: Vec<FaceId> = plates.iter().flat_map(|p| p.front.iter().chain(&p.back).copied()).collect();
    for (p, solid) in solids.iter().enumerate() {
        for f in (0..solid.faces().len()).filter(|&f| !flat.contains(&(p, f))) {
            let touching: Vec<[usize; 2]> = segments.iter()
                .filter(|((_, e), _)| {
                    let edge = &middle.edges[*e];
                    // 曲線用中間的取樣點，它剛好在曲面上。
                    let q = if edge.path.len() > 2 { edge.path[edge.path.len() / 2] } else { edge.point(0.5) };
                    solid.face_contains(f, q, 10.0 * tol)
                })
                .flat_map(|(_, s)| s.iter().copied()).collect();
            if !touching.is_empty() {
                out.borders.insert((p, f), touching);
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{brick, cut, face_at, h_beam, plate_hole, rolled, shaft, tube};
    use std::f64::consts::TAU;

    fn mesh(parts: &[Solid], size: f64) -> Result<ShellMesh, Error> {
        middle_mesh(&parts.iter().collect::<Vec<_>>(), &Seeds::size(size))
    }

    fn area(m: &ShellMesh, elements: impl Iterator<Item = usize>) -> f64 {
        elements.map(|e| m.mesh.area(e)).sum()
    }

    fn near(got: f64, want: f64, relative: f64) {
        assert!((got / want - 1.0).abs() < relative, "得到 {got}，應為 {want}");
    }

    /// 每條元素邊屬於幾個元素。
    fn shared(m: &ShellMesh) -> BTreeMap<[usize; 2], usize> {
        let mut out = BTreeMap::new();
        for q in &m.mesh.quads {
            for i in 0..4 {
                let (a, b) = (q[i], q[(i + 1) % 4]);
                *out.entry([a.min(b), a.max(b)]).or_default() += 1;
            }
        }
        out
    }

    #[test]
    fn a_plain_h_section() {
        let m = mesh(&[rolled(200.0, 100.0, 5.5, 8.0, 0.0, 500.0)], 25.0).unwrap();
        near(area(&m, 0..m.mesh.quads.len()), 500.0 * (100.0 + 100.0 + 192.0), 1e-9);
        assert!(m.worst().0 > 0.99);
        // 翼板和腹板的交線上，每條元素邊屬於三個元素。
        let joints = shared(&m).values().filter(|&&n| n == 3).count();
        assert_eq!(joints, 2 * 20);
        assert!(m.mesh.nodes.iter().all(|p| p[2].abs() < 96.0 + 1e-9 && (p[1].abs() < 1e-9 || (p[2].abs() - 96.0).abs() < 1e-9)));
    }

    /// 100×60×4 的翼板接 80 高、厚 6 的腹板，長 200，都是整數，方便核對。
    fn tee() -> Solid {
        Solid::union(&[
            Solid::block([0.0, -50.0, 0.0], [200.0, 50.0, 4.0]).unwrap(),
            Solid::block([0.0, -3.0, 4.0], [200.0, 3.0, 84.0]).unwrap(),
        ]).unwrap()
    }

    fn plane_of(s: &Solid, p: &Plate) -> Plane {
        Plane::new(&[s], p).unwrap()
    }

    /// 只有直線的矩形板，用來測試切割。
    fn sheet(size: P2) -> Sheet {
        let plane = Plane { origin: [0.0; 3], axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] };
        let c = [[0.0, 0.0], [size[0], 0.0], size, [0.0, size[1]]];
        Sheet { plane, loops: Vec::new(), outline: (0..4).map(|i| vec![c[i], c[(i + 1) % 4]]).collect(), lines: Vec::new(), breaks: Vec::new() }
    }

    fn circle(centre: P2, r: f64) -> Path {
        (0..=SMOOTH).map(|i| -TAU * i as f64 / SMOOTH as f64).map(|a| [centre[0] + r * a.cos(), centre[1] + r * a.sin()]).collect()
    }

    fn piece(path: Path, curved: bool) -> Piece {
        Piece { path, curved, drawn: false, edge: 0, face: (0, 0), joined: None }
    }

    #[test]
    fn small_vector_helpers() {
        assert_eq!(unit([0.0, 3.0, 4.0]), [0.0, 0.6, 0.8]);
        assert_eq!(step([1.0, 2.0, 3.0], [0.0, 1.0, 2.0], 2.0), [1.0, 4.0, 7.0]);
        let (small, large) = (brick(), Solid::block([0.0; 3], [3000.0, 1.0, 1.0]).unwrap());
        assert_eq!(tolerance(&[&small, &large]), crate::tolerance(&large));
    }

    #[test]
    fn face_edges_and_longest() {
        let b = brick();
        let top = face_at(&b, [2.0, 1.0, 1.0]);
        assert_eq!(face_edges(&b, top).len(), 4);
        assert_eq!(longest(&b, &[top]).unwrap().map(f64::abs), [1.0, 0.0, 0.0]);
        // 圓形的面沒有直線邊。
        let s = shaft();
        assert!(longest(&s, &[face_at(&s, [1.0, 1.0, 0.0])]).is_none());
    }

    #[test]
    fn sides_are_measured_from_outside() {
        let b = brick();
        let all = sides(&[&b]).unwrap();
        assert_eq!(all.len(), 6);
        let find = |n: P3| all.iter().find(|s| dot(s.normal, n) > 0.99).unwrap();
        let (top, left) = (find([0.0, 0.0, 1.0]), find([-1.0, 0.0, 0.0]));
        assert!((top.height - 1.0).abs() < 1e-9 && left.height.abs() < 1e-9);
        assert!((top.area - 8.0).abs() < 1e-9 && (top.width - 2.0).abs() < 1e-9 && (left.width - 1.0).abs() < 1e-9);
        assert!(!top.samples.is_empty());
        // 圓柱面不算。
        assert!(sides(&[&shaft()]).unwrap().len() < shaft().faces().len());
    }

    #[test]
    fn pairs_need_material_between_and_a_thin_gap() {
        let run = |s: &Solid| {
            let all = sides(&[s]).unwrap();
            let mut t: Vec<f64> = pairs(&[s], &all, 1e-6).iter().map(|p| p.2).collect();
            t.sort_by(f64::total_cmp);
            t
        };
        // 翼板對兩個內側面，腹板一對；翼板兩側、腹板頂到翼板底都太厚。
        let t = run(&tee());
        assert!(t.len() == 3 && (t[0] - 4.0).abs() < 1e-6 && (t[1] - 4.0).abs() < 1e-6 && (t[2] - 6.0).abs() < 1e-6, "{t:?}");
        assert!(run(&Solid::block([0.0; 3], [5.0; 3]).unwrap()).is_empty(), "方塊不是薄板");
    }

    #[test]
    fn plates_group_split_sides() {
        let t = tee();
        let found = plates(&[&t]).unwrap();
        assert_eq!(found.len(), 2);
        let flange = found.iter().find(|p| (p.thickness - 4.0).abs() < 1e-6).unwrap();
        assert_eq!((flange.front.as_slice(), flange.back.len()), ([(0, face_at(&t, [100.0, 20.0, 0.0]))].as_slice(), 2), "外側是正面");
        let web = found.iter().find(|p| (p.thickness - 6.0).abs() < 1e-6).unwrap();
        assert_eq!(web.front, [(0, face_at(&t, [100.0, 3.0, 40.0]))], "一樣大時取 +Y");
        assert!(matches!(plates(&[&t, &shaft()]), Err(Error::NoPlate(1))));
        // 一面平、另一面有階梯的板。
        let stepped = Solid::union(&[
            Solid::block([0.0; 3], [50.0, 50.0, 4.0]).unwrap(),
            Solid::block([50.0, 0.0, 0.0], [100.0, 50.0, 6.0]).unwrap(),
        ]).unwrap();
        assert!(matches!(plates(&[&stepped]), Err(Error::Stepped((0, f))) if f == face_at(&stepped, [10.0, 10.0, 0.0])));
    }

    #[test]
    fn plane_converts_both_ways_and_meets() {
        let t = tee();
        let found = plates(&[&t]).unwrap();
        let planes: Vec<Plane> = found.iter().map(|p| plane_of(&t, p)).collect();
        let (flange, web) = if found[0].thickness < 5.0 { (planes[0], planes[1]) } else { (planes[1], planes[0]) };
        assert!((flange.height([7.0, 8.0, 0.0]) - 2.0).abs() < 1e-9, "正面朝下");
        let p = [30.0, -20.0, 2.0];
        assert!(distance(flange.lift(flange.flat(p)), p) < 1e-9);
        let line = flange.meet(&web).unwrap();
        for t in [0.0, 50.0] {
            let q = flange.lift(line.point(t));
            assert!(q[1].abs() < 1e-9 && (q[2] - 2.0).abs() < 1e-9, "{q:?}");
        }
        assert!(flange.meet(&flange).is_none());
    }

    #[test]
    fn piece_line_prefers_the_joint() {
        let mut p = piece(vec![[0.0, 0.0], [2.0, 0.0]], false);
        assert_eq!(p.line().unwrap().along, [1.0, 0.0]);
        p.joined = Some((3, Line::new([0.0, 5.0], [1.0, 0.0])));
        assert_eq!(p.line().unwrap().at, [0.0, 5.0]);
        assert!(piece(vec![[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]], true).line().is_none());
    }

    #[test]
    fn loops_run_with_the_material_on_the_left() {
        let s = plate_hole();
        let p = plates(&[&s]).unwrap().remove(0);
        let found = loops(&[&s], &p, &plane_of(&s, &p));
        assert_eq!(found.iter().map(|l| (l.hole, l.pieces.len())).collect::<Vec<_>>(), [(false, 4), (true, 1)]);
        let areas = [0, 1].map(|i| cells::area(&found[i].pieces.iter().flat_map(|q| q.path.iter().copied()).collect::<Path>()));
        near(areas[0], 20_000.0, 1e-9);
        near(areas[1], -400.0 * PI, 1e-3);
    }

    #[test]
    fn smooth_joins_arcs_but_not_corners() {
        let c = circle([0.0, 0.0], 1.0);
        let arcs = vec![piece(c[..=40].to_vec(), true), piece(c[40..=90].to_vec(), true), piece(c[90..].to_vec(), true)];
        let joined = smooth(arcs);
        assert_eq!((joined.len(), joined[0].path.len()), (1, SMOOTH + 1));
        let line = piece(vec![[1.0, 0.0], [1.0, 5.0]], false);
        assert_eq!(smooth(vec![line.clone(), piece(c.clone(), true), line]).len(), 3);
    }

    #[test]
    fn away_is_zero_on_the_face() {
        let b = brick();
        let top = [(0, face_at(&b, [2.0, 1.0, 1.0]))];
        assert_eq!(away(&[&b], &top, [1.0, 1.0, 1.0], 1e-6), 0.0);
        assert!((away(&[&b], &top, [7.0, 1.0, 1.0], 1e-6) - 3.0).abs() < 1e-9);
    }

    #[test]
    fn joint_finds_only_touching_plates() {
        let t = tee();
        let found = plates(&[&t]).unwrap();
        let planes: Vec<Plane> = found.iter().map(|p| plane_of(&t, p)).collect();
        let web = found.iter().position(|p| p.thickness > 5.0).unwrap();
        let joints = |i: usize| -> Vec<(usize, Line)> {
            loops(&[&t], &found[i], &planes[i]).iter().flat_map(|l| &l.pieces).filter_map(|p| joint(&[&t], &found, &planes, i, p, 1e-6)).collect()
        };
        // 腹板下緣接到翼板；翼板的邊都是自由的。
        let of_web = joints(web);
        assert_eq!((of_web.len(), of_web[0].0, joints(1 - web).len()), (1, 1 - web, 0));
        assert!((planes[web].lift(of_web[0].1.at)[2] - 2.0).abs() < 1e-9);
    }

    #[test]
    fn close_moves_corners_and_fills_steps() {
        let c = [[0.0, 0.0], [4.0, 0.0], [4.0, 2.0], [0.0, 2.0]];
        let square = || Loop { pieces: (0..4).map(|i| piece(vec![c[i], c[(i + 1) % 4]], false)).collect(), hole: false };
        let down = Some((1, Line::new([0.0, -1.0], [1.0, 0.0])));
        let mut ring = square();
        ring.pieces[0].joined = down;
        close(&mut ring, 1e-6);
        assert_eq!(ring.pieces[0].path, [[0.0, -1.0], [4.0, -1.0]]);
        assert_eq!((ring.pieces.len(), ring.pieces[1].path[0], ring.pieces[3].path[1]), (4, [4.0, -1.0], [0.0, -1.0]));
        // 同一條直線上只有一半接到別的板，中間要補一段。
        let mut ring = square();
        ring.pieces[0].path[1] = [2.0, 0.0];
        ring.pieces.insert(1, piece(vec![[2.0, 0.0], [4.0, 0.0]], false));
        ring.pieces[0].joined = down;
        close(&mut ring, 1e-6);
        assert_eq!((ring.pieces.len(), ring.pieces[1].path.clone()), (6, vec![[2.0, -1.0], [2.0, 0.0]]));
        let whole: Path = ring.pieces.iter().map(|p| p.path[0]).collect();
        assert_eq!(cells::area(&whole), 8.0 + 2.0);
    }

    #[test]
    fn sheet_cut_ignores_repeated_lines() {
        let mut s = sheet([10.0, 4.0]);
        assert!(s.cut(Line::new([3.0, 0.0], [0.0, 1.0]), 1e-6));
        assert!(!s.cut(Line::new([3.0, 9.0], [0.0, -2.0]), 1e-6));
        assert!(s.cut(Line::new([4.0, 0.0], [0.0, 1.0]), 1e-6));
        assert_eq!(s.lines.len(), 2);
    }

    #[test]
    fn sheet_room_stops_at_edges_and_lines() {
        let mut s = sheet([10.0, 4.0]);
        assert_eq!(s.room([2.0, 1.0], [1.0, 0.0], 0.5), 8.0);
        s.cut(Line::new([3.0, 0.0], [0.0, 1.0]), 1e-6);
        assert_eq!((s.room([2.0, 1.0], [1.0, 0.0], 0.5), s.room([2.0, 1.0], [1.0, 0.0], 1.5)), (1.0, 8.0));
        assert_eq!(s.room([20.0, 1.0], [1.0, 0.0], 0.0), f64::INFINITY);
    }

    #[test]
    fn sheet_open_cuts_through_holes_and_keeps_cells_compact() {
        // 正方形的板只要切十字，長板還要把孔的附近圍起來。
        for (size, want) in [([10.0, 10.0], 2), ([60.0, 10.0], 4)] {
            let mut s = sheet(size);
            let hole = circle([0.5 * size[0], 5.0], 1.5);
            s.outline.push(hole.clone());
            s.open(&hole, 1e-6);
            assert_eq!(s.lines.len(), want, "{size:?}");
        }
        // 已經有線從孔中間穿過。
        let mut s = sheet([10.0, 10.0]);
        s.cut(Line::new([0.0, 5.1], [1.0, 0.0]), 1e-6);
        s.open(&circle([5.0, 5.0], 1.5), 1e-6);
        assert_eq!(s.lines.len(), 2);
    }

    #[test]
    fn sheets_extend_to_each_other() {
        let t = tee();
        let found = plates(&[&t]).unwrap();
        // 翼板邊上的一點，要成為必須斷開的位置。
        let all = sheets(&[&t], &found, &[[70.0, 50.0, 0.0]], 1e-6).unwrap();
        let web = found.iter().position(|p| p.thickness > 5.0).unwrap();
        let size = |i: usize| cells::area(&all[i].outline.iter().map(|p| p[0]).collect::<Path>());
        near(size(web), 200.0 * 82.0, 1e-9);
        near(size(1 - web), 200.0 * 100.0, 1e-9);
        assert_eq!((all[web].lines.len(), all[1 - web].lines.len()), (0, 1), "翼板沿腹板切開");
        assert_eq!((all[web].breaks.len(), all[1 - web].breaks.len()), (0, 1));
    }

    #[test]
    fn improve_splits_flat_reflex_and_long_rings() {
        let first = |s: &Sheet| {
            let c = arrange(&s.outline, &s.lines, &s.breaks, 1e-6);
            improve(&c, &c.rings[0])
        };
        let mut s = sheet([10.0, 4.0]);
        assert!(first(&s).is_none());
        s.breaks.push([3.0, 0.0]);
        assert_eq!(first(&s).unwrap().along, [0.0, 1.0], "平的角垂直切開");
        // L 形的凹角沿著邊延伸。
        let c = [[0.0, 0.0], [4.0, 0.0], [4.0, 2.0], [2.0, 2.0], [2.0, 4.0], [0.0, 4.0]];
        let l = Sheet { outline: (0..6).map(|i| vec![c[i], c[(i + 1) % 6]]).collect(), ..sheet([1.0, 1.0]) };
        assert!(first(&l).unwrap().side([2.0, 2.0]).abs() < 1e-12);
        let c: Path = (0..8).map(|i| TAU * f64::from(i) / 8.0).map(|a| [a.cos(), a.sin()]).collect();
        let eight = Sheet { outline: (0..8).map(|i| vec![c[i], c[(i + 1) % 8]]).collect(), ..sheet([1.0, 1.0]) };
        assert!(first(&eight).unwrap().side([0.0, 0.0]).abs() < 1e-9, "邊太多時對切");
    }

    /// 兩塊板共用一條邊，其中一塊的切割線要傳到另一塊。
    #[test]
    fn divide_carries_cuts_across_joints() {
        let mut all = [sheet([10.0, 4.0]), sheet([10.0, 6.0])];
        all[1].plane.axes = [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]];
        all[0].cut(Line::new([3.0, 0.0], [0.0, 1.0]), 1e-6);
        let cells = divide(&mut all, 1e-6).unwrap();
        assert_eq!([0, 1].map(|i| cells[i].rings.len()), [2, 2]);
        assert!(cells.iter().flat_map(|c| &c.rings).all(|r| r.len() == 4));
        all[0].lines = (1..=MAX_LINES + 1).map(|i| Line::new([10.0 * i as f64 / 1100.0, 0.0], [0.0, 1.0])).collect();
        all[0].outline = vec![vec![[0.0, 0.0], [10.0, 0.0]]];
        assert!(matches!(divide(&mut all, 1e-6), Err(Error::Crowded)));
    }

    fn middle(paths: &[Vec<P3>]) -> Middle {
        let mut m = Middle { vertices: Vec::new(), edges: Vec::new(), tolerance: 1e-6 };
        paths.iter().for_each(|p| { m.add(p.clone()); });
        m
    }

    #[test]
    fn edges_are_measured_by_length() {
        let e = Edge::new([0, 1], vec![[0.0; 3], [3.0, 0.0, 0.0], [3.0, 1.0, 0.0]]);
        assert_eq!((e.length(), e.point(0.5), e.point(0.875)), (4.0, [2.0, 0.0, 0.0], [3.0, 0.5, 0.0]));
    }

    #[test]
    fn middle_keeps_one_copy_of_each_edge() {
        let line = vec![[0.0; 3], [2.0, 0.0, 0.0]];
        let mut m = middle(&[line.clone()]);
        assert_eq!(m.add(line.iter().rev().copied().collect()), (0, false));
        assert_eq!(m.add(vec![[0.0; 3], [1.0, 1.0, 0.0], [2.0, 0.0, 0.0]]), (1, true), "繞路的是另一條邊");
        assert_eq!((m.vertices.len(), m.edge_count(), m.tolerance()), (2, 2, 1e-6));
        assert_eq!((m.edge_length(0), m.edge_ends(0)), (2.0, [[0.0; 3], [2.0, 0.0, 0.0]]));
        assert_eq!(m.edge_points(0, &[0.0, 0.25, 1.0]), [[0.0; 3], [0.5, 0.0, 0.0], [2.0, 0.0, 0.0]]);
        assert_eq!((m.edge_fraction(0, [0.5, 0.1, 0.0], 0.2), m.edge_fraction(0, [0.5, 0.1, 0.0], 0.05)), (Some(0.25), None));
        assert!(m.same_edge(0, &m, 0, 1.0).is_none() && m.curved(0).is_none());
    }

    #[test]
    fn counts_are_shared_by_length() {
        let b = brick();
        // 沿 x 的邊長 4；中面的兩條邊在它旁邊，一條垂直的邊不算。
        let m = middle(&[
            vec![[0.0, 0.0, 0.5], [1.0, 0.0, 0.5]],
            vec![[1.0, 0.0, 0.5], [4.0, 0.0, 0.5]],
            vec![[1.0, 0.0, 0.5], [1.0, 2.0, 0.5]],
        ]);
        let e = crate::testing::edge_at(&b, [2.0, 0.0, 0.0]);
        assert_eq!(counts(&[&b], &m, &[((0, e), 8)].into(), 0.75), [((0, 0), 2), ((0, 1), 6)].into());
    }

    #[test]
    fn check_joined_wants_one_piece_per_solid() {
        let plate = |p: usize, f: usize| Plate { thickness: 1.0, front: vec![(p, f)], back: vec![(p, f + 1)] };
        let same = [plate(0, 0), plate(0, 2), plate(0, 4)];
        assert!(check_joined(&same, &[vec![1, 2], vec![5], vec![2, 5]]).is_ok());
        assert!(matches!(check_joined(&same, &[vec![1, 2], vec![2], vec![5]]), Err(Error::Loose((0, 0), (0, 4)))));
        assert!(check_joined(&[plate(0, 0), plate(1, 0)], &[vec![1], vec![2]]).is_ok(), "不同的實體可以分開");
    }

    /// 圓角型鋼：腹板仍然延伸到翼板的中面，不會停在圓角。
    #[test]
    fn fillets_are_ignored() {
        let s = rolled(200.0, 100.0, 5.5, 8.0, 8.0, 300.0);
        let m = mesh(&[s.clone()], 25.0).unwrap();
        near(area(&m, 0..m.mesh.quads.len()), 300.0 * 392.0, 1e-9);
        assert_eq!(m.pieces(), 1);
        // 端面碰到每塊板的一條邊：兩塊翼板各 4 份，腹板 8 份。
        let end = (0, face_at(&s, [0.0, 0.0, 0.0]));
        assert_eq!(m.borders[&end].len(), 4 + 4 + 8);
        assert_eq!(m.face_nodes(end).len(), 5 + 5 + 7);
    }

    /// L 型支架：內角有圓角，底板和側板各有一個螺栓孔。
    #[test]
    fn a_bracket_with_bolt_holes() {
        let s = fem_geom::read_step(include_str!("../../fem-geom/tests/data/bracket.step")).unwrap().solids.remove(0);
        let m = mesh(&[s], 5.0).unwrap();
        near(area(&m, 0..m.mesh.quads.len()), 40.0 * (75.0 + 65.0) - 2.0 * 36.0 * PI, 2e-3);
        assert_eq!(m.pieces(), 1);
        assert!(m.worst().0 > 0.3, "{}", m.worst().0);
    }

    #[test]
    fn a_square_tube_is_closed() {
        let m = mesh(&[tube(60.0, 40.0, 4.0, 200.0)], 10.0).unwrap();
        near(area(&m, 0..m.mesh.quads.len()), 2.0 * (56.0 + 36.0) * 200.0, 1e-9);
        // 四個角的邊都由兩塊板共用，只有兩端是自由的。
        let free = shared(&m).into_iter().filter(|e| e.1 == 1);
        assert!(free.flat_map(|e| e.0).all(|n| [0.0, 200.0].contains(&m.mesh.nodes[n][0])));
    }

    /// 範例的 H 型鋼腹板有孔。
    #[test]
    fn the_sample_h_beam_with_a_web_opening() {
        let s = h_beam();
        let m = mesh(&[s.clone()], 15.0).unwrap();
        near(area(&m, 0..m.mesh.quads.len()), 500.0 * 392.0 - 900.0 * PI, 1e-3);
        assert!(m.worst().0 > 0.4, "{}", m.worst().0);
        assert_eq!(m.pieces(), 1);
        let hole = (0..s.faces().len()).find(|&f| s.faces()[f].kind == FaceKind::Cylinder).unwrap();
        let round = m.face_nodes((0, hole));
        assert!(round.len() >= 12);
        assert!(round.iter().all(|&n| ((m.mesh.nodes[n][0] - 250.0).hypot(m.mesh.nodes[n][2] - 100.0) - 30.0).abs() < 0.02));
        // 上翼板的內側朝下，是背面；兩個內側面各佔一半。
        let inner = [20.0, -20.0].map(|y| (0, face_at(&s, [100.0, y, 192.0])));
        assert!(inner.iter().all(|f| m.back.contains(f)));
        near(area(&m, m.faces[&inner[0]].iter().copied()), 25_000.0, 1e-9);
        let outer = (0, face_at(&s, [100.0, 20.0, 200.0]));
        near(area(&m, m.faces[&outer].iter().copied()), 50_000.0, 1e-9);
        assert!((m.thickness[m.faces[&outer][0]] - 8.0).abs() < 1e-6);
    }

    /// 切過孔的中心之後，兩半的節點仍然接得起來。
    #[test]
    fn cutting_the_beam_keeps_it_connected() {
        let parts = cut(&[h_beam()], [250.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let m = mesh(&parts, 15.0).unwrap();
        near(area(&m, 0..m.mesh.quads.len()), 500.0 * 392.0 - 900.0 * PI, 1e-3);
        assert_eq!(m.pieces(), 1);
        assert!(m.worst().0 > 0.4);
    }

    /// 另外焊上去的加勁板是獨立的實體，也要接到翼板和腹板。
    #[test]
    fn stiffeners_join_the_web_and_flanges() {
        let beam = rolled(200.0, 100.0, 6.0, 8.0, 0.0, 400.0);
        let stiffener = Solid::block([195.0, 3.0, -92.0], [205.0, 50.0, 92.0]).unwrap();
        let m = mesh(&[beam, stiffener], 20.0).unwrap();
        near(area(&m, 0..m.mesh.quads.len()), 400.0 * 392.0 + 50.0 * 192.0, 1e-9);
        assert_eq!(m.pieces(), 1);
        assert!(m.worst().0 > 0.99);
    }

    #[test]
    fn seeds_from_the_solid_apply_to_the_middle() {
        let s = rolled(200.0, 100.0, 5.5, 8.0, 0.0, 300.0);
        let tip = crate::testing::edge_at(&s, [150.0, 50.0, 100.0]);
        let seeds = Seeds { edges: [((0, tip), 7)].into(), points: vec![[37.0, 50.0, 100.0]], size: 30.0 };
        let m = middle_mesh(&[&s], &seeds).unwrap();
        let along = m.mesh.nodes_where(|p| (p[1] - 50.0).abs() < 1e-9 && p[2] > 0.0);
        // 點把這條邊分成兩段，份數依長度分配：7 × 37/300 ≈ 1，其餘 6。
        assert_eq!(along.len(), 8);
        assert!(along.iter().any(|&n| (m.mesh.nodes[n][0] - 37.0).abs() < 1e-6));
    }

    #[test]
    fn middle_mesh_explains_refusals() {
        assert!(matches!(mesh(&[brick()], 0.0), Err(Error::Size)));
        assert!(matches!(mesh(&[shaft()], 5.0), Err(Error::NoPlate(0))));
        assert!(matches!(mesh(&[tee()], 0.05), Err(Error::TooMany(_))));
    }
}
