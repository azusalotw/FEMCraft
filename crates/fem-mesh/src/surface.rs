//! 殼用的四邊形網格：直接切在實體的面上。
//!
//! 四條邊的面切成規則網格；三、五、六條邊的面從中心連到各邊中點，分成幾個四邊形再切。
//! 共用邊的面共用節點，三個以上的面接在同一條邊也可以。

use crate::{Error, MAX_ELEMENTS, Seeds, body::Body, contact, grid::{Sheet, average, combine, curve, even, mean, sheet}, merge_nodes, seeds::{self, Divisions, Groups}, tolerance};
use fem_core::{QuadMesh, shell3, shell4};
use fem_geom::{OrientedEdge, P3, Solid, distance, same_edge};
use std::collections::{BTreeMap, BTreeSet};

/// (第幾塊, 第幾面)
pub type FaceId = (usize, usize);

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum FaceProblem {
    #[error("中間有孔，請切過孔的中心")]
    Hole,
    #[error("有 {0} 條邊，需要三到六條，請再切割")]
    Sides(usize),
    #[error("切出來的元素太扭曲，請再切割或改變元素大小")]
    Distorted,
}

#[derive(Clone, Debug, Default)]
pub struct ShellMesh {
    /// 法線朝實體外側。
    pub mesh: QuadMesh,
    /// 每個元素來自哪個面。
    pub element_face: Vec<FaceId>,
    /// 抽中面時量到的厚度，每個元素一個。直接切在實體的面上時是空的。
    pub thickness: Vec<f64>,
    /// 有切網格的面和它的元素。抽中面時，板的正反兩面都在這裡。
    pub faces: BTreeMap<FaceId, Vec<usize>>,
    /// 這些面朝向元素的背面（SNEG）。只有抽中面時才有。
    pub back: BTreeSet<FaceId>,
    /// 沒切網格、但邊界碰到殼的面，和它碰到的元素邊（兩端節點）。拘束與載重可以設在這些面上。
    pub borders: BTreeMap<FaceId, Vec<[usize; 2]>>,
}

impl ShellMesh {
    /// 面上的節點；沒切網格的面則是它碰到殼的那些邊上的節點。
    pub fn face_nodes(&self, face: FaceId) -> Vec<usize> {
        let quads = self.faces.get(&face).into_iter().flatten().flat_map(|&e| self.mesh.element(e).iter().copied());
        let mut nodes: Vec<usize> = quads.chain(self.borders.get(&face).into_iter().flatten().copied().flatten()).collect();
        nodes.sort_unstable();
        nodes.dedup();
        nodes
    }

    /// 最差的元素品質與它的編號：1 是長方形或正三角形，0 以下不能分析。
    pub fn worst(&self) -> (f64, usize) {
        worst(&self.mesh)
    }

    /// 網格分成幾個不相連的部分。
    pub fn pieces(&self) -> usize {
        let mut links = Groups::new(self.mesh.nodes.len());
        let elements = || (0..self.mesh.count()).map(|e| self.mesh.element(e));
        elements().for_each(|q| q[1..].iter().for_each(|&n| links.join(q[0], n)));
        let mut roots: Vec<usize> = elements().map(|q| links.root(q[0])).collect();
        roots.sort_unstable();
        roots.dedup();
        roots.len()
    }

    /// 每個四邊形沿較短的對角線切成兩個三角形。
    pub fn into_triangles(mut self) -> Self {
        let quads = std::mem::take(&mut self.mesh.quads);
        self.mesh.tris = quads.iter().flat_map(|&[a, b, c, d]| {
            let long = |p: usize, q: usize| distance(self.mesh.nodes[p], self.mesh.nodes[q]);
            // 一樣長時固定選同一條，每次結果才會相同。
            if long(a, c) <= long(b, d) * (1.0 + 1e-9) { [[a, b, c], [a, c, d]] } else { [[a, b, d], [b, c, d]] }
        }).collect();
        let twice = |v: Vec<usize>| v.into_iter().flat_map(|e| [2 * e, 2 * e + 1]).collect();
        self.faces = std::mem::take(&mut self.faces).into_iter().map(|(f, e)| (f, twice(e))).collect();
        self.element_face = self.element_face.iter().flat_map(|&f| [f; 2]).collect();
        self.thickness = self.thickness.iter().flat_map(|&t| [t; 2]).collect();
        self
    }
}

/// 有殼的塊；它們之間只有部分接觸時無法切網格。
pub fn used_parts(solids: &[&Solid], faces: &[FaceId]) -> Result<Vec<usize>, Error> {
    let mut parts: Vec<usize> = faces.iter().map(|f| f.0).collect();
    parts.sort_unstable();
    parts.dedup();
    match contact::partial(&parts.iter().map(|&p| solids[p]).collect::<Vec<_>>()) {
        Some((a, b)) => Err(Error::PartialContact(parts[a], parts[b])),
        None => Ok(parts),
    }
}

/// 這個面能不能切四邊形網格。
pub fn check_face(solid: &Solid, face: usize) -> Result<(), FaceProblem> {
    match &solid.faces()[face].loops[..] {
        [ring] if (3..=6).contains(&ring.len()) => Ok(()),
        [ring] => Err(FaceProblem::Sides(ring.len())),
        _ => Err(FaceProblem::Hole),
    }
}

pub fn shell_mesh(solids: &[&Solid], faces: &[FaceId], seeds: &Seeds) -> Result<ShellMesh, Error> {
    if !(seeds.size.is_finite() && seeds.size > 0.0) {
        return Err(Error::Size);
    }
    if faces.is_empty() {
        return Err(Error::NoFaces);
    }
    for &(p, f) in faces {
        check_face(solids[p], f).map_err(|e| Error::Face((p, f), e))?;
    }
    // 只看有殼的塊，其他塊的接觸與這個分析無關。
    let parts = used_parts(solids, faces)?;
    let rings: Vec<(usize, Vec<OrientedEdge>)> = faces.iter().map(|&(p, f)| (p, solids[p].faces()[f].loops[0].clone())).collect();
    let divisions = seeds::divide_faces(solids, &rings, seeds);
    let rings: Vec<Ring> = faces.iter().zip(rings).map(|(&(part, face), (_, edges))| Ring { part, face, edges }).collect();
    let Quads { mesh, elements, segments } = quads(solids, &rings, &divisions, |i| faces[i])?;
    let mut out = ShellMesh { mesh, ..Default::default() };
    for (&id, mine) in faces.iter().zip(elements) {
        out.element_face.resize(out.element_face.len() + mine.len(), id);
        out.faces.insert(id, mine);
    }
    face_outwards(solids, &parts, &mut out)?;
    out.borders = borders(solids, &out.faces, &segments);
    Ok(out)
}

/// 要切的一個面：第幾個物體的第幾面，以及依序的邊。
pub struct Ring {
    pub part: usize,
    pub face: usize,
    pub edges: Vec<OrientedEdge>,
}

/// 切好並合併節點的網格。
pub struct Quads {
    pub mesh: QuadMesh,
    /// 每個 `Ring` 的元素。
    pub elements: Vec<Vec<usize>>,
    /// (第幾個物體, 邊) 上的元素邊。
    pub segments: BTreeMap<(usize, usize), Vec<[usize; 2]>>,
}

/// 把每個面切成四邊形再接起來。`name` 是第幾個 `Ring` 對應的面，出錯時用來說明。
pub fn quads<B: Body>(bodies: &[&B], rings: &[Ring], divisions: &[Divisions], name: impl Fn(usize) -> FaceId) -> Result<Quads, Error> {
    let total = rings.iter().map(|r| element_count(&r.edges, &divisions[r.part])).fold(0, usize::saturating_add);
    if total > MAX_ELEMENTS {
        return Err(Error::TooMany(total));
    }
    let mut mesh = QuadMesh::default();
    let mut elements = Vec::new();
    let mut owner = Vec::new();
    for (i, r) in rings.iter().enumerate() {
        let mut mine = Vec::new();
        for s in sheets(bodies[r.part], r.face, &r.edges, &divisions[r.part]) {
            append(&mut mesh, &s, &mut mine);
        }
        owner.resize(mesh.quads.len(), i);
        elements.push(mine);
    }
    // 每條有切到的邊上的節點，先當成多出來的點，跟著一起合併，才能得到合併後的編號。
    let mut lines = BTreeMap::<(usize, usize), std::ops::Range<usize>>::new();
    let shortest = (0..mesh.quads.len()).flat_map(|e| {
        let x = mesh.corners(e);
        [0, 1, 2, 3].map(|i| distance(x[i], x[(i + 1) % 4]))
    }).fold(f64::INFINITY, f64::min);
    for r in rings {
        for e in &r.edges {
            let start = mesh.nodes.len();
            mesh.nodes.extend(curve(bodies[r.part], &divisions[r.part], OrientedEdge { forward: true, ..*e }));
            lines.insert((r.part, e.edge), start..mesh.nodes.len());
        }
    }
    let new_id = merge_nodes(&mut mesh.nodes, 1e-3 * shortest);
    mesh.quads.iter_mut().flatten().for_each(|i| *i = new_id[*i]);

    let mut seen = BTreeMap::new();
    for (e, quad) in mesh.quads.iter().enumerate() {
        let mut key = *quad;
        key.sort_unstable();
        if let Some(other) = seen.insert(key, e) {
            return Err(Error::SameFace(name(owner[other]), name(owner[e])));
        }
    }
    let (quality, e) = worst(&mesh);
    if quality <= 0.0 {
        return Err(Error::Face(name(owner[e]), FaceProblem::Distorted));
    }
    let segments = |r: std::ops::Range<usize>| new_id[r].windows(2).map(|w| [w[0], w[1]]).collect();
    Ok(Quads { mesh, elements, segments: lines.into_iter().map(|(k, r)| (k, segments(r))).collect() })
}

fn worst(mesh: &QuadMesh) -> (f64, usize) {
    (0..mesh.count()).map(|e| (match mesh.corners(e)[..] {
        [a, b, c] => shell3::quality(&[a, b, c]),
        [a, b, c, d] => shell4::quality(&[a, b, c, d]),
        _ => 0.0,
    }, e))
        .fold((f64::INFINITY, 0), |a, b| if b.0 < a.0 { b } else { a })
}

fn element_count(ring: &[OrientedEdge], d: &Divisions) -> usize {
    if ring.len() == 4 {
        return d.count(ring[0]).saturating_mul(d.count(ring[1]));
    }
    let n = ring.len();
    (0..n).map(|i| d.halves(ring[i])[0].saturating_mul(d.halves(ring[(i + n - 1) % n])[1])).fold(0, usize::saturating_add)
}

fn reversed(mut p: Vec<P3>) -> Vec<P3> {
    p.reverse();
    p
}

/// 一個面切成的規則區塊。
fn sheets<B: Body>(solid: &B, face: usize, ring: &[OrientedEdge], d: &Divisions) -> Vec<Sheet> {
    let on = solid.curved(face);
    let lines: Vec<Vec<P3>> = ring.iter().map(|&e| curve(solid, d, e)).collect();
    if let [a, b, c, e] = &lines[..] {
        let (c, e) = (reversed(c.clone()), reversed(e.clone()));
        let across = |i: usize| average(d, &[ring[i], OrientedEdge { forward: !ring[i + 2].forward, ..ring[i + 2] }]);
        return vec![sheet(on, [a, &c], [&e, b], &across(0), &across(1))];
    }
    let n = ring.len();
    let prev = |i: usize| (i + n - 1) % n;
    let middle: Vec<usize> = ring.iter().map(|&e| d.halves(e)[0]).collect();
    let mut centre = mean((0..n).map(|i| lines[i][middle[i]]));
    if let Some((solid, face)) = on {
        centre = solid.project(face, &[centre])[0];
    }
    // 輻線：從第 i 邊中點到中心。
    let spokes: Vec<Vec<P3>> = (0..n).map(|i| {
        let from = lines[i][middle[i]];
        let points: Vec<P3> = even(d.halves(ring[(i + 1) % n])[0]).iter().map(|&s| combine(&[(1.0 - s, from), (s, centre)])).collect();
        let Some((solid, face)) = on else { return points };
        let mut on = solid.project(face, &points);
        // 兩端已經在曲面上，保留原值才能和相鄰的邊完全一致。
        let last = on.len() - 1;
        (on[0], on[last]) = (from, centre);
        on
    }).collect();
    (0..n).map(|i| {
        let u = &lines[i][..=middle[i]];
        let v = reversed(lines[prev(i)][middle[prev(i)]..].to_vec());
        sheet(on, [u, &spokes[prev(i)]], [&v, &spokes[i]], &even(u.len() - 1), &even(v.len() - 1))
    }).collect()
}

fn append(mesh: &mut QuadMesh, s: &Sheet, elements: &mut Vec<usize>) {
    let base = mesh.nodes.len();
    let (n, m) = (s.len() - 1, s[0].len() - 1);
    mesh.nodes.extend(s.iter().flatten());
    for i in 0..n {
        for j in 0..m {
            let id = |i: usize, j: usize| base + i * (m + 1) + j;
            elements.push(mesh.quads.len());
            mesh.quads.push([id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)]);
        }
    }
}

/// 讓每個面的元素法線朝實體外側。同一個面的元素方向本來就一致，所以看一個就夠。
fn face_outwards(solids: &[&Solid], parts: &[usize], out: &mut ShellMesh) -> Result<(), Error> {
    for &p in parts {
        let v = solids[p].vertices();
        let size = v.iter().map(|q| distance(*q, v[0])).fold(0.0, f64::max);
        let display = solids[p].display_mesh(1e-3 * size).map_err(|e| Error::Geometry(e.to_string()))?;
        for (_, elements) in out.faces.range((p, 0)..(p + 1, 0)) {
            let Some(&first) = elements.first() else { continue };
            let x = out.mesh.corners(first);
            let centre: P3 = std::array::from_fn(|a| x.iter().map(|q| q[a]).sum::<f64>() / 4.0);
            let normal = display.face_normal(out.element_face[first].1 as u32, centre);
            let (a, b): (P3, P3) = (std::array::from_fn(|k| x[2][k] - x[0][k]), std::array::from_fn(|k| x[3][k] - x[1][k]));
            let up: f64 = (0..3).map(|k| normal[k] * (a[(k + 1) % 3] * b[(k + 2) % 3] - a[(k + 2) % 3] * b[(k + 1) % 3])).sum();
            if up < 0.0 {
                elements.iter().for_each(|&e| out.mesh.quads[e].swap(1, 3));
            }
        }
    }
    Ok(())
}

/// 沒切網格的面碰到殼的元素邊。相鄰的塊各有一份重合的邊，所以要用位置比對。
pub fn borders(
    solids: &[&Solid],
    faces: &BTreeMap<FaceId, Vec<usize>>,
    lines: &BTreeMap<(usize, usize), Vec<[usize; 2]>>,
) -> BTreeMap<FaceId, Vec<[usize; 2]>> {
    let mut out = BTreeMap::new();
    for (p, solid) in solids.iter().enumerate() {
        let touching: Vec<Vec<[usize; 2]>> = (0..solid.edges().len()).map(|e| {
            if let Some(own) = lines.get(&(p, e)) {
                return own.clone();
            }
            lines.iter().filter(|((q, _), _)| *q != p)
                .find(|&(&(q, f), _)| same_edge(solid, e, solids[q], f, tolerance(solid).max(tolerance(solids[q]))).is_some())
                .map_or(Vec::new(), |(_, s)| s.clone())
        }).collect();
        for (f, face) in solid.faces().iter().enumerate().filter(|(f, _)| !faces.contains_key(&(p, *f))) {
            let mut edges: Vec<usize> = face.loops.iter().flatten().map(|e| e.edge).collect();
            edges.sort_unstable();
            edges.dedup();
            let segments: Vec<_> = edges.into_iter().flat_map(|e| touching[e].iter().copied()).collect();
            if !segments.is_empty() {
                out.insert((p, f), segments);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{brick, cut, edge_at, face_at, h_beam, plate_hole, triangle, wedge};

    fn top(s: &Solid) -> usize {
        face_at(s, [2.0, 1.0, 1.0])
    }

    fn end(s: &Solid) -> usize {
        face_at(s, [4.0, 1.0, 0.5])
    }

    /// `brick` 的上表面，元素大小 1。
    fn topped() -> (Solid, ShellMesh) {
        let b = brick();
        let m = shell_mesh(&[&b], &[(0, top(&b))], &Seeds::size(1.0)).unwrap();
        (b, m)
    }

    fn divisions(s: &Solid, face: usize) -> (Vec<OrientedEdge>, Divisions) {
        let ring = s.faces()[face].loops[0].clone();
        let d = seeds::divide_faces(&[s], &[(0, ring.clone())], &Seeds::size(1.0)).remove(0);
        (ring, d)
    }

    #[test]
    fn face_nodes_of_shells_and_neighbours() {
        let (b, m) = topped();
        assert_eq!(m.face_nodes((0, top(&b))).len(), 5 * 3);
        // 端面沒切網格，只有和上表面交線上的 3 個節點。
        let on_end = m.face_nodes((0, end(&b)));
        assert_eq!(on_end.len(), 3);
        assert!(on_end.iter().all(|&n| m.mesh.nodes[n][0] == 4.0));
        assert!(m.face_nodes((0, face_at(&b, [2.0, 1.0, 0.0]))).is_empty());
    }

    #[test]
    fn worst_names_the_most_distorted_element() {
        let (_, mut m) = topped();
        assert!((m.worst().0 - 1.0).abs() < 1e-9);
        let node = m.mesh.quads[5][0];
        m.mesh.nodes[node][0] += 0.3;
        let (quality, e) = m.worst();
        assert!(quality < 0.97 && m.mesh.quads[e].contains(&node));
    }

    #[test]
    fn pieces_count_unconnected_faces() {
        let b = brick();
        let run = |faces: &[FaceId]| shell_mesh(&[&b], faces, &Seeds::size(1.0)).unwrap().pieces();
        let bottom = (0, face_at(&b, [2.0, 1.0, 0.0]));
        assert_eq!((run(&[(0, top(&b)), (0, end(&b))]), run(&[(0, top(&b)), bottom])), (1, 2));
        assert_eq!(ShellMesh::default().pieces(), 0);
    }

    /// 兩個面有一條共同的邊，節點只留一份，但各自知道自己的元素與邊上的線段。
    #[test]
    fn quads_reports_elements_and_segments() {
        let b = brick();
        let ids = [top(&b), end(&b)];
        let rings = ids.map(|face| Ring { part: 0, face, edges: b.faces()[face].loops[0].clone() });
        let links: Vec<_> = rings.iter().map(|r| (0, r.edges.clone())).collect();
        let d = seeds::divide_faces(&[&b], &links, &Seeds::size(1.0));
        let q = quads(&[&b], &rings, &d, |i| (0, ids[i])).unwrap();
        assert_eq!(q.elements.iter().map(Vec::len).collect::<Vec<_>>(), [8, 2]);
        assert_eq!((q.mesh.nodes.len(), q.segments.len()), (18, 7));
        let joint = &q.segments[&(0, edge_at(&b, [4.0, 1.0, 1.0]))];
        assert_eq!(joint.len(), 2);
        assert!(joint.iter().flatten().all(|&n| q.mesh.nodes[n][0] == 4.0 && q.mesh.nodes[n][2] == 1.0));
        assert_eq!(worst(&q.mesh), (ShellMesh { mesh: q.mesh.clone(), ..Default::default() }).worst());
    }

    #[test]
    fn into_triangles_halves_every_quad() {
        let (b, quads) = topped();
        let tris = ShellMesh { thickness: vec![2.0; 8], ..quads.clone() }.into_triangles();
        assert_eq!((tris.mesh.quads.len(), tris.mesh.tris.len(), tris.thickness.len(), tris.element_face.len()), (0, 16, 16, 16));
        let id = (0, top(&b));
        assert_eq!((tris.faces[&id].len(), tris.face_nodes(id)), (16, quads.face_nodes(id)));
        assert!((0..16).all(|e| (tris.mesh.area(e) - 0.5).abs() < 1e-12 && tris.mesh.weights(e)[0].0[2] > 0.0));
        assert_eq!(tris.pieces(), 1);
        assert!((tris.worst().0 - 3f64.sqrt() / 2.0).abs() < 1e-9);
    }

    #[test]
    fn used_parts_are_listed_once() {
        let (b, half) = (brick(), Solid::block([4.0, 0.0, 0.0], [5.0, 1.0, 1.0]).unwrap());
        let solids = [&b, &b, &half];
        assert_eq!(used_parts(&solids[..1], &[(0, 3), (0, 1)]).unwrap(), [0]);
        assert!(matches!(used_parts(&solids, &[(0, 0), (2, 0)]), Err(Error::PartialContact(0, 2))));
    }

    #[test]
    fn check_face_counts_sides() {
        assert_eq!(check_face(&brick(), 0), Ok(()));
        let p = plate_hole();
        let holed = p.faces().iter().position(|f| f.loops.len() == 2).unwrap();
        assert_eq!(check_face(&p, holed), Err(FaceProblem::Hole));
        // H 型鋼的截面有 12 條邊。
        let h = h_beam();
        let section = h.faces().iter().position(|f| f.loops[0].len() == 12).unwrap();
        assert_eq!(check_face(&h, section), Err(FaceProblem::Sides(12)));
    }

    #[test]
    fn shell_mesh_joins_faces_and_refuses_bad_input() {
        let b = brick();
        let run = |faces: &[FaceId], size: f64| shell_mesh(&[&b], faces, &Seeds::size(size));
        let (t, e) = ((0, top(&b)), (0, end(&b)));
        let m = run(&[t, e], 1.0).unwrap();
        // 上表面 4×2、端面 2×1，共用一排 3 個節點。
        assert_eq!((m.mesh.quads.len(), m.mesh.nodes.len()), (10, 15 + 3));
        assert_eq!((m.element_face[0], m.element_face[9], m.faces[&e].len()), (t, e, 2));
        assert!(matches!(run(&[t], 0.0), Err(Error::Size)));
        assert!(matches!(run(&[], 1.0), Err(Error::NoFaces)));
        assert!(matches!(run(&[t, t], 1.0), Err(Error::SameFace(..))));
        assert!(matches!(run(&[t], 1e-3), Err(Error::TooMany(8_000_000))));
    }

    #[test]
    fn element_count_agrees_with_the_mesh() {
        for (s, f) in [(brick(), 0), (wedge(), triangle(&wedge()))] {
            let (ring, d) = divisions(&s, f);
            let want = shell_mesh(&[&s], &[(0, f)], &Seeds::size(1.0)).unwrap().mesh.quads.len();
            assert_eq!(element_count(&ring, &d), want);
        }
    }

    #[test]
    fn reversed_turns_the_line_around() {
        assert_eq!(reversed(vec![[1.0; 3], [2.0; 3], [3.0; 3]]), [[3.0; 3], [2.0; 3], [1.0; 3]]);
    }

    #[test]
    fn sheets_cover_the_whole_face() {
        for (s, f, count, area) in [(brick(), top(&brick()), 1, 8.0), (wedge(), triangle(&wedge()), 3, 2.0)] {
            let (ring, d) = divisions(&s, f);
            let found = sheets(&s, f, &ring, &d);
            assert_eq!(found.len(), count);
            let mut mesh = QuadMesh::default();
            found.iter().for_each(|x| append(&mut mesh, x, &mut Vec::new()));
            assert!(((0..mesh.quads.len()).map(|e| mesh.area(e)).sum::<f64>() - area).abs() < 1e-9);
        }
    }

    #[test]
    fn append_continues_the_numbering() {
        let sheet: Sheet = (0..3).map(|i| (0..2).map(|j| [f64::from(i), f64::from(j), 0.0]).collect()).collect();
        let (mut mesh, mut first, mut second) = (QuadMesh::default(), Vec::new(), Vec::new());
        append(&mut mesh, &sheet, &mut first);
        append(&mut mesh, &sheet, &mut second);
        assert_eq!((first, second), (vec![0, 1], vec![2, 3]));
        assert_eq!((mesh.quads[0], mesh.quads[2], mesh.nodes.len()), ([0, 2, 3, 1], [6, 8, 9, 7], 12));
    }

    #[test]
    fn face_outwards_turns_inverted_faces() {
        let (b, right) = topped();
        let mut m = right.clone();
        m.mesh.quads.iter_mut().for_each(|q| q.swap(1, 3));
        face_outwards(&[&b], &[0], &mut m).unwrap();
        assert_eq!(m.mesh.quads, right.mesh.quads);
        // 本來就朝外的不動。
        face_outwards(&[&b], &[0], &mut m).unwrap();
        assert_eq!(m.mesh.quads, right.mesh.quads);
    }

    #[test]
    fn borders_reach_neighbouring_parts() {
        let parts = cut(&[brick()], [2.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let solids: Vec<&Solid> = parts.iter().collect();
        let f = face_at(&parts[0], [parts[0].bounds().unwrap()[0][0] + 1.0, 1.0, 1.0]);
        let shared = [2.0, 1.0, 1.0];
        let lines = [((0, edge_at(&parts[0], shared)), vec![[7, 8], [8, 9]])].into();
        let found = borders(&solids, &[((0, f), vec![0])].into(), &lines);
        // 第 0 塊的切割面，以及第 1 塊的切割面與上表面，都碰到這條邊；殼面本身不算。
        assert!(!found.contains_key(&(0, f)));
        assert_eq!(found.keys().map(|k| k.0).collect::<Vec<_>>(), [0, 1, 1]);
        assert!(found.values().all(|s| *s == [[7, 8], [8, 9]]));
    }
}
