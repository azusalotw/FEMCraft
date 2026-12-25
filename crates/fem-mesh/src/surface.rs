//! 殼用的四邊形網格：直接切在實體的面上。
//!
//! 四條邊的面切成規則網格；三、五、六條邊的面從中心連到各邊中點，分成幾個四邊形再切。
//! 共用邊的面共用節點，三個以上的面接在同一條邊也可以。

use crate::{Error, MAX_ELEMENTS, Seeds, contact, grid::{Sheet, average, combine, curve, even, mean, sheet}, merge_nodes, seeds::{self, Divisions}, tolerance};
use fem_core::{QuadMesh, shell4};
use fem_geom::{FaceKind, OrientedEdge, P3, Solid, distance, same_edge};
use std::collections::BTreeMap;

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
    /// 有切網格的面和它的元素。
    pub faces: BTreeMap<FaceId, Vec<usize>>,
    /// 沒切網格、但邊界碰到殼的面，和它碰到的元素邊（兩端節點）。拘束與載重可以設在這些面上。
    pub borders: BTreeMap<FaceId, Vec<[usize; 2]>>,
}

impl ShellMesh {
    /// 面上的節點；沒切網格的面則是它碰到殼的那些邊上的節點。
    pub fn face_nodes(&self, face: FaceId) -> Vec<usize> {
        let quads = self.faces.get(&face).into_iter().flatten().flat_map(|&e| self.mesh.quads[e]);
        let mut nodes: Vec<usize> = quads.chain(self.borders.get(&face).into_iter().flatten().copied().flatten()).collect();
        nodes.sort_unstable();
        nodes.dedup();
        nodes
    }

    /// 最差的元素品質與它的編號：1 是長方形，0 以下不能分析。
    pub fn worst(&self) -> (f64, usize) {
        (0..self.mesh.quads.len()).map(|e| (shell4::quality(&self.mesh.corners(e)), e))
            .fold((f64::INFINITY, 0), |a, b| if b.0 < a.0 { b } else { a })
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
    let mut parts: Vec<usize> = faces.iter().map(|f| f.0).collect();
    parts.sort_unstable();
    parts.dedup();
    if let Some((a, b)) = contact::partial(&parts.iter().map(|&p| solids[p]).collect::<Vec<_>>()) {
        return Err(Error::PartialContact(parts[a], parts[b]));
    }

    let rings: Vec<(usize, Vec<OrientedEdge>)> = faces.iter().map(|&(p, f)| (p, solids[p].faces()[f].loops[0].clone())).collect();
    let divisions = seeds::divide_faces(solids, &rings, seeds);
    let total = rings.iter().map(|(p, r)| element_count(r, &divisions[*p])).fold(0, usize::saturating_add);
    if total > MAX_ELEMENTS {
        return Err(Error::TooMany(total));
    }

    let mut out = ShellMesh::default();
    for (&id, (p, ring)) in faces.iter().zip(&rings) {
        let mine = &mut out.faces.entry(id).or_default();
        for s in sheets(solids[*p], id.1, ring, &divisions[*p]) {
            append(&mut out.mesh, &s, mine);
        }
        out.element_face.resize(out.mesh.quads.len(), id);
    }
    // 每條有切到的邊上的節點，先當成多出來的點，跟著一起合併，才能得到合併後的編號。
    let mut lines = BTreeMap::<(usize, usize), std::ops::Range<usize>>::new();
    let shortest = (0..out.mesh.quads.len()).flat_map(|e| {
        let x = out.mesh.corners(e);
        [0, 1, 2, 3].map(|i| distance(x[i], x[(i + 1) % 4]))
    }).fold(f64::INFINITY, f64::min);
    for (p, ring) in &rings {
        for e in ring {
            let start = out.mesh.nodes.len();
            out.mesh.nodes.extend(curve(solids[*p], &divisions[*p], OrientedEdge { forward: true, ..*e }));
            lines.insert((*p, e.edge), start..out.mesh.nodes.len());
        }
    }
    let new_id = merge_nodes(&mut out.mesh.nodes, 1e-3 * shortest);
    out.mesh.quads.iter_mut().flatten().for_each(|i| *i = new_id[*i]);

    let mut seen = BTreeMap::new();
    for (e, quad) in out.mesh.quads.iter().enumerate() {
        let mut key = *quad;
        key.sort_unstable();
        if let Some(other) = seen.insert(key, e) {
            return Err(Error::SameFace(out.element_face[other], out.element_face[e]));
        }
    }
    let (quality, e) = out.worst();
    if quality <= 0.0 {
        return Err(Error::Face(out.element_face[e], FaceProblem::Distorted));
    }
    face_outwards(solids, &parts, &mut out)?;
    let segments = |r: &std::ops::Range<usize>| -> Vec<[usize; 2]> { new_id[r.clone()].windows(2).map(|w| [w[0], w[1]]).collect() };
    out.borders = borders(solids, &out.faces, &lines.iter().map(|(&k, r)| (k, segments(r))).collect());
    Ok(out)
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
fn sheets(solid: &Solid, face: usize, ring: &[OrientedEdge], d: &Divisions) -> Vec<Sheet> {
    let on = Some((solid, face));
    let lines: Vec<Vec<P3>> = ring.iter().map(|&e| curve(solid, d, e)).collect();
    if let [a, b, c, e] = &lines[..] {
        let (c, e) = (reversed(c.clone()), reversed(e.clone()));
        let across = |i: usize| average(d, &[ring[i], OrientedEdge { forward: !ring[i + 2].forward, ..ring[i + 2] }]);
        return vec![sheet(on, [a, &c], [&e, b], &across(0), &across(1))];
    }
    let n = ring.len();
    let prev = |i: usize| (i + n - 1) % n;
    let middle: Vec<usize> = ring.iter().map(|&e| d.halves(e)[0]).collect();
    let curved = solid.faces()[face].kind != FaceKind::Plane;
    let mut centre = mean((0..n).map(|i| lines[i][middle[i]]));
    if curved {
        centre = solid.project(face, &[centre])[0];
    }
    // 輻線：從第 i 邊中點到中心。
    let spokes: Vec<Vec<P3>> = (0..n).map(|i| {
        let from = lines[i][middle[i]];
        let points: Vec<P3> = even(d.halves(ring[(i + 1) % n])[0]).iter().map(|&s| combine(&[(1.0 - s, from), (s, centre)])).collect();
        if !curved {
            return points;
        }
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
fn borders(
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
