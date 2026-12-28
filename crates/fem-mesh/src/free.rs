//! 自由網格：任何形狀的面切成三角形，任何形狀的實體切成四面體，不必先切割。
//!
//! 先決定每條邊上的節點，再逐面切三角形，相鄰的面因此共用節點；最後把圍住的空間填滿四面體。

use crate::{
    Error, FaceId, HexMesh, MAX_ELEMENTS, Seeds,
    delaunay::sorted,
    merge_nodes, partial_within,
    remesh::{Chain, remesh},
    sizing::{Sizing, Source, curved},
    surface::{ShellMesh, borders, used_parts},
    tet::{self, Shape, Surface, normal},
    tolerance,
};
use fem_core::Mesh;
use fem_geom::{Face, FaceKind, P3, Solid, TriMesh, distance, dot, same_edge};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// 封閉的邊（例如圓）至少要幾份，才圍得出面。
const CLOSED: usize = 4;

/// 一條邊上的節點。
struct Line {
    /// 重合的邊只由其中一條決定：(第幾塊, 邊)。
    owner: (usize, usize),
    /// 中間節點的弧長比例與位置，依這條邊自己的方向。
    inner: Vec<(f64, P3)>,
}

/// 切好三角形的一組面。
pub struct Facets {
    pub surface: Surface,
    /// `Triangle::face` 對應的幾何面。
    pub faces: Vec<FaceId>,
    /// 和別的面重合、所以沒有另外切的面：對應到 `faces` 的第幾個。
    pub twins: BTreeMap<FaceId, usize>,
    /// `Surface::curves` 對應的 (第幾塊, 邊)。
    pub curves: Vec<(usize, usize)>,
    pub sizes: Sizing,
}

/// 真正的幾何形狀。
struct Geometry<'a> {
    solids: &'a [&'a Solid],
    faces: &'a [FaceId],
    curves: &'a [(usize, usize)],
}

impl Shape for Geometry<'_> {
    fn between(&self, curve: usize, a: P3, b: P3) -> P3 {
        let (p, e) = self.curves[curve];
        let s = self.solids[p];
        let straight: P3 = std::array::from_fn(|i| 0.5 * (a[i] + b[i]));
        if s.edges()[e].straight {
            return straight;
        }
        let tol = 1e3 * tolerance(s);
        let (Some(mut t), Some(mut u)) = (s.edge_fraction(e, a, tol), s.edge_fraction(e, b, tol)) else { return straight };
        // 封閉的邊，起點同時是 0 和 1。
        let [v, w] = s.edges()[e].vertices;
        if v == w && (t - u).abs() > 0.5 {
            if t < u { t += 1.0 } else { u += 1.0 }
        }
        s.edge_points(e, &[(0.5 * (t + u)).rem_euclid(1.0)])[0]
    }

    fn onto(&self, face: usize, points: &[P3]) -> Vec<P3> {
        let (p, f) = self.faces[face];
        if self.solids[p].faces()[f].kind == FaceKind::Plane { points.to_vec() } else { self.solids[p].project(f, points) }
    }
}

fn edge_ids(f: &Face) -> BTreeSet<usize> {
    f.loops.iter().flatten().map(|e| e.edge).collect()
}

/// 每一塊的顯示網格，用來當三角形的起點，並找出彎曲的地方。
fn displays(solids: &[&Solid], used: &BTreeSet<usize>) -> Result<BTreeMap<usize, TriMesh>, Error> {
    used.iter().map(|&p| {
        let geometry = |e: fem_geom::Error| Error::Geometry(e.to_string());
        let [lo, hi] = solids[p].bounds().map_err(geometry)?;
        Ok((p, solids[p].display_mesh(5e-4 * distance(lo, hi)).map_err(geometry)?))
    }).collect()
}

/// 決定每條邊的節點。`edges` 是用得到的 (第幾塊, 邊)，重合的邊只決定一次。
fn lines(solids: &[&Solid], edges: &BTreeSet<(usize, usize)>, seeds: &Seeds, sizes: &Sizing) -> BTreeMap<(usize, usize), Line> {
    let mut out = BTreeMap::<(usize, usize), Line>::new();
    for &(p, e) in edges {
        let s = solids[p];
        let tol = tolerance(s);
        let twin = out.iter().filter(|((q, _), l)| *q != p && l.owner.0 == *q)
            .find_map(|(&(q, f), l)| Some((l, same_edge(s, e, solids[q], f, tol.max(tolerance(solids[q])))?)));
        if let Some((l, same)) = twin {
            let mut inner = l.inner.clone();
            if !same {
                inner.reverse();
                inner.iter_mut().for_each(|i| i.0 = 1.0 - i.0);
            }
            let owner = l.owner;
            out.insert((p, e), Line { owner, inner });
            continue;
        }
        let mut breaks: Vec<f64> = seeds.points.iter().filter_map(|&q| s.edge_fraction(e, q, 10.0 * tol)).chain([0.0, 1.0]).collect();
        breaks.sort_by(f64::total_cmp);
        breaks.dedup_by(|a, b| *a - *b < 1e-6);
        let [v, w] = s.edges()[e].vertices;
        let parts = breaks.len() - 1;
        let least = if v == w { CLOSED.div_ceil(parts) } else { 1 };
        let mut at = Vec::new();
        for b in breaks.windows(2) {
            let share = b[1] - b[0];
            let cut = match seeds.edges.get(&(p, e)) {
                Some(&n) => {
                    let n = ((n as f64 * share).round() as usize).max(least);
                    (0..=n).map(|i| i as f64 / n as f64).collect()
                }
                None => {
                    let n = if s.edges()[e].straight { 1 } else { 64 };
                    let samples: Vec<f64> = (0..=n).map(|i| b[0] + share * f64::from(i) / f64::from(n)).collect();
                    sizes.along(&s.edge_points(e, &samples), least)
                }
            };
            at.extend(cut[1..].iter().map(|t| b[0] + share * t));
        }
        at.pop();
        let points = s.edge_points(e, &at);
        out.insert((p, e), Line { owner: (p, e), inner: at.into_iter().zip(points).collect() });
    }
    out
}

/// 一個面的三角形，法線朝實體外側。
fn facet(display: &TriMesh, solid: &Solid, face: usize, chains: &BTreeMap<usize, (usize, Vec<(f64, P3)>)>, shape: &Geometry, id: usize, sizes: &Sizing) -> Option<Surface> {
    let mut points = Vec::new();
    let mut triangles = Vec::new();
    let mut up = 0.0;
    for (t, _) in display.triangles.iter().zip(&display.tri_face).filter(|(_, f)| **f as usize == face) {
        let x = t.map(|i| display.positions[i as usize]);
        up += dot(normal(x), display.normals[t[0] as usize]);
        triangles.push([0, 1, 2].map(|i| points.len() + i));
        points.extend(x);
    }
    if up < 0.0 {
        triangles.iter_mut().for_each(|t| t.swap(1, 2));
    }
    let first = points.len();
    let mut ranges = Vec::new();
    for (&e, (curve, wanted)) in chains {
        ranges.push((points.len()..points.len() + display.edges[e].len(), *curve, wanted.clone()));
        points.extend(&display.edges[e]);
    }
    let new = merge_nodes(&mut points, tolerance(solid));
    if new[first..].iter().any(|n| !new[..first].contains(n)) {
        return None;
    }
    triangles.iter_mut().flatten().for_each(|i| *i = new[*i]);
    triangles.retain(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]);
    let chains: Vec<Chain> = ranges.into_iter().map(|(r, curve, wanted)| {
        let mut nodes = new[r].to_vec();
        nodes.dedup();
        Chain { curve, nodes, wanted }
    }).collect();
    remesh(points, triangles, id, &chains, shape, &|p| sizes.at(p))
}

/// 把面切成三角形。面不限形狀，中間有孔也可以。
pub fn facets(solids: &[&Solid], faces: &[FaceId], seeds: &Seeds) -> Result<Facets, Error> {
    if !(seeds.size.is_finite() && seeds.size > 0.0) {
        return Err(Error::Size);
    }
    let used: BTreeSet<usize> = faces.iter().map(|f| f.0).collect();
    let displays = displays(solids, &used)?;
    let mut sources: Vec<Source> = displays.values().flat_map(|d| curved(d, seeds.size)).collect();
    let edges: BTreeSet<(usize, usize)> = faces.iter().flat_map(|&(p, f)| edge_ids(&solids[p].faces()[f]).into_iter().map(move |e| (p, e))).collect();
    for (&(p, e), &n) in seeds.edges.iter().filter(|(id, _)| edges.contains(id)) {
        let size = solids[p].edge_length(e) / n.max(1) as f64;
        let at: Vec<f64> = (0..=n).map(|i| i as f64 / n.max(1) as f64).collect();
        sources.extend(solids[p].edge_points(e, &at).into_iter().map(|at| Source { at, size }));
    }
    let sizes = Sizing::new(seeds.size, sources);
    let area: f64 = displays.values().flat_map(|d| d.triangles.iter().map(|t| 0.5 * dot(normal(t.map(|i| d.positions[i as usize])), normal(t.map(|i| d.positions[i as usize]))).sqrt())).sum();
    let expected = area / (0.4 * seeds.size * seeds.size);
    if expected > MAX_ELEMENTS as f64 {
        return Err(Error::TooMany(expected as usize));
    }
    let lines = lines(solids, &edges, seeds, &sizes);

    let owner = |p: usize, e: usize| lines[&(p, e)].owner;
    let mut curves: Vec<(usize, usize)> = lines.values().map(|l| l.owner).collect();
    curves.sort_unstable();
    curves.dedup();
    let curve = |p: usize, e: usize| curves.binary_search(&owner(p, e)).unwrap_or(0);
    // 重合的面只切一次。
    let mut kept: Vec<FaceId> = Vec::new();
    let mut seen = HashMap::<Vec<(usize, usize)>, Vec<usize>>::new();
    let mut twins = BTreeMap::new();
    for &(p, f) in faces {
        let mut key: Vec<_> = edge_ids(&solids[p].faces()[f]).into_iter().map(|e| owner(p, e)).collect();
        key.sort_unstable();
        let on = solids[p].face_samples(&displays[&p], f, 1);
        let same = seen.get(&key).into_iter().flatten().copied().find(|&k| {
            let (q, g) = kept[k];
            q != p && solids[q].faces()[g].kind == solids[p].faces()[f].kind && on.iter().all(|&x| solids[q].face_contains(g, x, 10.0 * tolerance(solids[q])))
        });
        match same {
            Some(k) => { twins.insert((p, f), k); }
            None => {
                seen.entry(key).or_default().push(kept.len());
                kept.push((p, f));
            }
        }
    }

    let shape = Geometry { solids, faces: &kept, curves: &curves };
    let mut out = Surface::default();
    for (id, &(p, f)) in kept.iter().enumerate() {
        let chains = edge_ids(&solids[p].faces()[f]).into_iter().map(|e| (e, (curve(p, e), lines[&(p, e)].inner.clone()))).collect();
        let s = facet(&displays[&p], solids[p], f, &chains, &shape, id, &sizes).ok_or(Error::Triangles((p, f)))?;
        let base = out.points.len();
        out.points.extend(s.points);
        out.triangles.extend(s.triangles.into_iter().map(|t| tet::Triangle { nodes: t.nodes.map(|n| n + base), ..t }));
        out.curves.extend(s.curves.into_iter().map(|(e, c)| (e.map(|n| n + base), c)));
        if out.triangles.len() > MAX_ELEMENTS {
            return Err(Error::TooMany(out.triangles.len()));
        }
    }
    let tol = used.iter().map(|&p| tolerance(solids[p])).fold(0.0, f64::max);
    let new = merge_nodes(&mut out.points, 10.0 * tol);
    out.triangles.iter_mut().for_each(|t| t.nodes = t.nodes.map(|n| new[n]));
    out.curves = out.curves.into_iter().map(|(e, c)| (sorted(e.map(|n| new[n])), c)).collect();
    Ok(Facets { surface: out, faces: kept, twins, curves, sizes })
}

/// 殼用的三角形網格。面不限形狀，中間有孔也可以。
pub fn tri_shell_mesh(solids: &[&Solid], faces: &[FaceId], seeds: &Seeds) -> Result<ShellMesh, Error> {
    if faces.is_empty() {
        return Err(Error::NoFaces);
    }
    used_parts(solids, faces)?;
    let f = facets(solids, faces, seeds)?;
    if let Some((&twin, &k)) = f.twins.iter().next() {
        return Err(Error::SameFace(f.faces[k], twin));
    }
    let mut out = ShellMesh::default();
    out.mesh.nodes = f.surface.points;
    for (e, t) in f.surface.triangles.iter().enumerate() {
        out.mesh.tris.push(t.nodes);
        out.element_face.push(f.faces[t.face]);
        out.faces.entry(f.faces[t.face]).or_default().push(e);
    }
    let mut segments = BTreeMap::<(usize, usize), Vec<[usize; 2]>>::new();
    f.surface.curves.iter().for_each(|(&e, &c)| segments.entry(f.curves[c]).or_default().push(e));
    segments.values_mut().for_each(|s| s.sort_unstable());
    out.borders = borders(solids, &out.faces, &segments);
    Ok(out)
}

/// 四面體網格。`bodies` 是每塊屬於哪個零件；`joined` 為 `false` 時，不同零件不共用節點。
/// `quadratic` 是 C3D10，否則是 C3D4。
pub fn tet_mesh(solids: &[&Solid], bodies: &[usize], joined: bool, quadratic: bool, seeds: &Seeds) -> Result<HexMesh, Error> {
    if !(seeds.size.is_finite() && seeds.size > 0.0) {
        return Err(Error::Size);
    }
    let groups = if joined { vec![0; solids.len()] } else { bodies.to_vec() };
    if let Some((a, b)) = partial_within(solids, &groups) {
        return Err(Error::PartialContact(a, b));
    }
    let mut out = HexMesh {
        faces: solids.iter().map(|s| vec![Vec::new(); s.faces().len()]).collect(),
        bodies: bodies.to_vec(),
        ..HexMesh::default()
    };
    for group in groups.iter().copied().collect::<BTreeSet<_>>() {
        let faces: Vec<FaceId> = (0..solids.len()).filter(|&p| groups[p] == group).flat_map(|p| (0..solids[p].faces().len()).map(move |f| (p, f))).collect();
        append(&mut out, solids, facets(solids, &faces, seeds)?, quadratic)?;
    }
    if out.mesh.count() > MAX_ELEMENTS {
        return Err(Error::TooMany(out.mesh.count()));
    }
    Ok(out)
}

/// 填滿四面體，接在目前的網格後面。
fn append(out: &mut HexMesh, solids: &[&Solid], f: Facets, quadratic: bool) -> Result<(), Error> {
    let Facets { mut surface, faces, twins, curves, sizes } = f;
    // 重合的面，三角形的前面是另一塊。
    let mut beyond = vec![None; faces.len()];
    twins.iter().for_each(|(&(p, _), &k)| beyond[k] = Some(p));
    surface.triangles.iter_mut().for_each(|t| t.parts = [Some(faces[t.face].0), beyond[t.face]]);
    let shape = Geometry { solids, faces: &faces, curves: &curves };
    let filled = tet::fill(surface, &shape, &|p| sizes.at(p), MAX_ELEMENTS).map_err(Error::Tets)?;

    // 表面收掉多餘三角形之後，可能有用不到的點。
    let mut new = vec![usize::MAX; filled.points.len()];
    let mut nodes = Vec::new();
    let tets: Vec<[usize; 4]> = filled.tets.iter().map(|t| t.map(|n| {
        if new[n] == usize::MAX {
            new[n] = nodes.len();
            nodes.push(filled.points[n]);
        }
        new[n]
    })).collect();
    let mut mesh = Mesh { nodes, tet4: tets, ..Mesh::default() };
    let walls: HashMap<[usize; 3], usize> = filled.surface.triangles.iter().map(|t| (sorted(t.nodes.map(|n| new[n])), t.face)).collect();
    if quadratic {
        let lines: HashMap<[usize; 2], usize> = filled.surface.curves.iter().map(|(e, &c)| (sorted(e.map(|n| new[n])), c)).collect();
        mesh = mesh.into_tet10();
        bend(&mut mesh, &walls, &lines, &shape);
    }

    let (first, base) = (out.mesh.count(), out.mesh.nodes.len());
    for (t, (tet, &part)) in filled.tets.iter().zip(&filled.part).enumerate() {
        for (side, on) in fem_core::tet::FACES.iter().enumerate() {
            let Some(&k) = walls.get(&sorted([0, 1, 2].map(|i| new[tet[on[i]]]))) else { continue };
            let face = if faces[k].0 == part { Some(faces[k].1) } else { twins.iter().find(|(id, twin)| id.0 == part && **twin == k).map(|(id, _)| id.1) };
            if let Some(face) = face {
                out.faces[part][face].push((first + t, side));
            }
        }
    }
    out.element_part.extend(&filled.part);
    out.mesh.nodes.extend(mesh.nodes);
    out.mesh.tet4.extend(mesh.tet4.iter().map(|t| t.map(|n| n + base)));
    out.mesh.tet10.extend(mesh.tet10.iter().map(|t| t.map(|n| n + base)));
    Ok(())
}

/// 把表面上的邊中點移到真正的邊與曲面上。會讓元素翻面的地方維持直線。
fn bend(mesh: &mut Mesh, walls: &HashMap<[usize; 3], usize>, lines: &HashMap<[usize; 2], usize>, shape: &Geometry) {
    let mut on_line = BTreeMap::new();
    let mut on_face = BTreeMap::<usize, BTreeSet<usize>>::new();
    // 邊中點在哪兩個角點之間。
    let mut ends = HashMap::new();
    for t in &mesh.tet10 {
        for [a, b, c, d, e, f] in fem_core::tet::FACES.map(|f| f.map(|i| t[i])) {
            let Some(&k) = walls.get(&sorted([a, b, c])) else { continue };
            for (m, pair) in [(d, [a, b]), (e, [b, c]), (f, [c, a])] {
                let pair = sorted(pair);
                ends.insert(m, pair);
                match lines.get(&pair) {
                    Some(&c) => { on_line.insert(m, c); }
                    None => { on_face.entry(k).or_default().insert(m); }
                }
            }
        }
    }
    let straight = |nodes: &[P3], m: usize| tet::middle(nodes[ends[&m][0]], nodes[ends[&m][1]]);
    for (&m, &c) in &on_line {
        mesh.nodes[m] = shape.between(c, mesh.nodes[ends[&m][0]], mesh.nodes[ends[&m][1]]);
    }
    for (&face, middles) in &on_face {
        let middles: Vec<usize> = middles.iter().copied().collect();
        let flat: Vec<P3> = middles.iter().map(|&m| straight(&mesh.nodes, m)).collect();
        middles.into_iter().zip(shape.onto(face, &flat)).for_each(|(m, p)| mesh.nodes[m] = p);
    }
    // 拉直一個邊中點會改變旁邊的元素，所以重複到都合格。
    loop {
        let bad: BTreeSet<usize> = mesh.tet10.iter().filter(|t| !fem_core::tet::valid(&t.map(|n| mesh.nodes[n])))
            .flat_map(|t| &t[4..]).copied().filter(|m| ends.contains_key(m) && mesh.nodes[*m] != straight(&mesh.nodes, *m)).collect();
        if bad.is_empty() {
            return;
        }
        for m in bad {
            mesh.nodes[m] = straight(&mesh.nodes, m);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{brick, cut, edge_at, face_at, h_beam, plate_hole, shaft};
    use fem_core::tet::Tet;

    fn volume(m: &Mesh) -> f64 {
        (0..m.count()).map(|e| Tet::new(&m.element(e).iter().map(|&n| m.nodes[n]).collect::<Vec<_>>()).unwrap().volume()).sum()
    }

    fn run(parts: &[Solid], quadratic: bool, size: f64) -> HexMesh {
        tet_mesh(&parts.iter().collect::<Vec<_>>(), &vec![0; parts.len()], true, quadratic, &Seeds::size(size)).unwrap()
    }

    fn halves() -> Vec<Solid> {
        cut(&[brick()], [2.0, 0.0, 0.0], [1.0, 0.0, 0.0])
    }

    fn all_edges(s: &Solid) -> BTreeSet<(usize, usize)> {
        (0..s.edges().len()).map(|e| (0, e)).collect()
    }

    #[test]
    fn edge_ids_include_holes() {
        let s = plate_hole();
        let top = face_at(&s, [50.0, 30.0, s.bounds().unwrap()[1][2]]);
        let ids = edge_ids(&s.faces()[top]);
        assert_eq!(ids.len(), s.faces()[top].loops.iter().map(Vec::len).sum::<usize>());
        assert!(ids.len() > 4);
    }

    #[test]
    fn displays_only_the_solids_in_use() {
        let b = brick();
        let found = displays(&[&b, &b], &BTreeSet::from([1])).unwrap();
        assert_eq!(found.keys().copied().collect::<Vec<_>>(), [1]);
        assert_eq!(found[&1].edges.len(), 12);
    }

    #[test]
    fn lines_follow_size_seeds_and_points() {
        let b = brick();
        let long = edge_at(&b, [1.0, 0.0, 0.0]);
        let other = edge_at(&b, [1.0, 2.0, 0.0]);
        let mut seeds = Seeds::size(1.0);
        seeds.edges.insert((0, long), 7);
        seeds.points.push([1.3, 2.0, 0.0]);
        let found = lines(&[&b], &all_edges(&b), &seeds, &Sizing::new(1.0, Vec::new()));
        assert_eq!(found[&(0, long)].inner.len(), 6);
        assert!(found[&(0, other)].inner.iter().any(|(_, p)| distance(*p, [1.3, 2.0, 0.0]) < 1e-9));
        assert!(found[&(0, other)].inner.is_sorted_by(|a, b| a.0 < b.0));
    }

    #[test]
    fn lines_are_shared_by_touching_solids() {
        let parts = halves();
        let solids: Vec<&Solid> = parts.iter().collect();
        let at: Vec<usize> = parts.iter().map(|s| edge_at(s, [2.0, 1.0, 0.0])).collect();
        let edges = BTreeSet::from([(0, at[0]), (1, at[1])]);
        let found = lines(&solids, &edges, &Seeds::size(0.3), &Sizing::new(0.3, Vec::new()));
        let (a, b) = (&found[&(0, at[0])], &found[&(1, at[1])]);
        assert_eq!((a.owner, b.owner, a.inner.len()), ((0, at[0]), (0, at[0]), b.inner.len()));
        for (t, p) in &b.inner {
            assert!(distance(parts[1].edge_points(at[1], &[*t])[0], *p) < 1e-9, "比例依自己的方向");
        }
    }

    #[test]
    fn closed_edges_get_at_least_four_divisions() {
        let s = shaft();
        let found = lines(&[&s], &all_edges(&s), &Seeds::size(1e4), &Sizing::new(1e4, Vec::new()));
        for (e, edge) in s.edges().iter().enumerate().filter(|(_, e)| e.vertices[0] == e.vertices[1]) {
            assert!(found[&(0, e)].inner.len() + 1 >= CLOSED, "{edge:?}");
        }
    }

    #[test]
    fn geometry_puts_points_on_curves_and_faces() {
        let s = shaft();
        // 半徑 20 的底面圓。
        let rim = (0..s.edges().len()).find(|&e| !s.edges()[e].straight && s.edge_points(e, &[0.3])[0][2].abs() < 1e-9).unwrap();
        let side = (0..s.faces().len()).find(|&f| s.faces()[f].kind == FaceKind::Cylinder && edge_ids(&s.faces()[f]).contains(&rim)).unwrap();
        let g = Geometry { solids: &[&s], faces: &[(0, side), (0, s.faces().iter().position(|f| f.kind == FaceKind::Plane).unwrap())], curves: &[(0, rim)] };
        let p = s.edge_points(rim, &[0.05, 0.15, 0.1, 0.95, 0.0]);
        assert!(distance(g.between(0, p[0], p[1]), p[2]) < 1e-3);
        // 跨過起點的弧。
        let over = g.between(0, p[3], p[0]);
        assert!(distance(over, p[4]) < 0.2 * 20.0, "{over:?} {:?}", p[4]);
        assert!((over[0].hypot(over[1]) - 20.0).abs() < 1e-6);
        let q = g.onto(0, &[[10.0, 10.0, 30.0]])[0];
        assert!((q[0].hypot(q[1]) - 20.0).abs() < 1e-6 && (q[2] - 30.0).abs() < 1e-6);
        assert_eq!(g.onto(1, &[[1.0, 2.0, 3.0]]), [[1.0, 2.0, 3.0]], "平面不必投影");
    }

    #[test]
    fn facet_points_outwards() {
        let b = brick();
        let display = b.display_mesh(0.01).unwrap();
        let sizes = Sizing::new(0.5, Vec::new());
        let found = lines(&[&b], &all_edges(&b), &Seeds::size(0.5), &sizes);
        for f in 0..6 {
            let ids = edge_ids(&b.faces()[f]);
            let chains = ids.iter().map(|&e| (e, (e, found[&(0, e)].inner.clone()))).collect();
            let g = Geometry { solids: &[&b], faces: &[(0, f)], curves: &[] };
            let s = facet(&display, &b, f, &chains, &g, 0, &sizes).unwrap();
            let out = b.plane_normal(f).unwrap();
            assert!((0..s.triangles.len()).all(|t| dot(normal(s.corners(t)), out).abs() > 0.0));
            let centre = [2.0, 1.0, 0.5];
            assert!((0..s.triangles.len()).all(|t| dot(normal(s.corners(t)), fem_geom::sub(s.corners(t)[0], centre)) > 0.0));
        }
    }

    #[test]
    fn facets_close_the_surface_and_share_faces() {
        let parts = halves();
        let solids: Vec<&Solid> = parts.iter().collect();
        let faces: Vec<FaceId> = (0..2).flat_map(|p| (0..6).map(move |f| (p, f))).collect();
        let f = facets(&solids, &faces, &Seeds::size(0.5)).unwrap();
        assert_eq!((f.faces.len(), f.twins.len()), (11, 1));
        let around = f.surface.around();
        // 接觸面的邊界有三片，其他地方兩片。
        assert!(around.values().all(|b| b.len() == 2 || b.len() == 3));
        assert!(around.values().any(|b| b.len() == 3));
        let one = facets(&solids[..1], &[(0, 0)], &Seeds::size(0.5)).unwrap();
        assert!(one.surface.triangles.iter().all(|t| t.face == 0) && one.sizes.at([0.0; 3]) == 0.5);
        assert!(matches!(facets(&solids, &faces, &Seeds::size(0.0)), Err(Error::Size)));
        assert!(matches!(facets(&solids, &faces, &Seeds::size(1e-4)), Err(Error::TooMany(_))));
    }

    #[test]
    fn tri_shell_mesh_accepts_holes_and_joins_faces() {
        let s = plate_hole();
        let hi = s.bounds().unwrap()[1];
        let (top, side) = ((0, face_at(&s, [50.0, 30.0, hi[2]])), (0, face_at(&s, [hi[0], 0.0, 0.5 * hi[2]])));
        let run = |faces: &[FaceId]| tri_shell_mesh(&[&s], faces, &Seeds::size(10.0));
        let m = run(&[top, side]).unwrap();
        let area = |f: FaceId| m.faces[&f].iter().map(|&e| m.mesh.area(e)).sum::<f64>();
        assert!((area(top) / (20_000.0 - 400.0 * std::f64::consts::PI) - 1.0).abs() < 4e-3, "{}", area(top));
        assert!((area(side) - 100.0 * hi[2]).abs() < 1e-6);
        assert!(m.pieces() == 1 && m.worst().0 > 0.4);
        assert!(m.faces[&top].iter().all(|&e| m.mesh.weights(e)[0].0[2] > 0.0), "法線朝外");
        // 孔壁沒切網格，但碰得到孔邊。
        let wall = (0..s.faces().len()).find(|&f| s.faces()[f].kind == FaceKind::Cylinder).unwrap();
        assert!(m.borders[&(0, wall)].len() >= 4);
        assert!(m.face_nodes((0, wall)).iter().all(|&n| (m.mesh.nodes[n][0].hypot(m.mesh.nodes[n][1]) - 20.0).abs() < 1e-6));
        assert!(matches!(run(&[]), Err(Error::NoFaces)));
        let parts = halves();
        let touching: Vec<FaceId> = parts.iter().enumerate().map(|(p, s)| (p, face_at(s, [2.0, 1.0, 0.5]))).collect();
        assert!(matches!(tri_shell_mesh(&parts.iter().collect::<Vec<_>>(), &touching, &Seeds::size(0.5)), Err(Error::SameFace(..))));
    }

    #[test]
    fn tet_mesh_fills_parts_that_cannot_be_hexed() {
        for (s, size, tol) in [(plate_hole(), 10.0, 1e-3), (h_beam(), 25.0, 1e-3), (shaft(), 8.0, 5e-3)] {
            let want = s.volume().unwrap();
            let (m, linear) = (run(&[s.clone()], true, size), run(&[s.clone()], false, size));
            assert!((volume(&m.mesh) / want - 1.0).abs() < tol, "{}", volume(&m.mesh) / want);
            assert_eq!((linear.mesh.tet4.len(), m.mesh.tet4.len()), (m.mesh.tet10.len(), 0));
            assert!(m.worst().0 > 0.02);
            // 每個面都有元素，面上的節點真的在面上；少數邊中點為了不翻面而退回直線。
            for f in 0..s.faces().len() {
                let nodes = m.face_nodes(0, f);
                assert!(!nodes.is_empty());
                let on = nodes.iter().filter(|&&n| s.face_contains(f, m.mesh.nodes[n], 1e-3)).count();
                assert!(on as f64 > 0.8 * nodes.len() as f64, "面 {f}：{on}/{}", nodes.len());
            }
            let outside: usize = m.faces[0].iter().map(Vec::len).sum();
            assert_eq!(outside, m.mesh.boundary().len());
        }
    }

    #[test]
    fn tet_mesh_joins_or_separates_bodies() {
        let parts = halves();
        let solids: Vec<&Solid> = parts.iter().collect();
        let shared = |m: &HexMesh| {
            let of = |p: usize| -> BTreeSet<usize> { (0..m.mesh.count()).filter(|&e| m.element_part[e] == p).flat_map(|e| m.mesh.element(e).to_vec()).collect() };
            of(0).intersection(&of(1)).count()
        };
        let whole = tet_mesh(&solids, &[0, 1], true, true, &Seeds::size(0.5)).unwrap();
        let apart = tet_mesh(&solids, &[0, 1], false, true, &Seeds::size(0.5)).unwrap();
        for m in [&whole, &apart] {
            assert!((volume(&m.mesh) - 8.0).abs() < 1e-9);
            assert_eq!(m.bodies, [0, 1]);
        }
        let touching: Vec<usize> = parts.iter().map(|s| face_at(s, [2.0, 1.0, 0.5])).collect();
        assert_eq!(whole.face_nodes(0, touching[0]), whole.face_nodes(1, touching[1]));
        assert_eq!((shared(&whole), shared(&apart)), (whole.face_nodes(0, touching[0]).len(), 0));
        assert!(matches!(tet_mesh(&solids, &[0, 1], true, true, &Seeds::size(-1.0)), Err(Error::Size)));
        // 只有部分接觸。
        let half = Solid::block([4.0, 0.0, 0.0], [5.0, 1.0, 1.0]).unwrap();
        assert!(matches!(tet_mesh(&[&brick(), &half], &[0, 1], true, false, &Seeds::size(0.5)), Err(Error::PartialContact(0, 1))));
    }

    #[test]
    fn append_numbers_after_what_is_there() {
        let b = brick();
        let seeds = Seeds::size(1.0);
        let faces: Vec<FaceId> = (0..6).map(|f| (0, f)).collect();
        let mut out = HexMesh { faces: vec![vec![Vec::new(); 6]], ..HexMesh::default() };
        append(&mut out, &[&b], facets(&[&b], &faces, &seeds).unwrap(), false).unwrap();
        let (count, nodes) = (out.mesh.count(), out.mesh.nodes.len());
        append(&mut out, &[&b], facets(&[&b], &faces, &seeds).unwrap(), false).unwrap();
        assert_eq!((out.mesh.count(), out.mesh.nodes.len(), out.element_part.len()), (2 * count, 2 * nodes, 2 * count));
        assert_eq!(out.mesh.tet4[count].map(|n| n - nodes), out.mesh.tet4[0]);
        assert!(out.faces[0].iter().flatten().any(|f| f.0 >= count));
    }

    /// 曲面太彎、元素太薄時，邊中點退回直線，元素仍然能用。
    #[test]
    fn bend_straightens_when_an_element_would_fold() {
        struct Case(f64);
        let middle_of = |rise: &Case| {
            let mut m = Mesh { nodes: vec![[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], tet4: vec![[0, 1, 2, 3]], ..Mesh::default() }.into_tet10();
            let mid = m.tet10[0][4];
            m.nodes[mid][2] = rise.0;
            fem_core::tet::valid(&m.tet10[0].map(|n| m.nodes[n]))
        };
        assert!(middle_of(&Case(0.05)) && !middle_of(&Case(0.9)));
        // 真正的圓柱面：很粗的網格也沒有壞元素。
        let m = run(&[shaft()], true, 40.0);
        assert!(m.mesh.tet10.iter().all(|t| fem_core::tet::valid(&t.map(|n| m.mesh.nodes[n]))));
        assert!(volume(&m.mesh) > volume(&run(&[shaft()], false, 40.0).mesh), "有彎的比較接近圓柱");
    }
}
