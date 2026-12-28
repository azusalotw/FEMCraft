//! 幾何層：讀 STEP、用平面切割實體、查詢面／邊／頂點、產生顯示用三角網格、點選面。
//!
//! 整個專案只有這個 crate 接觸 SolidCraft 的幾何核心，對外只給自己的型別，
//! 所以日後要換成別的核心時，只需要改這裡。長度單位一律是 mm。

mod adjacency;
pub mod feature;
mod pick;
pub mod sketch;

use solidcraft_kernel as k;

pub use adjacency::{SharedFace, same_edge, shared_faces};
pub use pick::{Hit, Ray};

pub type P3 = [f64; 3];

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("STEP 檔讀不進來：{0}")]
    Step(String),
    #[error("STEP 檔裡沒有實體")]
    NoSolid,
    #[error("平面的法線長度不能是 0")]
    ZeroNormal,
    #[error("{0}")]
    Input(&'static str),
    #[error("這條線延伸後會切到面的其他地方，請先切割實體，讓這個面沒有孔或凹角")]
    ExtraLine,
    #[error("幾何核心拒絕了這個操作：{0}")]
    Kernel(String),
    #[error(transparent)]
    Feature(Box<feature::Failed>),
}

pub type Result<T> = std::result::Result<T, Error>;

impl From<feature::Failed> for Error {
    fn from(e: feature::Failed) -> Self {
        Self::Feature(Box::new(e))
    }
}

fn kernel(e: impl std::fmt::Display) -> Error {
    Error::Kernel(e.to_string())
}

fn v(p: P3) -> k::api::Vec3 {
    k::api::Vec3::new(p[0], p[1], p[2])
}

fn a(p: k::api::Vec3) -> P3 {
    [p.x, p.y, p.z]
}

/// 切割用的無限平面。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutPlane {
    pub origin: P3,
    /// 單位法線。
    pub normal: P3,
}

impl CutPlane {
    /// 一點加法線。
    pub fn new(origin: P3, normal: P3) -> Result<Self> {
        let len = dot(normal, normal).sqrt();
        if !(len.is_finite() && len > 1e-12) {
            return Err(Error::ZeroNormal);
        }
        Ok(Self { origin, normal: normal.map(|c| c / len) })
    }

    /// 三點決定的平面；三點共線時回傳錯誤。
    pub fn through(p: P3, q: P3, r: P3) -> Result<Self> {
        Self::new(p, cross(sub(q, p), sub(r, p)))
    }

    fn to_kernel(self) -> k::api::Plane {
        // 任取一個不平行於法線的軸，做出平面上的兩個正交方向。
        let n = self.normal;
        let helper = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let x = cross(helper, n);
        let len = dot(x, x).sqrt();
        let x = x.map(|c| c / len);
        k::api::Plane { origin: v(self.origin), x: v(x), y: v(cross(n, x)) }
    }
}

/// 切割工具：無限平面，或某個實體的某個面（平面、圓柱面、圓錐面會自動延伸）。
#[derive(Clone, Copy, Debug)]
pub enum Cutter<'a> {
    Plane(CutPlane),
    Face(&'a Solid, usize),
}

/// 面的幾何種類，網格程式用它判斷能不能用規則網格。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FaceKind {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Other,
}

/// 一個面：種類、邊界迴圈（外圈在前），每圈是依序的邊編號。
#[derive(Clone, Debug)]
pub struct Face {
    pub kind: FaceKind,
    pub loops: Vec<Vec<OrientedEdge>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OrientedEdge {
    pub edge: usize,
    /// 迴圈是否沿著邊的起點到終點走。
    pub forward: bool,
}

/// 一條邊的兩端頂點編號；封閉的邊（例如圓）兩端相同。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edge {
    pub vertices: [usize; 2],
    pub straight: bool,
}

/// 顯示用三角網格。`tri_face[i]` 是第 i 個三角形所屬的面。
#[derive(Clone, Debug, Default)]
pub struct TriMesh {
    pub positions: Vec<P3>,
    pub normals: Vec<P3>,
    pub triangles: Vec<[u32; 3]>,
    pub tri_face: Vec<u32>,
    /// 每條邊的折線，畫輪廓用。
    pub edges: Vec<Vec<P3>>,
}

/// 一個封閉實體。複製很便宜（內部共用）。
#[derive(Clone, Debug)]
pub struct Solid {
    pub name: String,
    body: k::Body,
    faces: Vec<Face>,
    edges: Vec<Edge>,
    vertices: Vec<P3>,
}

/// 讀 STEP 的結果。`warnings` 要給使用者看，不能默默丟掉。
#[derive(Clone, Debug)]
pub struct Import {
    pub solids: Vec<Solid>,
    pub warnings: Vec<String>,
}

/// 讀 STEP 文字內容。檔案裡的單位會換算成 mm。
pub fn read_step(text: &str) -> Result<Import> {
    let read = k::step_import(text).map_err(|e| Error::Step(e.to_string()))?;
    let mut solids = Vec::new();
    let mut warnings = read.warnings;
    for b in read.bodies {
        if b.body.is_manifold_solid().map_err(kernel)? {
            solids.push(Solid::from_body(b.name, b.body)?);
        } else {
            warnings.push(format!("「{}」不是封閉實體，已略過", b.name));
        }
    }
    if solids.is_empty() {
        return Err(Error::NoSolid);
    }
    Ok(Import { solids, warnings })
}

impl Solid {
    /// 以兩個對角點做長方體。
    pub fn block(lo: P3, hi: P3) -> Result<Self> {
        Self::from_body("block".into(), k::box_solid(v(lo), v(hi)).map_err(kernel)?)
    }

    /// 把幾塊接觸或重疊的實體合成一塊。
    pub fn union(solids: &[Solid]) -> Result<Self> {
        let first = solids.first().ok_or(Error::NoSolid)?;
        let bodies: Vec<&k::Body> = solids.iter().map(|s| &s.body).collect();
        Self::from_body(first.name.clone(), k::union_all(&bodies).map_err(kernel)?)
    }

    /// 把通過 `edges` 這些點的邊倒成半徑 `radius` 的圓角。
    pub fn fillet(&self, edges: &[P3], radius: f64) -> Result<Self> {
        let at: Vec<k::api::Vec3> = edges.iter().copied().map(v).collect();
        Self::from_body(self.name.clone(), k::fillet(&self.body, &at, radius).map_err(kernel)?)
    }

    fn from_body(name: String, body: k::Body) -> Result<Self> {
        use k::api::record::brep::{Curve, Loop, Surface};
        let record = body.try_record().map_err(kernel)?;
        let faces = record.faces.iter().map(|f| Face {
            kind: match f.surface {
                Surface::Plane { .. } | Surface::PlaneThrough { .. } => FaceKind::Plane,
                Surface::Cylinder { .. } => FaceKind::Cylinder,
                Surface::Cone { .. } => FaceKind::Cone,
                Surface::Sphere { .. } => FaceKind::Sphere,
                Surface::Torus { .. } => FaceKind::Torus,
                _ => FaceKind::Other,
            },
            loops: f.loops.iter().filter_map(|l| match l {
                Loop::Edges { edges } => Some(edges.iter()
                    .map(|e| OrientedEdge { edge: e.edge as usize, forward: e.forward }).collect()),
                Loop::Vertex { .. } => None,
            }).collect(),
        }).collect();
        let edges = record.edges.iter().map(|e| Edge {
            vertices: e.vertices.map(|i| i as usize),
            straight: matches!(e.curve, Curve::Line { .. }),
        }).collect();
        let vertices = record.vertices.iter().map(|p| p.point).collect();
        Ok(Self { name, faces, edges, vertices, body })
    }

    pub fn faces(&self) -> &[Face] {
        &self.faces
    }

    pub fn edges(&self) -> &[Edge] {
        &self.edges
    }

    pub fn vertices(&self) -> &[P3] {
        &self.vertices
    }

    /// 體積（mm³），由精確幾何計算，不是由三角網格估計。
    pub fn volume(&self) -> Result<f64> {
        self.body.volume_at(1e-6).ok_or_else(|| kernel("算不出體積"))
    }

    pub fn bounds(&self) -> Result<[P3; 2]> {
        let b = self.body.exact_bounds().map_err(kernel)?;
        Ok([a(b.min), a(b.max)])
    }

    /// 邊上的點，`s` 從 0（起點）到 1（終點），依曲線參數而不是弧長。
    pub fn edge_point(&self, edge: usize, s: f64) -> Option<P3> {
        let q = k::query::Query::of(&self.body);
        let [t0, t1] = q.edge_interval(edge)?;
        q.edge_at(edge, t0 + s * (t1 - t0)).map(|(p, _)| a(p))
    }

    fn edge_samples(&self, edge: usize) -> Vec<P3> {
        let n = if self.edges[edge].straight { 1 } else { 512 };
        (0..=n).filter_map(|i| self.edge_point(edge, f64::from(i) / f64::from(n))).collect()
    }

    pub fn edge_length(&self, edge: usize) -> f64 {
        self.edge_samples(edge).windows(2).map(|w| distance(w[0], w[1])).sum()
    }

    /// 邊上的點，`at` 是弧長比例（0 到 1，由小到大）。結果和曲線的參數化無關，
    /// 所以相鄰兩塊各自算同一條邊，也會得到同樣的點。
    pub fn edge_points(&self, edge: usize, at: &[f64]) -> Vec<P3> {
        let samples = self.edge_samples(edge);
        let mut reached = vec![0.0];
        for w in samples.windows(2) {
            reached.push(reached[reached.len() - 1] + distance(w[0], w[1]));
        }
        let last = samples.len() - 1;
        at.iter().map(|&t| {
            if t <= 0.0 || t >= 1.0 {
                return samples[if t <= 0.0 { 0 } else { last }];
            }
            let want = reached[last] * t;
            let k = reached.partition_point(|&r| r < want).clamp(1, last);
            let s = (k as f64 - (reached[k] - want) / (reached[k] - reached[k - 1])) / last as f64;
            self.edge_point(edge, s).unwrap_or(samples[k])
        }).collect()
    }

    /// 點是否在面上（含邊界），`tol` 是容許距離。
    pub fn face_contains(&self, face: usize, point: P3, tol: f64) -> bool {
        k::query::Query::of(&self.body).face_contains(face, v(point), tol)
    }

    /// 點在邊上的弧長比例（0 到 1）；離邊超過 `tol` 時沒有答案。
    pub fn edge_fraction(&self, edge: usize, point: P3, tol: f64) -> Option<f64> {
        if self.edge_distance(edge, point)? > tol {
            return None;
        }
        // 在折線上找最近的一段，再換算成弧長比例。
        let (mut total, mut best) = (0.0, (f64::INFINITY, 0.0));
        for w in self.edge_samples(edge).windows(2) {
            let (along, to) = (sub(w[1], w[0]), sub(point, w[0]));
            let len = dot(along, along).sqrt();
            let t = (dot(to, along) / (len * len)).clamp(0.0, 1.0);
            let d = distance(point, std::array::from_fn(|i| w[0][i] + t * along[i]));
            if d < best.0 {
                best = (d, total + t * len);
            }
            total += len;
        }
        Some(best.1 / total)
    }

    /// 在一個面上畫線，把它分成兩個面。線由 `cut` 平面和面的交線決定；實體的形狀不變。
    pub fn split_face(&self, face: usize, cut: CutPlane) -> Result<Solid> {
        let (body, from) = k::split_faces_with_map(&self.body, &[face], &k::SplitTool::Plane(cut.to_kernel())).map_err(kernel)?;
        let out = Self::from_body(self.name.clone(), body)?;
        // 平面是無限延伸的，遇到有孔或凹進去的面會在別處多切一刀，那不是使用者畫的線。
        // 只畫一條線時，新的兩個面之間剛好有一條邊。
        let lines = (0..out.edges.len())
            .filter(|&e| matches!(out.edge_faces(e)[..], [a, b] if from[a] == face && from[b] == face))
            .count();
        if lines != 1 || out.faces.len() != self.faces.len() + 1 {
            return Err(Error::ExtraLine);
        }
        Ok(out)
    }

    /// 使用某條邊的面。
    pub fn edge_faces(&self, edge: usize) -> Vec<usize> {
        (0..self.faces.len()).filter(|&f| self.faces[f].loops.iter().flatten().any(|e| e.edge == edge)).collect()
    }

    /// 平面的單位法線（方向不定）；不是平面時沒有答案。
    pub fn plane_normal(&self, face: usize) -> Option<P3> {
        let f = &self.faces[face];
        if f.kind != FaceKind::Plane {
            return None;
        }
        let mut ring = Vec::new();
        for e in f.loops.first()? {
            let mut p = self.edge_points(e.edge, &[0.0, 0.25, 0.5, 0.75, 1.0]);
            if !e.forward {
                p.reverse();
            }
            p.pop();
            ring.extend(p);
        }
        let mut n = [0.0; 3];
        for w in ring.windows(2).skip(1) {
            let c = cross(sub(w[0], ring[0]), sub(w[1], ring[0]));
            (0..3).for_each(|i| n[i] += c[i]);
        }
        let len = dot(n, n).sqrt();
        (len > 0.0).then(|| n.map(|c| c / len))
    }

    /// 畫在平面上的直線：兩側的面在同一個平面上。沿它並垂直於面的平面，可以把實體切開。
    pub fn line_plane(&self, edge: usize) -> Option<CutPlane> {
        let [a, b] = self.edge_faces(edge)[..] else { return None };
        let (na, nb) = (self.plane_normal(a)?, self.plane_normal(b)?);
        if !self.edges[edge].straight || dot(na, nb).abs() < 1.0 - 1e-9 {
            return None;
        }
        let [p, q] = self.edges[edge].vertices.map(|v| self.vertices[v]);
        CutPlane::new(p, cross(sub(q, p), na)).ok()
    }

    /// 點到邊的距離。
    pub fn edge_distance(&self, edge: usize, point: P3) -> Option<f64> {
        k::query::Query::of(&self.body).edge_distance(edge, v(point), 1e-3)
    }

    /// 面內部的代表點，由大到小，最多 `most` 個；都在曲面上，而且不在邊界上。
    pub fn face_samples(&self, mesh: &TriMesh, face: usize, most: usize) -> Vec<P3> {
        let mut found: Vec<(f64, P3)> = mesh.triangles.iter().zip(&mesh.tri_face)
            .filter(|&(_, &f)| f as usize == face)
            .map(|(t, _)| {
                let [p, q, r] = t.map(|i| mesh.positions[i as usize]);
                let n = cross(sub(q, p), sub(r, p));
                (dot(n, n), std::array::from_fn(|i| (p[i] + q[i] + r[i]) / 3.0))
            }).collect();
        found.sort_by(|a, b| b.0.total_cmp(&a.0));
        let points: Vec<P3> = found.into_iter().take(most).map(|f| f.1).collect();
        if self.faces[face].kind == FaceKind::Plane { points } else { self.project(face, &points) }
    }

    /// 把點移到面所在的曲面上最近的位置；算不出來的點維持原位。
    pub fn project(&self, face: usize, points: &[P3]) -> Vec<P3> {
        match k::query::face_surface_points(&self.body, face, points) {
            Ok(on) => on.into_iter().zip(points).map(|(q, &p)| q.unwrap_or(p)).collect(),
            Err(_) => points.to_vec(),
        }
    }

    /// 切開。沒碰到實體時，回傳只有原實體的清單。
    pub fn split(&self, cutter: &Cutter) -> Result<Vec<Solid>> {
        let tool = match *cutter {
            Cutter::Plane(plane) => k::SplitTool::Plane(plane.to_kernel()),
            Cutter::Face(solid, face) => k::SplitTool::Face { body: &solid.body, face },
        };
        let parts = k::split_body(&self.body, &tool).map_err(kernel)?;
        if parts.len() == 1 {
            return Ok(vec![self.clone()]);
        }
        parts.into_iter().enumerate()
            .map(|(i, b)| Solid::from_body(format!("{}-{}", self.name, i + 1), b)).collect()
    }

    /// 顯示用三角網格；`chord` 是三角形離真實曲面的最大距離（mm）。
    pub fn display_mesh(&self, chord: f64) -> Result<TriMesh> {
        let m = self.body.mesh(&k::api::MeshTolerance { chord, angle: Some(k::DISPLAY_ANGLE) }).map_err(kernel)?;
        Ok(TriMesh {
            positions: m.positions.iter().copied().map(a).collect(),
            normals: m.normals.iter().copied().map(a).collect(),
            triangles: m.triangles,
            tri_face: m.tri_face,
            edges: m.edges.iter().map(|e| e.iter().copied().map(a).collect()).collect(),
        })
    }
}

pub fn sub(p: P3, q: P3) -> P3 {
    [p[0] - q[0], p[1] - q[1], p[2] - q[2]]
}

pub fn dot(p: P3, q: P3) -> f64 {
    p[0] * q[0] + p[1] * q[1] + p[2] * q[2]
}

pub fn cross(p: P3, q: P3) -> P3 {
    [p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0]]
}

pub fn distance(p: P3, q: P3) -> f64 {
    let d = sub(p, q);
    dot(d, d).sqrt()
}

#[cfg(test)]
mod tests {
    use super::*;

    const LO: P3 = [1.0, 2.0, 3.0];
    const HI: P3 = [11.0, 6.0, 5.0];

    /// 10×4×2 的長方體。
    fn block() -> Solid {
        Solid::block(LO, HI).unwrap()
    }

    /// 階梯軸：半徑 20、高 60，上面接半徑 12、高 60。
    fn shaft() -> Solid {
        read_step(include_str!("../tests/data/shaft.step")).unwrap().solids.remove(0)
    }

    fn face_at(s: &Solid, p: P3) -> usize {
        (0..s.faces().len()).find(|&f| s.face_contains(f, p, 1e-6)).unwrap()
    }

    fn edge_at(s: &Solid, p: P3) -> usize {
        (0..s.edges().len()).find(|&e| s.edge_distance(e, p).is_some_and(|d| d < 1e-6)).unwrap()
    }

    fn close(got: P3, want: P3) {
        assert!(distance(got, want) < 1e-9, "得到 {got:?}，應為 {want:?}");
    }

    /// 大圓柱的底邊與側面。
    fn rim(s: &Solid) -> usize {
        (0..s.edges().len()).find(|&e| !s.edges()[e].straight && s.edge_points(e, &[0.0, 0.3]).iter().all(|p| p[2].abs() < 1e-9)).unwrap()
    }

    fn wall(s: &Solid) -> usize {
        face_at(s, [20.0 * 0.6, 20.0 * 0.8, 30.0])
    }

    #[test]
    fn kernel_errors_keep_their_message() {
        assert_eq!(kernel("原因").to_string(), "幾何核心拒絕了這個操作：原因");
    }

    #[test]
    fn feature_errors_keep_their_message() {
        let e = feature::Failed { step: 1, name: "拉伸 2".into(), error: Error::NoSolid };
        assert_eq!(Error::from(e).to_string(), "「拉伸 2」做不出來：STEP 檔裡沒有實體");
    }

    #[test]
    fn points_convert_both_ways() {
        let p = v([1.0, 2.0, 3.0]);
        assert_eq!((p.x, p.y, p.z), (1.0, 2.0, 3.0));
        assert_eq!(a(p), [1.0, 2.0, 3.0]);
    }

    #[test]
    fn vector_helpers() {
        let (p, q) = ([1.0, 2.0, 3.0], [4.0, -5.0, 6.0]);
        assert_eq!(sub(p, q), [-3.0, 7.0, -3.0]);
        assert_eq!(dot(p, q), 12.0);
        assert_eq!(cross(p, q), [27.0, 6.0, -13.0]);
        assert_eq!(distance([1.0, 1.0, 1.0], [1.0, 4.0, 5.0]), 5.0);
    }

    #[test]
    fn cut_plane_normalises_and_refuses_zero_normals() {
        assert_eq!(CutPlane::new(LO, [0.0, 3.0, 4.0]).unwrap(), CutPlane { origin: LO, normal: [0.0, 0.6, 0.8] });
        for bad in [[0.0; 3], [f64::NAN, 0.0, 0.0], [f64::INFINITY, 0.0, 0.0]] {
            assert!(matches!(CutPlane::new(LO, bad), Err(Error::ZeroNormal)));
        }
    }

    #[test]
    fn cut_plane_through_three_points() {
        let c = CutPlane::through([0.0, 0.0, 5.0], [1.0, 0.0, 5.0], [0.0, 2.0, 5.0]).unwrap();
        assert_eq!(c, CutPlane { origin: [0.0, 0.0, 5.0], normal: [0.0, 0.0, 1.0] });
        assert!(CutPlane::through([0.0; 3], [1.0; 3], [3.0; 3]).is_err());
    }

    #[test]
    fn cut_plane_to_kernel_is_orthonormal() {
        // 法線接近 X 時要換另一個輔助軸。
        for n in [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.6, 0.0, 0.8]] {
            let k = CutPlane::new(LO, n).unwrap().to_kernel();
            let (x, y) = (a(k.x), a(k.y));
            close(a(k.origin), LO);
            close(cross(x, y), n);
            assert!((dot(x, x) - 1.0).abs() < 1e-12 && dot(x, y).abs() < 1e-12);
        }
    }

    #[test]
    fn read_step_returns_solids_or_an_error() {
        let read = read_step(include_str!("../tests/data/beam.step")).unwrap();
        assert_eq!((read.solids.len(), read.warnings.len()), (1, 0));
        assert!(matches!(read_step("不是 STEP"), Err(Error::Step(_))));
    }

    #[test]
    fn block_has_six_planes() {
        let b = block();
        assert_eq!((b.name.as_str(), b.faces().len(), b.edges().len(), b.vertices().len()), ("block", 6, 12, 8));
        assert!(b.faces().iter().all(|f| f.kind == FaceKind::Plane));
    }

    /// L 型：兩塊板合成一塊，內角倒圓角後體積多出 (1 - π/4) r² 乘長度。
    #[test]
    fn union_and_fillet_make_an_angle() {
        let parts = [Solid::block([0.0; 3], [20.0, 2.0, 30.0]).unwrap(), Solid::block([0.0; 3], [2.0, 20.0, 30.0]).unwrap()];
        let angle = Solid::union(&parts).unwrap();
        assert_eq!(angle.faces().len(), 8);
        assert!((angle.volume().unwrap() - 76.0 * 30.0).abs() < 1e-6);
        let round = angle.fillet(&[[2.0, 2.0, 15.0]], 3.0).unwrap();
        assert_eq!(round.faces().iter().filter(|f| f.kind == FaceKind::Cylinder).count(), 1);
        let extra = (1.0 - std::f64::consts::FRAC_PI_4) * 9.0 * 30.0;
        assert!((round.volume().unwrap() - 76.0 * 30.0 - extra).abs() < 1e-3);
        assert!(matches!(Solid::union(&[]), Err(Error::NoSolid)));
        assert!(angle.fillet(&[[2.0, 2.0, 15.0]], 100.0).is_err());
    }

    /// 邊界迴圈要首尾相接，方向旗標才算對。
    #[test]
    fn from_body_reads_connected_loops() {
        let s = Solid::from_body("零件".into(), block().body).unwrap();
        assert_eq!(s.name, "零件");
        for ring in s.faces().iter().flat_map(|f| &f.loops) {
            let ends: Vec<[usize; 2]> = ring.iter().map(|e| {
                let [p, q] = s.edges()[e.edge].vertices;
                if e.forward { [p, q] } else { [q, p] }
            }).collect();
            assert!((0..ends.len()).all(|i| ends[i][1] == ends[(i + 1) % ends.len()][0]), "{ends:?}");
        }
        let kinds: Vec<FaceKind> = shaft().faces().iter().map(|f| f.kind).collect();
        assert!(kinds.contains(&FaceKind::Cylinder) && kinds.contains(&FaceKind::Plane));
    }

    #[test]
    fn accessors_agree_with_each_other() {
        let b = block();
        assert!(b.faces().iter().flat_map(|f| f.loops.iter().flatten()).all(|e| e.edge < b.edges().len()));
        assert!(b.edges().iter().all(|e| e.straight && e.vertices.iter().all(|&v| v < b.vertices().len())));
        assert!(b.vertices().iter().all(|p| (0..3).all(|i| p[i] == LO[i] || p[i] == HI[i])));
    }

    #[test]
    fn volume_and_bounds_of_a_block() {
        assert!((block().volume().unwrap() - 80.0).abs() < 1e-6);
        let [lo, hi] = block().bounds().unwrap();
        close(lo, LO);
        close(hi, HI);
    }

    #[test]
    fn edge_point_runs_from_start_to_end() {
        let b = block();
        let [p, q] = b.edges()[0].vertices.map(|v| b.vertices()[v]);
        close(b.edge_point(0, 0.0).unwrap(), p);
        close(b.edge_point(0, 0.25).unwrap(), std::array::from_fn(|i| 0.75 * p[i] + 0.25 * q[i]));
        close(b.edge_point(0, 1.0).unwrap(), q);
        assert!(b.edge_point(99, 0.5).is_none());
    }

    #[test]
    fn edge_samples_are_dense_only_on_curves() {
        assert_eq!(block().edge_samples(0).len(), 2);
        let s = shaft();
        let samples = s.edge_samples(rim(&s));
        assert_eq!(samples.len(), 513);
        assert!(samples.iter().all(|p| (p[0].hypot(p[1]) - 20.0).abs() < 1e-9));
    }

    #[test]
    fn edge_length_of_lines_and_circles() {
        let mut all: Vec<f64> = (0..12).map(|e| block().edge_length(e)).collect();
        all.sort_by(f64::total_cmp);
        assert!((all[0] - 2.0).abs() < 1e-9 && (all[4] - 4.0).abs() < 1e-9 && (all[8] - 10.0).abs() < 1e-9);
        let s = shaft();
        // 圓可能分成幾段，只看單位弧長是否正確。
        let e = rim(&s);
        let turns = s.edge_length(e) / (std::f64::consts::TAU * 20.0);
        assert!([1.0, 0.5, 0.25].iter().any(|t| (turns / t - 1.0).abs() < 1e-4), "{turns}");
    }

    #[test]
    fn edge_points_are_spaced_by_length() {
        let s = shaft();
        let p = s.edge_points(rim(&s), &[0.0, 0.1, 0.2, 0.3]);
        let steps: Vec<f64> = p.windows(2).map(|w| distance(w[0], w[1])).collect();
        assert!((steps[0] / steps[1] - 1.0).abs() < 1e-4 && (steps[1] / steps[2] - 1.0).abs() < 1e-4, "{steps:?}");
        let b = block();
        let [start, end] = b.edges()[0].vertices.map(|v| b.vertices()[v]);
        let ends = b.edge_points(0, &[0.0, 1.0]);
        close(ends[0], start);
        close(ends[1], end);
    }

    #[test]
    fn face_contains_includes_the_boundary() {
        let b = block();
        let top = face_at(&b, [6.0, 4.0, 5.0]);
        assert!(b.face_contains(top, [1.0, 2.0, 5.0], 1e-6));
        assert!(!b.face_contains(top, [0.5, 2.0, 5.0], 1e-6));
        assert!(!b.face_contains(top, [6.0, 4.0, 4.9], 1e-6));
    }

    #[test]
    fn edge_fraction_undoes_edge_points() {
        let b = block();
        let p = b.edge_points(3, &[0.3])[0];
        assert!((b.edge_fraction(3, p, 1e-6).unwrap() - 0.3).abs() < 1e-9);
        assert!(b.edge_fraction(3, [6.0, 4.0, 4.0], 0.1).is_none(), "離邊太遠");
        // 不限距離時取最近的位置。
        assert!(b.edge_fraction(3, [6.0, 4.0, 4.0], f64::INFINITY).is_some_and(|t| (0.0..=1.0).contains(&t)));
    }

    #[test]
    fn split_face_adds_exactly_one_line() {
        let b = block();
        let top = face_at(&b, [6.0, 4.0, 5.0]);
        let x = |at: f64| CutPlane::new([at, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
        let s = b.split_face(top, x(4.0)).unwrap();
        assert_eq!((s.faces().len(), s.edges().len(), s.vertices().len()), (7, 15, 10));
        assert!((s.volume().unwrap() - 80.0).abs() < 1e-6);
        assert!(b.split_face(top, x(50.0)).is_err(), "沒碰到面");
    }

    #[test]
    fn edge_faces_are_the_two_sides() {
        let b = block();
        let mut got = b.edge_faces(edge_at(&b, [6.0, 2.0, 5.0]));
        let mut want = vec![face_at(&b, [6.0, 4.0, 5.0]), face_at(&b, [6.0, 2.0, 4.0])];
        got.sort_unstable();
        want.sort_unstable();
        assert_eq!(got, want);
    }

    #[test]
    fn plane_normal_only_for_planes() {
        let b = block();
        let n = b.plane_normal(face_at(&b, [1.0, 4.0, 4.0])).unwrap();
        close(n.map(f64::abs), [1.0, 0.0, 0.0]);
        let s = shaft();
        assert!(s.plane_normal(wall(&s)).is_none());
        // 邊界是圓的平面也要有法線。
        close(s.plane_normal(face_at(&s, [1.0, 1.0, 0.0])).unwrap().map(f64::abs), [0.0, 0.0, 1.0]);
    }

    #[test]
    fn line_plane_stands_on_the_drawn_line() {
        let b = block();
        assert!((0..12).all(|e| b.line_plane(e).is_none()), "稜線兩側不共面");
        let top = face_at(&b, [6.0, 4.0, 5.0]);
        let s = b.split_face(top, CutPlane::new([4.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap()).unwrap();
        let c = s.line_plane(edge_at(&s, [4.0, 4.0, 5.0])).unwrap();
        close(c.normal.map(f64::abs), [1.0, 0.0, 0.0]);
        assert!((c.origin[0] - 4.0).abs() < 1e-9);
    }

    #[test]
    fn edge_distance_is_the_shortest() {
        let b = block();
        let e = edge_at(&b, [6.0, 2.0, 5.0]);
        assert!((b.edge_distance(e, [6.0, 5.0, 9.0]).unwrap() - 5.0).abs() < 1e-9);
        assert!((b.edge_distance(e, [14.0, 2.0, 9.0]).unwrap() - 5.0).abs() < 1e-9, "超出端點時量到端點");
    }

    #[test]
    fn face_samples_lie_inside_the_face() {
        let s = shaft();
        let mesh = s.display_mesh(0.1).unwrap();
        let on = s.face_samples(&mesh, wall(&s), 5);
        assert_eq!(on.len(), 5);
        assert!(on.iter().all(|p| (p[0].hypot(p[1]) - 20.0).abs() < 1e-6 && p[2] > 0.0 && p[2] < 60.0));
        let b = block();
        let top = face_at(&b, [6.0, 4.0, 5.0]);
        let on = b.face_samples(&b.display_mesh(0.1).unwrap(), top, 1);
        assert!(on.len() == 1 && b.face_contains(top, on[0], 1e-9));
    }

    #[test]
    fn project_moves_points_onto_the_surface() {
        let s = shaft();
        let p = s.project(wall(&s), &[[9.0, 12.0, 30.0]])[0];
        assert!(distance(p, [12.0, 16.0, 30.0]) < 1e-6, "{p:?}");
        assert!(s.project(wall(&s), &[]).is_empty());
    }

    #[test]
    fn split_by_a_plane_or_a_face() {
        let b = block();
        let x = |at: f64| Cutter::Plane(CutPlane::new([at, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap());
        let mut parts = b.split(&x(4.0)).unwrap();
        parts.sort_by(|p, q| p.volume().unwrap().total_cmp(&q.volume().unwrap()));
        assert_eq!(parts.len(), 2);
        assert!((parts[0].volume().unwrap() - 24.0).abs() < 1e-6);
        assert!(parts.iter().all(|p| p.name.starts_with("block-")));
        let whole = b.split(&x(50.0)).unwrap();
        assert_eq!((whole.len(), whole[0].name.as_str()), (1, "block"));
        // 用另一個實體的面延伸出去切。
        let other = Solid::block([0.0; 3], [7.0, 1.0, 1.0]).unwrap();
        assert_eq!(b.split(&Cutter::Face(&other, face_at(&other, [7.0, 0.5, 0.5]))).unwrap().len(), 2);
    }

    #[test]
    fn display_mesh_covers_every_face_and_edge() {
        let m = block().display_mesh(0.1).unwrap();
        assert_eq!((m.triangles.len(), m.tri_face.len(), m.edges.len()), (12, 12, 12));
        assert_eq!(m.positions.len(), m.normals.len());
        let area: f64 = m.triangles.iter().map(|t| {
            let [p, q, r] = t.map(|i| m.positions[i as usize]);
            let n = cross(sub(q, p), sub(r, p));
            0.5 * dot(n, n).sqrt()
        }).sum();
        assert!((area - 136.0).abs() < 1e-9);
    }
}
