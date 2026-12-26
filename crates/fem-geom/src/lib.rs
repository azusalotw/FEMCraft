//! 幾何層：讀 STEP、用平面切割實體、查詢面／邊／頂點、產生顯示用三角網格、點選面。
//!
//! 整個專案只有這個 crate 接觸 SolidCraft 的幾何核心，對外只給自己的型別，
//! 所以日後要換成別的核心時，只需要改這裡。長度單位一律是 mm。

mod adjacency;
mod pick;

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
}

pub type Result<T> = std::result::Result<T, Error>;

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

pub(crate) fn sub(p: P3, q: P3) -> P3 {
    [p[0] - q[0], p[1] - q[1], p[2] - q[2]]
}

pub(crate) fn dot(p: P3, q: P3) -> f64 {
    p[0] * q[0] + p[1] * q[1] + p[2] * q[2]
}

pub(crate) fn cross(p: P3, q: P3) -> P3 {
    [p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0]]
}

pub fn distance(p: P3, q: P3) -> f64 {
    let d = sub(p, q);
    dot(d, d).sqrt()
}
