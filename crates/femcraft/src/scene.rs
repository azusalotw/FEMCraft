//! 目前的模型：一組實體、各自的顯示網格、選取的面，以及切割的復原紀錄。

use crate::{study::FaceId, viewport::{Drawing, Vertex}};
use fem_geom::{CutPlane, Cutter, Error, FaceKind, P3, Ray, Result, Solid, TriMesh, distance, read_step};
use serde::{Deserialize, Serialize};
use std::sync::Arc;

#[derive(Clone)]
pub struct Part {
    pub solid: Solid,
    pub mesh: Arc<TriMesh>,
    pub volume: f64,
    /// 能不能切六面體網格；不能時是原因。
    pub meshable: std::result::Result<(), fem_mesh::Unmeshable>,
    /// 畫在平面上的線（邊的編號），以及沿它切體的平面。
    pub lines: Vec<(usize, CutPlane)>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Selection {
    pub id: FaceId,
    /// 點到的位置與該處的面法線。
    pub point: P3,
    pub normal: P3,
}

/// 一次切割。存檔時記錄步驟，開檔時重做一遍。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Cut {
    Plane { origin: P3, normal: P3 },
    /// 沿著這一點所在的面切割。記位置而不記編號，幾何核心改版後仍找得到。
    Face { point: P3 },
    /// 在邊上加一個點。
    EdgePoint { point: P3 },
    /// 在面上從一點到另一點畫線，把面分開。
    FaceLine { from: P3, to: P3 },
}

#[derive(Default)]
pub struct Scene {
    pub parts: Vec<Part>,
    pub selection: Vec<Selection>,
    /// 原始 STEP 內容與切割步驟，合起來就是目前的模型。
    pub step: String,
    pub cuts: Vec<Cut>,
    undo: Vec<Vec<Part>>,
}

pub const PALETTE: [[u8; 3]; 6] =
    [[122, 162, 204], [143, 188, 143], [214, 170, 110], [178, 150, 200], [120, 190, 190], [208, 144, 144]];
/// 指定為殼元素的面。
const SHELL: [u8; 3] = [70, 185, 150];
const SELECTED: [u8; 3] = [255, 140, 40];
const EDGE: [u8; 3] = [25, 28, 34];

impl Scene {
    /// 讀 STEP，回傳警告。失敗時模型維持原狀。
    pub fn load(&mut self, step: &str) -> Result<Vec<String>> {
        let read = read_step(step)?;
        let chord = 5e-4 * diagonal(&read.solids)?;
        let parts = read.solids.into_iter().map(|s| Part::new(s, chord)).collect::<Result<_>>()?;
        *self = Self { parts, step: step.into(), ..Self::default() };
        Ok(read.warnings)
    }

    /// 做一次切割，回傳有沒有切到東西。失敗時模型維持原狀。
    pub fn cut(&mut self, cut: Cut) -> Result<bool> {
        let parts = match cut {
            Cut::Plane { .. } | Cut::Face { .. } => self.split(cut)?,
            Cut::EdgePoint { point } => {
                self.check_edge_point(point)?;
                self.parts.clone()
            }
            Cut::FaceLine { from, to } => self.draw_line(from, to)?,
        };
        let faces = |parts: &[Part]| parts.iter().map(|p| p.solid.faces().len()).sum::<usize>();
        let changed = matches!(cut, Cut::EdgePoint { .. }) || faces(&parts) != faces(&self.parts);
        if changed {
            self.undo.push(std::mem::replace(&mut self.parts, parts));
            self.cuts.push(cut);
            self.selection.clear();
        }
        Ok(changed)
    }

    /// 切開所有實體。
    fn split(&self, cut: Cut) -> Result<Vec<Part>> {
        let cutter = match cut {
            Cut::Plane { origin, normal } => Cutter::Plane(CutPlane::new(origin, normal)?),
            Cut::Face { point } => {
                let (part, face) = self.face_at(point).ok_or(Error::Input("找不到切割用的面"))?;
                Cutter::Face(&self.parts[part].solid, face)
            }
            Cut::EdgePoint { .. } | Cut::FaceLine { .. } => return Ok(self.parts.clone()),
        };
        let chord = 5e-4 * diagonal(self.parts.iter().map(|p| &p.solid))?;
        let mut parts = Vec::new();
        for p in &self.parts {
            let pieces = p.solid.split(&cutter)?;
            if pieces.len() == 1 {
                parts.push(p.clone());
            } else {
                for s in pieces {
                    parts.push(Part::new(s, chord)?);
                }
            }
        }
        Ok(parts)
    }

    fn check_edge_point(&self, point: P3) -> Result<()> {
        let near = 100.0 * self.tolerance();
        if self.edge_at(point).is_none() {
            return Err(Error::Input("這一點不在邊上"));
        }
        if self.points().chain(self.parts.iter().flat_map(|p| p.solid.vertices().iter().copied())).any(|q| distance(q, point) < near) {
            return Err(Error::Input("這裡已經有點了"));
        }
        Ok(())
    }

    /// 在兩點都碰到的面上畫線。相鄰的塊貼在一起的面要一起畫，網格才接得起來。
    fn draw_line(&self, from: P3, to: P3) -> Result<Vec<Part>> {
        let tol = self.tolerance();
        if distance(from, to) < 100.0 * tol {
            return Err(Error::Input("兩點太近"));
        }
        let middle: P3 = std::array::from_fn(|i| 0.5 * (from[i] + to[i]));
        let chord = 5e-4 * self.diagonal();
        let (mut found, mut parts) = (false, self.parts.clone());
        for part in &mut parts {
            for f in 0..part.solid.faces().len() {
                let s = &part.solid;
                if ![from, to].iter().all(|&p| s.face_contains(f, p, 10.0 * tol)) {
                    continue;
                }
                let on = s.project(f, &[middle])[0];
                if !s.face_contains(f, on, 10.0 * tol) || (0..s.edges().len()).any(|e| s.edge_distance(e, on).is_some_and(|d| d < 10.0 * tol)) {
                    continue;
                }
                // 曲面上，弦的中點到曲面的方向就是法線；線本身在曲面上時才查網格。
                let lift: P3 = std::array::from_fn(|i| on[i] - middle[i]);
                let normal = s.plane_normal(f).unwrap_or_else(|| {
                    if distance(on, middle) > 100.0 * tol { lift } else { part.mesh.face_normal(f as u32, on) }
                });
                let plane = CutPlane::through(from, to, std::array::from_fn(|i| from[i] + normal[i]))?;
                *part = Part::new(s.split_face(f, plane)?, chord)?;
                found = true;
                // 兩點之間在同一塊上只會有一個面；編號也已經改變。
                break;
            }
        }
        if found { Ok(parts) } else { Err(Error::Input("這兩點之間沒有可以畫線的面：兩點要在同一個面的邊界上，而且線不能沿著原有的邊")) }
    }

    /// 使用者加在邊上的點。
    pub fn points(&self) -> impl Iterator<Item = P3> + '_ {
        self.cuts.iter().filter_map(|c| if let Cut::EdgePoint { point } = c { Some(*point) } else { None })
    }

    fn tolerance(&self) -> f64 {
        1e-6 * self.diagonal().max(1.0)
    }

    /// 這一點所在的面。
    pub fn face_at(&self, point: P3) -> Option<FaceId> {
        let tol = self.tolerance();
        self.parts.iter().enumerate()
            .find_map(|(i, p)| (0..p.solid.faces().len()).find(|&f| p.solid.face_contains(f, point, tol)).map(|f| (i, f)))
    }

    /// 這一點所在的邊。
    pub fn edge_at(&self, point: P3) -> Option<(usize, usize)> {
        let tol = 10.0 * self.tolerance();
        self.parts.iter().enumerate().find_map(|(i, p)| {
            (0..p.solid.edges().len()).find(|&e| p.solid.edge_distance(e, point).is_some_and(|d| d <= tol)).map(|e| (i, e))
        })
    }

    /// 從面內部的一點垂直往實體內走，到對面的距離。
    pub fn thickness_at(&self, id: FaceId) -> Option<f64> {
        let mesh = &self.parts[id.0].mesh;
        let from = self.point_on(id)?;
        let inward = mesh.face_normal(id.1 as u32, from).map(|c| -c);
        // 起點往內移一點，才不會打到自己。
        let gap = 1e-6 * self.diagonal();
        let origin = std::array::from_fn(|i| from[i] + gap * inward[i]);
        mesh.pick(&Ray { origin, direction: inward }).map(|h| h.t + gap)
    }

    /// 面內部的一點。
    pub fn point_on(&self, (part, face): FaceId) -> Option<P3> {
        let p = &self.parts[part];
        p.solid.face_samples(&p.mesh, face, 1).first().copied()
    }

    /// 切割或復原之後，原本的面（以內部一點加上所屬的舊實體表示）現在是哪些面。
    /// 一個面可能被切成幾塊，也可能由幾塊合回一塊。
    pub fn successors(&self, old: &[Part], (part, face): FaceId) -> Vec<FaceId> {
        let tol = self.tolerance();
        let before = &old[part].solid;
        let inside = before.face_samples(&old[part].mesh, face, 1);
        self.parts.iter().enumerate().flat_map(|(i, p)| (0..p.solid.faces().len()).map(move |f| (i, f)))
            .filter(|&(i, f)| {
                let now = &self.parts[i];
                now.solid.faces()[f].kind == before.faces()[face].kind
                    && (inside.iter().any(|&q| now.solid.face_contains(f, q, tol))
                        || now.solid.face_samples(&now.mesh, f, 1).iter().any(|&q| before.face_contains(face, q, tol)))
            }).collect()
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn undo(&mut self) {
        if let Some(parts) = self.undo.pop() {
            self.parts = parts;
            self.cuts.pop();
            self.selection.clear();
        }
    }

    pub fn bounds(&self) -> Option<[P3; 2]> {
        merged_bounds(self.parts.iter().map(|p| &p.solid)).ok().flatten()
    }

    pub fn diagonal(&self) -> f64 {
        self.bounds().map_or(1.0, |[lo, hi]| distance(lo, hi))
    }

    /// 選射線打到的面。`add` 時保留原本的選取，再點一次則取消。
    pub fn pick(&mut self, ray: &Ray, add: bool) {
        let hit = self.parts.iter().enumerate()
            .filter_map(|(i, p)| p.mesh.pick(ray).map(|h| (i, h)))
            .min_by(|a, b| a.1.t.total_cmp(&b.1.t))
            .map(|(part, h)| Selection {
                id: (part, h.face as usize),
                point: h.point,
                normal: self.parts[part].mesh.face_normal(h.face, h.point),
            });
        if !add {
            self.selection.clear();
        }
        if let Some(hit) = hit {
            match self.selection.iter().position(|s| s.id == hit.id) {
                Some(i) => { self.selection.remove(i); }
                None => self.selection.push(hit),
            }
        }
    }

    /// 只選了一個可以延伸的面（平面、圓柱面、圓錐面）時，沿它切割。
    pub fn cut_along_selection(&self) -> Option<Cut> {
        let [s] = self.selection[..] else { return None };
        match self.face_kind(s.id) {
            FaceKind::Plane => Some(Cut::Plane { origin: s.point, normal: s.normal }),
            FaceKind::Cylinder | FaceKind::Cone => self.point_on(s.id).map(|point| Cut::Face { point }),
            _ => None,
        }
    }

    pub fn face_kind(&self, (part, face): FaceId) -> FaceKind {
        self.parts[part].solid.faces()[face].kind
    }

    /// `shells` 是要標示出來的殼面。
    pub fn drawing(&self, shells: &[FaceId]) -> Drawing {
        let mut d = Drawing::default();
        for (i, part) in self.parts.iter().enumerate() {
            let m = &part.mesh;
            for (tri, &face) in m.triangles.iter().zip(&m.tri_face) {
                let id = (i, face as usize);
                let color = if self.selection.iter().any(|s| s.id == id) {
                    SELECTED
                } else if shells.contains(&id) {
                    SHELL
                } else {
                    PALETTE[i % PALETTE.len()]
                };
                d.surface.extend(tri.map(|v| Vertex::new(m.positions[v as usize], m.normals[v as usize], color)));
            }
            for line in &m.edges {
                d.lines.extend(line.windows(2).flat_map(|w| [w[0], w[1]]).map(|p| Vertex::new(p, [0.0; 3], EDGE)));
            }
        }
        d
    }
}

impl Part {
    fn new(solid: Solid, chord: f64) -> Result<Self> {
        Ok(Self {
            mesh: Arc::new(solid.display_mesh(chord)?),
            volume: solid.volume()?,
            meshable: fem_mesh::check(&solid),
            lines: (0..solid.edges().len()).filter_map(|e| Some((e, solid.line_plane(e)?))).collect(),
            solid,
        })
    }
}

fn merged_bounds<'a>(solids: impl IntoIterator<Item = &'a Solid>) -> Result<Option<[P3; 2]>> {
    let mut all: Option<[P3; 2]> = None;
    for s in solids {
        let [lo, hi] = s.bounds()?;
        all = Some(all.map_or([lo, hi], |[l, h]| {
            [std::array::from_fn(|i| l[i].min(lo[i])), std::array::from_fn(|i| h[i].max(hi[i]))]
        }));
    }
    Ok(all)
}

fn diagonal<'a>(solids: impl IntoIterator<Item = &'a Solid>) -> Result<f64> {
    Ok(merged_bounds(solids)?.map_or(1.0, |[lo, hi]| distance(lo, hi)))
}
