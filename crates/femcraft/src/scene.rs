//! 目前的模型：一組實體、各自的顯示網格、選取的面，以及切割的復原紀錄。

use crate::{study::FaceId, viewport::{Drawing, Vertex}};
use fem_geom::{feature::{self, Anchor, Built, Feature, Support}, CutPlane, Cutter, Error, FaceKind, P3, Ray, Result, Solid, TriMesh, distance, read_step};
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
    /// 第幾個零件，切割後不變。
    pub body: usize,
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

impl Cut {
    /// 換掉步驟裡記住的位置。無限平面沒有對應的位置，維持不變。
    fn moved(self, to: impl Fn(P3) -> Option<P3>) -> Option<Self> {
        Some(match self {
            Self::Plane { .. } => self,
            Self::Face { point } => Self::Face { point: to(point)? },
            Self::EdgePoint { point } => Self::EdgePoint { point: to(point)? },
            Self::FaceLine { from, to: end } => Self::FaceLine { from: to(from)?, to: to(end)? },
        })
    }
}

/// 某個時候的模型，復原和比對前後的面都要用。
#[derive(Clone, Default)]
pub struct Snapshot {
    pub parts: Vec<Part>,
    cuts: Vec<Cut>,
    features: Vec<Feature>,
    built: Built,
}

/// 模型 = 匯入的 STEP，加上建模的特徵，再加上切割。
#[derive(Default)]
pub struct Scene {
    pub parts: Vec<Part>,
    pub selection: Vec<Selection>,
    /// 原始 STEP 內容；從零開始建模時是空的。
    pub step: String,
    imported: Vec<Solid>,
    features: Vec<Feature>,
    /// 做完特徵、還沒切割的零件。
    built: Built,
    pub cuts: Vec<Cut>,
    undo: Vec<Snapshot>,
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
        self.rebuild(step, Vec::new())
    }

    /// 從 STEP 與特徵重建模型，還沒有切割。`step` 是空的代表從零開始建模。
    pub fn rebuild(&mut self, step: &str, features: Vec<Feature>) -> Result<Vec<String>> {
        let (imported, warnings) = if step.is_empty() && !features.is_empty() {
            Default::default()
        } else {
            let read = read_step(step)?;
            (read.solids, read.warnings)
        };
        let built = feature::build(&imported, &features)?;
        *self = Self { parts: parts_of(&built)?, step: step.into(), imported, features, built, ..Self::default() };
        Ok(warnings)
    }

    pub fn features(&self) -> &[Feature] {
        &self.features
    }

    /// 換成新的特徵清單，重做之後的切割。回傳有幾個切割對不上新的形狀而拿掉。失敗時模型維持原狀。
    pub fn set_features(&mut self, features: Vec<Feature>) -> Result<usize> {
        let built = feature::build(&self.imported, &features)?;
        let parts = parts_of(&built)?;
        let old = self.snapshot();
        (self.parts, self.features, self.built) = (parts, features, built);
        self.cuts.clear();
        let depth = self.undo.len();
        for &cut in &old.cuts {
            if let Some(cut) = cut.moved(|p| old.built.follow(&self.built, p)) {
                // 對不上的切割直接跳過，不能讓整個修改失敗。
                let _ = self.cut(cut);
            }
        }
        let lost = old.cuts.len() - self.cuts.len();
        // 重做切割不算新的步驟，整個修改一次復原。
        self.undo.truncate(depth);
        self.undo.push(old);
        self.selection.clear();
        Ok(lost)
    }

    /// 做到第 `step` 個特徵之前的零件，修改那個特徵時用。
    pub fn before(&self, step: usize) -> Result<Built> {
        Ok(feature::build(&self.imported, &self.features[..step])?)
    }

    /// 做完全部特徵的零件。
    pub fn built(&self) -> &Built {
        &self.built
    }

    /// 零件的編號；建模時用它指定要加工哪個零件。
    pub fn body_id(&self, part: usize) -> usize {
        self.built.bodies[self.parts[part].body].0
    }

    pub fn snapshot(&self) -> Snapshot {
        Snapshot { parts: self.parts.clone(), cuts: self.cuts.clone(), features: self.features.clone(), built: self.built.clone() }
    }

    /// 只選了一個平面時，可以在上面畫草圖。
    pub fn support(&self) -> Option<Support> {
        let [s] = self.selection[..] else { return None };
        (self.face_kind(s.id) == FaceKind::Plane).then_some(())?;
        Some(Support::Face { at: self.built.anchor(self.point_on(s.id)?), normal: s.normal })
    }

    /// 邊的中點，以特徵的方式記住。
    pub fn edge_anchor(&self, (part, edge): (usize, usize)) -> Anchor {
        self.built.anchor(self.parts[part].solid.edge_points(edge, &[0.5])[0])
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
            self.undo.push(self.snapshot());
            self.parts = parts;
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
                    parts.push(Part::new(s, chord, p.body)?);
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
                *part = Part::new(s.split_face(f, plane)?, chord, part.body)?;
                found = true;
                // 兩點之間在同一塊上只會有一個面；編號也已經改變。
                break;
            }
        }
        if found { Ok(parts) } else { Err(Error::Input("這兩點之間沒有可以畫線的面：兩點要在同一個面的邊界上，而且線不能沿著原有的邊")) }
    }

    /// 每塊屬於哪個零件。
    pub fn bodies(&self) -> Vec<usize> {
        self.parts.iter().map(|p| p.body).collect()
    }

    /// 是不是有兩個以上的零件。
    pub fn is_assembly(&self) -> bool {
        self.parts.iter().any(|p| p.body != self.parts[0].body)
    }

    /// 上一步只是在邊上加點，形狀沒有變。
    pub fn last_was_a_point(&self) -> bool {
        matches!(self.cuts.last(), Some(Cut::EdgePoint { .. })) && self.undo.last().is_some_and(|u| u.features == self.features)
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
    #[cfg(test)]
    pub fn successors(&self, old: &[Part], id: FaceId) -> Vec<FaceId> {
        self.matching(old, id, Some, Some)
    }

    /// 和 `successors` 相同，但特徵的尺寸也可能改過，面會移到別的位置。
    pub fn followers(&self, old: &Snapshot, id: FaceId) -> Vec<FaceId> {
        if old.features == self.features {
            return self.matching(&old.parts, id, Some, Some);
        }
        self.matching(&old.parts, id, |p| old.built.follow(&self.built, p), |p| self.built.follow(&old.built, p))
    }

    /// `forward` 把舊模型上的點換到新模型，`back` 相反。
    fn matching(&self, old: &[Part], (part, face): FaceId, forward: impl Fn(P3) -> Option<P3>, back: impl Fn(P3) -> Option<P3>) -> Vec<FaceId> {
        let tol = self.tolerance();
        let before = &old[part].solid;
        let inside: Vec<P3> = before.face_samples(&old[part].mesh, face, 1).into_iter().filter_map(forward).collect();
        self.parts.iter().enumerate().flat_map(|(i, p)| (0..p.solid.faces().len()).map(move |f| (i, f)))
            .filter(|&(i, f)| {
                let now = &self.parts[i];
                now.solid.faces()[f].kind == before.faces()[face].kind
                    && (inside.iter().any(|&q| now.solid.face_contains(f, q, tol))
                        || now.solid.face_samples(&now.mesh, f, 1).into_iter().filter_map(&back).any(|q| before.face_contains(face, q, tol)))
            }).collect()
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn undo(&mut self) {
        if let Some(old) = self.undo.pop() {
            (self.parts, self.cuts, self.features, self.built) = (old.parts, old.cuts, old.features, old.built);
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

    /// 改選這些面。
    pub fn select(&mut self, faces: &[FaceId]) {
        self.selection = faces.iter().filter_map(|&id| {
            let point = self.point_on(id)?;
            Some(Selection { id, point, normal: self.parts[id.0].mesh.face_normal(id.1 as u32, point) })
        }).collect();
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
    fn new(solid: Solid, chord: f64, body: usize) -> Result<Self> {
        Ok(Self {
            mesh: Arc::new(solid.display_mesh(chord)?),
            volume: solid.volume()?,
            meshable: fem_mesh::check(&solid),
            lines: (0..solid.edges().len()).filter_map(|e| Some((e, solid.line_plane(e)?))).collect(),
            solid,
            body,
        })
    }
}

/// 每個零件一塊。
fn parts_of(built: &Built) -> Result<Vec<Part>> {
    let chord = 5e-4 * diagonal(built.bodies.iter().map(|b| &b.1))?;
    built.bodies.iter().enumerate().map(|(body, (_, s))| Part::new(s.clone(), chord, body)).collect()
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{BEAM, SHAFT, face, scene};
    use fem_geom::{feature::{Action, Extent, Kind}, sketch::Sketch};

    #[test]
    fn bodies_survive_cuts_and_undo() {
        let mut s = scene(crate::testing::BLOCKS);
        assert_eq!(s.bodies(), [0, 1]);
        assert!(s.cut(x(30.0)).unwrap());
        assert_eq!(s.bodies(), [0, 0, 1, 1]);
        assert!(s.cut(Cut::FaceLine { from: [0.0, 10.0, 20.0], to: [30.0, 10.0, 20.0] }).unwrap());
        assert_eq!(s.bodies(), [0, 0, 1, 1]);
        s.undo();
        s.undo();
        assert_eq!(s.bodies(), [0, 1]);
    }

    #[test]
    fn is_assembly_counts_imported_solids_not_pieces() {
        let mut s = scene(BEAM);
        s.cut(x(30.0)).unwrap();
        assert!(!s.is_assembly() && scene(crate::testing::BLOCKS).is_assembly() && !Scene::default().is_assembly());
    }

    const TOP: P3 = [50.0, 10.0, 10.0];
    const DOWN: P3 = [0.0, 0.0, -1.0];

    fn x(at: f64) -> Cut {
        Cut::Plane { origin: [at, 0.0, 0.0], normal: [1.0, 0.0, 0.0] }
    }

    fn close(got: P3, want: P3) {
        assert!(distance(got, want) < 1e-6, "得到 {got:?}，應為 {want:?}");
    }

    #[test]
    fn select_replaces_the_selection() {
        let mut s = scene(BEAM);
        s.pick(&Ray { origin: [50.0, 10.0, -99.0], direction: [0.0, 0.0, 1.0] }, false);
        let top = face(&s, TOP);
        s.select(&[top]);
        assert_eq!(s.selection.iter().map(|x| x.id).collect::<Vec<_>>(), [top]);
        close(s.selection[0].normal, [0.0, 0.0, 1.0]);
        assert!(s.cut_along_selection().is_some(), "和用滑鼠選的一樣可以拿來切割");
        s.select(&[]);
        assert!(s.selection.is_empty());
    }

    #[test]
    fn load_replaces_the_model_only_on_success() {
        let mut s = scene(BEAM);
        s.cut(x(30.0)).unwrap();
        assert!(s.load("壞掉").is_err());
        assert_eq!((s.parts.len(), s.cuts.len()), (2, 1), "失敗時維持原狀");
        assert!(s.load(SHAFT).unwrap().is_empty());
        assert_eq!((s.parts.len(), s.cuts.len(), s.can_undo()), (1, 0, false));
        assert_eq!(s.step, SHAFT);
    }

    #[test]
    fn cut_records_only_what_changed() {
        let mut s = scene(BEAM);
        s.pick(&Ray { origin: [50.0, 10.0, 99.0], direction: DOWN }, false);
        assert!(!s.cut(x(500.0)).unwrap());
        assert_eq!((s.cuts.len(), s.selection.len()), (0, 1));
        assert!(s.cut(x(30.0)).unwrap());
        assert_eq!((s.parts.len(), s.cuts.len(), s.selection.len()), (2, 1, 0));
        assert!(s.cut(Cut::Plane { origin: [0.0; 3], normal: [0.0; 3] }).is_err());
        assert_eq!(s.cuts.len(), 1);
    }

    #[test]
    fn split_cuts_every_part() {
        let mut s = scene(BEAM);
        s.cut(x(30.0)).unwrap();
        let parts = s.split(Cut::Plane { origin: [0.0, 5.0, 0.0], normal: [0.0, 1.0, 0.0] }).unwrap();
        assert_eq!((parts.len(), s.parts.len()), (4, 2));
        // 只碰到其中一塊時，另一塊不動。
        assert_eq!(s.split(x(60.0)).unwrap().len(), 3);
        assert!(s.split(Cut::Face { point: [1.0, 1.0, 1.0] }).is_err(), "不在面上");
        assert_eq!(s.split(Cut::EdgePoint { point: TOP }).unwrap().len(), 2, "不是切體的步驟");
    }

    #[test]
    fn check_edge_point_wants_a_new_point_on_an_edge() {
        let mut s = scene(BEAM);
        assert!(s.check_edge_point([40.0, 0.0, 0.0]).is_ok());
        assert!(s.check_edge_point(TOP).is_err());
        assert!(s.check_edge_point([0.0; 3]).is_err(), "已經是頂點");
        s.cut(Cut::EdgePoint { point: [40.0, 0.0, 0.0] }).unwrap();
        assert!(s.check_edge_point([40.0, 0.0, 0.0]).is_err());
    }

    #[test]
    fn draw_line_marks_one_face() {
        let s = scene(BEAM);
        let (from, to) = ([30.0, 0.0, 10.0], [60.0, 20.0, 10.0]);
        let parts = s.draw_line(from, to).unwrap();
        assert_eq!((parts.len(), parts[0].solid.faces().len(), parts[0].lines.len()), (1, 7, 1));
        assert!(s.draw_line(from, from).is_err(), "太近");
        assert!(s.draw_line(from, [60.0, 0.0, 10.0]).is_err(), "沿著原有的邊");
        assert!(s.draw_line(from, [60.0, 20.0, 0.0]).is_err(), "不在同一個面上");
    }

    /// 曲面上沒有平面法線，要由弦或顯示網格決定線的方向。
    #[test]
    fn draw_line_works_on_a_cylinder() {
        let mut s = scene(SHAFT);
        s.cut(x(0.0)).unwrap();
        s.cut(Cut::Plane { origin: [0.0; 3], normal: [0.0, 1.0, 0.0] }).unwrap();
        // 上緣到下緣的直線，以及兩側之間的弧。
        let c = 20.0 * 0.5f64.sqrt();
        for (from, to) in [([c, c, 0.0], [c, c, 60.0]), ([20.0, 0.0, 30.0], [0.0, 20.0, 30.0])] {
            let before: usize = s.parts.iter().map(|p| p.solid.faces().len()).sum();
            let after: usize = s.draw_line(from, to).unwrap().iter().map(|p| p.solid.faces().len()).sum();
            assert_eq!(after, before + 1, "{from:?}");
        }
    }

    #[test]
    fn points_are_the_edge_points_only() {
        let mut s = scene(BEAM);
        s.cut(x(30.0)).unwrap();
        s.cut(Cut::EdgePoint { point: [40.0, 0.0, 0.0] }).unwrap();
        assert_eq!(s.points().collect::<Vec<_>>(), [[40.0, 0.0, 0.0]]);
    }

    #[test]
    fn tolerance_and_diagonal_follow_the_size() {
        let s = scene(BEAM);
        let d = (100.0f64.powi(2) + 20.0f64.powi(2) + 10.0f64.powi(2)).sqrt();
        assert!((s.diagonal() - d).abs() < 1e-6 && (s.tolerance() - 1e-6 * d).abs() < 1e-12);
        assert_eq!((Scene::default().diagonal(), Scene::default().tolerance()), (1.0, 1e-6));
    }

    #[test]
    fn face_at_and_edge_at_find_by_position() {
        let mut s = scene(BEAM);
        s.cut(x(30.0)).unwrap();
        let (part, f) = face(&s, [80.0, 10.0, 10.0]);
        assert!(s.parts[part].solid.face_contains(f, [31.0, 1.0, 10.0], 1e-6));
        assert!(s.face_at([50.0, 10.0, 5.0]).is_none(), "在實體內部");
        let (part, e) = s.edge_at([80.0, 0.0, 0.0]).unwrap();
        assert!((s.parts[part].solid.edge_length(e) - 70.0).abs() < 1e-6);
        assert!(s.edge_at(TOP).is_none());
    }

    #[test]
    fn thickness_at_measures_to_the_other_side() {
        let s = scene(BEAM);
        for (at, want) in [(TOP, 10.0), ([50.0, 0.0, 5.0], 20.0), ([0.0, 10.0, 5.0], 100.0)] {
            assert!((s.thickness_at(face(&s, at)).unwrap() - want).abs() < 1e-6);
        }
    }

    #[test]
    fn point_on_lies_on_the_face() {
        let s = scene(BEAM);
        let id = face(&s, TOP);
        let p = s.point_on(id).unwrap();
        assert!(p[2] == 10.0 && s.face_at(p) == Some(id));
    }

    #[test]
    fn successors_leave_other_faces_alone() {
        let mut s = scene(BEAM);
        let old = s.parts.clone();
        let (top, left) = (face(&s, TOP), face(&s, [0.0, 10.0, 5.0]));
        s.cut(x(30.0)).unwrap();
        assert_eq!(s.successors(&old, top).len(), 2);
        assert_eq!(s.successors(&old, left), [face(&s, [0.0, 10.0, 5.0])]);
    }

    /// 60×40×10 的底板，從零開始建模。
    fn plate(height: f64) -> Feature {
        let mut sketch = Sketch::default();
        let q = sketch.add_point([60.0, 40.0]);
        sketch.add_rectangle(0, q);
        Feature { id: 0, name: "拉伸 1".into(), kind: Kind::Extrude { support: Support::Datum { axis: 2, offset: 0.0 }, sketch, extent: Extent::Blind(height), flip: false, action: Action::New(0) } }
    }

    fn built() -> Scene {
        let mut s = Scene::default();
        s.set_features(vec![plate(10.0)]).unwrap();
        s
    }

    #[test]
    fn features_build_a_model_from_nothing() {
        let mut s = built();
        assert_eq!((s.parts.len(), s.features().len(), s.built().bodies.len(), s.body_id(0)), (1, 1, 1, 0));
        assert!((s.parts[0].volume - 24000.0).abs() < 1e-6);
        let text = s.set_features(vec![plate(0.0)]).unwrap_err().to_string();
        assert!(text.starts_with("「拉伸 1」做不出來") && s.parts.len() == 1, "失敗時維持原狀");
        s.undo();
        assert!(s.parts.is_empty() && s.features().is_empty());
    }

    /// 改高度之後，頂面仍是頂面，切割也要重做；高度減半後對不上的切割拿掉。
    #[test]
    fn set_features_carries_faces_and_cuts() {
        let mut s = built();
        s.cut(x(30.0)).unwrap();
        s.cut(Cut::EdgePoint { point: [15.0, 0.0, 10.0] }).unwrap();
        s.cut(Cut::Plane { origin: [0.0, 0.0, 8.0], normal: [0.0, 0.0, 1.0] }).unwrap();
        let old = s.snapshot();
        let top = face(&s, [15.0, 20.0, 10.0]);
        assert_eq!(s.set_features(vec![plate(5.0)]).unwrap(), 1);
        assert_eq!((s.parts.len(), s.points().collect::<Vec<_>>()), (2, vec![[15.0, 0.0, 5.0]]));
        assert_eq!(s.followers(&old, top), [face(&s, [15.0, 20.0, 5.0])]);
        s.undo();
        assert_eq!((s.parts.len(), s.cuts.len()), (4, 3), "整個修改一次復原");
    }

    #[test]
    fn rebuild_needs_a_step_or_features() {
        let mut s = Scene::default();
        assert!(s.rebuild("", Vec::new()).is_err());
        assert!(s.rebuild("", vec![plate(10.0)]).unwrap().is_empty() && s.parts.len() == 1 && !s.can_undo());
        s.rebuild(BEAM, vec![Feature { kind: Kind::Extrude { support: Support::Datum { axis: 2, offset: 50.0 }, sketch: plate(1.0).kind.sketch().unwrap().1.clone(), extent: Extent::Blind(1.0), flip: false, action: Action::New(1) }, ..plate(1.0) }]).unwrap();
        assert_eq!((s.parts.len(), s.body_id(1)), (2, 1));
    }

    #[test]
    fn before_stops_at_the_given_step() {
        let s = built();
        assert_eq!((s.before(0).unwrap().bodies.len(), s.before(1).unwrap().bodies.len()), (0, 1));
    }

    #[test]
    fn support_and_edge_anchor_remember_the_feature() {
        let mut s = built();
        assert!(s.support().is_none());
        s.select(&[face(&s, [30.0, 20.0, 10.0])]);
        assert!(matches!(s.support(), Some(Support::Face { at: Anchor::Cap { feature: 0, end: true, .. }, normal }) if normal == [0.0, 0.0, 1.0]));
        let edge = s.edge_at([60.0, 40.0, 5.0]).unwrap();
        assert!(matches!(s.edge_anchor(edge), Anchor::Side { feature: 0, depth, .. } if (depth - 0.5).abs() < 1e-9));
        let mut s = scene(SHAFT);
        s.select(&[face(&s, [12.0, 16.0, 30.0])]);
        assert!(s.support().is_none(), "圓柱面不能畫草圖");
    }

    #[test]
    fn moved_cuts_keep_planes() {
        let up = |p: P3| Some([p[0], p[1], p[2] + 1.0]);
        assert_eq!(x(3.0).moved(up), Some(x(3.0)));
        assert_eq!(Cut::Face { point: [0.0; 3] }.moved(up), Some(Cut::Face { point: [0.0, 0.0, 1.0] }));
        assert_eq!(Cut::EdgePoint { point: [0.0; 3] }.moved(up), Some(Cut::EdgePoint { point: [0.0, 0.0, 1.0] }));
        assert_eq!(Cut::FaceLine { from: [0.0; 3], to: [1.0; 3] }.moved(up), Some(Cut::FaceLine { from: [0.0, 0.0, 1.0], to: [1.0, 1.0, 2.0] }));
        assert_eq!(Cut::EdgePoint { point: [0.0; 3] }.moved(|_| None), None);
    }

    #[test]
    fn last_was_a_point_looks_at_the_last_step_only() {
        let mut s = built();
        s.cut(Cut::EdgePoint { point: [15.0, 0.0, 10.0] }).unwrap();
        assert!(s.last_was_a_point());
        s.set_features(vec![plate(5.0)]).unwrap();
        assert!(!s.last_was_a_point(), "最後一步是改尺寸");
        assert_eq!(parts_of(s.built()).unwrap().len(), 1);
    }

    #[test]
    fn undo_goes_back_one_step() {
        let mut s = scene(BEAM);
        assert!(!s.can_undo());
        s.undo();
        assert_eq!(s.parts.len(), 1, "沒有可以復原的也不能當掉");
        s.cut(x(30.0)).unwrap();
        s.cut(x(60.0)).unwrap();
        s.undo();
        assert_eq!((s.parts.len(), s.cuts.as_slice(), s.can_undo()), (2, [x(30.0)].as_slice(), true));
        s.undo();
        assert!(s.parts.len() == 1 && !s.can_undo());
    }

    #[test]
    fn bounds_cover_all_parts() {
        let mut s = scene(BEAM);
        s.cut(x(30.0)).unwrap();
        let [lo, hi] = s.bounds().unwrap();
        close(lo, [0.0; 3]);
        close(hi, [100.0, 20.0, 10.0]);
        assert!(Scene::default().bounds().is_none());
    }

    #[test]
    fn pick_selects_toggles_and_clears() {
        let mut s = scene(BEAM);
        let down = Ray { origin: [50.0, 10.0, 99.0], direction: DOWN };
        let side = Ray { origin: [50.0, -9.0, 5.0], direction: [0.0, 1.0, 0.0] };
        s.pick(&down, false);
        assert_eq!(s.selection.len(), 1);
        assert_eq!((s.selection[0].id, s.selection[0].normal), (face(&s, TOP), [0.0, 0.0, 1.0]));
        close(s.selection[0].point, TOP);
        s.pick(&side, true);
        assert_eq!(s.selection.len(), 2);
        s.pick(&down, true);
        assert_eq!(s.selection.iter().map(|s| s.id).collect::<Vec<_>>(), [face(&s, [50.0, 0.0, 5.0])]);
        s.pick(&Ray { origin: [500.0, 0.0, 99.0], direction: DOWN }, false);
        assert!(s.selection.is_empty(), "點空白處取消選取");
    }

    #[test]
    fn cut_along_selection_needs_one_extendable_face() {
        let mut s = scene(SHAFT);
        assert_eq!(s.cut_along_selection(), None);
        s.pick(&Ray { origin: [15.0, 3.0, 99.0], direction: DOWN }, false);
        let Some(Cut::Plane { origin, normal }) = s.cut_along_selection() else { panic!("階梯面是平面") };
        close(origin, [15.0, 3.0, 60.0]);
        close(normal, [0.0, 0.0, 1.0]);
        s.pick(&Ray { origin: [99.0, 0.0, 90.0], direction: [-1.0, 0.0, 0.0] }, false);
        assert!(matches!(s.cut_along_selection(), Some(Cut::Face { point }) if (point[0].hypot(point[1]) - 12.0).abs() < 1e-6));
        s.pick(&Ray { origin: [15.0, 3.0, 99.0], direction: DOWN }, true);
        assert_eq!(s.cut_along_selection(), None, "選了兩個面");
    }

    #[test]
    fn face_kind_of_planes_and_cylinders() {
        let s = scene(SHAFT);
        assert_eq!(s.face_kind(face(&s, [1.0, 1.0, 0.0])), FaceKind::Plane);
        assert_eq!(s.face_kind(face(&s, [12.0, 16.0, 30.0])), FaceKind::Cylinder);
    }

    #[test]
    fn drawing_colours_selected_and_shell_faces() {
        let mut s = scene(BEAM);
        s.pick(&Ray { origin: [50.0, 10.0, 99.0], direction: DOWN }, false);
        let d = s.drawing(&[face(&s, TOP), face(&s, [50.0, 0.0, 5.0])]);
        assert_eq!((d.surface.len(), d.lines.len()), (12 * 3, 12 * 2));
        let count = |c: [u8; 3]| d.surface.iter().filter(|v| v.color[..3] == c).count();
        assert_eq!([SELECTED, SHELL, PALETTE[0]].map(count), [6, 6, 24], "選取的顏色優先");
    }

    #[test]
    fn part_new_collects_what_the_interface_needs() {
        let p = Part::new(Solid::block([0.0; 3], [2.0, 3.0, 4.0]).unwrap(), 0.1, 3).unwrap();
        assert_eq!(p.body, 3);
        assert!((p.volume - 24.0).abs() < 1e-6 && p.meshable.is_ok() && p.lines.is_empty());
        assert_eq!(p.mesh.edges.len(), 12);
        assert!(scene(SHAFT).parts[0].meshable.is_err());
    }

    #[test]
    fn merged_bounds_and_diagonal_of_several_solids() {
        let solids = [Solid::block([0.0; 3], [1.0; 3]).unwrap(), Solid::block([2.0, -1.0, 0.0], [3.0, 0.0, 6.0]).unwrap()];
        let [lo, hi] = merged_bounds(&solids).unwrap().unwrap();
        close(lo, [0.0, -1.0, 0.0]);
        close(hi, [3.0, 1.0, 6.0]);
        assert!((diagonal(&solids).unwrap() - 7.0).abs() < 1e-6);
        assert!(merged_bounds([]).unwrap().is_none());
        assert_eq!(diagonal([]).unwrap(), 1.0);
    }
}
