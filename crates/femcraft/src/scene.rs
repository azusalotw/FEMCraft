//! 目前的模型：一組實體、各自的顯示網格、選取的面，以及切割的復原紀錄。

use crate::viewport::{Drawing, Vertex};
use fem_geom::{CutPlane, FaceKind, P3, Ray, Result, Solid, TriMesh};
use std::sync::Arc;

#[derive(Clone)]
pub struct Part {
    pub solid: Solid,
    pub mesh: Arc<TriMesh>,
    pub volume: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Selection {
    pub part: usize,
    pub face: u32,
    /// 點到的位置與該處的面法線。
    pub point: P3,
    pub normal: P3,
}

#[derive(Default)]
pub struct Scene {
    pub parts: Vec<Part>,
    pub selection: Option<Selection>,
    undo: Vec<Vec<Part>>,
    version: u64,
    drawing: Arc<Drawing>,
}

const PALETTE: [[u8; 3]; 6] =
    [[122, 162, 204], [143, 188, 143], [214, 170, 110], [178, 150, 200], [120, 190, 190], [208, 144, 144]];
const SELECTED: [u8; 3] = [255, 140, 40];
const EDGE: [u8; 3] = [25, 28, 34];

impl Scene {
    pub fn load(&mut self, solids: Vec<Solid>) -> Result<()> {
        let chord = 5e-4 * diagonal(&solids)?;
        self.parts = solids.into_iter().map(|s| Part::new(s, chord)).collect::<Result<_>>()?;
        self.undo.clear();
        self.changed();
        Ok(())
    }

    /// 用平面切開所有實體，回傳多出幾塊。失敗時模型維持原狀。
    pub fn cut(&mut self, plane: &CutPlane) -> Result<usize> {
        let chord = 5e-4 * diagonal(self.parts.iter().map(|p| &p.solid))?;
        let mut parts = Vec::new();
        for p in &self.parts {
            let pieces = p.solid.split(plane)?;
            if pieces.len() == 1 {
                parts.push(p.clone());
            } else {
                for s in pieces {
                    parts.push(Part::new(s, chord)?);
                }
            }
        }
        let added = parts.len() - self.parts.len();
        if added > 0 {
            self.undo.push(std::mem::replace(&mut self.parts, parts));
            self.changed();
        }
        Ok(added)
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    pub fn undo(&mut self) {
        if let Some(parts) = self.undo.pop() {
            self.parts = parts;
            self.changed();
        }
    }

    pub fn bounds(&self) -> Option<[P3; 2]> {
        merged_bounds(self.parts.iter().map(|p| &p.solid)).ok().flatten()
    }

    pub fn pick(&mut self, ray: &Ray) {
        let hit = self.parts.iter().enumerate()
            .filter_map(|(i, p)| p.mesh.pick(ray).map(|h| (i, h)))
            .min_by(|a, b| a.1.t.total_cmp(&b.1.t));
        self.selection = hit.map(|(part, h)| Selection {
            part,
            face: h.face,
            point: h.point,
            normal: self.parts[part].mesh.face_normal(h.face, h.point),
        });
        self.redraw();
    }

    /// 選到的是平面時，通過它的無限平面。
    pub fn selected_plane(&self) -> Option<CutPlane> {
        let s = self.selection?;
        let flat = self.parts[s.part].solid.faces().get(s.face as usize)?.kind == FaceKind::Plane;
        flat.then(|| CutPlane::new(s.point, s.normal).ok()).flatten()
    }

    pub fn drawing(&self) -> Arc<Drawing> {
        self.drawing.clone()
    }

    fn changed(&mut self) {
        self.selection = None;
        self.redraw();
    }

    fn redraw(&mut self) {
        self.version += 1;
        let mut d = Drawing { version: self.version, ..Default::default() };
        for (i, part) in self.parts.iter().enumerate() {
            let m = &part.mesh;
            for (tri, &face) in m.triangles.iter().zip(&m.tri_face) {
                let picked = self.selection.is_some_and(|s| s.part == i && s.face == face);
                let color = if picked { SELECTED } else { PALETTE[i % PALETTE.len()] };
                d.surface.extend(tri.map(|v| vertex(m.positions[v as usize], m.normals[v as usize], color)));
            }
            for line in &m.edges {
                d.lines.extend(line.windows(2).flat_map(|w| [vertex(w[0], [0.0; 3], EDGE), vertex(w[1], [0.0; 3], EDGE)]));
            }
        }
        self.drawing = Arc::new(d);
    }
}

impl Part {
    fn new(solid: Solid, chord: f64) -> Result<Self> {
        Ok(Self { mesh: Arc::new(solid.display_mesh(chord)?), volume: solid.volume()?, solid })
    }
}

fn vertex(p: P3, n: P3, [r, g, b]: [u8; 3]) -> Vertex {
    Vertex { position: p.map(|c| c as f32), normal: n.map(|c| c as f32), color: [r, g, b, 255] }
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
    Ok(merged_bounds(solids)?.map_or(1.0, |[lo, hi]| (0..3).map(|i| (hi[i] - lo[i]).powi(2)).sum::<f64>().sqrt()))
}
