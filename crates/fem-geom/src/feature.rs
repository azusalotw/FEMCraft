//! 特徵：一步一步把零件做出來。每一步記錄做法而不是結果，改了前面的尺寸，後面會跟著重做。
//!
//! 後面的步驟常常要指到前面做出來的面或邊（例如在頂面上畫草圖、替某條邊倒圓角）。
//! 位置記成「在哪個特徵的哪條線上、多深」（`Anchor`），所以尺寸改了仍然找得到。

use crate::{Error, FaceKind, P3, Result, Solid, cross, distance, dot, k, kernel, sketch::{P2, Region, Sketch}, sub, v};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

/// 草圖所在的座標系，法線是 `x`×`y`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub origin: P3,
    pub x: P3,
    pub y: P3,
}

/// 某個特徵掃出來的一點，或固定的位置。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Anchor {
    /// 匯入的零件沒有特徵可以參考，只能記位置。
    Fixed(P3),
    /// 草圖線條掃出來的側面：線條上的比例與深度的比例，都是 0 到 1。
    Side { feature: usize, curve: usize, along: f64, depth: f64 },
    /// 起點或終點那一端的面，以及草圖座標。
    Cap { feature: usize, end: bool, at: P2 },
}

/// 草圖畫在哪裡。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Support {
    /// 垂直於 X、Y 或 Z 軸（0、1、2）的平面，以及在軸上的位置。
    Datum { axis: usize, offset: f64 },
    /// 零件上的平面。`normal` 朝外。
    Face { at: Anchor, normal: P3 },
}

/// 做出來的形狀要拿來做什麼。數字是零件的編號。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Action {
    New(usize),
    Join(usize),
    Cut(usize),
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Extent {
    /// 往一邊。
    Blind(f64),
    /// 總長度，兩邊各一半。
    Middle(f64),
    /// 往一邊穿過整個零件，只用在挖除。
    Through,
    ThroughBoth,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Axis {
    /// 草圖的水平軸與垂直軸。
    X,
    Y,
    /// 草圖裡的一條直線（`Drawn::id`）。
    Line(usize),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Kind {
    Extrude { support: Support, sketch: Sketch, extent: Extent, flip: bool, action: Action },
    /// `angle` 是度。
    Revolve { support: Support, sketch: Sketch, axis: Axis, angle: f64, flip: bool, action: Action },
    Fillet { edges: Vec<Anchor>, radius: f64 },
    Chamfer { edges: Vec<Anchor>, size: f64 },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Feature {
    pub id: usize,
    pub name: String,
    pub kind: Kind,
}

/// 哪一步做不出來。
#[derive(Debug, thiserror::Error)]
#[error("「{name}」做不出來：{error}")]
pub struct Failed {
    pub step: usize,
    pub name: String,
    pub error: Error,
}

/// 草圖掃過的範圍。
#[derive(Clone, Debug)]
struct Place {
    feature: usize,
    frame: Frame,
    sketch: Sketch,
    regions: Vec<Region>,
    sweep: Sweep,
}

#[derive(Clone, Copy, Debug)]
enum Sweep {
    /// 沿法線從 `from` 到 `to`，可以是負的。
    Straight { from: f64, to: f64 },
    /// 繞著通過 `at`、方向 `along`（單位向量）的軸轉 `angle` 弧度。輪廓在軸的左邊，起初往法線方向轉。
    Turn { at: P2, along: P2, angle: f64 },
}

/// 做到目前為止的零件，(編號, 實體)。
#[derive(Clone, Debug, Default)]
pub struct Built {
    pub bodies: Vec<(usize, Solid)>,
    places: Vec<Place>,
}

impl Frame {
    /// 通過 `point`、垂直於單位向量 `normal` 的平面。原點是世界原點的投影，所以平面移動時草圖不會亂跑。
    /// 立著的平面以 Z 為上，躺著的平面以 X 為右。
    pub fn facing(point: P3, normal: P3) -> Self {
        let unit = |p: P3| { let l = dot(p, p).sqrt(); p.map(|c| c / l) };
        let depth = dot(point, normal);
        let origin = normal.map(|c| c * depth);
        if normal[2].abs() < 0.9 {
            let y = unit(std::array::from_fn(|i| f64::from(i == 2) - normal[2] * normal[i]));
            Self { origin, x: cross(y, normal), y }
        } else {
            let x = unit(std::array::from_fn(|i| f64::from(i == 0) - normal[0] * normal[i]));
            Self { origin, x, y: cross(normal, x) }
        }
    }

    /// 垂直於某個軸的平面。法線分別是 +X、-Y、+Z，也就是右視、前視、上視看到的方向。
    pub fn datum(axis: usize, offset: f64) -> Self {
        let mut normal = [0.0; 3];
        normal[axis] = if axis == 1 { -1.0 } else { 1.0 };
        Self::facing(std::array::from_fn(|i| if i == axis { offset } else { 0.0 }), normal)
    }

    pub fn normal(&self) -> P3 {
        cross(self.x, self.y)
    }

    /// 草圖座標加上離平面的高度，換成世界座標。
    pub fn lift(&self, [u, w]: P2, height: f64) -> P3 {
        let n = self.normal();
        std::array::from_fn(|i| self.origin[i] + u * self.x[i] + w * self.y[i] + height * n[i])
    }

    /// 世界座標換成草圖座標與高度。
    pub fn flatten(&self, p: P3) -> (P2, f64) {
        let d = sub(p, self.origin);
        ([dot(d, self.x), dot(d, self.y)], dot(d, self.normal()))
    }

    fn to_kernel(self) -> k::api::Plane {
        k::api::Plane { origin: v(self.origin), x: v(self.x), y: v(self.y) }
    }
}

impl Action {
    pub fn body(self) -> usize {
        match self {
            Self::New(b) | Self::Join(b) | Self::Cut(b) => b,
        }
    }
}

impl Kind {
    pub fn action(&self) -> Option<Action> {
        match self {
            Self::Extrude { action, .. } | Self::Revolve { action, .. } => Some(*action),
            _ => None,
        }
    }

    pub fn sketch(&self) -> Option<(&Support, &Sketch)> {
        match self {
            Self::Extrude { support, sketch, .. } | Self::Revolve { support, sketch, .. } => Some((support, sketch)),
            _ => None,
        }
    }

    pub fn sketch_mut(&mut self) -> Option<&mut Sketch> {
        match self {
            Self::Extrude { sketch, .. } | Self::Revolve { sketch, .. } => Some(sketch),
            _ => None,
        }
    }
}

impl Support {
    /// 草圖的座標系。面不在了就說明原因。
    pub fn frame(&self, built: &Built) -> Result<Frame> {
        match *self {
            Self::Datum { axis, offset } => Ok(Frame::datum(axis, offset)),
            Self::Face { at, normal } => {
                let missing = Error::Input("找不到草圖所在的面");
                let Some(p) = built.point(at) else { return Err(missing) };
                let tol = built.tolerance();
                built.bodies.iter()
                    .find_map(|(_, s)| (0..s.faces().len()).find(|&f| s.faces()[f].kind == FaceKind::Plane && s.face_contains(f, p, tol)).and_then(|f| s.plane_normal(f)))
                    .map(|n| Frame::facing(p, if dot(n, normal) < 0.0 { n.map(|c| -c) } else { n }))
                    .ok_or(missing)
            }
        }
    }
}

impl Place {
    /// 掃過的長度比例是 `t` 的位置。
    fn at(&self, p: P2, t: f64) -> P3 {
        match self.sweep {
            Sweep::Straight { from, to } => self.frame.lift(p, from + t * (to - from)),
            Sweep::Turn { at, along, angle } => {
                let d = [p[0] - at[0], p[1] - at[1]];
                // 離軸的距離（左邊為正）與沿軸的位置。
                let (r, h) = (along[0] * d[1] - along[1] * d[0], along[0] * d[0] + along[1] * d[1]);
                let (sin, cos) = (t * angle).sin_cos();
                let left = [-along[1], along[0]];
                self.frame.lift(std::array::from_fn(|i| at[i] + h * along[i] + r * cos * left[i]), r * sin)
            }
        }
    }

    /// `at` 的反運算：草圖座標與掃過的比例。直線掃掠的比例可以超出 0 到 1。
    fn locate(&self, p: P3) -> (P2, f64) {
        let (q, w) = self.frame.flatten(p);
        match self.sweep {
            Sweep::Straight { from, to } => (q, (w - from) / (to - from)),
            Sweep::Turn { at, along, angle } => {
                let d = [q[0] - at[0], q[1] - at[1]];
                let (side, h) = (along[0] * d[1] - along[1] * d[0], along[0] * d[0] + along[1] * d[1]);
                let r = side.hypot(w);
                // 往負方向轉時，角度也從負的那邊算。
                let turned = (w.atan2(side) * angle.signum()).rem_euclid(TAU);
                // 起點的捨入誤差會變成幾乎一整圈。
                let turned = if TAU - turned < 1e-9 { 0.0 } else { turned };
                ([at[0] + h * along[0] - r * along[1], at[1] + h * along[1] + r * along[0]], turned / angle.abs())
            }
        }
    }

    fn anchor(&self, p: P3, tol: f64) -> Option<Anchor> {
        let (q, t) = self.locate(p);
        if distance(self.at(q, t.clamp(0.0, 1.0)), p) > tol {
            return None;
        }
        let t = t.clamp(0.0, 1.0);
        let side = (0..self.sketch.curves.len()).filter(|&c| !self.sketch.curves[c].guide)
            .map(|c| (c, self.sketch.nearest(c, q))).filter(|(_, (_, d))| *d <= tol)
            .min_by(|x, y| x.1.1.total_cmp(&y.1.1));
        if let Some((c, (along, _))) = side {
            return Some(Anchor::Side { feature: self.feature, curve: self.sketch.curves[c].id, along, depth: t });
        }
        let end = distance(self.at(q, 1.0), p) <= tol;
        ((end || distance(self.at(q, 0.0), p) <= tol) && self.regions.iter().any(|r| r.contains(q)))
            .then_some(Anchor::Cap { feature: self.feature, end, at: q })
    }

    /// 掃過範圍的外框線，預覽用。
    fn wires(&self) -> Vec<Vec<P3>> {
        let mut out = Vec::new();
        for c in (0..self.sketch.curves.len()).filter(|&c| !self.sketch.curves[c].guide) {
            let line = self.sketch.curve_samples(c);
            out.extend([0.0, 1.0].map(|t| line.iter().map(|&p| self.at(p, t)).collect()));
            let steps = if matches!(self.sweep, Sweep::Straight { .. }) { 1 } else { 48 };
            out.push((0..=steps).map(|i| self.at(line[0], f64::from(i) / f64::from(steps))).collect());
        }
        out
    }

    fn solids(&self) -> Result<Vec<k::Body>> {
        let regions: Vec<k::api::Region2> = self.regions.iter().map(|r| r.0.clone()).collect();
        match self.sweep {
            Sweep::Straight { from, to } => k::extrude(&self.frame.to_kernel(), &regions, from.min(to), from.max(to)).map_err(kernel),
            Sweep::Turn { at, along, angle } => {
                // 核心和這裡一樣，正的角度是往法線方向轉，和軸的方向無關。
                let vec = |p: P2| k::api::Vec2::new(p[0], p[1]);
                k::revolve(&self.frame.to_kernel(), &regions, vec(at), vec(along), angle).map_err(kernel)
            }
        }
    }
}

impl Built {
    fn size(&self) -> f64 {
        self.bodies.iter().filter_map(|(_, s)| s.bounds().ok()).map(|[lo, hi]| distance(lo, hi)).fold(1.0, f64::max)
    }

    fn tolerance(&self) -> f64 {
        1e-6 * self.size()
    }

    fn body(&self, id: usize) -> Result<usize> {
        self.bodies.iter().position(|b| b.0 == id).ok_or(Error::Input("找不到要加工的零件"))
    }

    /// 記住這一點是哪個特徵做出來的。後做的優先，因為它會蓋掉前面的。
    pub fn anchor(&self, p: P3) -> Anchor {
        let tol = 10.0 * self.tolerance();
        self.places.iter().rev().find_map(|x| x.anchor(p, tol)).unwrap_or(Anchor::Fixed(p))
    }

    /// 記住的點現在在哪裡。特徵或線條不在了就沒有。
    pub fn point(&self, at: Anchor) -> Option<P3> {
        let place = |id: usize| self.places.iter().find(|p| p.feature == id);
        match at {
            Anchor::Fixed(p) => Some(p),
            Anchor::Side { feature, curve, along, depth } => {
                let p = place(feature)?;
                Some(p.at(p.sketch.curve_point(p.sketch.position(curve)?, along), depth))
            }
            Anchor::Cap { feature, end, at } => Some(place(feature)?.at(at, f64::from(end))),
        }
    }

    /// 尺寸改過之後，原本的點 `p` 移到哪裡。
    pub fn follow(&self, new: &Built, p: P3) -> Option<P3> {
        new.point(self.anchor(p))
    }

    /// 這個特徵會掃過的範圍，畫成線條。
    pub fn preview(&self, kind: &Kind) -> Result<Vec<Vec<P3>>> {
        Ok(self.place(0, kind)?.map_or_else(Vec::new, |p| p.wires()))
    }

    fn place(&self, feature: usize, kind: &Kind) -> Result<Option<Place>> {
        let Some((support, sketch)) = kind.sketch() else { return Ok(None) };
        let frame = support.frame(self)?;
        let regions = sketch.regions()?;
        if regions.is_empty() {
            return Err(Error::Input("草圖裡沒有封閉的輪廓"));
        }
        let sweep = match *kind {
            Kind::Extrude { extent, flip, action, .. } => self.straight(&frame, extent, flip, action)?,
            Kind::Revolve { axis, angle, flip, .. } => turn(sketch, &regions, axis, angle, flip)?,
            _ => return Ok(None),
        };
        Ok(Some(Place { feature, frame, sketch: sketch.clone(), regions, sweep }))
    }

    /// 加料預設往面的外側，挖除預設往裡面。
    fn straight(&self, frame: &Frame, extent: Extent, flip: bool, action: Action) -> Result<Sweep> {
        let cut = matches!(action, Action::Cut(_));
        let sign = if flip != cut { -1.0 } else { 1.0 };
        let through = || -> Result<[f64; 2]> {
            if !cut {
                return Err(Error::Input("只有挖除可以選貫穿"));
            }
            let [lo, hi] = self.bodies[self.body(action.body())?].1.bounds()?;
            let heights = (0..8).map(|c| frame.flatten(std::array::from_fn(|i| if c >> i & 1 == 0 { lo[i] } else { hi[i] })).1);
            let margin = 0.01 * distance(lo, hi);
            Ok(heights.fold([0.0, 0.0], |[l, h], x| [f64::min(l, x - margin), f64::max(h, x + margin)]))
        };
        let positive = |d: f64| if d.is_finite() && d > 0.0 { Ok(d) } else { Err(Error::Input("長度要大於 0")) };
        let (from, to) = match extent {
            Extent::Blind(d) => (0.0, sign * positive(d)?),
            Extent::Middle(d) => (-0.5 * positive(d)?, 0.5 * d),
            Extent::Through => (0.0, through()?[usize::from(sign > 0.0)]),
            Extent::ThroughBoth => through()?.into(),
        };
        if from == to {
            return Err(Error::Input("這個方向沒有材料可以挖，請換一邊"));
        }
        Ok(Sweep::Straight { from, to })
    }

    /// 做一步。
    fn apply(&mut self, feature: &Feature) -> Result<()> {
        match &feature.kind {
            Kind::Fillet { edges, radius } => self.blend(edges, *radius, k::fillet),
            Kind::Chamfer { edges, size } => self.blend(edges, *size, k::chamfer),
            kind => {
                let (Some(place), Some(action)) = (self.place(feature.id, kind)?, kind.action()) else { return Ok(()) };
                let tools = place.solids()?;
                self.combine(tools, action)?;
                self.places.push(place);
                Ok(())
            }
        }
    }

    fn combine(&mut self, tools: Vec<k::Body>, action: Action) -> Result<()> {
        let all: Vec<&k::Body> = tools.iter().collect();
        match action {
            Action::New(id) => {
                if self.bodies.iter().any(|b| b.0 == id) {
                    return Err(Error::Input("零件的編號重複了"));
                }
                let body = k::union_all(&all).map_err(kernel)?;
                self.bodies.push((id, one_piece(id, body, "輪廓分成好幾塊，一次只能做一個零件")?));
            }
            Action::Join(id) => {
                let i = self.body(id)?;
                let body = k::union_all(&[&[&self.bodies[i].1.body], &all[..]].concat()).map_err(kernel)?;
                self.bodies[i].1 = one_piece(id, body, "新的形狀沒有碰到零件")?;
            }
            Action::Cut(id) => {
                let i = self.body(id)?;
                let before = self.bodies[i].1.volume()?;
                let mut body = self.bodies[i].1.body.clone();
                for tool in &tools {
                    body = k::boolean(&body, tool, k::api::BoolOp::Cut).map_err(kernel)?.ok_or(Error::Input("整個零件都被挖掉了"))?;
                }
                let solid = one_piece(id, body, "挖除後零件會斷成好幾塊")?;
                if solid.volume()? > before * (1.0 - 1e-9) {
                    return Err(Error::Input("沒有挖到材料，請換一個方向或加大深度"));
                }
                self.bodies[i].1 = solid;
            }
        }
        Ok(())
    }

    /// 圓角或倒角。
    fn blend(&mut self, edges: &[Anchor], size: f64, make: fn(&k::Body, &[k::api::Vec3], f64) -> k::Result<k::Body>) -> Result<()> {
        if !(size.is_finite() && size > 0.0) {
            return Err(Error::Input("大小要大於 0"));
        }
        if edges.is_empty() {
            return Err(Error::Input("還沒選邊"));
        }
        let tol = 100.0 * self.tolerance();
        let mut chosen: Vec<Vec<usize>> = vec![Vec::new(); self.bodies.len()];
        for &e in edges {
            let p = self.point(e).ok_or(Error::Input("找不到要加工的邊"))?;
            let (body, edge) = self.bodies.iter().enumerate()
                .flat_map(|(b, (_, s))| (0..s.edges().len()).map(move |e| (b, e)))
                .filter_map(|(b, e)| Some((self.bodies[b].1.edge_distance(e, p)?, (b, e))))
                .filter(|x| x.0 <= tol).min_by(|x, y| x.0.total_cmp(&y.0))
                .ok_or(Error::Input("找不到要加工的邊"))?.1;
            // 被切割線分開的邊會選到好幾次。
            if !chosen[body].contains(&edge) {
                chosen[body].push(edge);
            }
        }
        for (i, edges) in chosen.into_iter().enumerate().filter(|c| !c.1.is_empty()) {
            let (id, solid) = &self.bodies[i];
            let at: Vec<_> = edges.iter().map(|&e| v(solid.edge_points(e, &[0.5])[0])).collect();
            let body = make(&solid.body, &at, size).map_err(|e| match e {
                k::KernelError::TooLarge(_) => Error::Input("太大了，旁邊的面放不下，請改小一點"),
                e => kernel(e),
            })?;
            self.bodies[i].1 = one_piece(*id, body, "加工後零件會斷成好幾塊")?;
        }
        Ok(())
    }
}

/// 旋轉的範圍。輪廓要整個在軸的同一側。
fn turn(sketch: &Sketch, regions: &[Region], axis: Axis, angle: f64, flip: bool) -> Result<Sweep> {
    if !(angle > 0.0 && angle <= 360.0) {
        return Err(Error::Input("旋轉角度要大於 0，最多 360 度"));
    }
    let (at, to) = match axis {
        Axis::X => ([0.0, 0.0], [1.0, 0.0]),
        Axis::Y => ([0.0, 0.0], [0.0, 1.0]),
        Axis::Line(id) => {
            let line = sketch.position(id).ok_or(Error::Input("找不到旋轉軸"))?;
            if sketch.radius(line).is_some() {
                return Err(Error::Input("旋轉軸要是直線"));
            }
            (sketch.curve_point(line, 0.0), sketch.curve_point(line, 1.0))
        }
    };
    let d = [to[0] - at[0], to[1] - at[1]];
    let len = d[0].hypot(d[1]);
    let along = d.map(|c| c / len);
    let sides = regions.iter().flat_map(|r| r.outlines().remove(0)).map(|p| along[0] * (p[1] - at[1]) - along[1] * (p[0] - at[0]));
    let [lo, hi] = sides.fold([0.0f64; 2], |[l, h], s| [l.min(s), h.max(s)]);
    let tol = 1e-6 * hi.max(-lo);
    if lo < -tol && hi > tol {
        return Err(Error::Input("輪廓跨過了旋轉軸，請全部畫在軸的同一側"));
    }
    let along = if hi > tol { along } else { along.map(|c| -c) };
    Ok(Sweep::Turn { at, along, angle: angle.to_radians() * if flip { -1.0 } else { 1.0 } })
}

/// 結果必須是一整塊。
fn one_piece(id: usize, body: k::Body, why: &'static str) -> Result<Solid> {
    if body.lumps().map_err(kernel)?.len() != 1 {
        return Err(Error::Input(why));
    }
    Solid::from_body(format!("part-{}", id + 1), body)
}

/// 從匯入的零件開始，依序做完每一步。匯入的零件編號是 0、1、2……
pub fn build(imported: &[Solid], features: &[Feature]) -> std::result::Result<Built, Failed> {
    let mut built = Built { bodies: imported.iter().cloned().enumerate().collect(), places: Vec::new() };
    for (step, f) in features.iter().enumerate() {
        built.apply(f).map_err(|error| Failed { step, name: f.name.clone(), error })?;
    }
    Ok(built)
}

impl Solid {
    /// 投影到草圖平面的邊，以及它是不是就在平面上。
    pub fn projected_edges(&self, frame: &Frame) -> Vec<(Vec<P2>, bool)> {
        let tol = self.bounds().map_or(1e-6, |[lo, hi]| 1e-6 * distance(lo, hi));
        (0..self.edges().len()).map(|e| {
            let n = if self.edges()[e].straight { 1 } else { 48 };
            let line: Vec<(P2, f64)> = (0..=n).filter_map(|i| self.edge_point(e, f64::from(i) / f64::from(n))).map(|p| frame.flatten(p)).collect();
            let on = line.iter().all(|x| x.1.abs() <= tol);
            (line.into_iter().map(|x| x.0).collect(), on)
        }).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::a;
    use crate::sketch::{Curve, ORIGIN, Rule};
    use std::f64::consts::PI;

    fn close(got: P3, want: P3) {
        assert!(distance(got, want) < 1e-6, "得到 {got:?}，應為 {want:?}");
    }

    /// 外接盒的中心。
    fn middle(s: &Solid) -> P3 {
        let [lo, hi] = s.bounds().unwrap();
        std::array::from_fn(|i| 0.5 * (lo[i] + hi[i]))
    }

    /// 左下角在 `at` 的長方形，兩邊有尺寸。
    fn rectangle(at: P2, w: f64, h: f64) -> Sketch {
        let mut s = Sketch::default();
        let p = if at == [0.0; 2] { ORIGIN } else { s.add_point(at) };
        let q = s.add_point([at[0] + w, at[1] + h]);
        let lines = s.add_rectangle(p, q);
        s.rules.extend([Rule::Length { line: lines[0], value: w }, Rule::Length { line: lines[1], value: h }]);
        s
    }

    fn circle(at: P2, radius: f64) -> Sketch {
        let mut s = Sketch::default();
        let center = s.add_point(at);
        s.add(Curve::Circle { center, radius });
        s
    }

    const FLOOR: Support = Support::Datum { axis: 2, offset: 0.0 };

    fn feature(id: usize, kind: Kind) -> Feature {
        Feature { id, name: format!("第 {} 步", id + 1), kind }
    }

    fn extrude(id: usize, support: Support, sketch: Sketch, extent: Extent, action: Action) -> Feature {
        feature(id, Kind::Extrude { support, sketch, extent, flip: false, action })
    }

    /// 60×40×10 的底板。
    fn plate() -> Feature {
        extrude(0, FLOOR, rectangle([0.0; 2], 60.0, 40.0), Extent::Blind(10.0), Action::New(0))
    }

    fn volume(b: &Built, i: usize) -> f64 {
        b.bodies[i].1.volume().unwrap()
    }

    fn top(b: &Built, p: P3) -> Support {
        Support::Face { at: b.anchor(p), normal: [0.0, 0.0, 1.0] }
    }

    fn why(features: &[Feature]) -> String {
        build(&[], features).unwrap_err().to_string()
    }

    #[test]
    fn frames_look_from_outside() {
        let f = Frame::datum(2, 5.0);
        assert_eq!((f.origin, f.x, f.y), ([0.0, 0.0, 5.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]));
        let f = Frame::datum(1, 5.0);
        assert_eq!((f.origin, f.x, f.y), ([0.0, 5.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]));
        assert_eq!(Frame::datum(0, 5.0).x, [0.0, 1.0, 0.0]);
        for n in [[0.0, 0.0, -1.0], [0.6, 0.0, 0.8], [0.0, 0.28, 0.96]] {
            let f = Frame::facing([1.0, 2.0, 3.0], n);
            close(f.normal(), n);
            assert!((dot(f.x, f.x) - 1.0).abs() < 1e-12 && dot(f.x, f.y).abs() < 1e-12);
            assert!(dot(sub([1.0, 2.0, 3.0], f.origin), n).abs() < 1e-12, "平面要通過這一點");
        }
    }

    #[test]
    fn lift_and_flatten_are_inverse() {
        let f = Frame::facing([1.0, 2.0, 3.0], [0.6, 0.0, 0.8]);
        let (q, h) = f.flatten(f.lift([4.0, -5.0], 6.0));
        assert!((q[0] - 4.0).abs() < 1e-12 && (q[1] + 5.0).abs() < 1e-12 && (h - 6.0).abs() < 1e-12);
        let kernel = f.to_kernel();
        assert_eq!((a(kernel.origin), a(kernel.x), a(kernel.y)), (f.origin, f.x, f.y));
    }

    #[test]
    fn kinds_expose_their_parts() {
        let mut p = plate();
        assert_eq!((p.kind.action(), p.kind.action().unwrap().body()), (Some(Action::New(0)), 0));
        assert_eq!(p.kind.sketch().unwrap().0, &FLOOR);
        p.kind.sketch_mut().unwrap().curves.clear();
        assert!(p.kind.sketch().unwrap().1.curves.is_empty());
        let mut f = Kind::Fillet { edges: vec![], radius: 1.0 };
        assert!(f.action().is_none() && f.sketch().is_none() && f.sketch_mut().is_none());
    }

    #[test]
    fn extrude_directions_and_extents() {
        let solid = |extent, flip| {
            let mut f = extrude(0, FLOOR, rectangle([0.0; 2], 6.0, 4.0), extent, Action::New(3));
            if let Kind::Extrude { flip: x, .. } = &mut f.kind { *x = flip; }
            let b = build(&[], &[f]).unwrap();
            assert_eq!(b.bodies[0].0, 3);
            (volume(&b, 0), middle(&b.bodies[0].1)[2])
        };
        for (extent, flip, z) in [(Extent::Blind(10.0), false, 5.0), (Extent::Blind(10.0), true, -5.0), (Extent::Middle(10.0), false, 0.0)] {
            let (v, middle) = solid(extent, flip);
            assert!((v - 240.0).abs() < 1e-6 && (middle - z).abs() < 1e-6);
        }
        for (bad, text) in [(Extent::Blind(0.0), "大於 0"), (Extent::Middle(-1.0), "大於 0"), (Extent::Through, "只有挖除")] {
            let mut p = plate();
            if let Kind::Extrude { extent, .. } = &mut p.kind { *extent = bad; }
            assert!(why(&[p]).contains(text));
        }
    }

    /// 頂面加一個圓柱，再挖一個貫穿的孔。
    #[test]
    fn join_and_cut_change_the_volume() {
        let base = build(&[], &[plate()]).unwrap();
        let on = top(&base, [30.0, 20.0, 10.0]);
        let mut steps = vec![plate(), extrude(1, on, circle([30.0, 20.0], 8.0), Extent::Blind(15.0), Action::Join(0))];
        let b = build(&[], &steps).unwrap();
        assert!((volume(&b, 0) - 24000.0 - 64.0 * PI * 15.0).abs() < 1e-3, "{}", volume(&b, 0));
        let on = top(&b, [30.0, 20.0, 25.0]);
        steps.push(extrude(2, on, circle([30.0, 20.0], 3.0), Extent::Through, Action::Cut(0)));
        let b = build(&[], &steps).unwrap();
        assert!((volume(&b, 0) - 24000.0 - 64.0 * PI * 15.0 + 9.0 * PI * 25.0).abs() < 1e-3);
        assert_eq!(b.bodies.len(), 1);
        // 從中間的平面往兩邊挖穿。
        let both = extrude(1, Support::Datum { axis: 2, offset: 5.0 }, circle([30.0, 20.0], 3.0), Extent::ThroughBoth, Action::Cut(0));
        assert!((volume(&build(&[], &[plate(), both]).unwrap(), 0) - 24000.0 + 90.0 * PI).abs() < 1e-3);
    }

    #[test]
    fn combine_explains_what_went_wrong() {
        let hole = |at: P2, r: f64, z: f64, extent, action| extrude(1, Support::Datum { axis: 2, offset: z }, circle(at, r), extent, action);
        for (step, text) in [
            (hole([100.0, 20.0], 3.0, 0.0, Extent::Blind(5.0), Action::Join(0)), "沒有碰到"),
            (hole([100.0, 20.0], 3.0, 10.0, Extent::Blind(5.0), Action::Cut(0)), "沒有挖到"),
            (hole([30.0, 20.0], 3.0, -5.0, Extent::Through, Action::Cut(0)), "請換一邊"),
            (hole([30.0, 20.0], 300.0, 10.0, Extent::Through, Action::Cut(0)), "都被挖掉"),
            (hole([30.0, 20.0], 3.0, 10.0, Extent::Blind(5.0), Action::Cut(7)), "找不到要加工的零件"),
            (hole([30.0, 20.0], 3.0, 10.0, Extent::Blind(5.0), Action::New(0)), "編號重複"),
            (extrude(1, FLOOR, rectangle([20.0, -5.0], 10.0, 50.0), Extent::ThroughBoth, Action::Cut(0)), "斷成"),
            (extrude(1, FLOOR, Sketch::default(), Extent::Blind(5.0), Action::New(1)), "沒有封閉"),
        ] {
            let text2 = why(&[plate(), step]);
            assert!(text2.starts_with("「第 2 步」做不出來") && text2.contains(text), "{text2}");
        }
        let mut two = circle([0.0, 0.0], 1.0);
        let center = two.add_point([9.0, 0.0]);
        two.add(Curve::Circle { center, radius: 1.0 });
        assert!(why(&[extrude(0, FLOOR, two, Extent::Blind(1.0), Action::New(0))]).contains("分成好幾塊"));
    }

    /// 立起來的長方形繞 Z 轉，半徑 5 到 8、高 10。
    fn ring(axis: Axis, angle: f64, flip: bool) -> Feature {
        feature(0, Kind::Revolve { support: Support::Datum { axis: 1, offset: 0.0 }, sketch: rectangle([5.0, 0.0], 3.0, 10.0), axis, angle, flip, action: Action::New(0) })
    }

    #[test]
    fn revolve_makes_rings_and_sectors() {
        let full = 39.0 * PI * 10.0;
        assert!((volume(&build(&[], &[ring(Axis::Y, 360.0, false)]).unwrap(), 0) - full).abs() < 1e-3);
        // 前視平面的法線是 -Y，所以先往 -Y 轉；反向就往 +Y。
        for (flip, side) in [(false, -1.0), (true, 1.0)] {
            let b = build(&[], &[ring(Axis::Y, 90.0, flip)]).unwrap();
            assert!((volume(&b, 0) - full / 4.0).abs() < 1e-3);
            let [lo, hi] = b.bodies[0].1.bounds().unwrap();
            assert!(if side < 0.0 { (lo[1] + 8.0).abs() < 1e-6 && hi[1].abs() < 1e-6 } else { lo[1].abs() < 1e-6 && (hi[1] - 8.0).abs() < 1e-6 }, "{lo:?} {hi:?}");
        }
    }

    #[test]
    fn turn_checks_the_axis() {
        let mut s = rectangle([-1.0, 0.0], 3.0, 10.0);
        let r = s.regions().unwrap();
        let text = |x: Result<Sweep>| x.unwrap_err().to_string();
        assert!(text(turn(&s, &r, Axis::Y, 90.0, false)).contains("跨過"));
        assert!(text(turn(&s, &r, Axis::X, 0.0, false)).contains("角度"));
        assert!(text(turn(&s, &r, Axis::Line(99), 90.0, false)).contains("找不到"));
        assert!(turn(&s, &r, Axis::X, 360.0, false).is_ok(), "貼著軸可以");
        let (a, b) = (s.add_point([-4.0, 0.0]), s.add_point([-4.0, 5.0]));
        let line = s.add(Curve::Line { a, b });
        s.curves[line].guide = true;
        let id = s.curves[line].id;
        let Sweep::Turn { at, along, .. } = turn(&s, &r, Axis::Line(id), 90.0, false).unwrap() else { panic!() };
        assert_eq!((at, along), ([-4.0, 0.0], [0.0, -1.0]), "輪廓要在軸的左邊");
        let round = s.add(Curve::Circle { center: a, radius: 1.0 });
        assert!(text(turn(&s, &r, Axis::Line(s.curves[round].id), 90.0, false)).contains("直線"));
    }

    /// 改底板的長寬高，孔、圓柱、圓角都要跟著走。
    #[test]
    fn later_steps_follow_edited_dimensions() {
        let base = build(&[], &[plate()]).unwrap();
        let mut steps = vec![plate(), extrude(1, top(&base, [30.0, 20.0, 10.0]), circle([30.0, 20.0], 8.0), Extent::Blind(5.0), Action::Join(0))];
        let b = build(&[], &steps).unwrap();
        steps.push(feature(2, Kind::Fillet { edges: vec![b.anchor([60.0, 40.0, 4.0])], radius: 5.0 }));
        steps.push(feature(3, Kind::Chamfer { edges: vec![b.anchor([22.0, 20.0, 15.0])], size: 1.0 }));
        assert!(steps[2..].iter().all(|f| matches!(&f.kind, Kind::Fillet { edges, .. } | Kind::Chamfer { edges, .. } if matches!(edges[0], Anchor::Side { .. }))));
        let before = build(&[], &steps).unwrap();
        let corner = (1.0 - PI / 4.0) * 25.0;
        // 倒角切掉的環：截面三角形的重心在半徑 8 - 1/3。
        let rim = 0.5 * 2.0 * PI * (8.0 - 1.0 / 3.0);
        assert!((volume(&before, 0) - (24000.0 + 320.0 * PI - corner * 10.0 - rim)).abs() < 1e-3, "{}", volume(&before, 0));
        if let Kind::Extrude { sketch, extent, .. } = &mut steps[0].kind {
            sketch.set_value(4, 90.0).unwrap();
            *extent = Extent::Blind(20.0);
        }
        let after = build(&[], &steps).unwrap();
        assert!((volume(&after, 0) - (90.0 * 40.0 * 20.0 + 320.0 * PI - corner * 20.0 - rim)).abs() < 1e-3);
        close(before.follow(&after, [60.0, 10.0, 5.0]).unwrap(), [90.0, 10.0, 10.0]);
        close(before.follow(&after, [5.0, 5.0, 10.0]).unwrap(), [5.0, 5.0, 20.0]);
        close(before.follow(&after, [30.0, 20.0, 15.0]).unwrap(), [30.0, 20.0, 25.0]);
    }

    #[test]
    fn anchors_describe_where_a_point_came_from() {
        let b = build(&[], &[plate()]).unwrap();
        assert_eq!(b.anchor([10.0, 10.0, 0.0]), Anchor::Cap { feature: 0, end: false, at: [10.0, 10.0] });
        assert_eq!(b.anchor([10.0, 10.0, 5.0]), Anchor::Fixed([10.0, 10.0, 5.0]), "在裡面");
        assert_eq!(b.anchor([10.0, 10.0, 90.0]), Anchor::Fixed([10.0, 10.0, 90.0]));
        for p in [[10.0, 10.0, 0.0], [60.0, 13.0, 2.0], [0.0, 0.0, 10.0]] {
            close(b.point(b.anchor(p)).unwrap(), p);
        }
        assert!(b.point(Anchor::Cap { feature: 9, end: true, at: [0.0; 2] }).is_none());
        assert!(b.point(Anchor::Side { feature: 0, curve: 9, along: 0.0, depth: 0.0 }).is_none());
    }

    #[test]
    fn places_of_a_turn_are_inverse_too() {
        for (angle, flip) in [(120.0, false), (270.0, true), (360.0, false)] {
            let b = build(&[], &[ring(Axis::Y, angle, flip)]).unwrap();
            let p = &b.places[0];
            for t in [0.0, 0.2, 0.7, 0.95] {
                let at = p.at([6.0, 4.0], t);
                assert!((at[0].hypot(at[1]) - 6.0).abs() < 1e-9 && (at[2] - 4.0).abs() < 1e-9);
                let (q, s) = p.locate(at);
                assert!((s - t).abs() < 1e-9 && (q[0] - 6.0).abs() < 1e-9 && (q[1] - 4.0).abs() < 1e-9, "{q:?} {s}");
            }
            let edge = p.at([8.0, 4.0], 0.3);
            assert!(matches!(p.anchor(edge, 1e-6), Some(Anchor::Side { .. })));
            close(b.point(b.anchor(edge)).unwrap(), edge);
        }
        let b = build(&[], &[ring(Axis::Y, 90.0, false)]).unwrap();
        assert!(matches!(b.anchor([0.0, -6.0, 5.0]), Anchor::Cap { end: true, .. }));
    }

    #[test]
    fn supports_follow_or_report_missing_faces() {
        let b = build(&[], &[plate()]).unwrap();
        assert_eq!(FLOOR.frame(&b).unwrap(), Frame::datum(2, 0.0));
        let side = Support::Face { at: b.anchor([60.0, 20.0, 5.0]), normal: [1.0, 0.0, 0.0] };
        let f = side.frame(&b).unwrap();
        close(f.normal(), [1.0, 0.0, 0.0]);
        close(f.origin, [60.0, 0.0, 0.0]);
        let gone = Support::Face { at: Anchor::Fixed([0.0, 0.0, 99.0]), normal: [0.0, 0.0, 1.0] };
        assert!(gone.frame(&b).unwrap_err().to_string().contains("找不到草圖所在的面"));
        let lost = Support::Face { at: Anchor::Cap { feature: 9, end: true, at: [0.0; 2] }, normal: [0.0, 0.0, 1.0] };
        assert!(lost.frame(&b).is_err());
    }

    #[test]
    fn blends_need_a_real_edge_and_a_fitting_size() {
        let step = |edges: Vec<Anchor>, radius| [plate(), feature(1, Kind::Fillet { edges, radius })];
        let b = build(&[], &[plate()]).unwrap();
        let edge = b.anchor([60.0, 40.0, 5.0]);
        assert!(why(&step(vec![], 1.0)).contains("還沒選邊"));
        assert!(why(&step(vec![edge], 0.0)).contains("大於 0"));
        assert!(why(&step(vec![Anchor::Fixed([30.0, 20.0, 10.0])], 1.0)).contains("找不到要加工的邊"));
        assert!(build(&[], &step(vec![edge], 500.0)).is_err());
        // 同一條邊選兩次只做一次。
        let twice = build(&[], &step(vec![edge, b.anchor([60.0, 40.0, 1.0])], 5.0)).unwrap();
        assert!((volume(&twice, 0) - 24000.0 + (1.0 - PI / 4.0) * 250.0).abs() < 1e-3);
    }

    #[test]
    fn imported_solids_can_be_worked_on() {
        let block = Solid::block([0.0; 3], [20.0, 20.0, 20.0]).unwrap();
        let start = build(&[block.clone()], &[]).unwrap();
        assert_eq!((start.bodies[0].0, start.anchor([20.0, 5.0, 5.0])), (0, Anchor::Fixed([20.0, 5.0, 5.0])));
        let hole = extrude(0, top(&start, [10.0, 10.0, 20.0]), circle([10.0, 10.0], 4.0), Extent::Through, Action::Cut(0));
        assert!((volume(&build(&[block], &[hole]).unwrap(), 0) - 8000.0 + 320.0 * PI).abs() < 1e-3);
    }

    #[test]
    fn preview_shows_both_ends() {
        let b = Built::default();
        let lines = b.preview(&plate().kind).unwrap();
        assert_eq!(lines.len(), 12);
        assert!(lines.iter().flatten().all(|p| p[2] == 0.0 || p[2] == 10.0));
        assert_eq!(b.preview(&ring(Axis::Y, 90.0, false).kind).unwrap()[2].len(), 49);
        assert!(b.preview(&Kind::Fillet { edges: vec![], radius: 1.0 }).unwrap().is_empty());
        assert!(b.preview(&extrude(0, FLOOR, Sketch::default(), Extent::Blind(1.0), Action::New(0)).kind).is_err());
    }

    #[test]
    fn tolerance_and_body_lookup() {
        let b = build(&[], &[plate()]).unwrap();
        assert!((b.size() - (3600.0f64 + 1600.0 + 100.0).sqrt()).abs() < 1e-6 && (b.tolerance() - 1e-6 * b.size()).abs() < 1e-15);
        assert_eq!((Built::default().size(), b.body(0).unwrap(), b.body(1).is_err()), (1.0, 0, true));
    }

    #[test]
    fn one_piece_refuses_two() {
        let block = |x: f64| k::box_solid(v([x, 0.0, 0.0]), v([x + 1.0, 1.0, 1.0])).unwrap();
        assert_eq!(one_piece(1, block(0.0), "兩塊").unwrap().name, "part-2");
        assert!(one_piece(1, k::union_all(&[&block(0.0), &block(5.0)]).unwrap(), "兩塊").is_err());
    }

    #[test]
    fn projected_edges_tell_which_lie_on_the_plane() {
        let s = Solid::block([0.0; 3], [20.0, 10.0, 5.0]).unwrap();
        let lines = s.projected_edges(&Frame::datum(2, 5.0));
        assert_eq!((lines.len(), lines.iter().filter(|l| l.1).count()), (12, 4));
        close(middle(&s), [10.0, 5.0, 2.5]);
    }

    #[test]
    fn features_survive_saving() {
        let steps = vec![plate(), ring(Axis::Line(2), 90.0, true), feature(2, Kind::Chamfer { edges: vec![Anchor::Fixed([1.0; 3])], size: 2.0 })];
        let text = serde_json::to_string(&steps).unwrap();
        assert_eq!(serde_json::from_str::<Vec<Feature>>(&text).unwrap(), steps);
    }
}
