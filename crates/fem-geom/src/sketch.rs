//! 平面草圖：點、線、圓、圓弧，加上限制條件與尺寸，以及找出封閉的輪廓。
//!
//! 限制條件的求解與輪廓搜尋由 SolidCraft 的草圖模組計算。這裡只用自己的型別，存檔格式才不受它改版影響。

use crate::{Error, Result, k};
use serde::{Deserialize, Serialize};
use solidcraft_sketch as s;
use std::f64::consts::TAU;

pub type P2 = [f64; 2];

/// 草圖原點的點編號。它固定在 (0, 0)，不能移動或刪除。
pub const ORIGIN: usize = 0;

/// 線條，數字是點的編號。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Curve {
    Line { a: usize, b: usize },
    Circle { center: usize, radius: f64 },
    /// 從 `a` 逆時針到 `b`。
    Arc { center: usize, a: usize, b: usize },
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Drawn {
    /// 刪掉其他線條也不會變的編號，後面的特徵用它認線條。
    pub id: usize,
    pub curve: Curve,
    /// 中心線：只用來對齊或當旋轉軸，不算輪廓。
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub guide: bool,
}

/// 限制條件與尺寸。`p`、`q` 是點，其他是線條的編號；長度是 mm，角度是度。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Rule {
    Horizontal { line: usize },
    Vertical { line: usize },
    Parallel { a: usize, b: usize },
    Perpendicular { a: usize, b: usize },
    Equal { a: usize, b: usize },
    Tangent { a: usize, b: usize },
    Concentric { a: usize, b: usize },
    Coincident { p: usize, q: usize },
    OnCurve { p: usize, curve: usize },
    Fix { p: usize },
    Length { line: usize, value: f64 },
    Distance { p: usize, q: usize, value: f64 },
    DistanceX { p: usize, q: usize, value: f64 },
    DistanceY { p: usize, q: usize, value: f64 },
    PointLine { p: usize, line: usize, value: f64 },
    Radius { curve: usize, value: f64 },
    Diameter { curve: usize, value: f64 },
    /// 兩條線的夾角。`flip` 表示其中一條要反過來看。
    Angle { a: usize, b: usize, value: f64, #[serde(default)] flip: bool },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Sketch {
    pub points: Vec<P2>,
    pub curves: Vec<Drawn>,
    pub rules: Vec<Rule>,
}

/// 還能怎麼動。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Freedom {
    /// 還要幾個條件，位置才會完全確定。
    pub left: usize,
    /// 每條線是否已經完全確定。
    pub settled: Vec<bool>,
}

/// 封閉的輪廓：外圈與裡面的洞。
#[derive(Clone, Debug)]
pub struct Region(pub(crate) k::api::Region2);

impl Default for Sketch {
    fn default() -> Self {
        Self { points: vec![[0.0; 2]], curves: Vec::new(), rules: Vec::new() }
    }
}

impl Rule {
    /// 尺寸的數值；不是尺寸就沒有。
    pub fn value(&self) -> Option<f64> {
        let mut copy = *self;
        copy.value_mut().map(|v| *v)
    }

    pub fn value_mut(&mut self) -> Option<&mut f64> {
        match self {
            Self::Length { value, .. } | Self::Distance { value, .. } | Self::DistanceX { value, .. } | Self::DistanceY { value, .. }
            | Self::PointLine { value, .. } | Self::Radius { value, .. } | Self::Diameter { value, .. } | Self::Angle { value, .. } => Some(value),
            _ => None,
        }
    }

    pub fn is_angle(&self) -> bool {
        matches!(self, Self::Angle { .. })
    }

    /// 用到的點與線條。
    pub fn uses(&self) -> (Vec<usize>, Vec<usize>) {
        match *self {
            Self::Horizontal { line } | Self::Vertical { line } | Self::Length { line, .. } => (vec![], vec![line]),
            Self::Parallel { a, b } | Self::Perpendicular { a, b } | Self::Equal { a, b } | Self::Tangent { a, b }
            | Self::Concentric { a, b } | Self::Angle { a, b, .. } => (vec![], vec![a, b]),
            Self::Coincident { p, q } | Self::Distance { p, q, .. } | Self::DistanceX { p, q, .. } | Self::DistanceY { p, q, .. } => (vec![p, q], vec![]),
            Self::OnCurve { p, curve } => (vec![p], vec![curve]),
            Self::PointLine { p, line, .. } => (vec![p], vec![line]),
            Self::Fix { p } => (vec![p], vec![]),
            Self::Radius { curve, .. } | Self::Diameter { curve, .. } => (vec![], vec![curve]),
        }
    }

    /// 換成新的編號；用到的東西不在了就沒有。
    fn renumber(self, point: impl Fn(usize) -> Option<usize>, curve: impl Fn(usize) -> Option<usize>) -> Option<Self> {
        Some(match self {
            Self::Horizontal { line } => Self::Horizontal { line: curve(line)? },
            Self::Vertical { line } => Self::Vertical { line: curve(line)? },
            Self::Parallel { a, b } => Self::Parallel { a: curve(a)?, b: curve(b)? },
            Self::Perpendicular { a, b } => Self::Perpendicular { a: curve(a)?, b: curve(b)? },
            Self::Equal { a, b } => Self::Equal { a: curve(a)?, b: curve(b)? },
            Self::Tangent { a, b } => Self::Tangent { a: curve(a)?, b: curve(b)? },
            Self::Concentric { a, b } => Self::Concentric { a: curve(a)?, b: curve(b)? },
            Self::Coincident { p, q } => Self::Coincident { p: point(p)?, q: point(q)? },
            Self::OnCurve { p, curve: c } => Self::OnCurve { p: point(p)?, curve: curve(c)? },
            Self::Fix { p } => Self::Fix { p: point(p)? },
            Self::Length { line, value } => Self::Length { line: curve(line)?, value },
            Self::Distance { p, q, value } => Self::Distance { p: point(p)?, q: point(q)?, value },
            Self::DistanceX { p, q, value } => Self::DistanceX { p: point(p)?, q: point(q)?, value },
            Self::DistanceY { p, q, value } => Self::DistanceY { p: point(p)?, q: point(q)?, value },
            Self::PointLine { p, line, value } => Self::PointLine { p: point(p)?, line: curve(line)?, value },
            Self::Radius { curve: c, value } => Self::Radius { curve: curve(c)?, value },
            Self::Diameter { curve: c, value } => Self::Diameter { curve: curve(c)?, value },
            Self::Angle { a, b, value, flip } => Self::Angle { a: curve(a)?, b: curve(b)?, value, flip },
        })
    }

    fn to_kernel(self) -> s::ConstraintKind {
        use s::ConstraintKind as K;
        match self {
            Self::Horizontal { line } => K::Horizontal { l: line },
            Self::Vertical { line } => K::Vertical { l: line },
            Self::Parallel { a, b } => K::Parallel { a, b },
            Self::Perpendicular { a, b } => K::Perpendicular { a, b },
            Self::Equal { a, b } => K::Equal { a, b },
            Self::Tangent { a, b } => K::Tangent { a, b },
            Self::Concentric { a, b } => K::Concentric { a, b },
            Self::Coincident { p, q } => K::Coincident { p, q },
            Self::OnCurve { p, curve } => K::PointOnCurve { p, c: curve },
            Self::Fix { p } => K::Fix { p },
            Self::Length { line, value } => K::Length { l: line, value },
            Self::Distance { p, q, value } => K::Distance { p, q, value },
            Self::DistanceX { p, q, value } => K::DistanceX { p, q, value },
            Self::DistanceY { p, q, value } => K::DistanceY { p, q, value },
            Self::PointLine { p, line, value } => K::PointLineDistance { p, l: line, value },
            Self::Radius { curve, value } => K::Radius { c: curve, value },
            Self::Diameter { curve, value } => K::Diameter { c: curve, value },
            Self::Angle { a, b, value, flip } => K::Angle { a, b, value: value.to_radians(), flip },
        }
    }
}

impl Curve {
    fn points(self) -> Vec<usize> {
        match self {
            Self::Line { a, b } => vec![a, b],
            Self::Circle { center, .. } => vec![center],
            Self::Arc { center, a, b } => vec![center, a, b],
        }
    }

    fn renumber(self, point: impl Fn(usize) -> usize) -> Self {
        match self {
            Self::Line { a, b } => Self::Line { a: point(a), b: point(b) },
            Self::Circle { center, radius } => Self::Circle { center: point(center), radius },
            Self::Arc { center, a, b } => Self::Arc { center: point(center), a: point(a), b: point(b) },
        }
    }
}

impl Sketch {
    pub fn add_point(&mut self, at: P2) -> usize {
        self.points.push(at);
        self.points.len() - 1
    }

    /// 加一條線，回傳它在 `curves` 的位置。
    pub fn add(&mut self, curve: Curve) -> usize {
        let id = self.curves.iter().map(|c| c.id + 1).max().unwrap_or(0);
        self.curves.push(Drawn { id, curve, guide: false });
        self.curves.len() - 1
    }

    /// 對角是 `p`、`q` 兩點的長方形，四邊保持水平或垂直。回傳四條邊的位置，依序是下、右、上、左（以 `p` 為左下）。
    pub fn add_rectangle(&mut self, p: usize, q: usize) -> [usize; 4] {
        let ([x0, y0], [x1, y1]) = (self.points[p], self.points[q]);
        let (r, t) = (self.add_point([x1, y0]), self.add_point([x0, y1]));
        let lines = [(p, r), (r, q), (q, t), (t, p)].map(|(a, b)| self.add(Curve::Line { a, b }));
        for (i, line) in lines.into_iter().enumerate() {
            self.rules.push(if i % 2 == 0 { Rule::Horizontal { line } } else { Rule::Vertical { line } });
        }
        lines
    }

    /// 從 `a` 到 `b`、經過 `through` 的圓弧。三點共線時沒有答案。
    pub fn add_arc(&mut self, a: usize, b: usize, through: P2) -> Option<usize> {
        let (p, q) = (self.points[a], self.points[b]);
        let center = circle_center(p, q, through)?;
        let left = cross(sub(q, p), sub(through, p)) > 0.0;
        let center = self.add_point(center);
        // 從 a 逆時針到 b 會經過 ab 的右側；要經過左側就對調。
        let (a, b) = if left { (b, a) } else { (a, b) };
        Some(self.add(Curve::Arc { center, a, b }))
    }

    pub fn position(&self, id: usize) -> Option<usize> {
        self.curves.iter().position(|c| c.id == id)
    }

    /// 半徑；直線沒有。
    pub fn radius(&self, curve: usize) -> Option<f64> {
        match self.curves[curve].curve {
            Curve::Line { .. } => None,
            Curve::Circle { radius, .. } => Some(radius),
            Curve::Arc { center, a, .. } => Some(distance(self.points[center], self.points[a])),
        }
    }

    /// 起點的角度與逆時針掃過的角度，只用在圓與圓弧。
    fn sweep(&self, curve: usize) -> Option<(P2, f64, f64, f64)> {
        let radius = self.radius(curve)?;
        Some(match self.curves[curve].curve {
            Curve::Arc { center, a, b } => {
                let c = self.points[center];
                let angle = |p: usize| { let d = sub(self.points[p], c); d[1].atan2(d[0]) };
                let sweep = (angle(b) - angle(a)).rem_euclid(TAU);
                (c, radius, angle(a), if sweep == 0.0 { TAU } else { sweep })
            }
            Curve::Circle { center, .. } => (self.points[center], radius, 0.0, TAU),
            Curve::Line { .. } => return None,
        })
    }

    /// 線條上的點，`at` 從 0（起點）到 1（終點）。
    pub fn curve_point(&self, curve: usize, at: f64) -> P2 {
        if let Curve::Line { a, b } = self.curves[curve].curve {
            let (p, q) = (self.points[a], self.points[b]);
            return [p[0] + at * (q[0] - p[0]), p[1] + at * (q[1] - p[1])];
        }
        let (c, r, start, sweep) = self.sweep(curve).unwrap_or_default();
        let t = start + at * sweep;
        [c[0] + r * t.cos(), c[1] + r * t.sin()]
    }

    /// 畫圖用的折線。
    pub fn curve_samples(&self, curve: usize) -> Vec<P2> {
        let n = self.sweep(curve).map_or(1, |s| (s.3 / TAU * 96.0).ceil().max(4.0) as usize);
        (0..=n).map(|i| self.curve_point(curve, i as f64 / n as f64)).collect()
    }

    /// 線條上最近的位置（0 到 1）與距離。
    pub fn nearest(&self, curve: usize, p: P2) -> (f64, f64) {
        let at = if let Some((c, _, start, sweep)) = self.sweep(curve) {
            let d = sub(p, c);
            let t = (d[1].atan2(d[0]) - start).rem_euclid(TAU);
            // 超出圓弧時取較近的端點。
            if t <= sweep { t / sweep } else if t - sweep < TAU - t { 1.0 } else { 0.0 }
        } else {
            let (a, b) = (self.curve_point(curve, 0.0), self.curve_point(curve, 1.0));
            let along = sub(b, a);
            (dot(sub(p, a), along) / dot(along, along).max(1e-300)).clamp(0.0, 1.0)
        };
        (at, distance(self.curve_point(curve, at), p))
    }

    fn to_kernel(&self) -> Result<s::Sketch> {
        let mut out = s::Sketch::new();
        for p in &self.points[1..] {
            out.add_point(vec2(*p), None).map_err(refused)?;
        }
        for (i, c) in self.curves.iter().enumerate() {
            let kind = match c.curve {
                Curve::Line { a, b } => s::CurveKind::Line { a, b },
                Curve::Circle { center, radius } => s::CurveKind::Circle { c: center, r: radius },
                Curve::Arc { center, a, b } => s::CurveKind::Arc { c: center, a, b },
            };
            let made = out.add_curve(kind, Some(&format!("c{i}"))).map_err(refused)?;
            out.curves[made].construction = c.guide;
        }
        for r in &self.rules {
            out.add_constraint(r.to_kernel(), None).map_err(refused)?;
        }
        Ok(out)
    }

    fn take(&mut self, solved: &s::Sketch) {
        for (p, q) in self.points.iter_mut().zip(solved.points.iter()) {
            *p = [q.pos.x, q.pos.y];
        }
        for (c, d) in self.curves.iter_mut().zip(solved.curves.iter()) {
            if let (Curve::Circle { radius, .. }, s::CurveKind::Circle { r, .. }) = (&mut c.curve, &d.kind) {
                *radius = *r;
            }
        }
    }

    /// 移動點，讓所有條件都成立。做不到時維持原狀。
    pub fn solve(&mut self) -> Result<Freedom> {
        let mut inner = self.to_kernel()?;
        let report = s::solve(&mut inner);
        if !report.ok() {
            return Err(Error::Input("這些條件互相衝突，沒辦法同時成立"));
        }
        self.take(&inner);
        Ok(Freedom { left: report.dof, settled: report.curve_determined })
    }

    /// 加一個條件或尺寸。加不上去時維持原狀，並說明原因。
    pub fn add_rule(&mut self, rule: Rule) -> Result<Freedom> {
        if rule.value().is_some_and(|v| !(v.is_finite() && v > 0.0)) {
            return Err(Error::Input("尺寸要大於 0"));
        }
        let (mut inner, mut next) = (self.to_kernel()?, self.clone());
        let before = inner.constraints.len();
        let id = inner.add_constraint(rule.to_kernel(), None).map_err(|_| Error::Input("選到的東西不能加這個條件"))?;
        if inner.constraints.len() == before {
            return Err(Error::Input("已經有這個條件了"));
        }
        let report = s::solve(&mut inner);
        if !report.ok() {
            return Err(Error::Input("和其他條件衝突，沒有加上"));
        }
        if report.redundant.contains(&id) {
            return Err(Error::Input("這已經由其他條件決定了，不用再加"));
        }
        next.rules.push(rule);
        next.take(&inner);
        *self = next;
        Ok(Freedom { left: report.dof, settled: report.curve_determined })
    }

    /// 改第 `rule` 個尺寸的數值。做不到時維持原狀。
    pub fn set_value(&mut self, rule: usize, value: f64) -> Result<Freedom> {
        if !(value.is_finite() && value > 0.0) {
            return Err(Error::Input("尺寸要大於 0"));
        }
        let mut next = self.clone();
        let old = next.to_kernel()?;
        if let Some(v) = next.rules[rule].value_mut() {
            *v = value;
        }
        let mut inner = next.to_kernel()?;
        let report = s::solve_after_value_edit(&mut inner, &old.driving_values());
        if !report.ok() {
            return Err(Error::Input("改成這個數值，其他條件就不能成立"));
        }
        next.take(&inner);
        *self = next;
        Ok(Freedom { left: report.dof, settled: report.curve_determined })
    }

    /// 把一個點拖到 `to`，其他的點跟著條件移動。被條件擋住時不動。
    pub fn drag(&mut self, point: usize, to: P2) -> bool {
        if point == ORIGIN || self.rules.contains(&Rule::Fix { p: point }) {
            return false;
        }
        let mut next = self.clone();
        next.points[point] = to;
        let Ok(mut inner) = next.to_kernel() else { return false };
        let hold = s::Hold { points: vec![point], ..s::Hold::default() };
        let held = s::solve_holding(&mut inner, &hold).ok();
        // 不能剛好到滑鼠的位置時，走到條件允許的最近處。
        if !held && !s::solve(&mut inner).ok() {
            return false;
        }
        next.take(&inner);
        *self = next;
        true
    }

    /// 刪除線條，以及只有它們用到的點和條件。
    pub fn remove_curves(&mut self, which: &[usize]) {
        let kept: Vec<usize> = (0..self.curves.len()).filter(|i| !which.contains(i)).collect();
        let used: Vec<usize> = (0..self.points.len())
            .filter(|&p| p == ORIGIN || kept.iter().any(|&c| self.curves[c].curve.points().contains(&p))).collect();
        let place = |list: &[usize], i: usize| list.iter().position(|&x| x == i);
        self.rules = self.rules.iter().filter_map(|r| r.renumber(|p| place(&used, p), |c| place(&kept, c))).collect();
        self.curves = kept.iter().map(|&i| {
            let c = self.curves[i];
            Drawn { curve: c.curve.renumber(|p| place(&used, p).unwrap_or(ORIGIN)), ..c }
        }).collect();
        self.points = used.iter().map(|&p| self.points[p]).collect();
    }

    /// 沒有接到其他線的端點，輪廓沒封閉時要標出來。
    pub fn loose_ends(&self) -> Vec<P2> {
        let ends: Vec<P2> = self.curves.iter().enumerate()
            .filter(|(_, c)| !c.guide && !matches!(c.curve, Curve::Circle { .. }))
            .flat_map(|(i, _)| [self.curve_point(i, 0.0), self.curve_point(i, 1.0)]).collect();
        ends.iter().enumerate()
            .filter(|&(i, &p)| {
                !ends.iter().enumerate().any(|(j, &q)| i != j && distance(p, q) < JOIN)
                    // 也可能剛好停在另一條線的中間。
                    && !(0..self.curves.len()).any(|c| c != self.end_owner(i) && !self.curves[c].guide && self.nearest(c, p).1 < JOIN)
            })
            .map(|(_, &p)| p).collect()
    }

    /// 第 `end` 個端點屬於哪條線（依 `loose_ends` 的順序）。
    fn end_owner(&self, end: usize) -> usize {
        self.curves.iter().enumerate()
            .filter(|(_, c)| !c.guide && !matches!(c.curve, Curve::Circle { .. }))
            .nth(end / 2).map_or(0, |(i, _)| i)
    }

    /// 封閉的輪廓。圈裡面的圈是洞，洞裡面的圈又是材料。
    pub fn regions(&self) -> Result<Vec<Region>> {
        let found: Vec<Region> = s::find_profiles(&self.to_kernel()?).into_iter().map(|p| Region(p.region)).collect();
        let outlines: Vec<Vec<P2>> = found.iter().map(|r| samples(&r.0.outer)).collect();
        // 每一塊取一個內部的點，數它在幾個外圈裡面：包含自己是奇數就是材料。
        let inside: Vec<Option<P2>> = found.iter().map(Region::inside).collect();
        Ok(found.into_iter().zip(inside)
            .filter(|(_, p)| p.is_some_and(|p| outlines.iter().filter(|o| encloses(o, p)).count() % 2 == 1))
            .map(|(r, _)| r).collect())
    }
}

/// 端點相距多少以內算接在一起，mm。
const JOIN: f64 = 1e-6;

impl Region {
    /// 每一圈的折線，外圈在前。
    pub fn outlines(&self) -> Vec<Vec<P2>> {
        self.0.loops().map(samples).collect()
    }

    pub fn contains(&self, p: P2) -> bool {
        self.outlines().iter().filter(|o| encloses(o, p)).count() % 2 == 1
    }

    /// 緊貼在外圈內側的一點。外圈是逆時針，所以內側在左邊。
    fn inside(&self) -> Option<P2> {
        let outer = samples(&self.0.outer);
        let w = outer.windows(2).max_by(|a, b| distance(a[0], a[1]).total_cmp(&distance(b[0], b[1])))?;
        let along = sub(w[1], w[0]);
        Some([0.5 * (w[0][0] + w[1][0]) - 2e-3 * along[1], 0.5 * (w[0][1] + w[1][1]) + 2e-3 * along[0]])
    }
}

/// 一圈的折線，頭尾是同一點。
fn samples(ring: &k::api::Loop2) -> Vec<P2> {
    let mut out: Vec<P2> = Vec::new();
    for seg in &ring.segs {
        match *seg {
            k::api::Seg2::Line { a, .. } => out.push([a.x, a.y]),
            k::api::Seg2::Arc { center, radius, start, sweep } => {
                let n = (sweep.abs() / TAU * 192.0).ceil().max(4.0) as usize;
                out.extend((0..n).map(|i| {
                    let t = start + sweep * i as f64 / n as f64;
                    [center.x + radius * t.cos(), center.y + radius * t.sin()]
                }));
            }
            // 草圖只有直線與圓弧。
            _ => {}
        }
    }
    out.extend(out.first().copied());
    out
}

/// 點是否在折線圍成的範圍內（射線法）。
fn encloses(ring: &[P2], p: P2) -> bool {
    ring.windows(2).filter(|w| {
        let (a, b) = (w[0], w[1]);
        (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
    }).count() % 2 == 1
}

/// 通過三點的圓的圓心。
fn circle_center(a: P2, b: P2, c: P2) -> Option<P2> {
    let (p, q) = (sub(b, a), sub(c, a));
    let d = 2.0 * cross(p, q);
    let size = dot(p, p).max(dot(q, q));
    if d.abs() <= 1e-9 * size {
        return None;
    }
    let (pp, qq) = (dot(p, p), dot(q, q));
    Some([a[0] + (q[1] * pp - p[1] * qq) / d, a[1] + (p[0] * qq - q[0] * pp) / d])
}

fn refused(_: s::SketchError) -> Error {
    Error::Input("草圖裡有重疊的點、長度是 0 的線，或數值太大")
}

fn vec2(p: P2) -> k::api::Vec2 {
    k::api::Vec2::new(p[0], p[1])
}

fn sub(p: P2, q: P2) -> P2 {
    [p[0] - q[0], p[1] - q[1]]
}

fn dot(p: P2, q: P2) -> f64 {
    p[0] * q[0] + p[1] * q[1]
}

fn cross(p: P2, q: P2) -> f64 {
    p[0] * q[1] - p[1] * q[0]
}

fn distance(p: P2, q: P2) -> f64 {
    (p[0] - q[0]).hypot(p[1] - q[1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn near(got: P2, want: P2) {
        assert!(distance(got, want) < 1e-6, "得到 {got:?}，應為 {want:?}");
    }

    /// 左下角在原點、邊長 `w`×`h` 的長方形。
    fn rectangle(w: f64, h: f64) -> Sketch {
        let mut s = Sketch::default();
        let q = s.add_point([w, h]);
        s.add_rectangle(ORIGIN, q);
        s
    }

    fn circle(s: &mut Sketch, at: P2, radius: f64) -> usize {
        let center = s.add_point(at);
        s.add(Curve::Circle { center, radius })
    }

    fn area(ring: &[P2]) -> f64 {
        0.5 * ring.windows(2).map(|w| cross(w[0], w[1])).sum::<f64>()
    }

    /// 上半圓弧，從 (10, 0) 到 (-10, 0)。
    fn half() -> Sketch {
        let mut s = Sketch::default();
        let (a, b) = (s.add_point([10.0, 0.0]), s.add_point([-10.0, 0.0]));
        s.add_arc(a, b, [0.0, 10.0]).unwrap();
        s
    }

    #[test]
    fn default_has_only_the_origin() {
        let s = Sketch::default();
        assert_eq!((s.points, s.curves.len(), s.rules.len()), (vec![[0.0; 2]], 0, 0));
    }

    const ALL: [Rule; 18] = [
        Rule::Horizontal { line: 1 }, Rule::Vertical { line: 1 }, Rule::Parallel { a: 1, b: 2 }, Rule::Perpendicular { a: 1, b: 2 },
        Rule::Equal { a: 1, b: 2 }, Rule::Tangent { a: 1, b: 2 }, Rule::Concentric { a: 1, b: 2 }, Rule::Coincident { p: 1, q: 2 },
        Rule::OnCurve { p: 1, curve: 2 }, Rule::Fix { p: 1 }, Rule::Length { line: 1, value: 5.0 }, Rule::Distance { p: 1, q: 2, value: 5.0 },
        Rule::DistanceX { p: 1, q: 2, value: 5.0 }, Rule::DistanceY { p: 1, q: 2, value: 5.0 }, Rule::PointLine { p: 1, line: 2, value: 5.0 },
        Rule::Radius { curve: 1, value: 5.0 }, Rule::Diameter { curve: 1, value: 5.0 }, Rule::Angle { a: 1, b: 2, value: 5.0, flip: true },
    ];

    #[test]
    fn values_belong_to_dimensions_only() {
        assert_eq!(ALL.iter().filter(|r| r.value().is_some()).count(), 8);
        for mut r in ALL {
            if let Some(v) = r.value_mut() {
                *v = 7.0;
                assert_eq!(r.value(), Some(7.0));
            }
            assert_eq!(r.is_angle(), matches!(r, Rule::Angle { .. }));
        }
    }

    #[test]
    fn rules_renumber_what_they_use() {
        for r in ALL {
            let (points, curves) = r.uses();
            assert!(!points.is_empty() || !curves.is_empty());
            let moved = r.renumber(|p| Some(p + 10), |c| Some(c + 20)).unwrap();
            let (p2, c2) = moved.uses();
            assert_eq!(p2, points.iter().map(|p| p + 10).collect::<Vec<_>>());
            assert_eq!(c2, curves.iter().map(|c| c + 20).collect::<Vec<_>>());
            assert!(r.renumber(|_| None, |_| None).is_none());
        }
    }

    #[test]
    fn rules_match_the_kernel() {
        for r in ALL {
            let kernel = r.to_kernel();
            let want = r.value().map(|v| if r.is_angle() { v.to_radians() } else { v });
            assert_eq!((kernel.value(), kernel.is_angle()), (want, r.is_angle()), "{r:?}");
            let (points, curves) = kernel.indices();
            assert_eq!((points, curves), r.uses(), "{r:?}");
        }
    }

    #[test]
    fn curves_know_their_points() {
        for (c, want) in [
            (Curve::Line { a: 1, b: 2 }, vec![1, 2]), (Curve::Circle { center: 3, radius: 1.0 }, vec![3]), (Curve::Arc { center: 1, a: 2, b: 3 }, vec![1, 2, 3]),
        ] {
            assert_eq!(c.points(), want);
            assert_eq!(c.renumber(|p| p * 2).points(), want.iter().map(|p| p * 2).collect::<Vec<_>>());
        }
    }

    #[test]
    fn ids_are_not_reused_while_later_curves_exist() {
        let mut s = rectangle(4.0, 2.0);
        s.remove_curves(&[1]);
        assert_eq!(s.curves.iter().map(|c| c.id).collect::<Vec<_>>(), [0, 2, 3]);
        let p = s.add_point([9.0, 9.0]);
        let made = s.add(Curve::Line { a: ORIGIN, b: p });
        assert_eq!((made, s.curves[made].id, s.position(4), s.position(1)), (3, 4, Some(3), None));
    }

    #[test]
    fn rectangle_is_closed_and_square() {
        let s = rectangle(4.0, 2.0);
        assert_eq!((s.points.len(), s.curves.len(), s.rules.len()), (4, 4, 4));
        assert!(s.loose_ends().is_empty());
        assert!((area(&s.regions().unwrap()[0].outlines()[0]) - 8.0).abs() < 1e-12);
    }

    #[test]
    fn arc_passes_through_the_third_point() {
        for through in [[0.0, 10.0], [0.0, -10.0], [6.0, 8.0]] {
            let mut s = Sketch::default();
            let (a, b) = (s.add_point([10.0, 0.0]), s.add_point([-10.0, 0.0]));
            let c = s.add_arc(a, b, through).unwrap();
            assert!(s.nearest(c, through).1 < 1e-9, "{through:?}");
            assert!((s.radius(c).unwrap() - 10.0).abs() < 1e-9);
        }
        let mut s = Sketch::default();
        let (a, b) = (s.add_point([10.0, 0.0]), s.add_point([-10.0, 0.0]));
        assert!(s.add_arc(a, b, [3.0, 0.0]).is_none(), "三點共線");
        assert_eq!(s.points.len(), 3);
    }

    #[test]
    fn radius_and_sweep() {
        let s = half();
        assert_eq!(s.radius(0), Some(10.0));
        let (c, r, start, sweep) = s.sweep(0).unwrap();
        near(c, [0.0; 2]);
        assert!(r == 10.0 && start.abs() < 1e-12 && (sweep - PI).abs() < 1e-12);
        let s = rectangle(1.0, 1.0);
        assert!(s.radius(0).is_none() && s.sweep(0).is_none());
        let mut s = Sketch::default();
        let c = circle(&mut s, [1.0, 2.0], 3.0);
        assert_eq!(s.sweep(c), Some(([1.0, 2.0], 3.0, 0.0, TAU)));
    }

    #[test]
    fn points_and_samples_follow_the_curve() {
        let s = half();
        near(s.curve_point(0, 0.5), [0.0, 10.0]);
        let line = s.curve_samples(0);
        near(line[0], [10.0, 0.0]);
        near(line[line.len() - 1], [-10.0, 0.0]);
        assert!(line.len() > 40 && line.iter().all(|p| (p[0].hypot(p[1]) - 10.0).abs() < 1e-9));
        let s = rectangle(4.0, 2.0);
        near(s.curve_point(0, 0.25), [1.0, 0.0]);
        assert_eq!(s.curve_samples(0).len(), 2);
    }

    #[test]
    fn nearest_stops_at_the_ends() {
        let s = half();
        assert!((s.nearest(0, [0.0, 12.0]).0 - 0.5).abs() < 1e-12 && (s.nearest(0, [0.0, 12.0]).1 - 2.0).abs() < 1e-9);
        assert_eq!((s.nearest(0, [9.0, -5.0]).0, s.nearest(0, [-9.0, -5.0]).0), (0.0, 1.0));
        let s = rectangle(4.0, 2.0);
        assert_eq!(s.nearest(0, [1.0, -3.0]), (0.25, 3.0));
        assert_eq!(s.nearest(0, [7.0, 4.0]), (1.0, 5.0));
    }

    #[test]
    fn to_kernel_keeps_the_numbering() {
        let mut s = rectangle(4.0, 2.0);
        circle(&mut s, [2.0, 1.0], 0.5);
        s.curves[0].guide = true;
        let inner = s.to_kernel().unwrap();
        assert_eq!((inner.points.len(), inner.curves.len(), inner.constraints.len()), (5, 5, 4));
        assert!(inner.points[0].fixed && inner.curves[0].construction && !inner.curves[1].construction);
        s.points[1] = [f64::NAN, 0.0];
        assert!(s.to_kernel().is_err());
    }

    #[test]
    fn take_copies_positions_and_radii() {
        let mut s = Sketch::default();
        circle(&mut s, [2.0, 1.0], 0.5);
        let mut other = s.clone();
        other.points[1] = [5.0, 6.0];
        other.curves[0].curve = Curve::Circle { center: 1, radius: 9.0 };
        s.take(&other.to_kernel().unwrap());
        assert_eq!(s, other);
    }

    /// 長方形給了長寬就完全確定（一角在原點）。
    #[test]
    fn dimensions_settle_a_rectangle() {
        let mut s = rectangle(4.1, 1.9);
        assert_eq!(s.solve().unwrap().left, 2);
        s.add_rule(Rule::Length { line: 0, value: 40.0 }).unwrap();
        let done = s.add_rule(Rule::Length { line: 1, value: 20.0 }).unwrap();
        assert_eq!((done.left, done.settled), (0, vec![true; 4]));
        near(s.points[1], [40.0, 20.0]);
        s.set_value(4, 60.0).unwrap();
        near(s.points[1], [60.0, 20.0]);
    }

    #[test]
    fn rules_that_cannot_hold_are_refused() {
        let mut s = rectangle(4.0, 2.0);
        s.add_rule(Rule::Length { line: 0, value: 4.0 }).unwrap();
        let before = s.clone();
        let why = |r: Result<Freedom>| r.unwrap_err().to_string();
        assert!(why(s.add_rule(Rule::Length { line: 2, value: 5.0 })).contains("衝突"));
        assert!(why(s.add_rule(Rule::Length { line: 2, value: 4.0 })).contains("其他條件決定"));
        assert!(why(s.add_rule(Rule::Horizontal { line: 0 })).contains("已經有"));
        assert!(why(s.add_rule(Rule::Radius { curve: 0, value: 4.0 })).contains("不能加"));
        assert!(why(s.add_rule(Rule::Length { line: 1, value: 0.0 })).contains("大於 0"));
        assert!(why(s.set_value(4, -1.0)).contains("大於 0"));
        assert_eq!(s, before);
        s.rules.push(Rule::Length { line: 2, value: 5.0 });
        assert!(why(s.solve()).contains("衝突"));
        assert!(why(s.set_value(4, 6.0)).contains("不能成立"));
    }

    /// 每種幾何條件加上去之後都要真的成立。
    #[test]
    fn geometric_rules_hold_after_solving() {
        let mut s = Sketch::default();
        let p: Vec<usize> = [[1.0, 1.0], [9.0, 2.0], [2.0, 5.0], [8.0, 9.0], [20.0, 3.0]].map(|p| s.add_point(p)).to_vec();
        let (a, b) = (s.add(Curve::Line { a: p[0], b: p[1] }), s.add(Curve::Line { a: p[2], b: p[3] }));
        let (c, d) = (s.add(Curve::Circle { center: p[4], radius: 4.0 }), circle(&mut s, [30.0, 5.0], 6.0));
        let way = |s: &Sketch, l: usize| sub(s.curve_point(l, 1.0), s.curve_point(l, 0.0));
        let mut t = s.clone();
        t.add_rule(Rule::Parallel { a, b }).unwrap();
        assert!(cross(way(&t, a), way(&t, b)).abs() < 1e-5);
        t.add_rule(Rule::Equal { a, b }).unwrap();
        assert!((way(&t, a)[0].hypot(way(&t, a)[1]) - way(&t, b)[0].hypot(way(&t, b)[1])).abs() < 1e-5);
        let mut t = s.clone();
        t.add_rule(Rule::Perpendicular { a, b }).unwrap();
        assert!(dot(way(&t, a), way(&t, b)).abs() < 1e-5);
        t.add_rule(Rule::Tangent { a, b: c }).unwrap();
        t.add_rule(Rule::Concentric { a: c, b: d }).unwrap();
        near(t.points[p[4]], t.points[6]);
        t.add_rule(Rule::Coincident { p: p[1], q: p[2] }).unwrap();
        near(t.points[p[1]], t.points[p[2]]);
        let mut t = s.clone();
        t.add_rule(Rule::OnCurve { p: p[0], curve: c }).unwrap();
        assert!(t.nearest(c, t.points[p[0]]).1 < 1e-5);
        t.add_rule(Rule::Fix { p: p[3] }).unwrap();
        assert!(!t.drag(p[3], [50.0, 50.0]) && t.points[p[3]] == s.points[p[3]], "固定的點拖不動");
        let mut t = s.clone();
        t.add_rule(Rule::Angle { a, b, value: 30.0, flip: false }).unwrap();
        let (u, v) = (way(&t, a), way(&t, b));
        assert!((cross(u, v).atan2(dot(u, v)).to_degrees() - 30.0).abs() < 1e-4);
        t.add_rule(Rule::Diameter { curve: c, value: 12.0 }).unwrap();
        assert!((t.radius(c).unwrap() - 6.0).abs() < 1e-6);
        t.add_rule(Rule::PointLine { p: p[4], line: a, value: 15.0 }).unwrap();
        t.add_rule(Rule::DistanceX { p: ORIGIN, q: p[2], value: 7.0 }).unwrap();
        assert!((t.points[p[2]][0].abs() - 7.0).abs() < 1e-6);
    }

    #[test]
    fn drag_follows_the_rules() {
        let mut s = rectangle(4.0, 2.0);
        assert!(s.drag(1, [6.0, 3.0]));
        near(s.points[2], [6.0, 0.0]);
        near(s.points[3], [0.0, 3.0]);
        assert!(!s.drag(ORIGIN, [1.0, 1.0]));
        s.add_rule(Rule::Length { line: 0, value: 6.0 }).unwrap();
        s.drag(1, [9.0, 5.0]);
        assert!((s.points[1][0] - 6.0).abs() < 1e-6, "寬度固定了");
    }

    #[test]
    fn remove_curves_drops_what_only_they_use() {
        let mut s = rectangle(4.0, 2.0);
        circle(&mut s, [2.0, 1.0], 0.5);
        s.add_rule(Rule::Diameter { curve: 4, value: 1.0 }).unwrap();
        s.add_rule(Rule::DistanceX { p: 1, q: 4, value: 2.0 }).unwrap();
        s.remove_curves(&[0, 1]);
        assert_eq!((s.points.len(), s.curves.len()), (4, 3));
        assert_eq!(s.rules, [Rule::Horizontal { line: 0 }, Rule::Vertical { line: 1 }, Rule::Diameter { curve: 2, value: 1.0 }, Rule::DistanceX { p: 1, q: 3, value: 2.0 }]);
        s.remove_curves(&[0, 1, 2]);
        assert_eq!(s, Sketch::default());
    }

    #[test]
    fn loose_ends_mark_the_gap() {
        let mut s = rectangle(4.0, 2.0);
        s.remove_curves(&[1]);
        let mut ends = s.loose_ends();
        ends.sort_by(|a, b| a[1].total_cmp(&b[1]));
        assert_eq!(ends, [[4.0, 0.0], [4.0, 2.0]]);
        // 停在另一條線中間的端點算接上了。
        let mut s = rectangle(4.0, 2.0);
        let (a, b) = (s.add_point([2.0, 0.0]), s.add_point([2.0, 2.0]));
        s.add(Curve::Line { a, b });
        assert!(s.loose_ends().is_empty());
        assert_eq!((s.end_owner(0), s.end_owner(9)), (0, 4));
    }

    /// 長方形裡有洞、洞裡又有島；旁邊另有一個分開的圓。
    #[test]
    fn regions_alternate_between_material_and_holes() {
        let mut s = rectangle(40.0, 20.0);
        circle(&mut s, [20.0, 10.0], 8.0);
        circle(&mut s, [20.0, 10.0], 3.0);
        circle(&mut s, [60.0, 10.0], 5.0);
        let mut found = s.regions().unwrap();
        found.sort_by_key(|r| std::cmp::Reverse(r.outlines().len()));
        assert_eq!(found.iter().map(|r| r.outlines().len()).collect::<Vec<_>>(), [2, 1, 1]);
        assert!(found[0].contains([1.0, 1.0]) && !found[0].contains([20.0, 15.0]) && !found[0].contains([60.0, 10.0]));
        assert!(found.iter().any(|r| r.contains([20.0, 10.0])) && !found.iter().any(|r| r.contains([20.0, 15.0])));
    }

    /// 中間畫一條線分成兩塊，兩塊都是材料；中心線不算。
    #[test]
    fn regions_split_by_a_line_but_not_by_a_guide() {
        let mut s = rectangle(4.0, 2.0);
        let (a, b) = (s.add_point([1.0, 0.0]), s.add_point([1.0, 2.0]));
        let line = s.add(Curve::Line { a, b });
        assert_eq!(s.regions().unwrap().len(), 2);
        s.curves[line].guide = true;
        assert_eq!(s.regions().unwrap().len(), 1);
        s.remove_curves(&[0]);
        assert!(s.regions().unwrap().is_empty(), "沒有封閉");
    }

    #[test]
    fn inside_is_just_within_the_outline() {
        let r = &rectangle(4.0, 2.0).regions().unwrap()[0];
        let p = r.inside().unwrap();
        assert!(r.contains(p) && p[1].min(2.0 - p[1]) < 0.05);
    }

    #[test]
    fn samples_and_encloses() {
        let ring = samples(&k::api::Loop2::circle(vec2([1.0, 1.0]), 2.0));
        assert!((area(&ring) / (4.0 * PI) - 1.0).abs() < 1e-3);
        near(ring[0], ring[ring.len() - 1]);
        assert!(encloses(&ring, [2.0, 2.0]) && !encloses(&ring, [2.9, 2.9]));
    }

    #[test]
    fn circle_center_is_equidistant() {
        near(circle_center([3.0, 1.0], [1.0, 3.0], [-1.0, 1.0]).unwrap(), [1.0, 1.0]);
        assert!(circle_center([0.0, 0.0], [1.0, 1.0], [2.0, 2.0]).is_none());
    }

    #[test]
    fn small_vector_helpers() {
        assert_eq!((sub([3.0, 2.0], [1.0, 5.0]), dot([1.0, 2.0], [3.0, 4.0]), cross([1.0, 0.0], [0.0, 2.0])), ([2.0, -3.0], 11.0, 2.0));
        assert_eq!((distance([0.0, 0.0], [3.0, 4.0]), vec2([1.0, 2.0]).y), (5.0, 2.0));
        assert!(refused(s::SketchError::TooLarge).to_string().contains("草圖"));
    }

    #[test]
    fn a_sketch_survives_saving() {
        let mut s = rectangle(4.0, 2.0);
        s.add_rule(Rule::Length { line: 0, value: 4.0 }).unwrap();
        s.curves[1].guide = true;
        let text = serde_json::to_string(&s).unwrap();
        assert_eq!(serde_json::from_str::<Sketch>(&text).unwrap(), s);
    }
}
