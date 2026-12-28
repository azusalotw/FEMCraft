//! 畫草圖的畫布：上方是畫圖的工具，左邊是尺寸與限制條件，中間是格線。
//!
//! 操作方式參考 Abaqus/CAE 的 Sketcher：點格線、點現有的點或零件的角會自動對齊，也可以直接輸入座標；畫好再標尺寸。

use super::{App, model::{footer, primary, tidy}, nice};
use crate::{icons::Icon, theme};
use eframe::egui::{self, Align2, Button, Color32, DragValue, FontId, Key, Label, Modifiers, Painter, PointerButton, Pos2, Rect, RichText, Role, ScrollArea, Sense, Shape, Stroke, Ui, Vec2, WidgetInfo, pos2, vec2};
use fem_geom::sketch::{Curve, Freedom, ORIGIN, P2, Rule, Sketch};

/// 距離點或線多近算點到，螢幕上的點數。
const REACH: f32 = 9.0;
const CHOSEN: Color32 = Color32::from_rgb(230, 80, 20);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Pen {
    Select,
    Line,
    Rectangle,
    Circle,
    Arc,
    Guide,
}

/// 加在選取的線或點上的限制條件。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Relation {
    Horizontal,
    Vertical,
    Parallel,
    Perpendicular,
    Equal,
    Tangent,
    Concentric,
    Coincident,
    Fix,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Act {
    Pen(Pen),
    Relation(Relation),
    Delete,
    Undo,
    Finish,
    Cancel,
}

/// 滑鼠會對齊到什麼。
#[derive(Clone, Copy, Debug, PartialEq)]
enum Snap {
    Point(usize),
    /// 零件原有的角。
    Corner,
    Curve(usize),
    Free,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Spot {
    at: P2,
    snap: Snap,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Thing {
    Point(usize),
    Curve(usize),
}

pub(super) struct Draft {
    sketch: Sketch,
    /// 打開時的內容。
    original: Sketch,
    /// 零件投影過來的邊，以及它是不是就在草圖平面上。
    edges: Vec<(Vec<P2>, bool)>,
    undo: Vec<Sketch>,
    pen: Pen,
    /// 這個圖形已經點了哪些位置。
    clicks: Vec<Spot>,
    chosen: Vec<Thing>,
    /// 正在拖的點。
    held: Option<usize>,
    freedom: Freedom,
    /// 封閉的輪廓，填斜線用。
    outlines: Vec<Vec<Vec<P2>>>,
    loose: Vec<P2>,
    problem: Option<String>,
    /// 直接輸入的座標。
    typed: P2,
    window: Window,
}

/// 畫布看到的範圍。
#[derive(Clone, Copy, Debug, PartialEq)]
struct Window {
    center: P2,
    /// 1 mm 是螢幕上幾點；0 代表還沒決定。
    scale: f64,
}

impl Window {
    fn fit(points: impl Iterator<Item = P2>, size: Vec2) -> Self {
        let [mut lo, mut hi] = [[f64::INFINITY; 2], [f64::NEG_INFINITY; 2]];
        for p in points {
            (lo, hi) = (std::array::from_fn(|i| lo[i].min(p[i])), std::array::from_fn(|i| hi[i].max(p[i])));
        }
        if hi[0] - lo[0] < 1e-9 && hi[1] - lo[1] < 1e-9 || !lo[0].is_finite() {
            (lo, hi) = ([-60.0; 2], [60.0; 2]);
        }
        let scale = |i: usize, pixels: f32| 0.8 * f64::from(pixels.max(10.0)) / (hi[i] - lo[i]).max(1e-9);
        Self { center: std::array::from_fn(|i| 0.5 * (lo[i] + hi[i])), scale: scale(0, size.x).min(scale(1, size.y)) }
    }

    fn to_screen(self, rect: Rect, p: P2) -> Pos2 {
        rect.center() + vec2(((p[0] - self.center[0]) * self.scale) as f32, ((self.center[1] - p[1]) * self.scale) as f32)
    }

    fn to_plane(self, rect: Rect, p: Pos2) -> P2 {
        let d = p - rect.center();
        [self.center[0] + f64::from(d.x) / self.scale, self.center[1] - f64::from(d.y) / self.scale]
    }

    /// 以 `about` 為中心放大，那一點在畫面上不動。
    fn zoom(&mut self, factor: f64, about: P2) {
        let factor = factor.clamp(1e-3 / self.scale, 1e5 / self.scale);
        self.scale *= factor;
        self.center = std::array::from_fn(|i| about[i] + (self.center[i] - about[i]) / factor);
    }

    /// 格線間隔：1、2、5 的倍數，畫面上至少 10 點寬。
    fn step(self) -> f64 {
        let least = 10.0 / self.scale;
        let below = nice(least);
        if below >= least * (1.0 - 1e-9) { below } else { nice(below * 2.6) }
    }
}

impl Pen {
    const ALL: [Self; 6] = [Self::Select, Self::Line, Self::Rectangle, Self::Circle, Self::Arc, Self::Guide];

    fn name(self) -> &'static str {
        match self {
            Self::Select => "選取",
            Self::Line => "線",
            Self::Rectangle => "矩形",
            Self::Circle => "圓",
            Self::Arc => "圓弧",
            Self::Guide => "中心線",
        }
    }

    fn help(self) -> &'static str {
        match self {
            Self::Select => "點線或點，在左邊標尺寸，或用上方的按鈕加限制條件。拖曳點可以移動，再點一次就取消選取",
            Self::Line => "一個接一個點端點，會連續畫下去。回到起點就封閉，按 Esc 停止",
            Self::Rectangle => "點兩個對角",
            Self::Circle => "先點圓心，再點圓上的一點",
            Self::Arc => "先點起點和終點，再點弧上的一點",
            Self::Guide => "點兩個端點。只用來對齊或當旋轉軸，不算輪廓",
        }
    }

    fn icon(self) -> Icon {
        match self {
            Self::Select => Icon::Select,
            Self::Line => Icon::Line,
            Self::Rectangle => Icon::Rectangle,
            Self::Circle => Icon::Circle,
            Self::Arc => Icon::Arc,
            Self::Guide => Icon::Guide,
        }
    }

    /// 要點幾個位置。
    fn count(self) -> usize {
        match self {
            Self::Select => 0,
            Self::Arc => 3,
            _ => 2,
        }
    }
}

impl Relation {
    const ALL: [Self; 9] = [Self::Horizontal, Self::Vertical, Self::Parallel, Self::Perpendicular, Self::Equal, Self::Tangent, Self::Concentric, Self::Coincident, Self::Fix];

    fn name(self) -> &'static str {
        match self {
            Self::Horizontal => "水平",
            Self::Vertical => "垂直",
            Self::Parallel => "平行",
            Self::Perpendicular => "互相垂直",
            Self::Equal => "相等",
            Self::Tangent => "相切",
            Self::Concentric => "同心",
            Self::Coincident => "重合",
            Self::Fix => "固定點",
        }
    }

    /// 要先選什麼。
    fn needs(self) -> &'static str {
        match self {
            Self::Horizontal | Self::Vertical => "先選一條以上的直線",
            Self::Parallel | Self::Perpendicular => "先選兩條直線",
            Self::Equal => "先選兩條直線，或兩個圓或圓弧",
            Self::Tangent => "先選兩條線，其中至少一條是圓或圓弧",
            Self::Concentric => "先選兩個圓或圓弧",
            Self::Coincident => "先選兩個點，或一個點和一條線",
            Self::Fix => "先選一個以上的點",
        }
    }

    fn icon(self) -> Icon {
        match self {
            Self::Horizontal => Icon::Horizontal,
            Self::Vertical => Icon::Vertical,
            Self::Parallel => Icon::Parallel,
            Self::Perpendicular => Icon::Perpendicular,
            Self::Equal => Icon::Equal,
            Self::Tangent => Icon::Tangent,
            Self::Concentric => Icon::Concentric,
            Self::Coincident => Icon::Coincident,
            Self::Fix => Icon::FixPoint,
        }
    }
}

impl Act {
    fn groups() -> [(&'static str, Vec<Self>); 4] {
        // 完成放在最左邊，視窗窄的時候也看得到。
        [("結束", vec![Self::Finish, Self::Cancel]), ("畫圖", Pen::ALL.map(Self::Pen).to_vec()), ("限制條件", Relation::ALL.map(Self::Relation).to_vec()),
            ("編輯草圖", vec![Self::Delete, Self::Undo])]
    }

    fn name(self) -> &'static str {
        match self {
            Self::Pen(p) => p.name(),
            Self::Relation(r) => r.name(),
            Self::Delete => "刪除線條",
            Self::Undo => "復原一步",
            Self::Finish => "完成草圖",
            Self::Cancel => "取消草圖",
        }
    }

    fn help(self) -> &'static str {
        match self {
            Self::Pen(p) => p.help(),
            Self::Relation(_) => "讓選取的線或點保持這個關係，之後改尺寸也不會變",
            Self::Delete => "刪除選取的線條（Delete）",
            Self::Undo => "回到上一步（⌘ 或 Ctrl+Z）",
            Self::Finish => "接著設定深度或角度",
            Self::Cancel => "放棄這次的修改",
        }
    }

    fn icon(self) -> Icon {
        match self {
            Self::Pen(p) => p.icon(),
            Self::Relation(r) => r.icon(),
            Self::Delete => Icon::Delete,
            Self::Undo => Icon::Undo,
            Self::Finish => Icon::Finish,
            Self::Cancel => Icon::Cancel,
        }
    }
}

impl Draft {
    pub fn new(sketch: Sketch, edges: Vec<(Vec<P2>, bool)>) -> Self {
        let pen = if sketch.curves.is_empty() { Pen::Line } else { Pen::Select };
        let mut new = Self {
            original: sketch.clone(), sketch, edges, undo: Vec::new(), pen, clicks: Vec::new(), chosen: Vec::new(), held: None, freedom: Freedom::default(),
            outlines: Vec::new(), loose: Vec::new(), problem: None, typed: [0.0; 2], window: Window { center: [0.0; 2], scale: 0.0 },
        };
        new.refresh();
        new
    }

    pub fn sketch(&self) -> &Sketch {
        &self.sketch
    }

    /// 打開之後有沒有改過。
    pub fn changed(&self) -> bool {
        self.sketch != self.original
    }

    /// 能不能拿來做實體；不能時是原因。
    pub fn ready(&self) -> Result<(), String> {
        if self.sketch.curves.iter().all(|c| c.guide) {
            Err("還沒畫輪廓".into())
        } else if !self.loose.is_empty() {
            Err(format!("輪廓沒有封閉，有 {} 個端點沒有接起來，畫布上用紅圈標示", self.loose.len()))
        } else if self.outlines.is_empty() {
            Err("找不到封閉的輪廓，線條可能互相穿過，請檢查".into())
        } else {
            Ok(())
        }
    }

    /// 草圖改變後，重算自由度、輪廓與線頭。
    fn refresh(&mut self) {
        match self.sketch.solve() {
            Ok(freedom) => self.freedom = freedom,
            Err(e) => self.problem = Some(e.to_string()),
        }
        self.outlines = self.sketch.regions().map(|all| all.iter().map(|r| r.outlines()).collect()).unwrap_or_default();
        self.loose = self.sketch.loose_ends();
    }

    /// 記住目前的草圖，之後可以復原。
    fn record(&mut self) {
        if self.undo.last() != Some(&self.sketch) {
            self.undo.push(self.sketch.clone());
        }
    }

    fn undo(&mut self) {
        // 圖形點到一半時，先退回上一次點的位置。
        if self.clicks.pop().is_some() {
            return;
        }
        while let Some(old) = self.undo.pop() {
            if old != self.sketch {
                self.sketch = old;
                break;
            }
        }
        self.chosen.clear();
        self.problem = None;
        self.refresh();
    }

    fn can_undo(&self) -> bool {
        !self.clicks.is_empty() || !self.undo.is_empty()
    }

    fn stop(&mut self) {
        self.clicks.clear();
        self.chosen.clear();
    }

    fn choose_pen(&mut self, pen: Pen) {
        self.pen = pen;
        self.stop();
        self.problem = None;
    }

    fn delete(&mut self) {
        let curves: Vec<usize> = self.chosen.iter().filter_map(|t| if let Thing::Curve(c) = t { Some(*c) } else { None }).collect();
        if curves.is_empty() {
            return;
        }
        self.record();
        self.sketch.remove_curves(&curves);
        self.stop();
        self.problem = None;
        self.refresh();
    }

    fn blocked(&self, act: Act) -> Option<String> {
        match act {
            Act::Relation(r) if self.rules(r).is_empty() => Some(r.needs().into()),
            Act::Delete if !self.chosen.iter().any(|t| matches!(t, Thing::Curve(_))) => Some("先選線條".into()),
            Act::Undo if !self.can_undo() => Some("沒有可以復原的步驟".into()),
            Act::Finish => self.ready().err(),
            _ => None,
        }
    }

    // ---- 對齊 ----

    fn is_line(&self, curve: usize) -> bool {
        matches!(self.sketch.curves[curve].curve, Curve::Line { .. })
    }

    /// 有用到的點，加上原點。
    fn points(&self) -> impl Iterator<Item = (usize, P2)> + '_ {
        self.sketch.points.iter().copied().enumerate()
    }

    /// 滑鼠在 `p` 時會點到的位置。`reach` 是 mm。
    fn snap(&self, p: P2, reach: f64) -> Spot {
        if let Some((i, at, _)) = self.points().map(|(i, q)| (i, q, gap(p, q))).filter(|x| x.2 <= reach).min_by(|a, b| a.2.total_cmp(&b.2)) {
            return Spot { at, snap: Snap::Point(i) };
        }
        let corners = self.edges.iter().flat_map(|(line, _)| [line.first(), line.last()]).flatten();
        if let Some((at, _)) = corners.map(|&q| (q, gap(p, q))).filter(|x| x.1 <= reach).min_by(|a, b| a.1.total_cmp(&b.1)) {
            return Spot { at, snap: Snap::Corner };
        }
        let step = self.window.step();
        let mut grid = p.map(|c| tidy((c / step).round() * step));
        // 快要水平或垂直時，對齊上一個點。
        if let (Some(last), Pen::Line | Pen::Guide) = (self.clicks.last(), self.pen) {
            for i in 0..2 {
                if (p[i] - last.at[i]).abs() <= reach {
                    grid[i] = last.at[i];
                }
            }
        }
        if let Some((c, at)) = self.curve_near(grid, 1e-9 + 0.5 * reach) {
            // 格線的交點剛好在線上，或就在旁邊。
            let on = self.sketch.curve_point(c, at);
            return Spot { at: on, snap: Snap::Curve(c) };
        }
        if let Some((c, at)) = self.curve_near(p, reach) {
            return Spot { at: self.sketch.curve_point(c, at), snap: Snap::Curve(c) };
        }
        Spot { at: grid, snap: Snap::Free }
    }

    /// 最近的線條，以及線上的位置（0 到 1）。
    fn curve_near(&self, p: P2, reach: f64) -> Option<(usize, f64)> {
        (0..self.sketch.curves.len()).map(|c| (c, self.sketch.nearest(c, p))).filter(|x| x.1.1 <= reach)
            .min_by(|a, b| a.1.1.total_cmp(&b.1.1)).map(|(c, (at, _))| (c, at))
    }

    /// 輸入的座標，剛好在某個點上時就用那個點。
    fn exact(&self, at: P2) -> Spot {
        let point = self.points().find(|(_, q)| gap(at, *q) < 1e-9);
        Spot { at, snap: point.map_or(Snap::Free, |(i, _)| Snap::Point(i)) }
    }

    // ---- 畫圖 ----

    /// 把點到的位置變成草圖的點。
    fn place(&mut self, spot: Spot) -> usize {
        let Spot { at, snap } = spot;
        if let Snap::Point(p) = snap {
            return p;
        }
        // 同一個圖形裡剛加的點可能就在這裡。
        if let Snap::Point(p) = self.exact(at).snap {
            return p;
        }
        let p = self.sketch.add_point(at);
        match snap {
            Snap::Corner => self.sketch.rules.push(Rule::Fix { p }),
            Snap::Curve(curve) => { let _ = self.sketch.add_rule(Rule::OnCurve { p, curve }); }
            _ => {}
        }
        p
    }

    /// 用目前的筆點一下。點滿了就畫出來。
    fn click(&mut self, spot: Spot) {
        self.problem = None;
        if let Some(last) = self.clicks.last() && gap(last.at, spot.at) < 1e-9 {
            // 連續畫線時，在同一個地方再點一下就停止。
            if self.pen == Pen::Line {
                self.stop();
            } else {
                self.problem = Some("和上一個點重疊，請點別的位置".into());
            }
            return;
        }
        self.clicks.push(spot);
        if self.clicks.len() < self.pen.count() {
            return;
        }
        let clicks = std::mem::take(&mut self.clicks);
        self.record();
        match self.draw(&clicks) {
            Ok(made) => {
                self.chosen = made.iter().map(|&c| Thing::Curve(c)).collect();
                if self.pen == Pen::Line && !matches!(spot.snap, Snap::Point(_)) {
                    self.clicks = vec![self.exact(spot.at)];
                }
                self.refresh();
            }
            Err(why) => {
                self.undo.pop();
                self.problem = Some(why.into());
            }
        }
    }

    /// 畫出來的線條，要標尺寸的排前面。
    fn draw(&mut self, clicks: &[Spot]) -> Result<Vec<usize>, &'static str> {
        let (from, to) = (clicks[0].at, clicks[1].at);
        match self.pen {
            Pen::Select => Ok(Vec::new()),
            Pen::Line | Pen::Guide => {
                let (a, b) = (self.place(clicks[0]), self.place(clicks[1]));
                let line = self.sketch.add(Curve::Line { a, b });
                self.sketch.curves[line].guide = self.pen == Pen::Guide;
                // 畫得剛好水平或垂直，就保持下去。已經確定的不必再加。
                if from[1] == to[1] {
                    let _ = self.sketch.add_rule(Rule::Horizontal { line });
                } else if from[0] == to[0] {
                    let _ = self.sketch.add_rule(Rule::Vertical { line });
                }
                Ok(vec![line])
            }
            Pen::Rectangle => {
                if (from[0] - to[0]).abs() < 1e-9 || (from[1] - to[1]).abs() < 1e-9 {
                    return Err("長方形的兩個對角不能在同一條水平線或垂直線上");
                }
                let (p, q) = (self.place(clicks[0]), self.place(clicks[1]));
                let lines = self.sketch.add_rectangle(p, q);
                Ok(vec![lines[0], lines[1]])
            }
            Pen::Circle => {
                let center = self.place(clicks[0]);
                let curve = self.sketch.add(Curve::Circle { center, radius: gap(from, to) });
                if let Snap::Point(p) = clicks[1].snap {
                    let _ = self.sketch.add_rule(Rule::OnCurve { p, curve });
                }
                Ok(vec![curve])
            }
            Pen::Arc => {
                let before = self.sketch.clone();
                let (a, b) = (self.place(clicks[0]), self.place(clicks[1]));
                let arc = self.sketch.add_arc(a, b, clicks[2].at);
                if arc.is_none() {
                    self.sketch = before;
                }
                arc.map(|c| vec![c]).ok_or("三個點在同一條直線上，畫不出圓弧")
            }
        }
    }

    /// 點選線或點。最多兩個時才能標尺寸，但限制條件可以選更多。
    fn pick(&mut self, p: P2, reach: f64) {
        self.problem = None;
        let thing = self.points().map(|(i, q)| (i, gap(p, q))).filter(|x| x.1 <= reach).min_by(|a, b| a.1.total_cmp(&b.1)).map(|x| Thing::Point(x.0))
            .or_else(|| self.curve_near(p, reach).map(|x| Thing::Curve(x.0)));
        match thing {
            None => self.chosen.clear(),
            Some(t) => match self.chosen.iter().position(|&c| c == t) {
                Some(i) => { self.chosen.remove(i); }
                None => self.chosen.push(t),
            },
        }
    }

    // ---- 條件與尺寸 ----

    /// 這個關係套用在選取的東西上，是哪些條件。不適用就是空的。
    fn rules(&self, relation: Relation) -> Vec<Rule> {
        let line = |c: usize| self.is_line(c);
        let curves: Vec<usize> = self.chosen.iter().filter_map(|t| if let Thing::Curve(c) = t { Some(*c) } else { None }).collect();
        let points: Vec<usize> = self.chosen.iter().filter_map(|t| if let Thing::Point(p) = t { Some(*p) } else { None }).collect();
        let only_curves = points.is_empty() && !curves.is_empty();
        match (relation, &curves[..], &points[..]) {
            (Relation::Horizontal, all, _) if only_curves && all.iter().all(|&c| line(c)) => all.iter().map(|&line| Rule::Horizontal { line }).collect(),
            (Relation::Vertical, all, _) if only_curves && all.iter().all(|&c| line(c)) => all.iter().map(|&line| Rule::Vertical { line }).collect(),
            (Relation::Parallel, &[a, b], []) if line(a) && line(b) => vec![Rule::Parallel { a, b }],
            (Relation::Perpendicular, &[a, b], []) if line(a) && line(b) => vec![Rule::Perpendicular { a, b }],
            (Relation::Equal, &[a, b], []) if line(a) == line(b) => vec![Rule::Equal { a, b }],
            (Relation::Tangent, &[a, b], []) if !(line(a) && line(b)) => vec![Rule::Tangent { a, b }],
            (Relation::Concentric, &[a, b], []) if !line(a) && !line(b) => vec![Rule::Concentric { a, b }],
            (Relation::Coincident, [], &[p, q]) => vec![Rule::Coincident { p, q }],
            (Relation::Coincident, &[curve], &[p]) => vec![Rule::OnCurve { p, curve }],
            (Relation::Fix, [], all) => all.iter().filter(|&&p| p != ORIGIN).map(|&p| Rule::Fix { p }).collect(),
            _ => Vec::new(),
        }
    }

    fn relate(&mut self, relation: Relation) {
        self.record();
        self.problem = None;
        for rule in self.rules(relation) {
            if let Err(e) = self.sketch.add_rule(rule) {
                self.problem = Some(e.to_string());
            }
        }
        if self.problem.is_none() {
            self.chosen.clear();
        }
        self.refresh();
    }

    /// 選取的東西可以標哪些尺寸，數值是現在的大小。
    fn dimensions(&self) -> Vec<Rule> {
        let s = &self.sketch;
        let ends = |c: usize| (s.curve_point(c, 0.0), s.curve_point(c, 1.0));
        let along = |c: usize| { let (p, q) = ends(c); [q[0] - p[0], q[1] - p[1]] };
        let off = |p: P2, line: usize| {
            let (a, d) = (ends(line).0, along(line));
            (d[0] * (p[1] - a[1]) - d[1] * (p[0] - a[0])).abs() / d[0].hypot(d[1])
        };
        let single = |c: usize| match s.curves[c].curve {
            Curve::Line { .. } => vec![Rule::Length { line: c, value: gap(ends(c).0, ends(c).1) }],
            _ => s.radius(c).map(|r| vec![Rule::Radius { curve: c, value: r }, Rule::Diameter { curve: c, value: 2.0 * r }]).unwrap_or_default(),
        };
        let mut out = match self.chosen[..] {
            [Thing::Curve(c)] => single(c),
            [Thing::Curve(a), Thing::Curve(b)] => {
                let mut all = [single(a), single(b)].concat();
                if self.is_line(a) && self.is_line(b) {
                    let (u, v) = (along(a), along(b));
                    let turn = (u[0] * v[1] - u[1] * v[0]).abs().atan2(u[0] * v[0] + u[1] * v[1]).to_degrees();
                    if (turn - 90.0).abs() < 0.01 {
                        // 直角用「互相垂直」就好，不必標尺寸。
                    } else if (0.01..179.99).contains(&turn) {
                        // 習慣上標比較小的那個角。
                        let flip = turn > 90.0;
                        all.push(Rule::Angle { a, b, value: if flip { 180.0 - turn } else { turn }, flip });
                    } else if let Curve::Line { a: p, .. } = s.curves[a].curve {
                        all.push(Rule::PointLine { p, line: b, value: off(s.points[p], b) });
                    }
                }
                all
            }
            [Thing::Point(p), Thing::Point(q)] => {
                let (a, b) = (s.points[p], s.points[q]);
                vec![Rule::Distance { p, q, value: gap(a, b) }, Rule::DistanceX { p, q, value: (a[0] - b[0]).abs() }, Rule::DistanceY { p, q, value: (a[1] - b[1]).abs() }]
            }
            // 選一個點時，標它離原點多遠。
            [Thing::Point(q)] if q != ORIGIN => {
                let at = s.points[q];
                vec![Rule::DistanceX { p: ORIGIN, q, value: at[0].abs() }, Rule::DistanceY { p: ORIGIN, q, value: at[1].abs() }]
            }
            [Thing::Point(p), Thing::Curve(line)] | [Thing::Curve(line), Thing::Point(p)] => {
                if self.is_line(line) {
                    vec![Rule::PointLine { p, line, value: off(s.points[p], line) }]
                } else if let Curve::Circle { center: q, .. } | Curve::Arc { center: q, .. } = s.curves[line].curve && p != q {
                    let (a, b) = (s.points[p], s.points[q]);
                    vec![Rule::DistanceX { p, q, value: (a[0] - b[0]).abs() }, Rule::DistanceY { p, q, value: (a[1] - b[1]).abs() }]
                } else {
                    Vec::new()
                }
            }
            _ => Vec::new(),
        };
        // 距離是 0 代表已經對齊，要用重合或水平來固定。
        out.retain(|r| r.value().is_some_and(|v| v > 1e-9));
        // 已經標過的列在下面，不必再列一次。
        out.retain(|r| !self.sketch.rules.iter().any(|old| same(old, r)));
        out
    }

    fn add_dimension(&mut self, rule: Rule) {
        self.record();
        self.problem = self.sketch.add_rule(rule).err().map(|e| e.to_string());
        self.refresh();
    }

    fn set_dimension(&mut self, rule: usize, value: f64) {
        self.problem = self.sketch.set_value(rule, value).err().map(|e| e.to_string());
        self.refresh();
    }

    fn remove_rule(&mut self, rule: usize) {
        self.record();
        self.sketch.rules.remove(rule);
        self.problem = None;
        self.refresh();
    }

    // ---- 面板 ----

    fn panel(&mut self, ui: &mut Ui) {
        if let Some(why) = &self.problem {
            ui.label(RichText::new(why).color(theme::WARN));
        }
        if self.pen != Pen::Select {
            self.coordinates(ui);
        }
        self.new_dimensions(ui);
        self.dimension_list(ui);
        self.relation_list(ui);
        ui.separator();
        ui.weak(match self.freedom.left {
            _ if self.sketch.curves.is_empty() => "藍色的線還能移動，標了尺寸變成黑色就固定了".into(),
            0 => "所有線條都已經固定".into(),
            n => format!("還有 {n} 個尺寸或條件沒定。藍色的線還能移動，黑色的已經固定。沒有全部定完也可以繼續"),
        });
    }

    /// 直接輸入下一個點的座標。
    fn coordinates(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            for (name, value) in ["水平", "垂直"].into_iter().zip(&mut self.typed) {
                let label = ui.label(name).id;
                ui.add(DragValue::new(value).speed(0.5).max_decimals(4)).labelled_by(label);
            }
            if ui.button("點這個座標").on_hover_text("單位是 mm，原點在紅線與綠線的交點").clicked() {
                self.click(self.exact(self.typed));
            }
        });
    }

    fn new_dimensions(&mut self, ui: &mut Ui) {
        let options = self.dimensions();
        if self.pen == Pen::Select && self.chosen.is_empty() {
            ui.weak("在畫布上點線或點，這裡就會列出可以標的尺寸");
        }
        if options.is_empty() {
            return;
        }
        ui.label(RichText::new("選取的大小").strong());
        for (i, rule) in options.into_iter().enumerate() {
            ui.push_id(("new", i), |ui| ui.horizontal(|ui| {
                let label = ui.label(kind_name(&rule)).id;
                let mut value = rule.value().map_or(0.0, tidy);
                // 打字時要等按 Enter 才算，不然打到一半就會動。
                let r = ui.add(field(&mut value, &rule)).labelled_by(label);
                if ui.button("標上").on_hover_text("固定成這個大小").clicked() {
                    self.add_dimension(rule);
                } else if r.changed() && !r.dragged() {
                    let mut rule = rule;
                    if let Some(v) = rule.value_mut() {
                        *v = value;
                    }
                    self.add_dimension(rule);
                }
            }));
        }
    }

    fn dimension_list(&mut self, ui: &mut Ui) {
        let all: Vec<(usize, Rule)> = self.sketch.rules.iter().copied().enumerate().filter(|r| r.1.value().is_some()).collect();
        if all.is_empty() {
            return;
        }
        ui.label(RichText::new("已標的尺寸").strong());
        let mut remove = None;
        for (i, rule) in all {
            ui.push_id(("old", i), |ui| ui.horizontal(|ui| {
                if ui.small_button("刪除").clicked() {
                    remove = Some(i);
                }
                let label = ui.add(Label::new(kind_name(&rule)).sense(Sense::click())).on_hover_text("點一下，在畫布上標出來");
                if label.clicked() {
                    self.show(&rule);
                }
                let mut value = rule.value().map_or(0.0, tidy);
                let r = ui.add(field(&mut value, &rule)).labelled_by(label.id);
                if r.drag_started() || r.changed() && !r.dragged() {
                    self.record();
                }
                if r.changed() {
                    self.set_dimension(i, value);
                }
            }));
        }
        if let Some(i) = remove {
            self.remove_rule(i);
        }
    }

    fn relation_list(&mut self, ui: &mut Ui) {
        let all: Vec<(usize, Rule)> = self.sketch.rules.iter().copied().enumerate().filter(|r| r.1.value().is_none()).collect();
        if all.is_empty() {
            return;
        }
        let mut remove = None;
        egui::CollapsingHeader::new(format!("限制條件（{} 個）", all.len())).id_salt("relations").show(ui, |ui| for (i, rule) in all {
            ui.push_id(i, |ui| ui.horizontal(|ui| {
                if ui.small_button("刪除").clicked() {
                    remove = Some(i);
                }
                if ui.add(Label::new(kind_name(&rule)).sense(Sense::click())).on_hover_text("點一下，在畫布上標出來").clicked() {
                    self.show(&rule);
                }
            }));
        });
        if let Some(i) = remove {
            self.remove_rule(i);
        }
    }

    /// 選取這個條件用到的東西，畫布上就會標出來。
    fn show(&mut self, rule: &Rule) {
        self.choose_pen(Pen::Select);
        let (points, curves) = rule.uses();
        self.chosen = points.into_iter().map(Thing::Point).chain(curves.into_iter().map(Thing::Curve)).collect();
    }

    // ---- 畫布 ----

    fn canvas(&mut self, ui: &mut Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        response.widget_info(|| WidgetInfo::labeled(Role::Canvas, true, "草圖畫布"));
        if rect.width() < 1.0 || rect.height() < 1.0 {
            return;
        }
        if self.window.scale == 0.0 {
            self.fit(rect);
        }
        let mouse = response.hover_pos().map(|p| (p, self.window.to_plane(rect, p)));
        let reach = f64::from(REACH) / self.window.scale;
        if response.drag_started_by(PointerButton::Primary) && self.pen == Pen::Select && !ui.input(|i| i.modifiers.shift) {
            let from = ui.input(|i| i.pointer.press_origin()).map(|p| self.window.to_plane(rect, p));
            self.held = from.and_then(|p| self.points().filter(|&(i, q)| i != ORIGIN && gap(p, q) <= reach)
                .min_by(|a, b| gap(p, a.1).total_cmp(&gap(p, b.1))).map(|x| x.0));
            if self.held.is_some() {
                self.record();
            }
        }
        if response.dragged() {
            match (self.held, response.interact_pointer_pos()) {
                (Some(point), Some(p)) => {
                    let p = self.window.to_plane(rect, p);
                    let step = self.window.step();
                    if self.sketch.drag(point, p.map(|c| tidy((c / step).round() * step))) {
                        self.refresh();
                    }
                }
                _ => {
                    let d = response.drag_delta();
                    self.window.center[0] -= f64::from(d.x) / self.window.scale;
                    self.window.center[1] += f64::from(d.y) / self.window.scale;
                }
            }
        }
        if response.drag_stopped() {
            self.held = None;
        }
        if response.clicked() && let Some(p) = response.interact_pointer_pos() {
            let p = self.window.to_plane(rect, p);
            if self.pen == Pen::Select {
                self.pick(p, reach);
            } else {
                self.click(self.snap(p, reach));
            }
        }
        if response.secondary_clicked() {
            self.stop();
        }
        if let Some((_, at)) = mouse {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta().y, i.zoom_delta()));
            let factor = f64::from(pinch) * (f64::from(scroll) * 0.003).exp();
            if factor != 1.0 {
                self.window.zoom(factor, at);
            }
        }
        let spot = mouse.filter(|_| self.pen != Pen::Select).map(|(_, p)| self.snap(p, reach));
        self.paint(&ui.painter_at(rect), rect, spot);
        let corner = Rect::from_min_size(pos2(rect.right() - 60.0, rect.top() + 8.0), vec2(52.0, 24.0));
        if ui.put(corner, Button::new("全部")).on_hover_text("縮放到看得到整個草圖").clicked() {
            self.fit(rect);
        }
    }

    fn fit(&mut self, rect: Rect) {
        let drawn = (0..self.sketch.curves.len()).flat_map(|c| self.sketch.curve_samples(c));
        self.window = Window::fit(drawn.chain(self.edges.iter().flat_map(|e| e.0.iter().copied())), rect.size());
    }

    fn paint(&self, painter: &Painter, rect: Rect, spot: Option<Spot>) {
        let to = |p: P2| self.window.to_screen(rect, p);
        painter.rect_filled(rect, 0.0, Color32::from_rgb(250, 251, 253));
        self.paint_grid(painter, rect);
        for (line, on) in &self.edges {
            let color = if *on { Color32::from_rgb(120, 132, 148) } else { Color32::from_rgb(200, 207, 216) };
            painter.line(line.iter().map(|&p| to(p)).collect(), (if *on { 2.0 } else { 1.0 }, color));
        }
        for outlines in &self.outlines {
            let rings: Vec<Vec<Pos2>> = outlines.iter().map(|o| o.iter().map(|&p| to(p)).collect()).collect();
            for segment in hatch(&rings, rect) {
                painter.line_segment(segment, (1.0, Color32::from_rgb(168, 200, 236)));
            }
        }
        for (i, c) in self.sketch.curves.iter().enumerate() {
            let line: Vec<Pos2> = self.sketch.curve_samples(i).into_iter().map(to).collect();
            let color = if self.chosen.contains(&Thing::Curve(i)) {
                CHOSEN
            } else if self.freedom.settled.get(i).copied().unwrap_or(false) {
                theme::INK
            } else {
                theme::ACCENT
            };
            if c.guide {
                painter.extend(Shape::dashed_line(&line, Stroke::new(1.5, color), 9.0, 5.0));
            } else {
                painter.line(line, (2.2, color));
            }
        }
        for (i, p) in self.points() {
            let chosen = self.chosen.contains(&Thing::Point(i));
            painter.circle(to(p), if chosen { 5.0 } else { 3.0 }, if chosen { CHOSEN } else { Color32::WHITE }, (1.2, if chosen { CHOSEN } else { theme::INK }));
        }
        for &p in &self.loose {
            painter.circle_stroke(to(p), 7.0, (1.8, Color32::from_rgb(210, 40, 40)));
        }
        for r in &self.sketch.rules {
            self.paint_dimension(painter, rect, r);
        }
        if let Some(spot) = spot {
            self.paint_spot(painter, rect, spot);
        }
    }

    fn paint_grid(&self, painter: &Painter, rect: Rect) {
        let step = self.window.step();
        let (lo, hi) = (self.window.to_plane(rect, rect.left_bottom()), self.window.to_plane(rect, rect.right_top()));
        for axis in 0..2 {
            for i in (lo[axis] / step).ceil() as i64..=(hi[axis] / step).floor() as i64 {
                let at = self.window.to_screen(rect, [i as f64 * step; 2]);
                let stroke = match i {
                    0 if axis == 0 => Stroke::new(1.5, Color32::from_rgb(60, 150, 80)),
                    0 => Stroke::new(1.5, Color32::from_rgb(205, 80, 70)),
                    i if i % 5 == 0 => Stroke::new(1.0, Color32::from_rgb(214, 221, 230)),
                    _ => Stroke::new(1.0, Color32::from_rgb(234, 238, 243)),
                };
                if axis == 0 { painter.vline(at.x, rect.y_range(), stroke) } else { painter.hline(rect.x_range(), at.y, stroke) };
            }
        }
        painter.text(rect.left_bottom() + vec2(8.0, -6.0), Align2::LEFT_BOTTOM, format!("一格 {} mm", tidy(step)), FontId::proportional(12.0), theme::FAINT);
    }

    /// 尺寸的數字，畫在它標的線旁邊。
    fn paint_dimension(&self, painter: &Painter, rect: Rect, rule: &Rule) {
        let Some(value) = rule.value().map(tidy) else { return };
        let s = &self.sketch;
        let to = |p: P2| self.window.to_screen(rect, p);
        let point = |p: usize| to(s.points[p]);
        let half = |a: Pos2, b: Pos2| a + 0.5 * (b - a);
        let (at, line, text) = match *rule {
            Rule::Length { line, .. } => {
                let (a, b) = (to(s.curve_point(line, 0.0)), to(s.curve_point(line, 1.0)));
                let along = (b - a).normalized();
                (half(a, b) + 15.0 * vec2(along.y, -along.x), None, value.to_string())
            }
            Rule::Distance { p, q, .. } => (half(point(p), point(q)), Some([point(p), point(q)]), value.to_string()),
            Rule::DistanceX { p, q, .. } => {
                let (a, b) = (point(p), pos2(point(q).x, point(p).y));
                (half(a, b), Some([a, b]), value.to_string())
            }
            Rule::DistanceY { p, q, .. } => {
                let (a, b) = (pos2(point(q).x, point(p).y), point(q));
                (half(a, b), Some([a, b]), value.to_string())
            }
            Rule::PointLine { p, line, .. } => {
                let on = to(s.curve_point(line, s.nearest(line, s.points[p]).0));
                (half(point(p), on), Some([point(p), on]), value.to_string())
            }
            Rule::Radius { curve, .. } => (to(s.curve_point(curve, 0.125)) + vec2(14.0, -10.0), None, format!("R{value}")),
            Rule::Diameter { curve, .. } => (to(s.curve_point(curve, 0.125)) + vec2(16.0, -10.0), None, format!("Ø{value}")),
            Rule::Angle { a, b, .. } => (half(to(s.curve_point(a, 0.5)), to(s.curve_point(b, 0.5))), None, format!("{value}°")),
            _ => return,
        };
        if let Some(line) = line {
            painter.line_segment(line, (1.0, theme::FAINT));
        }
        let galley = painter.layout_no_wrap(text, FontId::proportional(13.0), theme::INK);
        let frame = Rect::from_center_size(at, galley.size() + vec2(6.0, 2.0));
        painter.rect_filled(frame, 3.0, Color32::from_white_alpha(225));
        painter.galley(frame.center() - 0.5 * galley.size(), galley, theme::INK);
    }

    /// 滑鼠會點到的位置，以及畫到一半的圖形。
    fn paint_spot(&self, painter: &Painter, rect: Rect, spot: Spot) {
        let to = |p: P2| self.window.to_screen(rect, p);
        let at = to(spot.at);
        let stroke = Stroke::new(1.5, CHOSEN);
        for c in &self.clicks {
            painter.circle_filled(to(c.at), 4.0, CHOSEN);
        }
        let mut size = String::new();
        if let Some(first) = self.clicks.first() {
            let from = to(first.at);
            let [w, h]: P2 = std::array::from_fn(|i| tidy((spot.at[i] - first.at[i]).abs()));
            let far = tidy(gap(first.at, spot.at));
            match self.pen {
                Pen::Rectangle => {
                    painter.rect_stroke(Rect::from_two_pos(from, at), 0.0, stroke, egui::StrokeKind::Middle);
                    size = format!("{w} × {h}");
                }
                Pen::Circle => {
                    painter.circle_stroke(from, from.distance(at), stroke);
                    size = format!("R{far}");
                }
                Pen::Arc if self.clicks.len() == 2 => {
                    let mut trial = Sketch::default();
                    let (a, b) = (trial.add_point(first.at), trial.add_point(self.clicks[1].at));
                    if let Some(arc) = trial.add_arc(a, b, spot.at) {
                        painter.line(trial.curve_samples(arc).into_iter().map(to).collect(), stroke);
                        size = format!("R{}", trial.radius(arc).map_or(0.0, tidy));
                    }
                }
                _ => {
                    painter.line_segment([from, at], stroke);
                    size = format!("長 {far}");
                }
            }
        }
        let what = match spot.snap {
            Snap::Point(ORIGIN) => "原點",
            Snap::Point(_) => "點",
            Snap::Corner => "零件的角",
            Snap::Curve(_) => "線上",
            Snap::Free => "",
        };
        painter.circle_stroke(at, if spot.snap == Snap::Free { 3.5 } else { 7.0 }, stroke);
        let text = format!("({}, {})　{size}　{what}", tidy(spot.at[0]), tidy(spot.at[1]));
        painter.text(at + vec2(12.0, 14.0), Align2::LEFT_TOP, text.trim_end_matches('　'), FontId::proportional(12.0), theme::INK);
    }
}

impl App {
    /// 畫草圖時的工具列。
    pub(super) fn draft_ribbon(&mut self, ui: &mut Ui) {
        let Some(draft) = &self.draft else { return };
        let groups: Vec<_> = Act::groups().into_iter().map(|(name, acts)| (name, acts.into_iter().map(|a| super::ribbon::Press {
            id: a, icon: a.icon(), name: a.name(), help: a.help(), selected: a == Act::Pen(draft.pen), blocked: draft.blocked(a),
        }).collect())).collect();
        if let Some(act) = super::ribbon::buttons(ui, &groups) {
            self.act(act);
        }
    }

    fn act(&mut self, act: Act) {
        let Some(draft) = &mut self.draft else { return };
        match act {
            Act::Pen(pen) => {
                draft.choose_pen(pen);
                self.message = pen.help().into();
            }
            Act::Relation(r) => draft.relate(r),
            Act::Delete => draft.delete(),
            Act::Undo => draft.undo(),
            Act::Finish => self.finish_sketch(),
            Act::Cancel => self.cancel_sketch(),
        }
    }

    pub(super) fn draft_panel(&mut self, ui: &mut Ui) {
        ui.add_space(6.0);
        ui.heading("草圖");
        let Some(draft) = &mut self.draft else { return };
        let why = draft.ready().err();
        let done = footer(ui, |ui| primary(ui, why.is_none(), "完成，設定深度或角度").on_disabled_hover_text(why.unwrap_or_default()).clicked());
        ScrollArea::vertical().id_salt("draft").auto_shrink(false).show(ui, |ui| {
            ui.weak(draft.pen.help());
            ui.add_space(4.0);
            draft.panel(ui);
        });
        if done {
            self.finish_sketch();
        }
    }

    pub(super) fn canvas(&mut self, ui: &mut Ui) {
        // 正在打字時，這些鍵是給文字欄用的；詢問要不要存檔時也不能動到草圖。
        let typing = ui.ctx().text_edit_focused() || self.asking();
        let Some(draft) = &mut self.draft else { return };
        if !typing {
            let (escape, delete, undo) = ui.input_mut(|i| (
                i.key_pressed(Key::Escape), i.key_pressed(Key::Delete) || i.key_pressed(Key::Backspace), i.consume_key(Modifiers::COMMAND, Key::Z),
            ));
            if escape {
                draft.stop();
            }
            if delete {
                draft.delete();
            }
            if undo {
                draft.undo();
            }
        }
        draft.canvas(ui);
    }
}

fn gap(p: P2, q: P2) -> f64 {
    (p[0] - q[0]).hypot(p[1] - q[1])
}

/// 標在同一個東西上的同一種尺寸，不管數值。
fn same(a: &Rule, b: &Rule) -> bool {
    let bare = |r: &Rule| {
        let mut r = *r;
        if let Some(v) = r.value_mut() {
            *v = 0.0;
        }
        r
    };
    bare(a) == bare(b)
}

/// 尺寸的輸入欄。
fn field<'a>(value: &'a mut f64, rule: &Rule) -> DragValue<'a> {
    let (unit, top) = if rule.is_angle() { ("°", 180.0) } else { (" mm", 1e9) };
    DragValue::new(value).speed(0.5).range(1e-4..=top).max_decimals(4).suffix(unit).update_while_editing(false)
}

fn kind_name(rule: &Rule) -> String {
    match *rule {
        Rule::Horizontal { line } => format!("線 {} 水平", line + 1),
        Rule::Vertical { line } => format!("線 {} 垂直", line + 1),
        Rule::Parallel { a, b } => format!("線 {}、{} 平行", a + 1, b + 1),
        Rule::Perpendicular { a, b } => format!("線 {}、{} 互相垂直", a + 1, b + 1),
        Rule::Equal { a, b } => format!("線 {}、{} 相等", a + 1, b + 1),
        Rule::Tangent { a, b } => format!("線 {}、{} 相切", a + 1, b + 1),
        Rule::Concentric { a, b } => format!("線 {}、{} 同心", a + 1, b + 1),
        Rule::Coincident { p, q } => format!("點 {p}、{q} 重合"),
        Rule::OnCurve { p, curve } => format!("點 {p} 在線 {} 上", curve + 1),
        Rule::Fix { p } => format!("點 {p} 固定"),
        Rule::Length { line, .. } => format!("線 {} 長度", line + 1),
        Rule::Distance { .. } => "兩點距離".into(),
        Rule::DistanceX { p: ORIGIN, .. } => "離原點的水平距離".into(),
        Rule::DistanceY { p: ORIGIN, .. } => "離原點的垂直距離".into(),
        Rule::DistanceX { .. } => "水平距離".into(),
        Rule::DistanceY { .. } => "垂直距離".into(),
        Rule::PointLine { line, .. } => format!("到線 {} 的距離", line + 1),
        Rule::Radius { curve, .. } => format!("圓 {} 半徑", curve + 1),
        Rule::Diameter { curve, .. } => format!("圓 {} 直徑", curve + 1),
        Rule::Angle { a, b, .. } => format!("線 {}、{} 夾角", a + 1, b + 1),
    }
}

/// 封閉範圍裡的斜線。圈裡面的圈是洞，所以每碰到一條邊就切換裡外。
fn hatch(rings: &[Vec<Pos2>], view: Rect) -> Vec<[Pos2; 2]> {
    const EVERY: f32 = 9.0;
    // 每條斜線是 x + y = c。
    let sums = |f: fn(f32, f32) -> f32, start: f32| rings.iter().flatten().map(|p| p.x + p.y).fold(start, f);
    let (lo, hi) = (sums(f32::min, f32::INFINITY).max(view.left() + view.top()), sums(f32::max, f32::NEG_INFINITY).min(view.right() + view.bottom()));
    let mut out = Vec::new();
    // 位置固定在畫面上，平移時線才不會閃。
    let mut c = (lo / EVERY).floor() * EVERY + 0.37;
    while c < hi {
        let mut hits: Vec<f32> = rings.iter().flat_map(|r| r.windows(2)).filter_map(|w| {
            let (a, b) = (w[0].x + w[0].y - c, w[1].x + w[1].y - c);
            ((a < 0.0) != (b < 0.0)).then(|| w[0].x + a / (a - b) * (w[1].x - w[0].x))
        }).collect();
        hits.sort_by(f32::total_cmp);
        out.extend(hits.chunks_exact(2).map(|x| [pos2(x[0], c - x[0]), pos2(x[1], c - x[1])]));
        c += EVERY;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::super::tests::only;
    use super::*;
    use crate::testing::{click, painted, panel, window};
    use egui_kittest::{Harness, kittest::Queryable};
    use std::collections::BTreeSet;

    const VIEW: Rect = Rect { min: Pos2::ZERO, max: Pos2 { x: 400.0, y: 300.0 } };

    fn draft() -> Draft {
        let mut d = Draft::new(Sketch::default(), Vec::new());
        // 1 mm 是 10 點，格線間隔 1 mm。
        d.window = Window { center: [0.0; 2], scale: 10.0 };
        d
    }

    fn free(x: f64, y: f64) -> Spot {
        Spot { at: [x, y], snap: Snap::Free }
    }

    /// 用某支筆點過這些位置。
    fn drawn(pen: Pen, at: &[P2]) -> Draft {
        let mut d = draft();
        with(&mut d, pen, at);
        d
    }

    fn with(d: &mut Draft, pen: Pen, at: &[P2]) {
        d.choose_pen(pen);
        for &p in at {
            d.click(d.exact(p));
        }
        d.stop();
    }

    fn plate() -> Draft {
        drawn(Pen::Rectangle, &[[0.0, 0.0], [20.0, 10.0]])
    }

    fn rules(d: &Draft) -> Vec<Rule> {
        d.sketch.rules.clone()
    }

    #[test]
    fn window_fits_converts_and_zooms() {
        let w = Window::fit([[0.0, 0.0], [100.0, 10.0]].into_iter(), VIEW.size());
        assert_eq!((w.center, w.scale), ([50.0, 5.0], 3.2));
        assert_eq!(Window::fit(std::iter::empty(), VIEW.size()).center, [0.0; 2]);
        assert_eq!(w.to_screen(VIEW, [50.0, 5.0]), VIEW.center());
        let p = w.to_plane(VIEW, w.to_screen(VIEW, [70.0, -8.0]));
        assert!(gap(p, [70.0, -8.0]) < 1e-4);
        let mut z = w;
        z.zoom(2.0, [70.0, -8.0]);
        assert_eq!(z.scale, 6.4);
        assert!(z.to_screen(VIEW, [70.0, -8.0]).distance(w.to_screen(VIEW, [70.0, -8.0])) < 1e-3, "滑鼠下的點不動");
        z.zoom(1e-30, [0.0; 2]);
        assert!(z.scale >= 1e-3 * 0.999);
    }

    #[test]
    fn step_is_round_and_wide_enough() {
        for scale in [0.013, 0.7, 1.0, 3.2, 10.0, 47.0] {
            let step = Window { center: [0.0; 2], scale }.step();
            assert!((9.99..=26.0).contains(&(step * scale)), "{scale}：{step}");
            let lead = step / 10f64.powf(step.log10().floor() + 1e-9).max(1e-300);
            assert!([1.0, 2.0, 5.0, 10.0].iter().any(|x| (lead - x).abs() < 1e-6 || (step / nice(step) - 1.0).abs() < 1e-9));
        }
    }

    /// 介面測試和報讀軟體用名稱找按鈕，不能重複。
    #[test]
    fn every_button_has_its_own_name_and_icon() {
        let all: Vec<Act> = Act::groups().into_iter().flat_map(|g| g.1).collect();
        assert_eq!(all.len(), Pen::ALL.len() + Relation::ALL.len() + 4);
        assert_eq!(all.iter().map(|a| a.name()).collect::<BTreeSet<_>>().len(), all.len());
        assert_eq!(all.iter().map(|a| format!("{:?}", a.icon())).collect::<BTreeSet<_>>().len(), all.len());
        assert!(all.iter().all(|a| !a.help().is_empty()));
        assert!(Relation::ALL.iter().all(|r| r.needs().starts_with("先選")));
        assert_eq!(Pen::ALL.map(Pen::count), [0, 2, 2, 2, 3, 2]);
        assert!(Pen::ALL.iter().all(|p| !p.name().is_empty() && !p.help().is_empty() && Act::Pen(*p).icon() == p.icon()));
    }

    #[test]
    fn new_starts_with_a_useful_pen() {
        assert!(draft().pen == Pen::Line && !draft().changed());
        let d = Draft::new(plate().sketch().clone(), Vec::new());
        assert!(d.pen == Pen::Select && d.ready().is_ok() && !d.changed());
    }

    #[test]
    fn ready_explains_what_is_missing() {
        assert!(draft().ready().unwrap_err().contains("還沒畫"));
        assert!(drawn(Pen::Guide, &[[0.0, 0.0], [5.0, 0.0]]).ready().unwrap_err().contains("還沒畫"));
        let mut d = drawn(Pen::Line, &[[0.0, 0.0], [10.0, 0.0], [10.0, 5.0]]);
        assert!(d.ready().unwrap_err().contains("有 2 個端點"));
        with(&mut d, Pen::Line, &[[10.0, 5.0], [0.0, 0.0]]);
        assert_eq!(d.ready(), Ok(()));
    }

    #[test]
    fn snap_prefers_points_then_corners_then_curves_then_the_grid() {
        let mut d = plate();
        d.edges = vec![(vec![[-30.0, 0.0], [-30.0, 7.3]], true)];
        assert_eq!(d.snap([20.3, 9.8], 0.9).at, [20.0, 10.0]);
        assert!(matches!(d.snap([20.3, 9.8], 0.9).snap, Snap::Point(p) if p != ORIGIN));
        assert_eq!(d.snap([0.2, 0.2], 0.9).snap, Snap::Point(ORIGIN));
        assert_eq!(d.snap([-30.2, 7.1], 0.9), Spot { at: [-30.0, 7.3], snap: Snap::Corner });
        assert_eq!(d.snap([7.2, 0.3], 0.9), Spot { at: [7.0, 0.0], snap: Snap::Curve(0) });
        assert_eq!(d.snap([7.4, 5.4], 0.9), free(7.0, 5.0));
        // 斜線附近沒有格線交點時，直接對齊到線上。
        with(&mut d, Pen::Line, &[[40.0, 0.0], [47.0, 3.0]]);
        let s = d.snap([43.4, 1.5], 0.3);
        assert!(matches!(s.snap, Snap::Curve(4)) && d.sketch.nearest(4, s.at).1 < 1e-9);
    }

    #[test]
    fn snap_lines_up_with_the_previous_click() {
        let mut d = draft();
        d.click(free(-3.3, 4.7));
        assert_eq!(d.snap([8.2, 5.1], 0.9).at, [8.0, 4.7]);
        assert_eq!(d.snap([-3.0, 12.2], 0.9).at, [-3.3, 12.0]);
    }

    #[test]
    fn curve_near_and_points_find_what_is_there() {
        let d = plate();
        assert_eq!(d.curve_near([10.0, 0.4], 0.5), Some((0, 0.5)));
        assert_eq!(d.curve_near([10.0, 5.0], 0.5), None);
        assert_eq!(d.points().count(), 4);
        assert!(d.is_line(0) && !drawn(Pen::Circle, &[[0.0, 0.0], [5.0, 0.0]]).is_line(0));
        assert_eq!(d.exact([20.0, 0.0]).snap, Snap::Point(2));
        assert_eq!(d.exact([20.0, 1.0]), free(20.0, 1.0));
    }

    #[test]
    fn place_ties_points_to_what_they_snapped_to() {
        let mut d = plate();
        assert_eq!(d.place(Spot { at: [0.0; 2], snap: Snap::Point(ORIGIN) }), ORIGIN);
        let p = d.place(Spot { at: [7.0, 0.0], snap: Snap::Curve(0) });
        assert_eq!(rules(&d).last(), Some(&Rule::OnCurve { p, curve: 0 }));
        assert_eq!(d.place(free(7.0, 0.0)), p, "同一個位置不重複加點");
        let p = d.place(Spot { at: [-3.0, 0.0], snap: Snap::Corner });
        assert_eq!(rules(&d).last(), Some(&Rule::Fix { p }));
    }

    #[test]
    fn lines_continue_until_closed() {
        let mut d = draft();
        for p in [[0.0, 0.0], [10.0, 0.0], [10.0, 5.0]] {
            d.click(d.exact(p));
        }
        assert_eq!((d.sketch.curves.len(), d.clicks.len()), (2, 1), "接著畫下一條");
        assert_eq!(rules(&d), [Rule::Horizontal { line: 0 }, Rule::Vertical { line: 1 }]);
        d.click(d.exact([0.0, 0.0]));
        assert!(d.clicks.is_empty() && d.ready().is_ok(), "回到起點就停止");
        d.click(free(30.0, 0.0));
        d.click(free(30.0, 0.0));
        assert!(d.clicks.is_empty() && d.sketch.curves.len() == 3, "同一個地方點兩下就停止");
    }

    #[test]
    fn every_pen_draws_its_shape() {
        let d = plate();
        assert_eq!((d.sketch.curves.len(), &d.chosen[..]), (4, &[][..]));
        let d = drawn(Pen::Circle, &[[1.0, 1.0], [4.0, 5.0]]);
        assert!((d.sketch.radius(0).unwrap() - 5.0).abs() < 1e-9);
        let d = drawn(Pen::Arc, &[[-5.0, 0.0], [5.0, 0.0], [0.0, 5.0]]);
        assert!((d.sketch.radius(0).unwrap() - 5.0).abs() < 1e-9);
        assert!(drawn(Pen::Guide, &[[0.0, 0.0], [5.0, 0.0]]).sketch.curves[0].guide);
        let mut d = draft();
        with(&mut d, Pen::Line, &[[3.0, 4.0], [9.0, 9.0]]);
        d.choose_pen(Pen::Circle);
        d.click(free(0.0, 20.0));
        d.click(d.exact([3.0, 4.0]));
        assert!(matches!(rules(&d).last(), Some(Rule::OnCurve { curve: 1, .. })), "圓要通過點到的點");
        assert_eq!(d.chosen, [Thing::Curve(1)], "畫好就能標尺寸");
    }

    #[test]
    fn impossible_shapes_change_nothing() {
        for (pen, at, why) in [
            (Pen::Rectangle, vec![[0.0, 0.0], [5.0, 0.0]], "對角"),
            (Pen::Arc, vec![[0.0, 0.0], [5.0, 0.0], [9.0, 0.0]], "同一條直線"),
            (Pen::Circle, vec![[1.0, 1.0], [1.0, 1.0]], "重疊"),
        ] {
            let d = drawn(pen, &at);
            assert!(d.problem.as_ref().unwrap().contains(why) && !d.changed() && d.undo.is_empty(), "{pen:?}");
        }
        assert_eq!(draft().draw(&[free(0.0, 0.0); 2]), Ok(vec![0]));
    }

    #[test]
    fn undo_steps_back_through_clicks_and_shapes() {
        let mut d = plate();
        d.choose_pen(Pen::Circle);
        d.click(free(5.0, 5.0));
        d.undo();
        assert!(d.clicks.is_empty() && d.sketch.curves.len() == 4);
        d.record();
        d.record();
        assert!(d.can_undo());
        d.undo();
        assert!(!d.changed() && !d.can_undo() && d.outlines.is_empty());
    }

    #[test]
    fn delete_removes_chosen_curves() {
        let mut d = plate();
        d.delete();
        assert_eq!(d.sketch.curves.len(), 4);
        d.chosen = vec![Thing::Curve(1)];
        d.delete();
        assert_eq!((d.sketch.curves.len(), d.loose.len(), d.chosen.len()), (3, 2, 0));
    }

    #[test]
    fn blocked_tells_what_to_choose() {
        let mut d = draft();
        for (act, why) in [(Act::Undo, "沒有可以復原"), (Act::Delete, "先選線條"), (Act::Finish, "還沒畫"), (Act::Relation(Relation::Equal), "先選兩條")] {
            assert!(d.blocked(act).unwrap().contains(why));
        }
        assert_eq!(d.blocked(Act::Cancel), None);
        with(&mut d, Pen::Rectangle, &[[0.0, 0.0], [2.0, 1.0]]);
        d.chosen = vec![Thing::Curve(0), Thing::Curve(1)];
        assert!([Act::Undo, Act::Delete, Act::Finish, Act::Relation(Relation::Equal)].iter().all(|&a| d.blocked(a).is_none()));
    }

    #[test]
    fn pick_toggles_points_and_curves() {
        let mut d = plate();
        d.pick([19.8, 0.1], 0.9);
        d.pick([10.0, 0.1], 0.9);
        assert_eq!(d.chosen, [Thing::Point(2), Thing::Curve(0)]);
        d.pick([10.0, 0.1], 0.9);
        assert_eq!(d.chosen, [Thing::Point(2)]);
        d.pick([10.0, 5.0], 0.9);
        assert!(d.chosen.is_empty());
    }

    #[test]
    fn rules_depend_on_what_is_chosen() {
        let mut d = drawn(Pen::Line, &[[0.0, 0.0], [9.0, 1.0]]);
        with(&mut d, Pen::Line, &[[0.0, 5.0], [9.0, 8.0]]);
        with(&mut d, Pen::Circle, &[[20.0, 0.0], [23.0, 0.0]]);
        with(&mut d, Pen::Circle, &[[30.0, 0.0], [34.0, 0.0]]);
        let (l, m, c, e, p, o) = (Thing::Curve(0), Thing::Curve(1), Thing::Curve(2), Thing::Curve(3), Thing::Point(1), Thing::Point(ORIGIN));
        use Relation::*;
        for (chosen, fits) in [
            (vec![], vec![]),
            (vec![l], vec![Horizontal, Vertical]),
            (vec![l, m], vec![Horizontal, Vertical, Parallel, Perpendicular, Equal]),
            (vec![l, c], vec![Tangent]),
            (vec![c, e], vec![Equal, Tangent, Concentric]),
            (vec![p], vec![Fix]),
            (vec![o], vec![]),
            (vec![p, o], vec![Coincident, Fix]),
            (vec![p, c], vec![Coincident]),
        ] {
            d.chosen = chosen;
            assert_eq!(Relation::ALL.into_iter().filter(|&r| !d.rules(r).is_empty()).collect::<Vec<_>>(), fits, "{:?}", d.chosen);
        }
    }

    #[test]
    fn relate_applies_or_explains() {
        let mut d = drawn(Pen::Line, &[[0.0, 0.0], [9.0, 1.0]]);
        d.chosen = vec![Thing::Curve(0)];
        d.relate(Relation::Horizontal);
        assert!(d.problem.is_none() && d.chosen.is_empty());
        assert!(d.sketch.points[1][1].abs() < 1e-6);
        d.chosen = vec![Thing::Curve(0)];
        d.relate(Relation::Horizontal);
        assert!(d.problem.as_ref().unwrap().contains("已經有") && d.chosen.len() == 1);
    }

    #[test]
    fn dimensions_measure_the_selection() {
        let mut d = plate();
        with(&mut d, Pen::Line, &[[30.0, 0.0], [33.0, 4.0]]);
        with(&mut d, Pen::Circle, &[[50.0, 10.0], [53.0, 10.0]]);
        let point = |d: &Draft, at: P2| match d.exact(at).snap { Snap::Point(p) => p, _ => panic!() };
        let (q, start, center) = (point(&d, [20.0, 10.0]), point(&d, [30.0, 0.0]), point(&d, [50.0, 10.0]));
        let mut values = |chosen: Vec<Thing>| { d.chosen = chosen; d.dimensions().iter().map(|r| tidy(r.value().unwrap())).collect::<Vec<_>>() };
        assert_eq!(values(vec![Thing::Curve(0)]), [20.0]);
        assert_eq!(values(vec![Thing::Curve(5)]), [3.0, 6.0]);
        assert_eq!(values(vec![Thing::Curve(0), Thing::Curve(1)]), [20.0, 10.0], "直角不必標");
        assert_eq!(values(vec![Thing::Curve(0), Thing::Curve(2)]), [20.0, 20.0, 10.0], "平行線標間距");
        assert_eq!(values(vec![Thing::Curve(0), Thing::Curve(4)]), [20.0, 5.0, 53.1301]);
        assert_eq!(values(vec![Thing::Point(q)]), [20.0, 10.0]);
        assert_eq!(values(vec![Thing::Point(start), Thing::Point(ORIGIN)]), [30.0, 30.0], "0 不能標");
        assert_eq!(values(vec![Thing::Point(q), Thing::Curve(0)]), [10.0]);
        assert_eq!(values(vec![Thing::Point(q), Thing::Curve(5)]), [30.0]);
        assert!(values(vec![Thing::Point(center), Thing::Curve(5)]).is_empty() && values(vec![Thing::Point(ORIGIN)]).is_empty());
        d.chosen = vec![Thing::Curve(0)];
        d.add_dimension(Rule::Length { line: 0, value: 25.0 });
        assert!(d.dimensions().is_empty(), "標過的不再列");
    }

    #[test]
    fn dimensions_can_be_added_changed_and_removed() {
        let mut d = plate();
        d.add_dimension(Rule::Length { line: 0, value: 25.0 });
        let at = d.sketch.rules.len() - 1;
        d.set_dimension(at, 30.0);
        assert!((d.sketch.points[2][0] - 30.0).abs() < 1e-6);
        d.set_dimension(at, -1.0);
        assert!(d.problem.is_some() && d.sketch.rules[at].value() == Some(30.0));
        d.remove_rule(at);
        assert!(d.problem.is_none() && d.sketch.rules.len() == at);
        d.show(&Rule::PointLine { p: 1, line: 2, value: 1.0 });
        assert_eq!((d.pen, &d.chosen[..]), (Pen::Select, &[Thing::Point(1), Thing::Curve(2)][..]));
    }

    fn enter(h: &mut Harness<Draft>, label: &str, value: &str) {
        let at = h.get_by_role_and_label(Role::SpinButton, label).rect().center();
        h.hover_at(at);
        h.drag_at(at);
        h.drop_at(at);
        h.run();
        h.key_press_modifiers(Modifiers::COMMAND, Key::A);
        h.event(egui::Event::Text(value.into()));
        h.key_press(Key::Enter);
        h.run();
    }

    #[test]
    fn panel_types_coordinates_and_dimensions() {
        let mut h = panel([420.0, 700.0], |ui, d: &mut Draft| d.panel(ui), draft());
        h.state_mut().choose_pen(Pen::Rectangle);
        h.run();
        h.get_by_label_contains("標了尺寸變成黑色");
        for (u, v) in [("0", "0"), ("20", "10")] {
            enter(&mut h, "水平", u);
            enter(&mut h, "垂直", v);
            click(&mut h, "點這個座標");
        }
        h.get_by_label_contains("還有 2 個尺寸");
        enter(&mut h, "線 1 長度", "25");
        enter(&mut h, "線 1 長度", "35");
        click(&mut h, "標上");
        h.get_by_label("所有線條都已經固定");
        assert!(gap(h.state().sketch.points[2], [35.0, 10.0]) < 1e-6 || gap(h.state().sketch.points[1], [35.0, 10.0]) < 1e-6);
        // 名稱在數字欄的左邊，用滑鼠點。
        let field = h.get_by_role_and_label(Role::SpinButton, "線 2 長度").rect();
        let at = field.left_center() - vec2(20.0, 0.0);
        h.hover_at(at);
        h.drag_at(at);
        h.drop_at(at);
        h.run();
        assert_eq!(h.state().chosen, [Thing::Curve(1)]);
        h.get_all_by_label("刪除").next().unwrap().click();
        h.run();
        h.get_by_label_contains("還有 1 個尺寸");
        click(&mut h, "限制條件（4 個）");
        click(&mut h, "線 1 水平");
        assert_eq!(h.state().chosen, [Thing::Curve(0)]);
        h.state_mut().stop();
        h.run();
        h.get_by_label_contains("在畫布上點線或點");
    }

    #[test]
    fn lists_are_hidden_when_there_is_nothing() {
        let mut h = panel([400.0, 300.0], |ui, d: &mut Draft| { d.new_dimensions(ui); d.dimension_list(ui); d.relation_list(ui) }, draft());
        h.run();
        assert!(h.query_by_label("選取的大小").is_none() && h.query_by_label("已標的尺寸").is_none() && h.query_by_label_contains("限制條件").is_none());
        let mut h = panel([400.0, 300.0], |ui, d: &mut Draft| d.coordinates(ui), draft());
        h.run();
        click(&mut h, "點這個座標");
        assert_eq!(h.state().clicks.len(), 1);
    }

    fn board(d: Draft) -> Harness<'static, Draft> {
        let mut h = panel([400.0, 300.0], |ui, d: &mut Draft| d.canvas(ui), d);
        h.run();
        h
    }

    fn spot(h: &Harness<Draft>, p: P2) -> Pos2 {
        h.state().window.to_screen(h.get_by_label("草圖畫布").rect(), p)
    }

    fn tap(h: &mut Harness<Draft>, p: P2) {
        let at = spot(h, p);
        h.hover_at(at);
        h.drag_at(at);
        h.drop_at(at);
        h.run();
    }

    #[test]
    fn canvas_draws_with_the_mouse() {
        let mut h = board(draft());
        h.state_mut().choose_pen(Pen::Rectangle);
        tap(&mut h, [0.1, 0.1]);
        tap(&mut h, [8.2, 5.1]);
        assert_eq!(h.state().sketch.curves.len(), 4);
        assert!(h.state().points().any(|(_, p)| gap(p, [8.0, 5.0]) < 1e-9));
        h.state_mut().choose_pen(Pen::Select);
        tap(&mut h, [4.0, 5.1]);
        assert_eq!(h.state().chosen, [Thing::Curve(2)]);
    }

    #[test]
    fn canvas_drags_points_and_pans() {
        let mut d = plate();
        d.choose_pen(Pen::Select);
        d.window = Window { center: [5.0, 5.0], scale: 10.0 };
        let mut h = board(d);
        let mut slide = |from: P2, to: P2| {
            let (from, to) = (spot(&h, from), spot(&h, to));
            h.hover_at(from);
            h.drag_at(from);
            h.run();
            h.hover_at(to);
            h.run();
            h.drop_at(to);
            h.run();
            (h.state().window.center, h.state().sketch.points[1])
        };
        let (center, corner) = slide([20.0, 10.0], [22.0, 13.0]);
        assert!(gap(corner, [22.0, 13.0]) < 1e-6 && center == [5.0, 5.0], "{corner:?}");
        let (center, corner) = slide([5.0, 5.0], [8.0, 5.0]);
        assert!(gap(corner, [22.0, 13.0]) < 1e-6 && (center[0] - 2.0).abs() < 0.05, "{center:?}");
        click(&mut h, "全部");
        assert!(gap(h.state().window.center, [11.0, 6.5]) < 1e-6);
        assert!(h.state().held.is_none() && h.state().can_undo());
    }

    #[test]
    fn paint_shows_sizes_and_the_grid() {
        let mut d = plate();
        with(&mut d, Pen::Circle, &[[30.0, 5.0], [32.0, 5.0]]);
        for r in [
            Rule::Length { line: 0, value: 20.0 }, Rule::Radius { curve: 4, value: 2.0 }, Rule::DistanceX { p: ORIGIN, q: 4, value: 30.0 },
        ] {
            d.add_dimension(r);
        }
        d.window = Window { center: [15.0, 5.0], scale: 9.0 };
        d.edges = vec![(vec![[0.0, 0.0], [9.0, 9.0]], true), (vec![[0.0, 0.0], [9.0, 0.0]], false)];
        let texts = painted(&board(d));
        for want in ["20", "R2", "30", "一格 2 mm"] {
            assert!(texts.iter().any(|t| t == want), "{want} 不在 {texts:?}");
        }
    }

    #[test]
    fn paint_dimension_covers_every_kind() {
        let mut d = plate();
        with(&mut d, Pen::Circle, &[[30.0, 5.0], [32.0, 5.0]]);
        let text = |r: Rule| {
            let mut output = egui::Context::default().run_ui(Default::default(), |ui| d.paint_dimension(ui.painter(), VIEW, &r));
            output.textures_delta.clear();
            output.shapes.iter().find_map(|s| if let Shape::Text(t) = &s.shape { Some(t.galley.text().to_string()) } else { None })
        };
        for (rule, want) in [
            (Rule::Distance { p: 0, q: 1, value: 1.5 }, "1.5"), (Rule::DistanceY { p: 0, q: 1, value: 2.0 }, "2"), (Rule::PointLine { p: 1, line: 0, value: 3.0 }, "3"),
            (Rule::Diameter { curve: 4, value: 4.0 }, "Ø4"), (Rule::Angle { a: 0, b: 1, value: 45.0, flip: false }, "45°"),
        ] {
            assert_eq!(text(rule).as_deref(), Some(want));
        }
        assert_eq!(text(Rule::Horizontal { line: 0 }), None);
    }

    #[test]
    fn paint_spot_shows_the_size_while_drawing() {
        for (pen, clicks, want) in [
            (Pen::Rectangle, vec![free(0.0, 0.0)], "3 × 4"), (Pen::Circle, vec![free(0.0, 0.0)], "R5"), (Pen::Line, vec![free(0.0, 0.0)], "長 5"),
            (Pen::Arc, vec![free(-5.0, 0.0), free(5.0, 0.0)], "R"), (Pen::Line, vec![], "零件的角"),
        ] {
            let mut d = draft();
            (d.pen, d.clicks) = (pen, clicks);
            let mut output = egui::Context::default().run_ui(Default::default(), |ui| d.paint_spot(ui.painter(), VIEW, Spot { at: [3.0, 4.0], snap: Snap::Corner }));
            output.textures_delta.clear();
            assert!(output.shapes.iter().any(|s| matches!(&s.shape, Shape::Text(t) if t.galley.text().contains(want))), "{pen:?}");
        }
    }

    #[test]
    fn hatch_skips_holes() {
        let ring = |a: f32, b: f32| vec![pos2(a, a), pos2(b, a), pos2(b, b), pos2(a, b), pos2(a, a)];
        let length = |rings: &[Vec<Pos2>]| hatch(rings, VIEW).iter().map(|s| s[0].distance(s[1])).sum::<f32>();
        let (whole, holed) = (length(&[ring(50.0, 250.0)]), length(&[ring(50.0, 250.0), ring(100.0, 200.0)]));
        assert!((holed / whole - 0.75).abs() < 0.03, "洞佔四分之一：{}", holed / whole);
        assert!(hatch(&[], VIEW).is_empty());
    }

    #[test]
    fn helpers_compare_and_name_rules() {
        assert_eq!(gap([0.0, 0.0], [3.0, 4.0]), 5.0);
        let r = Rule::Length { line: 0, value: 1.0 };
        assert!(same(&r, &Rule::Length { line: 0, value: 2.0 }) && !same(&r, &Rule::Length { line: 1, value: 1.0 }));
        let all = [
            Rule::Horizontal { line: 0 }, Rule::Vertical { line: 0 }, Rule::Parallel { a: 0, b: 1 }, Rule::Perpendicular { a: 0, b: 1 }, Rule::Equal { a: 0, b: 1 },
            Rule::Tangent { a: 0, b: 1 }, Rule::Concentric { a: 0, b: 1 }, Rule::Coincident { p: 0, q: 1 }, Rule::OnCurve { p: 1, curve: 0 }, Rule::Fix { p: 1 },
            r, Rule::Distance { p: 1, q: 2, value: 1.0 }, Rule::DistanceX { p: 0, q: 2, value: 1.0 }, Rule::DistanceY { p: 0, q: 2, value: 1.0 },
            Rule::DistanceX { p: 1, q: 2, value: 1.0 }, Rule::DistanceY { p: 1, q: 2, value: 1.0 }, Rule::PointLine { p: 1, line: 0, value: 1.0 },
            Rule::Radius { curve: 0, value: 1.0 }, Rule::Diameter { curve: 0, value: 1.0 }, Rule::Angle { a: 0, b: 1, value: 1.0, flip: false },
        ];
        assert_eq!(all.iter().map(kind_name).collect::<BTreeSet<_>>().len(), all.len());
        let mut h = panel([200.0, 60.0], |ui, v: &mut f64| { ui.add(field(v, &Rule::Angle { a: 0, b: 1, value: 1.0, flip: false })); }, 200.0);
        h.run();
        assert_eq!(*h.state(), 180.0, "角度最多 180");
    }

    fn drawing() -> App {
        let mut a = window().into_state();
        a.open_tool(super::super::Tool::Extrude);
        a.start_sketch(fem_geom::feature::Support::Datum { axis: 2, offset: 0.0 });
        a
    }

    #[test]
    fn ribbon_buttons_act_on_the_sketch() {
        let mut h = only(drawing(), |ui, a| a.draft_ribbon(ui));
        h.set_size(vec2(1500.0, 200.0));
        h.run();
        click(&mut h, "矩形");
        assert_eq!(h.state().draft.as_ref().unwrap().pen, Pen::Rectangle);
        let d = h.state_mut().draft.as_mut().unwrap();
        with(d, Pen::Rectangle, &[[0.0, 0.0], [20.0, 10.0]]);
        d.chosen = vec![Thing::Curve(0), Thing::Curve(1)];
        h.run();
        click(&mut h, "相等");
        let d = h.state_mut().draft.as_mut().unwrap();
        assert!(rules(d).contains(&Rule::Equal { a: 0, b: 1 }));
        d.chosen = vec![Thing::Curve(0)];
        h.run();
        click(&mut h, "刪除線條");
        click(&mut h, "復原一步");
        assert_eq!(h.state().draft.as_ref().unwrap().sketch.curves.len(), 4);
        click(&mut h, "完成草圖");
        assert!(h.state().draft.is_none() && h.state().making.is_some());
        let mut a = drawing();
        a.act(Act::Cancel);
        assert!(a.draft.is_none() && a.making.is_none());
    }

    #[test]
    fn draft_panel_finishes_only_closed_outlines() {
        let mut h = only(drawing(), |ui, a| a.draft_panel(ui));
        click(&mut h, "完成，設定深度或角度");
        assert!(h.state().draft.is_some());
        with(h.state_mut().draft.as_mut().unwrap(), Pen::Rectangle, &[[0.0, 0.0], [20.0, 10.0]]);
        h.run();
        click(&mut h, "完成，設定深度或角度");
        assert!(h.state().draft.is_none() && h.state().making.is_some());
    }

    #[test]
    fn keys_work_on_the_canvas() {
        let mut h = only(drawing(), |ui, a| a.canvas(ui));
        let d = h.state_mut().draft.as_mut().unwrap();
        with(d, Pen::Rectangle, &[[0.0, 0.0], [20.0, 10.0]]);
        d.chosen = vec![Thing::Curve(0)];
        h.key_press(Key::Delete);
        h.run();
        assert_eq!(h.state().draft.as_ref().unwrap().sketch.curves.len(), 3);
        h.key_press_modifiers(Modifiers::COMMAND, Key::Z);
        h.run();
        assert_eq!(h.state().draft.as_ref().unwrap().sketch.curves.len(), 4);
        h.state_mut().draft.as_mut().unwrap().clicks = vec![free(1.0, 1.0)];
        h.key_press(Key::Escape);
        h.run();
        assert!(h.state().draft.as_ref().unwrap().clicks.is_empty());
    }
}
