//! 指定位移：直接說零件的面要移動多少，由程式算出需要多大的力。

use crate::study::{Condition, FaceId, Kind};
use eframe::egui::{Button, DragValue, Role, Ui, WidgetInfo};
use fem_core::P3;
use std::collections::BTreeMap;

/// (節點, 方向) → 移動量 mm。
type Assigned = BTreeMap<(usize, usize), f64>;

/// 正在輸入的移動量。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Motion {
    on: [bool; 3],
    by: P3,
}

impl Default for Motion {
    fn default() -> Self {
        Self { on: [false, false, true], by: [0.0, 0.0, -1.0] }
    }
}

impl Motion {
    fn kind(&self) -> Kind {
        Kind::Move(std::array::from_fn(|a| self.on[a].then_some(self.by[a])))
    }
}

/// 輸入移動量。按下按鈕時回傳要加的條件。
pub fn tools(ui: &mut Ui, m: &mut Motion) -> Option<Kind> {
    // 數字長時換行，不要把左側面板撐寬。
    ui.horizontal_wrapped(|ui| {
        let s = ui.spacing_mut();
        (s.item_spacing.x, s.icon_spacing, s.button_padding.x, s.interact_size.x) = (4.0, 2.0, 4.0, 36.0);
        for ((on, by), name) in m.on.iter_mut().zip(&mut m.by).zip(["Ux", "Uy", "Uz"]) {
            ui.checkbox(on, name).on_hover_text("沒勾的方向可以自由移動；勾選並填 0 就是不能動");
            ui.add_enabled(*on, DragValue::new(by).speed(0.01))
                .widget_info(|| WidgetInfo::labeled(Role::SpinButton, true, format!("{name} 移動量")));
        }
    });
    ui.horizontal(|ui| {
        ui.label("mm，選取的面整個移動");
        let clicked = ui.add_enabled(m.on.contains(&true), Button::new("指定位移"))
            .on_hover_text("適合知道要壓下或拉開多少、不知道力多大的情況，算完會列出需要的力。\n和固定的面共用的邊，以固定為準。").clicked();
        clicked.then(|| m.kind())
    }).inner
}

/// 每一項指定位移作用在哪些節點、移動多少。和固定共用的節點以固定為準，指定位移互相重疊時以後加的為準。
pub fn assigned(conditions: &[Condition], nodes: impl Fn(FaceId) -> Vec<usize>) -> Vec<Assigned> {
    let on = |c: &Condition| -> Vec<usize> { c.faces.iter().flat_map(|&f| nodes(f)).collect() };
    let mut taken = Assigned::new();
    for c in conditions {
        if let Kind::Fix(d) | Kind::Clamp(d) = c.kind {
            taken.extend(on(c).into_iter().flat_map(|n| (0..3).filter(|&a| d[a]).map(move |a| ((n, a), 0.0))));
        }
    }
    let mut out = Vec::new();
    for c in conditions.iter().rev() {
        let Kind::Move(by) = c.kind else { continue };
        let mut mine: Assigned = on(c).into_iter().flat_map(|n| (0..3).filter_map(move |a| Some(((n, a), by[a]?)))).collect();
        mine.retain(|k, _| !taken.contains_key(k));
        taken.extend(&mine);
        out.push(mine);
    }
    out.reverse();
    out
}

/// 移動最多的那一項指定位移，用來說明需要多大的力。
pub struct Push {
    nodes: Assigned,
    /// 移動的方向，長度是 1。
    direction: P3,
}

impl Push {
    /// 沒有指定位移，或都是 0 時沒有內容。
    pub fn new(conditions: &[Condition], nodes: impl Fn(FaceId) -> Vec<usize>) -> Option<Self> {
        let all = assigned(conditions, nodes);
        let moves = conditions.iter().filter_map(|c| if let Kind::Move(by) = c.kind { Some(by.map(|v| v.unwrap_or(0.0))) } else { None });
        let length = |v: &P3| v.iter().map(|c| c * c).sum::<f64>().sqrt();
        let (nodes, by) = all.into_iter().zip(moves).max_by(|a, b| length(&a.1).total_cmp(&length(&b.1)))?;
        let size = length(&by);
        (size > 0.0).then(|| Self { nodes, direction: by.map(|c| c / size) })
    }

    /// 沿移動方向要推多大的力（N），負的表示要往回拉。
    pub fn force(&self, reaction: impl Fn(usize) -> P3) -> f64 {
        self.nodes.keys().map(|&(n, a)| self.direction[a] * reaction(n)[a]).sum()
    }
}

/// 說明需要的力。
pub fn describe(force: f64) -> String {
    format!("。要移動這麼多，需要 {force:.1} N 的力")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{click, panel};

    fn on(kind: Kind, faces: &[usize]) -> Condition {
        Condition { kind, faces: faces.iter().map(|&f| (0, f)).collect() }
    }

    /// 第 f 個面有節點 f 和 f + 1。
    fn nodes((_, f): FaceId) -> Vec<usize> {
        vec![f, f + 1]
    }

    #[test]
    fn kind_keeps_only_the_checked_directions() {
        assert_eq!(Motion::default().kind(), Kind::Move([None, None, Some(-1.0)]));
        assert_eq!(Motion { on: [true, false, true], by: [0.0, 9.0, 2.0] }.kind(), Kind::Move([Some(0.0), None, Some(2.0)]));
    }

    #[test]
    fn tools_give_a_condition_when_clicked() {
        let mut h = panel([400.0, 200.0], |ui, (m, got): &mut (Motion, Option<Kind>)| *got = got.or(tools(ui, m)), (Motion::default(), None));
        h.run();
        assert_eq!(h.state().1, None);
        click(&mut h, "Uz");
        click(&mut h, "指定位移");
        assert_eq!(h.state().1, None, "一個方向都沒勾");
        click(&mut h, "Uz");
        click(&mut h, "指定位移");
        assert_eq!(h.state().1, Some(Kind::Move([None, None, Some(-1.0)])));
    }

    #[test]
    fn assigned_gives_way_to_supports_and_later_moves() {
        let all = assigned(&[
            on(Kind::Move([Some(1.0), None, Some(2.0)]), &[1, 2]),
            on(Kind::Fix([true, false, false]), &[0]),
            on(Kind::Pressure(1.0), &[1]),
            on(Kind::Move([None, None, Some(5.0)]), &[3]),
        ], nodes);
        assert_eq!(all, [
            Assigned::from([((1, 2), 2.0), ((2, 0), 1.0), ((2, 2), 2.0), ((3, 0), 1.0)]),
            Assigned::from([((3, 2), 5.0), ((4, 2), 5.0)]),
        ]);
    }

    #[test]
    fn new_picks_the_largest_move() {
        let push = |by: &[[Option<f64>; 3]]| Push::new(&by.iter().map(|&b| on(Kind::Move(b), &[0])).collect::<Vec<_>>(), nodes);
        assert!(push(&[]).is_none() && push(&[[Some(0.0), None, None]]).is_none());
        let p = push(&[[None, Some(-1.0), None], [Some(3.0), None, Some(4.0)]]).unwrap();
        assert_eq!((p.direction, p.nodes.len()), ([0.6, 0.0, 0.8], 4));
    }

    #[test]
    fn force_is_measured_along_the_motion() {
        let p = Push::new(&[on(Kind::Move([None, None, Some(-2.0)]), &[0])], nodes).unwrap();
        assert_eq!(p.force(|n| [99.0, 99.0, if n < 2 { -10.0 } else { 99.0 }]), 20.0);
        assert_eq!(p.force(|_| [0.0, 0.0, 1.0]), -2.0);
    }

    #[test]
    fn describe_rounds_the_force() {
        assert_eq!(describe(1234.56), "。要移動這麼多，需要 1234.6 N 的力");
    }
}
