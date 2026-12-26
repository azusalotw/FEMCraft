//! 零件之間的接觸：設定，以及結果的說明。

use crate::contour::{Field, State, range};
use eframe::egui::{DragValue, Ui};
use fem_core::P3;
use serde::{Deserialize, Serialize};

/// 不同零件貼在一起時要怎麼處理。同一個零件切開的塊一律相連。
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Contact {
    /// `false` 是黏在一起，共用節點。
    pub on: bool,
    /// 摩擦係數 μ。
    pub friction: f64,
}

/// 改了什麼設定，決定哪些東西要重做。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Changed {
    Mesh,
    Friction,
}

impl Contact {
    pub fn is_default(&self) -> bool {
        *self == Self::default()
    }
}

/// 接觸的設定。
pub fn settings(ui: &mut Ui, c: &mut Contact) -> Option<Changed> {
    let before = *c;
    ui.horizontal(|ui| {
        ui.label("零件之間");
        ui.selectable_value(&mut c.on, false, "黏在一起").on_hover_text(
            "貼著的面當成焊死，不會分開也不會滑動。接觸面的邊界要切齊。");
        ui.selectable_value(&mut c.on, true, "接觸").on_hover_text(
            "可以互相壓、分開、滑動或碰撞，但不會穿過去。接觸面不必切齊。\n計算要反覆修正，比黏在一起慢。");
    });
    if c.on {
        ui.horizontal(|ui| {
            let label = ui.label("摩擦係數 μ").id;
            ui.add(DragValue::new(&mut c.friction).speed(0.01).range(0.0..=10.0).max_decimals(3)).labelled_by(label)
                .on_hover_text("0 是完全光滑。乾的鋼對鋼大約 0.1 到 0.3，實際值差很多，請查資料或量測");
        });
    }
    if c.on != before.on {
        Some(Changed::Mesh)
    } else {
        (c.friction != before.friction).then_some(Changed::Friction)
    }
}

/// 每個時刻最大的接觸壓力之中，最大的一個和它的位置。沒有碰到時沒有內容。
pub fn hardest(states: &[State]) -> Option<(usize, f64)> {
    states.iter().map(|s| Field::Contact.values(s)).enumerate()
        .filter(|(_, v)| !v.is_empty()).map(|(i, v)| (i, range(&v)[1])).filter(|x| x.1 > 0.0)
        .fold(None, |best: Option<(usize, f64)>, x| if best.is_some_and(|b| b.1 >= x.1) { best } else { Some(x) })
}

/// 結果的說明。沒有設定接觸時是空的。
pub fn describe(states: &[State]) -> String {
    if states.iter().all(|s| s.contact_pressure.is_empty()) {
        return String::new();
    }
    match hardest(states) {
        Some((_, p)) => format!("。最大接觸壓力 {p:.4} MPa"),
        None => "。零件之間沒有碰到".into(),
    }
}

/// 扣掉每個零件整體的平移後，剩下最大的位移，也就是變形加上轉動。`bodies` 是每個節點屬於哪個零件。
pub fn distortion(states: &[State], bodies: &[usize]) -> f64 {
    let n = bodies.iter().max().map_or(0, |b| b + 1);
    states.iter().map(|s| {
        let mut sums = vec![([0.0; 3], 0.0); n];
        for (u, &b) in s.displacement.iter().zip(bodies) {
            (0..3).for_each(|a| sums[b].0[a] += u[a]);
            sums[b].1 += 1.0;
        }
        s.displacement.iter().zip(bodies).map(|(u, &b)| {
            let d: P3 = std::array::from_fn(|a| u[a] - sums[b].0[a] / sums[b].1);
            d.iter().map(|c| c * c).sum::<f64>().sqrt()
        }).fold(0.0, f64::max)
    }).fold(0.0, f64::max)
}

/// 每個節點屬於哪個零件。黏在一起的零件共用的節點，算在編號較大的元素那邊。
pub fn node_bodies(mesh: &fem_mesh::HexMesh) -> Vec<usize> {
    let mut out = vec![0; mesh.mesh.nodes.len()];
    for (hex, body) in mesh.mesh.hexes.iter().zip(mesh.element_bodies()) {
        hex.iter().for_each(|&n| out[n] = body);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::{BLOCKS, click, panel, scene};
    use eframe::egui::{Role, vec2};
    use egui_kittest::kittest::Queryable;

    fn state(displacement: Vec<P3>, contact_pressure: Vec<f64>) -> State {
        State { displacement, contact_pressure, ..State::default() }
    }

    #[test]
    fn is_default_until_something_changes() {
        assert!(Contact::default().is_default());
        assert!(!Contact { on: true, friction: 0.0 }.is_default());
        assert!(!Contact { on: false, friction: 0.1 }.is_default());
    }

    #[test]
    fn settings_say_what_has_to_be_redone() {
        let mut h = panel([600.0, 300.0], |ui, (c, last): &mut (Contact, Option<Changed>)| {
            if let Some(x) = settings(ui, c) {
                *last = Some(x);
            }
        }, (Contact::default(), None));
        h.run();
        assert!(h.query_by_label("摩擦係數 μ").is_none());
        click(&mut h, "接觸");
        assert!(h.state().0.on);
        assert_eq!(h.state_mut().1.take(), Some(Changed::Mesh));
        let at = h.get_by_role_and_label(Role::SpinButton, "摩擦係數 μ").rect().center();
        h.drag_at(at);
        h.run();
        h.hover_at(at + vec2(30.0, 0.0));
        h.drop_at(at + vec2(30.0, 0.0));
        h.run();
        assert!(h.state().0.friction > 0.0);
        assert_eq!(h.state().1, Some(Changed::Friction));
    }

    #[test]
    fn hardest_finds_the_moment_of_most_pressure() {
        let states = [vec![0.0, 1.0], vec![5.0, 2.0], vec![5.0, 0.0]].map(|p| state(Vec::new(), p));
        assert_eq!(hardest(&states), Some((1, 5.0)));
        assert_eq!(hardest(&states[..0]), None);
        assert_eq!(hardest(&[state(Vec::new(), vec![0.0; 3])]), None);
        assert_eq!(hardest(&[state(Vec::new(), Vec::new())]), None);
    }

    #[test]
    fn describe_only_when_contact_is_set() {
        assert_eq!(describe(&[state(Vec::new(), Vec::new())]), "");
        assert_eq!(describe(&[state(Vec::new(), vec![0.0])]), "。零件之間沒有碰到");
        assert_eq!(describe(&[state(Vec::new(), vec![0.0, 2.5])]), "。最大接觸壓力 2.5000 MPa");
    }

    #[test]
    fn distortion_ignores_flying() {
        let flying = state(vec![[9.0, 0.0, 0.0], [9.0, 0.0, 0.0], [0.0; 3], [0.0; 3]], Vec::new());
        assert_eq!(distortion(&[flying], &[0, 0, 1, 1]), 0.0);
        let stretched = state(vec![[8.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0; 3], [0.0; 3]], Vec::new());
        assert_eq!(distortion(&[stretched], &[0, 0, 1, 1]), 1.0);
        assert_eq!(distortion(&[], &[]), 0.0);
    }

    #[test]
    fn node_bodies_follow_the_elements() {
        let s = scene(BLOCKS);
        let solids: Vec<_> = s.parts.iter().map(|p| &p.solid).collect();
        let m = fem_mesh::mesh_bodies(&solids, &s.bodies(), false, &fem_mesh::Seeds::size(20.0)).unwrap();
        let bodies = node_bodies(&m);
        assert_eq!((bodies.iter().filter(|&&b| b == 0).count(), bodies.iter().filter(|&&b| b == 1).count()), (32, 8));
        assert!(m.mesh.nodes.iter().zip(&bodies).all(|(x, &b)| if b == 0 { x[2] <= 20.0 } else { x[2] >= 20.0 }));
    }
}
