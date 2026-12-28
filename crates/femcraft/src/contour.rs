//! 網格與結果的繪圖內容，以及雲圖色階。

use crate::viewport::{Drawing, Vertex};
use fem_core::{Mesh, P3, Voigt, mises};

pub const BANDS: usize = 12;
const EDGE: [u8; 3] = [25, 28, 34];

/// 某一時刻或某一段載重的結果。線性靜力分析只有一個。
#[derive(Default)]
pub struct State {
    /// 顯示在時間列上的時刻或載重。
    pub title: String,
    pub displacement: Vec<P3>,
    pub nodal_stress: Vec<Voigt>,
    /// 等效塑性應變；材料不會降伏時是空的。
    pub nodal_plastic: Vec<f64>,
    /// 接觸壓力；沒有設定接觸時是空的。
    pub contact_pressure: Vec<f64>,
}

/// 可以畫成雲圖的結果。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field {
    Mises,
    Stress(usize),
    Displacement,
    /// 等效塑性應變。
    Plastic,
    /// 零件互相壓著的壓力。
    Contact,
}

impl Field {
    pub const ALL: [Self; 10] = [
        Self::Mises, Self::Stress(0), Self::Stress(1), Self::Stress(2),
        Self::Stress(3), Self::Stress(4), Self::Stress(5), Self::Displacement, Self::Plastic, Self::Contact,
    ];

    /// 沿用 Abaqus 的變數名稱。
    pub fn name(self) -> &'static str {
        match self {
            Self::Mises => "Mises 應力 (MPa)",
            Self::Stress(i) => ["S11 (MPa)", "S22 (MPa)", "S33 (MPa)", "S12 (MPa)", "S13 (MPa)", "S23 (MPa)"][i],
            Self::Displacement => "位移大小 (mm)",
            Self::Plastic => "塑性應變 PEEQ",
            Self::Contact => "接觸壓力 CPRESS (MPa)",
        }
    }

    /// 這次分析有沒有算出這個結果。
    pub fn available(self, s: &State) -> bool {
        match self {
            Self::Plastic => !s.nodal_plastic.is_empty(),
            Self::Contact => !s.contact_pressure.is_empty(),
            _ => true,
        }
    }

    pub fn values(self, s: &State) -> Vec<f64> {
        match self {
            Self::Mises => s.nodal_stress.iter().map(mises).collect(),
            Self::Stress(i) => s.nodal_stress.iter().map(|v| v[i]).collect(),
            Self::Plastic => s.nodal_plastic.clone(),
            Self::Contact => s.contact_pressure.clone(),
            Self::Displacement => s.displacement.iter().map(|u| u.iter().map(|c| c * c).sum::<f64>().sqrt()).collect(),
        }
    }
}

pub fn range(values: &[f64]) -> [f64; 2] {
    values.iter().fold([f64::INFINITY, f64::NEG_INFINITY], |[l, h], &v| [l.min(v), h.max(v)])
}

/// 第 `band` 格的顏色，要和 shader.wgsl 的 contour 一致。
pub fn color(band: usize) -> [u8; 3] {
    let t = (band as f64 + 0.5) / BANDS as f64;
    [4.0 * t - 2.0, 2.0 - (4.0 * t - 2.0).abs(), 2.0 - 4.0 * t].map(|c| (255.0 * c.clamp(0.0, 1.0)).round() as u8)
}

/// 只畫表面。`contour` 是每個節點的值與範圍；沒有時用 `plain` 給每個元素的顏色。
pub fn draw(
    mesh: &Mesh,
    positions: &[P3],
    boundary: &[(usize, usize)],
    contour: Option<(&[f64], [f64; 2])>,
    plain: impl Fn(usize) -> [u8; 3],
) -> Drawing {
    let mut d = Drawing::default();
    for &face in boundary {
        let ids = mesh.face_nodes(face);
        quad(&mut d, ids.map(|i| positions[i]), plain(face.0), contour.map(|(values, range)| (ids.map(|i| values[i]), range)));
    }
    d
}

/// 一個四邊形與它的邊線。`contour` 是四個角的值與整體範圍。
pub fn quad(d: &mut Drawing, p: [P3; 4], plain: [u8; 3], contour: Option<([f64; 4], [f64; 2])>) {
    let diagonal = |a: usize, b: usize| -> P3 { std::array::from_fn(|k| p[b][k] - p[a][k]) };
    let (a, b) = (diagonal(0, 2), diagonal(1, 3));
    let n = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let len = n.iter().map(|c| c * c).sum::<f64>().sqrt().max(f64::MIN_POSITIVE);
    let corner = |i: usize| {
        let mut v = Vertex::new(p[i], n.map(|c| c / len), plain);
        if let Some((values, [lo, hi])) = contour {
            // 整個模型同一個值時，畫成最低的一格。
            v.value = if hi > lo { ((values[i] - lo) / (hi - lo)) as f32 } else { 0.0 };
        }
        v
    };
    d.surface.extend([0, 1, 2, 0, 2, 3].map(corner));
    d.lines.extend([0, 1, 1, 2, 2, 3, 3, 0].map(|i| Vertex::new(p[i], [0.0; 3], EDGE)));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn state() -> State {
        State {
            title: String::new(),
            displacement: vec![[3.0, 0.0, 4.0], [0.0; 3]],
            nodal_stress: vec![[-7.0, 0.0, 0.0, 0.0, 0.0, 0.0], [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]],
            nodal_plastic: vec![0.1, 0.2],
            contact_pressure: vec![0.0, 9.0],
        }
    }

    #[test]
    fn name_is_different_for_every_field() {
        let mut names = Field::ALL.map(Field::name).to_vec();
        assert_eq!((names[0], names[4]), ("Mises 應力 (MPa)", "S12 (MPa)"));
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), Field::ALL.len());
    }

    #[test]
    fn values_pick_the_right_quantity() {
        assert_eq!(Field::Mises.values(&state())[0], 7.0);
        assert_eq!(Field::Stress(4).values(&state()), [0.0, 5.0]);
        assert_eq!(Field::Displacement.values(&state()), [5.0, 0.0]);
        assert_eq!(Field::Plastic.values(&state()), [0.1, 0.2]);
        assert_eq!(Field::Contact.values(&state()), [0.0, 9.0]);
    }

    #[test]
    fn available_hides_what_was_not_computed() {
        assert!(Field::ALL.iter().all(|f| f.available(&state())));
        let left: Vec<_> = Field::ALL.into_iter().filter(|f| !f.available(&State::default())).collect();
        assert_eq!(left, [Field::Plastic, Field::Contact]);
    }

    #[test]
    fn range_covers_all_values() {
        assert_eq!(range(&[2.0, -1.0, 5.0]), [-1.0, 5.0]);
        assert_eq!(range(&[4.0]), [4.0, 4.0]);
    }

    #[test]
    fn color_runs_from_blue_through_green_to_red() {
        let [low, middle, high] = [0, 6, BANDS - 1].map(color);
        assert!(low[2] == 255 && low[0] == 0, "{low:?}");
        assert!(middle[1] == 255 && middle[2] == 0, "{middle:?}");
        assert!(high[0] == 255 && high[2] == 0, "{high:?}");
    }

    #[test]
    fn draw_covers_the_boundary() {
        let mesh = Mesh::block([0.0; 3], [2.0, 1.0, 1.0], [2, 1, 1]);
        let boundary = mesh.boundary();
        let plain = |e: usize| [e as u8, 0, 0];
        let d = draw(&mesh, &mesh.nodes, &boundary, None, plain);
        assert_eq!((d.surface.len(), d.lines.len()), (10 * 6, 10 * 8));
        assert!(d.surface.iter().zip(boundary.iter().flat_map(|f| [f.0; 6])).all(|(v, e)| v.color[0] == e as u8 && v.value < 0.0));
        // 值就是 x 座標時，顏色要跟著位置變。
        let x: Vec<f64> = mesh.nodes.iter().map(|p| p[0]).collect();
        let d = draw(&mesh, &mesh.nodes, &boundary, Some((&x, [0.0, 2.0])), plain);
        assert!(d.surface.iter().all(|v| v.value == v.position[0] / 2.0));
    }

    #[test]
    fn quad_has_a_unit_normal_and_an_outline() {
        let p = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 3.0, 0.0], [0.0, 3.0, 0.0]];
        let mut d = Drawing::default();
        quad(&mut d, p, [1, 2, 3], Some(([5.0; 4], [5.0, 5.0])));
        assert!(d.surface.iter().all(|v| v.normal == [0.0, 0.0, 1.0] && v.value == 0.0), "全部同值時是最低的一格");
        assert_eq!(d.lines[1].position, d.lines[2].position);
        assert_eq!(d.lines[0].position, d.lines[7].position, "邊線要封閉");
    }
}
