//! 網格與結果的繪圖內容，以及雲圖色階。

use crate::viewport::{Drawing, Vertex};
use fem_core::{Mesh, P3, Voigt, mises};

pub const BANDS: usize = 12;
const EDGE: [u8; 3] = [25, 28, 34];

/// 某一時刻或某一段載重的結果。線性靜力分析只有一個。
pub struct State {
    /// 顯示在時間列上的時刻或載重。
    pub title: String,
    pub displacement: Vec<P3>,
    pub nodal_stress: Vec<Voigt>,
    /// 等效塑性應變；材料不會降伏時是空的。
    pub nodal_plastic: Vec<f64>,
}

/// 可以畫成雲圖的結果。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field {
    Mises,
    Stress(usize),
    Displacement,
    /// 等效塑性應變。
    Plastic,
}

impl Field {
    pub const ALL: [Self; 9] = [
        Self::Mises, Self::Stress(0), Self::Stress(1), Self::Stress(2),
        Self::Stress(3), Self::Stress(4), Self::Stress(5), Self::Displacement, Self::Plastic,
    ];

    /// 沿用 Abaqus 的變數名稱。
    pub fn name(self) -> &'static str {
        match self {
            Self::Mises => "Mises 應力 (MPa)",
            Self::Stress(i) => ["S11 (MPa)", "S22 (MPa)", "S33 (MPa)", "S12 (MPa)", "S13 (MPa)", "S23 (MPa)"][i],
            Self::Displacement => "位移大小 (mm)",
            Self::Plastic => "塑性應變 PEEQ",
        }
    }

    pub fn values(self, s: &State) -> Vec<f64> {
        match self {
            Self::Mises => s.nodal_stress.iter().map(mises).collect(),
            Self::Stress(i) => s.nodal_stress.iter().map(|v| v[i]).collect(),
            Self::Plastic => s.nodal_plastic.clone(),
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
