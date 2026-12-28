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
    /// 樑的內力，依序是 SF1 到 SF3、SM1 到 SM3。
    Force(usize),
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
            Self::Force(i) => ["SF1 軸力 (N)", "SF2 剪力 (N)", "SF3 剪力 (N)", "SM1 彎矩 (N·mm)", "SM2 彎矩 (N·mm)", "SM3 扭矩 (N·mm)"][i],
        }
    }

    /// 這次分析有沒有算出這個結果。
    pub fn available(self, s: &State) -> bool {
        match self {
            Self::Plastic => !s.nodal_plastic.is_empty(),
            Self::Contact => !s.contact_pressure.is_empty(),
            Self::Force(_) => false,
            _ => true,
        }
    }

    pub fn values(self, s: &State) -> Vec<f64> {
        match self {
            Self::Mises => s.nodal_stress.iter().map(mises).collect(),
            Self::Stress(i) => s.nodal_stress.iter().map(|v| v[i]).collect(),
            Self::Plastic => s.nodal_plastic.clone(),
            Self::Contact => s.contact_pressure.clone(),
            // 樑的結果另外存放。
            Self::Force(_) => Vec::new(),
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
        let ids = mesh.facet(face);
        let points: Vec<P3> = ids.iter().map(|&i| positions[i]).collect();
        let values: Option<Vec<f64>> = contour.map(|(values, _)| ids.iter().map(|&i| values[i]).collect());
        let scale = contour.map_or([0.0; 2], |c| c.1);
        polygon(&mut d, &points, plain(face.0), values.as_deref().map(|v| (v, scale)));
    }
    d
}

/// 一個元素面與它的邊線：三角形、四邊形，或再加上邊中點的六節點三角形。`contour` 是每個節點的值與整體範圍。
pub fn polygon(d: &mut Drawing, p: &[P3], plain: [u8; 3], contour: Option<(&[f64], [f64; 2])>) {
    // 六節點的面分成四個小三角形，彎曲的面才畫得出來。
    let (pieces, outline): (&[[usize; 3]], &[usize]) = match p.len() {
        3 => (&[[0, 1, 2]], &[0, 1, 2]),
        4 => (&[[0, 1, 2], [0, 2, 3]], &[0, 1, 2, 3]),
        6 => (&[[0, 3, 5], [3, 1, 4], [5, 4, 2], [3, 4, 5]], &[0, 3, 1, 4, 2, 5]),
        _ => return,
    };
    // 沿著邊界繞一圈，得到平均的法線。
    let mut n = [0.0; 3];
    for i in 0..outline.len() {
        let c = fem_geom::cross(p[outline[i]], p[outline[(i + 1) % outline.len()]]);
        (0..3).for_each(|k| n[k] += c[k]);
    }
    let len = n.iter().map(|c| c * c).sum::<f64>().sqrt().max(f64::MIN_POSITIVE);
    d.surface.extend(pieces.iter().flatten().map(|&i| {
        let mut v = Vertex::new(p[i], n.map(|c| c / len), plain);
        if let Some((values, range)) = contour {
            v.value = shade(values[i], range);
        }
        v
    }));
    border(d, outline.iter().map(|&i| p[i]));
}

/// 值在色階上的位置。整個模型同一個值時，畫成最低的一格。
pub fn shade(value: f64, [lo, hi]: [f64; 2]) -> f32 {
    if hi > lo { ((value - lo) / (hi - lo)) as f32 } else { 0.0 }
}

/// 封閉的邊線。
pub fn border(d: &mut Drawing, p: impl IntoIterator<Item = P3>) {
    let p: Vec<P3> = p.into_iter().collect();
    d.lines.extend((0..p.len()).flat_map(|i| [i, (i + 1) % p.len()]).map(|i| Vertex::new(p[i], [0.0; 3], EDGE)));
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
        assert!(!Field::Force(0).available(&state()) && Field::Force(0).values(&state()).is_empty());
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
    fn draw_covers_curved_tetrahedra() {
        let mesh = Mesh::block([0.0; 3], [1.0; 3], [1; 3]).into_tet4().into_tet10();
        let boundary = mesh.boundary();
        let d = draw(&mesh, &mesh.nodes, &boundary, Some((&vec![1.0; mesh.nodes.len()], [0.0, 2.0])), |_| [0; 3]);
        assert_eq!((boundary.len(), d.surface.len(), d.lines.len()), (12, 12 * 12, 12 * 12));
        assert!(d.surface.iter().all(|v| v.value == 0.5));
    }

    #[test]
    fn polygon_has_a_unit_normal_and_an_outline() {
        // 離原點很遠時，法線仍要正確。
        let p = [[100.0, 0.0, 7.0], [102.0, 0.0, 7.0], [102.0, 3.0, 7.0], [100.0, 3.0, 7.0]];
        for n in [3, 4] {
            let mut d = Drawing::default();
            polygon(&mut d, &p[..n], [1, 2, 3], Some((&[5.0; 4], [5.0, 5.0])));
            assert_eq!((d.surface.len(), d.lines.len()), (3 * (n - 2), 2 * n));
            assert!(d.surface.iter().all(|v| (v.normal[2] - 1.0).abs() < 1e-6 && v.value == 0.0), "全部同值時是最低的一格");
        }
        let mut d = Drawing::default();
        polygon(&mut d, &p[..2], [0; 3], None);
        assert!(d.surface.is_empty(), "兩個點不是面");
    }

    #[test]
    fn shade_and_border() {
        assert_eq!((shade(3.0, [1.0, 5.0]), shade(3.0, [3.0, 3.0])), (0.5, 0.0));
        let mut d = Drawing::default();
        border(&mut d, [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]);
        assert_eq!(d.lines.len(), 6);
        assert_eq!(d.lines[1].position, d.lines[2].position);
        assert_eq!(d.lines[0].position, d.lines[5].position, "邊線要封閉");
    }
}
