//! 某一時刻的結果，用 Abaqus 的變數名稱與編號存放，兩邊才能逐點比較。

use fem_core::{BeamSolution, History, P3, Path, ShellSolution, Solution, Voigt};
use std::collections::BTreeMap;

/// (節點或元素編號, 積分點, 截面點)，沒有的填 0。
pub type Place = (usize, usize, usize);

const STRESS: [&str; 6] = ["S11", "S22", "S33", "S12", "S13", "S23"];

/// 這裡的高斯點順序和角點相同（繞一圈），Abaqus 是先沿 ξ、再沿 η、再沿 ζ。
const GAUSS: [usize; 8] = [1, 2, 4, 3, 5, 6, 8, 7];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Frame {
    /// 靜力分析是載重比例，放開時由 1 增加到 2；動態分析是秒。
    pub time: f64,
    /// 變數名稱（例如 U1、S11）→ 位置 → 值。
    pub values: BTreeMap<String, BTreeMap<Place, f64>>,
}

impl Frame {
    pub fn new(time: f64) -> Self {
        Self { time, ..Self::default() }
    }

    pub fn put(&mut self, name: &str, place: Place, value: f64) {
        match self.values.get_mut(name) {
            Some(table) => { table.insert(place, value); }
            None => { self.values.insert(name.into(), BTreeMap::from([(place, value)])); }
        }
    }

    /// 節點上的向量，分量名稱是 `name` 加 1 到 3。
    fn nodes(&mut self, name: &str, values: &[P3]) {
        for (a, component) in [1, 2, 3].map(|a| format!("{name}{a}")).iter().enumerate() {
            values.iter().enumerate().for_each(|(i, v)| self.put(component, (i + 1, 0, 0), v[a]));
        }
    }

    /// 實體的結果。`stress` 與 `plastic` 是每個元素各積分點的值；材料不會降伏時 `plastic` 是空的。
    pub fn solid(time: f64, displacement: &[P3], reaction: &[P3], stress: &[Vec<Voigt>], plastic: &[Vec<f64>]) -> Self {
        let mut out = Self::new(time);
        out.nodes("U", displacement);
        out.nodes("RF", reaction);
        for (e, points) in stress.iter().enumerate() {
            // 只有六面體的八個積分點順序不同，其他元素和 Abaqus 相同。
            let number = |q: usize| if points.len() == GAUSS.len() { GAUSS[q] } else { q + 1 };
            for (q, s) in points.iter().enumerate() {
                STRESS.iter().zip(s).for_each(|(name, &v)| out.put(name, (e + 1, number(q), 0), v));
            }
        }
        for (e, points) in plastic.iter().enumerate() {
            points.iter().enumerate().for_each(|(q, &v)| out.put("PEEQ", (e + 1, GAUSS[q], 0), v));
        }
        out
    }

    pub fn linear(s: &Solution) -> Vec<Self> {
        vec![Self::solid(1.0, &s.displacement, &s.reaction, &s.stress, &[])]
    }

    pub fn nonlinear(p: &Path) -> Vec<Self> {
        p.increments.iter().map(|i| Self::solid(i.time, &i.displacement, &i.reaction, &i.stress, &i.plastic)).collect()
    }

    pub fn explicit(h: &History) -> Vec<Self> {
        h.frames.iter().map(|f| Self::solid(f.time, &f.displacement, &f.reaction, &f.stress, &[])).collect()
    }

    /// 節點有轉角的模型。
    fn turning(displacement: &[P3], rotation: &[P3], reaction: &[[f64; 6]]) -> Self {
        let mut out = Self::new(1.0);
        out.nodes("U", displacement);
        out.nodes("UR", rotation);
        out.nodes("RF", &reaction.iter().map(|r| [r[0], r[1], r[2]]).collect::<Vec<_>>());
        out.nodes("RM", &reaction.iter().map(|r| [r[3], r[4], r[5]]).collect::<Vec<_>>());
        out
    }

    /// 樑的內力。應力的位置要看斷面點的編號，所以只比內力。
    pub fn beam(s: &BeamSolution) -> Vec<Self> {
        let mut out = Self::turning(&s.displacement, &s.rotation, &s.reaction);
        for (e, forces) in s.forces.iter().enumerate() {
            ["SF1", "SF2", "SF3", "SM1", "SM2", "SM3"].iter().zip(forces).for_each(|(name, &v)| out.put(name, (e + 1, 1, 0), v));
        }
        vec![out]
    }

    /// 殼的截面點 1 是背面（SNEG），5 是正面（SPOS），和 `inp::shell` 要求輸出的相同。
    pub fn shell(s: &ShellSolution) -> Vec<Self> {
        let mut out = Self::turning(&s.displacement, &s.rotation, &s.reaction);
        for (e, sides) in s.stress.iter().enumerate() {
            for (s, point) in sides.iter().zip([1, 5]) {
                [0, 1, 3].iter().for_each(|&r| out.put(STRESS[r], (e + 1, 1, point), s[r]));
            }
        }
        vec![out]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fem_core::hex8::{CORNERS, gauss_points};

    /// Abaqus 的積分點編號：ξ 變最快，再來 η、ζ。
    #[test]
    fn gauss_points_follow_the_abaqus_order() {
        for (p, number) in gauss_points().iter().zip(GAUSS) {
            let bits = p.map(|v| usize::from(v > 0.0));
            assert_eq!(number, 1 + bits[0] + 2 * bits[1] + 4 * bits[2]);
        }
        assert_eq!(CORNERS.len(), GAUSS.len());
    }

    #[test]
    fn values_are_stored_under_abaqus_names() {
        let stress = vec![(0..8).map(|q| [q as f64, 0.0, 0.0, 0.0, 0.0, 10.0 + q as f64]).collect()];
        let f = Frame::solid(0.5, &[[1.0, 2.0, 3.0]], &[[0.0, 0.0, -4.0]], &stress, &[vec![0.0, 0.0, 0.25]]);
        assert_eq!(f.time, 0.5);
        assert_eq!(f.values["U2"][&(1, 0, 0)], 2.0);
        assert_eq!(f.values["RF3"][&(1, 0, 0)], -4.0);
        // 這裡的第 3 點是 Abaqus 的第 4 點。
        assert_eq!((f.values["S11"][&(1, 4, 0)], f.values["S23"][&(1, 3, 0)], f.values["PEEQ"][&(1, 4, 0)]), (2.0, 13.0, 0.25));
    }

    /// 放開時載重比例會重複，要用時間分辨。
    #[test]
    fn released_frames_come_after_the_loaded_ones() {
        let mut m = fem_core::Model::new(fem_core::Mesh::block([0.0; 3], [1.0; 3], [1; 3]), fem_core::Elastic::new(100.0, 0.0).unwrap(), fem_core::ElementType::C3D8);
        m.fix(0..4, &[0, 1, 2]);
        m.loads.push(fem_core::Load::Pressure { element: 0, face: 1, pressure: 1.0 });
        let path = m.solve_nonlinear(&fem_core::Nonlinear { hardening: None, large: false, increments: 2, release: true }, |_| true).unwrap();
        assert_eq!(Frame::nonlinear(&path).iter().map(|f| f.time).collect::<Vec<_>>(), [0.0, 0.5, 1.0, 1.5, 2.0]);
    }

    #[test]
    fn tetrahedra_keep_their_point_numbers() {
        let stress = vec![(0..4).map(|q| [q as f64; 6]).collect()];
        let f = Frame::solid(1.0, &[], &[], &stress, &[]);
        assert_eq!((1..=4).map(|q| f.values["S11"][&(1, q, 0)]).collect::<Vec<_>>(), [0.0, 1.0, 2.0, 3.0]);
    }

    #[test]
    fn beam_results_are_section_forces() {
        let s = BeamSolution {
            displacement: vec![[1.0; 3]], rotation: vec![[0.0, 0.1, 0.0]], reaction: vec![[0.0, 0.0, 0.0, 7.0, 8.0, 9.0]],
            forces: vec![[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]], stress: vec![[0.0; 4]], strain_energy: 0.0,
        };
        let f = &Frame::beam(&s)[0];
        assert_eq!((f.values["UR2"][&(1, 0, 0)], f.values["RM3"][&(1, 0, 0)]), (0.1, 9.0));
        assert_eq!((f.values["SF1"][&(1, 1, 0)], f.values["SF3"][&(1, 1, 0)], f.values["SM3"][&(1, 1, 0)]), (1.0, 3.0, 6.0));
    }

    #[test]
    fn shell_results_have_two_section_points() {
        let s = ShellSolution {
            displacement: vec![[1.0; 3]], rotation: vec![[0.0, 0.1, 0.0]], reaction: vec![[0.0, 0.0, 0.0, 7.0, 8.0, 9.0]],
            stress: vec![[[1.0; 6], [2.0, 3.0, 0.0, 4.0, 0.0, 0.0]]], corner_stress: Vec::new(), strain_energy: 0.0, artificial_energy: 0.0,
        };
        let f = &Frame::shell(&s)[0];
        assert_eq!((f.values["UR2"][&(1, 0, 0)], f.values["RM3"][&(1, 0, 0)]), (0.1, 9.0));
        assert_eq!((f.values["S11"][&(1, 1, 1)], f.values["S12"][&(1, 1, 5)]), (1.0, 4.0));
        assert!(!f.values.contains_key("S33"));
    }
}
