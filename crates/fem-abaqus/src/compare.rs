//! 逐點比較兩邊的結果。

use crate::{Frame, frame::Place};
use std::fmt;

/// 一起比較的分量，誤差以整組在所有時刻的最大絕對值為分母，接近 0 的分量才不會被放大。
const GROUPS: [(&str, &str); 8] = [
    ("位移", "U"), ("轉角", "UR"), ("反力", "RF"), ("反力矩", "RM"), ("積分點應力", "S"), ("積分點塑性應變", "PEEQ"), ("樑的軸力與剪力", "SF"), ("樑的彎矩與扭矩", "SM"),
];

/// 一組分量的差異。
#[derive(Clone, Debug, PartialEq)]
pub struct Difference {
    pub name: &'static str,
    /// 最大的差，除以 Abaqus 的最大絕對值。
    pub largest: f64,
    /// 差的均方根，除以 Abaqus 的最大絕對值。
    pub rms: f64,
    /// 差最多的地方：時刻、分量、位置、這裡的值、Abaqus 的值。
    pub worst: (f64, String, Place, f64, f64),
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Report {
    pub differences: Vec<Difference>,
    /// 對到幾個時刻。
    pub frames: usize,
}

impl Report {
    /// 有比到東西，而且全部都在容許誤差內。
    pub fn within(&self, tolerance: f64) -> bool {
        // 寫成「小於」，遇到 NaN 才會算失敗。
        !self.differences.is_empty() && self.differences.iter().all(|d| d.largest <= tolerance)
    }
}

impl fmt::Display for Report {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.differences.is_empty() {
            return write!(f, "沒有可以比較的結果，請確認兩邊的模型與時刻相同");
        }
        for (i, d) in self.differences.iter().enumerate() {
            let (time, component, (label, point, section), ours, theirs) = &d.worst;
            if i > 0 {
                writeln!(f)?;
            }
            write!(f, "{}：最大差 {:.2}%，均方根 {:.2}%", d.name, 100.0 * d.largest, 100.0 * d.rms)?;
            let place = match (point, section) {
                (0, _) => format!("節點 {label}"),
                (_, 0) => format!("元素 {label} 積分點 {point}"),
                _ => format!("元素 {label} 截面點 {section}"),
            };
            write!(f, "（{component}，{place}，時刻 {time}：FEMCraft {ours:.5e}，Abaqus {theirs:.5e}）")?;
        }
        Ok(())
    }
}

/// 這個變數屬於哪一組。
fn group(component: &str) -> &str {
    component.trim_end_matches(|c: char| c.is_ascii_digit())
}

/// 比較每個 Abaqus 有而且這裡也有的時刻。只比兩邊都有的變數；同一個變數中，少了的位置當作 0。
pub fn compare(ours: &[Frame], theirs: &[Frame]) -> Report {
    let duration = theirs.iter().map(|f| f.time).fold(0.0, f64::max);
    let pairs: Vec<(&Frame, &Frame)> = theirs.iter().filter(|t| t.time > 0.0).filter_map(|t| {
        let gap = |f: &&Frame| (f.time - t.time).abs();
        // .dat 的時刻只印三位數。
        ours.iter().min_by(|a, b| gap(a).total_cmp(&gap(b))).filter(|f| gap(f) <= 2e-3 * duration).map(|o| (o, t))
    }).collect();

    let mut out = Report { differences: Vec::new(), frames: pairs.len() };
    for (name, key) in GROUPS {
        let mut scale = 0.0f64;
        let (mut largest, mut sum, mut count) = (-1.0f64, 0.0, 0usize);
        let mut worst = None;
        for (o, t) in &pairs {
            for (component, a) in o.values.iter().filter(|(c, _)| group(c) == key) {
                let Some(b) = t.values.get(component) else { continue };
                let extra = b.keys().filter(|p| !a.contains_key(p));
                for place in a.keys().chain(extra) {
                    let value = |table: &std::collections::BTreeMap<Place, f64>| table.get(place).copied().unwrap_or(0.0);
                    let (x, y) = (value(a), value(b));
                    let d = (x - y).abs();
                    scale = scale.max(y.abs());
                    sum += d * d;
                    count += 1;
                    // 遇到 NaN 就留著，不讓後面的值蓋掉。
                    if !(d <= largest) && !largest.is_nan() {
                        largest = d;
                        worst = Some((t.time, component.clone(), *place, x, y));
                    }
                }
            }
        }
        if let Some(worst) = worst {
            // 兩邊都是 0 時沒有差異；只有 Abaqus 是 0 時，相對誤差沒有意義，當作無限大。
            let relative = |d: f64| if d == 0.0 { 0.0 } else { d / scale };
            out.differences.push(Difference { name, largest: relative(largest), rms: relative((sum / count as f64).sqrt()), worst });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(time: f64, values: &[(&str, usize, f64)]) -> Frame {
        let mut f = Frame::new(time);
        values.iter().for_each(|&(n, i, v)| f.put(n, (i, 0, 0), v));
        f
    }

    #[test]
    fn differences_are_relative_to_the_largest_value_of_the_group() {
        let theirs = [frame(0.5, &[("U1", 1, 1.0)]), frame(1.0, &[("U1", 1, 2.0), ("U2", 1, 0.001)])];
        let ours = [frame(0.0, &[("U1", 1, 9.0)]), frame(0.5, &[("U1", 1, 1.01)]), frame(1.0, &[("U1", 1, 2.0), ("U2", 1, 0.0)])];
        let r = compare(&ours, &theirs);
        assert_eq!((r.frames, r.differences.len()), (2, 1));
        let d = &r.differences[0];
        assert!((d.largest - 0.005).abs() < 1e-12);
        assert_eq!((d.worst.0, d.worst.1.as_str()), (0.5, "U1"));
        assert!((d.rms - (1e-4f64 + 1e-6).sqrt() / 3f64.sqrt() / 2.0).abs() < 1e-9);
        assert!(r.within(0.0051) && !r.within(0.0049));
        assert!(r.to_string().starts_with("位移：最大差 0.50%"));
    }

    /// Abaqus 不印全是 0 的列；這裡不是 0 時就是差異。這裡少了的位置也一樣。
    #[test]
    fn missing_places_count_as_zero() {
        let r = compare(&[frame(1.0, &[("RF1", 1, 0.0), ("RF1", 2, 1.0)])], &[frame(1.0, &[("RF1", 3, 4.0)])]);
        assert_eq!((r.differences[0].largest, r.differences[0].worst.2.0), (1.0, 3));
        let zero = compare(&[frame(1.0, &[("RF1", 1, 0.0)])], &[frame(1.0, &[("RF1", 1, 0.0)])]);
        assert!(zero.within(0.0));
        assert_eq!(compare(&[frame(1.0, &[("RF1", 1, 2.0)])], &[frame(1.0, &[("RF1", 1, 0.0)])]).differences[0].largest, f64::INFINITY);
    }

    #[test]
    fn nothing_in_common_is_not_a_pass() {
        for ours in [frame(1.0, &[("U1", 1, 1.0)]), frame(0.3, &[("S11", 1, 1.0)])] {
            let r = compare(&[ours], &[frame(1.0, &[("S11", 1, 1.0)])]);
            assert!(!r.within(1.0));
            assert!(r.to_string().contains("沒有可以比較"));
        }
    }

    #[test]
    fn broken_values_fail() {
        let r = compare(&[frame(1.0, &[("U1", 1, f64::NAN), ("U1", 2, 1.0)])], &[frame(1.0, &[("U1", 1, 1.0), ("U1", 2, 1.0)])]);
        assert!(!r.within(1e9));
    }

    #[test]
    fn places_are_described() {
        let mut o = Frame::new(1.0);
        let mut t = Frame::new(1.0);
        for (name, place) in [("S11", (3, 2, 0)), ("UR1", (4, 0, 0))] {
            o.put(name, place, 1.0);
            t.put(name, place, 2.0);
        }
        let text = compare(&[o], &[t]).to_string();
        assert!(text.contains("元素 3 積分點 2") && text.contains("轉角") && text.contains("節點 4"), "{text}");
        assert_eq!((group("RF3"), group("PEEQ")), ("RF", "PEEQ"));
    }
}
