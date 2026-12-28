//! 讀 Abaqus 的結果：Abaqus/Standard 的 `.dat` 表格，或 `odb_to_csv.py` 轉出的 `.csv`。

use crate::Frame;
use std::path::Path;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("{0}")]
    Io(#[from] std::io::Error),
    #[error("裡面沒有節點或積分點的結果表格；請用 FEMCraft 匯出的 .inp 計算，並確認分析有算完")]
    Empty,
    #[error("Abaqus 沒有算完：{0}")]
    Failed(String),
    #[error("第 {0} 行看不懂")]
    Line(usize),
}

/// 比對用得到的變數。
const NAMES: [&str; 8] = ["U", "UR", "RF", "RM", "S", "PEEQ", "SF", "SM"];

fn is_component(t: &str) -> bool {
    let name = t.trim_end_matches(|c: char| c.is_ascii_digit());
    NAMES.contains(&name) && (name == "PEEQ") == (name.len() == t.len())
}

/// Fortran 的指數超過兩位數時會省略 E，例如 1.234-100。
fn real(t: &str) -> Option<f64> {
    t.parse().ok().or_else(|| {
        let at = t.rfind(['+', '-']).filter(|&i| i > 0)?;
        format!("{}E{}", &t[..at], &t[at..]).parse().ok()
    })
}

/// 一張表格的欄位。
struct Table<'a> {
    /// 有積分點、有截面點。
    keys: [bool; 2],
    components: Vec<&'a str>,
}

impl<'a> Table<'a> {
    /// 例如 `ELEMENT  PT SEC FOOT-  S11  S22  S12` 或 `NODE FOOT-  U1  U2  U3`。
    fn header(line: &'a str) -> Option<Self> {
        let mut words = line.split_whitespace();
        if !["ELEMENT", "NODE"].contains(&words.next()?) {
            return None;
        }
        let mut out = Self { keys: [false; 2], components: Vec::new() };
        for w in words {
            match w {
                "PT" => out.keys[0] = true,
                "SEC" => out.keys[1] = true,
                "FOOT-" | "NOTE" => {}
                _ if is_component(w) => out.components.push(w),
                _ => return None,
            }
        }
        (!out.components.is_empty()).then_some(out)
    }

    /// 不是資料列時沒有答案，例如空白行、單位行、最大值。
    fn row(&self, line: &str) -> Option<([usize; 3], Vec<f64>)> {
        let words: Vec<&str> = line.split_whitespace().collect();
        let keys = 1 + self.keys.iter().filter(|k| **k).count();
        if words.len() < keys + self.components.len() {
            return None;
        }
        let mut place = [0; 3];
        let mut left = words.iter();
        for (p, used) in place.iter_mut().zip([true, self.keys[0], self.keys[1]]) {
            if used {
                *p = left.next()?.parse().ok()?;
            }
        }
        // 編號和數值之間可能有註腳，所以數值從後面數。
        let values = words[words.len() - self.components.len()..].iter().map(|w| real(w)).collect::<Option<_>>()?;
        Some((place, values))
    }
}

/// 讀 `.dat`。全部是 0 的列 Abaqus 不會印，所以少的位置就是 0。
pub fn dat(text: &str) -> Result<Vec<Frame>, Error> {
    let mut out: Vec<Frame> = Vec::new();
    let mut table = None;
    for line in text.lines() {
        if let Some(why) = line.trim().strip_prefix("***ERROR:") {
            return Err(Error::Failed(why.trim().into()));
        }
        if let Some((_, time)) = line.split_once("TOTAL TIME COMPLETED") {
            table = None;
            if let Some(time) = time.split_whitespace().next().and_then(real) {
                out.push(Frame::new(time));
            }
        } else if line.contains("THE FOLLOWING TABLE") {
            table = None;
        } else if let Some(t) = Table::header(line) {
            // 表格全是 0 時沒有任何列，仍要記得它存在。
            if let Some(frame) = out.last_mut() {
                t.components.iter().for_each(|c| { frame.values.entry((*c).into()).or_default(); });
            }
            table = Some(t);
        } else if let (Some(t), Some(frame)) = (&table, out.last_mut())
            && let Some(([label, point, section], values)) = t.row(line)
        {
            t.components.iter().zip(values).for_each(|(c, v)| frame.put(c, (label, point, section), v));
        }
    }
    out.retain(|f| !f.values.is_empty());
    if out.is_empty() { Err(Error::Empty) } else { Ok(out) }
}

/// 讀 `odb_to_csv.py` 的輸出，每列是 時刻,變數,編號,積分點,截面點,值。
pub fn csv(text: &str) -> Result<Vec<Frame>, Error> {
    let mut out: Vec<Frame> = Vec::new();
    for (i, line) in text.lines().enumerate().skip(1).filter(|l| !l.1.trim().is_empty()) {
        let row = || {
            let mut f = line.trim().split(',');
            let time: f64 = f.next()?.parse().ok()?;
            let name = f.next().filter(|n| is_component(n))?;
            let mut key = || f.next()?.parse::<usize>().ok();
            let place = (key()?, key()?, key()?);
            Some((time, name, place, f.next()?.parse::<f64>().ok()?))
        };
        let (time, name, place, value) = row().ok_or(Error::Line(i + 1))?;
        if out.last().is_none_or(|f| f.time != time) {
            out.push(Frame::new(time));
        }
        if let Some(frame) = out.last_mut() {
            frame.put(name, place, value);
        }
    }
    if out.is_empty() { Err(Error::Empty) } else { Ok(out) }
}

/// 依副檔名決定格式，`.csv` 以外都當成 `.dat`。
pub fn file(path: &Path) -> Result<Vec<Frame>, Error> {
    content(path, &std::fs::read(path)?)
}

/// 已經讀進來的檔案內容，`path` 只用來看副檔名。
pub fn content(path: &Path, bytes: &[u8]) -> Result<Vec<Frame>, Error> {
    // 使用者名稱或路徑可能讓 .dat 含有非 UTF-8 的字。
    let text = String::from_utf8_lossy(bytes);
    if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("csv")) { csv(&text) } else { dat(&text) }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DAT: &str = "
 STEP TIME COMPLETED       0.500    ,  TOTAL TIME COMPLETED        0.500

                       E L E M E N T   O U T P U T

   THE FOLLOWING TABLE IS PRINTED AT THE INTEGRATION POINTS FOR ELEMENT TYPE C3D8R AND ELEMENT SET EALL

    ELEMENT  PT FOOT-       S11         S22         S33         S12         S13         S23
                NOTE

          1   1          12.50      -1.2346E-02   0.000       0.000       1.234-100   3.000
          7   1  OR      -5.000       0.000       0.000       0.000       0.000       1.000

   THE FOLLOWING TABLE IS PRINTED FOR NODES BELONGING TO NODE SET NALL

       NODE FOOT-   U1          U2          U3
            NOTE

          2      -1.0000E-03   0.000       2.0000E-03

 MAXIMUM            0.000       0.000       2.0000E-03

 STEP TIME COMPLETED       1.00     ,  TOTAL TIME COMPLETED        1.00

   THE FOLLOWING TABLE IS PRINTED FOR NODES BELONGING TO NODE SET NALL

       NODE FOOT-   RF1         RF2         RF3
            NOTE

 ALL VALUES IN THIS TABLE ARE ZERO
";

    #[test]
    fn dat_tables_are_read_per_increment() {
        let f = dat(DAT).unwrap();
        assert_eq!(f.iter().map(|f| f.time).collect::<Vec<_>>(), [0.5, 1.0]);
        assert_eq!(f[0].values["S11"][&(1, 1, 0)], 12.5);
        assert_eq!(f[0].values["S11"][&(7, 1, 0)], -5.0, "有註腳的列");
        assert_eq!(f[0].values["S13"][&(1, 1, 0)], 1.234e-100);
        assert_eq!(f[0].values["U3"].len(), 1, "最大值不是資料");
        assert_eq!(f[0].values["U1"][&(2, 0, 0)], -1e-3);
        assert!(f[1].values["RF2"].is_empty());
    }

    #[test]
    fn shell_tables_have_a_section_point_column() {
        let t = Table::header("    ELEMENT  PT SEC FOOT-       S11         S22         S12").unwrap();
        assert_eq!(t.row("       3   1   5       1.0   2.0   -3.0"), Some(([3, 1, 5], vec![1.0, 2.0, -3.0])));
        assert_eq!(t.row("                 PT NOTE"), None);
        assert!(Table::header("   ELEMENT OUTPUT REQUESTS").is_none());
        assert!(Table::header("").is_none());
    }

    #[test]
    fn names_and_numbers() {
        for good in ["U1", "UR3", "RM2", "S12", "PEEQ"] {
            assert!(is_component(good), "{good}");
        }
        for bad in ["U", "S", "PEEQ1", "SET", "E11", "3"] {
            assert!(!is_component(bad), "{bad}");
        }
        assert_eq!((real("-1.5E-03"), real("2.5+101"), real("-"), real("AB")), (Some(-1.5e-3), Some(2.5e101), None, None));
    }

    #[test]
    fn csv_rows_are_grouped_by_time() {
        let f = csv("time,component,label,point,section,value\n0.0,U1,1,0,0,0.0\n0.1,U1,1,0,0,0.5\n0.1,S11,2,1,5,-3e-2\n").unwrap();
        assert_eq!((f.len(), f[1].values["U1"][&(1, 0, 0)], f[1].values["S11"][&(2, 1, 5)]), (2, 0.5, -0.03));
        assert!(matches!(csv("h\n0.0,U1,1,0,0,x\n"), Err(Error::Line(2))));
        assert!(matches!(csv("h\n"), Err(Error::Empty)));
    }

    #[test]
    fn unusable_files_are_explained() {
        assert!(matches!(dat("nothing"), Err(Error::Empty)));
        assert!(matches!(dat(" ***ERROR: TOO MANY ATTEMPTS\n"), Err(Error::Failed(w)) if w == "TOO MANY ATTEMPTS"));
        assert!(matches!(file(Path::new("/no/such/file.dat")), Err(Error::Io(_))));
    }

    #[test]
    fn the_extension_chooses_the_format() {
        let dir = std::env::temp_dir().join(format!("fem-abaqus-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (name, text) in [("a.CSV", "h\n1.0,U1,1,0,0,2.0\n"), ("a.dat", DAT)] {
            std::fs::write(dir.join(name), text).unwrap();
            assert!(file(&dir.join(name)).unwrap()[0].values.contains_key("U1"));
            assert!(content(Path::new(name), text.as_bytes()).unwrap()[0].values.contains_key("U1"));
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
