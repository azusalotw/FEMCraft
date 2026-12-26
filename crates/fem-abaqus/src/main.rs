//! 比對題目的命令列工具。

use fem_abaqus::{Report, cases, compare, file};
use std::{path::{Path, PathBuf}, process::ExitCode};

const USAGE: &str = "用法：
  fem-abaqus write [資料夾]     寫出全部題目的 .inp
  fem-abaqus compare [資料夾]   和資料夾裡的 .csv 或 .dat 比對

資料夾預設是 verification/abaqus，結果預設放在 verification/abaqus/results。";

fn write(dir: &Path) -> Result<usize, Box<dyn std::error::Error>> {
    std::fs::create_dir_all(dir)?;
    let all = cases::all();
    for c in &all {
        std::fs::write(dir.join(format!("{}.inp", c.name)), c.inp()?)?;
    }
    Ok(all.len())
}

/// Abaqus 的結果檔；兩種都有時用位數較多的 `.csv`。
fn result(dir: &Path, name: &str) -> Option<PathBuf> {
    ["csv", "dat"].map(|e| dir.join(format!("{name}.{e}"))).into_iter().find(|p| p.exists())
}

/// 比對一題，沒有結果檔時沒有答案。
fn check(dir: &Path, case: &cases::Case) -> Option<Result<Report, Box<dyn std::error::Error>>> {
    let path = result(dir, &case.name)?;
    Some((|| Ok(compare(&case.solve()?, &file(&path)?)))())
}

fn compare_all(dir: &Path) -> bool {
    let (mut found, mut good) = (0, 0);
    for case in cases::all() {
        let Some(answer) = check(dir, &case) else {
            println!("－ {}：還沒有 Abaqus 結果", case.name);
            continue;
        };
        found += 1;
        match answer {
            Ok(report) => {
                let pass = report.within(case.tolerance);
                good += usize::from(pass);
                println!("{} {}（{}，容許 {:.0}%）", if pass { "✓" } else { "✗" }, case.name, case.about, 100.0 * case.tolerance);
                report.to_string().lines().for_each(|l| println!("    {l}"));
            }
            Err(e) => println!("✗ {}：{e}", case.name),
        }
    }
    println!("\n比對了 {found} 題，{good} 題在容許誤差內");
    found > 0 && good == found
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let dir = |usual: &str| PathBuf::from(args.get(1).map_or(usual, String::as_str));
    match args.first().map(String::as_str) {
        Some("write") => {
            let dir = dir("verification/abaqus");
            match write(&dir) {
                Ok(n) => {
                    println!("已寫出 {n} 題到 {}", dir.display());
                    ExitCode::SUCCESS
                }
                Err(e) => {
                    eprintln!("{e}");
                    ExitCode::FAILURE
                }
            }
        }
        Some("compare") => if compare_all(&dir("verification/abaqus/results")) { ExitCode::SUCCESS } else { ExitCode::FAILURE },
        _ => {
            eprintln!("{USAGE}");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn folder(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("fem-abaqus-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn all_cases_are_written() {
        let dir = folder("write");
        let n = write(&dir).unwrap();
        assert_eq!((std::fs::read_dir(&dir).unwrap().count(), n), (cases::all().len(), n));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// 把自己的答案寫成 .csv 再讀回來要通過，改掉一個值就要失敗。
    #[test]
    fn results_are_found_and_checked() {
        let dir = folder("compare");
        let case = cases::all().into_iter().find(|c| c.name == "coarse_c3d8r").unwrap();
        assert!(check(&dir, &case).is_none());
        assert!(!compare_all(&dir), "沒有結果不能算通過");
        let mut text = String::from("time,component,label,point,section,value\n");
        for (name, table) in &case.solve().unwrap()[0].values {
            table.iter().for_each(|(p, v)| text += &format!("1.0,{name},{},{},{},{v:e}\n", p.0, p.1, p.2));
        }
        let path = dir.join("coarse_c3d8r.csv");
        std::fs::write(&path, &text).unwrap();
        std::fs::write(dir.join("coarse_c3d8r.dat"), "").unwrap();
        assert_eq!(result(&dir, &case.name), Some(path.clone()), "優先用 .csv");
        assert!(check(&dir, &case).unwrap().unwrap().within(1e-9));
        assert!(compare_all(&dir));
        std::fs::write(&path, text + "1.0,U1,1,0,0,5.0\n").unwrap();
        assert!(!compare_all(&dir));
        std::fs::write(&path, "").unwrap();
        assert!(check(&dir, &case).unwrap().is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
