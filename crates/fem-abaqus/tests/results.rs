//! 和 repository 裡存放的 Abaqus 結果比對。還沒有結果的題目會略過，放進檔案後就會自動檢查。

use fem_abaqus::{cases, compare, file};
use std::path::Path;

#[test]
fn abaqus_results_are_matched() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../verification/abaqus");
    let mut wrong = Vec::new();
    for case in cases::all() {
        // 題目改了卻沒重寫檔案時，拿去 Abaqus 算的會是舊題目。
        let written = std::fs::read_to_string(root.join(format!("{}.inp", case.name))).unwrap_or_default();
        assert!(same(&written, &case.inp().unwrap()), "{} 和程式不同，請執行 cargo run -p fem-abaqus -- write", case.name);
        let Some(path) = ["csv", "dat"].map(|e| root.join(format!("results/{}.{e}", case.name))).into_iter().find(|p| p.exists()) else {
            println!("略過 {}：還沒有 Abaqus 結果", case.name);
            continue;
        };
        let report = compare(&case.solve().unwrap(), &file(&path).unwrap());
        println!("{}\n{report}", case.name);
        if !report.within(case.tolerance) {
            wrong.push(format!("{}\n{report}", case.name));
        }
    }
    assert!(wrong.is_empty(), "超出容許誤差：\n{}", wrong.join("\n"));
}

/// 不同平台的三角函數最後一位可能不同，所以數字容許很小的誤差。
fn same(a: &str, b: &str) -> bool {
    let words = |t: &str| t.replace(',', " ").split_whitespace().map(String::from).collect::<Vec<_>>();
    let (a, b) = (words(a), words(b));
    a.len() == b.len() && a.iter().zip(&b).all(|(x, y)| x == y || match (x.parse::<f64>(), y.parse::<f64>()) {
        (Ok(x), Ok(y)) => (x - y).abs() <= 1e-9 * x.abs().max(1e-3),
        _ => false,
    })
}

#[test]
fn tiny_differences_in_numbers_are_ignored() {
    assert!(same("1, 2.E0", "1, 2.0000000000001E0"));
    assert!(!same("1, 2.E0", "1, 2.1E0") && !same("*NODE", "*STEP") && !same("1", "1, 2"));
}
