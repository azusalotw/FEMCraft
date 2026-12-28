//! 和 Abaqus 對照：把目前的模型匯出成 .inp，再把 Abaqus 的結果讀回來比對。

use crate::files::Chosen;
use crate::study::{Analysis, Element, Outcome, Study};
use fem_abaqus::{Frame, Step};
use fem_core::ElementType;
use fem_mesh::{BeamMesh, HexMesh, ShellMesh};

impl From<Analysis> for Step {
    fn from(a: Analysis) -> Self {
        match a {
            Analysis::Linear => Self::Linear,
            Analysis::Nonlinear(n) => Self::Nonlinear(n),
            Analysis::Explicit(e) => Self::Explicit(e),
        }
    }
}

/// 各時刻的結果，編號和匯出的 .inp 相同。
pub fn frames(outcome: &Outcome) -> Vec<Frame> {
    match outcome {
        Outcome::Static(s) => Frame::linear(s),
        Outcome::Nonlinear(p) => Frame::nonlinear(p),
        Outcome::Explicit(h) => Frame::explicit(h),
    }
}

/// Abaqus 的 job 名稱：只用英文字母、數字、底線與連字號，而且要用字母開頭。
pub fn job_name(name: &str) -> String {
    let text: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' { c } else { '_' }).collect();
    let text = text.trim_matches('_');
    match text.chars().next() {
        None => "femcraft".into(),
        Some(c) if c.is_ascii_alphabetic() => text.into(),
        Some(_) => format!("job_{text}"),
    }
}

/// 目前模型的 .inp。沒有對應的網格時沒有內容。
pub fn input(name: &str, study: &Study, solid: Option<&HexMesh>, shell: Option<&ShellMesh>, beam: Option<&BeamMesh>) -> Result<Option<String>, String> {
    let text = |e: fem_core::Error| e.to_string();
    let written = if let Some(mesh) = solid {
        let element = if let Element::Solid(element) = study.element { element } else { ElementType::C3D8 };
        fem_abaqus::solid(name, &study.model(mesh, element).map_err(text)?, &study.analysis().map_err(text)?.into())
    } else if let Some(mesh) = shell {
        fem_abaqus::shell(name, &study.shell_model(mesh).map_err(|e| e.to_string())?)
    } else if let Some(mesh) = beam {
        fem_abaqus::beam(name, &study.beam_model(mesh).map_err(text)?)
    } else {
        return Ok(None);
    };
    written.map(Some).map_err(text)
}

/// 匯出後要怎麼用。動態分析的結果只在 .odb 裡，要另外轉檔。
pub fn next_step(study: &Study, job: &str) -> String {
    let explicit = matches!(study.analysis(), Ok(Analysis::Explicit(_)));
    if explicit {
        format!("在 Abaqus 執行 abaqus job={job} double=both interactive，再用 odb_to_csv.py 把 .odb 轉成 .csv")
    } else {
        format!("在 Abaqus 執行 abaqus job={job} interactive，再選產生的 .dat 比對")
    }
}

/// 和 Abaqus 的結果檔比對，回傳說明。
pub fn compare(ours: &[Frame], file: &Chosen) -> Result<String, String> {
    let theirs = file.read().map_err(fem_abaqus::Error::Io).and_then(|bytes| fem_abaqus::content(&file.path, &bytes))
        .map_err(|e| format!("無法讀取 {}：{e}", file.path.display()))?;
    let report = fem_abaqus::compare(ours, &theirs);
    Ok(if report.frames > 1 { format!("對到 {} 個時刻\n{report}", report.frames) } else { report.to_string() })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{dynamic::Method, study::{Condition, Kind, Update, solve}};
    use fem_core::ElementType;
    use fem_geom::Solid;

    fn block() -> (HexMesh, Study) {
        let solid = Solid::block([0.0; 3], [20.0, 10.0, 10.0]).unwrap();
        let mesh = fem_mesh::mesh(&[&solid], &fem_mesh::Seeds::size(5.0)).unwrap();
        let end = |x: f64| (0, (0..6).find(|&f| mesh.face_nodes(0, f).iter().all(|&n| (mesh.mesh.nodes[n][0] - x).abs() < 1e-9)).unwrap());
        let study = Study {
            conditions: vec![
                Condition { kind: Kind::Fix([true; 3]), faces: vec![end(0.0)] },
                Condition { kind: Kind::Pressure(10.0), faces: vec![end(20.0)] },
            ],
            ..Study::default()
        };
        (mesh, study)
    }

    fn outcome(study: &Study, mesh: &HexMesh) -> Outcome {
        let Element::Solid(element) = study.element else { panic!("要用實體元素") };
        let updates = solve(study.model(mesh, element).unwrap(), study.analysis().unwrap(), || ());
        updates.iter().find_map(|u| if let Update::Done(a) = u { Some(a.unwrap()) } else { None }).unwrap()
    }

    #[test]
    fn job_names_are_ascii_and_start_with_a_letter() {
        for (name, want) in [("beam-2 v1.0", "beam-2_v1_0"), ("方樑", "femcraft"), ("方樑 A", "A"), ("3 beams", "job_3_beams"), ("", "femcraft")] {
            assert_eq!(job_name(name), want);
        }
    }

    #[test]
    fn every_analysis_has_its_own_step() {
        let (mesh, mut study) = block();
        let has = |study: &Study, want: &str| {
            let text = input("job", study, Some(&mesh), None, None).unwrap().unwrap();
            assert!(text.contains(want), "少了 {want}");
        };
        has(&study, "NLGEOM=NO\n*STATIC");
        assert!(next_step(&study, "job").contains(".dat"));
        study.nonlinear.large = true;
        has(&study, "NLGEOM=YES");
        assert!(matches!(Step::from(study.analysis().unwrap()), Step::Nonlinear(n) if n.large));
        study.method = Method::Explicit;
        has(&study, "*DYNAMIC, EXPLICIT");
        // explicit 有自己的沙漏係數，倍率仍然是 1。
        has(&study, "HOURGLASS=STIFFNESS\n1.E0,");
        assert!(next_step(&study, "job").contains("odb_to_csv.py"));
        study.element = Element::Solid(ElementType::C3D8);
        has(&study, "TYPE=C3D8,");
        assert_eq!(input("job", &study, None, None, None), Ok(None));
        study.element = Element::Solid(ElementType::C3D8);
        study.e = -1.0;
        assert!(input("job", &study, Some(&mesh), None, None).is_err());
    }

    /// 新元素各自寫成對應的 Abaqus 元素，不管先前選了什麼分析方式。
    #[test]
    fn new_elements_are_written_with_their_names() {
        let solid = Solid::block([0.0; 3], [80.0, 10.0, 10.0]).unwrap();
        let (solids, seeds) = ([&solid], fem_mesh::Seeds::size(10.0));
        let mut study = Study { method: Method::Explicit, ..Study::default() };
        study.element = Element::C3D10;
        let mesh = fem_mesh::tet_mesh(&solids, &[0], true, true, &seeds).unwrap();
        let text = input("job", &study, Some(&mesh), None, None).unwrap().unwrap();
        assert!(text.contains("TYPE=C3D10,") && text.contains("*STATIC") && next_step(&study, "job").contains(".dat"));
        study.element = Element::S3R;
        let mesh = fem_mesh::tri_shell_mesh(&solids, &[(0, 0)], &seeds).unwrap();
        assert!(input("job", &study, None, Some(&mesh), None).unwrap().unwrap().contains("TYPE=S3R,"));
        study.element = Element::B31;
        let mesh = fem_mesh::beam_mesh(&solids, &seeds).unwrap();
        assert!(input("job", &study, None, None, Some(&mesh)).unwrap().unwrap().contains("SECTION=RECT"));
        study.e = -1.0;
        assert!(input("job", &study, None, None, Some(&mesh)).is_err());
    }

    /// 三種分析都留有反力與每個積分點的應力。
    #[test]
    fn frames_cover_every_kind_of_result() {
        let (mesh, mut study) = block();
        study.element = Element::Solid(ElementType::C3D8);
        let elements = mesh.mesh.hexes.len();
        let check = |study: &Study, many: bool| {
            let f = frames(&outcome(study, &mesh));
            assert_eq!(f.len() > 1, many);
            let last = f.last().unwrap();
            assert_eq!(last.values["S11"].len(), 8 * elements);
            assert!(last.values["RF1"].values().any(|&v| v != 0.0));
        };
        check(&study, false);
        study.nonlinear.large = true;
        check(&study, true);
        study.method = Method::Explicit;
        study.dynamic.duration = 0.01;
        check(&study, true);
    }

    #[test]
    fn a_result_file_is_compared_point_by_point() {
        let (mesh, study) = block();
        let ours = frames(&outcome(&study, &mesh));
        let mut text = String::from("time,component,label,point,section,value\n");
        for (name, table) in &ours[0].values {
            table.iter().for_each(|(p, v)| text += &format!("1.0,{name},{},{},{},{v:e}\n", p.0, p.1, p.2));
        }
        let path = std::env::temp_dir().join(format!("femcraft-compare-{}.csv", std::process::id()));
        std::fs::write(&path, text).unwrap();
        let answer = compare(&ours, &path.as_path().into());
        std::fs::remove_file(&path).unwrap();
        let answer = answer.unwrap();
        assert!(answer.contains("積分點應力：最大差 0.00%") && !answer.contains("時刻\n"), "{answer}");
        assert!(compare(&ours, &path.as_path().into()).unwrap_err().contains("無法讀取"));
    }
}
