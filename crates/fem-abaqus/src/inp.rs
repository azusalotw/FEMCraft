//! 寫 Abaqus 輸入檔（.inp）。
//!
//! 沙漏控制明確指定 `HOURGLASS=STIFFNESS`，不靠 Abaqus 的預設值；係數不同時寫成倍率。
//! 接觸同樣把剛度寫成和這裡相同的數字。壓力用 Abaqus 自己的分布載重，其他載重換算成節點力，兩邊的節點力才會完全相同。

use fem_core::{Amplitude, BeamModel, ContactPair, ElementType, Explicit, Load, Model, Nonlinear, Profile, Result, ShellLoad, ShellModel};
use std::{collections::BTreeMap, fmt::Write};

/// 實體模型的分析方式。
#[derive(Clone, Debug, PartialEq)]
pub enum Step {
    Linear,
    Nonlinear(Nonlinear),
    Explicit(Explicit),
}

/// 寫進 `String` 不會失敗。
macro_rules! line {
    ($out:expr, $($arg:tt)*) => { let _ = writeln!($out, $($arg)*); };
}

/// Abaqus 每個數字最多 20 個字，而且要看得出是實數。
fn number(v: f64) -> String {
    if v == 0.0 {
        return "0.".into();
    }
    let short = format!("{v:E}");
    let text = if short.len() > 18 { format!("{v:.11E}") } else { short };
    if text.contains('.') { text } else { text.replace('E', ".E") }
}

fn numbers(v: &[f64]) -> String {
    v.iter().map(|&v| number(v)).collect::<Vec<_>>().join(", ")
}

/// Abaqus 的輸入檔只保證認得 ASCII。
fn header(out: &mut String, title: &str) {
    let title: String = title.chars().filter(|c| c.is_ascii() && !c.is_ascii_control()).collect();
    line!(out, "*HEADING\n{} (FEMCraft; mm, N, MPa, s, tonne)", title.trim());
    line!(out, "*PREPRINT, ECHO=NO, MODEL=NO, HISTORY=NO");
}

fn nodes(out: &mut String, nodes: &[[f64; 3]]) {
    line!(out, "*NODE, NSET=NALL");
    for (i, x) in nodes.iter().enumerate() {
        line!(out, "{}, {}", i + 1, numbers(x));
    }
}

/// 同一種元素，從第 `first` 個開始編號。沒有元素時不寫。
fn elements<const N: usize>(out: &mut String, first: usize, elements: &[[usize; N]], kind: &str) {
    if !elements.is_empty() {
        line!(out, "*ELEMENT, TYPE={kind}, ELSET=EALL");
    }
    for (e, ids) in elements.iter().enumerate() {
        let ids: Vec<String> = ids.iter().map(|n| (n + 1).to_string()).collect();
        line!(out, "{}, {}", first + e + 1, ids.join(", "));
    }
}

/// 截面 `i` 的元素組名稱。所有元素都相同時不必另外分組。
fn set(out: &mut String, i: usize, elements: &[usize], total: usize) -> String {
    if elements.len() == total {
        return "EALL".into();
    }
    let name = format!("SECTION-{}", i + 1);
    line!(out, "*ELSET, ELSET={name}");
    // Abaqus 每行最多 16 個編號。
    for row in elements.chunks(16) {
        line!(out, "{}", row.iter().map(|e| (e + 1).to_string()).collect::<Vec<_>>().join(", "));
    }
    name
}

/// `scale` 依序是位移、轉角的沙漏剛度倍率。
fn controls(out: &mut String, scale: [f64; 2]) {
    line!(out, "*SECTION CONTROLS, NAME=HOURGLASS, HOURGLASS=STIFFNESS\n{}", numbers(&[scale[0], scale[1], 1.0]));
}

fn elastic(out: &mut String, material: &fem_core::Elastic) {
    line!(out, "*MATERIAL, NAME=MATERIAL-1\n*ELASTIC\n{}", numbers(&[material.young(), material.poisson()]));
}

fn boundary(out: &mut String, fixed: &BTreeMap<(usize, usize), f64>, option: &str) {
    if !fixed.is_empty() || !option.is_empty() {
        line!(out, "*BOUNDARY{option}");
    }
    for (&(n, d), &v) in fixed {
        line!(out, "{}, {}, {}, {}", n + 1, d + 1, d + 1, number(v));
    }
}

/// 節點力，`option` 是接在關鍵字後面的選項。
fn forces<const N: usize>(out: &mut String, forces: &[[f64; N]], option: &str) {
    let all: Vec<_> = forces.iter().enumerate().flat_map(|(n, f)| f.iter().enumerate().map(move |(d, &v)| (n, d, v))).filter(|f| f.2 != 0.0).collect();
    if !all.is_empty() {
        line!(out, "*CLOAD{option}");
    }
    for (n, d, v) in all {
        line!(out, "{}, {}, {}", n + 1, d + 1, number(v));
    }
}

/// 元素面上的壓力。
fn pressures(out: &mut String, loads: &[(usize, String, f64)], option: &str) {
    if !loads.is_empty() {
        line!(out, "*DLOAD{option}");
    }
    for (e, label, v) in loads {
        line!(out, "{}, {label}, {}", e + 1, number(*v));
    }
}

/// `.dat` 裡的表格（積分點與節點），以及 `.odb` 裡的雲圖。`names` 是積分點的變數，`points` 是要輸出的截面點。
fn output(out: &mut String, points: &str, names: &[&str], plastic: bool) {
    for name in names {
        line!(out, "*EL PRINT, ELSET=EALL, POSITION=INTEGRATION POINTS, FREQUENCY=1, SUMMARY=NO\n{points}{name}");
    }
    for name in ["U", "RF"] {
        line!(out, "*NODE PRINT, NSET=NALL, FREQUENCY=1, SUMMARY=NO\n{name}");
    }
    line!(out, "*OUTPUT, FIELD, FREQUENCY=1");
    field(out, plastic);
}

fn field(out: &mut String, plastic: bool) {
    line!(out, "*NODE OUTPUT\nU, RF\n*ELEMENT OUTPUT, DIRECTIONS=YES\n{}", if plastic { "S, PEEQ" } else { "S" });
}

/// 一組表面：每行是元素與它的面。
fn surface(out: &mut String, name: &str, faces: &[(usize, usize)]) {
    line!(out, "*SURFACE, TYPE=ELEMENT, NAME={name}");
    faces.iter().for_each(|(e, f)| { line!(out, "{}, S{}", e + 1, f + 1); });
}

/// 接觸面與接觸性質，回傳 `*CONTACT PAIR` 的內容。Abaqus/Explicit 要把它放在 step 裡。
fn contact(out: &mut String, pairs: &[ContactPair], step: &Step) -> String {
    let explicit = matches!(step, Step::Explicit(_));
    let mut assigned = String::new();
    for (i, p) in pairs.iter().enumerate() {
        let i = i + 1;
        surface(out, &format!("SLAVE-{i}"), &p.slave);
        surface(out, &format!("MASTER-{i}"), &p.master);
        line!(out, "*SURFACE INTERACTION, NAME=CONTACT-{i}");
        if p.friction > 0.0 {
            line!(out, "*FRICTION{}\n{}", if explicit { "" } else { ", SLIP TOLERANCE=0.005" }, number(p.friction));
        }
        let option = if explicit {
            ", MECHANICAL CONSTRAINT=PENALTY"
        } else {
            line!(out, "*SURFACE BEHAVIOR, PENALTY=LINEAR\n{}", number(p.stiffness));
            // 一開始的小重疊不產生應力，兩邊的做法相同。
            if matches!(step, Step::Nonlinear(Nonlinear { large: true, .. })) {
                ", TYPE=SURFACE TO SURFACE, ADJUST=0."
            } else {
                ", TYPE=SURFACE TO SURFACE, ADJUST=0., SMALL SLIDING"
            }
        };
        line!(assigned, "*CONTACT PAIR, INTERACTION=CONTACT-{i}{option}\nSLAVE-{i}, MASTER-{i}");
    }
    assigned
}

/// 每個節點的初速度。
fn velocities(out: &mut String, velocity: &[[f64; 3]]) {
    if velocity.iter().any(|v| *v != [0.0; 3]) {
        line!(out, "*INITIAL CONDITIONS, TYPE=VELOCITY");
    }
    for (n, v) in velocity.iter().enumerate() {
        for (d, &v) in v.iter().enumerate().filter(|(_, v)| **v != 0.0) {
            line!(out, "{}, {}, {}", n + 1, d + 1, number(v));
        }
    }
}

/// 實體元素積分點要輸出的變數。
fn names(plastic: bool) -> &'static [&'static str] {
    if plastic { &["S", "PEEQ"] } else { &["S"] }
}

/// 放開的 step：拿掉全部載重和要放手的拘束，其餘拘束回到 0。
///
/// Abaqus 會把拿掉的載重與放手處的反力在這個 step 裡線性減到 0，和這裡的做法相同。
fn release(out: &mut String, model: &Model, large: &str, first: &str, plastic: bool) {
    line!(out, "*STEP, NAME=STEP-2, NLGEOM={large}, INC=10000\n*STATIC\n{first}, 1., 1.E-6, {first}");
    let kept = model.fixed.keys().filter(|k| !model.let_go.contains(k)).map(|&k| (k, 0.0)).collect();
    boundary(out, &kept, ", OP=NEW");
    line!(out, "*CLOAD, OP=NEW\n*DLOAD, OP=NEW");
    output(out, "", names(plastic), plastic);
}

/// 實體模型。`title` 只留下 ASCII 的部分。
pub fn solid(title: &str, model: &Model, step: &Step) -> Result<String> {
    let mut out = String::new();
    header(&mut out, title);
    let (kind, control) = match model.element {
        ElementType::C3D8 => ("C3D8", ""),
        ElementType::C3D8R { .. } => ("C3D8R", ", CONTROLS=HOURGLASS"),
    };
    let mesh = &model.mesh;
    let hexes = mesh.hexes.len();
    // 四面體沒有沙漏。
    let control = if hexes == 0 { "" } else { control };
    nodes(&mut out, &mesh.nodes);
    elements(&mut out, 0, &mesh.hexes, kind);
    elements(&mut out, hexes, &mesh.tet4, "C3D4");
    elements(&mut out, hexes + mesh.tet4.len(), &mesh.tet10, "C3D10");
    line!(out, "*SOLID SECTION, ELSET=EALL, MATERIAL=MATERIAL-1{control}");
    if let (ElementType::C3D8R { hourglass }, false) = (model.element, control.is_empty()) {
        let usual = if matches!(step, Step::Explicit(_)) { ElementType::C3D8R_EXPLICIT } else { ElementType::C3D8R };
        let ElementType::C3D8R { hourglass: usual } = usual else { unreachable!("兩個都是 C3D8R") };
        controls(&mut out, [hourglass / usual, 1.0]);
    }
    elastic(&mut out, &model.material);
    match step {
        Step::Nonlinear(Nonlinear { hardening: Some(h), .. }) => {
            line!(out, "*PLASTIC");
            h.points().iter().for_each(|p| { line!(out, "{}", numbers(p)); });
        }
        Step::Explicit(e) => { line!(out, "*DENSITY\n{}", number(e.density)); }
        _ => {}
    }

    // 沒有接觸時不必找接觸面，四面體也只能這樣用。
    let pairs = if model.contact.is_some() { model.contact_pairs()? } else { Vec::new() };
    let assigned = contact(&mut out, &pairs, step);
    if !matches!(step, Step::Explicit(_)) {
        out += &assigned;
    }

    let mut option = "";
    let mut plastic = false;
    let mut after = String::new();
    match step {
        Step::Linear => { line!(out, "*STEP, NAME=STEP-1, NLGEOM=NO\n*STATIC\n1., 1."); }
        Step::Nonlinear(n) => {
            plastic = n.hardening.is_some();
            // 每一段都和這裡一樣長，塑性的結果才能比較；難收斂時 Abaqus 仍會自動縮短。
            let first = number(1.0 / n.increments.max(1) as f64);
            let large = if n.large { "YES" } else { "NO" };
            line!(out, "*STEP, NAME=STEP-1, NLGEOM={large}, INC=10000\n*STATIC\n{first}, 1., 1.E-6, {first}");
            if n.release {
                release(&mut after, model, large, &first, plastic);
            }
        }
        Step::Explicit(e) => {
            if e.amplitude == Amplitude::Smooth {
                option = ", AMPLITUDE=RISE";
                line!(out, "*AMPLITUDE, NAME=RISE, DEFINITION=SMOOTH STEP\n0., 0., {}, 1.", number(e.duration));
            }
            velocities(&mut out, &model.velocity);
            // 零件會移動時，要用移動後的位置找接觸，Abaqus 必須打開 NLGEOM。
            let large = if pairs.is_empty() { "NO" } else { "YES" };
            // 這裡沒有二次的體積黏性。
            line!(out, "*STEP, NAME=STEP-1, NLGEOM={large}\n*DYNAMIC, EXPLICIT\n, {}\n*BULK VISCOSITY\n0.06, 0.", number(e.duration));
            out += &assigned;
        }
    }
    boundary(&mut out, &model.fixed, "");
    let faces: Vec<_> = model.loads.iter().filter_map(|l| match *l {
        Load::Pressure { element, face, pressure } => Some((element, format!("P{}", face + 1), pressure)),
        _ => None,
    }).collect();
    pressures(&mut out, &faces, option);
    forces(&mut out, &model.nodal_forces()?, option);
    if let Step::Explicit(e) = step {
        line!(out, "*OUTPUT, FIELD, NUMBER INTERVAL={}, TIME MARKS=YES", e.frames.max(1));
        field(&mut out, false);
    } else {
        output(&mut out, "", names(plastic), plastic);
    }
    let end = if pairs.is_empty() { "*END STEP" } else { "*CONTACT OUTPUT\nCSTRESS\n*END STEP" };
    line!(out, "{end}");
    if !after.is_empty() {
        line!(out, "{after}{end}");
    }
    Ok(out)
}

/// 截面相同的元素放在一起，依第一次出現的順序。
fn groups<S: PartialEq + Copy>(sections: &[S]) -> Vec<(S, Vec<usize>)> {
    let mut out: Vec<(S, Vec<usize>)> = Vec::new();
    for (e, s) in sections.iter().enumerate() {
        match out.iter_mut().find(|g| g.0 == *s) {
            Some(g) => g.1.push(e),
            None => out.push((*s, vec![e])),
        }
    }
    out
}

/// 殼模型（S4R 與 S3R，線性靜力）。`title` 只留下 ASCII 的部分。
pub fn shell(title: &str, model: &ShellModel) -> Result<String> {
    let mut out = String::new();
    header(&mut out, title);
    let quads = model.mesh.quads.len();
    nodes(&mut out, &model.mesh.nodes);
    elements(&mut out, 0, &model.mesh.quads, "S4R");
    elements(&mut out, quads, &model.mesh.tris, "S3R");
    // 三角形沒有沙漏，只有四邊形需要指定。
    let control = if quads == 0 { "" } else { ", CONTROLS=HOURGLASS" };
    // Abaqus 的 OFFSET 是網格離中面多遠，正負和 `Section::middle` 相反。
    for (i, (section, elements)) in groups(&model.sections).into_iter().enumerate() {
        let set = set(&mut out, i, &elements, model.sections.len());
        line!(out, "*SHELL SECTION, ELSET={set}, MATERIAL=MATERIAL-1{control}, OFFSET={}", number(-section.middle));
        line!(out, "{}, 5", number(section.thickness));
    }
    let scale = model.hourglass / fem_core::shell4::HOURGLASS;
    if quads > 0 {
        controls(&mut out, [scale, scale]);
    }
    elastic(&mut out, &model.material);
    line!(out, "*STEP, NAME=STEP-1, NLGEOM=NO\n*STATIC\n1., 1.");
    boundary(&mut out, &model.fixed, "");
    // Abaqus 殼的壓力沿法線方向為正，這裡往正面內推為正。
    let faces: Vec<_> = model.loads.iter().filter_map(|l| match *l {
        ShellLoad::Pressure { element, pressure } => Some((element, "P".to_string(), -pressure)),
        _ => None,
    }).collect();
    pressures(&mut out, &faces, "");
    forces(&mut out, &model.nodal_forces()?, "");
    output(&mut out, "1, 5\n", &["S"], false);
    line!(out, "*END STEP");
    Ok(out)
}

/// Abaqus 斷面庫的名稱與尺寸，順序照手冊。
fn profile(p: &Profile) -> (&'static str, Vec<f64>) {
    match *p {
        Profile::Rect { a, b } => ("RECT", vec![a, b]),
        Profile::Circ { r } => ("CIRC", vec![r]),
        Profile::Pipe { r, t } => ("PIPE", vec![r, t]),
        Profile::Box { a, b, t } => ("BOX", vec![a, b, t, t, t, t]),
        // 第一個數是原點離底面多高；這裡的節點都在形心上。
        Profile::I { h, b, tf, tw } => ("I", vec![h / 2.0, h, b, b, tf, tf, tw]),
    }
}

/// 樑模型（B31，線性靜力）。`title` 只留下 ASCII 的部分。
pub fn beam(title: &str, model: &BeamModel) -> Result<String> {
    let mut out = String::new();
    header(&mut out, title);
    nodes(&mut out, &model.nodes);
    elements(&mut out, 0, &model.lines, "B31");
    for (i, ((shape, n1), elements)) in groups(&model.sections).into_iter().enumerate() {
        let set = set(&mut out, i, &elements, model.sections.len());
        let (name, size) = profile(&shape);
        line!(out, "*BEAM SECTION, ELSET={set}, MATERIAL=MATERIAL-1, SECTION={name}\n{}\n{}", numbers(&size), numbers(&n1));
    }
    elastic(&mut out, &model.material);
    line!(out, "*STEP, NAME=STEP-1, NLGEOM=NO\n*STATIC\n1., 1.");
    boundary(&mut out, &model.fixed, "");
    // 均布載重也寫成節點力，和這裡的算法完全相同。
    forces(&mut out, &model.nodal_forces()?, "");
    output(&mut out, "", &["SF", "SM"], false);
    line!(out, "*END STEP");
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use fem_core::{BeamLoad, Elastic, Hardening, Mesh, QuadMesh, Section};

    #[test]
    fn names_add_the_plastic_strain() {
        assert_eq!((names(false), names(true)), (&["S"][..], &["S", "PEEQ"][..]));
    }

    fn block(element: ElementType) -> Model {
        let mut m = Model::new(Mesh::block([0.0; 3], [2.0, 1.0, 1.0], [2, 1, 1]), Elastic::new(210_000.0, 0.3).unwrap(), element);
        m.fix([0], &[0, 2]);
        m.fixed.insert((3, 1), -0.25);
        m.loads.push(Load::Pressure { element: 1, face: 3, pressure: 5.0 });
        m.loads.push(Load::Traction { element: 1, face: 1, traction: [0.0, 0.0, 8.0] });
        m
    }

    fn has(text: &str, lines: &str) {
        assert!(text.contains(lines), "少了\n{lines}\n實際是\n{text}");
    }

    #[test]
    fn numbers_fit_the_abaqus_field() {
        assert_eq!(number(0.0), "0.");
        assert_eq!(number(-5.0), "-5.E0");
        assert_eq!(number(0.0125), "1.25E-2");
        for v in [1.0 / 3.0, -2e-150 / 3.0, 1.234_567_890_123_456_7e200] {
            assert!(number(v).len() <= 20);
            assert!((number(v).parse::<f64>().unwrap() / v - 1.0).abs() < 1e-11);
        }
    }

    #[test]
    fn a_linear_model_is_written_in_full() {
        let t = solid("Beam 樑", &block(ElementType::C3D8R), &Step::Linear).unwrap();
        assert!(t.is_ascii());
        has(&t, "*HEADING\nBeam (FEMCraft");
        has(&t, "*NODE, NSET=NALL\n1, 0., 0., 0.\n2, 1.E0, 0., 0.\n");
        has(&t, "*ELEMENT, TYPE=C3D8R, ELSET=EALL\n1, 1, 2, 5, 4, 7, 8, 11, 10\n2, ");
        has(&t, "*SOLID SECTION, ELSET=EALL, MATERIAL=MATERIAL-1, CONTROLS=HOURGLASS\n*SECTION CONTROLS, NAME=HOURGLASS, HOURGLASS=STIFFNESS\n1.E0, 1.E0, 1.E0\n");
        has(&t, "*ELASTIC\n2.1E5, 3.E-1\n");
        has(&t, "*BOUNDARY\n1, 1, 1, 0.\n1, 3, 3, 0.\n4, 2, 2, -2.5E-1\n");
        has(&t, "*DLOAD\n2, P4, 5.E0\n*CLOAD\n");
        let forces: Vec<Vec<f64>> = t.split("*CLOAD\n").nth(1).unwrap().lines().take_while(|l| !l.starts_with('*'))
            .map(|l| l.split(',').map(|v| v.trim().parse().unwrap()).collect()).collect();
        assert_eq!(forces.iter().map(|f| [f[0], f[1]]).collect::<Vec<_>>(), [[8.0, 3.0], [9.0, 3.0], [11.0, 3.0], [12.0, 3.0]]);
        assert!(forces.iter().all(|f| (f[2] - 2.0).abs() < 1e-12));
        assert!(!t.contains("*PLASTIC") && !t.contains("PEEQ"));
        assert!(t.ends_with("*END STEP\n"));
    }

    #[test]
    fn full_integration_has_no_hourglass_control() {
        let t = solid("", &block(ElementType::C3D8), &Step::Linear).unwrap();
        has(&t, "TYPE=C3D8,");
        assert!(!t.contains("CONTROLS"));
    }

    #[test]
    fn nonlinear_steps_carry_the_curve_and_increments() {
        let n = Nonlinear { hardening: Some(Hardening::new(vec![[250.0, 0.0], [400.0, 0.2]]).unwrap()), large: true, increments: 4, release: false };
        let t = solid("", &block(ElementType::C3D8R { hourglass: 0.01 }), &Step::Nonlinear(n)).unwrap();
        has(&t, "*PLASTIC\n2.5E2, 0.\n4.E2, 2.E-1\n");
        has(&t, "NLGEOM=YES, INC=10000\n*STATIC\n2.5E-1, 1., 1.E-6, 2.5E-1\n");
        has(&t, "HOURGLASS=STIFFNESS\n2.E0, 1.E0, 1.E0\n");
        has(&t, "SUMMARY=NO\nPEEQ\n");
    }

    #[test]
    fn release_is_a_second_step_that_removes_everything() {
        let mut m = block(ElementType::C3D8);
        let n = |release| Step::Nonlinear(Nonlinear { hardening: None, large: true, increments: 4, release });
        assert!(!solid("", &m, &n(false)).unwrap().contains("STEP-2"));
        let second = |m: &Model| solid("", m, &n(true)).unwrap().split("*STEP, NAME=STEP-2").nth(1).unwrap().to_string();
        // 沒有指定放手時，指定位移回到 0。
        let t = second(&m);
        has(&t, ", NLGEOM=YES, INC=10000\n*STATIC\n2.5E-1, 1., 1.E-6, 2.5E-1\n*BOUNDARY, OP=NEW\n1, 1, 1, 0.\n1, 3, 3, 0.\n4, 2, 2, 0.\n*CLOAD, OP=NEW\n*DLOAD, OP=NEW\n*EL PRINT");
        assert!(t.ends_with("*END STEP\n"));
        m.let_go.insert((3, 1));
        has(&second(&m), "OP=NEW\n1, 1, 1, 0.\n1, 3, 3, 0.\n*CLOAD");
    }

    #[test]
    fn boundary_can_be_empty_when_it_replaces_the_old_ones() {
        let mut t = String::new();
        boundary(&mut t, &BTreeMap::new(), "");
        assert_eq!(t, "");
        boundary(&mut t, &BTreeMap::new(), ", OP=NEW");
        assert_eq!(t, "*BOUNDARY, OP=NEW\n");
    }

    #[test]
    fn explicit_steps_use_the_density_and_amplitude() {
        let e = Explicit { density: 7.85e-9, duration: 0.002, amplitude: Amplitude::Smooth, frames: 20 };
        let t = solid("", &block(ElementType::C3D8R_EXPLICIT), &Step::Explicit(e)).unwrap();
        has(&t, "*DENSITY\n7.85E-9\n");
        has(&t, "DEFINITION=SMOOTH STEP\n0., 0., 2.E-3, 1.\n*STEP");
        has(&t, "*DYNAMIC, EXPLICIT\n, 2.E-3\n*BULK VISCOSITY\n0.06, 0.\n");
        has(&t, "*DLOAD, AMPLITUDE=RISE\n");
        has(&t, "*CLOAD, AMPLITUDE=RISE\n");
        has(&t, "HOURGLASS=STIFFNESS\n1.E0,");
        has(&t, "NUMBER INTERVAL=20, TIME MARKS=YES\n");
        // Abaqus/Explicit 不能把表格寫到 .dat。
        assert!(!t.contains("PRINT, NSET") && !t.contains("EL PRINT"));
        let sudden = Step::Explicit(Explicit { amplitude: Amplitude::Instant, ..e });
        assert!(!solid("", &block(ElementType::C3D8), &sudden).unwrap().contains("AMPLITUDE"));
    }

    /// 上下兩個方塊，接觸面在 z = 1。下面的是第 1 個元素。
    fn stacked() -> Model {
        let mut mesh = Mesh::block([0.0; 3], [1.0; 3], [1; 3]);
        let top = Mesh::block([0.0, 0.0, 1.0], [1.0, 1.0, 2.0], [1; 3]);
        mesh.nodes.extend(top.nodes);
        mesh.hexes.extend(top.hexes.iter().map(|h| h.map(|n| n + 8)));
        let mut m = Model::new(mesh, Elastic::new(210_000.0, 0.3).unwrap(), ElementType::C3D8);
        m.fix(0..4, &[0, 1, 2]);
        m.contact = Some(fem_core::Contact { bodies: vec![0, 1], friction: 0.2 });
        m
    }

    #[test]
    fn static_contact_carries_the_stiffness_and_friction() {
        let m = stacked();
        let k = m.contact_pairs().unwrap()[0].stiffness;
        let n = |large| Step::Nonlinear(Nonlinear { hardening: None, large, increments: 1, release: false });
        let t = solid("", &m, &n(false)).unwrap();
        has(&t, "*SURFACE INTERACTION, NAME=CONTACT-1\n*FRICTION, SLIP TOLERANCE=0.005\n2.E-1\n*SURFACE BEHAVIOR, PENALTY=LINEAR\n");
        has(&t, &format!("PENALTY=LINEAR\n{}\n*CONTACT PAIR, INTERACTION=CONTACT-1, TYPE=SURFACE TO SURFACE, ADJUST=0., SMALL SLIDING\nSLAVE-1, MASTER-1\n*STEP", number(k)));
        has(&t, "*CONTACT OUTPUT\nCSTRESS\n*END STEP");
        assert!(!solid("", &m, &n(true)).unwrap().contains("SMALL SLIDING"));
        let mut glued = m;
        glued.contact = None;
        assert!(!solid("", &glued, &n(false)).unwrap().contains("CONTACT"));
    }

    #[test]
    fn explicit_contact_belongs_to_the_step() {
        let mut m = stacked();
        m.contact.as_mut().unwrap().friction = 0.0;
        m.velocity = (0..16).map(|i| [0.0, 0.0, if i < 8 { 0.0 } else { -1000.0 }]).collect();
        let e = Explicit { density: 7.85e-9, duration: 0.002, amplitude: Amplitude::Instant, frames: 20 };
        let t = solid("", &m, &Step::Explicit(e)).unwrap();
        has(&t, "*INITIAL CONDITIONS, TYPE=VELOCITY\n9, 3, -1.E3\n");
        has(&t, "NLGEOM=YES\n*DYNAMIC, EXPLICIT\n");
        has(&t, "0.06, 0.\n*CONTACT PAIR, INTERACTION=CONTACT-1, MECHANICAL CONSTRAINT=PENALTY\nSLAVE-1, MASTER-1\n");
        assert!(!t.contains("*FRICTION") && !t.contains("SURFACE BEHAVIOR"));
    }

    #[test]
    fn surfaces_name_elements_and_faces_from_one() {
        let mut t = String::new();
        surface(&mut t, "A", &[(0, 5), (11, 0)]);
        assert_eq!(t, "*SURFACE, TYPE=ELEMENT, NAME=A\n1, S6\n12, S1\n");
    }

    #[test]
    fn contact_numbers_every_pair() {
        let pair = ContactPair { slave: vec![(0, 0)], master: vec![(1, 1)], stiffness: 5.0, friction: 0.0 };
        let mut t = String::new();
        let assigned = contact(&mut t, &[pair.clone(), pair], &Step::Linear);
        assert!(t.contains("NAME=MASTER-2\n2, S2\n") && assigned.ends_with("SLAVE-2, MASTER-2\n"));
        assert_eq!(contact(&mut t, &[], &Step::Linear), "");
    }

    #[test]
    fn velocities_skip_nodes_at_rest() {
        let mut t = String::new();
        velocities(&mut t, &[[0.0; 3], [2.0, 0.0, -1.0]]);
        assert_eq!(t, "*INITIAL CONDITIONS, TYPE=VELOCITY\n2, 1, 2.E0\n2, 3, -1.E0\n");
        t.clear();
        velocities(&mut t, &[[0.0; 3]]);
        assert!(t.is_empty());
    }

    #[test]
    fn shells_flip_the_signs_abaqus_defines_differently() {
        let mesh = QuadMesh { nodes: vec![[0.0; 3], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]], quads: vec![[0, 1, 2, 3]], tris: Vec::new() };
        let mut m = ShellModel::new(mesh, Elastic::new(1.0, 0.0).unwrap(), Section { thickness: 0.1, middle: -0.5 });
        m.fix([0], &[5]);
        m.loads.push(ShellLoad::Pressure { element: 0, pressure: 2.0 });
        m.loads.push(ShellLoad::Node { node: 2, force: [0.0; 3], moment: [0.0, 3.0, 0.0] });
        let t = shell("", &m).unwrap();
        has(&t, "OFFSET=5.E-1\n1.E-1, 5\n");
        has(&t, "*BOUNDARY\n1, 6, 6, 0.\n");
        has(&t, "*DLOAD\n1, P, -2.E0\n*CLOAD\n3, 5, 3.E0\n");
        has(&t, "SUMMARY=NO\n1, 5\nS\n");
    }

    #[test]
    fn groups_collect_equal_sections() {
        let s = |thickness| Section { thickness, middle: 0.0 };
        assert_eq!(groups(&[s(1.0), s(2.0), s(1.0)]), [(s(1.0), vec![0, 2]), (s(2.0), vec![1])]);
        assert!(groups::<Section>(&[]).is_empty());
    }

    #[test]
    fn different_sections_get_their_own_element_sets() {
        let nodes = (0..=20).flat_map(|i| [[f64::from(i), 0.0, 0.0], [f64::from(i), 1.0, 0.0]]).collect();
        let mesh = QuadMesh { nodes, quads: (0..20).map(|i| [2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1]).collect(), tris: Vec::new() };
        let mut m = ShellModel::new(mesh, Elastic::new(1.0, 0.0).unwrap(), Section { thickness: 8.0, middle: 0.0 });
        has(&shell("", &m).unwrap(), "*SHELL SECTION, ELSET=EALL,");
        m.sections[1].thickness = 5.5;
        let t = shell("", &m).unwrap();
        has(&t, "*ELSET, ELSET=SECTION-1\n1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17\n18, 19, 20\n*SHELL SECTION, ELSET=SECTION-1,");
        has(&t, "*ELSET, ELSET=SECTION-2\n2\n*SHELL SECTION, ELSET=SECTION-2, MATERIAL=MATERIAL-1, CONTROLS=HOURGLASS, OFFSET=0.\n5.5E0, 5\n");
        assert!(!t.contains("*SHELL SECTION, ELSET=EALL"));
    }

    #[test]
    fn tetrahedra_have_no_controls() {
        let mut m = block(ElementType::C3D8R);
        m.loads.clear();
        m.mesh = m.mesh.into_tet4();
        m.loads.push(Load::Pressure { element: 2, face: 3, pressure: 5.0 });
        let t = solid("", &m, &Step::Linear).unwrap();
        has(&t, "*ELEMENT, TYPE=C3D4, ELSET=EALL\n1, ");
        has(&t, "*SOLID SECTION, ELSET=EALL, MATERIAL=MATERIAL-1\n*MATERIAL");
        has(&t, "*DLOAD\n3, P4, 5.E0\n");
        assert!(!t.contains("C3D8") && !t.contains("CONTROLS"));
        m.mesh = m.mesh.into_tet10();
        let t = solid("", &m, &Step::Linear).unwrap();
        let first = t.split("TYPE=C3D10, ELSET=EALL\n").nth(1).unwrap().lines().next().unwrap();
        assert_eq!(first.split(',').count(), 11);
    }

    #[test]
    fn elements_continue_the_numbering() {
        let mut t = String::new();
        elements(&mut t, 0, &[[0usize; 4]; 0], "C3D4");
        assert!(t.is_empty());
        elements(&mut t, 7, &[[0, 1, 2], [3, 4, 5]], "S3R");
        assert_eq!(t, "*ELEMENT, TYPE=S3R, ELSET=EALL\n8, 1, 2, 3\n9, 4, 5, 6\n");
        t.clear();
        nodes(&mut t, &[[1.0, 0.0, 2.0]]);
        assert_eq!(t, "*NODE, NSET=NALL\n1, 1.E0, 0., 2.E0\n");
    }

    #[test]
    fn set_is_written_only_for_part_of_the_elements() {
        let mut t = String::new();
        assert_eq!((set(&mut t, 0, &[0, 1], 2).as_str(), t.as_str()), ("EALL", ""));
        assert_eq!((set(&mut t, 1, &[0, 2], 3).as_str(), t.as_str()), ("SECTION-2", "*ELSET, ELSET=SECTION-2\n1, 3\n"));
    }

    #[test]
    fn triangular_shells_follow_the_quads() {
        let nodes = vec![[0.0; 3], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0], [2.0, 0.0, 0.0]];
        let mesh = QuadMesh { nodes, quads: vec![[0, 1, 2, 3]], tris: vec![[1, 4, 2]] };
        let mut m = ShellModel::new(mesh, Elastic::new(1.0, 0.0).unwrap(), Section { thickness: 0.1, middle: 0.0 });
        let t = shell("", &m).unwrap();
        has(&t, "TYPE=S4R, ELSET=EALL\n1, 1, 2, 3, 4\n*ELEMENT, TYPE=S3R, ELSET=EALL\n2, 2, 5, 3\n");
        assert!(t.contains("CONTROLS=HOURGLASS"));
        m.mesh.quads.clear();
        m.sections.pop();
        assert!(!shell("", &m).unwrap().contains("HOURGLASS"));
    }

    #[test]
    fn profiles_use_the_abaqus_library() {
        assert_eq!(profile(&Profile::Rect { a: 1.0, b: 2.0 }), ("RECT", vec![1.0, 2.0]));
        assert_eq!(profile(&Profile::Circ { r: 3.0 }), ("CIRC", vec![3.0]));
        assert_eq!(profile(&Profile::Pipe { r: 3.0, t: 1.0 }), ("PIPE", vec![3.0, 1.0]));
        assert_eq!(profile(&Profile::Box { a: 3.0, b: 4.0, t: 1.0 }), ("BOX", vec![3.0, 4.0, 1.0, 1.0, 1.0, 1.0]));
        assert_eq!(profile(&Profile::I { h: 10.0, b: 5.0, tf: 2.0, tw: 1.0 }), ("I", vec![5.0, 10.0, 5.0, 5.0, 2.0, 2.0, 1.0]));
    }

    #[test]
    fn beams_carry_their_section_and_direction() {
        let rect = (Profile::Rect { a: 1.0, b: 2.0 }, [0.0, 1.0, 0.0]);
        let mut m = BeamModel {
            nodes: vec![[0.0; 3], [4.0, 0.0, 0.0], [8.0, 0.0, 0.0]], lines: vec![[0, 1], [1, 2]], sections: vec![rect; 2],
            material: Elastic::new(1.0, 0.0).unwrap(), loads: vec![BeamLoad::Line { element: 1, force: [0.0, 0.0, 2.0], moment: [0.0; 3] }], fixed: BTreeMap::new(),
        };
        m.fix([0], &[0, 5]);
        let t = beam("", &m).unwrap();
        has(&t, "*ELEMENT, TYPE=B31, ELSET=EALL\n1, 1, 2\n2, 2, 3\n*BEAM SECTION, ELSET=EALL, MATERIAL=MATERIAL-1, SECTION=RECT\n1.E0, 2.E0\n0., 1.E0, 0.\n*MATERIAL");
        has(&t, "*BOUNDARY\n1, 1, 1, 0.\n1, 6, 6, 0.\n*CLOAD\n2, 3, 4.E0\n3, 3, 4.E0\n");
        has(&t, "SUMMARY=NO\nSF\n");
        has(&t, "SUMMARY=NO\nSM\n");
        m.sections[1].0 = Profile::Circ { r: 1.0 };
        has(&beam("", &m).unwrap(), "*ELSET, ELSET=SECTION-2\n2\n*BEAM SECTION, ELSET=SECTION-2,");
        m.sections.pop();
        assert!(beam("", &m).is_err());
    }

    #[test]
    fn broken_models_are_refused() {
        let mut m = block(ElementType::C3D8);
        m.loads.push(Load::Force { node: 99, force: [0.0; 3] });
        assert!(solid("", &m, &Step::Linear).is_err());
    }
}
