//! 從 STEP 到應力的完整流程。

use fem_core::{Elastic, ElementType, Load, Model, hex8::Hex8};
use fem_geom::{CutPlane, Cutter, FaceKind, Solid, read_step};
use fem_mesh::{Error, HexMesh, Seeds, Unmeshable, check, mesh};

fn load(name: &str) -> Solid {
    let path = format!("{}/../fem-geom/tests/data/{name}.step", env!("CARGO_MANIFEST_DIR"));
    read_step(&std::fs::read_to_string(path).unwrap()).unwrap().solids.remove(0)
}

fn cut(parts: Vec<Solid>, origin: [f64; 3], normal: [f64; 3]) -> Vec<Solid> {
    let plane = Cutter::Plane(CutPlane::new(origin, normal).unwrap());
    parts.iter().flat_map(|p| p.split(&plane).unwrap()).collect()
}

/// 200×100×10 的板，中央孔半徑 20；切過中心線與對角線成 8 塊。
fn plate() -> Vec<Solid> {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 2.0, 0.0], [1.0, -2.0, 0.0]]
        .into_iter().fold(vec![load("plate_hole")], |p, n| cut(p, [0.0; 3], n))
}

fn mesh_all(parts: &[Solid], size: f64) -> HexMesh {
    mesh(&parts.iter().collect::<Vec<_>>(), &Seeds::size(size)).unwrap()
}

fn volume(m: &HexMesh) -> f64 {
    m.mesh.hexes.iter().map(|h| Hex8::new(ElementType::C3D8, &h.map(|i| m.mesh.nodes[i]), 1.0).unwrap().volume()).sum()
}

#[test]
fn a_box_gets_a_regular_mesh() {
    let m = mesh_all(&[load("beam")], 5.0);
    assert_eq!(m.mesh.hexes.len(), 20 * 4 * 2);
    assert_eq!(m.mesh.nodes.len(), 21 * 5 * 3);
    assert!(m.worst().0 > 1.0 - 1e-9);
    assert!((volume(&m) - 20_000.0).abs() < 1e-6);
}

/// 網格的表面積等於實體的表面積時，塊與塊之間沒有縫；`area` 是平面零件的精確值。
fn surface_area(m: &HexMesh) -> f64 {
    let model = Model::new(m.mesh.clone(), Elastic::new(1.0, 0.0).unwrap(), ElementType::C3D8);
    m.mesh.boundary().into_iter().map(|f| model.face_area(f)).sum()
}

fn near(got: f64, want: f64, relative: f64) {
    assert!((got / want - 1.0).abs() < relative, "得到 {got}，應為 {want}");
}

#[test]
fn neighbouring_blocks_share_nodes() {
    // 斜切後兩塊的元素份數和面的方向都可能不同，節點仍要一一對上。
    let parts = cut(cut(vec![load("beam")], [37.0, 0.0, 0.0], [1.0, 0.2, 0.0]), [0.0, 0.0, 4.0], [0.0, 0.0, 1.0]);
    assert_eq!(parts.len(), 4);
    let m = mesh_all(&parts, 4.0);
    near(volume(&m), 20_000.0, 1e-9);
    near(surface_area(&m), 2.0 * (2000.0 + 1000.0 + 200.0), 1e-9);
}

/// 只切十字的有孔平板：每塊的端面是五邊形。
#[test]
fn five_sided_prisms() {
    let parts = cut(cut(vec![load("plate_hole")], [0.0; 3], [1.0, 0.0, 0.0]), [0.0; 3], [0.0, 1.0, 0.0]);
    let m = mesh_all(&parts, 4.0);
    let pi = std::f64::consts::PI;
    near(volume(&m), 187_433.629_385_641, 2e-3);
    near(surface_area(&m), 2.0 * (20_000.0 - 400.0 * pi) + 6000.0 + 400.0 * pi, 2e-3);
    assert!(m.worst().0 > 0.3, "{}", m.worst().0);
}

/// 階梯軸：沿小圓柱面切出芯軸，再切階梯面與十字。芯軸是三邊形柱體，外環是六面體。
#[test]
fn a_stepped_shaft() {
    let shaft = load("shaft");
    let coarse = shaft.display_mesh(0.1).unwrap();
    let small = (0..shaft.faces().len()).find(|&f| {
        shaft.faces()[f].kind == FaceKind::Cylinder && shaft.face_samples(&coarse, f, 1).iter().all(|p| p[0].hypot(p[1]) < 15.0)
    }).unwrap();
    let ring_and_core = shaft.split(&Cutter::Face(&shaft, small)).unwrap();
    let crossed = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]].into_iter().fold(ring_and_core, |p, n| cut(p, [0.0; 3], n));
    // 芯軸比外環長，側面還是兩段，要在階梯處再切一刀。
    assert!(matches!(mesh(&crossed.iter().collect::<Vec<_>>(), &Seeds::size(4.0)), Err(Error::Unmeshable(v)) if v.len() == 4));
    let parts = cut(crossed, [0.0, 0.0, 60.0], [0.0, 0.0, 1.0]);
    assert_eq!(parts.len(), 12);
    let m = mesh_all(&parts, 3.0);
    let pi = std::f64::consts::PI;
    near(volume(&m), 102_541.584_213_171, 1e-2);
    near(surface_area(&m), 2.0 * pi * 400.0 + 2.0 * pi * (20.0 + 12.0) * 60.0, 1e-2);
    assert!(m.worst().0 > 0.4, "{}", m.worst().0);
}

#[test]
fn a_chosen_edge_sets_the_count_on_both_blocks() {
    let parts = cut(vec![load("beam")], [50.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    let short = |p: usize| (0..12).find(|&e| (parts[p].edge_length(e) - 10.0).abs() < 1e-9).unwrap();
    let mut seeds = Seeds::size(5.0);
    seeds.edges.insert((0, short(0)), 7);
    let m = mesh(&parts.iter().collect::<Vec<_>>(), &seeds).unwrap();
    assert_eq!(m.mesh.hexes.len(), 20 * 4 * 7);
}

/// 邊上的點一定有節點，而且相鄰的塊、長方體和柱體都接得起來。
#[test]
fn points_on_edges_become_nodes() {
    let has = |m: &HexMesh, p: [f64; 3]| m.mesh.nodes.iter().any(|q| fem_geom::distance(*q, p) < 1e-6);
    let parts = cut(cut(vec![load("beam")], [50.0, 0.0, 0.0], [1.0, 0.0, 0.0]), [0.0, 0.0, 5.0], [0.0, 0.0, 1.0]);
    let mut seeds = Seeds::size(5.0);
    // 一點在兩塊共用的內部邊上，一點在外面的長邊上。
    seeds.points = vec![[50.0, 7.3, 5.0], [13.0, 0.0, 0.0]];
    let m = mesh(&parts.iter().collect::<Vec<_>>(), &seeds).unwrap();
    assert!(seeds.points.iter().all(|&p| has(&m, p)));
    near(volume(&m), 20_000.0, 1e-9);
    near(surface_area(&m), 6400.0, 1e-9);

    // 五邊形柱體：點在被分成兩半的邊上，靠中央和靠邊各一個。
    let parts = cut(cut(vec![load("plate_hole")], [0.0; 3], [1.0, 0.0, 0.0]), [0.0; 3], [0.0, 1.0, 0.0]);
    let z = parts[0].vertices()[0][2];
    seeds.points = vec![[55.0, 0.0, z], [30.0, 50.0, z], [92.0, 50.0, z]];
    let m = mesh(&parts.iter().collect::<Vec<_>>(), &seeds).unwrap();
    assert!(seeds.points.iter().all(|&p| has(&m, p)));
    let pi = std::f64::consts::PI;
    near(surface_area(&m), 2.0 * (20_000.0 - 400.0 * pi) + 6000.0 + 400.0 * pi, 2e-3);
    assert!(m.worst().0 > 0.3, "{}", m.worst().0);
}

#[test]
fn partial_contact_is_reported() {
    let base = Solid::block([0.0; 3], [10.0, 10.0, 10.0]).unwrap();
    let small = Solid::block([0.0, 0.0, 10.0], [5.0, 10.0, 15.0]).unwrap();
    let same = Solid::block([0.0, 0.0, 10.0], [10.0, 10.0, 15.0]).unwrap();
    let apart = Solid::block([0.0, 0.0, 11.0], [5.0, 10.0, 15.0]).unwrap();
    let run = |other: &Solid| mesh(&[&base, other], &Seeds::size(5.0));
    assert!(matches!(run(&small), Err(Error::PartialContact(0, 1))));
    assert_eq!(run(&same).unwrap().mesh.nodes.len(), 9 * 4);
    assert!(run(&apart).is_ok());
}

#[test]
fn unsupported_shapes_say_why() {
    let hole = load("plate_hole").faces().iter().position(|f| f.loops.len() == 2).unwrap();
    assert_eq!(check(&load("plate_hole")), Err(Unmeshable::Hole(hole)));
    let beam = load("beam");
    let try_mesh = |solids: &[&Solid], size: f64| mesh(solids, &Seeds::size(size));
    assert!(matches!(try_mesh(&[&beam, &load("plate_hole")], 5.0), Err(Error::Unmeshable(v)) if v.len() == 1 && v[0].0 == 1));
    assert!(matches!(try_mesh(&[&beam], 0.0), Err(Error::Size)));
    assert!(matches!(try_mesh(&[&beam], 1e-3), Err(Error::TooMany(_))));
    let top = (0..6).find(|&f| beam.face_contains(f, [50.0, 10.0, 10.0], 1e-6)).unwrap();
    let marked = beam.split_face(top, CutPlane::new([50.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap()).unwrap();
    assert!(matches!(check(&marked), Err(Unmeshable::Line(..))));
    // 凹的 H 形截面要切成幾塊，不能硬切。
    assert!(check(&load("h_beam")).is_err());
}

/// 有孔平板拉伸。孔邊最大應力以 Heywood 公式計算：
/// 淨斷面應力集中係數 2 + (1 − d/W)³，d/W = 0.4。
#[test]
fn stress_concentration_at_a_hole() {
    let parts = plate();
    assert_eq!(parts.len(), 8);
    let theory = 100.0 / 0.6 * (2.0 + 0.6f64.powi(3));
    let m = mesh_all(&parts, 5.0);
    println!("{} 元素，品質 {:.3}，體積 {}", m.mesh.hexes.len(), m.worst().0, volume(&m));
    assert!((volume(&m) / 187_433.629_385_641 - 1.0).abs() < 2e-3);
    // 對角線切面和長邊夾 26.57°，品質不可能高於它的正弦 1/√5；內部不該比這更差。
    assert!(m.worst().0 > 1.0 / 5f64.sqrt() - 1e-6);
    // 孔壁節點必須真的在圓柱面上。
    for (p, s) in parts.iter().enumerate() {
        for (f, _) in s.faces().iter().enumerate().filter(|(_, f)| f.kind == FaceKind::Cylinder) {
            for n in m.face_nodes(p, f) {
                let [x, y, _] = m.mesh.nodes[n];
                assert!((x.hypot(y) - 20.0).abs() < 1e-6);
            }
        }
    }
    for kind in [ElementType::C3D8, ElementType::C3D8R] {
        let mut model = Model::new(m.mesh.clone(), Elastic::new(210_000.0, 0.3).unwrap(), kind);
        // 兩端拉伸；用對稱面的節點只擋住剛體運動。
        for f in model.mesh.boundary() {
            let x = model.mesh.face_nodes(f).map(|n| model.mesh.nodes[n][0].abs());
            if x.iter().all(|x| (x - 100.0).abs() < 1e-6) {
                model.loads.push(Load::Pressure { element: f.0, face: f.1, pressure: -100.0 });
            }
        }
        for a in 0..3 {
            let at = if a == 2 { model.mesh.nodes.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min) } else { 0.0 };
            model.fix(model.mesh.nodes_where(|p| (p[a] - at).abs() < 1e-6), &[a]);
        }
        let s = model.solve().unwrap();
        let peak = s.nodal_stress.iter().map(|s| s[0]).fold(0.0, f64::max);
        println!("{kind:?}：孔邊 {peak:.1}，理論 {theory:.1}");
        assert!((peak / theory - 1.0).abs() < 0.1, "{kind:?}: {peak} 對 {theory}");
    }
}
