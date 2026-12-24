//! 從 STEP 到應力的完整流程。

use fem_core::{Elastic, ElementType, Load, Model, hex8::Hex8};
use fem_geom::{CutPlane, Solid, read_step};
use fem_mesh::{Error, HexMesh, Unmeshable, check, mesh};

fn load(name: &str) -> Solid {
    let path = format!("{}/../fem-geom/tests/data/{name}.step", env!("CARGO_MANIFEST_DIR"));
    read_step(&std::fs::read_to_string(path).unwrap()).unwrap().solids.remove(0)
}

fn cut(parts: Vec<Solid>, origin: [f64; 3], normal: [f64; 3]) -> Vec<Solid> {
    let plane = CutPlane::new(origin, normal).unwrap();
    parts.iter().flat_map(|p| p.split(&plane).unwrap()).collect()
}

/// 200×100×10 的板，中央孔半徑 20；切過中心線與對角線成 8 塊。
fn plate() -> Vec<Solid> {
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 2.0, 0.0], [1.0, -2.0, 0.0]]
        .into_iter().fold(vec![load("plate_hole")], |p, n| cut(p, [0.0; 3], n))
}

fn mesh_all(parts: &[Solid], size: f64) -> HexMesh {
    mesh(&parts.iter().collect::<Vec<_>>(), size).unwrap()
}

fn volume(m: &HexMesh) -> f64 {
    m.mesh.hexes.iter().map(|h| Hex8::new(ElementType::C3D8, &h.map(|i| m.mesh.nodes[i]), 1.0).unwrap().volume()).sum()
}

#[test]
fn a_box_gets_a_regular_mesh() {
    let m = mesh_all(&[load("beam")], 5.0);
    assert_eq!(m.mesh.hexes.len(), 20 * 4 * 2);
    assert_eq!(m.mesh.nodes.len(), 21 * 5 * 3);
    assert!(m.worst_quality() > 1.0 - 1e-9);
    assert!((volume(&m) - 20_000.0).abs() < 1e-6);
}

#[test]
fn neighbouring_blocks_share_nodes() {
    // 斜切後兩塊的元素份數和面的方向都可能不同，節點仍要一一對上。
    let parts = cut(cut(vec![load("beam")], [37.0, 0.0, 0.0], [1.0, 0.2, 0.0]), [0.0, 0.0, 4.0], [0.0, 0.0, 1.0]);
    assert_eq!(parts.len(), 4);
    let m = mesh_all(&parts, 4.0);
    assert!((volume(&m) - 20_000.0).abs() < 1e-6);
    // 有任何一處沒接上，內部就會多出表面。
    let on_box = |n: usize| {
        let p = m.mesh.nodes[n];
        (0..3).map(|a| [0, 1].map(|s| (p[a] - s as f64 * [100.0, 20.0, 10.0][a]).abs() < 1e-6)).collect::<Vec<_>>()
    };
    for f in m.mesh.boundary() {
        let sides = m.mesh.face_nodes(f).map(on_box);
        assert!((0..6).any(|k| sides.iter().all(|s| s[k / 2][k % 2])), "內部有沒接上的面 {f:?}");
    }
}

#[test]
fn unsupported_shapes_say_why() {
    assert_eq!(check(&load("plate_hole")).err(), Some(Unmeshable::Hole(check_hole())));
    let quarter = cut(cut(vec![load("plate_hole")], [0.0; 3], [1.0, 0.0, 0.0]), [0.0; 3], [0.0, 1.0, 0.0]);
    assert_eq!(check(&quarter[0]).err(), Some(Unmeshable::Faces(7)));
    assert!(matches!(mesh(&[&load("beam"), &quarter[0]], 5.0), Err(Error::Unmeshable(v)) if v.len() == 1 && v[0].0 == 1));
    assert!(matches!(mesh(&[&load("beam")], 0.0), Err(Error::Size)));
    assert!(matches!(mesh(&[&load("beam")], 1e-3), Err(Error::TooMany(_))));
}

fn check_hole() -> usize {
    load("plate_hole").faces().iter().position(|f| f.loops.len() == 2).unwrap()
}

/// 有孔平板拉伸。孔邊最大應力以 Heywood 公式計算：
/// 淨斷面應力集中係數 2 + (1 − d/W)³，d/W = 0.4。
#[test]
fn stress_concentration_at_a_hole() {
    let parts = plate();
    assert_eq!(parts.len(), 8);
    let theory = 100.0 / 0.6 * (2.0 + 0.6f64.powi(3));
    let m = mesh_all(&parts, 5.0);
    println!("{} 元素，品質 {:.3}，體積 {}", m.mesh.hexes.len(), m.worst_quality(), volume(&m));
    assert!((volume(&m) / 187_433.629_385_641 - 1.0).abs() < 2e-3);
    // 對角線切面和長邊夾 26.57°，品質不可能高於它的正弦 1/√5；內部不該比這更差。
    assert!(m.worst_quality() > 1.0 / 5f64.sqrt() - 1e-6);
    // 孔壁節點必須真的在圓柱面上。
    for (p, s) in parts.iter().enumerate() {
        for (f, _) in s.faces().iter().enumerate().filter(|(_, f)| f.kind == fem_geom::FaceKind::Cylinder) {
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
