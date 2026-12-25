//! 面的四邊形網格，以及從 STEP 到殼應力的流程。

use fem_core::{Elastic, Section, ShellLoad, ShellModel};
use fem_geom::{CutPlane, Cutter, FaceKind, P3, Solid, read_step};
use fem_mesh::{Error, FaceId, FaceProblem, Seeds, ShellMesh, check_face, shell_mesh};

fn load(name: &str) -> Solid {
    let path = format!("{}/../fem-geom/tests/data/{name}.step", env!("CARGO_MANIFEST_DIR"));
    read_step(&std::fs::read_to_string(path).unwrap()).unwrap().solids.remove(0)
}

fn cut(parts: Vec<Solid>, origin: P3, normal: P3) -> Vec<Solid> {
    let plane = Cutter::Plane(CutPlane::new(origin, normal).unwrap());
    parts.iter().flat_map(|p| p.split(&plane).unwrap()).collect()
}

/// 面內部一點與法線都符合條件的面。
fn faces(parts: &[Solid], keep: impl Fn(P3, P3) -> bool) -> Vec<FaceId> {
    let mut out = Vec::new();
    for (p, s) in parts.iter().enumerate() {
        let display = s.display_mesh(0.05).unwrap();
        for f in 0..s.faces().len() {
            let at = s.face_samples(&display, f, 1)[0];
            if keep(at, display.face_normal(f as u32, at)) {
                out.push((p, f));
            }
        }
    }
    out
}

fn build(parts: &[Solid], faces: &[FaceId], size: f64) -> Result<ShellMesh, Error> {
    shell_mesh(&parts.iter().collect::<Vec<_>>(), faces, &Seeds::size(size))
}

fn area(m: &ShellMesh) -> f64 {
    (0..m.mesh.quads.len()).map(|e| m.mesh.area(e)).sum()
}

fn near(got: f64, want: f64, relative: f64) {
    assert!((got / want - 1.0).abs() < relative, "得到 {got}，應為 {want}");
}

/// 方樑的六個面合起來是封閉的盒子：每條元素邊恰好屬於兩個元素，法線都朝外。
#[test]
fn a_closed_box_is_watertight_and_faces_outwards() {
    let parts = [load("beam")];
    let m = build(&parts, &(0..6).map(|f| (0, f)).collect::<Vec<_>>(), 5.0).unwrap();
    near(area(&m), 2.0 * (2000.0 + 1000.0 + 200.0), 1e-9);
    let mut sides = std::collections::BTreeMap::<[usize; 2], i32>::new();
    for q in &m.mesh.quads {
        for i in 0..4 {
            let (a, b) = (q[i], q[(i + 1) % 4]);
            *sides.entry([a.min(b), a.max(b)]).or_default() += if a < b { 1 } else { 100 };
        }
    }
    assert!(sides.values().all(|&n| n == 101), "相鄰元素走共用邊的方向要相反");
    // 散度定理：朝外時得到正的體積。
    let volume: f64 = m.mesh.quads.iter().map(|q| {
        let [a, b, c, d] = q.map(|i| m.mesh.nodes[i]);
        let triple = |a: P3, b: P3, c: P3| -> f64 { (0..3).map(|k| a[k] * (b[(k + 1) % 3] * c[(k + 2) % 3] - b[(k + 2) % 3] * c[(k + 1) % 3])).sum::<f64>() / 6.0 };
        triple(a, b, c) + triple(a, c, d)
    }).sum();
    near(volume, 20_000.0, 1e-9);
}

/// 只切十字的有孔平板：上表面是四個五邊形。
#[test]
fn five_sided_faces_around_a_hole() {
    let parts = cut(cut(vec![load("plate_hole")], [0.0; 3], [1.0, 0.0, 0.0]), [0.0; 3], [0.0, 1.0, 0.0]);
    let whole = [load("plate_hole")];
    let top = |parts: &[Solid]| faces(parts, |_, n| n[2] > 0.9);
    let id = top(&whole)[0];
    assert_eq!(check_face(&whole[0], id.1), Err(FaceProblem::Hole));
    assert!(matches!(build(&whole, &[id], 5.0), Err(Error::Face(f, FaceProblem::Hole)) if f == id));
    let chosen = top(&parts);
    assert_eq!(chosen.len(), 4);
    let m = build(&parts, &chosen, 3.0).unwrap();
    near(area(&m), 20_000.0 - 400.0 * std::f64::consts::PI, 2e-3);
    assert!(m.worst().0 > 0.3, "{}", m.worst().0);
    // 切割面從兩側各選一次，是同一個面。
    let inner = faces(&parts, |p, n| p[0].abs() < 1e-9 && n[0].abs() > 0.9 && p[1] > 0.0);
    assert_eq!(inner.len(), 2);
    assert!(matches!(build(&parts, &inner, 5.0), Err(Error::SameFace(..))));
}

/// 階梯軸的圓柱面切十字後，節點都要在圓柱上。
#[test]
fn curved_faces() {
    let parts = cut(cut(vec![load("shaft")], [0.0; 3], [1.0, 0.0, 0.0]), [0.0; 3], [0.0, 1.0, 0.0]);
    let round: Vec<FaceId> = faces(&parts, |p, _| p[0].hypot(p[1]) > 15.0 && p[2] > 1.0 && p[2] < 59.0).into_iter()
        .filter(|&(p, f)| parts[p].faces()[f].kind == FaceKind::Cylinder).collect();
    assert_eq!(round.len(), 4);
    let m = build(&parts, &round, 2.0).unwrap();
    assert!(m.mesh.nodes.iter().all(|p| (p[0].hypot(p[1]) - 20.0).abs() < 1e-6));
    near(area(&m), 2.0 * std::f64::consts::PI * 20.0 * 60.0, 3e-3);
}

/// 有孔平板受拉，用上表面加偏移的殼：孔邊應力約為 Heywood 有限寬公式的值。
#[test]
fn stress_concentration_of_a_plate_in_tension() {
    let parts = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 2.0, 0.0], [1.0, -2.0, 0.0]]
        .into_iter().fold(vec![load("plate_hole")], |p, n| cut(p, [0.0; 3], n));
    let top = faces(&parts, |_, n| n[2] > 0.9);
    let end = |x: f64| faces(&parts, |p, _| (p[0] - x).abs() < 1e-9);
    let m = build(&parts, &top, 2.0).unwrap();
    let mut model = ShellModel::new(m.mesh.clone(), Elastic::new(210_000.0, 0.3).unwrap(), Section { thickness: 10.0, middle: 0.0 });
    // 左右端面沒切網格，條件落在它們和上表面的交線上。
    let left: Vec<usize> = end(-100.0).into_iter().flat_map(|f| m.face_nodes(f)).collect();
    assert!(!left.is_empty() && left.iter().all(|&n| (m.mesh.nodes[n][0] + 100.0).abs() < 1e-9));
    model.fix(left, &[0, 2, 4]);
    model.fix(m.mesh.nodes_where(|p| p[0].abs() < 1e-9), &[1]);
    let pull = 100.0;
    let edges: Vec<[usize; 2]> = end(100.0).into_iter().flat_map(|f| m.borders[&f].clone()).collect();
    model.fixed.retain(|&(n, d), _| d != 1 || m.mesh.nodes[n][1] > 49.0);
    model.loads.extend(edges.into_iter().map(|nodes| ShellLoad::Edge { nodes, traction: [pull * 10.0, 0.0, 0.0] }));
    let s = model.solve().unwrap();
    near(-s.reaction.iter().map(|r| r[0]).sum::<f64>(), pull * 1000.0, 1e-6);
    // 直徑 40、寬 100：淨截面應力集中係數 2 + (1 - d/W)³ = 2.216，換回總截面除以 1 - d/W。
    let kt = 2.216 / 0.6;
    let peak = s.stress.iter().map(|v| v[1][0]).fold(0.0, f64::max);
    // 應力在元素中心，離孔邊半個元素，會偏低。
    assert!(peak / pull < kt && peak / pull > 0.88 * kt, "{} 應略小於 {kt}", peak / pull);
}

/// 邊上的點、面上的線：節點要落在點上，相鄰的面仍然共用節點。
#[test]
fn points_and_lines_shape_the_shell_mesh() {
    let beam = load("beam");
    let up = |parts: &[Solid]| faces(parts, |p, _| (p[2] - 10.0).abs() < 1e-9);
    let top = up(std::slice::from_ref(&beam))[0].1;
    let plane = CutPlane::through([30.0, 0.0, 10.0], [60.0, 20.0, 10.0], [30.0, 0.0, 0.0]).unwrap();
    let parts = [beam.split_face(top, plane).unwrap()];
    let halves = up(&parts);
    assert_eq!(halves.len(), 2);
    let mut seeds = Seeds::size(4.0);
    // 對邊的點位置不同，也有一點在線上。
    seeds.points = vec![[13.0, 0.0, 10.0], [21.0, 20.0, 10.0], [45.0, 10.0, 10.0]];
    let m = shell_mesh(&[&parts[0]], &halves, &seeds).unwrap();
    near(area(&m), 2000.0, 1e-9);
    assert!(m.worst().0 > 0.3, "{}", m.worst().0);
    for p in seeds.points.iter().chain(&[[30.0, 0.0, 10.0], [60.0, 20.0, 10.0]]) {
        assert!(m.mesh.nodes.iter().any(|q| fem_geom::distance(*q, *p) < 1e-6), "{p:?}");
    }
    // 線上的節點由兩個面共用。
    let shared = m.face_nodes(halves[0]).into_iter().filter(|n| m.face_nodes(halves[1]).contains(n)).count();
    assert!(shared > 5, "{shared}");
}
