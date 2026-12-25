//! 階段 0 驗收：SolidCraft 的核心讀 OpenCASCADE 寫出的 STEP，切開後和 OpenCASCADE 算的體積比較。
//! tests/data/ 由 tools/occt-check 產生。

use fem_geom::{CutPlane, Cutter, FaceKind, Ray, Solid, read_step, shared_faces};

const DATA: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data");

fn load(name: &str) -> Solid {
    let text = std::fs::read_to_string(format!("{DATA}/{name}.step")).unwrap();
    let mut read = read_step(&text).unwrap();
    assert_eq!(read.solids.len(), 1, "{name}");
    assert!(read.warnings.is_empty(), "{name}: {:?}", read.warnings);
    read.solids.remove(0)
}

fn close(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() <= 1e-6 * want.abs(), "{what}: 得到 {got}，應為 {want}");
}

#[test]
fn volumes_match_opencascade_before_and_after_cutting() {
    let csv = std::fs::read_to_string(format!("{DATA}/reference.csv")).unwrap();
    let mut rows = 0;
    for line in csv.lines().skip(1) {
        let mut cells = line.split(',');
        let name = cells.next().unwrap();
        let n: Vec<f64> = cells.map(|c| c.parse().unwrap()).collect();
        let solid = load(name);
        close(solid.volume().unwrap(), n[0], name);
        let plane = CutPlane::new([n[1], n[2], n[3]], [n[4], n[5], n[6]]).unwrap();
        let parts = solid.split(&Cutter::Plane(plane)).unwrap();
        let (mut front, mut back) = (0.0, 0.0);
        for p in &parts {
            let [lo, hi] = p.bounds().unwrap();
            // 頂點離平面最遠的那個決定在哪一側；球形等沒有頂點的零件不在樣本裡。
            let far = p.vertices().iter()
                .map(|q| (0..3).map(|i| (q[i] - plane.origin[i]) * plane.normal[i]).sum::<f64>())
                .max_by(|a, b| a.abs().total_cmp(&b.abs())).unwrap();
            assert!(lo.iter().zip(&hi).all(|(l, h)| l < h));
            *(if far > 0.0 { &mut front } else { &mut back }) += p.volume().unwrap();
        }
        close(front, n[7], &format!("{name} 前側 {plane:?}"));
        close(back, n[8], &format!("{name} 後側 {plane:?}"));
        rows += 1;
    }
    assert_eq!(rows, 10);
}

#[test]
fn neighbours_after_a_cut_share_exactly_one_matching_face() {
    // 有孔板切過孔中心：共用面有兩塊（孔的兩邊）。
    for (name, origin, normal, faces) in [
        ("beam", [37.0, 0.0, 0.0], [1.0, 0.0, 0.0], 1),
        ("beam", [50.0, 10.0, 5.0], [1.0, 1.0, 0.3], 1),
        ("plate_hole", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], 2),
        ("h_beam", [100.0, 0.0, 0.0], [1.0, 0.0, 0.0], 1),
    ] {
        let parts = load(name).split(&Cutter::Plane(CutPlane::new(origin, normal).unwrap())).unwrap();
        assert_eq!(parts.len(), 2, "{name}");
        let shared = shared_faces(&parts[0], &parts[1], 1e-6);
        assert_eq!(shared.len(), faces, "{name}: {shared:?}");
    }
}

#[test]
fn cutting_a_plate_with_a_hole_into_quarters_keeps_every_interface() {
    let x = CutPlane::new([0.0; 3], [1.0, 0.0, 0.0]).unwrap();
    let y = CutPlane::new([0.0; 3], [0.0, 1.0, 0.0]).unwrap();
    let quarters: Vec<Solid> = load("plate_hole").split(&Cutter::Plane(x)).unwrap().iter().flat_map(|p| p.split(&Cutter::Plane(y)).unwrap()).collect();
    assert_eq!(quarters.len(), 4);
    let mut interfaces = 0;
    for i in 0..4 {
        close(quarters[i].volume().unwrap(), 187_433.629_385_641 / 4.0, "四分之一板");
        for j in i + 1..4 {
            interfaces += shared_faces(&quarters[i], &quarters[j], 1e-6).len();
        }
    }
    assert_eq!(interfaces, 4);
}

#[test]
fn a_plane_that_misses_leaves_the_solid_whole() {
    let beam = load("beam");
    let parts = beam.split(&Cutter::Plane(CutPlane::new([500.0, 0.0, 0.0], [1.0, 0.0, 0.0]).unwrap())).unwrap();
    assert_eq!(parts.len(), 1);
    close(parts[0].volume().unwrap(), 20_000.0, "沒切到");
}

#[test]
fn collinear_points_are_no_plane() {
    assert!(CutPlane::through([0.0; 3], [1.0; 3], [2.0; 3]).is_err());
}

#[test]
fn a_ray_picks_the_nearest_face() {
    let beam = load("beam");
    let mesh = beam.display_mesh(0.1).unwrap();
    assert_eq!(beam.faces().len(), 6);
    let hit = mesh.pick(&Ray { origin: [50.0, 10.0, 100.0], direction: [0.0, 0.0, -1.0] }).unwrap();
    assert!((hit.point[2] - 10.0).abs() < 1e-9, "應打到上表面：{hit:?}");
    let below = mesh.pick(&Ray { origin: [50.0, 10.0, -100.0], direction: [0.0, 0.0, 1.0] }).unwrap();
    assert_ne!(hit.face, below.face);
    assert!(mesh.pick(&Ray { origin: [500.0, 10.0, 100.0], direction: [0.0, 0.0, -1.0] }).is_none());
}

#[test]
fn garbage_is_an_error_not_a_crash() {
    assert!(read_step("這不是 STEP").is_err());
    assert!(read_step("").is_err());
}

/// 階梯軸沿小直徑的圓柱面切開：得到貫穿的芯軸和外環。
#[test]
fn a_cylinder_face_cuts_beyond_its_own_extent() {
    let shaft = load("shaft");
    let small = (0..shaft.faces().len()).filter(|&f| shaft.faces()[f].kind == FaceKind::Cylinder)
        .find(|&f| shaft.face_samples(&shaft.display_mesh(0.1).unwrap(), f, 1).iter().all(|p| p[0].hypot(p[1]) < 15.0)).unwrap();
    let mut volumes: Vec<f64> = shaft.split(&Cutter::Face(&shaft, small)).unwrap().iter().map(|p| p.volume().unwrap()).collect();
    volumes.sort_by(f64::total_cmp);
    let pi = std::f64::consts::PI;
    assert_eq!(volumes.len(), 2);
    close(volumes[0], pi * (400.0 - 144.0) * 60.0, "外環");
    close(volumes[1], pi * 144.0 * 120.0, "芯軸");
}

/// 在上表面畫一條線：多一個面，形狀不變；沿線可以把實體切開。
#[test]
fn a_line_splits_a_face_and_then_the_solid() {
    let beam = load("beam");
    let top = (0..6).find(|&f| beam.face_contains(f, [50.0, 10.0, 10.0], 1e-6)).unwrap();
    // 從 (30, 0) 斜到 (60, 20)。
    let marked = beam.split_face(top, CutPlane::through([30.0, 0.0, 10.0], [60.0, 20.0, 10.0], [30.0, 0.0, 0.0]).unwrap()).unwrap();
    assert_eq!(marked.faces().len(), 7);
    close(marked.volume().unwrap(), 20_000.0, "畫線後");
    let lines: Vec<_> = (0..marked.edges().len()).filter_map(|e| marked.line_plane(e)).collect();
    assert_eq!(lines.len(), 1, "原本的稜線不算");
    let mut parts: Vec<f64> = marked.split(&Cutter::Plane(lines[0])).unwrap().iter().map(|p| p.volume().unwrap()).collect();
    parts.sort_by(f64::total_cmp);
    close(parts[0], 45.0 * 200.0, "左半");
    close(parts[1], 55.0 * 200.0, "右半");
}

#[test]
fn a_line_across_a_hole_is_refused() {
    let plate = load("plate_hole");
    let top = plate.faces().iter().position(|f| f.loops.len() == 2).unwrap();
    assert!(plate.split_face(top, CutPlane::new([0.0; 3], [0.0, 1.0, 0.0]).unwrap()).is_err());
}

#[test]
fn a_point_on_an_edge_has_a_fraction() {
    let beam = load("beam");
    let long = (0..12).find(|&e| (beam.edge_length(e) - 100.0).abs() < 1e-9).unwrap();
    let p = beam.edge_points(long, &[0.3])[0];
    assert!((beam.edge_fraction(long, p, 1e-6).unwrap() - 0.3).abs() < 1e-12);
    assert!(beam.edge_fraction(long, [50.0, 10.0, 5.0], 1e-6).is_none());
    // 圓弧也一樣。
    let shaft = load("shaft").split(&Cutter::Plane(CutPlane::new([0.0; 3], [1.0, 0.0, 0.0]).unwrap())).unwrap().remove(0);
    let arc = (0..shaft.edges().len()).find(|&e| !shaft.edges()[e].straight).unwrap();
    let p = shaft.edge_points(arc, &[0.37])[0];
    assert!((shaft.edge_fraction(arc, p, 1e-6).unwrap() - 0.37).abs() < 1e-5);
}
