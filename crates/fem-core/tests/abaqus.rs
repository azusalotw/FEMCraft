//! 和 Abaqus 2016 手冊公布的結果比較。數字是手冊印出來的，所以容許誤差主要是它的有效位數。
//!
//! - Verification Guide 1.2.1：單一元素的最低自然頻率
//! - Getting Started 4.1：懸臂樑，C3D8 與 C3D8R
//! - Benchmarks Guide 2.3.1、2.3.2、2.3.4、2.3.5、2.3.7：圓柱屋頂、受壓圓柱、斜板、懸臂樑、扭轉樑

use fem_core::{Elastic, ElementType, Hardening, Load, Mesh, Model, P3, QuadMesh, Section, ShellLoad, ShellModel, hex8::Hex8};
use std::f64::consts::FRAC_PI_2;

const ALL: [usize; 6] = [0, 1, 2, 3, 4, 5];

fn near(got: f64, want: f64, tol: f64, what: &str) {
    println!("{what}: {got:.5}，Abaqus {want}");
    assert!((got - want).abs() <= tol, "{what}: 得到 {got}，Abaqus 是 {want}（容許 {tol}）");
}

/// 單一正方體的最低自然頻率：C3D8 是 4.186e7，C3D8R 是 1.184e6。同樣的質量，所以比值和材料、尺寸無關。
#[test]
fn single_element_eigenvalues() {
    let steel = Elastic::new(1.0, 0.3).unwrap();
    let cube = fem_core::hex8::CORNERS.map(|c| c.map(|v| 0.5 * v));
    let lowest = |kind| {
        let k = Hex8::new(kind, &cube, steel.shear()).unwrap().stiffness(&steel);
        let eigen = faer::Mat::<f64>::from_fn(24, 24, |i, j| k[i][j]).self_adjoint_eigenvalues(faer::Side::Lower).unwrap();
        eigen.into_iter().filter(|v| *v > 1e-9).fold(f64::INFINITY, f64::min)
    };
    near(1e2 * lowest(ElementType::C3D8R) / lowest(ElementType::C3D8), 1e2 * 1.184e6 / 4.186e7, 2e-3, "C3D8R／C3D8");
}

/// 懸臂樑端點撓度除以 `beam`（樑理論值）。`n` 是長度、深度的份數，寬度只有一個元素。
fn cantilever(kind: ElementType, n: [usize; 2], [l, d, w]: P3, e: f64, p: f64, beam: f64) -> f64 {
    let mut m = Model::new(Mesh::block([0.0; 3], [l, w, d], [n[0], 1, n[1]]), Elastic::new(e, 0.0).unwrap(), kind);
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 1, 2]);
    for (element, face) in m.mesh.boundary() {
        if m.mesh.face_nodes((element, face)).iter().all(|&i| m.mesh.nodes[i][0] == l) {
            m.loads.push(Load::Traction { element, face, traction: [0.0, 0.0, -p / (d * w)] });
        }
    }
    -m.solve().unwrap().displacement[n[0]][2] / beam
}

#[test]
fn getting_started_cantilever() {
    let run = |kind, l, d| cantilever(kind, [l, d], [150.0, 5.0, 2.5], 70e3, 5.0, 3.09);
    for (l, d, full, reduced, tolerance) in [
        // 厚度只有一個元素時，減積分元素只剩沙漏剛度在抵抗，答案直接就是沙漏剛度的大小。
        (6, 1, 0.077, 70.1, 0.1),
        (12, 2, 0.248, 1.323, 0.005),
        (12, 4, 0.243, 1.063, 0.001),
        (24, 8, 0.563, 1.015, 0.001),
    ] {
        near(run(ElementType::C3D8, l, d), full, 0.006, &format!("C3D8 {d}×{l}"));
        near(run(ElementType::C3D8R, l, d), reduced, tolerance, &format!("C3D8R {d}×{l}"));
    }
}

#[test]
fn benchmark_cantilever() {
    let run = |kind, l, d| cantilever(kind, [l, d], [6.0, 0.2, 0.1], 1e7, 1.0, 0.108);
    for (l, d, full, reduced) in [(4, 2, 0.034, 1.306), (4, 4, 0.034, 1.050), (16, 8, 0.364, 1.016)] {
        near(run(ElementType::C3D8, l, d), full, 0.002, &format!("C3D8 {d}×{l}"));
        near(run(ElementType::C3D8R, l, d), reduced, 0.001, &format!("C3D8R {d}×{l}"));
    }
}

/// 參數 (s, t) 由 0 到 1 的曲面，切成 n×m 個元素。
fn surface(n: usize, m: usize, at: impl Fn(f64, f64) -> P3) -> QuadMesh {
    let mut mesh = QuadMesh::default();
    for j in 0..=m {
        mesh.nodes.extend((0..=n).map(|i| at(i as f64 / n as f64, j as f64 / m as f64)));
    }
    for j in 0..m {
        for i in 0..n {
            let a = i + (n + 1) * j;
            mesh.quads.push([a, a + 1, a + n + 2, a + n + 1]);
        }
    }
    mesh
}

fn shell(mesh: QuadMesh, e: f64, nu: f64, thickness: f64) -> ShellModel {
    ShellModel::new(mesh, Elastic::new(e, nu).unwrap(), Section { thickness, middle: 0.0 })
}

/// 每個四邊形切成兩個三角形，`lean` 決定第 (i, j) 個的對角線往哪邊斜。
fn halved(n: usize, mut mesh: QuadMesh, lean: impl Fn(usize, usize) -> bool) -> QuadMesh {
    mesh.tris = mesh.quads.drain(..).enumerate().flat_map(|(q, [a, b, c, d])| {
        if lean(q % n, q / n) { [[a, b, c], [a, c, d]] } else { [[a, b, d], [b, c, d]] }
    }).collect();
    mesh
}

/// 手冊沒說四邊形的對角線往哪邊切，粗網格時影響很大，所以只要求網格加密後一致，粗網格的容許差放寬。
#[test]
fn s3r_benchmarks() {
    for (n, want, tolerance) in [(4, 2.587, 0.015), (8, 3.154, 0.002), (18, 3.500, 0.002)] {
        let quads = cylinder(n, 40f64.to_radians(), 0.0);
        let mut m = shell(halved(n, quads.mesh, |_, _| false), 3e6, 0.0, 3.0);
        m.fixed = quads.fixed;
        m.loads.extend((0..2 * n * n).map(|element| ShellLoad::Traction { element, traction: [0.0, 0.0, -0.625] }));
        near(-m.solve().unwrap().displacement[n][2] / want, 1.0, tolerance, &format!("S3R 屋頂 {n}×{n}"));
    }
    for (n, want, tolerance) in [(10, 1.328, 0.08), (20, 1.674, 0.025)] {
        let quads = cylinder(n, FRAC_PI_2, 0.3);
        let mut m = shell(halved(n, quads.mesh, |i, j| (i + j) % 2 == 1), 3e6, 0.3, 3.0);
        m.fixed = quads.fixed;
        m.fix(m.mesh.nodes_where(|x| x[2].abs() < 1e-9), &[2, 3, 4]);
        m.loads.push(ShellLoad::Node { node: 0, force: [0.0, 0.0, -0.25], moment: [0.0; 3] });
        near(-1e5 * m.solve().unwrap().displacement[0][2] / want, 1.0, tolerance, &format!("S3R 圓柱 {n}×{n}"));
    }
    for (angle, wants) in [(90.0f64, [1.425, 1.462]), (80.0, [1.343, 1.391]), (60.0, [0.812, 0.913]), (40.0, [0.292, 0.346]), (30.0, [0.125, 0.148])] {
        for ((n, want), tolerance) in [8, 14].into_iter().zip(wants).zip([0.06, 0.015]) {
            // 對角線朝向板的中心。
            let mut m = skew(angle, n, |mesh| halved(n, mesh, |i, j| (i < n / 2) == (j < n / 2)));
            m.loads.extend((0..2 * n * n).map(|element| ShellLoad::Pressure { element, pressure: 1.0 }));
            near(-1e3 * m.solve().unwrap().displacement[(n + 1) * (n + 1) / 2][2] / want, 1.0, tolerance, &format!("S3R 斜板 {angle}° {n}×{n}"));
        }
    }
    for (thickness, wants, tolerance) in [(0.32, [5.405e-3, 1.696e-3], 0.015), (0.05, [1.383, 0.3417], 0.005)] {
        for (axis, want) in [(1, wants[0]), (2, wants[1])] {
            let m = twisted(48, 8, thickness, axis, |mesh| halved(48, mesh, |_, _| true));
            near(m.solve().unwrap().displacement[48 + 49 * 4][axis] / want, 1.0, tolerance, &format!("S3R 扭轉樑 厚 {thickness} 方向 {axis}"));
        }
    }
}

/// 八分之一或四分之一圓柱：t = 1 有隔板，其他邊對稱。
fn cylinder(n: usize, angle: f64, nu: f64) -> ShellModel {
    let mesh = surface(n, n, |s, t| {
        let (sin, cos) = (angle * s).sin_cos();
        [300.0 * sin, 300.0 * t, 300.0 * cos]
    });
    let mut m = shell(mesh, 3e6, nu, 3.0);
    m.fix(m.mesh.nodes_where(|x| x[1] == 300.0), &[0, 2]);
    m.fix(m.mesh.nodes_where(|x| x[1] == 0.0), &[1, 3, 5]);
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 4, 5]);
    m
}

#[test]
fn barrel_vault_roof() {
    for (n, want) in [(4, 4.298), (8, 3.776), (18, 3.646)] {
        let mut m = cylinder(n, 40f64.to_radians(), 0.0);
        m.loads.extend((0..n * n).map(|element| ShellLoad::Traction { element, traction: [0.0, 0.0, -0.625] }));
        near(-m.solve().unwrap().displacement[n][2], want, 0.002, &format!("屋頂 {n}×{n}"));
    }
}

#[test]
fn pinched_cylinder() {
    for (n, want) in [(5, 1.089), (10, 1.591), (20, 1.779)] {
        let mut m = cylinder(n, FRAC_PI_2, 0.3);
        m.fix(m.mesh.nodes_where(|x| x[2].abs() < 1e-9), &[2, 3, 4]);
        m.loads.push(ShellLoad::Node { node: 0, force: [0.0, 0.0, -0.25], moment: [0.0; 3] });
        near(-1e5 * m.solve().unwrap().displacement[0][2], want, 0.0015, &format!("圓柱 {n}×{n}"));
    }
}

/// 邊長 1 的簡支斜板。
fn skew(angle: f64, n: usize, cut: impl Fn(QuadMesh) -> QuadMesh) -> ShellModel {
    let (sin, cos) = angle.to_radians().sin_cos();
    let mut m = shell(cut(surface(n, n, |s, t| [s + t * cos, t * sin, 0.0])), 30e6, 0.3, 0.01);
    let edge = (0..(n + 1) * (n + 1)).filter(|i| [0, n].contains(&(i % (n + 1))) || [0, n].contains(&(i / (n + 1))));
    m.fix(edge, &[2]);
    m.fix([0], &[0, 1]);
    m.fix([n], &[1]);
    m
}

/// 簡支斜板受均布壓力的中心撓度，mm。
#[test]
fn skew_plates() {
    for (angle, wants) in [
        (90.0f64, [1.498, 1.485, 1.483]),
        (80.0, [1.431, 1.415, 1.414]),
        (60.0, [0.969, 0.937, 0.936]),
        (40.0, [0.371, 0.353, 0.351]),
        (30.0, [0.153, 0.151, 0.149]),
    ] {
        for (n, want) in [4, 8, 14].into_iter().zip(wants) {
            let mut m = skew(angle, n, |mesh| mesh);
            m.loads.extend((0..n * n).map(|element| ShellLoad::Pressure { element, pressure: 1.0 }));
            let s = m.solve().unwrap();
            near(-1e3 * s.displacement[(n + 1) * (n + 1) / 2][2], want, 0.0015, &format!("斜板 {angle}° {n}×{n}"));
        }
    }
}

/// 扭轉 90 度的懸臂樑，端點中央受單位力。
fn twisted(n: usize, k: usize, thickness: f64, axis: usize, cut: impl Fn(QuadMesh) -> QuadMesh) -> ShellModel {
    let mesh = surface(n, k, |s, t| {
        let (sin, cos) = (FRAC_PI_2 * s).sin_cos();
        [12.0 * s, -1.1 * (t - 0.5) * sin, 1.1 * (t - 0.5) * cos]
    });
    let mut m = shell(cut(mesh), 29e6, 0.22, thickness);
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &ALL);
    m.loads.push(ShellLoad::Node { node: n + (n + 1) * k / 2, force: std::array::from_fn(|a| f64::from(a == axis)), moment: [0.0; 3] });
    m
}

/// 扭轉 90 度的樑，元素不是平面。粗網格還差到 2.5%，原因不明，可能是節點法線的算法不同。
#[test]
fn twisted_beam() {
    for (n, k, thickness, wants, tolerance) in [
        (12, 2, 0.32, [5.479e-3, 1.868e-3], 0.025),
        (24, 4, 0.32, [5.437e-3, 1.777e-3], 0.01),
        (48, 8, 0.32, [5.430e-3, 1.761e-3], 0.005),
        (12, 2, 0.05, [1.394, 0.3403], 0.015),
        (24, 4, 0.05, [1.389, 0.3422], 0.005),
        (48, 8, 0.05, [1.388, 0.3428], 0.005),
    ] {
        for (axis, want) in [(1, wants[0]), (2, wants[1])] {
            let m = twisted(n, k, thickness, axis, |mesh| mesh);
            let tip = n + (n + 1) * k / 2;
            near(m.solve().unwrap().displacement[tip][axis] / want, 1.0, tolerance, &format!("扭轉樑 {k}×{n} 厚 {thickness} 方向 {axis}"));
        }
    }
}

/// 匯出 .inp 要用的原始參數。
#[test]
fn inputs_can_be_read_back() {
    let m = Elastic::new(210e3, 0.3).unwrap();
    assert!((m.young() - 210e3).abs() < 1e-6 && (m.poisson() - 0.3).abs() < 1e-12);
    let table = [[250.0, 0.0], [400.0, 0.2]];
    assert_eq!(Hardening::new(table.to_vec()).unwrap().points(), table);
}

/// 節點力不含壓力，因為 .inp 的壓力另外寫成分布載重。
#[test]
fn nodal_forces_leave_out_pressure() {
    let steel = Elastic::new(210e3, 0.3).unwrap();
    let mut solid = Model::new(Mesh::block([0.0; 3], [1.0; 3], [1, 1, 1]), steel, ElementType::C3D8);
    solid.loads = vec![Load::Pressure { element: 0, face: 1, pressure: 5.0 }, Load::Traction { element: 0, face: 1, traction: [0.0, 0.0, 8.0] }];
    let sum = |f: &[P3]| -> P3 { std::array::from_fn(|a| f.iter().map(|v| v[a]).sum()) };
    let total = sum(&solid.nodal_forces().unwrap());
    assert!(total.iter().zip([0.0, 0.0, 8.0]).all(|(a, b)| (a - b).abs() < 1e-12), "{total:?}");

    let mut plate = shell(surface(1, 1, |s, t| [s, t, 0.0]), 210e3, 0.3, 0.1);
    plate.loads = vec![ShellLoad::Pressure { element: 0, pressure: 5.0 }, ShellLoad::Node { node: 2, force: [1.0, 2.0, 3.0], moment: [0.0, 4.0, 0.0] }];
    let f = plate.nodal_forces().unwrap();
    assert_eq!(f[2], [1.0, 2.0, 3.0, 0.0, 4.0, 0.0]);
    assert!(f.iter().enumerate().all(|(n, f)| n == 2 || *f == [0.0; 6]));
}
