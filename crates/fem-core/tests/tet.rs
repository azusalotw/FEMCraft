//! 四面體元素和理論解比較。單位 mm、N、MPa。

use fem_core::{Elastic, ElementType, Load, Mesh, Model, P3, tet::Tet};

const E: f64 = 210_000.0;

fn steel() -> Elastic {
    Elastic::new(E, 0.3).unwrap()
}

/// 內部節點亂移過的網格。
fn crooked(quadratic: bool) -> Mesh {
    let mut m = Mesh::block([0.0; 3], [3.0, 2.0, 1.0], [3; 3]).into_tet4();
    for (i, p) in m.nodes.iter_mut().enumerate() {
        if (0..3).all(|a| p[a] > 1e-9 && p[a] < [3.0, 2.0, 1.0][a] - 1e-9) {
            (0..3).for_each(|a| p[a] += 0.06 * ((i * 7 + a * 13) as f64).sin());
        }
    }
    if quadratic { m.into_tet10() } else { m }
}

/// Patch test：邊界給線性位移，內部位移與應力必須精確。
#[test]
fn patch_test() {
    let field = |p: P3| -> P3 {
        [1e-3 * (p[0] + 0.5 * p[1] - 0.2 * p[2]), 1e-3 * (0.3 * p[0] - 0.7 * p[1] + 0.4 * p[2]), 1e-3 * (0.1 * p[0] + 0.6 * p[1] + 0.9 * p[2])]
    };
    let want = steel().stress(&[1e-3, -0.7e-3, 0.9e-3, 0.8e-3, -0.1e-3, 1.0e-3]);
    for quadratic in [false, true] {
        let mut m = Model::new(crooked(quadratic), steel(), ElementType::C3D8);
        for f in m.mesh.boundary() {
            for n in m.mesh.facet(f) {
                (0..3).for_each(|d| { m.fixed.insert((n, d), field(m.mesh.nodes[n])[d]); });
            }
        }
        let s = m.solve().unwrap();
        for (u, &x) in s.displacement.iter().zip(&m.mesh.nodes) {
            assert!((0..3).all(|a| (u[a] - field(x)[a]).abs() < 1e-14));
        }
        assert!(s.stress.iter().flatten().chain(&s.nodal_stress).all(|v| (0..6).all(|r| (v[r] - want[r]).abs() < 1e-7)));
    }
}

/// 只有 6 種剛體運動不耗能。
#[test]
fn only_rigid_motion_is_free() {
    for quadratic in [false, true] {
        let m = crooked(quadratic);
        let x: Vec<P3> = m.element(40).iter().map(|&i| m.nodes[i]).collect();
        let k = Tet::new(&x).unwrap().stiffness(&steel());
        let n = 3 * x.len();
        let eigen = faer::Mat::<f64>::from_fn(n, n, |i, j| k[i * n + j]).self_adjoint_eigenvalues(faer::Side::Lower).unwrap();
        assert_eq!(eigen.iter().filter(|v| v.abs() < 1e-9 * E).count(), 6, "{eigen:?}");
    }
}

/// 懸臂樑端點受力，和 Timoshenko 樑理論比。
/// 蒲松比是 0，固定端才不會因為側向也被拉住而比樑理論硬。C3D10 很準；同樣網格的 C3D4 明顯過硬。
#[test]
fn cantilever() {
    let (l, b, h, p) = (100.0, 10.0, 10.0, 1000.0);
    let i = b * h * h * h / 12.0;
    let want = p * l * l * l / (3.0 * E * i) + p * l * 2.0 / (5.0 / 6.0 * b * h * E);
    let run = |quadratic: bool, n: usize| {
        let mesh = Mesh::block([0.0; 3], [l, b, h], [10 * n, n, n]).into_tet4();
        let mut m = Model::new(if quadratic { mesh.into_tet10() } else { mesh }, Elastic::new(E, 0.0).unwrap(), ElementType::C3D8);
        m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 1, 2]);
        let end: Vec<_> = m.mesh.boundary().into_iter().filter(|&f| m.mesh.facet(f).iter().all(|&n| m.mesh.nodes[n][0] == l)).collect();
        m.loads.extend(end.iter().map(|&(element, face)| Load::Traction { element, face, traction: [0.0, 0.0, -p / (b * h)] }));
        let s = m.solve().unwrap();
        assert!((s.reaction.iter().map(|r| r[2]).sum::<f64>() - p).abs() < 1e-6);
        let tip = m.mesh.nodes_where(|x| x[0] == l && x[1] == b / 2.0 && x[2] == h / 2.0)[0];
        -s.displacement[tip][2] / want
    };
    let (quadratic, linear) = (run(true, 2), run(false, 2));
    assert!((quadratic - 1.0).abs() < 0.02, "C3D10 是理論值的 {quadratic}");
    let fine = run(true, 4);
    assert!((fine - 1.0).abs() < 0.005 && fine > quadratic, "網格加密後更接近：{fine}");
    assert!((0.3..0.85).contains(&linear), "C3D4 是理論值的 {linear}");
}
