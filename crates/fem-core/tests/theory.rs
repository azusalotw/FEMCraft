//! 和理論解比較。單位 mm、N、MPa。

use fem_core::{Elastic, ElementType, Error, Load, Mesh, Model, P3, hex8::Hex8, mises};

const KINDS: [ElementType; 2] = [ElementType::C3D8, ElementType::C3D8R];
const E: f64 = 210_000.0;

fn steel() -> Elastic {
    Elastic::new(E, 0.3).unwrap()
}

fn near(got: f64, want: f64, tol: f64, what: &str) {
    assert!((got - want).abs() <= tol, "{what}: 得到 {got}，應為 {want}（容許 {tol}）");
}

/// 內部節點亂移過的 3×3×3 網格，元素都不是長方體。
fn crooked() -> Mesh {
    let mut m = Mesh::block([0.0; 3], [3.0, 2.0, 1.0], [3; 3]);
    for (i, p) in m.nodes.iter_mut().enumerate() {
        let inside = (0..3).all(|a| p[a] > 1e-9 && p[a] < [3.0, 2.0, 1.0][a] - 1e-9);
        if inside {
            (0..3).for_each(|a| p[a] += 0.08 * ((i * 7 + a * 13) as f64).sin());
        }
    }
    m
}

/// Patch test：邊界給線性位移，內部位移與應力必須精確，網格歪斜也一樣。
#[test]
fn patch_test() {
    let field = |p: P3| -> P3 {
        [1e-3 * (p[0] + 0.5 * p[1] - 0.2 * p[2]), 1e-3 * (0.3 * p[0] - 0.7 * p[1] + 0.4 * p[2]), 1e-3 * (0.1 * p[0] + 0.6 * p[1] + 0.9 * p[2])]
    };
    let strain = [1e-3, -0.7e-3, 0.9e-3, 0.8e-3, -0.1e-3, 1.0e-3];
    let want = steel().stress(&strain);
    for kind in KINDS {
        let mut m = Model::new(crooked(), steel(), kind);
        for f in m.mesh.boundary() {
            for n in m.mesh.face_nodes(f) {
                (0..3).for_each(|d| { m.fixed.insert((n, d), field(m.mesh.nodes[n])[d]); });
            }
        }
        assert_eq!(m.fixed.len(), 3 * (64 - 8), "只有 8 個內部節點沒有拘束");
        let s = m.solve().unwrap();
        for (u, &x) in s.displacement.iter().zip(&m.mesh.nodes) {
            (0..3).for_each(|a| near(u[a], field(x)[a], 1e-14, "位移"));
        }
        for v in s.stress.iter().flatten() {
            (0..6).for_each(|r| near(v[r], want[r], 1e-8, "應力"));
        }
        assert!(s.hourglass_energy < 1e-15 * s.strain_energy);
    }
}

/// 剛度矩陣必須對稱，而且只有 6 種剛體運動不耗能；C3D8R 拿掉沙漏剛度後會多 12 種。
#[test]
fn only_rigid_motion_is_free() {
    let x = [[0.0, 0.0, 0.0], [1.1, 0.1, 0.0], [1.0, 1.2, 0.1], [-0.1, 0.9, 0.0], [0.0, 0.1, 1.0], [1.0, 0.0, 1.1], [1.2, 1.0, 0.9], [0.0, 1.0, 1.0]];
    for (kind, free) in [(ElementType::C3D8, 6), (ElementType::C3D8R, 6), (ElementType::C3D8R { hourglass: 0.0 }, 18)] {
        let k = Hex8::new(kind, &x, steel().shear()).unwrap().stiffness(&steel());
        let m = faer::Mat::<f64>::from_fn(24, 24, |i, j| k[i][j]);
        for i in 0..24 {
            (0..24).for_each(|j| near(k[i][j], k[j][i], 1e-9 * E, "對稱"));
        }
        let eigen = m.self_adjoint_eigenvalues(faer::Side::Lower).unwrap();
        assert_eq!(eigen.iter().filter(|v| v.abs() < 1e-9 * E).count(), free, "{kind:?}: {eigen:?}");
    }
}

/// 單軸拉伸：σ = P/A，伸長 PL/EA，側向收縮 ν。
#[test]
fn bar_in_tension() {
    for kind in KINDS {
        let mut m = Model::new(Mesh::block([0.0; 3], [100.0, 20.0, 10.0], [10, 2, 2]), steel(), kind);
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0]);
        m.fix(m.mesh.nodes_where(|p| p[1] == 0.0), &[1]);
        m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[2]);
        for f in m.mesh.boundary() {
            if m.mesh.face_nodes(f).iter().all(|&n| m.mesh.nodes[n][0] == 100.0) {
                m.loads.push(Load::Pressure { element: f.0, face: f.1, pressure: -50.0 });
            }
        }
        let s = m.solve().unwrap();
        let end = m.mesh.nodes_where(|p| p == [100.0, 20.0, 10.0])[0];
        near(s.displacement[end][0], 50.0 / E * 100.0, 1e-10, "伸長");
        near(s.displacement[end][1], -0.3 * 50.0 / E * 20.0, 1e-10, "側向收縮");
        s.nodal_stress.iter().for_each(|v| near(mises(v), 50.0, 1e-8, "Mises"));
        near(s.reaction.iter().map(|r| r[0]).sum(), -50.0 * 200.0, 1e-6, "反力");
    }
}

/// 懸臂樑端點受力，對照 Timoshenko 樑理論。回傳有限元素與理論的比值。
fn cantilever(kind: ElementType, n: [usize; 3], nu: f64) -> f64 {
    let (l, b, h, p) = (200.0, 10.0, 20.0, 1000.0);
    let mut m = Model::new(Mesh::block([0.0; 3], [l, b, h], n), Elastic::new(E, nu).unwrap(), kind);
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 1, 2]);
    for f in m.mesh.boundary() {
        if m.mesh.face_nodes(f).iter().all(|&i| m.mesh.nodes[i][0] == l) {
            m.loads.push(Load::Traction { element: f.0, face: f.1, traction: [0.0, 0.0, -p / (b * h)] });
        }
    }
    let s = m.solve().unwrap();
    near(s.reaction.iter().map(|r| r[2]).sum(), p, 1e-6 * p, "反力");
    let tip = m.mesh.nodes_where(|x| x == [l, 0.0, 0.0])[0];
    let i = b * h * h * h / 12.0;
    let theory = p * l.powi(3) / (3.0 * E * i) + p * l * 2.0 * (1.0 + nu) / (5.0 / 6.0 * b * h * E);
    -s.displacement[tip][2] / theory
}

/// ν = 0：固定端限制側向收縮的三維效應不在樑理論裡，會讓兩者差約 0.5%，先排除。
#[test]
fn cantilever_converges_to_beam_theory() {
    for kind in KINDS {
        let error: Vec<f64> = [1, 2, 4].map(|k| (cantilever(kind, [20 * k, k, 4 * k], 0.0) - 1.0).abs()).to_vec();
        println!("{kind:?} 誤差 {error:?}");
        assert!(error[2] < 0.01, "{kind:?}: {error:?}");
        assert!(error[2] < error[0], "{kind:?} 加密後要更準：{error:?}");
    }
}

/// 接近不可壓縮時，沒有處理體積應變的元素會硬掉好幾倍。
#[test]
fn no_volumetric_locking() {
    for kind in KINDS {
        let r = cantilever(kind, [40, 2, 8], 0.4999);
        assert!((r - 1.0).abs() < 0.05, "{kind:?}: {r}");
    }
}

/// 自重下的柱：底部反力等於重量，底部應力 ρgL。
#[test]
fn column_under_its_own_weight() {
    for kind in KINDS {
        let mut m = Model::new(Mesh::block([0.0; 3], [10.0, 10.0, 100.0], [2, 2, 50]), Elastic::new(E, 0.0).unwrap(), kind);
        m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
        m.loads.push(Load::Body { force: [0.0, 0.0, -0.01] });
        let s = m.solve().unwrap();
        near(s.reaction.iter().map(|r| r[2]).sum(), 0.01 * 1e4, 1e-6, "反力");
        let top = m.mesh.nodes_where(|p| p[2] == 100.0)[0];
        near(s.displacement[top][2], -0.01 * 1e4 / (2.0 * E), 1e-9, "頂端下沉");
        // 第一個元素的中心在 z = 1。
        near(s.stress[0].iter().map(|v| v[2]).sum::<f64>() / s.stress[0].len() as f64, -0.99, 1e-6, "底部應力");
    }
}

#[test]
fn bad_models_are_reported() {
    let mut m = Model::new(Mesh::block([0.0; 3], [1.0; 3], [2; 3]), steel(), ElementType::C3D8R);
    m.loads.push(Load::Force { node: 26, force: [1.0, 0.0, 0.0] });
    assert_eq!(m.solve().unwrap_err(), Error::Singular, "完全沒有拘束");
    m.fix([0], &[0, 1, 2]);
    assert_eq!(m.solve().unwrap_err(), Error::Singular, "還能繞一點轉動");
    m.mesh.hexes[3].swap(0, 6);
    assert_eq!(m.solve().unwrap_err(), Error::Distorted(3));
    m.mesh.hexes[3][0] = 999;
    assert_eq!(m.solve().unwrap_err(), Error::NoNode(999));
    assert!(Elastic::new(E, 0.5).is_err());
    assert!(Elastic::new(f64::NAN, 0.3).is_err());
}
