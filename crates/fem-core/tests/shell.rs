//! S4R 和理論解、公開的標準題比較。單位 mm、N、MPa（標準題沿用原題的數字）。

use fem_core::{Elastic, Error, P3, QuadMesh, Section, ShellLoad, ShellModel, mises, shell4::Shell4};

const ALL: [usize; 6] = [0, 1, 2, 3, 4, 5];
const E: f64 = 210_000.0;

fn near(got: f64, want: f64, tol: f64, what: &str) {
    assert!((got - want).abs() <= tol, "{what}: 得到 {got}，應為 {want}（容許 {tol}）");
}

fn section(thickness: f64) -> Section {
    Section { thickness, middle: 0.0 }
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

/// MacNeal–Harder 的 patch：外圍長方形，內部四個節點歪斜。`turn` 把整片轉到空間中。
fn patch(turn: impl Fn(P3) -> P3) -> QuadMesh {
    let nodes = [[0.0, 0.0], [0.24, 0.0], [0.24, 0.12], [0.0, 0.12], [0.04, 0.02], [0.18, 0.03], [0.16, 0.08], [0.08, 0.08]];
    QuadMesh {
        nodes: nodes.map(|[x, y]| turn([x, y, 0.0])).to_vec(),
        quads: vec![[0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7], [4, 5, 6, 7]],
        tris: Vec::new(),
    }
}

/// 任意的轉動，讓元素不平行於座標面。
fn turn(p: P3) -> P3 {
    let ((s, c), (t, d)) = (0.7f64.sin_cos(), 0.4f64.sin_cos());
    let q = [p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]];
    [d * q[0] + t * q[2], q[1], -t * q[0] + d * q[2]]
}

/// Patch test：邊界給常應變或常曲率的位移，內部節點與應力必須精確，元素歪斜、板子傾斜也一樣。
#[test]
fn patch_test() {
    let steel = Elastic::new(1e6, 0.25).unwrap();
    let h = 0.001;
    let stretch = |x: f64, y: f64| ([1e-3 * (x + 0.5 * y), 1e-3 * (y + 0.5 * x), 0.0], [0.0; 3]);
    // w = 1e-3 (x² + xy + y²) / 2；θx = ∂w/∂y，θy = -∂w/∂x。
    let bend = |x: f64, y: f64| ([0.0, 0.0, 5e-4 * (x * x + x * y + y * y)], [1e-3 * (y + 0.5 * x), -1e-3 * (x + 0.5 * y), 0.0]);
    let fields: [(&dyn Fn(f64, f64) -> (P3, P3), f64); 2] = [(&stretch, 1000.0), (&bend, 0.5)];
    // 三個應變都是 1e-3 時 σ11 = σ22 = 4000/3、τ = 400；彎曲時表面應變是它的 h/2 倍。
    let full = ((4.0f64 / 3.0).powi(2) + 3.0 * 0.4 * 0.4).sqrt();
    for (field, scale) in fields {
        let flat = patch(|p| p);
        let mut m = ShellModel::new(patch(turn), steel, section(h));
        let want = |i: usize| {
            let (u, r) = field(flat.nodes[i][0], flat.nodes[i][1]);
            let (u, r) = (turn(u), turn(r));
            [u[0], u[1], u[2], r[0], r[1], r[2]]
        };
        for i in 0..4 {
            ALL.iter().for_each(|&d| { m.fixed.insert((i, d), want(i)[d]); });
        }
        let s = m.solve().unwrap();
        for i in 4..8 {
            (0..3).for_each(|d| near(s.displacement[i][d], want(i)[d], 1e-12, "位移"));
            (0..3).for_each(|d| near(s.rotation[i][d], want(i)[3 + d], 1e-10, "轉角"));
        }
        s.stress.iter().for_each(|v| near(mises(&v[1]) / (scale * full), 1.0, 1e-6, "應力"));
        assert!(s.artificial_energy < 1e-12 * s.strain_energy);
    }
}

/// 只有 6 種剛體運動不耗能，四個節點不共面時也一樣；拿掉沙漏剛度後多 4 種。
#[test]
fn only_rigid_motion_is_free() {
    let steel = Elastic::new(E, 0.3).unwrap();
    let x = [[0.0, 0.0, 0.0], [10.0, 1.0, 1.0], [11.0, 9.0, 0.0], [-1.0, 8.0, 2.0]];
    for (hourglass, free) in [(0.005, 6), (0.0, 10)] {
        let k = Shell4::new(&x, Section { thickness: 2.0, middle: -0.5 }, hourglass).unwrap().stiffness(&steel);
        let m = faer::Mat::<f64>::from_fn(24, 24, |i, j| k[i][j]);
        for i in 0..24 {
            (0..24).for_each(|j| near(k[i][j], k[j][i], 1e-9 * E, "對稱"));
        }
        let eigen = m.self_adjoint_eigenvalues(faer::Side::Lower).unwrap();
        assert_eq!(eigen.iter().filter(|v| v.abs() < 1e-9 * E).count(), free, "{eigen:?}");
    }
}

/// 懸臂板端點受力，ν = 0 時等於樑理論；應力在元素中心和理論值相同。
#[test]
fn cantilever_plate_matches_beam_theory() {
    let (l, b, h, p) = (100.0, 10.0, 2.0, 10.0);
    let mut m = ShellModel::new(surface(20, 2, |s, t| [l * s, b * t, 0.0]), Elastic::new(E, 0.0).unwrap(), section(h));
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &ALL);
    for j in 0..2 {
        m.loads.push(ShellLoad::Edge { nodes: [20 + 21 * j, 41 + 21 * j], traction: [0.0, 0.0, -p / b] });
    }
    let s = m.solve().unwrap();
    let i = b * h * h * h / 12.0;
    let tip = p * l.powi(3) / (3.0 * E * i) + p * l / (5.0 / 6.0 * b * h * E / 2.0);
    near(-s.displacement[20][2] / tip, 1.0, 1e-3, "端點位移");
    near(s.stress[0][1][0], p * (l - 2.5) * (h / 2.0) / i, 1e-3 * 300.0, "上表面受拉");
    near(s.stress[0][0][0], -p * (l - 2.5) * (h / 2.0) / i, 1e-3 * 300.0, "下表面受壓");
    near(s.reaction.iter().map(|r| r[2]).sum(), p, 1e-6, "反力");
    near(s.reaction.iter().map(|r| r[4]).sum::<f64>().abs(), p * l, 1e-4, "反力矩");
}

/// 網格在板的上表面時，拉力作用在上表面，等於中面的拉力加上偏心彎矩。
#[test]
fn offset_section_bends_under_eccentric_pull() {
    let (l, b, h, p) = (100.0, 10.0, 2.0, 100.0);
    let mut m = ShellModel::new(surface(20, 1, |s, t| [l * s, b * t, 0.0]), Elastic::new(E, 0.0).unwrap(), Section { thickness: h, middle: -0.5 });
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &ALL);
    m.loads.push(ShellLoad::Edge { nodes: [20, 41], traction: [p / b, 0.0, 0.0] });
    let s = m.solve().unwrap();
    let i = b * h * h * h / 12.0;
    let moment = p * h / 2.0;
    // 上表面受拉的彎矩讓端點往下。
    near(s.displacement[20][2], -moment * l * l / (2.0 * E * i), 1e-6, "端點往下");
    near(s.stress[5][1][0], p / (b * h) + moment * (h / 2.0) / i, 1e-6, "上表面");
    near(s.stress[5][0][0], p / (b * h) - moment * (h / 2.0) / i, 1e-6, "下表面");
}

/// 四邊固定或簡支的方板受均布壓力（Timoshenko 板理論），厚度比 1/1000 也不會過硬。
#[test]
fn square_plate_under_pressure() {
    let steel = Elastic::new(E, 0.3).unwrap();
    let l = 100.0f64;
    for (h, clamped, factor) in [(1.0, true, 0.001_265), (0.1, true, 0.001_265), (1.0, false, 0.004_062)] {
        // 四分之一模型，(0, 0) 是板中心。
        let n = 16;
        let mut m = ShellModel::new(surface(n, n, |s, t| [50.0 * s, 50.0 * t, 0.0]), steel, section(h));
        m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 4, 5]);
        m.fix(m.mesh.nodes_where(|x| x[1] == 0.0), &[1, 3, 5]);
        for (axis, turn) in [(0, 3), (1, 4)] {
            let edge = m.mesh.nodes_where(|x| x[axis] == 50.0);
            m.fix(edge, if clamped { &ALL } else if turn == 3 { &[2, 3] } else { &[2, 4] });
        }
        let q = 1e-3 * h * h * h;
        m.loads.extend((0..n * n).map(|element| ShellLoad::Pressure { element, pressure: q }));
        let s = m.solve().unwrap();
        let d = E * h * h * h / (12.0 * (1.0 - 0.09));
        near(-s.displacement[0][2] / (factor * q * l.powi(4) / d), 1.0, 0.005, &format!("厚 {h}，固定 {clamped}"));
    }
}

/// Scordelis–Lo 屋頂：圓柱殼自重，自由邊中點下沉 0.3024。
#[test]
fn scordelis_lo_roof() {
    let n = 16;
    let mesh = surface(n, n, |s, t| {
        let (sin, cos) = (40f64.to_radians() * s).sin_cos();
        [25.0 * sin, 25.0 * t, 25.0 * cos]
    });
    let mut m = ShellModel::new(mesh, Elastic::new(4.32e8, 0.0).unwrap(), section(0.25));
    m.fix(m.mesh.nodes_where(|x| x[1] == 25.0), &[0, 2]);
    m.fix(m.mesh.nodes_where(|x| x[1] == 0.0), &[1, 3, 5]);
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 4, 5]);
    m.loads.extend((0..n * n).map(|element| ShellLoad::Traction { element, traction: [0.0, 0.0, -90.0] }));
    let s = m.solve().unwrap();
    near(-s.displacement[n][2] / 0.3024, 1.0, 0.015, "自由邊中點");
}

/// 兩端有隔板的圓柱受一對集中力：1.8248e-5。
#[test]
fn pinched_cylinder() {
    let n = 32;
    let mesh = surface(n, n, |s, t| {
        let (sin, cos) = (90f64.to_radians() * s).sin_cos();
        [300.0 * sin, 300.0 * t, 300.0 * cos]
    });
    let mut m = ShellModel::new(mesh, Elastic::new(3e6, 0.3).unwrap(), section(3.0));
    m.fix(m.mesh.nodes_where(|x| x[1] == 300.0), &[0, 2]);
    m.fix(m.mesh.nodes_where(|x| x[1] == 0.0), &[1, 3, 5]);
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 4, 5]);
    m.fix(m.mesh.nodes_where(|x| x[2].abs() < 1e-9), &[2, 3, 4]);
    m.loads.push(ShellLoad::Node { node: 0, force: [0.0, 0.0, -0.25], moment: [0.0; 3] });
    let s = m.solve().unwrap();
    near(-s.displacement[0][2] / 1.8248e-5, 1.0, 0.01, "受力點");
}

/// 扭轉 90 度的樑（MacNeal–Harder）：元素的四個節點不共面。
#[test]
fn twisted_beam() {
    // 末端截面沿 y 方向：y 是面內，z 是面外。
    for (axis, want) in [(1, 0.005_424), (2, 0.001_754)] {
        let (n, k) = (48, 8);
        let mesh = surface(n, k, |s, t| {
            let (sin, cos) = (90f64.to_radians() * s).sin_cos();
            [12.0 * s, -1.1 * (t - 0.5) * sin, 1.1 * (t - 0.5) * cos]
        });
        let mut m = ShellModel::new(mesh, Elastic::new(29e6, 0.22).unwrap(), section(0.32));
        m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &ALL);
        let mut traction = [0.0; 3];
        traction[axis] = 1.0 / 1.1;
        m.loads.extend((0..k).map(|j| ShellLoad::Edge { nodes: [n + (n + 1) * j, n + (n + 1) * (j + 1)], traction }));
        let s = m.solve().unwrap();
        let tip = s.displacement[n + (n + 1) * k / 2][axis];
        near(tip / want, 1.0, 0.01, &format!("方向 {axis}"));
    }
}

/// L 型折板：彎矩要能傳過折角，折角兩側的應力分開平均。
#[test]
fn a_fold_carries_bending() {
    // 直立段高 50，水平段長 50，寬 10。底端固定，水平段末端往下拉。
    let (l, b, h, p) = (50.0, 10.0, 2.0, 10.0);
    let n = 20;
    let mesh = surface(2 * n, 2, |s, t| if s <= 0.5 { [0.0, b * t, 2.0 * l * s] } else { [2.0 * l * (s - 0.5), b * t, l] });
    let mut m = ShellModel::new(mesh, Elastic::new(E, 0.0).unwrap(), section(h));
    m.fix(m.mesh.nodes_where(|x| x[2] == 0.0), &ALL);
    for j in 0..2 {
        let a = 2 * n + (2 * n + 1) * j;
        m.loads.push(ShellLoad::Edge { nodes: [a, a + 2 * n + 1], traction: [0.0, 0.0, -p / b] });
    }
    let s = m.solve().unwrap();
    let ei = E * b * h * h * h / 12.0;
    // 水平段自己的懸臂撓度，加上直立段受彎矩 PL 造成的轉角。
    let want = p * l.powi(3) / (3.0 * ei) + p * l * l / ei * l;
    near(-s.displacement[2 * n][2] / want, 1.0, 0.01, "末端下沉");
    // 直立段整段是純彎，不受水平段的應力影響。
    let bending = p * l * (h / 2.0) / (ei / E);
    for e in 0..n {
        s.corner_stress[e].iter().for_each(|c| near(mises(&c[1]), bending, 1.0, "直立段"));
    }
}

#[test]
fn bad_models_are_reported() {
    let steel = Elastic::new(E, 0.3).unwrap();
    let mut m = ShellModel::new(surface(2, 2, |s, t| [s, t, 0.0]), steel, section(0.1));
    m.loads.push(ShellLoad::Traction { element: 0, traction: [0.0, 0.0, 1.0] });
    assert_eq!(m.solve().unwrap_err(), Error::Singular, "完全沒有拘束");
    m.fix([0], &[0, 1, 2]);
    assert_eq!(m.solve().unwrap_err(), Error::Singular, "還能繞一點轉動");
    m.fix([0], &ALL);
    m.solve().unwrap();
    m.sections[0].thickness = 0.0;
    assert_eq!(m.solve().unwrap_err(), Error::Thickness);
    m.sections[0].thickness = 0.1;
    m.mesh.quads[3].swap(0, 1);
    assert_eq!(m.solve().unwrap_err(), Error::Distorted(3));
    m.mesh.quads[3][0] = 99;
    assert_eq!(m.solve().unwrap_err(), Error::NoNode(99));
}
