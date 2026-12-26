//! 非線性靜力分析和理論解比較。單位 mm、N、MPa。

use fem_core::{Elastic, ElementType, End, Error, Hardening, Load, Mesh, Model, Nonlinear, P3, Path, mises};

const KINDS: [ElementType; 2] = [ElementType::C3D8, ElementType::C3D8R];
const E: f64 = 210_000.0;

fn near(got: f64, want: f64, relative: f64, what: &str) {
    assert!((got / want - 1.0).abs() <= relative, "{what}: 得到 {got}，應為 {want}（容許 {relative}）");
}

fn settings(table: &[[f64; 2]], large: bool, increments: usize) -> Nonlinear {
    let hardening = (!table.is_empty()).then(|| Hardening::new(table.to_vec()).unwrap());
    Nonlinear { hardening, large, increments }
}

fn block(kind: ElementType, size: P3, n: [usize; 3], nu: f64) -> Model {
    Model::new(Mesh::block([0.0; 3], size, n), Elastic::new(E, nu).unwrap(), kind)
}

/// x = 0、y = 0、z = 0 三個面都只擋住垂直方向，變形可以自由收縮。
fn roller(m: &mut Model) {
    for a in 0..3 {
        m.fix(m.mesh.nodes_where(|p| p[a] == 0.0), &[a]);
    }
}

fn faces_at(m: &Model, axis: usize, at: f64) -> Vec<(usize, usize)> {
    m.mesh.boundary().into_iter().filter(|&f| m.mesh.face_nodes(f).iter().all(|&n| m.mesh.nodes[n][axis] == at)).collect()
}

fn pressure(m: &mut Model, faces: Vec<(usize, usize)>, pressure: f64) {
    m.loads.extend(faces.into_iter().map(|(element, face)| Load::Pressure { element, face, pressure }));
}

fn pull(m: &mut Model, nodes: Vec<usize>, direction: usize, distance: f64) {
    m.fixed.extend(nodes.into_iter().map(|n| ((n, direction), distance)));
}

fn balanced(p: &Path, tolerance: f64) {
    let e = p.increments.last().unwrap().energy;
    near(e.elastic + e.plastic + e.hourglass, e.work, tolerance, "能量收支");
}

/// 單軸拉伸：超過降伏後，應變是彈性加上硬化曲線查到的塑性應變。
#[test]
fn a_bar_follows_the_hardening_curve() {
    let table = [[250.0, 0.0], [300.0, 0.01], [350.0, 0.05]];
    for kind in KINDS {
        let mut m = block(kind, [100.0, 20.0, 10.0], [5, 2, 2], 0.3);
        roller(&mut m);
        let end = faces_at(&m, 0, 100.0);
        pressure(&mut m, end, -320.0);
        let p = m.solve_nonlinear(&settings(&table, false, 8), |_| true).unwrap();
        assert_eq!(p.end, End::Complete);
        assert_eq!(p.increments.len(), 9);
        let corner = m.mesh.nodes_where(|p| p == [100.0, 20.0, 10.0])[0];
        for i in &p.increments[1..] {
            let s = 320.0 * i.load;
            let plastic = if s <= 250.0 { 0.0 } else if s <= 300.0 { (s - 250.0) / 50.0 * 0.01 } else { 0.01 + (s - 300.0) / 50.0 * 0.04 };
            near(i.displacement[corner][0], 100.0 * (s / E + plastic), 1e-6, "伸長");
            // 塑性變形不改變體積，所以側向收縮是一半。
            near(i.displacement[corner][1], -20.0 * (0.3 * s / E + 0.5 * plastic), 1e-6, "側向收縮");
            i.nodal_stress.iter().for_each(|v| near(mises(v), s, 1e-6, "Mises"));
            i.nodal_plastic.iter().for_each(|&v| assert!((v - plastic).abs() < 1e-8));
        }
        near(p.increments[8].reaction.iter().map(|r| r[0]).sum(), -320.0 * 200.0, 1e-6, "反力");
        balanced(&p, 0.05);
    }
}

/// 拉長到 1.5 倍：真實應力由對數應變決定，截面變細，拉力要用變細後的面積算。
#[test]
fn a_bar_is_stretched_to_one_and_a_half_times_its_length() {
    for kind in KINDS {
        let mut m = block(kind, [100.0, 20.0, 10.0], [4, 2, 2], 0.3);
        roller(&mut m);
        let end = m.mesh.nodes_where(|p| p[0] == 100.0);
        pull(&mut m, end, 0, 50.0);
        let p = m.solve_nonlinear(&settings(&[[250.0, 0.0], [750.0, 1.0]], true, 20), |_| true).unwrap();
        assert_eq!(p.end, End::Complete);
        let last = p.increments.last().unwrap();
        // σ/E + εp = ln 1.5，σ = 250 + 500 εp
        let strain = 1.5f64.ln();
        let plastic = (strain - 250.0 / E) / (1.0 + 500.0 / E);
        let stress = 250.0 + 500.0 * plastic;
        // 彈性體積變化只有千分之一左右。
        last.nodal_stress.iter().for_each(|s| near(s[0], stress, 2e-3, "真實應力"));
        last.nodal_plastic.iter().for_each(|&v| near(v, plastic, 1e-4, "塑性應變"));
        let force: f64 = -last.reaction.iter().map(|r| r[0].min(0.0)).sum::<f64>();
        near(force, stress * 200.0 / 1.5, 2e-3, "拉力");
        balanced(&p, 0.03);
    }
}

/// 厚壁圓筒受內壓，ν 接近 0.5 的平面應變有解析解：由內往外降伏到半徑 c（Hill）。
#[test]
fn a_thick_cylinder_yields_from_the_inside() {
    let (a, b, yields, nu) = (100.0, 200.0, 240.0, 0.49);
    let k = yields / 3f64.sqrt();
    let inside = |c: f64| k * (1.0 - c * c / (b * b) + 2.0 * (c / a).ln());
    for kind in KINDS {
        let mut m = block(kind, [1.0, 1.0, 1.0], [24, 16, 1], nu);
        // 四分之一圓筒；只在平面內變形。
        for p in &mut m.mesh.nodes {
            let (r, t) = (a + (b - a) * p[0], p[1] * std::f64::consts::FRAC_PI_2);
            *p = [r * t.cos(), r * t.sin(), 5.0 * p[2]];
        }
        let n = m.mesh.nodes.len();
        m.fix(0..n, &[2]);
        for d in 0..2 {
            m.fix(m.mesh.nodes_where(|p| p[d].abs() < 1e-9), &[d]);
        }
        let inner: Vec<_> = m.mesh.boundary().into_iter()
            .filter(|&f| m.mesh.face_nodes(f).iter().all(|&i| (m.mesh.nodes[i][0].hypot(m.mesh.nodes[i][1]) - a).abs() < 1e-9)).collect();
        pressure(&mut m, inner, inside(150.0));
        let p = m.solve_nonlinear(&settings(&[[yields, 0.0]], false, 5), |_| true).unwrap();
        assert_eq!(p.end, End::Complete);
        let last = p.increments.last().unwrap();
        let outer = m.mesh.nodes_where(|p| (p[0] - b).abs() < 1e-9)[0];
        near(last.displacement[outer][0], 2.0 * k * 150.0 * 150.0 * (1.0 - nu * nu) / (E * b), 0.01, "外壁位移");
        for (i, x) in m.mesh.nodes.iter().enumerate() {
            let r = x[0].hypot(x[1]);
            if r > 155.0 {
                assert!(last.nodal_plastic[i] < 1e-6, "半徑 {r} 還不該降伏");
            } else if r < 145.0 {
                assert!(last.nodal_plastic[i] > 1e-6, "半徑 {r} 應該已經降伏");
            }
        }
        // 再加到超過極限 2k ln(b/a)，要停在極限附近，不能硬算出答案。
        m.loads.iter_mut().for_each(|l| if let Load::Pressure { pressure, .. } = l { *pressure = 250.0 });
        let p = m.solve_nonlinear(&settings(&[[yields, 0.0]], false, 10), |_| true).unwrap();
        assert_eq!(p.end, End::Stuck);
        near(250.0 * p.increments.last().unwrap().load, 2.0 * k * (b / a).ln(), 0.01, "極限壓力");
    }
}

/// 細長懸臂樑受端點力的大變形，對照 elastica（Mattiasson 1981 的表）。
#[test]
fn a_slender_cantilever_bends_far() {
    let (l, h, b) = (100.0, 1.0, 1.0);
    // 厚度方向 n 層減積分元素的彎曲剛度是理論的 1 − 1/n²，載重照這個修正。
    let ei = E * b * h * h * h / 12.0 * (1.0 - 1.0 / 16.0);
    let mut m = block(ElementType::C3D8R, [l, b, h], [100, 2, 4], 0.0);
    m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
    let force = 10.0 * ei / (l * l);
    for (element, face) in faces_at(&m, 0, l) {
        m.loads.push(Load::Traction { element, face, traction: [0.0, 0.0, force / (b * h)] });
    }
    let p = m.solve_nonlinear(&settings(&[], true, 10), |_| true).unwrap();
    assert_eq!(p.end, End::Complete);
    let tip = m.mesh.nodes_where(|p| p == [l, 0.0, 0.5])[0];
    for (at, down, back) in [(2, 0.49346, 0.16064), (10, 0.81061, 0.55500)] {
        let u = p.increments[at].displacement[tip];
        near(u[2] / l, down, 0.01, "撓度");
        near(-u[0] / l, back, 0.02, "端點往回移動");
    }
    balanced(&p, 0.01);
}

/// 理想塑性懸臂樑的極限載重是 σy b h² / 4L。用指定位移壓過極限。
#[test]
fn a_cantilever_reaches_its_plastic_limit() {
    let (l, b, h, yields) = (200.0, 10.0, 20.0, 250.0);
    for kind in KINDS {
        let mut m = block(kind, [l, b, h], [40, 2, 8], 0.3);
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0]);
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0 && p[2] == 10.0), &[2]);
        m.fix(m.mesh.nodes_where(|p| p == [0.0, 0.0, 10.0]), &[1]);
        let end = m.mesh.nodes_where(|p| p[0] == l);
        pull(&mut m, end.clone(), 2, -8.0);
        let p = m.solve_nonlinear(&settings(&[[yields, 0.0]], false, 10), |_| true).unwrap();
        let last = p.increments.last().unwrap();
        let force: f64 = -end.iter().map(|&n| last.reaction[n][2]).sum::<f64>();
        let limit = yields * b * h * h / (4.0 * l);
        assert_eq!(p.end, End::Complete);
        // 夾持端限制側向收縮，加上 C3D8 每層的應力是階梯狀，都會略微偏高。
        near(force, limit, 0.06, "極限載重");
        assert!(force > limit);
    }
}

/// 四周受壓：大變形的壓力要作用在縮小後的表面上，p = −K ln J / J。
#[test]
fn pressure_follows_the_surface() {
    for kind in KINDS {
        let mut m = block(kind, [10.0; 3], [2; 3], 0.0);
        roller(&mut m);
        for a in 0..3 {
            let f = faces_at(&m, a, 10.0);
            pressure(&mut m, f, 5000.0);
        }
        let p = m.solve_nonlinear(&settings(&[], true, 4), |_| true).unwrap();
        let corner = m.mesh.nodes_where(|p| p == [10.0; 3])[0];
        let j = (1.0 + p.increments[4].displacement[corner][0] / 10.0).powi(3);
        near(-E / 3.0 * j.ln() / j, 5000.0, 1e-5, "壓力");
        near(p.increments[4].reaction.iter().map(|r| r[0]).sum(), 5000.0 * 100.0 * j.powf(2.0 / 3.0), 1e-5, "反力");
    }
}

/// 一端固定、一端自由的細長柱，軸壓是 Euler 挫曲載重的 `axial` 倍，另加很小的側向力。
/// 厚度方向 n 層減積分元素的彎曲剛度是理論的 1 − 1/n²，Euler 載重已照這個修正。
fn column(axial: f64, sideways: f64) -> (Model, f64) {
    let (l, h) = (100.0f64, 2.0f64);
    let ei = E * h.powi(4) / 12.0 * (1.0 - 1.0 / 64.0);
    let euler = std::f64::consts::PI.powi(2) * ei / (4.0 * l * l);
    let mut m = block(ElementType::C3D8R, [l, h, h], [50, 1, 8], 0.0);
    m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
    // 寬度方向只有一層，只看 XZ 平面內的彎曲。
    m.fix(0..m.mesh.nodes.len(), &[1]);
    for (element, face) in faces_at(&m, 0, l) {
        m.loads.push(Load::Traction { element, face, traction: [-axial * euler / (h * h), 0.0, sideways * euler / (h * h)] });
    }
    (m, sideways * euler * l.powi(3) / (3.0 * ei))
}

/// 軸壓會放大側向位移：δ = δ₀ × 3(tan u − u)/u³，u = π/2 √(P/Pcr)。
/// 接近挫曲時很敏感，剛度差 1%，放大倍數就差約 5%。
#[test]
fn compression_makes_a_column_softer() {
    let (m, first) = column(0.8, 1e-3);
    let p = m.solve_nonlinear(&settings(&[], true, 4), |_| true).unwrap();
    assert_eq!(p.end, End::Complete);
    let tip = m.mesh.nodes_where(|p| p == [100.0, 0.0, 0.0])[0];
    let u = std::f64::consts::FRAC_PI_2 * 0.8f64.sqrt();
    near(p.increments[4].displacement[tip][2] / first, 3.0 * (u.tan() - u) / u.powi(3), 0.06, "側向位移的放大倍數");
}

/// 完全筆直的柱子在任何軸壓下都平衡，但超過 Euler 載重後不穩定，必須停在那裡。
#[test]
fn a_straight_column_stops_at_the_euler_load() {
    let (m, _) = column(1.5, 0.0);
    let p = m.solve_nonlinear(&settings(&[], true, 10), |_| true).unwrap();
    assert_eq!(p.end, End::Unstable);
    near(1.5 * p.increments.last().unwrap().load, 1.0, 0.02, "挫曲載重");
}

#[test]
fn bad_models_are_reported() {
    let mut m = block(ElementType::C3D8R, [1.0; 3], [2; 3], 0.3);
    m.loads.push(Load::Force { node: 26, force: [1.0, 0.0, 0.0] });
    let s = settings(&[], true, 2);
    assert_eq!(m.solve_nonlinear(&s, |_| true).unwrap_err(), Error::Singular, "完全沒有拘束");
    m.fix([0], &[0, 1, 2]);
    assert_eq!(m.solve_nonlinear(&s, |_| true).unwrap_err(), Error::Singular, "還能繞一點轉動");
    roller(&mut m);
    assert_eq!(m.solve_nonlinear(&s, |t| t.iteration < 2).unwrap_err(), Error::Stopped);
    m.loads = vec![Load::Force { node: 26, force: [1e9, 0.0, 0.0] }];
    assert_eq!(m.solve_nonlinear(&settings(&[[250.0, 0.0]], false, 2), |_| true).unwrap_err(), Error::NoProgress);
}
