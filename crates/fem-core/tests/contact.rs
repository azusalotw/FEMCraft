//! 接觸分析和理論解比較。單位 mm、N、MPa、秒。

use fem_core::{Amplitude, Contact, Elastic, ElementType, End, Error, Explicit, Load, Mesh, Model, Nonlinear, P3, Path};

const KINDS: [ElementType; 2] = [ElementType::C3D8, ElementType::C3D8R];
const E: f64 = 210_000.0;

fn near(got: f64, want: f64, relative: f64, what: &str) {
    assert!((got / want - 1.0).abs() <= relative, "{what}: 得到 {got}，應為 {want}（容許 {relative}）");
}

/// 幾個各自獨立的長方體，每個是一個零件。
fn blocks(kind: ElementType, nu: f64, friction: f64, parts: &[(P3, P3, [usize; 3])]) -> Model {
    let (mut mesh, mut bodies) = (Mesh::default(), Vec::new());
    for (body, &(lo, hi, n)) in parts.iter().enumerate() {
        let part = Mesh::block(lo, hi, n);
        let first = mesh.nodes.len();
        mesh.nodes.extend(part.nodes);
        bodies.extend(vec![body; part.hexes.len()]);
        mesh.hexes.extend(part.hexes.into_iter().map(|h| h.map(|i| i + first)));
    }
    let mut m = Model::new(mesh, Elastic::new(E, nu).unwrap(), kind);
    m.contact = Some(Contact { bodies, friction });
    m
}

fn press(m: &mut Model, axis: usize, at: f64, pressure: f64) {
    let faces: Vec<_> = m.mesh.boundary().into_iter().filter(|&f| m.mesh.face_nodes(f).iter().all(|&n| (m.mesh.nodes[n][axis] - at).abs() < 1e-9)).collect();
    m.loads.extend(faces.into_iter().map(|(element, face)| Load::Pressure { element, face, pressure }));
}

fn run(m: &Model, large: bool, increments: usize) -> Path {
    m.solve_nonlinear(&Nonlinear { hardening: None, large, increments, release: false }, |_| true).unwrap()
}

/// 兩塊網格對不齊的方塊疊在一起受壓：整個接觸面的壓力要均勻，位移和一整塊相同，只多了極小的穿透。
#[test]
fn stacked_blocks_pass_the_pressure_through() {
    for kind in KINDS {
        for large in [false, true] {
            let mut m = blocks(kind, 0.0, 0.0, &[([0.0; 3], [30.0, 20.0, 20.0], [5, 4, 4]), ([0.0, 0.0, 20.0], [30.0, 20.0, 40.0], [4, 3, 4])]);
            m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[2]);
            m.fix(0..m.mesh.nodes.len(), &[0, 1]);
            press(&mut m, 2, 40.0, 100.0);
            let p = run(&m, large, 2);
            assert_eq!(p.end, End::Complete);
            let last = p.increments.last().unwrap();
            for n in m.mesh.nodes_where(|p| p[2] == 20.0) {
                near(last.contact_pressure[n], 100.0, 0.03, "接觸壓力");
            }
            let push: f64 = m.mesh.nodes_where(|p| p[2] >= 20.0)[30..].iter().map(|&n| last.contact_force[n][2]).sum();
            near(push, 60_000.0, 1e-6, "接觸力");
            let top = m.mesh.nodes_where(|p| p[2] == 40.0)[0];
            let (whole, gap) = (-100.0 * 40.0 / E, -100.0 / (10.0 * E / 5.0));
            near(last.displacement[top][2], whole + gap, 0.01, "頂面位移");
            let e = last.energy;
            near(e.elastic + e.hourglass + e.contact, e.work, 0.01, "能量收支");
        }
    }
}

/// 兩塊之間有縫隙：碰到之前沒有接觸力，碰到之後才一起受力。
#[test]
fn a_gap_closes_before_it_carries_load() {
    for large in [false, true] {
        // 下面那根桿受拉往上伸長，碰到上面固定的方塊。
        let mut m = blocks(ElementType::C3D8, 0.0, 0.0, &[([0.0; 3], [10.0, 10.0, 100.0], [2, 2, 10]), ([0.0, 0.0, 100.1], [10.0, 10.0, 120.1], [3, 3, 2])]);
        m.fix(0..m.mesh.nodes.len(), &[0, 1]);
        m.fix(m.mesh.nodes_where(|p| p[2] == 0.0 || p[2] == 120.1), &[2]);
        // 沒有上面那塊時，伸長量是 P L / E = 0.2。
        press(&mut m, 2, 100.0, -420.0);
        let p = run(&m, large, 4);
        assert_eq!(p.end, End::Complete);
        assert!(p.increments[1].contact_pressure.iter().all(|&v| v == 0.0), "0.05 還沒碰到");
        let last = p.increments.last().unwrap();
        // 桿端的平衡：E·u/100 = 420 - q；上面的方塊縮短 q·20/E，縫隙 0.1，加上穿透 q·10/(10E)。
        let q = (420.0 - E * 0.1 / 100.0) / (1.0 + 21.0 / 100.0);
        let tip = m.mesh.nodes_where(|p| p[2] == 100.0)[4];
        near(last.contact_pressure[tip], q, 0.03, "接觸壓力");
        let force: f64 = m.mesh.nodes_where(|p| p[2] > 100.05).iter().map(|&n| last.contact_force[n][2]).sum();
        near(force, 100.0 * q, if large { 0.01 } else { 1e-3 }, "接觸力");
        near(last.displacement[tip][2], 0.1 + q * 21.0 / E, 0.01, "桿端位移");
    }
}

/// 斜面上的方塊：斜率小於 μ 時不動，大於 μ 時會滑下來。
#[test]
fn friction_holds_a_block_until_the_limit() {
    let mu = 0.3;
    let push = |ratio: f64, large: bool| {
        let mut m = blocks(ElementType::C3D8R, 0.3, mu, &[([0.0; 3], [60.0, 40.0, 10.0], [6, 4, 2]), ([20.0, 10.0, 10.0], [40.0, 30.0, 30.0], [5, 5, 5])]);
        m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
        // 重力與側向力同時加上。
        press(&mut m, 2, 30.0, 10.0);
        let bottom = m.mesh.nodes_where(|p| p[2] == 10.0 && (20.0..=40.0).contains(&p[0]) && (10.0..=30.0).contains(&p[1]));
        let bottom: Vec<_> = bottom.into_iter().filter(|&n| n >= 7 * 5 * 3).collect();
        assert_eq!(bottom.len(), 36);
        m.loads.extend(bottom.iter().map(|&node| Load::Force { node, force: [ratio * mu * 4000.0 / 36.0, 0.0, 0.0] }));
        (m.solve_nonlinear(&Nonlinear { hardening: None, large, increments: 5, release: false }, |_| true), m)
    };
    for large in [false, true] {
        let (held, m) = push(0.9, large);
        let held = held.unwrap();
        assert_eq!(held.end, End::Complete);
        let last = held.increments.last().unwrap();
        let drag: f64 = last.contact_force[..7 * 5 * 3].iter().map(|f| f[0]).sum();
        near(drag, 0.9 * mu * 4000.0, 1e-4, "摩擦力");
        assert!(last.displacement[m.mesh.nodes.len() - 1][0] < 0.05);
        let (slid, _) = push(1.1, large);
        assert!(slid.is_err() || slid.unwrap().end != End::Complete, "撐不住就會滑走");
    }
}

/// 圓柱壓在平面上（平面應變），和 Hertz 理論比較壓力的最大值與分布。
#[test]
fn a_cylinder_on_a_flat_follows_hertz() {
    let (radius, force, nu) = (50.0, 1000.0, 0.3);
    let modulus = E / (2.0 * (1.0 - nu * nu));
    let half = (4.0 * force * radius / (std::f64::consts::PI * modulus)).sqrt();
    let peak = 2.0 * force / (std::f64::consts::PI * half);
    for (kind, large) in [(ElementType::C3D8, false), (ElementType::C3D8R, true)] {
        let mut m = blocks(kind, nu, 0.0, &[([0.0; 3], [1.0; 3], [30, 1, 20]), ([0.0, 0.0, 2.0], [1.0, 1.0, 3.0], [26, 1, 20])]);
        // 越靠近接觸中心越細。x = 0 是對稱面。
        for p in &mut m.mesh.nodes {
            let x = 10.0 * p[0].powf(1.6);
            let upper = p[2] >= 2.0;
            let depth = if upper { p[2] - 2.0 } else { 1.0 - p[2] };
            let z = 10.0 * depth.powf(1.6);
            let curve = radius - (radius * radius - x * x).sqrt();
            *p = [x, 0.1 * p[1], if upper { curve + z * (10.0 - curve) / 10.0 } else { -z }];
        }
        m.fix(0..m.mesh.nodes.len(), &[1]);
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0]);
        m.fix(m.mesh.nodes_where(|p| p[2] == -10.0), &[2]);
        press(&mut m, 2, 10.0, 0.5 * force / 10.0);
        let p = run(&m, large, 5);
        assert_eq!(p.end, End::Complete);
        let last = p.increments.last().unwrap();
        let below = 31 * 2 * 21;
        near(last.contact_force[..below].iter().map(|f| f[2]).sum(), -0.5 * force * 0.1, 1e-3, "總力");
        for n in m.mesh.nodes_where(|p| p[2] == 0.0 && p[1] == 0.0 && p[0] < 2.0 * half).into_iter().filter(|&n| n < below) {
            let x = m.mesh.nodes[n][0] / half;
            // 接觸邊緣的那一個元素只有一部分碰到，不比。
            let tolerance = if x < 0.6 { 0.05 } else if x < 0.9 { 0.1 } else if x > 1.3 { 0.0 } else { continue };
            let want = peak * (1.0 - x * x).max(0.0).sqrt();
            assert!((last.contact_pressure[n] - want).abs() <= tolerance * peak, "{x}：得到 {}，應為 {want}", last.contact_pressure[n]);
        }
    }
}

/// 大變形時方塊可以滑過好幾個元素，摩擦力維持 μ 乘以正向力。
#[test]
fn a_block_slides_across_many_elements() {
    let mu = 0.2;
    let mut m = blocks(ElementType::C3D8, 0.3, mu, &[([0.0; 3], [60.0, 20.0, 10.0], [12, 4, 2]), ([5.0, 4.0, 10.0], [21.0, 16.0, 20.0], [5, 4, 3])]);
    m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
    let top = m.mesh.nodes_where(|p| p[2] == 20.0);
    m.fix(top.iter().copied(), &[1]);
    m.fixed.extend(top.iter().map(|&n| ((n, 0), 30.0)));
    m.fixed.extend(top.iter().map(|&n| ((n, 2), -0.01)));
    let p = run(&m, true, 20);
    assert_eq!(p.end, End::Complete);
    for i in &p.increments[1..] {
        let [x, _, z]: P3 = std::array::from_fn(|a| i.contact_force[..13 * 5 * 3].iter().map(|f| f[a]).sum());
        near(x, -mu * z, 0.01, "摩擦力");
    }
}

/// 只靠接觸撐著的零件：沒有側向力時留在原地；有側向力又沒有摩擦，就沒有平衡。
#[test]
fn a_part_held_only_by_contact() {
    let mut m = blocks(ElementType::C3D8, 0.3, 0.0, &[([0.0; 3], [10.0; 3], [2; 3]), ([0.0, 0.0, 10.0], [10.0, 10.0, 20.0], [2; 3])]);
    m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
    press(&mut m, 2, 20.0, 1.0);
    for large in [false, true] {
        let s = Nonlinear { hardening: None, large, increments: 1, release: false };
        let p = m.solve_nonlinear(&s, |_| true).unwrap();
        let last = p.increments.last().unwrap();
        for (x, u) in m.mesh.nodes.iter().zip(&last.displacement) {
            if x[0] == 5.0 {
                assert!(u[0].abs() < 1e-9, "漂走了 {}", u[0]);
            }
        }
        let mut pushed = m.clone();
        press(&mut pushed, 0, 0.0, 0.1);
        assert_eq!(pushed.solve_nonlinear(&s, |_| true).err(), Some(Error::Loose));
    }
    assert_eq!(m.solve().err(), Some(Error::NeedsNonlinear));
}

/// 上面的零件一開始離了一段距離，也會被壓下來。
#[test]
fn a_part_above_the_table_comes_down() {
    for large in [false, true] {
        let mut m = blocks(ElementType::C3D8R, 0.3, 0.2, &[([0.0; 3], [10.0; 3], [2; 3]), ([1.0, 1.0, 10.5], [9.0, 9.0, 20.5], [3; 3])]);
        m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
        press(&mut m, 2, 20.5, 10.0);
        let p = run(&m, large, 2);
        let last = p.increments.last().unwrap();
        near(last.contact_force[..27].iter().map(|f| f[2]).sum(), -640.0, 0.001, "接觸力");
        near(last.displacement[27 + 4][2], -0.5, 0.01, "下降的距離");
    }
}

/// 兩根相同的桿以相對速度 v 正面相撞：應力是 ρ c v / 2，接觸時間是 2L/c，之後交換速度。
#[test]
fn colliding_bars_exchange_their_speed() {
    let (length, speed, density) = (50.0, 2000.0, 7.85e-9);
    let mut m = blocks(ElementType::C3D8R_EXPLICIT, 0.0, 0.0, &[([0.0; 3], [length, 5.0, 5.0], [50, 2, 2]), ([length + 0.02, 0.0, 0.0], [2.0 * length + 0.02, 5.0, 5.0], [50, 2, 2])]);
    let wave = (E / density).sqrt();
    m.velocity = m.mesh.nodes.iter().map(|p| [if p[0] <= length { speed } else { 0.0 }, 0.0, 0.0]).collect();
    let duration = 0.02 / speed + 3.0 * length / wave;
    let h = m.solve_explicit(&Explicit { density, duration, amplitude: Amplitude::Instant, frames: 60 }, |_| true).unwrap();
    let half = m.mesh.nodes.len() / 2;
    let start = h.frames[0].energy.kinetic;
    let last = h.frames.last().unwrap();
    let middle = h.frames.iter().min_by(|a, b| (a.time - 0.02 / speed - length / wave).abs().total_cmp(&(b.time - 0.02 / speed - length / wave).abs())).unwrap();
    near(-middle.stress[25][0][0], 0.5 * density * wave * speed, 0.03, "撞擊應力");
    let pressure = middle.contact_pressure.iter().copied().fold(0.0, f64::max);
    near(pressure, 0.5 * density * wave * speed, 0.05, "接觸壓力");
    let before = &h.frames[h.frames.len() - 2];
    let mean = |nodes: std::ops::Range<usize>| -> f64 {
        nodes.map(|n| last.displacement[n][0] - before.displacement[n][0]).sum::<f64>() / half as f64 / (last.time - before.time)
    };
    assert!(mean(0..half).abs() < 0.03 * speed);
    near(mean(half..2 * half), speed, 0.03, "被撞的桿");
    let e = last.energy;
    near(e.kinetic + e.strain + e.viscous + e.contact, start, 0.005, "能量收支");
    assert!(last.contact_pressure.iter().all(|&p| p == 0.0), "已經分開");
}

/// 滑過平面的方塊被摩擦力減速：減速度是 μ 乘以壓力再除以面密度。
#[test]
fn a_sliding_block_slows_down() {
    let (density, mu, pressure, speed) = (7.85e-9, 0.25, 0.4, 3000.0);
    let mut m = blocks(ElementType::C3D8R_EXPLICIT, 0.3, mu, &[([0.0; 3], [40.0, 10.0, 5.0], [16, 4, 2]), ([2.0, 1.0, 5.0], [10.0, 9.0, 9.0], [5, 5, 3])]);
    m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
    press(&mut m, 2, 9.0, pressure);
    let floor = 17 * 5 * 3;
    m.velocity = (0..m.mesh.nodes.len()).map(|n| [if n >= floor { speed } else { 0.0 }, 0.0, 0.0]).collect();
    let duration = 5e-4;
    let h = m.solve_explicit(&Explicit { density, duration, amplitude: Amplitude::Instant, frames: 10 }, |_| true).unwrap();
    let last = h.frames.last().unwrap();
    let count = m.mesh.nodes.len() - floor;
    let moved = last.displacement[floor..].iter().map(|u| u[0]).sum::<f64>() / count as f64;
    let slowing = mu * pressure / (density * 4.0);
    near(moved, speed * duration - 0.5 * slowing * duration * duration, 0.03, "滑動距離");
    let e = last.energy;
    near(e.kinetic + e.strain + e.viscous + e.contact - e.work, h.frames[0].energy.kinetic, 0.01, "能量收支");
}

/// 用一塊方塊當模具壓下去，再退回原位：底下留下永久的凹陷，兩塊完全分開，沒有殘留的接觸力。
/// 模具放手也可以，因為摩擦與側向拘束撐得住它；最後只輕輕靠著。
#[test]
fn a_punch_leaves_a_dent_and_separates() {
    let settings = Nonlinear { hardening: Some(fem_core::Hardening::new(vec![[250.0, 0.0], [400.0, 0.1]]).unwrap()), large: false, increments: 5, release: true };
    for (kind, let_go) in KINDS.into_iter().flat_map(|k| [(k, false), (k, true)]) {
        let mut m = blocks(kind, 0.3, 0.1, &[([0.0; 3], [40.0, 40.0, 10.0], [8, 8, 3]), ([10.0, 10.0, 10.0], [30.0, 30.0, 20.0], [5, 5, 3])]);
        m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
        let top = m.mesh.nodes_where(|p| p[2] == 20.0);
        m.fix(top.iter().copied(), &[0, 1]);
        for &n in &top {
            m.fixed.insert((n, 2), -0.2);
            if let_go {
                m.let_go.insert((n, 2));
            }
        }
        let p = m.solve_nonlinear(&settings, |_| true).unwrap();
        assert_eq!(p.end, End::Complete, "{kind:?} {let_go}");
        let (loaded, left) = (&p.increments[5], &p.increments[10]);
        let pressed = |i: &fem_core::Increment| -> f64 { i.contact_force[9 * 9 * 4..].iter().map(|f| f[2]).sum() };
        assert!(pressed(loaded) > 100_000.0, "超過 250 MPa × 400 mm²，得到 {}", pressed(loaded));
        assert!(pressed(left).abs() < 1e-3 * pressed(loaded), "{}", pressed(left));
        let centre = m.mesh.nodes_where(|p| p == [20.0, 20.0, 10.0])[0];
        let dent = |i: &fem_core::Increment| -i.displacement[centre][2];
        assert!(dent(left) > 1e-3 && dent(left) < dent(loaded), "{} {}", dent(left), dent(loaded));
    }
}

/// 上面的方塊沒有固定，只靠壓力和摩擦留在原位。壓力拿掉後要回到剛好碰到的位置，不能飛走。
#[test]
fn a_pressed_block_rests_after_unloading() {
    for (kind, large) in KINDS.into_iter().flat_map(|k| [(k, false), (k, true)]) {
        let mut m = blocks(kind, 0.3, 0.2, &[([0.0; 3], [60.0, 60.0, 20.0], [6, 6, 2]), ([20.0, 20.0, 20.0], [40.0, 40.0, 40.0], [3, 3, 2])]);
        m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
        press(&mut m, 2, 40.0, 10.0);
        let p = m.solve_nonlinear(&Nonlinear { hardening: None, large, increments: 4, release: true }, |_| true).unwrap();
        let last = p.increments.last().unwrap();
        let most = |i: usize| p.increments[i].displacement.iter().flatten().fold(0.0f64, |a, v| a.max(v.abs()));
        assert!(p.end == End::Complete, "{kind:?} {large} {:?} {}", p.end, last.time);
        assert!(most(8) < 0.1 * most(4), "{kind:?} {large} {} {}", most(8), most(4));
    }
}
