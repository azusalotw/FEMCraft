//! explicit 動態分析和理論解比較。單位 mm、N、MPa、s，密度用公噸/mm³。

use fem_core::{Amplitude, Elastic, ElementType, Error, Explicit, History, Load, Mesh, Model, P3};

const E: f64 = 210_000.0;
const RHO: f64 = 7.85e-9;
const KINDS: [ElementType; 2] = [ElementType::C3D8, ElementType::C3D8R];

fn settings(duration: f64, amplitude: Amplitude, frames: usize) -> Explicit {
    Explicit { density: RHO, duration, amplitude, frames }
}

fn near(got: f64, want: f64, relative: f64, what: &str) {
    assert!((got / want - 1.0).abs() <= relative, "{what}: 得到 {got}，應為 {want}（容許 {relative}）");
}

/// 左端固定、右端受均勻分布力的桿或樑，總力是 `force`。
fn bar(kind: ElementType, size: P3, n: [usize; 3], nu: f64, force: P3) -> Model {
    let mut m = Model::new(Mesh::block([0.0; 3], size, n), Elastic::new(E, nu).unwrap(), kind);
    m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
    for (element, face) in m.mesh.boundary() {
        if m.mesh.face_nodes((element, face)).iter().all(|&i| m.mesh.nodes[i][0] == size[0]) {
            m.loads.push(Load::Traction { element, face, traction: force.map(|c| c / (size[1] * size[2])) });
        }
    }
    m
}

/// 自由端某個方向的位移隨時間的變化。
fn tip(m: &Model, h: &History, direction: usize) -> Vec<(f64, f64)> {
    let far = m.mesh.nodes.iter().map(|p| p[0]).fold(0.0, f64::max);
    let node = m.mesh.nodes_where(|p| p == [far, 0.0, 0.0])[0];
    h.frames.iter().map(|f| (f.time, f.displacement[node][direction])).collect()
}

/// 外力作的功要等於動能、應變能與消耗的總和。
fn balanced(h: &History) {
    let largest = h.frames.iter().map(|f| f.energy.work.abs()).fold(0.0, f64::max);
    for f in &h.frames {
        let e = f.energy;
        let error = (e.work - e.kinetic - e.strain - e.viscous).abs() / largest;
        assert!(error < 0.01, "t = {}：能量差 {error}，{e:?}", f.time);
    }
}

/// 桿端突然受拉力：應力波以 c = √(E/ρ) 來回跑，端點位移是週期 4L/c 的三角波，峰值是靜力的兩倍。
#[test]
fn a_stress_wave_travels_at_the_speed_of_sound() {
    let (l, area, p) = (100.0, 4.0, 400.0);
    let c = (E / RHO).sqrt();
    for kind in KINDS {
        let m = bar(kind, [l, 2.0, 2.0], [100, 2, 2], 0.0, [p, 0.0, 0.0]);
        let h = m.solve_explicit(&settings(4.0 * l / c, Amplitude::Instant, 400), |_| true).unwrap();
        balanced(&h);
        let u = tip(&m, &h, 0);
        let fixed = p * l / (E * area);
        for (t, u) in &u {
            let phase = t * c / (2.0 * l);
            let want = 2.0 * fixed * if phase < 1.0 { phase } else { 2.0 - phase };
            // 三角波的尖端會被網格磨圓，誤差最大的是尖端。
            assert!((u - want).abs() < 0.05 * fixed, "{kind:?} t = {t}：得到 {u}，應為 {want}");
        }
        // 波還沒到的地方不能有應力，波過之後是 P/A。
        let quarter = &h.frames[50];
        // 記錄的是最接近的一步，不會剛好。
        near(quarter.time, 0.5 * l / c, 0.01, "時刻");
        let stress = |x: f64| quarter.nodal_stress[m.mesh.nodes_where(|q| q == [x, 0.0, 0.0])[0]][0];
        assert!(stress(30.0).abs() < 0.01 * p / area, "{}", stress(30.0));
        near(stress(80.0), p / area, 0.03, "波後應力");
    }
}

/// 懸臂樑端點突然受力：第一振動週期是 2π/(3.516 √(EI/ρAL⁴))，最大位移約為靜力的兩倍。
#[test]
fn a_cantilever_vibrates_at_its_natural_frequency() {
    let (l, b, h) = (200.0f64, 10.0, 10.0f64);
    let period = std::f64::consts::TAU / (3.516 * (E * h * h / (12.0 * RHO * l.powi(4))).sqrt());
    let m = bar(ElementType::C3D8R, [l, b, h], [40, 2, 4], 0.0, [0.0, 0.0, -100.0]);
    let still = m.solve().unwrap();
    let node = m.mesh.nodes_where(|p| p == [l, 0.0, 0.0])[0];
    let history = m.solve_explicit(&settings(2.0 * period, Amplitude::Instant, 200), |_| true).unwrap();
    balanced(&history);
    let u = tip(&m, &history, 2);
    // 高頻模式疊在上面，最低點的時刻不準，所以用平均通過靜力位置的時刻：半個週期相隔兩次。
    let level = still.displacement[node][2];
    let crossings: Vec<f64> = u.windows(2).filter(|w| (w[0].1 - level) * (w[1].1 - level) < 0.0)
        .map(|w| w[0].0 + (w[1].0 - w[0].0) * (level - w[0].1) / (w[1].1 - w[0].1)).collect();
    assert_eq!(crossings.len(), 4);
    // 這個網格比樑理論軟，週期和剛度的平方根成反比，先用靜力位移修正，剩下的才是動態計算的誤差。
    let softness = -level / (100.0 * l.powi(3) / (3.0 * E * b * h.powi(3) / 12.0));
    near(crossings[2] - crossings[0], period * softness.sqrt(), 0.01, "週期");
    let largest = u.iter().map(|x| x.1).fold(0.0, f64::min);
    near(largest, 2.0 * level, 0.03, "突然加力的最大位移");
}

/// 慢慢加力時幾乎沒有振動，最後要和靜力分析一樣。
#[test]
fn slow_loading_gives_the_static_answer() {
    let m = bar(ElementType::C3D8R, [100.0, 10.0, 10.0], [20, 2, 4], 0.3, [0.0, 0.0, -500.0]);
    let still = m.solve().unwrap();
    let h = m.solve_explicit(&settings(8e-3, Amplitude::Smooth, 20), |_| true).unwrap();
    balanced(&h);
    let last = h.frames.last().unwrap();
    assert_eq!(h.frames.len(), 21);
    near(last.time, 8e-3, 1e-12, "最後時刻");
    let node = m.mesh.nodes_where(|p| p == [100.0, 0.0, 0.0])[0];
    near(last.displacement[node][2], still.displacement[node][2], 0.01, "端點位移");
    near(last.reaction.iter().map(|r| r[2]).sum(), 500.0, 0.02, "反力");
    near(last.energy.strain, still.strain_energy, 0.02, "應變能");
    assert!(last.energy.kinetic < 1e-3 * last.energy.strain, "{:?}", last.energy);
}

/// ν = 0 的正方體元素，步長上限是邊長除以波速，再扣掉阻尼與安全係數。
#[test]
fn the_time_step_follows_the_smallest_element() {
    let c = (E / RHO).sqrt();
    let increment = |size: P3, n: [usize; 3]| {
        let h = bar(ElementType::C3D8R, size, n, 0.0, [1.0, 0.0, 0.0]).solve_explicit(&settings(1e-4, Amplitude::Instant, 1), |_| true).unwrap();
        near(h.increment * h.steps as f64, 1e-4, 1e-12, "總時間");
        h.increment
    };
    // ν = 0 時黏性讓最高頻率的阻尼比最多是 3 × 0.06。
    let xi: f64 = 0.18;
    let cube = increment([10.0; 3], [5; 3]);
    near(cube, 0.9 * ((1.0 + xi * xi).sqrt() - xi) * 2.0 / c, 0.02, "正方體");
    near(increment([10.0; 3], [10; 3]), 0.5 * cube, 0.02, "元素小一半");
    assert!(increment([10.0; 3], [5, 5, 20]) < 0.35 * cube, "由最短的邊決定");
}

/// 歪斜、近乎不可壓縮的網格跑很多步也不能發散。
#[test]
fn distorted_meshes_stay_stable() {
    for kind in KINDS {
        for nu in [0.0, 0.3, 0.49] {
            let mut m = bar(kind, [12.0, 6.0, 6.0], [6, 3, 3], nu, [300.0, -200.0, 500.0]);
            for (i, p) in m.mesh.nodes.iter_mut().enumerate() {
                if p[0] > 0.0 && p[0] < 12.0 {
                    (0..3).for_each(|a| p[a] += 0.35 * ((i * 7 + a * 13) as f64).sin());
                }
            }
            let h = m.solve_explicit(&settings(1.5e-3, Amplitude::Instant, 50), |_| true).unwrap();
            assert!(h.steps > 5_000, "{}", h.steps);
            balanced(&h);
        }
    }
}

#[test]
fn bad_settings_are_reported_and_it_can_be_stopped() {
    let mut m = bar(ElementType::C3D8R, [10.0; 3], [2; 3], 0.3, [1.0, 0.0, 0.0]);
    let ok = settings(1e-3, Amplitude::Instant, 10);
    let run = |s: Explicit, m: &Model| m.solve_explicit(&s, |_| true).unwrap_err();
    assert_eq!(run(Explicit { density: 0.0, ..ok }, &m), Error::Dynamic);
    assert_eq!(run(Explicit { duration: f64::NAN, ..ok }, &m), Error::Dynamic);
    let mut seen = Vec::new();
    let stopped = m.solve_explicit(&ok, |p| { seen.push(p.step); false });
    assert_eq!((stopped.unwrap_err(), seen), (Error::Stopped, vec![0]));
    // 步數少於要記錄的時刻時，每一步都記錄。
    let short = m.solve_explicit(&settings(1e-6, Amplitude::Instant, 1000), |_| true).unwrap();
    assert_eq!(short.frames.len(), short.steps + 1);
    m.fixed.insert((26, 0), 0.1);
    assert_eq!(run(ok, &m), Error::Prescribed);
}
