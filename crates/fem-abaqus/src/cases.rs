//! 比對題目：每題都不到 1000 個節點，Abaqus Learning Edition 也能算。

use crate::{Frame, Step, beam as beam_inp, shell, solid};
use fem_core::{Amplitude, BeamLoad, BeamModel, Contact, Elastic, ElementType, Explicit, Hardening, Load, Mesh, Model, Nonlinear, P3, Profile, QuadMesh, Result, Section, ShellLoad, ShellModel, hex8};
use std::f64::consts::FRAC_PI_2;

const ALL: [usize; 6] = [0, 1, 2, 3, 4, 5];
const E: f64 = 210_000.0;

#[derive(Clone, Debug)]
pub enum Problem {
    Solid(Box<Model>, Step),
    Shell(Box<ShellModel>),
    Beam(Box<BeamModel>),
}

#[derive(Clone, Debug)]
pub struct Case {
    /// 檔名，也是 Abaqus 的 job 名稱。
    pub name: String,
    pub about: &'static str,
    /// 容許的相對誤差。
    pub tolerance: f64,
    pub problem: Problem,
}

impl Case {
    fn new(name: impl Into<String>, about: &'static str, tolerance: f64, problem: Problem) -> Self {
        Self { name: name.into(), about, tolerance, problem }
    }

    pub fn inp(&self) -> Result<String> {
        match &self.problem {
            Problem::Solid(m, step) => solid(&self.name, m, step),
            Problem::Shell(m) => shell(&self.name, m),
            Problem::Beam(m) => beam_inp(&self.name, m),
        }
    }

    /// 用 FEMCraft 計算。
    pub fn solve(&self) -> Result<Vec<Frame>> {
        Ok(match &self.problem {
            Problem::Solid(m, Step::Linear) => Frame::linear(&m.solve()?),
            Problem::Solid(m, Step::Nonlinear(n)) => Frame::nonlinear(&m.solve_nonlinear(n, |_| true)?),
            Problem::Solid(m, Step::Explicit(e)) => Frame::explicit(&m.solve_explicit(e, |_| true)?),
            Problem::Shell(m) => Frame::shell(&m.solve()?),
            Problem::Beam(m) => Frame::beam(&m.solve()?),
        })
    }

    /// 動態分析的結果只在 `.odb` 裡，要另外轉檔。
    pub fn needs_odb(&self) -> bool {
        matches!(self.problem, Problem::Solid(_, Step::Explicit(_)))
    }
}

fn steel() -> Elastic {
    Elastic::new(E, 0.3).expect("固定的參數")
}

fn solid_name(kind: ElementType) -> &'static str {
    match kind {
        ElementType::C3D8 => "c3d8",
        ElementType::C3D8R { .. } => "c3d8r",
    }
}

/// 不規則但每次都相同的數，介於 -1 和 1。
fn scatter(i: usize) -> f64 {
    (i as f64 * 1.7 + 0.4).sin()
}

/// 各自分開的單一元素，所有節點都給定位移，反力就是剛度矩陣。
///
/// 前 24 個是 4×2×1 的長方體，每次只在一個方向給一種基本形狀；最後兩個歪斜而且位移不規則。
/// 另外有一個能自由變形的元素，Abaqus 才有方程式可解。
fn single_solids(kind: ElementType) -> Problem {
    let mut mesh = Mesh::default();
    let mut fixed = Vec::new();
    for e in 0..26 {
        let first = mesh.nodes.len();
        for (i, c) in hex8::CORNERS.into_iter().enumerate() {
            let [x, y, z] = c;
            let skew = |a: usize| if e < 24 { 0.0 } else { 0.25 * scatter(100 * e + 3 * i + a) };
            mesh.nodes.push([2.0 * x + 10.0 * e as f64 + skew(0), y + skew(1), 0.5 * z + 0.5 * skew(2)]);
            let shape = [1.0, x, y, z, y * z, x * z, x * y, x * y * z][e % 8];
            for d in 0..3 {
                let u = if e >= 24 { scatter(1000 * e + 3 * i + d) } else if d == e / 8 { shape } else { 0.0 };
                fixed.push(((first + i, d), 0.001 * u));
            }
        }
        mesh.hexes.push(std::array::from_fn(|i| first + i));
    }
    let first = mesh.nodes.len();
    mesh.nodes.extend(hex8::CORNERS.map(|c| [c[0], c[1] + 10.0, c[2]]));
    mesh.hexes.push(std::array::from_fn(|i| first + i));
    let mut m = Model::new(mesh, steel(), kind);
    m.fixed.extend(fixed);
    m.fix(first..first + 4, &[0, 1, 2]);
    m.loads.push(Load::Force { node: first + 6, force: [100.0, 0.0, 50.0] });
    Problem::Solid(Box::new(m), Step::Linear)
}

/// 和 `single_solids` 相同，但用 S4R，6 個自由度各有 4 種形狀。最後兩個元素四個節點不共面。
fn single_shells() -> Problem {
    let mut mesh = QuadMesh::default();
    let mut fixed = Vec::new();
    let corners = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
    for e in 0..26 {
        let first = mesh.nodes.len();
        for (i, [x, y]) in corners.into_iter().enumerate() {
            let skew = |a: usize| if e < 24 { 0.0 } else { 0.25 * scatter(100 * e + 3 * i + a) };
            mesh.nodes.push([2.0 * x + 10.0 * e as f64 + skew(0), y + skew(1), skew(2)]);
            let shape = [1.0, x, y, x * y][e % 4];
            for d in 0..6 {
                let u = if e >= 24 { scatter(1000 * e + 6 * i + d) } else if d == e / 4 { shape } else { 0.0 };
                fixed.push(((first + i, d), 0.001 * u));
            }
        }
        mesh.quads.push(std::array::from_fn(|i| first + i));
    }
    let first = mesh.nodes.len();
    mesh.nodes.extend(corners.map(|[x, y]| [x, y + 10.0, 0.0]));
    mesh.quads.push(std::array::from_fn(|i| first + i));
    let mut m = ShellModel::new(mesh, steel(), Section { thickness: 0.5, middle: 0.0 });
    m.fixed.extend(fixed);
    m.fix([first, first + 1], &ALL);
    m.loads.push(ShellLoad::Node { node: first + 2, force: [100.0, 0.0, 5.0], moment: [0.0; 3] });
    Problem::Shell(Box::new(m))
}

/// 一端完全固定的樑，中間的節點移動過，元素都是歪的。
fn beam(kind: ElementType, size: P3, n: [usize; 3], crooked: f64) -> Model {
    let mut mesh = Mesh::block([0.0; 3], size, n);
    for (i, p) in mesh.nodes.iter_mut().enumerate() {
        if (0..3).all(|a| p[a] > 0.0 && p[a] < size[a]) {
            (0..3).for_each(|a| p[a] += crooked * size[a] / n[a] as f64 * scatter(3 * i + a));
        }
    }
    let mut m = Model::new(mesh, steel(), kind);
    m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
    m
}

/// 垂直於某個軸、位在 `at` 的表面。
fn faces(m: &Model, axis: usize, at: f64) -> Vec<(usize, usize)> {
    m.mesh.boundary().into_iter().filter(|&f| m.mesh.face_nodes(f).iter().all(|&n| m.mesh.nodes[n][axis] == at)).collect()
}

fn press(m: &mut Model, axis: usize, at: f64, pressure: f64) {
    let on = faces(m, axis, at);
    m.loads.extend(on.into_iter().map(|(element, face)| Load::Pressure { element, face, pressure }));
}

/// 端面的均勻分布力，`force` 是合力。
fn push(m: &mut Model, axis: usize, at: f64, force: P3) {
    let on = faces(m, axis, at);
    let area: f64 = on.iter().map(|&f| m.face_area(f)).sum();
    m.loads.extend(on.into_iter().map(|(element, face)| Load::Traction { element, face, traction: force.map(|c| c / area) }));
}

fn linear_beam(kind: ElementType) -> Problem {
    let mut m = beam(kind, [100.0, 20.0, 10.0], [20, 4, 3], 0.2);
    press(&mut m, 2, 10.0, 0.5);
    push(&mut m, 0, 100.0, [2000.0, 300.0, -500.0]);
    Problem::Solid(Box::new(m), Step::Linear)
}

/// 厚度方向只有兩個元素，沙漏剛度的影響很大。
fn coarse_beam() -> Problem {
    let mut m = beam(ElementType::C3D8R, [100.0, 10.0, 10.0], [10, 2, 2], 0.0);
    push(&mut m, 0, 100.0, [0.0, 100.0, -200.0]);
    Problem::Solid(Box::new(m), Step::Linear)
}

/// 四分之一厚壁圓筒受內壓，由內往外降伏。
fn plastic_cylinder(kind: ElementType) -> Problem {
    let mut m = Model::new(Mesh::block([0.0; 3], [1.0; 3], [12, 10, 1]), steel(), kind);
    for p in &mut m.mesh.nodes {
        let (r, (sin, cos)) = (100.0 + 100.0 * p[0], (p[1] * FRAC_PI_2).sin_cos());
        // 對稱面上的座標要剛好是 0。
        *p = [if p[1] == 1.0 { 0.0 } else { r * cos }, r * sin, 10.0 * p[2]];
    }
    m.fix(0..m.mesh.nodes.len(), &[2]);
    for d in 0..2 {
        m.fix(m.mesh.nodes_where(|p| p[d] == 0.0), &[d]);
    }
    let inner: Vec<_> = m.mesh.boundary().into_iter()
        .filter(|&f| m.mesh.face_nodes(f).iter().all(|&i| m.mesh.nodes[i][0].hypot(m.mesh.nodes[i][1]) < 100.001)).collect();
    m.loads.extend(inner.into_iter().map(|(element, face)| Load::Pressure { element, face, pressure: 180.0 }));
    Problem::Solid(Box::new(m), nonlinear(&[[250.0, 0.0], [300.0, 0.01], [400.0, 0.1]], false, 10))
}

fn nonlinear(table: &[[f64; 2]], large: bool, increments: usize) -> Step {
    let hardening = (!table.is_empty()).then(|| Hardening::new(table.to_vec()).expect("固定的表"));
    Step::Nonlinear(Nonlinear { hardening, large, increments, release: false })
}

/// 細長的懸臂樑彎到撓度約長度的一半，壓力跟著表面轉向。寬度至少要兩個元素，否則減積分元素側向太軟，會先挫曲。
fn large_deflection(kind: ElementType) -> Problem {
    let mut m = beam(kind, [100.0, 2.0, 2.0], [40, 2, 4], 0.0);
    press(&mut m, 2, 2.0, 1.0);
    Problem::Solid(Box::new(m), nonlinear(&[], true, 10))
}

/// 樑受彎，降伏而且變形很大。
fn plastic_bending(kind: ElementType) -> Problem {
    let mut m = beam(kind, [100.0, 10.0, 10.0], [20, 2, 4], 0.0);
    push(&mut m, 0, 100.0, [0.0, 0.0, -900.0]);
    Problem::Solid(Box::new(m), nonlinear(&[[250.0, 0.0], [500.0, 0.2]], true, 20))
}

fn released(problem: Problem) -> Problem {
    let Problem::Solid(m, Step::Nonlinear(n)) = problem else { return problem };
    Problem::Solid(m, Step::Nonlinear(Nonlinear { release: true, ..n }))
}

/// 用指定位移把樑的端面壓下去，再放手讓它彈回來。
fn bent_and_let_go(kind: ElementType) -> Problem {
    let mut m = beam(kind, [100.0, 10.0, 10.0], [20, 2, 4], 0.0);
    for n in m.mesh.nodes_where(|p| p[0] == 100.0) {
        m.fixed.insert((n, 2), -8.0);
        m.let_go.insert((n, 2));
    }
    released(Problem::Solid(Box::new(m), nonlinear(&[[250.0, 0.0], [500.0, 0.2]], true, 10)))
}

fn vibrating_beam(kind: ElementType) -> Problem {
    let mut m = beam(kind, [100.0, 10.0, 10.0], [20, 2, 4], 0.0);
    push(&mut m, 0, 100.0, [0.0, 0.0, -500.0]);
    Problem::Solid(Box::new(m), Step::Explicit(Explicit { density: 7.85e-9, duration: 2e-3, amplitude: Amplitude::Smooth, frames: 20 }))
}

/// 底面固定的底座，上面放一個方塊；兩邊的網格對不上，也沒有共用節點。
fn stacked(kind: ElementType, friction: f64) -> Model {
    let mut mesh = Mesh::block([0.0; 3], [40.0, 40.0, 10.0], [10, 10, 3]);
    let (first, base) = (mesh.nodes.len(), mesh.hexes.len());
    let top = Mesh::block([11.0, 11.0, 10.0], [31.0, 31.0, 30.0], [6; 3]);
    mesh.nodes.extend(top.nodes);
    mesh.hexes.extend(top.hexes.iter().map(|h| h.map(|n| n + first)));
    let bodies = (0..mesh.hexes.len()).map(|e| usize::from(e >= base)).collect();
    let mut m = Model::new(mesh, steel(), kind);
    m.fix(m.mesh.nodes_where(|p| p[2] == 0.0), &[0, 1, 2]);
    m.contact = Some(Contact { bodies, friction });
    m
}

/// 往下壓，同時往旁邊推；側向力是摩擦能承受的一半，不會滑走。
fn pressed_blocks(kind: ElementType) -> Problem {
    let mut m = stacked(kind, 0.3);
    push(&mut m, 2, 30.0, [6000.0, 0.0, -40_000.0]);
    Problem::Solid(Box::new(m), nonlinear(&[], false, 5))
}

/// 方塊以 1 m/s 往下撞底座。
fn impact(kind: ElementType) -> Problem {
    let mut m = stacked(kind, 0.0);
    m.velocity = vec![[0.0; 3]; m.mesh.nodes.len()];
    for hex in &m.mesh.hexes[300..] {
        hex.iter().for_each(|&n| m.velocity[n] = [0.0, 0.0, -1000.0]);
    }
    Problem::Solid(Box::new(m), Step::Explicit(Explicit { density: 7.85e-9, duration: 2e-5, amplitude: Amplitude::Instant, frames: 10 }))
}

/// 受壓圓柱的八分之一。
fn pinched_cylinder() -> Problem {
    let n = 12;
    let mut mesh = QuadMesh::default();
    for j in 0..=n {
        for i in 0..=n {
            let (sin, cos) = (FRAC_PI_2 * i as f64 / n as f64).sin_cos();
            mesh.nodes.push([300.0 * sin, 300.0 * j as f64 / n as f64, if i == n { 0.0 } else { 300.0 * cos }]);
        }
    }
    mesh.quads = quads(n, n);
    let mut m = ShellModel::new(mesh, steel(), Section { thickness: 3.0, middle: 0.0 });
    m.fix(m.mesh.nodes_where(|x| x[1] == 300.0), &[0, 2]);
    m.fix(m.mesh.nodes_where(|x| x[1] == 0.0), &[1, 3, 5]);
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &[0, 4, 5]);
    m.fix(m.mesh.nodes_where(|x| x[2] == 0.0), &[2, 3, 4]);
    m.loads.push(ShellLoad::Node { node: 0, force: [0.0, 0.0, -250.0], moment: [0.0; 3] });
    Problem::Shell(Box::new(m))
}

/// 每列 n 個、共 m 列的四邊形。
fn quads(n: usize, m: usize) -> Vec<[usize; 4]> {
    (0..m).flat_map(|j| (0..n).map(move |i| {
        let a = i + (n + 1) * j;
        [a, a + 1, a + n + 2, a + n + 1]
    })).collect()
}

/// 扭轉 90 度的樑：元素不是平面，網格在外表面。
fn twisted_strip() -> Problem {
    let (n, k) = (24, 4);
    let mut mesh = QuadMesh::default();
    for j in 0..=k {
        for i in 0..=n {
            let (s, w) = (i as f64 / n as f64, 1.1 * (j as f64 / k as f64 - 0.5));
            let (sin, cos) = (FRAC_PI_2 * s).sin_cos();
            mesh.nodes.push([12.0 * s, -w * sin, w * cos]);
        }
    }
    mesh.quads = quads(n, k);
    let mut m = ShellModel::new(mesh, steel(), Section { thickness: 0.32, middle: -0.5 });
    m.fix(m.mesh.nodes_where(|x| x[0] == 0.0), &ALL);
    m.loads.extend((0..n * k).map(|element| ShellLoad::Pressure { element, pressure: 0.5 }));
    m.loads.push(ShellLoad::Node { node: n + (n + 1) * k / 2, force: [0.0, 10.0, 5.0], moment: [0.0; 3] });
    Problem::Shell(Box::new(m))
}

/// 用中面做的 H 型鋼：翼板和腹板厚度不同，交線上三塊板共用節點。同時受彎、側推與壓力。
fn h_beam() -> Problem {
    const NX: usize = 16;
    let mut mesh = QuadMesh::default();
    // 斷面上的節點：下翼板 0–6，上翼板 7–13，腹板中間 14–20。
    let mut section: Vec<[f64; 2]> = Vec::new();
    for z in [-96.0, 96.0] {
        section.extend((0..=6).map(|j| [-50.0 + 100.0 * f64::from(j) / 6.0, z]));
    }
    section.extend((1..8).map(|k| [0.0, -96.0 + 24.0 * f64::from(k)]));
    let web: Vec<usize> = [3].into_iter().chain(14..21).chain([10]).collect();
    let strips = (0..6).map(|j| [j, j + 1]).chain((7..13).map(|j| [j, j + 1])).chain(web.windows(2).map(|w| [w[0], w[1]]));
    let n = section.len();
    for i in 0..=NX {
        mesh.nodes.extend(section.iter().map(|&[y, z]| [400.0 * i as f64 / NX as f64, y, z]));
    }
    let mut thickness = Vec::new();
    for (s, [a, b]) in strips.enumerate() {
        for i in 0..NX {
            mesh.quads.push([n * i + a, n * (i + 1) + a, n * (i + 1) + b, n * i + b]);
            thickness.push(if s < 12 { 8.0 } else { 5.5 });
        }
    }
    let mut m = ShellModel::new(mesh, steel(), Section { thickness: 8.0, middle: 0.0 });
    m.sections.iter_mut().zip(thickness).for_each(|(s, t)| s.thickness = t);
    m.fix(0..n, &ALL);
    // 上翼板是第 96 到 191 個元素。
    m.loads.extend((6 * NX..12 * NX).map(|element| ShellLoad::Pressure { element, pressure: 0.1 }));
    m.loads.push(ShellLoad::Node { node: n * NX + 10, force: [0.0, 500.0, -2000.0], moment: [0.0; 3] });
    Problem::Shell(Box::new(m))
}

/// 每個元素一個歪斜的四面體，每次只移動一個節點的一個方向，反力就是剛度矩陣的一行。
/// 另外有一個能自由變形的元素，Abaqus 才有方程式可解。
fn single_tets(quadratic: bool) -> Problem {
    let mut mesh = Mesh::default();
    let n = if quadratic { 10 } else { 4 };
    for e in 0..=3 * n {
        let first = mesh.nodes.len();
        let shape: [P3; 4] = [[0.0, 0.0, 0.0], [2.0, 0.2, 0.1], [0.3, 1.5, -0.2], [0.4, 0.5, 1.8]];
        mesh.nodes.extend(shape.map(|x| [x[0] + 5.0 * e as f64, x[1], x[2]]));
        mesh.tet4.push(std::array::from_fn(|i| first + i));
    }
    if quadratic {
        mesh = mesh.into_tet10();
    }
    let mut m = Model::new(mesh, steel(), ElementType::C3D8);
    for e in 0..3 * n {
        for (i, node) in m.mesh.element(e).to_vec().into_iter().enumerate() {
            (0..3).for_each(|d| { m.fixed.insert((node, d), if 3 * i + d == e { 0.001 } else { 0.0 }); });
        }
    }
    let free = m.mesh.element(3 * n).to_vec();
    let base: Vec<usize> = if quadratic { [0, 1, 2, 4, 5, 6].map(|i| free[i]).to_vec() } else { free[..3].to_vec() };
    m.fix(base, &[0, 1, 2]);
    m.loads.push(Load::Force { node: free[3], force: [100.0, 0.0, 50.0] });
    Problem::Solid(Box::new(m), Step::Linear)
}

/// 四面體切的懸臂樑，壓力加合力。
fn tet_beam(quadratic: bool) -> Problem {
    let mut m = beam(ElementType::C3D8, [100.0, 20.0, 10.0], [12, 2, 2], 0.2);
    m.mesh = m.mesh.into_tet4();
    if quadratic {
        m.mesh = m.mesh.into_tet10();
        m.fixed.clear();
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
    }
    let on = |m: &Model, axis: usize, at: f64| -> Vec<(usize, usize)> {
        m.mesh.boundary().into_iter().filter(|&f| m.mesh.facet(f).iter().all(|&n| m.mesh.nodes[n][axis] == at)).collect()
    };
    m.loads.extend(on(&m, 2, 10.0).into_iter().map(|(element, face)| Load::Pressure { element, face, pressure: 0.5 }));
    let traction = [10.0, 1.5, -2.5];
    m.loads.extend(on(&m, 0, 100.0).into_iter().map(|(element, face)| Load::Traction { element, face, traction }));
    Problem::Solid(Box::new(m), Step::Linear)
}

/// 和 `single_shells` 相同，但用 S3R：每次只移動一個節點的一個自由度。
fn single_triangles() -> Problem {
    let mut mesh = QuadMesh::default();
    let corners = [[0.0, 0.0], [2.0, 0.3], [0.4, 1.6]];
    for e in 0..=18 {
        let first = mesh.nodes.len();
        mesh.nodes.extend(corners.map(|[x, y]| [x + 5.0 * f64::from(e), y, 0.0]));
        mesh.tris.push([first, first + 1, first + 2]);
    }
    let mut m = ShellModel::new(mesh, steel(), Section { thickness: 0.5, middle: 0.0 });
    for e in 0..18 {
        (0..18).for_each(|r| { m.fixed.insert((3 * e + r / 6, r % 6), if r == e { 0.001 } else { 0.0 }); });
    }
    m.fix([54, 55], &ALL);
    m.loads.push(ShellLoad::Node { node: 56, force: [100.0, 0.0, 5.0], moment: [0.0; 3] });
    Problem::Shell(Box::new(m))
}

/// 每個四邊形切成兩個三角形，載重與拘束不變。只能用在沒有壓力的題目。
fn halved(p: Problem) -> Problem {
    let Problem::Shell(mut m) = p else { return p };
    m.mesh.tris = std::mem::take(&mut m.mesh.quads).iter().flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]).collect();
    m.sections = m.sections.iter().flat_map(|&s| [s; 2]).collect();
    Problem::Shell(m)
}

const PROFILES: [Profile; 5] = [
    Profile::Rect { a: 20.0, b: 40.0 }, Profile::Circ { r: 15.0 }, Profile::Pipe { r: 15.0, t: 3.0 },
    Profile::Box { a: 40.0, b: 60.0, t: 3.0 }, Profile::I { h: 80.0, b: 50.0, tf: 6.0, tw: 4.0 },
];

/// 每種斷面一根斜的懸臂樑，端點同時受力與力矩。
fn cantilevers() -> Problem {
    const N: usize = 10;
    let (mut nodes, mut lines, mut sections, mut loads) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for (i, p) in PROFILES.into_iter().enumerate() {
        let first = nodes.len();
        nodes.extend((0..=N).map(|k| [48.0 * k as f64, 200.0 * i as f64 + 36.0 * k as f64, 0.0]));
        lines.extend((first..first + N).map(|k| [k, k + 1]));
        sections.extend([(p, [-0.6, 0.8, 0.0]); N]);
        loads.push(BeamLoad::Node { node: first + N, force: [300.0, -200.0, -500.0], moment: [2e4, 0.0, 1e4] });
    }
    let mut m = BeamModel { nodes, lines, sections, material: steel(), loads, fixed: Default::default() };
    m.fix((0..PROFILES.len()).map(|i| i * (N + 1)), &ALL);
    Problem::Beam(Box::new(m))
}

/// 兩根柱子撐著一根橫樑的門形架，橫樑受均布載重，柱頂受側推。
fn portal() -> Problem {
    const N: usize = 10;
    let mut nodes: Vec<P3> = (0..=N).map(|k| [0.0, 0.0, 100.0 * k as f64]).collect();
    nodes.extend((1..=N).map(|k| [200.0 * k as f64, 0.0, 1000.0]));
    nodes.extend((0..N).rev().map(|k| [2000.0, 0.0, 100.0 * k as f64]));
    let lines: Vec<[usize; 2]> = (0..3 * N).map(|i| [i, i + 1]).collect();
    let column = (Profile::Box { a: 100.0, b: 100.0, t: 5.0 }, [0.0, 1.0, 0.0]);
    let beam = (Profile::I { h: 200.0, b: 100.0, tf: 8.0, tw: 5.5 }, [0.0, 1.0, 0.0]);
    let sections = (0..3 * N).map(|i| if i / N == 1 { beam } else { column }).collect();
    let mut loads: Vec<BeamLoad> = (N..2 * N).map(|element| BeamLoad::Line { element, force: [0.0, 1.0, -10.0], moment: [0.0; 3] }).collect();
    loads.push(BeamLoad::Node { node: N, force: [3000.0, 0.0, 0.0], moment: [0.0; 3] });
    let mut m = BeamModel { nodes, lines, sections, material: steel(), loads, fixed: Default::default() };
    m.fix([0, 3 * N], &ALL);
    Problem::Beam(Box::new(m))
}

/// 全部題目。
pub fn all() -> Vec<Case> {
    let mut out = vec![
        Case::new("single_s4r", "單一元素逐一變形，反力就是剛度矩陣", 0.01, single_shells()),
        Case::new("coarse_c3d8r", "厚度只有兩個元素的懸臂樑，沙漏剛度影響很大", 0.01, coarse_beam()),
        Case::new("cylinder_s4r", "受壓圓柱，薄殼彎曲", 0.01, pinched_cylinder()),
        Case::new("twist_s4r", "扭轉的板，元素不是平面，網格在外表面", 0.03, twisted_strip()),
        Case::new("hbeam_s4r", "H 型鋼，翼板與腹板厚度不同、共用交線", 0.03, h_beam()),
        Case::new("single_c3d4", "單一四面體逐一移動節點，反力就是剛度矩陣", 0.01, single_tets(false)),
        Case::new("single_c3d10", "單一四面體逐一移動節點，反力就是剛度矩陣", 0.01, single_tets(true)),
        Case::new("linear_c3d4", "四面體切的懸臂樑，壓力加合力", 0.01, tet_beam(false)),
        Case::new("linear_c3d10", "四面體切的懸臂樑，壓力加合力", 0.01, tet_beam(true)),
        Case::new("single_s3r", "單一三角形逐一移動節點，反力就是剛度矩陣", 0.01, single_triangles()),
        Case::new("cylinder_s3r", "受壓圓柱，用三角形切", 0.03, halved(pinched_cylinder())),
        Case::new("cantilever_b31", "五種斷面的斜懸臂樑，受力與力矩", 0.02, cantilevers()),
        Case::new("portal_b31", "門形架，方管柱加 I 形樑", 0.02, portal()),
    ];
    for kind in [ElementType::C3D8, ElementType::C3D8R] {
        let name = |what: &str| format!("{what}_{}", solid_name(kind));
        let explicit = if kind == ElementType::C3D8 { kind } else { ElementType::C3D8R_EXPLICIT };
        out.extend([
            Case::new(name("single"), "單一元素逐一變形，反力就是剛度矩陣", 0.01, single_solids(kind)),
            Case::new(name("linear"), "歪斜網格的懸臂樑，壓力加合力", 0.01, linear_beam(kind)),
            Case::new(name("plastic"), "厚壁圓筒由內往外降伏", 0.03, plastic_cylinder(kind)),
            Case::new(name("large"), "細長樑大變形，壓力跟著轉向", 0.03, large_deflection(kind)),
            Case::new(name("bending"), "樑受彎，降伏加大變形", 0.05, plastic_bending(kind)),
            Case::new(name("unload"), "厚壁圓筒受壓降伏後卸載，留下殘留應力", 0.03, released(plastic_cylinder(kind))),
            Case::new(name("springback"), "把樑的端面壓下去再放手，剩下永久變形", 0.05, bent_and_let_go(kind)),
            Case::new(name("explicit"), "懸臂樑動態受力", 0.05, vibrating_beam(explicit)),
            Case::new(name("contact"), "兩個方塊接觸，網格對不上，往下壓又往旁邊推", 0.05, pressed_blocks(kind)),
            Case::new(name("explicit_impact"), "方塊撞底座", 0.10, impact(explicit)),
        ]);
    }
    out.sort_by(|a, b| a.name.cmp(&b.name));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn case(name: &str) -> Case {
        all().into_iter().find(|c| c.name == name).unwrap()
    }

    fn nodes(p: &Problem) -> &[P3] {
        match p {
            Problem::Solid(m, _) => &m.mesh.nodes,
            Problem::Shell(m) => &m.mesh.nodes,
            Problem::Beam(m) => &m.nodes,
        }
    }

    /// Learning Edition 上限是 1000 個節點；檔名要能當 Abaqus 的 job 名稱。
    #[test]
    fn every_case_can_be_run_and_named() {
        let cases = all();
        for (i, c) in cases.iter().enumerate() {
            assert!(nodes(&c.problem).len() < 1000, "{}", c.name);
            assert!(c.name.len() < 39 && c.name.chars().all(|x| x.is_ascii_alphanumeric() || x == '_'));
            assert!(cases[..i].iter().all(|o| o.name != c.name));
            assert!(c.inp().unwrap().lines().all(|l| l.len() <= 256));
            assert_eq!(c.needs_odb(), c.name.starts_with("explicit"));
        }
    }

    /// 每題都要真的算完，而且真的測到想測的行為。
    #[test]
    fn linear_cases_solve() {
        for c in all().iter().filter(|c| matches!(c.problem, Problem::Shell(_) | Problem::Beam(_) | Problem::Solid(_, Step::Linear))) {
            let f = c.solve().unwrap();
            assert_eq!((f.len(), f[0].time), (1, 1.0), "{}", c.name);
            assert!(f[0].values["U1"].values().any(|v| *v != 0.0));
        }
    }

    /// 接觸力要和載重平衡，而且不能滑走。
    #[test]
    fn pressed_blocks_hold_by_friction() {
        let Problem::Solid(m, Step::Nonlinear(n)) = pressed_blocks(ElementType::C3D8R) else { panic!() };
        let path = m.solve_nonlinear(&n, |_| true).unwrap();
        assert_eq!(path.end, fem_core::End::Complete);
        let last = path.increments.last().unwrap();
        let on_block: P3 = std::array::from_fn(|a| last.contact_force[11 * 11 * 4..].iter().map(|f| f[a]).sum());
        assert!((on_block[0] + 6000.0).abs() < 10.0 && (on_block[2] - 40_000.0).abs() < 10.0, "{on_block:?}");
    }

    #[test]
    fn stacked_blocks_share_no_nodes() {
        let m = stacked(ElementType::C3D8, 0.1);
        assert_eq!((m.mesh.nodes.len(), m.mesh.hexes.len()), (11 * 11 * 4 + 7 * 7 * 7, 300 + 216));
        assert_eq!(m.contact_pairs().unwrap().len(), 1);
    }

    #[test]
    fn impact_stops_the_block() {
        let Problem::Solid(m, Step::Explicit(e)) = impact(ElementType::C3D8R_EXPLICIT) else { panic!() };
        assert_eq!(m.velocity.iter().filter(|v| v[2] == -1000.0).count(), 343);
        let h = m.solve_explicit(&e, |_| true).unwrap();
        let most = h.frames.iter().flat_map(|f| &f.contact_pressure).copied().fold(0.0, f64::max);
        assert!((20.0..100.0).contains(&most), "ρcv/2 是 20 MPa，得到 {most}");
    }

    #[test]
    fn single_elements_cover_every_motion() {
        for (name, dofs) in [("single_c3d8r", 24), ("single_s4r", 24)] {
            let f = case(name).solve().unwrap().remove(0);
            let largest = |e: usize| ["RF1", "RF2", "RF3", "RM1", "RM2", "RM3"].iter().filter_map(|c| f.values.get(*c))
                .flat_map(|t| t.range((dofs / 24 * nodes_per(name) * e + 1, 0, 0)..=(nodes_per(name) * (e + 1), 9, 9))).map(|(_, v)| v.abs()).fold(0.0, f64::max);
            // 平移不需要力，其他每種形狀都要。
            for e in 0..26 {
                let per = if name == "single_s4r" { 4 } else { 8 };
                let rigid = e < 24 && e % per == 0 && (per == 8 || e / 4 < 3);
                assert_eq!(largest(e) < 1e-6, rigid, "{name} 第 {} 個元素：{}", e + 1, largest(e));
            }
        }
    }

    fn nodes_per(name: &str) -> usize {
        if name == "single_s4r" { 4 } else { 8 }
    }

    /// 每個元素只移動一個自由度，自己那一格的反力是剛度矩陣的對角線，一定是正的。
    #[test]
    fn single_triangles_and_tets_cover_every_freedom() {
        for (name, nodes, dofs) in [("single_c3d4", 4, 3), ("single_c3d10", 10, 3), ("single_s3r", 3, 6)] {
            let c = case(name);
            let Some(f) = c.solve().unwrap().pop() else { panic!("{name}") };
            for r in 0..nodes * dofs {
                let label = match &c.problem {
                    Problem::Solid(m, _) => m.mesh.element(r)[r / dofs],
                    Problem::Shell(m) => m.mesh.element(r)[r / dofs],
                    Problem::Beam(_) => panic!("沒有樑"),
                } + 1;
                let component = if r % dofs < 3 { format!("RF{}", r % dofs + 1) } else { format!("RM{}", r % dofs - 2) };
                assert!(f.values[&component][&(label, 0, 0)] > 0.0, "{name} 第 {} 個自由度", r + 1);
            }
        }
    }

    #[test]
    fn halved_shells_keep_the_area() {
        let (Problem::Shell(quads), Problem::Shell(tris)) = (pinched_cylinder(), halved(pinched_cylinder())) else { panic!() };
        let area = |m: &ShellModel| (0..m.mesh.count()).map(|e| m.mesh.area(e)).sum::<f64>();
        assert_eq!((tris.mesh.tris.len(), tris.sections.len(), tris.mesh.quads.len()), (288, 288, 0));
        assert!((area(&quads) / area(&tris) - 1.0).abs() < 1e-3);
    }

    /// 反力要和載重平衡，而且五種斷面、門形架的梁都真的受力。
    #[test]
    fn beam_cases_are_in_balance() {
        for (name, want) in [("cantilever_b31", [-1500.0, 1000.0, 2500.0]), ("portal_b31", [-3000.0, -2000.0, 20_000.0])] {
            let f = case(name).solve().unwrap().remove(0);
            for (component, want) in ["RF1", "RF2", "RF3"].iter().zip(want) {
                let sum: f64 = f.values[*component].values().sum();
                assert!((sum - want).abs() < 1e-5, "{name} {component} {sum}");
            }
            assert!(f.values["SM1"].values().any(|m| m.abs() > 1e4));
        }
    }

    /// 二次四面體的懸臂樑接近樑理論；一次的明顯過硬。
    #[test]
    fn tet_beams_solve() {
        let tip = |name: &str| case(name).solve().unwrap()[0].values["U3"].values().copied().fold(0.0, f64::min);
        // 端點力 500 N，加上 0.5 MPa 乘寬度 20 的均布力。
        let ei = E * 20.0 * 1000.0 / 12.0;
        let want = -(500.0 * 1e6 / (3.0 * ei) + 10.0 * 1e8 / (8.0 * ei));
        let (good, stiff) = (tip("linear_c3d10"), tip("linear_c3d4"));
        assert!((good / want - 1.0).abs() < 0.03 && stiff > 0.8 * good, "{good} {stiff} {want}");
    }

    #[test]
    fn nonlinear_cases_reach_the_full_load() {
        for kind in ["c3d8", "c3d8r"] {
            let f = case(&format!("plastic_{kind}")).solve().unwrap();
            assert_eq!(f.last().unwrap().time, 1.0);
            let yielded = f.last().unwrap().values["PEEQ"].values().filter(|v| **v > 0.0).count();
            assert!(yielded > 0 && yielded < f.last().unwrap().values["PEEQ"].len(), "一部分降伏");
            let f = case(&format!("large_{kind}")).solve().unwrap();
            let last = f.last().unwrap();
            assert!(last.time == 1.0 && last.values["U3"].values().any(|v| *v < -40.0), "{kind} {:?}", last.values["U3"].values().copied().fold(0.0, f64::min));
            let f = case(&format!("bending_{kind}")).solve().unwrap();
            let last = f.last().unwrap();
            assert!(last.time == 1.0 && last.values["PEEQ"].values().any(|v| *v > 0.01));
        }
    }

    #[test]
    fn released_cases_keep_part_of_the_deformation() {
        let most = |f: &Frame, name: &str| f.values[name].values().map(|v| v.abs()).fold(0.0, f64::max);
        for kind in ["c3d8", "c3d8r"] {
            for (name, u) in [("unload", "U1"), ("springback", "U3")] {
                let f = case(&format!("{name}_{kind}")).solve().unwrap();
                assert_eq!((f.len(), f.last().unwrap().time), (21, 2.0), "{name}");
                let (loaded, left) = (&f[10], &f[20]);
                assert!((0.02..0.95).contains(&(most(left, u) / most(loaded, u))), "{name} {} {}", most(left, u), most(loaded, u));
                assert!(most(left, "S11") > 1.0, "有殘留應力");
            }
        }
        let linear = coarse_beam();
        assert!(matches!(released(linear), Problem::Solid(_, Step::Linear)));
    }

    #[test]
    fn explicit_cases_record_every_frame() {
        for kind in ["c3d8", "c3d8r"] {
            assert_eq!(case(&format!("explicit_{kind}")).solve().unwrap().len(), 21);
        }
    }

    #[test]
    fn scatter_and_names_are_fixed() {
        assert!((0..100).all(|i| scatter(i).abs() <= 1.0));
        assert!(scatter(0) != scatter(1));
        assert_eq!([ElementType::C3D8, ElementType::C3D8R].map(solid_name), ["c3d8", "c3d8r"]);
    }

    #[test]
    fn quads_share_nodes_between_neighbours() {
        assert_eq!(quads(2, 2), [[0, 1, 4, 3], [1, 2, 5, 4], [3, 4, 7, 6], [4, 5, 8, 7]]);
    }

    /// 只有內部節點移動，固定端與外表面不變。
    #[test]
    fn beam_moves_only_inner_nodes() {
        let (straight, crooked) = (beam(ElementType::C3D8, [4.0, 2.0, 2.0], [4, 2, 2], 0.0), beam(ElementType::C3D8, [4.0, 2.0, 2.0], [4, 2, 2], 0.2));
        let moved = straight.mesh.nodes.iter().zip(&crooked.mesh.nodes).filter(|(a, b)| a != b).count();
        assert_eq!((moved, crooked.fixed.len()), (3, 27));
    }

    #[test]
    fn press_and_push_load_the_chosen_face() {
        let mut m = beam(ElementType::C3D8, [4.0, 2.0, 2.0], [4, 2, 2], 0.0);
        assert_eq!((faces(&m, 0, 4.0).len(), faces(&m, 2, 2.0).len(), faces(&m, 0, 0.5).len()), (4, 8, 0));
        push(&mut m, 0, 4.0, [6.0, 0.0, -3.0]);
        let f = m.nodal_forces().unwrap();
        let total: P3 = std::array::from_fn(|a| f.iter().map(|f| f[a]).sum());
        assert!([6.0, 0.0, -3.0].iter().zip(total).all(|(w, g)| (w - g).abs() < 1e-12), "{total:?}");
        press(&mut m, 2, 2.0, 0.5);
        assert_eq!(m.loads.iter().filter(|l| matches!(l, Load::Pressure { pressure: 0.5, .. })).count(), 8);
    }

    /// 交線上的邊屬於三個元素，合力由固定端承受。
    #[test]
    fn h_beam_joins_three_plates() {
        let Problem::Shell(m) = h_beam() else { panic!("要是殼") };
        let joint = |z: f64| m.mesh.nodes_where(|p| p[1] == 0.0 && p[2] == z);
        for z in [-96.0, 96.0] {
            let on = joint(z);
            assert_eq!(on.len(), 17);
            assert_eq!(m.mesh.quads.iter().filter(|q| q.contains(&on[5]) && q.contains(&on[6])).count(), 3);
        }
        assert_eq!(m.sections.iter().filter(|s| s.thickness == 5.5).count(), 8 * 16);
        let r = m.solve().unwrap().reaction;
        // 壓力 0.1 MPa 往下推 400×100，加上 2000 N。
        let total: P3 = std::array::from_fn(|a| r.iter().map(|r| r[a]).sum());
        assert!((total[1] + 500.0).abs() < 1e-5 && (total[2] - 6000.0).abs() < 1e-5, "{total:?}");
    }
}
