//! 自動抽中面的 H 型鋼，和樑理論、實體元素比較。單位 mm、N、MPa。

use fem_core::{Elastic, ElementType, Load, Model, P3, Section, ShellLoad, ShellModel};
use fem_geom::{CutPlane, Cutter, Solid};
use fem_mesh::{Seeds, ShellMesh, mesh, middle_mesh};
use std::collections::BTreeMap;

const E: f64 = 210_000.0;
const H: f64 = 200.0;
const B: f64 = 100.0;
const TW: f64 = 5.5;
const TF: f64 = 8.0;

/// 沿 x 長 `length` 的 H200×100×5.5×8，斷面中心在原點。
fn beam(length: f64) -> Solid {
    let block = |y: f64, z: [f64; 2]| Solid::block([0.0, -y, z[0]], [length, y, z[1]]).unwrap();
    let inner = H / 2.0 - TF;
    Solid::union(&[block(B / 2.0, [-H / 2.0, -inner]), block(TW / 2.0, [-inner, inner]), block(B / 2.0, [inner, H / 2.0])]).unwrap()
}

fn end(s: &Solid, x: f64) -> usize {
    (0..s.faces().len()).find(|&f| s.face_contains(f, [x, 0.0, 0.0], 1e-6)).unwrap()
}

fn near(got: f64, want: f64, relative: f64, what: &str) {
    assert!((got / want - 1.0).abs() < relative, "{what}：得到 {got}，應為 {want}（差 {:.2}%）", 100.0 * (got / want - 1.0));
}

/// 一端完全固定，另一端的端面受均勻分布的力。
fn cantilever(s: &Solid, m: &ShellMesh, length: f64, force: P3) -> ShellModel {
    let mut model = ShellModel::new(m.mesh.clone(), Elastic::new(E, 0.3).unwrap(), Section { thickness: 1.0, middle: 0.0 });
    for (s, &thickness) in model.sections.iter_mut().zip(&m.thickness) {
        s.thickness = thickness;
    }
    model.fix(m.face_nodes((0, end(s, 0.0))), &[0, 1, 2, 3, 4, 5]);
    let area = 2.0 * B * TF + (H - TF) * TW;
    for &nodes in &m.borders[&(0, end(s, length))] {
        let flat = nodes.iter().all(|&n| (m.mesh.nodes[n][2].abs() - (H - TF) / 2.0).abs() < 1e-6);
        let t = if flat { TF } else { TW };
        model.loads.push(ShellLoad::Edge { nodes, traction: force.map(|f| f * t / area) });
    }
    model
}

/// 長懸臂樑：S4R 在元素中心積分，翼板寬度要切 8 份，面內彎曲才夠準（誤差約 1/n²）。
///
/// 強軸與弱軸的撓度等於樑理論（彎曲加剪切），翼板應力等於 M/W。
#[test]
fn deflection_agrees_with_beam_theory() {
    let length = 3000.0;
    let s = beam(length);
    let m = middle_mesh(&[&s], &Seeds::size(12.5)).unwrap();
    let web = H - TF;
    let strong = 2.0 * B * TF * (web / 2.0).powi(2) + 2.0 * B * TF.powi(3) / 12.0 + TW * web.powi(3) / 12.0;
    let weak = 2.0 * TF * B.powi(3) / 12.0 + web * TW.powi(3) / 12.0;
    let g = E / 2.6;
    let p = 1000.0;
    for (axis, inertia, shear) in [(2, strong, web * TW), (1, weak, 2.0 * B * TF / 1.2)] {
        let mut force = [0.0; 3];
        force[axis] = p;
        let model = cantilever(&s, &m, length, force);
        let r = model.solve().unwrap();
        near(-r.reaction.iter().map(|f| f[axis]).sum::<f64>(), p, 1e-6, "反力");
        let tip = m.mesh.nodes_where(|x| (x[0] - length).abs() < 1e-6 && x[1].abs() < 1e-6 && x[2].abs() < 1e-6);
        let got = r.displacement[tip[0]][axis];
        near(got, p * length.powi(3) / (3.0 * E * inertia) + p * length / (g * shear), 0.02, "撓度");
        if axis == 2 {
            // 上翼板中間高度的平均應力，取跨度中央。
            let stress: Vec<f64> = (0..m.mesh.quads.len()).filter(|&e| {
                let x = m.mesh.corners(e);
                x.iter().all(|q| (q[2] - web / 2.0).abs() < 1e-6 && (q[0] - 1500.0).abs() < 13.0)
            }).map(|e| 0.5 * (r.stress[e][0][0] + r.stress[e][1][0])).collect();
            near(-stress.iter().sum::<f64>() / stress.len() as f64, p * 1500.0 * web / 2.0 / strong, 0.01, "翼板應力");
        }
    }
}

/// 短樑的剪切、扭轉都很明顯，樑理論不準，改和同一根樑的實體元素比較。
/// 兩邊的網格都越切越細時（殼 8 mm、實體 7 mm），差距是強軸 0.8%、弱軸 0.9%、扭轉 1.6%。
#[test]
fn a_short_beam_agrees_with_solid_elements() {
    let length = 600.0;
    let s = beam(length);
    let shell = middle_mesh(&[&s], &Seeds::size(8.0)).unwrap();

    let mut parts = vec![s.clone()];
    for (origin, normal) in [([0.0, 0.0, H / 2.0 - TF], [0.0, 0.0, 1.0]), ([0.0, 0.0, TF - H / 2.0], [0.0, 0.0, 1.0]), ([0.0, TW / 2.0, 0.0], [0.0, 1.0, 0.0]), ([0.0, -TW / 2.0, 0.0], [0.0, 1.0, 0.0])] {
        let plane = Cutter::Plane(CutPlane::new(origin, normal).unwrap());
        parts = parts.iter().flat_map(|p| p.split(&plane).unwrap()).collect();
    }
    let solids: Vec<&Solid> = parts.iter().collect();
    // 厚度方向三個 C3D8（B-bar）就能抓到彎曲。
    let mut edges = BTreeMap::new();
    for (p, solid) in solids.iter().enumerate() {
        for e in 0..solid.edges().len() {
            if solid.edge_length(e) < 10.0 {
                edges.insert((p, e), 3);
            }
        }
    }
    let solid = mesh(&solids, &Seeds { edges, ..Seeds::size(10.0) }).unwrap();

    // 強軸彎曲加在腹板，弱軸彎曲與扭轉（兩塊翼板反向）加在翼板，都沿著板面，避免多出局部的板彎曲。
    // 合力各是 1000 N；腹板多算到翼板的中面，所以用各自的面積換算。
    let load = |name: &str, x: P3, flat: bool, web: f64| -> P3 {
        match (name, flat) {
            ("強軸", false) => [0.0, 0.0, 1000.0 / (web * TW)],
            ("弱軸", true) => [0.0, 500.0 / (B * TF), 0.0],
            ("扭轉", true) => [0.0, 500.0 * x[2].signum() / (B * TF), 0.0],
            // 整個端面均勻往下壓，和介面的「加合力」一樣。這時翼板的端部也會跟著往下彎。
            ("端面", _) => [0.0, 0.0, 1000.0 / (2.0 * B * TF + web * TW)],
            _ => [0.0; 3],
        }
    };
    for name in ["強軸", "弱軸", "扭轉", "端面"] {
        let mut a = cantilever(&s, &shell, length, [0.0; 3]);
        a.loads.clear();
        for &nodes in &shell.borders[&(0, end(&s, length))] {
            let [p, q] = nodes.map(|n| shell.mesh.nodes[n]);
            let flat = (p[2] - q[2]).abs() < 1e-6;
            let t = if flat { TF } else { TW };
            a.loads.push(ShellLoad::Edge { nodes, traction: load(name, p, flat, H - TF).map(|f| f * t) });
        }
        let mut b = Model::new(solid.mesh.clone(), Elastic::new(E, 0.3).unwrap(), ElementType::C3D8);
        b.fix(b.mesh.nodes_where(|x| x[0].abs() < 1e-6), &[0, 1, 2]);
        for (element, face) in b.mesh.boundary() {
            let x = b.mesh.face_nodes((element, face)).map(|i| b.mesh.nodes[i]);
            if x.iter().all(|x| (x[0] - length).abs() < 1e-6) {
                let flat = x.iter().all(|x| x[2].abs() > H / 2.0 - TF - 1e-6);
                b.loads.push(Load::Traction { element, face, traction: load(name, x[0], flat, H - 2.0 * TF) });
            }
        }
        let (u, v) = (a.solve().unwrap(), b.solve().unwrap());
        // 載重做的功就是整體的柔度，不受單一節點影響。
        let work = |f: &[P3], u: &[P3]| -> f64 { f.iter().zip(u).map(|(f, u)| (0..3).map(|i| f[i] * u[i]).sum::<f64>()).sum() };
        let fa: Vec<P3> = a.nodal_forces().unwrap().iter().map(|f| [f[0], f[1], f[2]]).collect();
        let fb = b.nodal_forces().unwrap();
        near(work(&fa, &u.displacement), work(&fb, &v.displacement), 0.025, name);
        if name == "端面" {
            let most = |u: &[P3]| u.iter().map(|u| u.iter().map(|c| c * c).sum::<f64>().sqrt()).fold(0.0, f64::max);
            let (shell, solid) = (most(&u.displacement), most(&v.displacement));
            // 最大值在翼板尖端。殼的翼板從腹板中面算起，懸出 50 mm，實體是從腹板表面算起的 47.25 mm，所以殼多彎一點。
            near(shell, solid, 0.045, "端面最大位移");
        }
    }
}
