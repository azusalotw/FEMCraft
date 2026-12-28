//! explicit 動態分析：用中央差分法把 M a + f_內力(u) = f_外力 一小步一小步往前推。
//!
//! 每一步只需要：由位移算各元素的內力，加總到節點，除以節點質量得到加速度，再更新速度與位移。
//! 質量集中在節點上（對角矩陣），所以不必解方程式。代價是時間步長有上限：
//! 一步之內，波不能跑超過一個元素，否則計算會發散。
//!
//! 每個元素的步長上限是 2/ω，ω 是單獨一個元素的最高自然頻率；整個模型的最高頻率不會超過
//! 各元素中最大的 ω，所以取最小的上限一定安全。邊長 h 的正方體在 ν = 0 時，2/ω 正好是 h / 波速。

use crate::{Error, Model, P3, Result, Voigt, contact::{Grip, Mark, Pace, Surfaces}, hex8::Hex8, search::Tree};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

/// 線性體積黏性係數，和 Abaqus/Explicit 的預設值相同。只用來壓制元素尺度的高頻振盪。
const BULK_VISCOSITY: f64 = 0.06;
/// 元素頻率是用迭代求的，會略微偏低，所以步長再打折。
const SAFETY: f64 = 0.9;

/// 載重大小隨時間的變化。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Amplitude {
    /// 一開始就是全部的載重，之後不變。
    Instant,
    /// 在整段分析時間內平滑地從 0 加到全部，頭尾的變化率都是 0（同 Abaqus 的 smooth step）。
    Smooth,
}

impl Amplitude {
    /// `t` 是已經過的時間比例，0 到 1。
    pub fn at(self, t: f64) -> f64 {
        match self {
            Self::Instant => 1.0,
            Self::Smooth => t * t * t * (10.0 - 15.0 * t + 6.0 * t * t),
        }
    }
}

/// 動態分析的設定。初速度設在 `Model::velocity`，沒有時從靜止開始。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Explicit {
    pub density: f64,
    /// 要模擬多長的時間。
    pub duration: f64,
    pub amplitude: Amplitude,
    /// 除了開始的時刻以外，要記錄幾個等間隔的時刻。總步數較少時，每一步都記錄。
    pub frames: usize,
}

/// 能量收支。外力作的功加上一開始的動能，應該等於其他各項的和。
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Energy {
    pub kinetic: f64,
    /// 應變能，包含沙漏能量。
    pub strain: f64,
    pub hourglass: f64,
    /// 到目前為止體積黏性消耗的能量。
    pub viscous: f64,
    /// 到目前為止接觸面吸收的能量：摩擦與接觸阻尼消耗的，加上極小的穿透所儲存的。
    pub contact: f64,
    /// 到目前為止外力作的功。
    pub work: f64,
}

/// 某一時刻的結果。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Frame {
    pub time: f64,
    pub displacement: Vec<P3>,
    /// 有拘束的節點才有非零反力。
    pub reaction: Vec<P3>,
    pub nodal_stress: Vec<Voigt>,
    /// 每個元素各積分點的應力，不含體積黏性。
    pub stress: Vec<Vec<Voigt>>,
    /// 其他零件推節點的力，包含摩擦力。沒有接觸時是空的。
    pub contact_force: Vec<P3>,
    /// 節點上的接觸壓力。沒有接觸時是空的。
    pub contact_pressure: Vec<f64>,
    pub energy: Energy,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct History {
    /// 依時間排列，第一個是 t = 0。
    pub frames: Vec<Frame>,
    pub steps: usize,
    /// 每一步的時間長度。
    pub increment: f64,
}

/// 已算完 `step` 步，總共 `steps` 步。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Progress {
    pub step: usize,
    pub steps: usize,
}

/// 每個節點接到哪些元素的第幾個角。
struct Corners {
    start: Vec<usize>,
    list: Vec<(usize, usize)>,
}

impl Corners {
    fn new(nodes: usize, hexes: &[[usize; 8]]) -> Self {
        let mut start = vec![0; nodes + 1];
        hexes.iter().flatten().for_each(|&n| start[n + 1] += 1);
        (0..nodes).for_each(|n| start[n + 1] += start[n]);
        let mut next = start.clone();
        let mut list = vec![(0, 0); 8 * hexes.len()];
        for (e, hex) in hexes.iter().enumerate() {
            for (c, &n) in hex.iter().enumerate() {
                list[next[n]] = (e, c);
                next[n] += 1;
            }
        }
        Self { start, list }
    }

    fn of(&self, node: usize) -> &[(usize, usize)] {
        &self.list[self.start[node]..self.start[node + 1]]
    }
}

/// 接觸的狀態，每一步更新一次。
struct Touching {
    surfaces: Surfaces,
    trees: Vec<Tree>,
    grips: Vec<Grip>,
    marks: Vec<Option<Mark>>,
    pace: Pace,
    /// 節點抵抗接觸的力，和被推的方向相反。
    force: Vec<P3>,
}

impl Touching {
    fn new(surfaces: Surfaces, x: &[P3], mass: &[f64], step: f64) -> Self {
        let (trees, grips) = (surfaces.trees(x), surfaces.fresh_grips());
        let pace = Pace { inertia: surfaces.inertia(mass), step };
        Self { trees, marks: vec![None; grips.len()], grips, pace, force: vec![[0.0; 3]; x.len()], surfaces }
    }

    /// 由目前的位置與速度算接觸力，回傳更新前的力。
    fn update(&mut self, original: &[P3], nodes: &[Node]) -> Vec<P3> {
        let x: Vec<P3> = original.iter().zip(nodes).map(|(x, n)| std::array::from_fn(|a| x[a] + n.displacement[a])).collect();
        let v: Vec<P3> = nodes.iter().map(|n| n.velocity).collect();
        self.surfaces.refit(&mut self.trees, &x);
        self.marks.fill(None);
        let before = std::mem::replace(&mut self.force, vec![[0.0; 3]; x.len()]);
        for (pushes, first, marks) in self.surfaces.strike(&self.trees, &x, &v, &self.pace, &mut self.grips) {
            self.marks[first..first + marks.len()].copy_from_slice(&marks);
            for (ids, force) in pushes {
                ids.iter().zip(force).for_each(|(&i, f)| (0..3).for_each(|a| self.force[i][a] += f[a]));
            }
        }
        before
    }
}

/// 節點目前的運動狀態。
#[derive(Clone, Copy)]
struct Node {
    displacement: P3,
    /// 比位移早半步的速度。
    velocity: P3,
    acceleration: P3,
    /// 內力加體積黏性力與接觸力。
    internal: P3,
}

impl Model {
    /// explicit 動態分析。`progress` 會不定時收到進度，回傳 `false` 就停止計算。
    pub fn solve_explicit(&self, settings: &Explicit, progress: impl FnMut(Progress) -> bool + Send) -> Result<History> {
        // 每一步只有幾百微秒。整個迴圈都在 rayon 的執行緒裡跑，才不必每一步從外面喚醒它們好幾次。
        rayon::scope(|_| self.march(settings, progress))
    }

    fn march(&self, settings: &Explicit, mut progress: impl FnMut(Progress) -> bool) -> Result<History> {
        let Explicit { density, duration, amplitude, frames } = *settings;
        if [density, duration].iter().any(|v| !(v.is_finite() && *v > 0.0)) {
            return Err(Error::Dynamic);
        }
        if self.fixed.values().any(|&v| v != 0.0) {
            return Err(Error::Prescribed);
        }
        let n = self.mesh.nodes.len();
        if !self.velocity.is_empty() && self.velocity.len() != n {
            return Err(Error::Velocity);
        }
        self.check_nodes(n)?;
        let hexes = self.elements()?;

        let mut mass = vec![0.0; n];
        let mut lumped = Vec::with_capacity(hexes.len());
        for (hex, el) in self.mesh.hexes.iter().zip(&hexes) {
            let m = el.node_volumes(&hex.map(|i| self.mesh.nodes[i])).map(|v| density * v);
            hex.iter().zip(m).for_each(|(&i, m)| mass[i] += m);
            lumped.push(m);
        }
        let limit: Vec<(f64, f64)> = hexes.par_iter().zip(&lumped).map(|(el, m)| self.element_limit(el, m, density)).collect();
        let stable = SAFETY * limit.iter().map(|l| l.0).fold(f64::INFINITY, f64::min);
        let steps = (duration / stable).ceil().max(1.0) as usize;
        let dt = duration / steps as f64;

        let applied = self.load_vector(&hexes);
        let corners = Corners::new(n, &self.mesh.hexes);
        // 不屬於任何元素的節點沒有質量，當成不動。
        let free: Vec<[bool; 3]> = (0..n).map(|i| std::array::from_fn(|d| mass[i] > 0.0 && !self.fixed.contains_key(&(i, d)))).collect();

        let mut nodes = vec![Node { displacement: [0.0; 3], velocity: [0.0; 3], acceleration: [0.0; 3], internal: [0.0; 3] }; n];
        for ((node, v), free) in nodes.iter_mut().zip(&self.velocity).zip(&free) {
            node.velocity = std::array::from_fn(|a| if free[a] { v[a] } else { 0.0 });
        }
        let mut touching = Surfaces::new(self, &hexes)?.map(|s| Touching::new(s, &self.mesh.nodes, &mass, dt));
        let mut forces = vec![([[0.0; 3]; 8], 0.0); hexes.len()];
        let mut out = History { frames: Vec::new(), steps, increment: dt };
        let wanted = frames.clamp(1, steps);
        let (mut work, mut viscous, mut absorbed) = (0.0, 0.0, 0.0);
        // 太頻繁回報會拖慢小模型。
        let mut reported = web_time::Instant::now();

        for step in 0..=steps {
            let load = amplitude.at(step as f64 / steps as f64);
            forces.par_iter_mut().zip(&hexes).zip(&limit).zip(&self.mesh.hexes).with_min_len(512).for_each(|(((f, el), l), hex)| {
                *f = el.force(&self.material, &hex.map(|i| nodes[i].displacement), &hex.map(|i| nodes[i].velocity), l.1);
            });
            // 上一步的速度正好介於兩次接觸力之間。
            let before = touching.as_mut().map(|t| t.update(&self.mesh.nodes, &nodes));
            if let (Some(before), Some(t)) = (before, &touching) {
                absorbed += 0.5 * dt * nodes.iter().zip(before.iter().zip(&t.force)).map(|(n, (a, b))| dot(n.velocity, *a) + dot(n.velocity, *b)).sum::<f64>();
            }
            nodes.par_iter_mut().enumerate().with_min_len(2048).for_each(|(i, node)| {
                node.internal = touching.as_ref().map_or([0.0; 3], |t| t.force[i]);
                for &(e, c) in corners.of(i) {
                    (0..3).for_each(|a| node.internal[a] += forces[e].0[c][a]);
                }
                node.acceleration = std::array::from_fn(|a| {
                    if free[i][a] { (load * applied[i][a] - node.internal[a]) / mass[i] } else { 0.0 }
                });
            });
            viscous += dt * forces.iter().map(|f| f.1).sum::<f64>();

            if step == out.frames.len() * steps / wanted {
                // 速度比位移早半步，補上才在同一時刻；一開始本來就同時。
                let lag = if step == 0 { 0.0 } else { 0.5 * dt };
                let external: Vec<P3> = applied.iter().map(|f| f.map(|c| load * c)).collect();
                let mut frame = self.frame(&hexes, &nodes, &mass, &external, lag);
                frame.time = step as f64 * dt;
                (frame.energy.work, frame.energy.viscous, frame.energy.contact) = (work, viscous, absorbed);
                if let Some(t) = &touching {
                    frame.contact_force = t.force.iter().map(|f| f.map(|c| -c)).collect();
                    frame.contact_pressure = t.surfaces.nodal_pressure(n, &t.marks);
                }
                if !(frame.energy.kinetic + frame.energy.strain).is_finite() {
                    return Err(Error::Diverged);
                }
                out.frames.push(frame);
            }
            if step == 0 || step == steps || reported.elapsed().as_millis() >= 100 {
                reported = web_time::Instant::now();
                if !progress(Progress { step, steps }) {
                    return Err(Error::Stopped);
                }
            }
            if step == steps {
                break;
            }

            // 速度從前半步推到後半步；一開始是靜止的，所以第一次只推半步。
            let kick = if step == 0 { 0.5 * dt } else { dt };
            nodes.par_iter_mut().with_min_len(2048).for_each(|node| {
                for a in 0..3 {
                    node.velocity[a] += kick * node.acceleration[a];
                    node.displacement[a] += dt * node.velocity[a];
                }
            });
            let mean = 0.5 * (load + amplitude.at((step + 1) as f64 / steps as f64));
            work += dt * mean * nodes.iter().zip(&applied).map(|(node, f)| dot(node.velocity, *f)).sum::<f64>();
        }
        Ok(out)
    }

    /// 一個元素的穩定步長上限，以及體積黏性。
    fn element_limit(&self, el: &Hex8, mass: &[f64; 8], density: f64) -> (f64, f64) {
        // 冪次迭代求 M⁻¹K 的最大特徵值。初始向量故意不規則，才會含有每一種振動模式。
        let mut u: [P3; 8] = std::array::from_fn(|i| std::array::from_fn(|a| ((3 * i + a) as f64 * 1.7 + 0.4).sin()));
        let mut square = 0.0;
        for _ in 0..200 {
            let (f, _) = el.force(&self.material, &u, &[[0.0; 3]; 8], 0.0);
            let norm: f64 = u.iter().zip(mass).map(|(u, m)| m * dot(*u, *u)).sum();
            let next = u.iter().zip(&f).map(|(u, f)| dot(*u, *f)).sum::<f64>() / norm;
            let converged = (next - square).abs() <= 1e-5 * next;
            square = next;
            if converged {
                break;
            }
            // 除以特徵值，避免數字越乘越大。
            u = std::array::from_fn(|i| f[i].map(|c| c / (mass[i] * square)));
        }
        let limit = 2.0 / square.sqrt();
        let speed = self.material.wave_speed(density);
        // 相當於元素長度的是 limit × speed。黏性阻尼最多讓最高頻率有 ξ 的阻尼比，步長要跟著縮短。
        let viscosity = BULK_VISCOSITY * density * speed * speed * limit;
        let xi = viscosity / (self.material.bulk() * limit);
        (limit * ((1.0 + xi * xi).sqrt() - xi), viscosity)
    }

    /// 由目前的節點狀態整理結果，時刻與累計的能量由呼叫者填。
    fn frame(&self, hexes: &[Hex8], nodes: &[Node], mass: &[f64], external: &[P3], lag: f64) -> Frame {
        let s = self.recover(hexes, &[], nodes.iter().map(|n| n.displacement).collect(), external);
        let kinetic = nodes.iter().zip(mass).map(|(node, m)| {
            let v: P3 = std::array::from_fn(|a| node.velocity[a] + lag * node.acceleration[a]);
            0.5 * m * dot(v, v)
        }).sum();
        let mut reaction = vec![[0.0; 3]; nodes.len()];
        for &(i, d) in self.fixed.keys() {
            reaction[i][d] = nodes[i].internal[d] - external[i][d];
        }
        Frame {
            time: 0.0,
            displacement: s.displacement,
            reaction,
            nodal_stress: s.nodal_stress,
            stress: s.stress,
            contact_force: Vec::new(),
            contact_pressure: Vec::new(),
            energy: Energy { kinetic, strain: s.strain_energy, hourglass: s.hourglass_energy, ..Default::default() },
        }
    }
}

fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Elastic, ElementType, Load, Mesh};

    /// 2×1×1 的桿，切成兩個元素，左端固定、右端受拉。E = 100，ν = 0，密度 1，所以波速是 10。
    fn bar() -> Model {
        let mesh = Mesh::block([0.0; 3], [2.0, 1.0, 1.0], [2, 1, 1]);
        let mut m = Model::new(mesh, Elastic::new(100.0, 0.0).unwrap(), ElementType::C3D8);
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
        m.loads.push(Load::Pressure { element: 1, face: 3, pressure: -1.0 });
        m
    }

    fn settings() -> Explicit {
        Explicit { density: 1.0, duration: 1.0, amplitude: Amplitude::Instant, frames: 4 }
    }

    #[test]
    fn amplitude_starts_and_ends_smoothly() {
        assert_eq!([0.0, 0.3, 1.0].map(|t| Amplitude::Instant.at(t)), [1.0; 3]);
        let at = |t| Amplitude::Smooth.at(t);
        assert_eq!([0.0, 0.5, 1.0].map(at), [0.0, 0.5, 1.0]);
        assert!(at(1e-3) < 1e-7 && 1.0 - at(1.0 - 1e-3) < 1e-7, "頭尾的變化率是 0");
        assert!((0..100).all(|i| at(f64::from(i) / 100.0) < at(f64::from(i + 1) / 100.0)));
    }

    #[test]
    fn corners_list_every_element_around_a_node() {
        let m = bar();
        let corners = Corners::new(13, &m.mesh.hexes);
        assert_eq!(corners.of(0), [(0, 0)]);
        // 節點 1 是第一個元素的第 1 角、第二個元素的第 0 角。
        assert_eq!(corners.of(1), [(0, 1), (1, 0)]);
        assert!(corners.of(12).is_empty(), "不屬於任何元素");
        assert_eq!((0..13).map(|n| corners.of(n).len()).sum::<usize>(), 16);
    }

    #[test]
    fn solve_explicit_runs_to_the_end() {
        let mut last = None;
        let h = bar().solve_explicit(&settings(), |p| {
            last = Some(p);
            true
        }).unwrap();
        assert_eq!(last, Some(Progress { step: h.steps, steps: h.steps }));
        assert_eq!(h.frames.len(), 5);
        assert!((h.increment * h.steps as f64 - 1.0).abs() < 1e-12);
        // 瞬間受力時會來回振動，最大位移接近靜力 0.02 的兩倍。
        let most = h.frames.iter().map(|f| f.displacement[2][0]).fold(0.0, f64::max);
        assert!(most > 0.02 && most < 0.045, "{most}");
    }

    #[test]
    fn march_checks_settings_and_records_frames() {
        let run = |m: &Model, s: Explicit| m.march(&s, |_| true);
        let h = run(&bar(), settings()).unwrap();
        assert_eq!((h.frames[0].time, h.frames[0].displacement.clone()), (0.0, vec![[0.0; 3]; 12]));
        assert!(h.frames.is_sorted_by(|a, b| a.time < b.time));
        assert_eq!(run(&bar(), Explicit { density: 0.0, ..settings() }).unwrap_err(), Error::Dynamic);
        assert_eq!(run(&bar(), Explicit { duration: f64::NAN, ..settings() }).unwrap_err(), Error::Dynamic);
        let mut moved = bar();
        moved.fixed.insert((2, 0), 0.1);
        assert_eq!(run(&moved, settings()).unwrap_err(), Error::Prescribed);
        assert_eq!(bar().march(&settings(), |_| false).unwrap_err(), Error::Stopped);
    }

    /// ν = 0 的正方體：2/ω = 邊長 / 波速，再依阻尼比 ξ 縮短。
    #[test]
    fn element_limit_of_a_cube() {
        let m = bar();
        let el = &m.elements().unwrap()[0];
        let (limit, viscosity) = m.element_limit(el, &[1.0 / 8.0; 8], 1.0);
        let xi: f64 = 0.06 * 3.0;
        assert!((limit / (0.1 * ((1.0 + xi * xi).sqrt() - xi)) - 1.0).abs() < 1e-3, "{limit}");
        assert!((viscosity / (0.06 * 100.0 * 0.1) - 1.0).abs() < 1e-3, "{viscosity}");
    }

    #[test]
    fn frame_reports_energy_and_reactions() {
        let m = bar();
        let hexes = m.elements().unwrap();
        let nodes: Vec<Node> = m.mesh.nodes.iter().map(|p| Node {
            displacement: [0.01 * p[0], 0.0, 0.0],
            velocity: [0.0, 3.0, 0.0],
            acceleration: [0.0, 0.0, 8.0],
            internal: [5.0, 0.0, 0.0],
        }).collect();
        let f = m.frame(&hexes, &nodes, &[0.5; 12], &[[1.0, 0.0, 0.0]; 12], 0.5);
        // 速度補上半步後是 (0, 3, 4)，每個節點的動能是 ½ × 0.5 × 25。
        assert!((f.energy.kinetic - 12.0 * 6.25).abs() < 1e-12);
        assert!((f.energy.strain - 0.01).abs() < 1e-12);
        assert_eq!((f.reaction[0], f.reaction[2]), ([4.0, 0.0, 0.0], [0.0; 3]));
        assert!(f.nodal_stress.iter().all(|s| (s[0] - 1.0).abs() < 1e-12));
        assert_eq!(f.displacement[2], [0.02, 0.0, 0.0]);
    }

    #[test]
    fn dot_multiplies_and_adds() {
        assert_eq!(dot([1.0, 2.0, 3.0], [4.0, -5.0, 6.0]), 12.0);
    }

    /// 上面的方塊陷進下面的方塊 0.001。
    fn pressed() -> (Model, Vec<Node>) {
        let mut mesh = Mesh::block([0.0; 3], [1.0; 3], [1; 3]);
        let high = Mesh::block([0.0, 0.0, 1.0], [1.0, 1.0, 2.0], [1; 3]);
        mesh.nodes.extend(high.nodes);
        mesh.hexes.push(high.hexes[0].map(|i| i + 8));
        let mut m = Model::new(mesh, Elastic::new(100.0, 0.0).unwrap(), ElementType::C3D8);
        m.contact = Some(crate::Contact { bodies: vec![0, 1], friction: 0.0 });
        let nodes = (0..16).map(|i| Node { displacement: [0.0, 0.0, if i < 8 { 0.0 } else { -0.001 }], velocity: [0.0; 3], acceleration: [0.0; 3], internal: [0.0; 3] }).collect();
        (m, nodes)
    }

    #[test]
    fn touching_new_and_update_push_parts_apart() {
        let (m, mut nodes) = pressed();
        let s = Surfaces::new(&m, &m.elements().unwrap()).unwrap().unwrap();
        let mut t = Touching::new(s, &m.mesh.nodes, &[0.125; 16], 0.01);
        assert!(t.force.iter().flatten().all(|&f| f == 0.0) && t.marks.len() == t.grips.len());
        assert!(t.update(&m.mesh.nodes, &nodes).iter().flatten().all(|&f| f == 0.0), "回傳更新前的力");
        let up: f64 = t.force[8..].iter().map(|f| f[2]).sum();
        let down: f64 = t.force[..8].iter().map(|f| f[2]).sum();
        // `force` 是抵抗的力：上面的方塊要被往上推，所以是負的。
        assert!(up < -0.1 && (up + down).abs() < 1e-12, "{up}");
        assert!(t.marks.iter().any(Option::is_some));
        nodes.iter_mut().for_each(|n| n.displacement = [0.0; 3]);
        let before = t.update(&m.mesh.nodes, &nodes);
        assert!((before[8..].iter().map(|f| f[2]).sum::<f64>() - up).abs() < 1e-12);
        assert!(t.force.iter().flatten().all(|&f| f == 0.0) && t.marks.iter().all(Option::is_none), "分開後要歸零");
    }

    #[test]
    fn march_starts_from_the_given_velocity() {
        let mut m = bar();
        m.loads.clear();
        m.velocity = vec![[0.0, 0.0, 1.0]; 12];
        let h = m.march(&settings(), |_| true).unwrap();
        // 左端固定的 4 個節點不動，其餘 8 個節點的質量是 1.5。
        assert!((h.frames[0].energy.kinetic - 0.75).abs() < 1e-12);
        assert!(h.frames[1].displacement[2][2] > 0.0);
        m.velocity.pop();
        assert_eq!(m.march(&settings(), |_| true).unwrap_err(), Error::Velocity);
    }
}
