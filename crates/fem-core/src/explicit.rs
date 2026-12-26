//! explicit 動態分析：用中央差分法把 M a + f_內力(u) = f_外力 一小步一小步往前推。
//!
//! 每一步只需要：由位移算各元素的內力，加總到節點，除以節點質量得到加速度，再更新速度與位移。
//! 質量集中在節點上（對角矩陣），所以不必解方程式。代價是時間步長有上限：
//! 一步之內，波不能跑超過一個元素，否則計算會發散。
//!
//! 每個元素的步長上限是 2/ω，ω 是單獨一個元素的最高自然頻率；整個模型的最高頻率不會超過
//! 各元素中最大的 ω，所以取最小的上限一定安全。邊長 h 的正方體在 ν = 0 時，2/ω 正好是 h / 波速。

use crate::{Error, Model, P3, Result, Voigt, hex8::Hex8};
use rayon::prelude::*;

/// 線性體積黏性係數，和 Abaqus/Explicit 的預設值相同。只用來壓制元素尺度的高頻振盪。
const BULK_VISCOSITY: f64 = 0.06;
/// 元素頻率是用迭代求的，會略微偏低，所以步長再打折。
const SAFETY: f64 = 0.9;

/// 載重大小隨時間的變化。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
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

/// 動態分析的設定。模型從靜止開始。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Explicit {
    pub density: f64,
    /// 要模擬多長的時間。
    pub duration: f64,
    pub amplitude: Amplitude,
    /// 除了開始的時刻以外，要記錄幾個等間隔的時刻。總步數較少時，每一步都記錄。
    pub frames: usize,
}

/// 能量收支。外力作的功應該等於其他各項的和。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Energy {
    pub kinetic: f64,
    /// 應變能，包含沙漏能量。
    pub strain: f64,
    pub hourglass: f64,
    /// 到目前為止體積黏性消耗的能量。
    pub viscous: f64,
    /// 到目前為止外力作的功。
    pub work: f64,
}

/// 某一時刻的結果。
#[derive(Clone, Debug)]
pub struct Frame {
    pub time: f64,
    pub displacement: Vec<P3>,
    /// 有拘束的節點才有非零反力。
    pub reaction: Vec<P3>,
    pub nodal_stress: Vec<Voigt>,
    /// 每個元素各積分點的應力，不含體積黏性。
    pub stress: Vec<Vec<Voigt>>,
    pub energy: Energy,
}

#[derive(Clone, Debug)]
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

/// 節點目前的運動狀態。
#[derive(Clone, Copy)]
struct Node {
    displacement: P3,
    /// 比位移早半步的速度。
    velocity: P3,
    acceleration: P3,
    /// 內力加體積黏性力。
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
        let mut forces = vec![([[0.0; 3]; 8], 0.0); hexes.len()];
        let mut out = History { frames: Vec::new(), steps, increment: dt };
        let wanted = frames.clamp(1, steps);
        let (mut work, mut viscous) = (0.0, 0.0);
        // 太頻繁回報會拖慢小模型。
        let mut reported = std::time::Instant::now();

        for step in 0..=steps {
            let load = amplitude.at(step as f64 / steps as f64);
            forces.par_iter_mut().zip(&hexes).zip(&limit).zip(&self.mesh.hexes).with_min_len(512).for_each(|(((f, el), l), hex)| {
                *f = el.force(&self.material, &hex.map(|i| nodes[i].displacement), &hex.map(|i| nodes[i].velocity), l.1);
            });
            nodes.par_iter_mut().enumerate().with_min_len(2048).for_each(|(i, node)| {
                node.internal = [0.0; 3];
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
                (frame.energy.work, frame.energy.viscous) = (work, viscous);
                if !(frame.energy.kinetic + frame.energy.strain).is_finite() {
                    return Err(Error::Diverged);
                }
                out.frames.push(frame);
            }
            if step == 0 || step == steps || reported.elapsed().as_millis() >= 100 {
                reported = std::time::Instant::now();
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
        let s = self.recover(hexes, nodes.iter().map(|n| n.displacement).collect(), external);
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
            energy: Energy { kinetic, strain: s.strain_energy, hourglass: s.hourglass_energy, ..Default::default() },
        }
    }
}

fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
