//! 非線性靜力分析：把載重分成很多小段，一段一段往上加，每一段用 Newton 迭代找到平衡。
//!
//! 一次迭代：由目前的位移算內力，和外力比較，用切線剛度解出要再移動多少，直到差距夠小。
//! 收斂不了時把這一段縮短再試（和 Abaqus 的 automatic incrementation 做法類似）；
//! 縮到很小還是不行，就停在最後一個平衡的狀態，通常表示零件已經撐不住或開始挫曲。

use crate::{Error, HEX_FACES, Load, Model, P3, Result, Voigt, finite::{Evaluated, Memory}, hex8::{Hex8, Stiffness}, plastic::Hardening, symmetric::Symmetric, system::trustworthy};
use faer::{Mat, sparse::{Argsort, Pair, SparseColMat, SymbolicSparseColMat}};
use rayon::prelude::*;

/// 一段最多迭代幾次。
const ITERATIONS: usize = 16;
/// 不平衡的力相對於外力與反力，小於這個比例就算平衡。
const TOLERANCE: f64 = 1e-5;
/// 每段最多縮短到原來的幾分之一。
const SHORTEST: f64 = 1e-3;
/// 一段之內增加的塑性應變，最多是剛降伏時應變的幾倍（和 Abaqus 相同）。
/// 整個截面都降伏後，再多一點載重就會算出大得離譜的變形，靠這個上限擋下來。
const LARGEST_FLOW: f64 = 50.0;
/// 剛度矩陣下三角的項數。
const LOWER: usize = 24 * 25 / 2;

/// 非線性分析的設定。
#[derive(Clone, Debug, PartialEq)]
pub struct Nonlinear {
    /// 沒有時材料永遠是彈性。
    pub hardening: Option<Hardening>,
    /// 考慮大位移、大轉動與大應變。壓力會跟著表面轉向，其他載重的方向與大小不變。
    pub large: bool,
    /// 載重平均分成幾段，每一段記錄一次結果。難收斂時程式會自動再細分。
    pub increments: usize,
}

/// 能量收支。外力作的功應該等於其他各項的和。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Balance {
    pub work: f64,
    /// 可以恢復的彈性應變能，不含沙漏能量。
    pub elastic: f64,
    /// 塑性變形消耗、不能恢復的能量。
    pub plastic: f64,
    pub hourglass: f64,
}

/// 加到某個載重時的結果。
#[derive(Clone, Debug)]
pub struct Increment {
    /// 載重的比例，1 是全部。
    pub load: f64,
    pub displacement: Vec<P3>,
    /// 有拘束的節點才有非零反力。
    pub reaction: Vec<P3>,
    /// 真實應力，外插到節點後，相鄰元素取平均。
    pub nodal_stress: Vec<Voigt>,
    /// 等效塑性應變，做法和應力相同。
    pub nodal_plastic: Vec<f64>,
    /// 每個元素各積分點的真實應力。
    pub stress: Vec<Vec<Voigt>>,
    /// 每個元素各積分點的等效塑性應變。
    pub plastic: Vec<Vec<f64>>,
    pub energy: Balance,
}

/// 載重加到哪裡、為什麼停下來。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// 全部加完。
    Complete,
    /// 再加一點點就找不到平衡，通常是整個截面都降伏，撐不住了。
    Stuck,
    /// 再加一點點，平衡就不穩定，也就是挫曲。
    Unstable,
}

#[derive(Clone, Debug)]
pub struct Path {
    /// 依載重排列，第一個是還沒加載。沒算完時，最後一個是最後達到平衡的狀態。
    pub increments: Vec<Increment>,
    pub end: End,
    /// 總共解了幾次方程式。
    pub iterations: usize,
}

/// 目前的進度。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Trial {
    /// 已經算完的載重比例。
    pub done: f64,
    /// 正在算的載重比例。
    pub target: f64,
    /// 第幾次迭代，從 1 開始。
    pub iteration: usize,
}

/// 已經平衡的狀態。
#[derive(Clone)]
struct State {
    load: f64,
    displacement: Vec<P3>,
    memory: Vec<Vec<Memory>>,
    internal: Vec<P3>,
    /// 目前的外力。
    external: Vec<P3>,
    stress: Vec<Vec<Voigt>>,
    energy: Balance,
}

/// 整個模型在某個位移下的反應。
struct Assembled {
    elements: Vec<Evaluated>,
    internal: Vec<P3>,
    external: Vec<P3>,
    values: Vec<f64>,
    /// 還沒加上的指定位移所造成的內力。
    pull: Vec<P3>,
}

/// 固定不變的部分：未知數編號、稀疏矩陣的形狀、方向不變的載重。
struct Problem<'a> {
    model: &'a Model,
    settings: &'a Nonlinear,
    hexes: Vec<Hex8>,
    unknown: Vec<P3Index>,
    count: usize,
    pattern: SymbolicSparseColMat<usize>,
    order: Argsort<usize>,
    solver: Symmetric,
    /// 全部載重中，方向與大小不變的部分。
    dead: Vec<P3>,
    /// 每個元素上會跟著表面轉向的 (面, 壓力)。
    follower: Vec<Vec<(usize, f64)>>,
}

type P3Index = [usize; 3];

enum Attempt {
    Balanced(Box<State>, usize),
    /// 沒有收斂。
    Failed,
    /// 找到的平衡不穩定。
    Unstable,
}

impl Model {
    /// 非線性靜力分析。`progress` 每次迭代都會收到進度，回傳 `false` 就停止計算。
    ///
    /// 載重加不完時仍回傳 `Ok`，原因在 `end`。
    pub fn solve_nonlinear(&self, settings: &Nonlinear, mut progress: impl FnMut(Trial) -> bool) -> Result<Path> {
        let problem = Problem::new(self, settings)?;
        let n = self.mesh.nodes.len();
        let mut now = State {
            load: 0.0,
            displacement: vec![[0.0; 3]; n],
            memory: problem.hexes.iter().map(Hex8::fresh_memory).collect(),
            internal: vec![[0.0; 3]; n],
            external: vec![[0.0; 3]; n],
            stress: problem.hexes.iter().map(|el| vec![[0.0; 6]; el.fresh_memory().len()]).collect(),
            energy: Balance::default(),
        };
        let mut out = Path { increments: vec![problem.record(&now)], end: End::Complete, iterations: 0 };
        let parts = settings.increments.max(1);
        let longest = 1.0 / parts as f64;
        let mut step = longest;
        // 上一段的位移增量與載重增量，用來預測下一段。
        let mut last: Option<(Vec<P3>, f64)> = None;
        let mut goal = 1;
        while goal <= parts {
            let end = goal as f64 / parts as f64;
            // 剩下一點點時一次加完，不要留下極小的一段。
            let target = if now.load + 1.01 * step >= end { end } else { now.load + step };
            let guess = last.as_ref().map(|(u, load)| (u, (target - now.load) / load));
            match problem.attempt(&now, target, guess, &mut out.iterations, &mut progress)? {
                Attempt::Balanced(next, iterations) => {
                    let moved = next.displacement.iter().zip(&now.displacement).map(|(a, b)| sub(*a, *b)).collect();
                    last = Some((moved, target - now.load));
                    now = *next;
                    if iterations <= 8 {
                        step = (1.5 * step).min(longest);
                    }
                    if target == end {
                        out.increments.push(problem.record(&now));
                        goal += 1;
                    }
                }
                failed @ (Attempt::Failed | Attempt::Unstable) => {
                    step = 0.25 * (target - now.load);
                    if step < SHORTEST * longest {
                        if now.load == 0.0 {
                            return Err(Error::NoProgress);
                        }
                        if out.increments.last().is_some_and(|i| i.load < now.load) {
                            out.increments.push(problem.record(&now));
                        }
                        out.end = if matches!(failed, Attempt::Unstable) { End::Unstable } else { End::Stuck };
                        break;
                    }
                }
            }
        }
        Ok(out)
    }
}

impl<'a> Problem<'a> {
    fn new(model: &'a Model, settings: &'a Nonlinear) -> Result<Self> {
        let n = model.mesh.nodes.len();
        model.check_nodes(n)?;
        let hexes = model.elements()?;
        let (unknown, count) = model.unknowns();
        // 有拘束的項不必解，位置隨便放在 (0, 0)，數值填 0，每個元素的項數才會一樣多。
        let pairs: Vec<Pair<usize, usize>> = model.mesh.hexes.iter().flat_map(|hex| {
            let id = hex.map(|i| unknown[i]);
            lower().map(move |(r, c)| {
                let (a, b) = (id[r / 3][r % 3], id[c / 3][c % 3]);
                if a == usize::MAX || b == usize::MAX { Pair::new(0, 0) } else { Pair::new(a.max(b), a.min(b)) }
            })
        }).collect();
        // 全部都固定時也留一個未知數，後面才不必另外處理。
        let size = count.max(1);
        let (pattern, order) = SymbolicSparseColMat::try_new_from_indices(size, size, &pairs).map_err(|_| Error::Singular)?;
        drop(pairs);
        let solver = Symmetric::new(&pattern)?;

        let mut follower = vec![Vec::new(); hexes.len()];
        let mut fixed = model.clone();
        if settings.large {
            fixed.loads.retain(|load| match *load {
                Load::Pressure { element, face, pressure } => {
                    follower[element].push((face, pressure));
                    false
                }
                _ => true,
            });
        }
        let dead = fixed.load_vector(&hexes);
        Ok(Self { model, settings, hexes, unknown, count, pattern, order, solver, dead, follower })
    }

    /// 從平衡狀態 `from` 把載重加到 `load`。
    fn attempt(
        &self,
        from: &State,
        load: f64,
        guess: Option<(&Vec<P3>, f64)>,
        total: &mut usize,
        progress: &mut impl FnMut(Trial) -> bool,
    ) -> Result<Attempt> {
        let mut u = from.displacement.clone();
        if let Some((moved, ratio)) = guess {
            u.iter_mut().zip(moved).for_each(|(u, m)| (0..3).for_each(|a| u[a] += ratio * m[a]));
        }
        let mut smallest = f64::INFINITY;
        let mut worse = 0;
        for iteration in 1..=ITERATIONS {
            if !progress(Trial { done: from.load, target: load, iteration }) {
                return Err(Error::Stopped);
            }
            let mut gap = vec![[0.0; 3]; u.len()];
            let mut missing = 0.0f64;
            for (&(i, d), &v) in &self.model.fixed {
                gap[i][d] = load * v - u[i][d];
                missing = missing.max((gap[i][d] / if v == 0.0 { 1.0 } else { v }).abs());
            }
            let Some(all) = self.assemble(&u, &gap, load, &from.memory) else { return Ok(Attempt::Failed) };

            let mut rhs = Mat::<f64>::zeros(self.count.max(1), 1);
            let (mut left, mut external, mut reaction) = (0.0, 0.0, 0.0);
            for (i, id) in self.unknown.iter().enumerate() {
                for a in 0..3 {
                    let r = all.external[i][a] - all.internal[i][a];
                    if id[a] == usize::MAX {
                        reaction += r * r;
                    } else {
                        left += r * r;
                        external += all.external[i][a].powi(2);
                        rhs[(id[a], 0)] = r - all.pull[i][a];
                    }
                }
            }
            let left = f64::sqrt(left);
            if !left.is_finite() {
                return Ok(Attempt::Failed);
            }
            if missing <= 1e-12 && left <= TOLERANCE * f64::max(external, reaction).sqrt() {
                if self.flow(from, &all) > LARGEST_FLOW {
                    return Ok(Attempt::Failed);
                }
                // 平衡不代表穩定：剛好站直的柱子超過挫曲載重仍然平衡，但一碰就倒。
                if self.settings.large && !self.solver.solve_positive(&self.matrix(&all.values)?, &mut rhs) {
                    return Ok(Attempt::Unstable);
                }
                return Ok(Attempt::Balanced(Box::new(self.accept(from, load, u, all)), iteration));
            }
            // 剛開始幾次忽大忽小很正常，之後還變差就不必再試。
            worse += usize::from(iteration > 4 && left > smallest);
            if worse >= 3 || iteration == ITERATIONS {
                break;
            }
            smallest = smallest.min(left);

            *total += 1;
            let k = self.matrix(&all.values)?;
            let mut x = rhs.clone();
            let positive = self.solver.solve_positive(&k, &mut x);
            // 還沒加載就解不出來，是拘束不足。
            if from.load == 0.0 && iteration == 1 && !(positive && trustworthy(&k, &x, &rhs)) {
                return Err(Error::Singular);
            }
            if !positive {
                // 細長零件大變形時，迭代途中的剛度常常暫時不正定，但仍然能往平衡點走。
                if !self.settings.large {
                    return Ok(Attempt::Failed);
                }
                x = rhs;
                self.solver.solve_any(&k, &mut x);
            }
            for (i, id) in self.unknown.iter().enumerate() {
                for a in 0..3 {
                    u[i][a] += if id[a] == usize::MAX { gap[i][a] } else { x[(id[a], 0)] };
                }
            }
        }
        Ok(Attempt::Failed)
    }

    /// 內力、外力與切線剛度。變形大到有元素翻面時沒有答案。
    fn assemble(&self, u: &[P3], gap: &[P3], load: f64, memory: &[Vec<Memory>]) -> Option<Assembled> {
        let mesh = &self.model.mesh;
        let mut values = vec![0.0; LOWER * self.hexes.len()];
        let elements: Vec<(Evaluated, [P3; 8], [P3; 8])> = values.par_chunks_mut(LOWER).enumerate().map(|(e, values)| {
            let hex = &mesh.hexes[e];
            let local = hex.map(|i| u[i]);
            let mut el = self.hexes[e].evaluate(&self.model.material, self.settings.hardening.as_ref(), self.settings.large, &local, &memory[e])?;
            let mut push = [[0.0; 3]; 8];
            for &(face, pressure) in &self.follower[e] {
                let x = std::array::from_fn(|c| std::array::from_fn(|a| mesh.nodes[hex[c]][a] + local[c][a]));
                add_pressure(&x, face, load * pressure, &mut push, &mut el.tangent);
            }
            let id = hex.map(|i| self.unknown[i]);
            for (v, (r, c)) in values.iter_mut().zip(lower()) {
                if id[r / 3][r % 3] != usize::MAX && id[c / 3][c % 3] != usize::MAX {
                    *v = el.tangent[r][c];
                }
            }
            let mut pull = [[0.0; 3]; 8];
            let gap = hex.map(|i| gap[i]);
            if gap.iter().flatten().any(|&g| g != 0.0) {
                for r in 0..24 {
                    pull[r / 3][r % 3] = (0..24).map(|c| el.tangent[r][c] * gap[c / 3][c % 3]).sum();
                }
            }
            Some((el, push, pull))
        }).collect::<Option<_>>()?;

        let mut external: Vec<P3> = self.dead.iter().map(|f| f.map(|c| load * c)).collect();
        let (mut internal, mut pull) = (vec![[0.0; 3]; u.len()], vec![[0.0; 3]; u.len()]);
        for (hex, (el, f, p)) in mesh.hexes.iter().zip(&elements) {
            for (c, &i) in hex.iter().enumerate() {
                for a in 0..3 {
                    internal[i][a] += el.force[c][a];
                    external[i][a] += f[c][a];
                    pull[i][a] += p[c][a];
                }
            }
        }
        Some(Assembled { elements: elements.into_iter().map(|e| e.0).collect(), internal, external, values, pull })
    }

    /// 這一段增加的塑性應變，以剛降伏時的應變為單位，取最大的積分點。
    fn flow(&self, from: &State, all: &Assembled) -> f64 {
        let Some(h) = &self.settings.hardening else { return 0.0 };
        let first = h.at(0.0).0 / (3.0 * self.model.material.shear());
        from.memory.iter().zip(&all.elements).flat_map(|(old, new)| old.iter().zip(&new.memory))
            .map(|(old, new)| (new.equivalent - old.equivalent) / first).fold(0.0, f64::max)
    }

    fn matrix(&self, values: &[f64]) -> Result<SparseColMat<usize, f64>> {
        SparseColMat::new_from_argsort(self.pattern.clone(), &self.order, values).map_err(|_| Error::Singular)
    }

    /// 平衡了，把結果變成新的狀態。
    fn accept(&self, from: &State, load: f64, displacement: Vec<P3>, all: Assembled) -> State {
        let mut energy = Balance { work: from.energy.work, plastic: from.energy.plastic, ..Default::default() };
        // 在有拘束的節點，內力就是載重加上反力，所以用內力算的功也包含指定位移作的功。
        for ((a, b), (v, u)) in from.internal.iter().zip(&all.internal).zip(displacement.iter().zip(&from.displacement)) {
            energy.work += (0..3).map(|d| 0.5 * (a[d] + b[d]) * (v[d] - u[d])).sum::<f64>();
        }
        let mut state = State {
            load,
            displacement,
            memory: Vec::with_capacity(all.elements.len()),
            internal: all.internal,
            external: all.external,
            stress: Vec::with_capacity(all.elements.len()),
            energy,
        };
        for el in all.elements {
            state.energy.elastic += el.elastic;
            state.energy.hourglass += el.hourglass;
            state.energy.plastic += el.dissipated;
            state.memory.push(el.memory);
            state.stress.push(el.stress);
        }
        state
    }

    fn record(&self, s: &State) -> Increment {
        let n = s.displacement.len();
        let (mut nodal_stress, mut nodal_plastic, mut shared) = (vec![[0.0; 6]; n], vec![0.0; n], vec![0u32; n]);
        for (((hex, el), stress), memory) in self.model.mesh.hexes.iter().zip(&self.hexes).zip(&s.stress).zip(&s.memory) {
            let strain: Vec<Voigt> = memory.iter().map(|m| [m.equivalent, 0.0, 0.0, 0.0, 0.0, 0.0]).collect();
            for ((&i, v), p) in hex.iter().zip(el.to_nodes(stress)).zip(el.to_nodes(&strain)) {
                (0..6).for_each(|r| nodal_stress[i][r] += v[r]);
                // 外插可能變成負的，但塑性應變只會增加，不會是負的。
                nodal_plastic[i] += p[0].max(0.0);
                shared[i] += 1;
            }
        }
        for ((v, p), &c) in nodal_stress.iter_mut().zip(&mut nodal_plastic).zip(&shared) {
            let c = f64::from(c.max(1));
            v.iter_mut().for_each(|v| *v /= c);
            *p /= c;
        }
        let mut reaction = vec![[0.0; 3]; n];
        for &(i, d) in self.model.fixed.keys() {
            reaction[i][d] = s.internal[i][d] - s.external[i][d];
        }
        Increment {
            load: s.load,
            displacement: s.displacement.clone(),
            reaction,
            nodal_stress,
            nodal_plastic,
            stress: s.stress.clone(),
            plastic: s.memory.iter().map(|m| m.iter().map(|m| m.equivalent).collect()).collect(),
            energy: s.energy,
        }
    }
}

/// 下三角各項的 (列, 行)。
fn lower() -> impl Iterator<Item = (usize, usize)> {
    (0..24).flat_map(|r| (0..=r).map(move |c| (r, c)))
}

/// 面上的壓力在目前形狀下的節點力，並從切線剛度扣掉它隨形狀的變化。
/// 這個變化本來不對稱，只取對稱部分；結果不受影響，只是迭代稍微多幾次。
fn add_pressure(x: &[P3; 8], face: usize, pressure: f64, force: &mut [P3; 8], tangent: &mut Stiffness) {
    const S: [[f64; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
    let corner = HEX_FACES[face];
    for g in S.map(|s| s.map(|c| c / 3f64.sqrt())) {
        let n = S.map(|s| (1.0 + g[0] * s[0]) * (1.0 + g[1] * s[1]) / 4.0);
        let d = S.map(|s| [s[0] * (1.0 + g[1] * s[1]) / 4.0, s[1] * (1.0 + g[0] * s[0]) / 4.0]);
        let [t1, t2]: [P3; 2] = std::array::from_fn(|k| std::array::from_fn(|a| (0..4).map(|i| d[i][k] * x[corner[i]][a]).sum()));
        let area = [t1[1] * t2[2] - t1[2] * t2[1], t1[2] * t2[0] - t1[0] * t2[2], t1[0] * t2[1] - t1[1] * t2[0]];
        for i in 0..4 {
            (0..3).for_each(|a| force[corner[i]][a] -= pressure * n[i] * area[a]);
            for j in 0..4 {
                // 面積向量對節點 j 位移的微分是反對稱矩陣，用一個向量表示。
                let v: P3 = std::array::from_fn(|k| d[j][0] * t2[k] - d[j][1] * t1[k]);
                for (a, b, k, sign) in [(0, 1, 2, 1.0), (1, 2, 0, 1.0), (2, 0, 1, 1.0), (1, 0, 2, -1.0), (2, 1, 0, -1.0), (0, 2, 1, -1.0)] {
                    let half = 0.5 * pressure * n[i] * sign * v[k];
                    let (row, column) = (3 * corner[i] + a, 3 * corner[j] + b);
                    tangent[row][column] += half;
                    tangent[column][row] += half;
                }
            }
        }
    }
}

fn sub(a: P3, b: P3) -> P3 {
    std::array::from_fn(|i| a[i] - b[i])
}
