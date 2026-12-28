//! 非線性靜力分析：把載重分成很多小段，一段一段往上加，每一段用 Newton 迭代找到平衡。
//!
//! 一次迭代：由目前的位移算內力，和外力比較，用切線剛度解出要再移動多少，直到差距夠小。
//! 收斂不了時把這一段縮短再試（和 Abaqus 的 automatic incrementation 做法類似）；
//! 縮到很小還是不行，就停在最後一個平衡的狀態，通常表示零件已經撐不住或開始挫曲。

use crate::{Error, HEX_FACES, Load, Model, P3, Result, Voigt, contact::{Block, Grip, Mark, Motion, Response, Surfaces}, finite::{Evaluated, Memory}, hex8::{Hex8, Stiffness}, plastic::Hardening, symmetric::Symmetric, system::trustworthy};
use faer::{Mat, sparse::{Argsort, Pair, SparseColMat, SymbolicSparseColMat}};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

/// 一段最多迭代幾次。
const ITERATIONS: usize = 16;
/// 接觸的位置還在變時，不算在 `ITERATIONS` 內，但連同這些最多迭代幾次。
const SETTLING: usize = 40;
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
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Nonlinear {
    /// 沒有時材料永遠是彈性。
    pub hardening: Option<Hardening>,
    /// 考慮大位移、大轉動與大應變。壓力會跟著表面轉向，其他載重的方向與大小不變。
    pub large: bool,
    /// 載重平均分成幾段，每一段記錄一次結果。難收斂時程式會自動再細分。
    pub increments: usize,
    /// 全部加完後再慢慢放開，看剩下多少變形。同樣分成 `increments` 段。
    pub release: bool,
}

/// 能量收支。外力作的功應該等於其他各項的和。
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Balance {
    pub work: f64,
    /// 可以恢復的彈性應變能，不含沙漏能量。
    pub elastic: f64,
    /// 塑性變形消耗、不能恢復的能量。
    pub plastic: f64,
    pub hourglass: f64,
    /// 接觸面吸收的能量：滑動摩擦消耗的，加上極小的穿透所儲存的。
    pub contact: f64,
}

/// 加到（或放開到）某個載重時的結果。
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Increment {
    /// 載重的比例，1 是全部。
    pub load: f64,
    /// 加載時和 `load` 相同，放開時由 1 增加到 2（和 Abaqus 每個 step 長度是 1 時的總時間相同）。
    pub time: f64,
    pub displacement: Vec<P3>,
    /// 有拘束的節點才有非零反力。正在放手的節點，是手還沒放掉的力。
    pub reaction: Vec<P3>,
    /// 真實應力，外插到節點後，相鄰元素取平均。
    pub nodal_stress: Vec<Voigt>,
    /// 等效塑性應變，做法和應力相同。
    pub nodal_plastic: Vec<f64>,
    /// 每個元素各積分點的真實應力。
    pub stress: Vec<Vec<Voigt>>,
    /// 每個元素各積分點的等效塑性應變。
    pub plastic: Vec<Vec<f64>>,
    /// 其他零件推節點的力，包含摩擦力。沒有接觸時是空的。
    pub contact_force: Vec<P3>,
    /// 節點上的接觸壓力。沒有接觸時是空的。
    pub contact_pressure: Vec<f64>,
    pub energy: Balance,
}

/// 載重加到哪裡、為什麼停下來。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum End {
    /// 全部加完。
    Complete,
    /// 再加一點點就找不到平衡，通常是整個截面都降伏，撐不住了。
    Stuck,
    /// 再加一點點，平衡就不穩定，也就是挫曲。
    Unstable,
    /// 放手之後零件撐不住自己，會移動或彈開。這時只有加載的結果。
    Loose,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Path {
    /// 依時間排列，第一個是還沒加載。沒算完時，最後一個是最後達到平衡的狀態。
    pub increments: Vec<Increment>,
    pub end: End,
    /// 總共解了幾次方程式。
    pub iterations: usize,
}

/// 目前的進度。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Trial {
    /// 已經算完的載重比例。比 `target` 大表示正在放開。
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
    grips: Vec<Grip>,
    marks: Vec<Option<Mark>>,
    /// `internal` 裡接觸力的部分。
    contact: Vec<P3>,
    energy: Balance,
}

/// 整個模型在某個位移下的反應。
struct Assembled {
    elements: Vec<Evaluated>,
    internal: Vec<P3>,
    external: Vec<P3>,
    /// 每個元素、每一組接觸面的剛度，依 `Layout` 的順序。
    values: Vec<f64>,
    contact: Option<Response>,
    /// 還沒加上的指定位移所造成的內力。
    pull: Vec<P3>,
}

/// 稀疏矩陣的形狀。接觸的位置改變時要重新安排。
struct Layout {
    pattern: SymbolicSparseColMat<usize>,
    order: Argsort<usize>,
    solver: Symmetric,
    /// 除了元素以外，還有哪些節點因為接觸而連在一起。
    links: Vec<[usize; 8]>,
}

/// 固定不變的部分：未知數編號、方向不變的載重；還有目前的矩陣形狀。
struct Problem<'a> {
    model: &'a Model,
    settings: &'a Nonlinear,
    hexes: Vec<Hex8>,
    unknown: Vec<P3Index>,
    count: usize,
    layout: Layout,
    surfaces: Option<Surfaces>,
    /// 全部載重中，方向與大小不變的部分。
    dead: Vec<P3>,
    /// 每個元素上會跟著表面轉向的 (面, 壓力)。
    follower: Vec<Vec<(usize, f64)>>,
    /// 正在放開時才有。
    release: Option<Release>,
}

/// 放開的過程。
struct Release {
    /// 放手的 (節點, 方向)，以及放手前的反力。這些力隨載重一起減到 0，已經算在 `dead` 裡。
    grip: Vec<((usize, usize), f64)>,
    /// 放開前的力有多大。完全放開後外力與反力都是 0，不平衡的力要和它比較。
    peak: f64,
}

type P3Index = [usize; 3];

enum Attempt {
    Balanced(Box<State>, usize),
    /// 沒有收斂。
    Failed,
    /// 找到的平衡不穩定。
    Unstable,
    /// 放手之後沒有足夠的支撐。
    Loose,
}

impl Model {
    /// 非線性靜力分析。`progress` 每次迭代都會收到進度，回傳 `false` 就停止計算。
    ///
    /// 載重加不完或放不開時仍回傳 `Ok`，原因在 `end`。
    pub fn solve_nonlinear(&self, settings: &Nonlinear, mut progress: impl FnMut(Trial) -> bool) -> Result<Path> {
        let mut problem = Problem::new(self, settings)?;
        let mut now = problem.rest();
        let mut out = Path { increments: vec![problem.record(&now)], end: End::Complete, iterations: 0 };
        problem.follow(&mut now, &mut out, &mut progress)?;
        if settings.release && out.end == End::Complete {
            let mut freed = self.clone();
            freed.fixed.retain(|k, _| !self.let_go.contains(k));
            Problem::releasing(&freed, settings, self, &now)?.follow(&mut now, &mut out, &mut progress)?;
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
        let layout = Layout::new(&unknown, count, &model.mesh.hexes, Vec::new())?;
        let surfaces = Surfaces::new(model, &hexes)?;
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
        Ok(Self { model, settings, hexes, unknown, count, layout, surfaces, dead, follower, release: None })
    }

    /// 從全部加完的狀態 `from` 開始放開。`model` 是 `held` 去掉要放手的拘束。
    fn releasing(model: &'a Model, settings: &'a Nonlinear, held: &Model, from: &State) -> Result<Self> {
        let mut out = Self::new(model, settings)?;
        let reaction = |&(i, d): &(usize, usize)| from.internal[i][d] - from.external[i][d];
        let grip: Vec<_> = held.fixed.keys().filter(|k| held.let_go.contains(k)).map(|k| (*k, reaction(k))).collect();
        for &((i, d), force) in &grip {
            out.dead[i][d] += force;
        }
        let external: f64 = from.external.iter().flatten().map(|f| f * f).sum();
        let peak = held.fixed.keys().map(|k| reaction(k).powi(2)).sum::<f64>().max(external).sqrt();
        out.release = Some(Release { grip, peak });
        Ok(out)
    }

    /// 還沒受力的狀態。
    fn rest(&self) -> State {
        let n = self.model.mesh.nodes.len();
        let memory: Vec<_> = self.hexes.iter().map(Hex8::fresh_memory).collect();
        State {
            load: 0.0,
            displacement: vec![[0.0; 3]; n],
            internal: vec![[0.0; 3]; n],
            external: vec![[0.0; 3]; n],
            stress: memory.iter().map(|m| vec![[0.0; 6]; m.len()]).collect(),
            memory,
            grips: self.surfaces.as_ref().map(Surfaces::fresh_grips).unwrap_or_default(),
            marks: Vec::new(),
            contact: vec![[0.0; 3]; n],
            energy: Balance::default(),
        }
    }

    /// 從 `now` 把載重一段一段加完；正在放開時是減到 0。每一段的結果放進 `out`。
    fn follow(&mut self, now: &mut State, out: &mut Path, progress: &mut impl FnMut(Trial) -> bool) -> Result<()> {
        let release = self.release.is_some();
        let load = |done: f64| if release { 1.0 - done } else { done };
        let parts = self.settings.increments.max(1);
        let longest = 1.0 / parts as f64;
        let mut step = longest;
        // 完成的比例。
        let mut done = 0.0;
        // 上一段的位移增量與長度，用來預測下一段。
        let mut last: Option<(Vec<P3>, f64)> = None;
        let mut goal = 1;
        while goal <= parts {
            let end = goal as f64 / parts as f64;
            // 剩下一點點時一次加完，不要留下極小的一段。
            let target = if done + 1.01 * step >= end { end } else { done + step };
            let guess = last.as_ref().map(|(u, length)| (u, (target - done) / length));
            match self.attempt(now, load(target), guess, &mut out.iterations, progress)? {
                Attempt::Balanced(next, iterations) => {
                    let moved = next.displacement.iter().zip(&now.displacement).map(|(a, b)| sub(*a, *b)).collect();
                    last = Some((moved, target - done));
                    *now = *next;
                    done = target;
                    if iterations <= 8 {
                        step = (1.5 * step).min(longest);
                    }
                    if target == end {
                        out.increments.push(self.record(now));
                        goal += 1;
                    }
                }
                Attempt::Loose => {
                    out.end = End::Loose;
                    break;
                }
                failed @ (Attempt::Failed | Attempt::Unstable) => {
                    step = 0.25 * (target - done);
                    if step < SHORTEST * longest {
                        if now.load == 0.0 {
                            return Err(if self.surfaces.as_ref().is_some_and(Surfaces::floating) { Error::Loose } else { Error::NoProgress });
                        }
                        if done > (goal - 1) as f64 / parts as f64 {
                            out.increments.push(self.record(now));
                        }
                        out.end = if matches!(failed, Attempt::Unstable) { End::Unstable } else { End::Stuck };
                        break;
                    }
                }
            }
        }
        Ok(())
    }

    /// 從平衡狀態 `from` 把載重加到（或減到）`load`。
    fn attempt(
        &mut self,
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
        let peak = self.release.as_ref().map_or(0.0, |r| r.peak);
        // 剛放手，還沒有任何變形。
        let letting_go = self.release.as_ref().is_some_and(|r| !r.grip.is_empty()) && from.load == 1.0 && guess.is_none();
        let mut smallest = f64::INFINITY;
        let mut worse = 0;
        let mut marks: Option<Vec<Option<Mark>>> = None;
        // 接觸的位置固定下來之後，迭代了幾次。
        let mut settled = 0;
        let mut moved = vec![[0.0; 3]; u.len()];
        for iteration in 1..=SETTLING {
            if !progress(Trial { done: from.load, target: load, iteration }) {
                return Err(Error::Stopped);
            }
            let mut gap = vec![[0.0; 3]; u.len()];
            let mut missing = 0.0f64;
            for (&(i, d), &v) in &self.model.fixed {
                gap[i][d] = load * v - u[i][d];
                missing = missing.max((gap[i][d] / if v == 0.0 { 1.0 } else { v }).abs());
            }
            let motion = Motion {
                now: &u,
                before: &from.displacement,
                grips: &from.grips,
                large: self.settings.large,
                first: iteration == 1,
                last: marks.as_deref().filter(|_| iteration > 5),
            };
            let Some(all) = self.assemble(&u, &gap, load, &from.memory, &motion) else {
                // 剛碰到的一瞬間，修正量可能大到讓元素翻面，退回一半再看看。
                if marks.is_none() {
                    return Ok(Attempt::Failed);
                }
                for (u, m) in u.iter_mut().zip(&mut moved) {
                    *m = m.map(|v| 0.5 * v);
                    *u = sub(*u, *m);
                }
                continue;
            };
            let closed = |m: &[Option<Mark>]| -> Vec<bool> { m.iter().map(Option::is_some).collect() };
            let same = match (&all.contact, &marks) {
                (Some(c), Some(old)) => closed(&c.marks) == closed(old),
                (Some(_), None) => false,
                (None, _) => true,
            };
            settled += usize::from(same);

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
            if missing <= 1e-12 && left <= TOLERANCE * f64::max(external, reaction).sqrt().max(peak) {
                if self.flow(from, &all) > LARGEST_FLOW {
                    return Ok(Attempt::Failed);
                }
                // 平衡不代表穩定：剛好站直的柱子超過挫曲載重仍然平衡，但一碰就倒。
                if self.settings.large {
                    self.arrange(all.contact.iter().flat_map(|c| &c.blocks))?;
                    if !self.layout.solver.solve_positive(&self.matrix(&all.values)?, &mut rhs.clone())
                        && self.pull_together(&all, &motion, &rhs)?.is_none()
                    {
                        return Ok(Attempt::Unstable);
                    }
                }
                return Ok(Attempt::Balanced(Box::new(self.accept(from, load, u, all)), iteration));
            }
            // 剛開始幾次忽大忽小很正常，之後還變差就不必再試。
            worse += usize::from(iteration > 4 && same && left > smallest);
            if worse >= 3 || settled == ITERATIONS || iteration == SETTLING {
                break;
            }
            smallest = smallest.min(left);

            *total += 1;
            self.arrange(all.contact.iter().flat_map(|c| &c.blocks))?;
            let k = self.matrix(&all.values)?;
            let mut x = rhs.clone();
            let rubbing = all.contact.as_ref().filter(|c| c.blocks.iter().any(|b| b.coupling.is_some()));
            let mut positive = match rubbing {
                Some(c) => self.layout.solver.solve_coupled(&k, |x| self.coupling(c, x), &mut x),
                None => self.layout.solver.solve_positive(&k, &mut x),
            };
            let sure = || positive && trustworthy(&k, &x, &rubbing.map_or_else(|| rhs.clone(), |c| &rhs - self.coupling(c, &x)));
            if all.contact.is_some() {
                // 有零件還沒碰到東西，先把它拉過去。
                if !sure() {
                    match self.pull_together(&all, &motion, &rhs)? {
                        Some(pulled) => (x, positive) = (pulled, true),
                        // 還沒加載就解不出來，是拘束不足。
                        None if from.load == 0.0 && iteration == 1 => return Err(Error::Loose),
                        None if letting_go && iteration == 1 => return Ok(Attempt::Loose),
                        None => {}
                    }
                }
            } else if from.load == 0.0 && iteration == 1 && !sure() {
                return Err(Error::Singular);
            } else if letting_go && iteration == 1 && !sure() {
                return Ok(Attempt::Loose);
            }
            if !positive {
                // 細長零件大變形時，迭代途中的剛度常常暫時不正定，但仍然能往平衡點走。
                if !self.settings.large {
                    return Ok(Attempt::Failed);
                }
                x = rhs;
                self.arrange(all.contact.iter().flat_map(|c| &c.blocks))?;
                self.layout.solver.solve_any(&k, &mut x);
            }
            for (i, id) in self.unknown.iter().enumerate() {
                for a in 0..3 {
                    moved[i][a] = if id[a] == usize::MAX { gap[i][a] } else { x[(id[a], 0)] };
                    u[i][a] += moved[i][a];
                }
            }
            marks = all.contact.map(|c| c.marks);
        }
        Ok(Attempt::Failed)
    }

    /// 內力、外力與切線剛度。變形大到有元素翻面時沒有答案。
    fn assemble(&self, u: &[P3], gap: &[P3], load: f64, memory: &[Vec<Memory>], motion: &Motion) -> Option<Assembled> {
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
        let contact = self.surfaces.as_ref().map(|s| s.respond(&mesh.nodes, motion));
        for b in contact.iter().flat_map(|c| &c.blocks) {
            values.extend(self.entries(b));
            for (c, &i) in b.nodes.iter().enumerate() {
                for a in 0..3 {
                    internal[i][a] += b.force[c][a];
                    let row = 3 * c + a;
                    pull[i][a] += (0..24).map(|j| (b.tangent[row][j] + b.coupling.as_ref().map_or(0.0, |k| k[row][j])) * gap[b.nodes[j / 3]][j % 3]).sum::<f64>();
                }
            }
        }
        Some(Assembled { elements: elements.into_iter().map(|e| e.0).collect(), internal, external, values, contact, pull })
    }

    /// 接觸的位置改變時，重新安排矩陣的形狀。
    fn arrange<'b>(&mut self, blocks: impl Iterator<Item = &'b Block>) -> Result<()> {
        let links: Vec<_> = blocks.map(|b| b.nodes).collect();
        if links != self.layout.links {
            self.layout = Layout::new(&self.unknown, self.count, &self.model.mesh.hexes, links)?;
        }
        Ok(())
    }

    /// 接觸剛度中要放進矩陣的項，順序和元素相同。
    fn entries(&self, b: &Block) -> impl Iterator<Item = f64> {
        let id = b.nodes.map(|i| self.unknown[i]);
        lower().map(move |(r, c)| if id[r / 3][r % 3] != usize::MAX && id[c / 3][c % 3] != usize::MAX { b.tangent[r][c] } else { 0.0 })
    }

    /// 有零件沒有支撐時，加上很軟的彈簧把它拉到剛好碰到，再解一次。還是解不出來就沒有答案。
    fn pull_together(&mut self, all: &Assembled, motion: &Motion, rhs: &Mat<f64>) -> Result<Option<Mat<f64>>> {
        let Some(contact) = &all.contact else { return Ok(None) };
        let springs = self.surfaces.as_ref().map(|s| s.approach(&self.model.mesh.nodes, motion)).unwrap_or_default();
        self.arrange(contact.blocks.iter().chain(&springs))?;
        let mut values = all.values.clone();
        let mut x = rhs.clone();
        for b in &springs {
            values.extend(self.entries(b));
            for (&i, f) in b.nodes.iter().zip(b.force) {
                (0..3).filter(|&a| self.unknown[i][a] != usize::MAX).for_each(|a| x[(self.unknown[i][a], 0)] -= f[a]);
            }
        }
        let (k, rhs) = (self.matrix(&values)?, x.clone());
        Ok((self.layout.solver.solve_positive(&k, &mut x) && trustworthy(&k, &x, &rhs)).then_some(x))
    }

    /// 摩擦力隨壓力改變的部分乘上位移 `x`。
    fn coupling(&self, contact: &Response, x: &Mat<f64>) -> Mat<f64> {
        let mut out = Mat::zeros(x.nrows(), 1);
        for (nodes, k) in contact.blocks.iter().filter_map(|b| Some((b.nodes, b.coupling.as_ref()?))) {
            let id: [usize; 24] = std::array::from_fn(|i| self.unknown[nodes[i / 3]][i % 3]);
            let local = id.map(|i| if i == usize::MAX { 0.0 } else { x[(i, 0)] });
            for (&i, row) in id.iter().zip(k.iter()).filter(|(i, _)| **i != usize::MAX) {
                out[(i, 0)] += row.iter().zip(&local).map(|(k, x)| k * x).sum::<f64>();
            }
        }
        out
    }

    /// 這一段增加的塑性應變，以剛降伏時的應變為單位，取最大的積分點。
    fn flow(&self, from: &State, all: &Assembled) -> f64 {
        let Some(h) = &self.settings.hardening else { return 0.0 };
        let first = h.at(0.0).0 / (3.0 * self.model.material.shear());
        from.memory.iter().zip(&all.elements).flat_map(|(old, new)| old.iter().zip(&new.memory))
            .map(|(old, new)| (new.equivalent - old.equivalent) / first).fold(0.0, f64::max)
    }

    fn matrix(&self, values: &[f64]) -> Result<SparseColMat<usize, f64>> {
        SparseColMat::new_from_argsort(self.layout.pattern.clone(), &self.layout.order, values).map_err(|_| Error::Singular)
    }

    /// 平衡了，把結果變成新的狀態。
    fn accept(&self, from: &State, load: f64, displacement: Vec<P3>, all: Assembled) -> State {
        let mut energy = Balance { work: from.energy.work, plastic: from.energy.plastic, contact: from.energy.contact, ..Default::default() };
        let mut contact = vec![[0.0; 3]; displacement.len()];
        let (mut grips, mut marks) = (Vec::new(), Vec::new());
        if let Some(c) = all.contact {
            for b in &c.blocks {
                b.nodes.iter().zip(b.force).for_each(|(&i, f)| (0..3).for_each(|a| contact[i][a] += f[a]));
            }
            (grips, marks) = (c.grips, c.marks);
        }
        // 在有拘束的節點，內力就是載重加上反力，所以用內力算的功也包含指定位移作的功。
        let work = |old: &[P3], new: &[P3]| -> f64 {
            old.iter().zip(new).zip(displacement.iter().zip(&from.displacement))
                .map(|((a, b), (v, u))| (0..3).map(|d| 0.5 * (a[d] + b[d]) * (v[d] - u[d])).sum::<f64>()).sum()
        };
        energy.work += work(&from.internal, &all.internal);
        energy.contact += work(&from.contact, &contact);
        let mut state = State {
            load,
            displacement,
            memory: Vec::with_capacity(all.elements.len()),
            internal: all.internal,
            external: all.external,
            stress: Vec::with_capacity(all.elements.len()),
            grips,
            marks,
            contact,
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
        for &((i, d), force) in self.release.iter().flat_map(|r| &r.grip) {
            reaction[i][d] = s.load * force;
        }
        Increment {
            load: s.load,
            time: if self.release.is_some() { 2.0 - s.load } else { s.load },
            displacement: s.displacement.clone(),
            reaction,
            nodal_stress,
            nodal_plastic,
            stress: s.stress.clone(),
            plastic: s.memory.iter().map(|m| m.iter().map(|m| m.equivalent).collect()).collect(),
            // `internal` 是節點抵抗的力，和被推的方向相反。
            contact_force: self.surfaces.as_ref().map_or_else(Vec::new, |_| s.contact.iter().map(|f| f.map(|c| -c)).collect()),
            contact_pressure: match &self.surfaces {
                Some(surfaces) if !s.marks.is_empty() => surfaces.nodal_pressure(n, &s.marks),
                Some(_) => vec![0.0; n],
                None => Vec::new(),
            },
            energy: s.energy,
        }
    }
}

impl Layout {
    fn new(unknown: &[P3Index], count: usize, hexes: &[[usize; 8]], links: Vec<[usize; 8]>) -> Result<Self> {
        // 有拘束的項不必解，位置隨便放在 (0, 0)，數值填 0，每個元素的項數才會一樣多。
        let pairs: Vec<Pair<usize, usize>> = hexes.iter().chain(&links).flat_map(|hex| {
            let id = hex.map(|i| unknown[i]);
            lower().map(move |(r, c)| {
                let (a, b) = (id[r / 3][r % 3], id[c / 3][c % 3]);
                if a == usize::MAX || b == usize::MAX { Pair::new(0, 0) } else { Pair::new(a.max(b), a.min(b)) }
            })
        }).collect();
        // 全部都固定時也留一個未知數，後面才不必另外處理。
        let size = count.max(1);
        let (pattern, order) = SymbolicSparseColMat::try_new_from_indices(size, size, &pairs).map_err(|_| Error::Singular)?;
        let solver = Symmetric::new(&pattern)?;
        Ok(Self { pattern, order, solver, links })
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Elastic, ElementType, Mesh};

    const ELASTIC: Nonlinear = Nonlinear { hardening: None, large: false, increments: 1, release: false };

    /// 2×1×1 的桿，切成兩個元素，左端固定。E = 100，ν = 0。
    fn bar() -> Model {
        let mesh = Mesh::block([0.0; 3], [2.0, 1.0, 1.0], [2, 1, 1]);
        let mut m = Model::new(mesh, Elastic::new(100.0, 0.0).unwrap(), ElementType::C3D8);
        m.fix(m.mesh.nodes_where(|p| p[0] == 0.0), &[0, 1, 2]);
        m
    }

    /// 右端受均勻拉力，總力 `force`（截面積是 1）。
    fn pulled(force: f64) -> Model {
        let mut m = bar();
        m.loads.push(Load::Pressure { element: 1, face: 3, pressure: -force });
        m
    }

    /// 均勻拉伸，應變 `e`。
    fn stretched(m: &Model, e: f64) -> Vec<P3> {
        m.mesh.nodes.iter().map(|p| [e * p[0], 0.0, 0.0]).collect()
    }

    /// 沒有接觸時的組裝。
    fn assemble(p: &Problem, u: &[P3], gap: &[P3], load: f64, memory: &[Vec<Memory>]) -> Option<Assembled> {
        p.assemble(u, gap, load, memory, &Motion { now: u, before: u, grips: &[], large: false, first: false, last: None })
    }

    fn sum_x(f: &[P3]) -> f64 {
        f.iter().map(|v| v[0]).sum()
    }

    fn near(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-9, "得到 {got}，應為 {want}");
    }

    #[test]
    fn solve_nonlinear_records_every_increment() {
        let m = pulled(1.0);
        let mut seen = Vec::new();
        let path = m.solve_nonlinear(&Nonlinear { increments: 4, ..ELASTIC }, |t| {
            seen.push(t);
            true
        }).unwrap();
        assert_eq!(path.end, End::Complete);
        assert_eq!(path.increments.iter().map(|i| i.load).collect::<Vec<_>>(), [0.0, 0.25, 0.5, 0.75, 1.0]);
        for i in &path.increments {
            near(i.displacement[2][0], 0.02 * i.load);
            near(sum_x(&i.reaction), -i.load);
        }
        assert_eq!((seen[0].done, seen[0].target, seen[0].iteration), (0.0, 0.25, 1));
        assert_eq!(seen.last().unwrap().target, 1.0);
        assert_eq!(m.solve_nonlinear(&ELASTIC, |_| false).unwrap_err(), Error::Stopped);
    }

    /// 右端拉開 0.04，放開時要放手。
    fn held() -> Model {
        let mut m = bar();
        for n in m.mesh.nodes_where(|p| p[0] == 2.0) {
            m.fixed.insert((n, 0), 0.04);
            m.let_go.insert((n, 0));
        }
        m
    }

    #[test]
    fn solve_nonlinear_releases_after_loading() {
        let m = held();
        let settings = Nonlinear { increments: 2, release: true, ..ELASTIC };
        let mut back = Vec::new();
        let path = m.solve_nonlinear(&settings, |t| {
            back.push(t.target < t.done);
            true
        }).unwrap();
        assert_eq!(path.increments.iter().map(|i| (i.load, i.time)).collect::<Vec<_>>(), [(0.0, 0.0), (0.5, 0.5), (1.0, 1.0), (0.5, 1.5), (0.0, 2.0)]);
        // 應變 0.02，力是 2；放手時力和位移一起減少。
        for (i, want) in path.increments.iter().zip([0.0, 1.0, 2.0, 1.0, 0.0]) {
            near(m.let_go.iter().map(|&(n, a)| i.reaction[n][a]).sum(), want);
            near(i.displacement[2][0], 0.02 * want);
        }
        assert!(back.is_sorted() && back[back.len() - 1]);
        assert_eq!(m.solve_nonlinear(&Nonlinear { release: false, ..settings }, |_| true).unwrap().increments.len(), 3);
    }

    #[test]
    fn rest_is_free_of_force() {
        let m = pulled(1.0);
        let s = Problem::new(&m, &ELASTIC).unwrap().rest();
        assert_eq!((s.load, s.displacement.len(), s.memory.len(), s.stress[0].len()), (0.0, 12, 2, 8));
        assert!(s.stress.iter().flatten().flatten().all(|&v| v == 0.0));
    }

    /// 放手的反力改成外力，所以一開始仍然平衡。
    #[test]
    fn releasing_turns_reactions_into_forces() {
        let m = held();
        let mut p = Problem::new(&m, &ELASTIC).unwrap();
        let mut now = p.rest();
        let mut out = Path { increments: Vec::new(), end: End::Complete, iterations: 0 };
        p.follow(&mut now, &mut out, &mut |_| true).unwrap();
        let mut freed = m.clone();
        freed.fixed.retain(|k, _| !m.let_go.contains(k));
        let p = Problem::releasing(&freed, &ELASTIC, &m, &now).unwrap();
        let r = p.release.as_ref().unwrap();
        near(r.grip.iter().map(|g| g.1).sum(), 2.0);
        near(sum_x(&p.dead), 2.0);
        // 兩端各四個節點，每個 0.5。
        near(r.peak, (8.0f64 * 0.25).sqrt());
    }

    #[test]
    fn follow_goes_up_and_then_back_down() {
        let m = pulled(1.0);
        let settings = Nonlinear { increments: 2, ..ELASTIC };
        let mut p = Problem::new(&m, &settings).unwrap();
        let mut now = p.rest();
        let mut out = Path { increments: Vec::new(), end: End::Complete, iterations: 0 };
        p.follow(&mut now, &mut out, &mut |_| true).unwrap();
        near(now.displacement[2][0], 0.02);
        Problem::releasing(&m, &settings, &m, &now).unwrap().follow(&mut now, &mut out, &mut |_| true).unwrap();
        near(now.displacement[2][0], 0.0);
        assert_eq!((now.load, out.increments.iter().map(|i| i.load).collect::<Vec<_>>()), (0.0, vec![0.5, 1.0, 0.5, 0.0]));
    }

    #[test]
    fn new_separates_pressure_that_follows_the_surface() {
        let mut m = pulled(5.0);
        m.loads.push(Load::Force { node: 2, force: [0.0, 3.0, 0.0] });
        let p = Problem::new(&m, &ELASTIC).unwrap();
        assert_eq!((p.count, p.hexes.len(), p.layout.pattern.nrows()), (8 * 3, 2, 24));
        near(sum_x(&p.dead), 5.0);
        assert!(p.follower.iter().all(Vec::is_empty));

        let large = Nonlinear { large: true, ..ELASTIC };
        let p = Problem::new(&m, &large).unwrap();
        near(sum_x(&p.dead), 0.0);
        near(p.dead[2][1], 3.0);
        assert_eq!(p.follower, [vec![], vec![(3, -5.0)]]);

        // 全部固定時也要能建立。
        m.fix(0..12, &[0, 1, 2]);
        assert_eq!(Problem::new(&m, &ELASTIC).unwrap().layout.pattern.nrows(), 1);
    }

    #[test]
    fn attempt_balances_an_elastic_bar() {
        let m = pulled(1.0);
        let mut p = Problem::new(&m, &ELASTIC).unwrap();
        let from = p.rest();
        let mut total = 0;
        let Attempt::Balanced(next, iterations) = p.attempt(&from, 0.5, None, &mut total, &mut |_| true).unwrap() else { panic!("應該平衡") };
        near(next.displacement[2][0], 0.01);
        assert_eq!((next.load, iterations), (0.5, 2));
        // 上一段的位移拿來預測：線性問題一次就猜中。
        let moved = next.displacement.clone();
        let again = p.attempt(&next, 1.0, Some((&moved, 1.0)), &mut total, &mut |_| true).unwrap();
        assert!(matches!(again, Attempt::Balanced(s, 1) if (s.displacement[2][0] - 0.02).abs() < 1e-9));
        assert!(matches!(p.attempt(&from, 0.5, None, &mut total, &mut |_| false), Err(Error::Stopped)));
    }

    #[test]
    fn attempt_notices_missing_supports_and_collapse() {
        let mut m = pulled(1.0);
        m.fixed.clear();
        let mut p = Problem::new(&m, &ELASTIC).unwrap();
        assert!(matches!(p.attempt(&p.rest(), 1.0, None, &mut 0, &mut |_| true), Err(Error::Singular)));
        // 降伏應力 1、不硬化，拉力 2 不可能平衡。
        let m = pulled(2.0);
        let soft = Nonlinear { hardening: Some(Hardening::new(vec![[1.0, 0.0]]).unwrap()), ..ELASTIC };
        let mut p = Problem::new(&m, &soft).unwrap();
        assert!(matches!(p.attempt(&p.rest(), 1.0, None, &mut 0, &mut |_| true), Ok(Attempt::Failed)));
    }

    #[test]
    fn assemble_gives_internal_and_external_forces() {
        let m = pulled(4.0);
        let p = Problem::new(&m, &ELASTIC).unwrap();
        let from = p.rest();
        let none = vec![[0.0; 3]; 12];
        let all = assemble(&p, &stretched(&m, 0.01), &none, 0.5, &from.memory).unwrap();
        // 應力 1：左端的內力是 -1，右端是 +1，中間抵消。
        let at = |x: f64, f: &[P3]| -> f64 { m.mesh.nodes_where(|p| p[0] == x).iter().map(|&n| f[n][0]).sum() };
        near(at(0.0, &all.internal), -1.0);
        near(at(1.0, &all.internal), 0.0);
        near(at(2.0, &all.internal), 1.0);
        near(at(2.0, &all.external), 2.0);
        assert!(all.pull.iter().flatten().all(|&v| v == 0.0));
        assert_eq!((all.elements.len(), all.values.len()), (2, 2 * LOWER));

        // 還差的指定位移要換成力：整端再拉 0.01，和拉伸時的內力相同。
        let gap: Vec<P3> = m.mesh.nodes.iter().map(|p| [0.01 * p[0], 0.0, 0.0]).collect();
        let all = assemble(&p, &none, &gap, 0.0, &from.memory).unwrap();
        near(at(2.0, &all.pull), 1.0);
    }

    #[test]
    fn assemble_follows_the_deformed_surface() {
        let m = pulled(4.0);
        let large = Nonlinear { large: true, ..ELASTIC };
        let p = Problem::new(&m, &large).unwrap();
        let from = p.rest();
        let none = vec![[0.0; 3]; 12];
        // 截面變成 2 倍寬，合力也是 2 倍。
        let wide: Vec<P3> = m.mesh.nodes.iter().map(|p| [0.0, p[1], 0.0]).collect();
        near(sum_x(&assemble(&p, &wide, &none, 1.0, &from.memory).unwrap().external), 8.0);
        let inverted: Vec<P3> = m.mesh.nodes.iter().map(|p| [-2.0 * p[0], 0.0, 0.0]).collect();
        assert!(assemble(&p, &inverted, &none, 1.0, &from.memory).is_none());
    }

    #[test]
    fn flow_is_measured_in_yield_strains() {
        let m = pulled(1.0);
        let settings = Nonlinear { hardening: Some(Hardening::new(vec![[1.0, 0.0]]).unwrap()), ..ELASTIC };
        let p = Problem::new(&m, &settings).unwrap();
        let from = p.rest();
        let none = vec![[0.0; 3]; 12];
        let run = |e: f64| assemble(&p, &stretched(&m, e), &none, 0.0, &from.memory).unwrap();
        assert_eq!(p.flow(&from, &run(0.005)), 0.0, "還沒降伏");
        let all = run(0.05);
        let most = all.elements.iter().flat_map(|e| &e.memory).map(|m| m.equivalent).fold(0.0, f64::max);
        assert!(most > 0.01);
        near(p.flow(&from, &all), most * 3.0 * 50.0);

        let p = Problem::new(&m, &ELASTIC).unwrap();
        assert_eq!(p.flow(&from, &all), 0.0, "沒有塑性");
    }

    /// 組好的矩陣乘上位移，要等於內力。
    #[test]
    fn matrix_adds_up_the_elements() {
        let m = pulled(1.0);
        let p = Problem::new(&m, &ELASTIC).unwrap();
        let u: Vec<P3> = m.mesh.nodes.iter().map(|p| if p[0] == 0.0 { [0.0; 3] } else { [0.01 * p[0] * p[1], -0.02 * p[2], 0.01 * p[0]] }).collect();
        let all = assemble(&p, &u, &vec![[0.0; 3]; 12], 0.0, &p.rest().memory).unwrap();
        let k = p.matrix(&all.values).unwrap();
        let mut ku = vec![0.0; p.count];
        let mut x = vec![0.0; p.count];
        for (id, u) in p.unknown.iter().zip(&u) {
            (0..3).filter(|&a| id[a] != usize::MAX).for_each(|a| x[id[a]] = u[a]);
        }
        for t in k.triplet_iter() {
            assert!(t.row >= t.col, "只存下三角");
            ku[t.row] += t.val * x[t.col];
            if t.row != t.col {
                ku[t.col] += t.val * x[t.row];
            }
        }
        for (id, f) in p.unknown.iter().zip(&all.internal) {
            (0..3).filter(|&a| id[a] != usize::MAX).for_each(|a| near(ku[id[a]], f[a]));
        }
    }

    #[test]
    fn accept_accumulates_work_and_energy() {
        let m = pulled(1.0);
        let p = Problem::new(&m, &ELASTIC).unwrap();
        let from = p.rest();
        let none = vec![[0.0; 3]; 12];
        let step = |from: &State, e: f64, load: f64| {
            let u = stretched(&m, e);
            let all = assemble(&p, &u, &none, load, &from.memory).unwrap();
            p.accept(from, load, u, all)
        };
        // 應力 1、應變 0.01、體積 2：能量 0.01；再拉一倍變成四倍。
        let half = step(&from, 0.01, 0.5);
        near(half.energy.work, 0.01);
        near(half.energy.elastic, 0.01);
        let full = step(&half, 0.02, 1.0);
        near(full.energy.work, 0.04);
        near(full.energy.elastic, 0.04);
        assert_eq!((full.load, full.energy.plastic, full.memory.len(), full.stress.len()), (1.0, 0.0, 2, 2));
    }

    #[test]
    fn record_averages_shared_nodes() {
        let m = pulled(1.0);
        let p = Problem::new(&m, &ELASTIC).unwrap();
        let mut s = p.rest();
        s.load = 0.7;
        s.stress = vec![vec![[2.0; 6]; 8], vec![[4.0; 6]; 8]];
        s.internal[0] = [-3.0, 1.0, 0.0];
        s.external[0] = [1.0, 0.0, 0.0];
        s.internal[2] = [9.0; 3];
        let i = p.record(&s);
        assert_eq!(i.load, 0.7);
        for (node, want) in [(0, 2.0), (1, 3.0), (2, 4.0)] {
            i.nodal_stress[node].iter().for_each(|&v| near(v, want));
        }
        assert_eq!(i.reaction[0], [-4.0, 1.0, 0.0]);
        assert_eq!(i.reaction[2], [0.0; 3], "沒有拘束就沒有反力");
        assert!(i.nodal_plastic.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn lower_covers_the_triangle_once() {
        let all: Vec<_> = lower().collect();
        assert_eq!(all.len(), LOWER);
        assert_eq!((all[0], all[1], all[2], all[LOWER - 1]), ((0, 0), (1, 0), (1, 1), (23, 23)));
        assert!(all.iter().all(|(r, c)| c <= r) && all.is_sorted());
    }

    #[test]
    fn add_pressure_pushes_inwards_and_its_stiffness_is_the_derivative() {
        let x: [P3; 8] = [[0.0, 0.0, 0.0], [1.1, 0.1, 0.0], [1.0, 1.2, 0.1], [-0.1, 0.9, 0.0], [0.0, 0.1, 1.0], [1.0, 0.0, 1.1], [1.2, 1.0, 0.9], [0.0, 1.0, 1.0]];
        let run = |x: &[P3; 8], face: usize| {
            let (mut f, mut k) = ([[0.0; 3]; 8], [[0.0; 24]; 24]);
            add_pressure(x, face, 2.0, &mut f, &mut k);
            (f, k)
        };
        // 正方體頂面：總力是壓力乘面積，往下。
        let cube: [P3; 8] = crate::hex8::CORNERS.map(|c| c.map(|v| 0.5 * v));
        let (f, _) = run(&cube, 1);
        near(f.iter().map(|v| v[2]).sum(), -2.0);
        assert!(f[..4].iter().flatten().all(|&v| v == 0.0), "底面不受力");
        for face in 0..6 {
            let (_, k) = run(&x, face);
            let moved = |c: usize, d: f64| {
                let mut x = x;
                x[c / 3][c % 3] += d;
                run(&x, face).0
            };
            let slope: Vec<[P3; 8]> = (0..24).map(|c| {
                let (a, b) = (moved(c, 1e-5), moved(c, -1e-5));
                std::array::from_fn(|i| std::array::from_fn(|d| (a[i][d] - b[i][d]) / 2e-5))
            }).collect();
            for r in 0..24 {
                for c in 0..24 {
                    let want = -0.5 * (slope[c][r / 3][r % 3] + slope[r][c / 3][c % 3]);
                    assert!((k[r][c] - want).abs() < 1e-8, "{face} {r} {c}: {} {want}", k[r][c]);
                }
            }
        }
    }

    #[test]
    fn sub_subtracts_each_component() {
        assert_eq!(sub([5.0, 7.0, 9.0], [1.0, 2.0, 3.0]), [4.0, 5.0, 6.0]);
    }

    /// 兩塊 1×1×1 的方塊上下相疊，下面的底部固定、上面受壓，側向都不動。E = 100，ν = 0。
    fn stacked(friction: f64) -> Model {
        let (low, high) = (Mesh::block([0.0; 3], [1.0; 3], [1; 3]), Mesh::block([0.0, 0.0, 1.0], [1.0, 1.0, 2.0], [1; 3]));
        let mut mesh = low;
        mesh.nodes.extend(high.nodes);
        mesh.hexes.push(high.hexes[0].map(|i| i + 8));
        let mut m = Model::new(mesh, Elastic::new(100.0, 0.0).unwrap(), ElementType::C3D8);
        m.fix(0..4, &[2]);
        m.fix(0..16, &[0, 1]);
        m.loads.push(Load::Pressure { element: 1, face: 1, pressure: 2.0 });
        m.contact = Some(crate::Contact { bodies: vec![0, 1], friction });
        m
    }

    fn motion<'a>(u: &'a [P3], from: &'a State) -> Motion<'a> {
        Motion { now: u, before: &from.displacement, grips: &from.grips, large: false, first: true, last: None }
    }

    #[test]
    fn contact_joins_the_equations_of_both_parts() {
        let m = stacked(0.0);
        let mut p = Problem::new(&m, &ELASTIC).unwrap();
        let from = p.rest();
        let mut total = 0;
        let Attempt::Balanced(next, _) = p.attempt(&from, 1.0, None, &mut total, &mut |_| true).unwrap() else { panic!("應該平衡") };
        // 每塊縮短 0.02；接觸剛度是 10E，所以穿透 0.002。
        near(next.displacement[4][2], -0.02);
        near(next.displacement[8][2], -0.022);
        near(next.displacement[12][2], -0.042);
        near(next.contact[8..].iter().map(|f| f[2]).sum(), -2.0);
        near(next.energy.contact, 0.5 * 2.0 * 0.002);
        let i = p.record(&next);
        near(i.contact_pressure[4], 2.0);
        near(i.contact_pressure[8], 2.0);
        assert_eq!(i.contact_pressure[0], 0.0);
        near(i.contact_force[8..].iter().map(|f| f[2]).sum(), 2.0);
        assert!(p.record(&from).contact_pressure.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn arrange_changes_the_layout_only_when_contact_moves() {
        let m = stacked(0.0);
        let mut p = Problem::new(&m, &ELASTIC).unwrap();
        let from = p.rest();
        let none = vec![[0.0; 3]; 16];
        let all = p.assemble(&none, &none, 0.0, &from.memory, &motion(&none, &from)).unwrap();
        let blocks = &all.contact.as_ref().unwrap().blocks;
        let before = p.layout.pattern.compute_nnz();
        p.arrange(blocks.iter()).unwrap();
        assert_eq!(p.layout.links, [blocks[0].nodes]);
        assert!(p.layout.pattern.compute_nnz() > before, "上下兩塊連在一起了");
        assert_eq!(all.values.len(), 3 * LOWER);
        p.arrange([].iter()).unwrap();
        assert_eq!(p.layout.pattern.compute_nnz(), before);
    }

    #[test]
    fn entries_leave_out_fixed_directions() {
        let m = stacked(0.0);
        let p = Problem::new(&m, &ELASTIC).unwrap();
        let block = Block { nodes: [0, 1, 2, 3, 8, 9, 10, 11], force: [[0.0; 3]; 8], tangent: Box::new([[1.0; 24]; 24]), coupling: None };
        // 只剩上面 4 個節點的 z 方向。
        assert_eq!(p.entries(&block).count(), LOWER);
        assert_eq!(p.entries(&block).sum::<f64>(), 10.0);
    }

    #[test]
    fn pull_together_moves_a_part_until_it_touches() {
        let mut m = stacked(0.0);
        m.mesh.nodes[8..].iter_mut().for_each(|x| x[2] += 0.1);
        let mut p = Problem::new(&m, &ELASTIC).unwrap();
        let from = p.rest();
        let none = vec![[0.0; 3]; 16];
        let all = p.assemble(&none, &none, 0.0, &from.memory, &motion(&none, &from)).unwrap();
        assert!(all.contact.as_ref().unwrap().blocks.is_empty());
        let x = p.pull_together(&all, &motion(&none, &from), &Mat::zeros(p.count, 1)).unwrap().unwrap();
        near(x[(p.unknown[8][2], 0)] - x[(p.unknown[4][2], 0)], -0.1);
        let bar = pulled(1.0);
        let mut p = Problem::new(&bar, &ELASTIC).unwrap();
        let from = p.rest();
        let none = vec![[0.0; 3]; 12];
        let all = assemble(&p, &none, &none, 0.0, &from.memory).unwrap();
        assert!(p.pull_together(&all, &motion(&none, &from), &Mat::zeros(p.count, 1)).unwrap().is_none(), "沒有接觸");
    }

    #[test]
    fn coupling_multiplies_each_block() {
        let m = stacked(0.5);
        let p = Problem::new(&m, &ELASTIC).unwrap();
        let mut k = Box::new([[0.0; 24]; 24]);
        k[14][17] = 3.0;
        k[12][17] = 9.0;
        let block = Block { nodes: [0, 1, 2, 3, 8, 9, 10, 11], force: [[0.0; 3]; 8], tangent: Box::new([[0.0; 24]; 24]), coupling: Some(k) };
        let all = Response { blocks: vec![block], grips: Vec::new(), marks: Vec::new() };
        let x = Mat::from_fn(p.count, 1, |i, _| if i == p.unknown[9][2] { 2.0 } else { 0.0 });
        let y = p.coupling(&all, &x);
        assert_eq!(y[(p.unknown[8][2], 0)], 6.0);
        assert_eq!(y.norm_l1(), 6.0, "固定的方向不算");
    }

    #[test]
    fn layout_new_covers_elements_and_links() {
        let m = stacked(0.0);
        let (unknown, count) = m.unknowns();
        assert_eq!(count, 12);
        let l = Layout::new(&unknown, count, &m.mesh.hexes, Vec::new()).unwrap();
        // 下面那塊 4 個未知數、上面 8 個，各自全部相連。
        assert_eq!(l.pattern.compute_nnz(), 10 + 36);
        let l = Layout::new(&unknown, count, &m.mesh.hexes, vec![[4, 5, 6, 7, 8, 9, 10, 11]]).unwrap();
        assert_eq!((l.pattern.compute_nnz(), l.links.len()), (10 + 36 + 16, 1));
    }
}
