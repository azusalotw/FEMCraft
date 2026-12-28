//! 零件之間的接觸：表面可以分開、壓緊、滑動，但不能互相穿過。
//!
//! 做法和 Abaqus 的 surface-to-surface、penalty 相同：兩個零件的表面，一個當副面（slave）、一個當主面（master）。
//! 副面上取很多點，從每一點沿著面的法線找主面。穿進去的深度乘上接觸剛度就是壓力，
//! 所以實際上會有極小的穿透，剛度越大穿透越小。
//!
//! 摩擦用 Coulomb 定律：剪應力小於 μ × 壓力時黏住，只有極小的彈性滑移；到達上限就開始滑動。

use crate::{Error, Model, P3, Result, hex8::{Hex8, Stiffness}, search::{Bounds, Tree}};
use rayon::prelude::*;
use serde::{Deserialize, Serialize};

/// 副面每個方向取幾個點。
const GRID: usize = 3;
const POINTS: usize = GRID * GRID;
/// 動態分析的接觸剛度，相對於「質量 ÷ 步長平方」。步長已經比上限短一成，0.38 以下不會發散。
const GENTLE: f64 = 0.3;
/// 動態分析的接觸阻尼，相對於臨界阻尼，和 Abaqus/Explicit 的預設相同。
const DAMPING: f64 = 0.03;
/// 靜力分析的接觸剛度是元素剛度的幾倍，和 Abaqus/Standard 的預設相同。
const PENALTY: f64 = 10.0;
/// 黏住時容許的彈性滑移，相對於元素的邊長，和 Abaqus/Standard 的預設相同。
const SLIP: f64 = 0.005;
/// 兩個面的法線夾角在 60 度以內才算面對面。
const FACING: f64 = 0.5;
/// 一開始可以重疊多深，相對於元素的厚度。只容許曲面切成平面造成的誤差。
const OVERLAP: f64 = 0.25;
/// 找接觸時看多遠，相對於整個模型的大小。
const AHEAD: f64 = 0.1;

/// 沒有完全固定的零件，接觸面上加這麼軟的側向彈簧（相對於接觸剛度）。
/// 沒有側向力時零件不該漂走，有側向力又沒有摩擦時則算不出平衡。同樣只幫忙迭代。
const STEADY: f64 = 1e-4;
/// 距離比最近的一點多出多少以內的點一起拉，相對於元素的厚度。
const NEAR: f64 = 0.05;

/// 接觸的設定。不同零件的表面都可能互相接觸。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Contact {
    /// 每個元素屬於哪個零件。不同零件不能共用節點，否則會黏在一起。
    pub bodies: Vec<usize>,
    /// 摩擦係數 μ，0 是完全光滑。
    pub friction: f64,
}

/// 一組互相接觸的表面，匯出到其他軟體時使用。面以 (元素, 面) 表示。
#[derive(Clone, Debug, PartialEq)]
pub struct ContactPair {
    pub slave: Vec<(usize, usize)>,
    pub master: Vec<(usize, usize)>,
    /// 靜力分析時，每單位穿透深度產生的壓力。
    pub stiffness: f64,
    pub friction: f64,
}

/// 零件表面的一個四邊形。
#[derive(Clone, Copy, Debug)]
struct Facet {
    face: (usize, usize),
    nodes: [usize; 4],
    area: f64,
    /// 元素在這個面法線方向的厚度。
    thickness: f64,
    /// 每個取樣點代表的面積。
    weights: [f64; POINTS],
}

#[derive(Clone, Copy, Debug)]
struct Pair {
    slave: usize,
    master: usize,
    /// 這一對的第一個點在全部點裡的編號。
    first: usize,
    /// 主面零件最厚的元素。
    thickest: f64,
    stiffness: f64,
    /// 黏住時的最大彈性滑移。
    slip: f64,
    /// 至少有一個零件沒有完全固定，還能整個移動或轉動。
    floating: bool,
}

/// 副面上的取樣點：形狀函數、對兩個方向的微分、權重。
#[derive(Clone, Copy, Debug)]
struct Sample {
    shape: [f64; 4],
    slope: [[f64; 2]; 4],
    weight: f64,
}

/// 從副面的一點沿法線打到主面的位置。
#[derive(Clone, Copy, Debug)]
pub(crate) struct Hit {
    /// 主面零件的第幾個面。
    facet: usize,
    at: [f64; 2],
    /// 兩個面的距離，負的是穿透。
    gap: f64,
    /// 主面相對副面移動 d 時，距離增加 `axis · d`。沿主面的法線，長度約為 1。
    axis: P3,
    /// 主面相對副面移動 d 時，打到的位置移動 `-shift · d`。
    shift: [P3; 2],
}

/// 某一點的接觸結果。
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Mark {
    facet: usize,
    at: [f64; 2],
    pressure: f64,
}

/// 一點目前累積的彈性滑移（主面相對副面）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Grip(P3);

/// 一個副面和一個主面之間的力與切線剛度，節點順序是副面 4 個、主面 4 個。
pub(crate) struct Block {
    pub nodes: [usize; 8],
    pub force: [P3; 8],
    pub tangent: Box<Stiffness>,
    /// 摩擦力隨壓力改變的部分，不對稱。沒有摩擦時沒有。
    pub coupling: Option<Box<Stiffness>>,
}

pub(crate) struct Response {
    pub blocks: Vec<Block>,
    pub grips: Vec<Grip>,
    pub marks: Vec<Option<Mark>>,
}

/// 目前的位移，以及這一段開始時的狀態。
pub(crate) struct Motion<'a> {
    pub now: &'a [P3],
    pub before: &'a [P3],
    pub grips: &'a [Grip],
    /// 用變形後的形狀重新找接觸位置；否則一直用一開始找到的位置。
    pub large: bool,
    /// 剛開始還沒有壓力，先當作黏住，方程式才解得出來。
    pub first: bool,
    /// 上一次迭代的結果。有的話，接觸位置盡量留在同一個面上，避免來回跳動。
    pub last: Option<&'a [Option<Mark>]>,
}

/// 動態分析時，每個節點的「質量 ÷ 表面積」與步長，用來決定不會讓計算發散的接觸剛度。
pub(crate) struct Pace {
    pub inertia: Vec<f64>,
    pub step: f64,
}

/// 一個副面和一個主面之間的力，節點順序和 `Block` 相同。
type Push = ([usize; 8], [P3; 8]);

/// 找接觸位置的範圍。
#[derive(Clone, Copy)]
struct Reach<'a> {
    /// 還沒碰到時，往外看多遠。
    ahead: f64,
    /// 這一段開始時的位置。有的話，移動之前就在另一邊的面不算穿透。
    before: Option<&'a [P3]>,
    /// 從那時到現在，兩個零件最多相對移動多少。
    moved: f64,
    last: Option<&'a [Option<Mark>]>,
}

/// 接觸力（每單位面積），作用在主面會抵抗位移的方向。
struct Traction {
    force: P3,
    pressure: f64,
    grip: Grip,
    /// 剪應力對壓力的比例與方向，除以 μ；長度 1 表示正在滑動。
    direction: P3,
    /// 壓力增加時，剪應力往哪個方向增加，除以 μ。
    growth: P3,
    /// 每單位滑移增加的剪應力。
    shear: f64,
}

/// 所有零件的表面，以及一開始的相對位置。
#[derive(Clone, Debug)]
pub(crate) struct Surfaces {
    bodies: Vec<Vec<Facet>>,
    pairs: Vec<Pair>,
    samples: [Sample; POINTS],
    friction: f64,
    /// 一開始打到的位置。
    start: Vec<Option<Hit>>,
    /// 一開始的重疊深度（負值）。曲面切成平面後會有一點重疊，不該因此產生壓力。
    offset: Vec<f64>,
    /// 還沒碰到時，往外看多遠。
    ahead: f64,
}

impl Model {
    /// 有接觸時，互相可能碰到的表面。
    pub fn contact_pairs(&self) -> Result<Vec<ContactPair>> {
        let Some(s) = Surfaces::new(self, &self.elements()?)? else { return Ok(Vec::new()) };
        let faces = |body: usize| s.bodies[body].iter().map(|f| f.face).collect();
        Ok(s.pairs.iter().map(|p| ContactPair {
            slave: faces(p.slave),
            master: faces(p.master),
            stiffness: p.stiffness,
            friction: s.friction,
        }).collect())
    }
}

impl Surfaces {
    /// 沒有設定接觸，或只有一個零件時沒有內容。
    pub fn new(model: &Model, hexes: &[Hex8]) -> Result<Option<Self>> {
        let Some(contact) = &model.contact else { return Ok(None) };
        if !(contact.friction.is_finite() && contact.friction >= 0.0) || contact.bodies.len() != model.mesh.hexes.len() {
            return Err(Error::Friction);
        }
        let samples = samples();
        let mut bodies = vec![Vec::new(); contact.bodies.iter().max().map_or(0, |b| b + 1)];
        for face in model.mesh.boundary() {
            let nodes = model.mesh.face_nodes(face);
            let x = nodes.map(|i| model.mesh.nodes[i]);
            let weights = samples.map(|q| q.weight * length(q.normal(&x)));
            let area = weights.iter().sum();
            bodies[contact.bodies[face.0]].push(Facet { face, nodes, area, thickness: hexes[face.0].volume() / area, weights });
        }
        let mut out = Self { bodies, pairs: Vec::new(), samples, friction: contact.friction, start: Vec::new(), offset: Vec::new(), ahead: 0.0 };
        let used: Vec<usize> = (0..out.bodies.len()).filter(|&b| !out.bodies[b].is_empty()).collect();
        let held: Vec<bool> = out.bodies.iter().map(|b| held(model, b)).collect();
        let mut first = 0;
        for (i, &a) in used.iter().enumerate() {
            for &b in &used[i + 1..] {
                let (slave, master) = if finer(&out.bodies[b], &out.bodies[a]) { (b, a) } else { (a, b) };
                let thickest = out.bodies[master].iter().map(|f| f.thickness).fold(0.0, f64::max);
                out.pairs.push(Pair { slave, master, first, thickest, stiffness: 0.0, slip: 0.0, floating: !held[slave] || !held[master] });
                first += POINTS * out.bodies[slave].len();
            }
        }
        if out.pairs.is_empty() {
            return Ok(None);
        }

        let nodes = &model.mesh.nodes;
        let whole = Bounds::around(nodes.iter().copied());
        out.ahead = AHEAD * length(sub(whole.hi, whole.lo));
        let reach = Reach { ahead: out.ahead, before: None, moved: 0.0, last: None };
        for (pair, tree) in out.pairs.iter().zip(out.trees(nodes)) {
            let hits: Vec<_> = (0..out.bodies[pair.slave].len()).into_par_iter().map(|s| out.touch(pair, s, &tree, nodes, reach)).collect();
            out.start.extend(hits.into_iter().flatten());
        }
        out.offset = out.start.iter().map(|h| h.map_or(0.0, |h| h.gap.min(0.0))).collect();
        for p in 0..out.pairs.len() {
            let pair = out.pairs[p];
            let deep = |(s, f): (usize, &Facet)| out.offset[pair.points(s)].iter().any(|&o| -o > OVERLAP * f.thickness);
            if out.bodies[pair.slave].iter().enumerate().any(deep) {
                return Err(Error::Overlap);
            }
            (out.pairs[p].stiffness, out.pairs[p].slip) = out.enforcement(&pair, model.material.young());
        }
        Ok(Some(out))
    }

    /// 接觸剛度與最大彈性滑移，由真正面對主面的副面決定。
    fn enforcement(&self, pair: &Pair, young: f64) -> (f64, f64) {
        let all = &self.bodies[pair.slave];
        let facing: Vec<&Facet> = all.iter().enumerate()
            .filter(|(s, _)| self.start[pair.points(*s)].iter().any(Option::is_some)).map(|(_, f)| f).collect();
        let used = if facing.is_empty() { all.iter().collect() } else { facing };
        let area: f64 = used.iter().map(|f| f.area).sum();
        let mean = |value: fn(&Facet) -> f64| used.iter().map(|f| f.area * value(f)).sum::<f64>() / area;
        (PENALTY * young / mean(|f| f.thickness), SLIP * mean(|f| f.area.sqrt()))
    }

    /// 有沒有零件要靠接觸撐著。
    pub fn floating(&self) -> bool {
        self.pairs.iter().any(|p| p.floating)
    }

    /// 還沒有任何接觸時的狀態。
    pub fn fresh_grips(&self) -> Vec<Grip> {
        vec![Grip::default(); self.start.len()]
    }

    /// 每一對的主面外框，`x` 是節點目前的位置。
    pub fn trees(&self, x: &[P3]) -> Vec<Tree> {
        self.pairs.iter().map(|p| Tree::new(&boxes(&self.bodies[p.master], x))).collect()
    }

    pub fn refit(&self, trees: &mut [Tree], x: &[P3]) {
        self.pairs.iter().zip(trees).for_each(|(p, t)| t.refit(&boxes(&self.bodies[p.master], x)));
    }

    /// 副面第 `s` 個面的每一點打到主面的哪裡。
    fn touch(&self, pair: &Pair, s: usize, tree: &Tree, x: &[P3], reach: Reach) -> [Option<Hit>; POINTS] {
        let slave = &self.bodies[pair.slave][s];
        let master = &self.bodies[pair.master];
        let now = slave.nodes.map(|i| x[i]);
        let rays = self.samples.map(|q| q.ray(&now));
        let depth = 0.5 * (slave.thickness + pair.thickest) + reach.moved;
        let area = Bounds::around(rays.iter().flat_map(|(p, n)| [add(*p, *n, -depth), add(*p, *n, reach.ahead)]));
        let mut near = Vec::new();
        tree.find(&area, &mut near);

        let mut out = [None; POINTS];
        if near.is_empty() {
            return out;
        }
        let first = pair.points(s).start;
        for (i, (hit, (p, n))) in out.iter_mut().zip(rays).enumerate() {
            let look = |facet: usize, margin: f64| {
                let m = &master[facet];
                let limit = -0.5 * (slave.thickness + m.thickness);
                let h = cast(p, n, &m.nodes.map(|i| x[i]), margin).filter(|h| h.gap >= limit - reach.moved && h.gap <= reach.ahead)?;
                // 薄的零件疊在一起時，最下面和最上面的面也是面對面，但它們從來沒有碰在一起。
                let was_apart = |old: &[P3]| {
                    let (q, n) = self.samples[i].ray(&slave.nodes.map(|i| old[i]));
                    let there = m.nodes.iter().zip(shape(h.at)).fold([0.0; 3], |sum, (&i, w)| add(sum, old[i], w));
                    dot(sub(there, q), n) >= limit
                };
                (h.gap >= 0.0 || reach.before.is_none_or(was_apart)).then_some(Hit { facet, ..h })
            };
            let same = reach.last.and_then(|last| last[first + i]).and_then(|m| look(m.facet, 0.1));
            *hit = same.or_else(|| near.iter().filter_map(|&f| look(f, 1e-6)).min_by(|a, b| a.gap.abs().total_cmp(&b.gap.abs())));
        }
        out
    }

    /// 靜力分析：每一對、每一個副面打到的位置。`ahead` 是還沒碰到時往外看多遠，沒有指定時只看剛好碰到的。
    fn hits(&self, nodes: &[P3], motion: &Motion, ahead: Option<f64>) -> (Vec<Vec<[Option<Hit>; POINTS]>>, Vec<P3>) {
        let at = |u: &[P3]| -> Vec<P3> { nodes.iter().zip(u).map(|(x, u)| add(*x, *u, 1.0)).collect() };
        if !motion.large {
            let hits = self.pairs.iter().map(|pair| (0..self.bodies[pair.slave].len()).into_par_iter().map(|s| {
                std::array::from_fn(|i| self.start[pair.points(s).start + i].map(|mut h| {
                    h.gap += dot(h.axis, self.relative(pair, s, &self.samples[i], &h, motion.now));
                    h
                }))
            }).collect()).collect();
            return (hits, nodes.to_vec());
        }
        let (now, before) = (at(motion.now), at(motion.before));
        let moved = 2.0 * motion.now.iter().zip(motion.before).map(|(a, b)| length(sub(*a, *b))).fold(0.0, f64::max);
        let hits = self.pairs.iter().zip(self.trees(&now)).map(|(pair, tree)| (0..self.bodies[pair.slave].len()).into_par_iter().map(|s| {
            // 剛好碰在一起時，捨入誤差可能讓距離變成很小的正值。
            let ahead = ahead.unwrap_or(self.closed(pair, s));
            self.touch(pair, s, &tree, &now, Reach { ahead, before: Some(&before), moved, last: motion.last })
        }).collect()).collect();
        (hits, now)
    }

    /// 靜力分析：目前位移下的接觸力與切線剛度。`nodes` 是節點原本的位置。
    pub fn respond(&self, nodes: &[P3], motion: &Motion) -> Response {
        let (hits, x) = self.hits(nodes, motion, None);
        let mut out = Response { blocks: Vec::new(), grips: Vec::with_capacity(self.start.len()), marks: Vec::with_capacity(self.start.len()) };
        for (pair, hits) in self.pairs.iter().zip(hits) {
            for (blocks, grips, marks) in hits.par_iter().enumerate().map(|(s, hits)| self.cell(pair, s, hits, motion, &x)).collect::<Vec<_>>() {
                out.blocks.extend(blocks);
                out.grips.extend(grips);
                out.marks.extend(marks);
            }
        }
        out
    }

    /// 把還沒碰到的零件整個拉過去的彈簧，只幫忙迭代，不影響結果。零件只靠接觸撐著時，碰到之前方程式沒有唯一解，要靠它找到第一個接觸的位置。
    pub fn approach(&self, nodes: &[P3], motion: &Motion) -> Vec<Block> {
        let (hits, _) = self.hits(nodes, motion, Some(self.ahead));
        let mut out = Vec::new();
        for (pair, hits) in self.pairs.iter().zip(&hits) {
            let open = || hits.iter().enumerate().flat_map(|(s, h)| h.iter().enumerate().filter_map(move |(i, h)| Some((s, i, h.as_ref()?))))
                .map(|(s, i, h)| (s, i, h, (h.gap - self.offset[pair.points(s).start + i]).max(0.0)));
            let nearest = open().map(|o| o.3).fold(f64::INFINITY, f64::min);
            for (s, i, h, _) in open().filter(|o| o.3 <= nearest + NEAR * self.bodies[pair.slave][o.0].thickness) {
                let (nodes, c) = self.link(pair, s, &self.samples[i], h);
                let k = pair.stiffness * self.bodies[pair.slave][s].weights[i];
                let unit = scale(h.axis, 1.0 / length(h.axis));
                let mut tangent = Box::new([[0.0; 24]; 24]);
                for r in 0..24 {
                    for col in 0..24 {
                        let (a, b) = (r % 3, col % 3);
                        let along = h.axis[a] * h.axis[b] + STEADY * (f64::from(a == b) - unit[a] * unit[b]);
                        tangent[r][col] = k * c[r / 3] * c[col / 3] * along;
                    }
                }
                out.push(Block { nodes, force: c.map(|c| scale(h.axis, k * nearest * c)), tangent, coupling: None });
            }
        }
        out
    }

    /// 距離小於這個值就當作碰到。
    fn closed(&self, pair: &Pair, s: usize) -> f64 {
        1e-6 * self.bodies[pair.slave][s].thickness
    }

    /// 這一對面的 8 個節點，以及各節點的位移對「主面相對副面的位移」的貢獻。
    fn link(&self, pair: &Pair, s: usize, q: &Sample, h: &Hit) -> ([usize; 8], [f64; 8]) {
        let (a, b) = (self.bodies[pair.slave][s].nodes, self.bodies[pair.master][h.facet].nodes);
        let m = shape(h.at);
        (std::array::from_fn(|i| if i < 4 { a[i] } else { b[i - 4] }), std::array::from_fn(|i| if i < 4 { -q.shape[i] } else { m[i - 4] }))
    }

    /// 主面相對副面的位移（或速度）。
    fn relative(&self, pair: &Pair, s: usize, q: &Sample, h: &Hit, u: &[P3]) -> P3 {
        let (nodes, c) = self.link(pair, s, q, h);
        nodes.iter().zip(c).fold([0.0; 3], |sum, (&i, c)| add(sum, u[i], c))
    }

    /// 副面的一個面上的接觸力與剛度。
    fn cell(&self, pair: &Pair, s: usize, hits: &[Option<Hit>; POINTS], motion: &Motion, x: &[P3]) -> (Vec<Block>, [Grip; POINTS], [Option<Mark>; POINTS]) {
        let (mut blocks, mut owners) = (Vec::<Block>::new(), Vec::new());
        let (mut grips, mut marks) = ([Grip::default(); POINTS], [None; POINTS]);
        let first = pair.points(s).start;
        let k = pair.stiffness;
        for (i, (q, hit)) in self.samples.iter().zip(hits).enumerate() {
            let Some(h) = hit else { continue };
            let gap = h.gap - self.offset[first + i];
            if gap > self.closed(pair, s) {
                continue;
            }
            let (nodes, c) = self.link(pair, s, q, h);
            let moved = nodes.iter().zip(c).fold([0.0; 3], |sum, (&n, c)| add(sum, sub(motion.now[n], motion.before[n]), c));
            let t = self.traction((-k * gap).max(0.0), k, pair.slip, h.axis, moved, motion.grips[first + i]);
            (grips[i], marks[i]) = (t.grip, Some(Mark { facet: h.facet, at: h.at, pressure: t.pressure }));

            let b = owners.iter().position(|&o| o == h.facet).unwrap_or_else(|| {
                owners.push(h.facet);
                blocks.push(Block {
                    nodes,
                    force: [[0.0; 3]; 8],
                    tangent: Box::new([[0.0; 24]; 24]),
                    coupling: (self.friction > 0.0).then(|| Box::new([[0.0; 24]; 24])),
                });
                owners.len() - 1
            });
            let block = &mut blocks[b];
            let w = self.bodies[pair.slave][s].weights[i];
            for (f, c) in block.force.iter_mut().zip(c) {
                *f = add(*f, t.force, w * c);
            }
            let least = if motion.first && self.friction > 0.0 { 1e-3 } else if pair.floating { STEADY } else { 0.0 };
            let shear = t.shear.max(least * k);
            let unit = scale(h.axis, 1.0 / length(h.axis));
            let sliding = dot(t.direction, t.direction) >= 1.0;
            let mut d = [[0.0; 3]; 3];
            for a in 0..3 {
                for b in 0..3 {
                    let along = if sliding { t.direction[a] * t.direction[b] } else { 0.0 };
                    d[a][b] = k * h.axis[a] * h.axis[b] + shear * (f64::from(a == b) - unit[a] * unit[b] - along);
                }
            }
            for r in 0..24 {
                for col in 0..24 {
                    block.tangent[r][col] += w * c[r / 3] * c[col / 3] * d[r % 3][col % 3];
                }
            }
            if let Some(coupling) = &mut block.coupling {
                for r in 0..24 {
                    let force = -w * c[r / 3] * self.friction * k * t.growth[r % 3];
                    (0..24).for_each(|col| coupling[r][col] += force * c[col / 3] * h.axis[col % 3]);
                }
            }
            if motion.large {
                add_turning(h, &c, &self.bodies[pair.master][h.facet].nodes.map(|n| x[n]), -t.pressure * w, &mut block.tangent);
            }
        }
        (blocks, grips, marks)
    }

    /// 由壓力與這一段的相對位移算接觸力。`stiffness` 是接觸剛度，`slip` 是黏住時的最大彈性滑移。
    fn traction(&self, pressure: f64, stiffness: f64, slip: f64, axis: P3, moved: P3, old: Grip) -> Traction {
        if pressure <= 0.0 || self.friction == 0.0 {
            return Traction { force: scale(axis, -pressure), pressure, grip: Grip::default(), direction: [0.0; 3], growth: [0.0; 3], shear: 0.0 };
        }
        let unit = scale(axis, 1.0 / length(axis));
        let flat = |v: P3| add(v, unit, -dot(v, unit));
        // 切線方向不能比法線方向更硬，否則動態分析會發散。
        let limit = slip.max(self.friction * pressure / stiffness);
        let total = add(flat(old.0), flat(moved), 1.0);
        let ratio = length(total) / limit;
        let grip = scale(total, 1.0 / ratio.max(1.0));
        let direction = scale(grip, 1.0 / limit);
        let most = self.friction * pressure;
        Traction {
            force: add(scale(axis, -pressure), direction, most),
            pressure,
            grip: Grip(grip),
            // 捨入誤差不該讓正在滑動的點看起來像黏住。
            direction: if ratio > 1.0 { scale(direction, (1.0 + 1e-14) / length(direction)) } else { direction },
            // 黏住而且剛度已經到上限時，剪應力只和滑移有關。
            growth: if ratio > 1.0 || limit == slip { direction } else { [0.0; 3] },
            shear: most / limit / ratio.max(1.0),
        }
    }

    /// 動態分析：目前的接觸力。`x` 是節點目前的位置，`trees` 要先更新。
    /// 接觸剛度依節點質量決定，讓時間步長不必縮短；另外加上 3% 的臨界阻尼（同 Abaqus/Explicit）。
    pub fn strike(&self, trees: &[Tree], x: &[P3], velocity: &[P3], pace: &Pace, grips: &mut [Grip]) -> Vec<(Vec<Push>, usize, [Option<Mark>; POINTS])> {
        let mut out = Vec::new();
        for (pair, tree) in self.pairs.iter().zip(trees) {
            let end = pair.first + POINTS * self.bodies[pair.slave].len();
            out.par_extend(grips[pair.first..end].par_chunks_mut(POINTS).enumerate().with_min_len(64).filter_map(|(s, grips)| {
                let first = pair.points(s).start;
                let hits = self.touch(pair, s, tree, x, Reach { ahead: 0.0, before: None, moved: 0.0, last: None });
                let (mut pushes, mut marks) = (Vec::<Push>::new(), [None; POINTS]);
                for (i, ((q, hit), grip)) in self.samples.iter().zip(&hits).zip(grips).enumerate() {
                    let old = std::mem::take(grip);
                    let Some((h, gap)) = hit.as_ref().map(|h| (h, h.gap - self.offset[first + i])).filter(|h| h.1 < 0.0) else { continue };
                    let (nodes, c) = self.link(pair, s, q, h);
                    let inertia = nodes.iter().map(|&n| pace.inertia[n]).fold(f64::INFINITY, f64::min) / dot(h.axis, h.axis);
                    let stiffness = GENTLE * inertia / (pace.step * pace.step);
                    let speed = nodes.iter().zip(c).fold([0.0; 3], |sum, (&n, c)| add(sum, velocity[n], c));
                    let damping = 2.0 * DAMPING * (stiffness * inertia).sqrt();
                    let pressure = (-stiffness * gap - damping * dot(h.axis, speed)).max(0.0);
                    let t = self.traction(pressure, stiffness, pair.slip, h.axis, scale(speed, pace.step), old);
                    (*grip, marks[i]) = (t.grip, Some(Mark { facet: h.facet, at: h.at, pressure }));
                    let w = self.bodies[pair.slave][s].weights[i];
                    pushes.push((nodes, c.map(|c| scale(t.force, w * c))));
                }
                (!pushes.is_empty()).then_some((pushes, first, marks))
            }).collect::<Vec<_>>());
        }
        out
    }
}

impl Surfaces {
    /// 每個節點的「質量 ÷ 表面積」；不在表面上的是無限大。
    pub fn inertia(&self, mass: &[f64]) -> Vec<f64> {
        let mut area = vec![0.0; mass.len()];
        for f in self.bodies.iter().flatten() {
            f.nodes.iter().for_each(|&n| area[n] += 0.25 * f.area);
        }
        mass.iter().zip(area).map(|(m, a)| m / a).collect()
    }

    /// 換算到節點的接觸壓力。只和真的碰到的面平均，邊緣的值才不會被沒碰到的側面拉低。
    pub fn nodal_pressure(&self, nodes: usize, marks: &[Option<Mark>]) -> Vec<f64> {
        let (mut sum, mut area) = (vec![0.0; nodes], vec![0.0; nodes]);
        for pair in &self.pairs {
            let master = &self.bodies[pair.master];
            let mut pressed = vec![false; master.len()];
            for (s, slave) in self.bodies[pair.slave].iter().enumerate() {
                let marks = &marks[pair.points(s)];
                if marks.iter().flatten().all(|m| m.pressure <= 0.0) {
                    continue;
                }
                for ((q, w), mark) in self.samples.iter().zip(slave.weights).zip(marks) {
                    slave.nodes.iter().zip(q.shape).for_each(|(&n, c)| area[n] += w * c);
                    if let Some(m) = mark.filter(|m| m.pressure > 0.0) {
                        slave.nodes.iter().zip(q.shape).for_each(|(&n, c)| sum[n] += w * c * m.pressure);
                        master[m.facet].nodes.iter().zip(shape(m.at)).for_each(|(&n, c)| sum[n] += w * c * m.pressure);
                        pressed[m.facet] = true;
                    }
                }
            }
            for (f, _) in master.iter().zip(pressed).filter(|(_, pressed)| *pressed) {
                f.nodes.iter().for_each(|&n| area[n] += 0.25 * f.area);
            }
        }
        sum.iter().zip(area).map(|(s, a)| if a > 0.0 { s / a } else { 0.0 }).collect()
    }
}

impl Pair {
    /// 副面第 `s` 個面的點的編號。
    fn points(&self, s: usize) -> std::ops::Range<usize> {
        let first = self.first + POINTS * s;
        first..first + POINTS
    }
}

impl Sample {
    /// 沒有單位化的法線，長度是面積的比例。
    fn normal(&self, x: &[P3; 4]) -> P3 {
        let [a, b] = tangents(x, &self.slope);
        cross(a, b)
    }

    /// 位置與朝外的單位法線。
    fn ray(&self, x: &[P3; 4]) -> (P3, P3) {
        let n = self.normal(x);
        (x.iter().zip(self.shape).fold([0.0; 3], |sum, (x, w)| add(sum, *x, w)), scale(n, 1.0 / length(n)))
    }
}

/// 3×3 的高斯點。
fn samples() -> [Sample; POINTS] {
    let line = [(-0.6f64.sqrt(), 5.0 / 9.0), (0.0, 8.0 / 9.0), (0.6f64.sqrt(), 5.0 / 9.0)];
    std::array::from_fn(|i| {
        let ((a, wa), (b, wb)) = (line[i % GRID], line[i / GRID]);
        Sample { shape: shape([a, b]), slope: slope([a, b]), weight: wa * wb }
    })
}

const CORNERS: [[f64; 2]; 4] = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];

fn shape(at: [f64; 2]) -> [f64; 4] {
    CORNERS.map(|c| (1.0 + c[0] * at[0]) * (1.0 + c[1] * at[1]) / 4.0)
}

fn slope(at: [f64; 2]) -> [[f64; 2]; 4] {
    CORNERS.map(|c| [c[0] * (1.0 + c[1] * at[1]) / 4.0, c[1] * (1.0 + c[0] * at[0]) / 4.0])
}

/// 面上沿兩個參數方向的切線。
fn tangents(x: &[P3; 4], slope: &[[f64; 2]; 4]) -> [P3; 2] {
    std::array::from_fn(|k| x.iter().zip(slope).fold([0.0; 3], |sum, (x, d)| add(sum, *x, d[k])))
}

/// 固定的方向是否足以擋住零件整個移動與轉動。`facets` 是零件的表面。
fn held(model: &Model, facets: &[Facet]) -> bool {
    let nodes: std::collections::BTreeSet<usize> = facets.iter().flat_map(|f| f.nodes).collect();
    let area = Bounds::around(nodes.iter().map(|&n| model.mesh.nodes[n]));
    let (middle, size) = (scale(add(area.lo, area.hi, 1.0), 0.5), length(sub(area.hi, area.lo)));
    // 每個固定的方向是一個 6 維向量（三個移動、三個轉動），要有 6 個互相獨立。
    let mut found: Vec<[f64; 6]> = Vec::new();
    for (&(n, d), _) in model.fixed.iter().filter(|((n, _), _)| nodes.contains(n)) {
        let mut e = [0.0; 3];
        e[d] = 1.0;
        let turn = scale(cross(sub(model.mesh.nodes[n], middle), e), 1.0 / size);
        let mut row = [e[0], e[1], e[2], turn[0], turn[1], turn[2]];
        for old in &found {
            let along: f64 = row.iter().zip(old).map(|(a, b)| a * b).sum();
            row.iter_mut().zip(old).for_each(|(a, b)| *a -= along * b);
        }
        let rest = row.iter().map(|v| v * v).sum::<f64>().sqrt();
        if rest > 1e-6 {
            found.push(row.map(|v| v / rest));
            if found.len() == 6 {
                return true;
            }
        }
    }
    false
}

/// 元素較細的當副面；差不多時選面積較小的（Abaqus 手冊的建議）。
fn finer(a: &[Facet], b: &[Facet]) -> bool {
    let total = |f: &[Facet]| f.iter().map(|f| f.area).sum::<f64>();
    let (sa, sb) = (total(a) / a.len() as f64, total(b) / b.len() as f64);
    if (sa / sb - 1.0).abs() > 0.01 { sa < sb } else { total(a) < total(b) * (1.0 - 1e-9) }
}

fn boxes(facets: &[Facet], x: &[P3]) -> Vec<Bounds> {
    facets.iter().map(|f| Bounds::around(f.nodes.map(|i| x[i]))).collect()
}

/// 從 `from` 沿單位向量 `normal` 打到四邊形 `x`，往前往後都算。`margin` 是可以超出邊界多少。
fn cast(from: P3, normal: P3, x: &[P3; 4], margin: f64) -> Option<Hit> {
    let mut at = [0.0; 2];
    for _ in 0..12 {
        let [a, b] = tangents(x, &slope(at));
        let facing = cross(a, b);
        let det = dot(facing, normal);
        if -det <= FACING * length(facing) {
            return None;
        }
        let shift = [scale(cross(b, normal), 1.0 / det), scale(cross(normal, a), 1.0 / det)];
        let there = x.iter().zip(shape(at)).fold([0.0; 3], |sum, (x, w)| add(sum, *x, w));
        let left = sub(from, there);
        let step = shift.map(|d| dot(d, left));
        if step.iter().all(|s| s.abs() < 1e-12) {
            let axis = scale(facing, 1.0 / det);
            let inside = at.iter().all(|v| v.abs() <= 1.0 + margin);
            return inside.then(|| Hit { facet: 0, at, gap: -dot(axis, left), axis, shift });
        }
        at = [at[0] + step[0], at[1] + step[1]];
        // 離這麼遠，不可能是這個面。
        if at.iter().any(|v| v.abs() > 10.0) {
            return None;
        }
    }
    None
}

/// 把「距離對位移的二次微分」乘上 `factor` 加到剛度。
fn add_turning(h: &Hit, c: &[f64; 8], x: &[P3; 4], factor: f64, k: &mut Stiffness) {
    let d = slope(h.at);
    let mut along = [[0.0; 24]; 2];
    let mut moved = [[0.0; 24]; 2];
    for (r, (along, moved)) in along.iter_mut().zip(&mut moved).enumerate() {
        for i in 0..24 {
            along[i] = if i < 12 { 0.0 } else { d[i / 3 - 4][r] * h.axis[i % 3] };
            moved[i] = -c[i / 3] * h.shift[r][i % 3];
        }
    }
    let twist = 0.25 * dot(h.axis, sub(add(x[0], x[2], 1.0), add(x[1], x[3], 1.0)));
    for i in 0..24 {
        for j in 0..24 {
            let bend: f64 = (0..2).map(|r| along[r][i] * moved[r][j] + moved[r][i] * along[r][j]).sum();
            k[i][j] += factor * (bend + twist * (moved[0][i] * moved[1][j] + moved[1][i] * moved[0][j]));
        }
    }
}

fn dot(a: P3, b: P3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: P3, b: P3) -> P3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

fn length(a: P3) -> f64 {
    dot(a, a).sqrt()
}

fn scale(a: P3, by: f64) -> P3 {
    a.map(|v| v * by)
}

fn sub(a: P3, b: P3) -> P3 {
    add(a, b, -1.0)
}

/// a + by·b
fn add(a: P3, b: P3, by: f64) -> P3 {
    std::array::from_fn(|i| a[i] + by * b[i])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Elastic, ElementType, Mesh};

    /// 兩塊 1×1×1 的方塊，上面那塊在 `at`。E = 100，ν = 0。
    fn pair(at: P3, friction: f64) -> Model {
        let mut mesh = Mesh::block([0.0; 3], [1.0; 3], [1; 3]);
        let high = Mesh::block(at, add(at, [1.0; 3], 1.0), [1; 3]);
        mesh.nodes.extend(high.nodes);
        mesh.hexes.push(high.hexes[0].map(|i| i + 8));
        let mut m = Model::new(mesh, Elastic::new(100.0, 0.0).unwrap(), ElementType::C3D8);
        m.contact = Some(Contact { bodies: vec![0, 1], friction });
        m
    }

    const ON_TOP: P3 = [0.0, 0.0, 1.0];

    fn surfaces(m: &Model) -> Surfaces {
        Surfaces::new(m, &m.elements().unwrap()).unwrap().unwrap()
    }

    /// 副面零件（下面那塊）朝上的面。
    fn top(s: &Surfaces) -> usize {
        s.bodies[s.pairs[0].slave].iter().position(|f| f.face == (0, 1)).unwrap()
    }

    fn near(got: f64, want: f64, tolerance: f64) {
        assert!((got - want).abs() <= tolerance, "得到 {got}，應為 {want}");
    }

    fn close(got: P3, want: P3) {
        (0..3).for_each(|a| near(got[a], want[a], 1e-12));
    }

    fn total(f: impl IntoIterator<Item = P3>) -> P3 {
        f.into_iter().fold([0.0; 3], |a, b| add(a, b, 1.0))
    }

    /// 不規則的位移。
    fn wiggle(size: f64) -> Vec<P3> {
        (0..16).map(|i| std::array::from_fn(|a| size * ((3 * i + a) as f64 * 1.7 + 0.4).sin())).collect()
    }

    fn still<'a>(u: &'a [P3], grips: &'a [Grip], large: bool) -> Motion<'a> {
        const REST: [P3; 16] = [[0.0; 3]; 16];
        Motion { now: u, before: &REST, grips, large, first: false, last: None }
    }

    /// 上面那塊往下 `depth`，並往 x 方向移動 `side`。
    fn pushed(depth: f64, side: f64) -> Vec<P3> {
        (0..16).map(|i| if i < 8 { [0.0; 3] } else { [side, 0.0, -depth] }).collect()
    }

    #[test]
    fn contact_pairs_describe_both_surfaces() {
        let p = &pair(ON_TOP, 0.2).contact_pairs().unwrap()[0];
        assert_eq!((p.slave.len(), p.master.len(), p.friction), (6, 6, 0.2));
        assert!(p.slave.contains(&(0, 1)) && p.master.contains(&(1, 0)));
        near(p.stiffness, 1000.0, 1e-9);
        let mut alone = pair(ON_TOP, 0.0);
        alone.contact = None;
        assert!(alone.contact_pairs().unwrap().is_empty());
    }

    #[test]
    fn new_checks_the_settings_and_the_position() {
        let run = |m: &Model| Surfaces::new(m, &m.elements().unwrap()).map(|s| s.is_some());
        assert_eq!(run(&pair(ON_TOP, 0.0)), Ok(true));
        let mut m = pair(ON_TOP, 0.0);
        m.contact = Some(Contact { bodies: vec![0, 0], friction: 0.0 });
        assert_eq!(run(&m), Ok(false), "只有一個零件");
        m.contact = Some(Contact { bodies: vec![0], friction: 0.0 });
        assert_eq!(run(&m), Err(Error::Friction));
        assert_eq!(run(&pair(ON_TOP, -0.1)), Err(Error::Friction));
        assert_eq!(run(&pair([0.0, 0.0, 0.6], 0.0)), Err(Error::Overlap));
        // 稍微重疊不算，也不產生壓力。
        let m = pair([0.0, 0.0, 0.99], 0.0);
        let s = surfaces(&m);
        near(s.offset.iter().copied().fold(0.0, f64::min), -0.01, 1e-12);
        let none = pushed(0.0, 0.0);
        assert!(s.respond(&m.mesh.nodes, &still(&none, &s.fresh_grips(), false)).blocks.iter().all(|b| total(b.force) == [0.0; 3] && b.force[0][2].abs() < 1e-9));
    }

    #[test]
    fn enforcement_uses_the_facing_elements() {
        let s = surfaces(&pair(ON_TOP, 0.0));
        let (stiffness, slip) = s.enforcement(&s.pairs[0], 100.0);
        near(stiffness, 1000.0, 1e-9);
        near(slip, 0.005, 1e-12);
    }

    #[test]
    fn floating_until_every_part_is_fixed() {
        let mut m = pair(ON_TOP, 0.0);
        m.fix(0..4, &[0, 1, 2]);
        assert!(surfaces(&m).floating());
        m.fix(12..16, &[0, 1, 2]);
        assert!(!surfaces(&m).floating());
    }

    #[test]
    fn fresh_grips_cover_every_point() {
        let s = surfaces(&pair(ON_TOP, 0.1));
        assert_eq!(s.fresh_grips(), vec![Grip([0.0; 3]); 6 * POINTS]);
    }

    #[test]
    fn trees_and_refit_follow_the_master() {
        let m = pair(ON_TOP, 0.0);
        let s = surfaces(&m);
        let mut trees = s.trees(&m.mesh.nodes);
        let look = |t: &Tree, z: f64| {
            let mut found = Vec::new();
            t.find(&Bounds::around([[0.5, 0.5, z]]), &mut found);
            !found.is_empty()
        };
        assert!(look(&trees[0], 1.5) && !look(&trees[0], 6.5));
        let moved: Vec<P3> = m.mesh.nodes.iter().map(|x| add(*x, [0.0, 0.0, 5.0], 1.0)).collect();
        s.refit(&mut trees, &moved);
        assert!(!look(&trees[0], 1.5) && look(&trees[0], 6.5));
    }

    #[test]
    fn touch_measures_the_gap() {
        let m = pair([0.3, 0.0, 1.2], 0.0);
        let s = surfaces(&m);
        let trees = s.trees(&m.mesh.nodes);
        let reach = Reach { ahead: 0.5, before: None, moved: 0.0, last: None };
        let hits = s.touch(&s.pairs[0], top(&s), &trees[0], &m.mesh.nodes, reach);
        // 上面那塊偏了 0.3，x = 0.11 的那一排打不到。
        assert_eq!(hits.iter().flatten().count(), 6);
        for h in hits.iter().flatten() {
            near(h.gap, 0.2, 1e-12);
            close(h.axis, [0.0, 0.0, 1.0]);
        }
        assert!(s.touch(&s.pairs[0], top(&s), &trees[0], &m.mesh.nodes, Reach { ahead: 0.1, ..reach }).iter().all(Option::is_none), "太遠");
        // 深深穿透時，要看這一段開始時是不是還分開。
        let deep: Vec<P3> = m.mesh.nodes.iter().enumerate().map(|(i, x)| if i < 8 { *x } else { add(*x, [0.0, 0.0, -1.9], 1.0) }).collect();
        let trees = s.trees(&deep);
        let far = Reach { ahead: 0.0, moved: 2.0, before: Some(&m.mesh.nodes), last: None };
        let run = |reach| s.touch(&s.pairs[0], top(&s), &trees[0], &deep, reach).iter().flatten().map(|h| h.gap).fold(0.0, f64::min);
        near(run(far), -1.7, 1e-12);
        assert_eq!(run(Reach { before: Some(&deep), ..far }), 0.0, "一直都在另一邊");
    }

    #[test]
    fn hits_agree_for_small_and_large_motion() {
        let m = pair(ON_TOP, 0.0);
        let s = surfaces(&m);
        let (u, grips) = (pushed(0.01, 0.0), s.fresh_grips());
        for large in [false, true] {
            let (hits, x) = s.hits(&m.mesh.nodes, &still(&u, &grips, large), None);
            hits[0][top(&s)].iter().for_each(|h| near(h.unwrap().gap, -0.01, 1e-12));
            near(x[15][2], if large { 1.99 } else { 2.0 }, 1e-12);
        }
        let apart = pushed(-0.1, 0.0);
        let count = |ahead| s.hits(&m.mesh.nodes, &still(&apart, &grips, true), ahead).0[0][top(&s)].iter().flatten().count();
        assert_eq!((count(None), count(Some(0.2))), (0, POINTS));
    }

    #[test]
    fn respond_is_stiffness_times_depth() {
        let m = pair(ON_TOP, 0.3);
        let s = surfaces(&m);
        for large in [false, true] {
            let u = pushed(0.002, 0.0);
            let r = s.respond(&m.mesh.nodes, &still(&u, &s.fresh_grips(), large));
            assert_eq!((r.blocks.len(), r.grips.len(), r.marks.len()), (1, 6 * POINTS, 6 * POINTS));
            // 副面（下面那塊）抵抗往下的力，壓力 1000 × 0.002。
            close(total(r.blocks[0].force[..4].iter().copied()), [0.0, 0.0, 2.0]);
            close(total(r.blocks[0].force), [0.0; 3]);
            assert_eq!(r.marks.iter().flatten().count(), POINTS);
            assert!(s.respond(&m.mesh.nodes, &still(&pushed(-0.1, 0.0), &s.fresh_grips(), large)).blocks.is_empty(), "分開了");
        }
    }

    /// 剛度加上不對稱的部分，要等於接觸力對位移的微分。
    #[test]
    fn cell_tangent_is_the_derivative_of_the_force() {
        let m = pair(ON_TOP, 0.3);
        let mut s = surfaces(&m);
        s.pairs[0].floating = false;
        let grips = s.fresh_grips();
        // 側向移動很小時黏住，大時滑動。
        for (large, side) in [(false, 1e-4), (false, 0.05), (true, 1e-4), (true, 0.05)] {
            let mut u = pushed(0.02, side);
            u.iter_mut().zip(wiggle(if side > 0.01 { 0.002 } else { 1e-5 })).for_each(|(u, w)| *u = add(*u, w, 1.0));
            // 對齊的邊緣會剛好打不到，往內縮一點。
            u[..8].iter_mut().zip(&m.mesh.nodes).for_each(|(u, x)| (0..2).for_each(|a| u[a] += 0.1 * (0.5 - x[a])));
            let before = u.clone().iter().zip(pushed(0.02, side)).map(|(u, p)| sub(*u, p)).collect::<Vec<_>>();
            let force = |u: &[P3]| {
                let r = s.respond(&m.mesh.nodes, &Motion { now: u, before: &before, grips: &grips, large, first: false, last: None });
                assert_eq!(r.blocks.len(), 1);
                r.blocks.into_iter().next().unwrap()
            };
            let b = force(&u);
            let coupling = b.coupling.as_ref().unwrap();
            let largest = b.tangent.iter().flatten().fold(0.0, |m: f64, v| m.max(v.abs()));
            for c in 0..24 {
                let moved = |d: f64| {
                    let mut u = u.clone();
                    u[b.nodes[c / 3]][c % 3] += d;
                    force(&u).force
                };
                let (up, down) = (moved(1e-7), moved(-1e-7));
                for r in 0..24 {
                    let slope = (up[r / 3][r % 3] - down[r / 3][r % 3]) / 2e-7;
                    // 大變形時忽略了副面法線轉動的影響，和穿透深度成正比。
                    let tolerance = if large { 0.06 } else { 1e-5 };
                    near(b.tangent[r][c] + coupling[r][c], slope, tolerance * largest);
                }
            }
        }
    }

    #[test]
    fn approach_pulls_by_the_smallest_gap() {
        let m = pair([0.0, 0.0, 1.1], 0.0);
        let s = surfaces(&m);
        let (none, grips) = (pushed(0.0, 0.0), s.fresh_grips());
        let springs = s.approach(&m.mesh.nodes, &still(&none, &grips, false));
        assert_eq!(springs.len(), POINTS);
        // 拉力是剛度 1000 × 距離 0.1；副面往上、主面往下。
        near(springs.iter().map(|b| b.force[..4].iter().map(|f| f[2]).sum::<f64>()).sum(), -100.0, 1e-9);
        let far = pair([0.0, 0.0, 9.0], 0.0);
        assert!(surfaces(&far).approach(&far.mesh.nodes, &still(&none, &grips, false)).is_empty());
    }

    #[test]
    fn closed_is_tiny() {
        let s = surfaces(&pair(ON_TOP, 0.0));
        near(s.closed(&s.pairs[0], 0), 1e-6 / 1.0 * s.bodies[0][0].thickness, 1e-18);
    }

    #[test]
    fn link_and_relative_measure_the_motion_between_parts() {
        let m = pair(ON_TOP, 0.0);
        let s = surfaces(&m);
        let (t, q) = (top(&s), &s.samples[1]);
        let h = s.start[s.pairs[0].points(t).start + 1].unwrap();
        let (nodes, c) = s.link(&s.pairs[0], t, q, &h);
        assert!(nodes[..4].iter().all(|&n| n < 8) && nodes[4..].iter().all(|&n| n >= 8));
        near(c[..4].iter().sum(), -1.0, 1e-12);
        near(c[4..].iter().sum(), 1.0, 1e-12);
        close(s.relative(&s.pairs[0], t, q, &h, &pushed(0.3, 0.2)), [0.2, 0.0, -0.3]);
        // 兩邊的同一點重合，所以整體的變形不會產生相對位移。
        let field: Vec<P3> = m.mesh.nodes.iter().map(|x| [x[1], 2.0 * x[0], x[0] + x[1]]).collect();
        close(s.relative(&s.pairs[0], t, q, &h, &field), [0.0; 3]);
    }

    #[test]
    fn traction_sticks_then_slides() {
        let s = surfaces(&pair(ON_TOP, 0.5));
        let up = [0.0, 0.0, 1.0];
        let run = |side: f64, old: Grip| s.traction(10.0, 1e6, 0.01, up, [side, 0.0, 7.0], old);
        let t = run(0.005, Grip::default());
        close(t.force, [2.5, 0.0, -10.0]);
        assert_eq!(t.grip, Grip([0.005, 0.0, 0.0]));
        near(t.shear, 500.0, 1e-9);
        // 累積超過上限後，剪應力停在 μ × 壓力。
        let t = run(0.007, t.grip);
        close(t.force, [5.0, 0.0, -10.0]);
        close(t.grip.0, [0.01, 0.0, 0.0]);
        assert!(dot(t.direction, t.direction) >= 1.0);
        let t = run(-0.004, t.grip);
        close(t.force, [3.0, 0.0, -10.0]);
        let open = s.traction(0.0, 1e6, 0.01, up, [1.0, 0.0, 0.0], t.grip);
        assert_eq!((open.grip, length(open.force)), (Grip::default(), 0.0), "分開後重新計算");
        near(s.traction(1e6, 1e6, 0.01, up, [0.0; 3], Grip::default()).shear, 1e6, 1.0);
    }

    #[test]
    fn strike_pushes_back_and_damps() {
        let m = pair(ON_TOP, 0.0);
        let s = surfaces(&m);
        let x: Vec<P3> = m.mesh.nodes.iter().zip(pushed(0.01, 0.0)).map(|(x, u)| add(*x, u, 1.0)).collect();
        let pace = Pace { inertia: vec![0.5; 16], step: 0.1 };
        let run = |speed: f64| {
            let v: Vec<P3> = (0..16).map(|i| [0.0, 0.0, if i < 8 { 0.0 } else { -speed }]).collect();
            let out = s.strike(&s.trees(&x), &x, &v, &pace, &mut s.fresh_grips());
            assert_eq!(out.len(), 1);
            assert_eq!(out[0].1, s.pairs[0].points(top(&s)).start);
            let pressure = out[0].2[0].unwrap().pressure;
            near(out[0].0.iter().flat_map(|p| &p.1[..4]).map(|f| f[2]).sum(), pressure, 1e-9);
            pressure
        };
        let stiffness = GENTLE * 0.5 / 0.01;
        near(run(0.0), 0.01 * stiffness, 1e-9);
        near(run(0.1) - run(0.0), 0.1 * 2.0 * DAMPING * (stiffness * 0.5).sqrt(), 1e-9);
        assert!(s.strike(&s.trees(&m.mesh.nodes), &m.mesh.nodes, &vec![[0.0; 3]; 16], &pace, &mut s.fresh_grips()).is_empty(), "剛好碰到還沒有力");
    }

    #[test]
    fn inertia_is_mass_over_area() {
        let i = surfaces(&pair(ON_TOP, 0.0)).inertia(&[0.3; 17]);
        // 角落的節點接到三個面，各分到四分之一。
        near(i[0], 0.4, 1e-12);
        assert!(i[16].is_infinite());
    }

    #[test]
    fn nodal_pressure_ignores_open_faces() {
        let m = pair(ON_TOP, 0.0);
        let s = surfaces(&m);
        let r = s.respond(&m.mesh.nodes, &still(&pushed(0.002, 0.0), &s.fresh_grips(), false));
        let p = s.nodal_pressure(16, &r.marks);
        for (n, p) in p.into_iter().enumerate() {
            near(p, if (4..12).contains(&n) { 2.0 } else { 0.0 }, 1e-9);
        }
    }

    #[test]
    fn points_are_consecutive() {
        let p = Pair { slave: 0, master: 1, first: 100, thickest: 1.0, stiffness: 1.0, slip: 1.0, floating: false };
        assert_eq!((p.points(0), p.points(2).start), (100..100 + POINTS, 100 + 2 * POINTS));
    }

    const SQUARE: [P3; 4] = [[0.0, 0.0, 1.0], [2.0, 0.0, 1.0], [2.0, 4.0, 1.0], [0.0, 4.0, 1.0]];

    #[test]
    fn normal_and_ray_point_outwards() {
        let q = &samples()[4];
        assert_eq!(q.normal(&SQUARE), [0.0, 0.0, 2.0]);
        assert_eq!(q.ray(&SQUARE), ([1.0, 2.0, 1.0], [0.0, 0.0, 1.0]));
    }

    #[test]
    fn samples_integrate_the_area() {
        near(samples().iter().map(|q| q.weight * length(q.normal(&SQUARE))).sum(), 8.0, 1e-12);
        near(samples().iter().map(|q| q.weight * q.shape[0] * q.shape[0]).sum(), 4.0 / 9.0, 1e-12);
    }

    #[test]
    fn shape_slope_and_tangents_agree() {
        let at = [0.3, -0.6];
        near(shape(at).iter().sum(), 1.0, 1e-15);
        assert_eq!(shape([1.0, -1.0]), [0.0, 1.0, 0.0, 0.0]);
        for k in 0..2 {
            let mut moved = at;
            moved[k] += 1e-6;
            for i in 0..4 {
                near((shape(moved)[i] - shape(at)[i]) / 1e-6, slope(at)[i][k], 1e-8);
            }
        }
        let [a, b] = tangents(&SQUARE, &slope(at));
        close(a, [1.0, 0.0, 0.0]);
        close(b, [0.0, 2.0, 0.0]);
    }

    #[test]
    fn held_needs_six_independent_directions() {
        let mut m = pair(ON_TOP, 0.0);
        let check = |m: &Model| held(m, &surfaces(m).bodies[0]);
        assert!(!check(&m));
        m.fix(0..4, &[2]);
        m.fix([0], &[0, 1]);
        assert!(!check(&m), "還能繞著垂直軸轉");
        m.fix([1], &[1]);
        assert!(check(&m));
        let mut other = pair(ON_TOP, 0.0);
        other.fix(8..16, &[0, 1, 2]);
        assert!(!check(&other), "固定的是另一個零件");
    }

    #[test]
    fn finer_picks_small_elements_then_small_surfaces() {
        let facet = |area| Facet { face: (0, 0), nodes: [0; 4], area, thickness: 1.0, weights: [0.0; POINTS] };
        assert!(finer(&[facet(1.0)], &[facet(2.0)]) && !finer(&[facet(2.0)], &[facet(1.0)]));
        assert!(finer(&[facet(1.0)], &[facet(1.0), facet(1.0)]));
        assert!(!finer(&[facet(1.0)], &[facet(1.0)]), "一樣時維持原本的順序");
    }

    #[test]
    fn boxes_surround_each_facet() {
        let m = pair(ON_TOP, 0.0);
        let s = surfaces(&m);
        let b = boxes(&s.bodies[0], &m.mesh.nodes)[top(&s)];
        assert_eq!((b.lo, b.hi), ([0.0, 0.0, 1.0], [1.0; 3]));
    }

    #[test]
    fn cast_finds_the_point_on_a_curved_face() {
        let down = SQUARE.map(|x| [x[0], 4.0 - x[1], x[2]]);
        let up = [0.0, 0.0, 1.0];
        let h = cast([0.5, 1.0, 0.8], up, &down, 0.0).unwrap();
        near(h.gap, 0.2, 1e-12);
        close([h.at[0], h.at[1], 0.0], [-0.5, 0.5, 0.0]);
        near(cast([0.5, 1.0, 1.3], up, &down, 0.0).unwrap().gap, -0.3, 1e-12);
        assert!(cast([0.5, 1.0, 0.8], up, &SQUARE, 0.0).is_none(), "背對的面不算");
        assert!(cast([2.05, 1.0, 0.8], up, &down, 0.0).is_none() && cast([2.05, 1.0, 0.8], up, &down, 0.1).is_some());
        assert!(cast([50.0, 1.0, 0.8], up, &down, 0.1).is_none());
        // 扭曲的面：打到的位置要在射線上，而且移動量和微分一致。
        let mut bent = down;
        bent[2][2] = 1.4;
        let from = [0.7, 1.1, 0.8];
        let h = cast(from, up, &bent, 0.0).unwrap();
        let there = bent.iter().zip(shape(h.at)).fold([0.0; 3], |s, (x, w)| add(s, *x, w));
        close(there, add(from, up, h.gap));
        for a in 0..3 {
            let mut e = [0.0; 3];
            e[a] = 1e-7;
            let moved = cast(sub(from, e), up, &bent, 0.0).unwrap();
            near((moved.gap - h.gap) / 1e-7, h.axis[a], 1e-6);
            (0..2).for_each(|k| near((moved.at[k] - h.at[k]) / 1e-7, -h.shift[k][a], 1e-6));
        }
    }

    /// 和「距離的一次微分」再微分一次比較。
    #[test]
    fn add_turning_is_the_second_derivative() {
        let mut x = SQUARE.map(|x| [x[0], 4.0 - x[1], x[2]]);
        x[2][2] = 1.4;
        let q = samples()[2];
        let slave = SQUARE.map(|x| [x[0], x[1], 0.9]);
        let up = [0.0, 0.0, 1.0];
        let first = |at: &[P3; 8]| {
            let from = (0..4).fold([0.0; 3], |s, i| add(s, at[i], q.shape[i]));
            let h = cast(from, up, &[at[4], at[5], at[6], at[7]], 0.0).unwrap();
            let c: [f64; 8] = std::array::from_fn(|i| if i < 4 { -q.shape[i] } else { shape(h.at)[i - 4] });
            (h, c)
        };
        let at: [P3; 8] = std::array::from_fn(|i| if i < 4 { slave[i] } else { x[i - 4] });
        let (h, c) = first(&at);
        let mut k = [[0.0; 24]; 24];
        add_turning(&h, &c, &x, 1.0, &mut k);
        for j in 0..24 {
            let moved = |d: f64| {
                let mut at = at;
                at[j / 3][j % 3] += d;
                first(&at)
            };
            let ((a, ca), (b, cb)) = (moved(1e-6), moved(-1e-6));
            for i in 0..24 {
                let slope = (ca[i / 3] * a.axis[i % 3] - cb[i / 3] * b.axis[i % 3]) / 2e-6;
                near(k[i][j], slope, 1e-6);
            }
        }
    }

    #[test]
    fn vector_helpers() {
        let (a, b) = ([1.0, 2.0, 2.0], [3.0, 0.0, -1.0]);
        assert_eq!((dot(a, b), length(a)), (1.0, 3.0));
        assert_eq!(cross(a, b), [-2.0, 7.0, -6.0]);
        assert_eq!((scale(a, 2.0), sub(a, b), add(a, b, 2.0)), ([2.0, 4.0, 4.0], [-2.0, 2.0, 3.0], [7.0, 2.0, 0.0]));
    }
}
