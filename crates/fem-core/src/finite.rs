//! 非線性分析用的元素內力與切線剛度，形狀函數與積分點和 `hex8` 相同。
//!
//! 兩種變形描述：
//! - 小變形：應變對位移是線性的，零件轉動太多時會產生假的應力。
//! - 大變形：用對數應變。變形梯度 F 把元素目前的形狀和原來的形狀連起來，剛體轉動不產生應變。
//!   塑性變形記在 Cp⁻¹（塑性右 Cauchy–Green 張量的反矩陣）裡，彈性部分是 b = F Cp⁻¹ Fᵀ，
//!   在它的主軸方向上，算法和小變形的塑性完全一樣（Simo 1992）。
//!
//! 體積變化用整個元素的平均值，等同 `hex8` 的 B-bar，塑性變形不改變體積時才不會過硬。
//! 內力與切線剛度都是同一個能量的微分，所以切線剛度對稱。

use crate::{Elastic, P3, Voigt, hex8::{Hex8, Hourglass, Stiffness}, plastic::{Hardening, respond}};

type M3 = [P3; 3];

/// 一個積分點記住的塑性變形。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Memory {
    /// 小變形時是塑性應變（工程剪應變）；大變形時是 Cp⁻¹ 減去單位矩陣。
    strain: Voigt,
    /// 等效塑性應變。
    pub equivalent: f64,
}

/// 元素在某個位移下的反應。
pub struct Evaluated {
    pub force: [P3; 8],
    pub tangent: Stiffness,
    pub memory: Vec<Memory>,
    /// 各積分點的真實應力（Cauchy stress）。
    pub stress: Vec<Voigt>,
    pub elastic: f64,
    pub hourglass: f64,
    /// 這一段加載中，塑性變形消耗的能量。
    pub dissipated: f64,
}

impl Hex8 {
    pub fn fresh_memory(&self) -> Vec<Memory> {
        vec![Memory::default(); self.points.len()]
    }

    /// 位移 `u` 之下的內力與切線剛度，`memory` 是這一段加載開始時的塑性變形。
    /// 變形大到元素翻面時沒有答案。
    pub fn evaluate(&self, material: &Elastic, hardening: Option<&Hardening>, large: bool, u: &[P3; 8], memory: &[Memory]) -> Option<Evaluated> {
        let mut out = Evaluated {
            force: [[0.0; 3]; 8],
            tangent: [[0.0; 24]; 24],
            memory: Vec::with_capacity(memory.len()),
            stress: Vec::with_capacity(memory.len()),
            elastic: 0.0,
            hourglass: 0.0,
            dissipated: 0.0,
        };
        // 大變形時，各積分點對目前位置的梯度與目前的體積。
        let mut current: Vec<([P3; 8], f64)> = Vec::new();
        // 體積對節點位移的一次微分；`now` 是目前的體積（小變形時是一階近似的體積變化）。
        let mut rate = [[0.0; 3]; 8];
        let (mut original, mut now) = (0.0, 0.0);
        for (p, m) in self.points.iter().zip(memory) {
            original += p.weight;
            // F = I + ∂u/∂X
            let mut f: M3 = std::array::from_fn(|a| std::array::from_fn(|b| (0..8).map(|i| u[i][a] * p.grad[i][b]).sum()));
            if !large {
                let strain = [f[0][0], f[1][1], f[2][2], f[0][1] + f[1][0], f[0][2] + f[2][0], f[1][2] + f[2][1]];
                let r = respond(material, hardening, &std::array::from_fn(|i| strain[i] - m.strain[i]), m.equivalent);
                add_material(&mut out, &p.grad, p.weight, &r.stress, &r.tangent);
                let equivalent = m.equivalent + r.increment;
                out.memory.push(Memory { strain: std::array::from_fn(|i| m.strain[i] + r.flow[i]), equivalent });
                out.elastic += p.weight * deviatoric_energy(material, &r.stress);
                out.dissipated += p.weight * r.increment * hardening.map_or(0.0, |h| 0.5 * (h.at(m.equivalent).0 + h.at(equivalent).0));
                out.stress.push(r.stress);
                now += p.weight * (f[0][0] + f[1][1] + f[2][2]);
                for (r, g) in rate.iter_mut().zip(&p.grad) {
                    (0..3).for_each(|a| r[a] += p.weight * g[a]);
                }
                continue;
            }
            (0..3).for_each(|a| f[a][a] += 1.0);
            let (inverse, det) = invert(&f)?;
            // 對目前位置的梯度。
            let grad = p.grad.map(|g| std::array::from_fn(|a| (0..3).map(|b| g[b] * inverse[b][a]).sum()));
            let w = p.weight * det;
            now += w;
            for (r, g) in rate.iter_mut().zip(&grad) {
                (0..3).for_each(|a| r[a] += w * g[a]);
            }

            let b = congruence(&f, &symmetric(&m.strain, 1.0));
            let (square, axes) = eigen(&b);
            if square.iter().any(|&s| !(s.is_finite() && s > 0.0)) {
                return None;
            }
            let log = square.map(|s| 0.5 * s.ln());
            let r = respond(material, hardening, &[log[0], log[1], log[2], 0.0, 0.0, 0.0], m.equivalent);
            let equivalent = m.equivalent + r.increment;
            let stress = compose(&axes, [r.stress[0], r.stress[1], r.stress[2]]);
            let mut tangent = [[0.0; 6]; 6];
            // 主軸方向的伸長。
            let normal: [Voigt; 3] = std::array::from_fn(|a| product(&axes[a], &axes[a]).map(|v| 0.5 * v));
            for a in 0..3 {
                for c in 0..3 {
                    let k = r.tangent[a][c] - if a == c { 2.0 * r.stress[a] } else { 0.0 };
                    add_outer(&mut tangent, k, &normal[a], &normal[c]);
                }
            }
            // 主軸之間的剪切，也就是主軸轉動。兩個伸長量幾乎相同時改用極限值。
            for (a, c) in [(0, 1), (0, 2), (1, 2)] {
                let (sa, sc) = (r.stress[a], r.stress[c]);
                let gap = square[a] - square[c];
                let k = if gap.abs() > 1e-5 * square[a] {
                    (sa * square[c] - sc * square[a]) / gap
                } else {
                    0.5 * (r.tangent[a][a] - r.tangent[c][a]) - sa
                };
                let shear = product(&axes[a], &axes[c]);
                add_outer(&mut tangent, k, &shear, &shear);
            }
            add_material(&mut out, &grad, p.weight, &stress, &tangent);
            // 應力已存在時，元素轉動也會改變節點力。
            let s = symmetric(&stress, 0.0);
            for i in 0..8 {
                let t: P3 = std::array::from_fn(|a| (0..3).map(|c| s[a][c] * grad[i][c]).sum());
                for j in 0..8 {
                    let k = p.weight * (0..3).map(|a| t[a] * grad[j][a]).sum::<f64>();
                    (0..3).for_each(|a| out.tangent[3 * i + a][3 * j + a] += k);
                }
            }
            out.memory.push(if r.increment > 0.0 {
                let elastic = compose(&axes, std::array::from_fn(|a| square[a] * (-2.0 * r.flow[a]).exp()));
                let c = congruence(&inverse, &symmetric(&elastic, 0.0));
                Memory { strain: [c[0][0] - 1.0, c[1][1] - 1.0, c[2][2] - 1.0, c[0][1], c[0][2], c[1][2]], equivalent }
            } else {
                *m
            });
            out.elastic += p.weight * deviatoric_energy(material, &r.stress);
            out.dissipated += p.weight * r.increment * hardening.map_or(0.0, |h| 0.5 * (h.at(m.equivalent).0 + h.at(equivalent).0));
            // 上面的應力是對原來的體積算的，換成對目前的體積。
            out.stress.push(stress.map(|s| s / det));
            current.push((grad, w));
        }

        // 體積部分：整個元素共用一個平均壓力。
        let bulk = material.bulk();
        let (pressure, stiffness) = if large {
            let ratio = now / original;
            let log = ratio.ln();
            out.elastic += 0.5 * bulk * original * log * log;
            (bulk * log / ratio, bulk * (1.0 - log) / (ratio * ratio * original))
        } else {
            let strain = now / original;
            out.elastic += 0.5 * bulk * original * strain * strain;
            (bulk * strain, bulk / original)
        };
        out.stress.iter_mut().for_each(|s| (0..3).for_each(|a| s[a] += pressure));
        for i in 0..8 {
            (0..3).for_each(|a| out.force[i][a] += pressure * rate[i][a]);
            for j in 0..8 {
                for a in 0..3 {
                    (0..3).for_each(|c| out.tangent[3 * i + a][3 * j + c] += stiffness * rate[i][a] * rate[j][c]);
                }
            }
        }
        // 體積的二次微分，小變形時沒有。
        for (grad, w) in &current {
            for i in 0..8 {
                for j in 0..8 {
                    for a in 0..3 {
                        (0..3).for_each(|c| {
                            out.tangent[3 * i + a][3 * j + c] += pressure * w * (grad[i][a] * grad[j][c] - grad[i][c] * grad[j][a]);
                        });
                    }
                }
            }
        }

        // 沙漏剛度和彈性時相同，降伏後也不變（和 Abaqus 相同，它用一開始的剪力模數）。
        if let Some(h) = &self.hourglass {
            add_hourglass(&mut out, h, &self.points[0].grad, large, u);
        }
        Some(out)
    }
}

/// 沙漏力與剛度，由能量 ½ Σ_α pᵀ K p 微分得到。
///
/// 小變形時 p 就是模式大小 q。大變形時 K 的方向是原來的形狀，所以先把 q 轉回去：p = Fᵀ q，剛體轉動才不影響結果。
fn add_hourglass(out: &mut Evaluated, h: &Hourglass, grad: &[P3; 8], large: bool, u: &[P3; 8]) {
    let f: M3 = std::array::from_fn(|i| std::array::from_fn(|j| {
        f64::from(i == j) + if large { (0..8).map(|n| u[n][i] * grad[n][j]).sum() } else { 0.0 }
    }));
    for (g, q) in h.gamma.iter().zip(h.amplitudes(u)) {
        let p: P3 = std::array::from_fn(|j| (0..3).map(|i| f[i][j] * q[i]).sum());
        let s = h.resist(p);
        out.hourglass += 0.5 * (0..3).map(|j| p[j] * s[j]).sum::<f64>();
        // p 對每個自由度的微分。
        let d: [P3; 24] = std::array::from_fn(|r| {
            let (n, i) = (r / 3, r % 3);
            std::array::from_fn(|j| f[i][j] * g[n] + if large { grad[n][j] * q[i] } else { 0.0 })
        });
        // 兩次微分只剩同方向的 γ 與梯度相乘。
        let turn: [f64; 8] = std::array::from_fn(|n| if large { (0..3).map(|j| s[j] * grad[n][j]).sum() } else { 0.0 });
        for r in 0..24 {
            out.force[r / 3][r % 3] += (0..3).map(|j| d[r][j] * s[j]).sum::<f64>();
            let kd = h.resist(d[r]);
            for c in 0..24 {
                out.tangent[r][c] += (0..3).map(|j| kd[j] * d[c][j]).sum::<f64>();
                if r % 3 == c % 3 {
                    out.tangent[r][c] += turn[r / 3] * g[c / 3] + g[r / 3] * turn[c / 3];
                }
            }
        }
    }
}

/// 加上一個積分點的材料內力與剛度。
fn add_material(out: &mut Evaluated, grad: &[P3; 8], weight: f64, s: &Voigt, d: &[Voigt; 6]) {
    // B 矩陣每一欄只有三個非零值：(應變分量, 用哪個方向的梯度)。
    const B: [[(usize, usize); 3]; 3] = [[(0, 0), (3, 1), (4, 2)], [(1, 1), (3, 0), (5, 2)], [(2, 2), (4, 0), (5, 1)]];
    for j in 0..8 {
        for (c, column) in B.iter().enumerate() {
            out.force[j][c] += weight * column.iter().map(|&(r, x)| grad[j][x] * s[r]).sum::<f64>();
            let db: Voigt = std::array::from_fn(|r| weight * column.iter().map(|&(q, x)| d[r][q] * grad[j][x]).sum::<f64>());
            for i in 0..8 {
                for (a, row) in B.iter().enumerate() {
                    out.tangent[3 * i + a][3 * j + c] += row.iter().map(|&(r, x)| grad[i][x] * db[r]).sum::<f64>();
                }
            }
        }
    }
}

fn deviatoric_energy(material: &Elastic, s: &Voigt) -> f64 {
    (0..6).map(|i| if i < 3 { 1.0 } else { 2.0 } * s[i] * s[i]).sum::<f64>() / (4.0 * material.shear())
}

fn add_outer(d: &mut [Voigt; 6], k: f64, a: &Voigt, b: &Voigt) {
    for (row, x) in d.iter_mut().zip(a) {
        row.iter_mut().zip(b).for_each(|(v, y)| *v += k * x * y);
    }
}

/// a bᵀ + b aᵀ
fn product(a: &P3, b: &P3) -> Voigt {
    [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)].map(|(i, j)| a[i] * b[j] + b[i] * a[j])
}

/// 張量分量（不是工程剪應變）排成矩陣，對角線另加 `diagonal`。
fn symmetric(v: &Voigt, diagonal: f64) -> M3 {
    [[v[0] + diagonal, v[3], v[4]], [v[3], v[1] + diagonal, v[5]], [v[4], v[5], v[2] + diagonal]]
}

/// Σ 值 × 主軸 主軸ᵀ
fn compose(axes: &M3, values: P3) -> Voigt {
    let mut out = [0.0; 6];
    for (axis, v) in axes.iter().zip(values) {
        out.iter_mut().zip(product(axis, axis)).for_each(|(o, p)| *o += 0.5 * v * p);
    }
    out
}

/// F S Fᵀ
fn congruence(f: &M3, s: &M3) -> M3 {
    let fs: M3 = std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| f[i][k] * s[k][j]).sum()));
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| fs[i][k] * f[j][k]).sum()))
}

/// 反矩陣與行列式；行列式不為正時沒有答案。
fn invert(m: &M3) -> Option<(M3, f64)> {
    let minor = |r: usize, c: usize| {
        let (r1, r2, c1, c2) = ((r + 1) % 3, (r + 2) % 3, (c + 1) % 3, (c + 2) % 3);
        m[r1][c1] * m[r2][c2] - m[r1][c2] * m[r2][c1]
    };
    let det: f64 = (0..3).map(|c| m[0][c] * minor(0, c)).sum();
    (det.is_finite() && det > 0.0).then(|| (std::array::from_fn(|i| std::array::from_fn(|j| minor(j, i) / det)), det))
}

/// 對稱矩陣的特徵值與單位特徵向量（每列一個），用 Jacobi 旋轉。
fn eigen(m: &M3) -> (P3, M3) {
    let mut a = *m;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..30 {
        let off = a[0][1].abs() + a[0][2].abs() + a[1][2].abs();
        // 寫成否定，遇到 NaN 才會離開迴圈。
        if !(off > 1e-17 * (a[0][0].abs() + a[1][1].abs() + a[2][2].abs())) {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + theta.hypot(1.0));
            let c = 1.0 / t.hypot(1.0);
            let s = t * c;
            for k in 0..3 {
                (a[k][p], a[k][q]) = (c * a[k][p] - s * a[k][q], s * a[k][p] + c * a[k][q]);
            }
            for k in 0..3 {
                (a[p][k], a[q][k]) = (c * a[p][k] - s * a[q][k], s * a[p][k] + c * a[q][k]);
                (v[p][k], v[q][k]) = (c * v[p][k] - s * v[q][k], s * v[p][k] + c * v[q][k]);
            }
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ElementType;

    const X: [P3; 8] = [[0.0, 0.0, 0.0], [1.1, 0.1, 0.0], [1.0, 1.2, 0.1], [-0.1, 0.9, 0.0], [0.0, 0.1, 1.0], [1.0, 0.0, 1.1], [1.2, 1.0, 0.9], [0.0, 1.0, 1.0]];
    const KINDS: [ElementType; 2] = [ElementType::C3D8, ElementType::C3D8R];

    fn steel() -> Elastic {
        Elastic::new(210_000.0, 0.3).unwrap()
    }

    fn wiggle(size: f64) -> [P3; 8] {
        std::array::from_fn(|i| std::array::from_fn(|a| size * ((3 * i + a) as f64 * 1.7 + 0.4).sin()))
    }

    /// 切線剛度要等於內力的微分，包含已經有塑性變形、變形很大的情況。
    #[test]
    fn tangent_is_the_derivative_of_force() {
        let h = Hardening::new(vec![[250.0, 0.0], [900.0, 0.5]]).unwrap();
        for kind in KINDS {
            let el = Hex8::new(kind, &X, steel().shear()).unwrap();
            for large in [false, true] {
                let run = |u: &[P3; 8], m: &[Memory]| el.evaluate(&steel(), Some(&h), large, u, m).unwrap();
                let first = run(&wiggle(0.05), &el.fresh_memory());
                assert!(first.memory.iter().all(|m| m.equivalent > 0.01));
                let u = wiggle(0.05).map(|v| [1.3 * v[0], 0.8 * v[1], 1.2 * v[2] + 0.02 * v[0]]);
                let at = run(&u, &first.memory);
                let largest = at.tangent.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
                for c in 0..24 {
                    let moved = |d: f64| {
                        let mut u = u;
                        u[c / 3][c % 3] += d;
                        run(&u, &first.memory).force
                    };
                    let (a, b) = (moved(1e-6), moved(-1e-6));
                    for r in 0..24 {
                        let want = (a[r / 3][r % 3] - b[r / 3][r % 3]) / 2e-6;
                        assert!((at.tangent[r][c] - want).abs() < 1e-6 * largest, "{kind:?} {large} {r},{c}: {} {want}", at.tangent[r][c]);
                        assert!((at.tangent[r][c] - at.tangent[c][r]).abs() < 1e-10 * largest, "對稱");
                    }
                }
            }
        }
    }

    /// 變形後再剛體轉動，應力跟著轉、能量不變；只有轉動時沒有應力。
    #[test]
    fn rotation_creates_no_stress() {
        let (s, c) = 1.1f64.sin_cos();
        let turn = |p: P3| [c * p[0] - s * p[1], s * p[0] + c * p[1], p[2]];
        let h = Hardening::new(vec![[250.0, 0.0], [900.0, 0.5]]).unwrap();
        for kind in KINDS {
            let el = Hex8::new(kind, &X, steel().shear()).unwrap();
            for size in [0.0, 0.05] {
                let u = wiggle(size);
                let turned = std::array::from_fn(|i| {
                    let p = turn(std::array::from_fn(|a| X[i][a] + u[i][a]));
                    std::array::from_fn(|a| p[a] - X[i][a])
                });
                let run = |u: &[P3; 8]| el.evaluate(&steel(), Some(&h), true, u, &el.fresh_memory()).unwrap();
                let (a, b) = (run(&u), run(&turned));
                for (f, g) in a.force.iter().zip(&b.force) {
                    (0..3).for_each(|d| assert!((turn(*f)[d] - g[d]).abs() < 1e-8));
                }
                assert!((a.elastic + a.hourglass + a.dissipated - b.elastic - b.hourglass - b.dissipated).abs() < 1e-8);
                if size == 0.0 {
                    assert!(b.stress.iter().flatten().all(|s| s.abs() < 1e-8));
                }
            }
        }
    }

    /// 降伏後沙漏剛度不變：只有沙漏變形時，能量和線性元素一樣。
    #[test]
    fn hourglass_energy_matches_the_linear_element() {
        let el = Hex8::new(ElementType::C3D8R, &X, steel().shear()).unwrap();
        let g = el.hourglass.as_ref().unwrap().gamma[2];
        let u = g.map(|g| [0.01 * g, 0.0, -0.02 * g]);
        let h = Hardening::new(vec![[1.0, 0.0]]).unwrap();
        let got = el.evaluate(&steel(), Some(&h), false, &u, &el.fresh_memory()).unwrap().hourglass;
        assert!((got / el.hourglass_energy(&u) - 1.0).abs() < 1e-12);
    }

    /// 變形很小而且沒有降伏時，兩種描述都要和線性元素一樣。
    #[test]
    fn small_elastic_motion_matches_the_linear_element() {
        for kind in KINDS {
            let el = Hex8::new(kind, &X, steel().shear()).unwrap();
            let u = wiggle(1e-8);
            let (want, _) = el.force(&steel(), &u, &[[0.0; 3]; 8], 0.0);
            for large in [false, true] {
                let got = el.evaluate(&steel(), None, large, &u, &el.fresh_memory()).unwrap().force;
                for (g, w) in got.iter().flatten().zip(want.iter().flatten()) {
                    assert!((g - w).abs() < 1e-9, "{kind:?} {large}: {g} {w}");
                }
            }
        }
    }

    const TILTED: M3 = [[1.2, 0.1, -0.2], [0.3, 0.9, 0.1], [0.0, -0.1, 1.1]];
    const SYMMETRIC: M3 = [[4.0, 1.0, -0.5], [1.0, 3.0, 0.7], [-0.5, 0.7, 2.0]];

    fn same(got: &M3, want: &M3) {
        for (g, w) in got.iter().flatten().zip(want.iter().flatten()) {
            assert!((g - w).abs() < 1e-12, "得到 {got:?}，應為 {want:?}");
        }
    }

    fn times(a: &M3, b: &M3) -> M3 {
        std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
    }

    fn identity() -> M3 {
        std::array::from_fn(|i| std::array::from_fn(|j| f64::from(i == j)))
    }

    #[test]
    fn fresh_memory_has_one_entry_per_point() {
        for (kind, count) in KINDS.into_iter().zip([8, 1]) {
            assert_eq!(Hex8::new(kind, &X, 1.0).unwrap().fresh_memory(), vec![Memory::default(); count]);
        }
    }

    #[test]
    fn evaluate_has_no_answer_for_an_inverted_element() {
        let el = Hex8::new(ElementType::C3D8, &X, steel().shear()).unwrap();
        // 上下壓到翻面。
        let u = X.map(|p| [0.0, 0.0, -2.0 * p[2]]);
        assert!(el.evaluate(&steel(), None, true, &u, &el.fresh_memory()).is_none());
        assert!(el.evaluate(&steel(), None, false, &u, &el.fresh_memory()).is_some(), "小變形不看目前的形狀");
    }

    /// 力是能量的微分，剛度是力的微分；先剛體轉動再變形，能量不變。
    #[test]
    fn add_hourglass_derives_from_an_energy() {
        let el = Hex8::new(ElementType::C3D8R, &X, steel().shear()).unwrap();
        let run = |large: bool, u: &[P3; 8]| {
            let mut out = Evaluated { force: [[0.0; 3]; 8], tangent: [[0.0; 24]; 24], memory: Vec::new(), stress: Vec::new(), elastic: 0.0, hourglass: 0.0, dissipated: 0.0 };
            add_hourglass(&mut out, el.hourglass.as_ref().unwrap(), &el.points[0].grad, large, u);
            out
        };
        let u = wiggle(0.1);
        for large in [false, true] {
            let here = run(large, &u);
            let size = here.force.iter().flatten().fold(0.0f64, |m, f| m.max(f.abs()));
            assert!(here.hourglass > 0.0 && size > 0.0);
            for c in 0..24 {
                let at = |d: f64| {
                    let mut u = u;
                    u[c / 3][c % 3] += d;
                    run(large, &u)
                };
                let (plus, minus) = (at(1e-5), at(-1e-5));
                assert!(((plus.hourglass - minus.hourglass) / 2e-5 - here.force[c / 3][c % 3]).abs() < 1e-6 * size);
                for r in 0..24 {
                    let slope = (plus.force[r / 3][r % 3] - minus.force[r / 3][r % 3]) / 2e-5;
                    assert!((slope - here.tangent[r][c]).abs() < 1e-5 * size);
                }
            }
        }
        // 繞 z 轉 90 度。
        let turned: [P3; 8] = std::array::from_fn(|i| {
            let p: P3 = std::array::from_fn(|a| X[i][a] + u[i][a]);
            [-p[1] - X[i][0], p[0] - X[i][1], p[2] - X[i][2]]
        });
        assert!((run(true, &turned).hourglass / run(true, &u).hourglass - 1.0).abs() < 1e-12);
    }

    /// 和線性元素的一個積分點比較：同樣的梯度、應力與材料剛度，要得到同樣的力與剛度。
    #[test]
    fn add_material_assembles_force_and_stiffness() {
        let m = steel();
        let el = Hex8::new(ElementType::C3D8R { hourglass: 0.0 }, &X, m.shear()).unwrap();
        let u = wiggle(1e-3);
        let d: [Voigt; 6] = std::array::from_fn(|i| m.stress(&std::array::from_fn(|j| f64::from(i == j))));
        let mut out = Evaluated { force: [[0.0; 3]; 8], tangent: [[0.0; 24]; 24], memory: Vec::new(), stress: Vec::new(), elastic: 0.0, hourglass: 0.0, dissipated: 0.0 };
        add_material(&mut out, &el.points[0].grad, el.points[0].weight, &el.stresses(&m, &u)[0], &d);
        let (force, _) = el.force(&m, &u, &[[0.0; 3]; 8], 0.0);
        for (g, w) in out.force.iter().flatten().zip(force.iter().flatten()) {
            assert!((g - w).abs() < 1e-9);
        }
        for (g, w) in out.tangent.iter().flatten().zip(el.stiffness(&m).iter().flatten()) {
            assert!((g - w).abs() < 1e-6);
        }
    }

    /// 純剪應力 τ 的能量密度是 τ²/2G，單軸應力的偏量部分是 σ²/6G。
    #[test]
    fn deviatoric_energy_of_simple_states() {
        let g = steel().shear();
        let close = |got: f64, want: f64| assert!((got / want - 1.0).abs() < 1e-12);
        close(deviatoric_energy(&steel(), &[0.0, 0.0, 0.0, 0.0, 90.0, 0.0]), 8100.0 / (2.0 * g));
        close(deviatoric_energy(&steel(), &[60.0, -30.0, -30.0, 0.0, 0.0, 0.0]), 8100.0 / (6.0 * g));
    }

    #[test]
    fn add_outer_accumulates_the_outer_product() {
        let mut d = [[1.0; 6]; 6];
        add_outer(&mut d, 2.0, &[1.0, 0.0, 3.0, 0.0, 0.0, 0.0], &[0.0, 5.0, 0.0, 0.0, 0.0, 7.0]);
        assert_eq!(d[0], [1.0, 11.0, 1.0, 1.0, 1.0, 15.0]);
        assert_eq!(d[1], [1.0; 6]);
        assert_eq!(d[2], [1.0, 31.0, 1.0, 1.0, 1.0, 43.0]);
    }

    #[test]
    fn product_is_the_symmetric_dyad() {
        assert_eq!(product(&[1.0, 2.0, 3.0], &[4.0, 5.0, 6.0]), [8.0, 20.0, 36.0, 13.0, 18.0, 27.0]);
    }

    #[test]
    fn symmetric_unpacks_components() {
        assert_eq!(symmetric(&[1.0, 2.0, 3.0, 4.0, 5.0, 6.0], 10.0), [[11.0, 4.0, 5.0], [4.0, 12.0, 6.0], [5.0, 6.0, 13.0]]);
    }

    /// 分解成主軸與主值再組回來，要得到原本的矩陣。
    #[test]
    fn compose_undoes_eigen() {
        let (values, axes) = eigen(&SYMMETRIC);
        same(&symmetric(&compose(&axes, values), 0.0), &SYMMETRIC);
    }

    #[test]
    fn congruence_is_f_s_f_transposed() {
        let transposed = std::array::from_fn(|i| std::array::from_fn(|j| TILTED[j][i]));
        same(&congruence(&TILTED, &SYMMETRIC), &times(&times(&TILTED, &SYMMETRIC), &transposed));
    }

    #[test]
    fn invert_gives_the_inverse_and_determinant() {
        let (inverse, det) = invert(&TILTED).unwrap();
        same(&times(&TILTED, &inverse), &identity());
        assert!((det - (1.2 * (0.99 + 0.01) - 0.1 * 0.33 + 0.2 * 0.03)).abs() < 1e-12);
        assert!(invert(&[[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]).is_none(), "翻面");
        assert!(invert(&[[f64::NAN; 3]; 3]).is_none());
    }

    #[test]
    fn eigen_finds_orthonormal_axes() {
        let (values, axes) = eigen(&SYMMETRIC);
        assert!((values.iter().sum::<f64>() - 9.0).abs() < 1e-12, "跡不變");
        for i in 0..3 {
            for j in 0..3 {
                let dot: f64 = (0..3).map(|k| axes[i][k] * axes[j][k]).sum();
                assert!((dot - f64::from(i == j)).abs() < 1e-12);
            }
            for r in 0..3 {
                let mv: f64 = (0..3).map(|k| SYMMETRIC[r][k] * axes[i][k]).sum();
                assert!((mv - values[i] * axes[i][r]).abs() < 1e-12);
            }
        }
        // 主值相同、已經是對角矩陣，以及 NaN 都要能結束。
        assert_eq!(eigen(&identity()), ([1.0; 3], identity()));
        assert!(eigen(&[[f64::NAN; 3]; 3]).0[0].is_nan());
    }
}
