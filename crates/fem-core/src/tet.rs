//! 四面體元素 C3D4 與 C3D10，節點順序、面與積分點的編號都和 Abaqus 相同。
//!
//! 用體積座標 L = (L1, L2, L3, L4)，四個值加起來是 1，L_i 在第 i 個角點是 1。
//!
//! - C3D4：N_i = L_i，整個元素的應變相同，只要一個積分點。受彎時明顯過硬。
//! - C3D10：角點 N_i = L_i (2 L_i - 1)，邊中點 N = 4 L_i L_j，用 4 個高斯點。應變是線性變化，受彎時準確。

use crate::{Elastic, P3, Voigt};

/// 五到十號節點在哪兩個角點之間。
pub const EDGES: [[usize; 2]; 6] = [[0, 1], [1, 2], [0, 2], [0, 3], [1, 3], [2, 3]];
/// 四個面：三個角點，以及依序在它們之間的邊中點。從外側看是逆時針，編號順序和 Abaqus 的 S1 到 S4 相同。
pub const FACES: [[usize; 6]; 4] = [[0, 2, 1, 6, 5, 4], [0, 1, 3, 4, 8, 7], [1, 2, 3, 5, 9, 8], [2, 0, 3, 6, 7, 9]];

type L4 = [f64; 4];

/// ∫ 精確到二次式的四個點，依序靠近四個角點。
fn gauss_points() -> [L4; 4] {
    let b = (5.0 - 5f64.sqrt()) / 20.0;
    std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 - 3.0 * b } else { b }))
}

/// 形狀函數，`n` 是節點數（4 或 10）。
pub fn shape(l: L4, n: usize) -> Vec<f64> {
    if n == 4 {
        return l.to_vec();
    }
    l.iter().map(|l| l * (2.0 * l - 1.0)).chain(EDGES.iter().map(|&[i, j]| 4.0 * l[i] * l[j])).collect()
}

/// 每個節點的 ∂N/∂L1 到 ∂N/∂L4，把四個體積座標當成互相獨立。
fn shape_derivative(l: L4, n: usize) -> Vec<L4> {
    let one = |i: usize, v: f64| -> L4 { std::array::from_fn(|k| if k == i { v } else { 0.0 }) };
    if n == 4 {
        return (0..4).map(|i| one(i, 1.0)).collect();
    }
    (0..4).map(|i| one(i, 4.0 * l[i] - 1.0)).chain(EDGES.iter().map(|&[i, j]| {
        let mut d = one(i, 4.0 * l[j]);
        d[j] = 4.0 * l[i];
        d
    })).collect()
}

/// 對實際座標的梯度，與體積除以體積座標範圍的比值（直邊的元素就是體積）。翻面時沒有答案。
fn gradient(x: &[P3], l: L4) -> Option<(Vec<P3>, f64)> {
    let d = shape_derivative(l, x.len());
    // 以 L2、L3、L4 為自變數，L1 = 1 - L2 - L3 - L4。j[a][b] = ∂x_b/∂L_(a+2)
    let j: [P3; 3] = std::array::from_fn(|a| std::array::from_fn(|b| d.iter().zip(x).map(|(d, x)| (d[a + 1] - d[0]) * x[b]).sum()));
    let cross = |a: P3, b: P3| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let c = [cross(j[1], j[2]), cross(j[2], j[0]), cross(j[0], j[1])];
    let det: f64 = (0..3).map(|b| j[0][b] * c[0][b]).sum();
    if !(det.is_finite() && det > 0.0) {
        return None;
    }
    let g = d.iter().map(|d| std::array::from_fn(|b| (0..3).map(|a| (d[a + 1] - d[0]) * c[a][b] / det).sum())).collect();
    Some((g, det / 6.0))
}

/// 每個角點、邊中點與中心的 Jacobian 都是正的，元素才能用。直邊的元素只要體積是正的。
pub fn valid(x: &[P3]) -> bool {
    let nodes = (0..4).map(|i| std::array::from_fn(|j| f64::from(i == j)));
    let middles = EDGES.iter().map(|e| std::array::from_fn(|j| if e.contains(&j) { 0.5 } else { 0.0 }));
    nodes.chain(middles).chain(gauss_points()).all(|l| gradient(x, l).is_some())
}

/// 元素品質，和 Abaqus 的 shape factor 相同：體積除以外接球相同的正四面體的體積，只看四個角點。
/// 正四面體是 1，攤平是 0，翻面是負的。
pub fn quality(x: &[P3; 4]) -> f64 {
    let d = |i: usize, j: usize| (0..3).map(|a| (x[i][a] - x[j][a]).powi(2)).sum::<f64>().sqrt();
    let v: [P3; 3] = std::array::from_fn(|i| std::array::from_fn(|a| x[i + 1][a] - x[0][a]));
    let v6 = v[0][0] * (v[1][1] * v[2][2] - v[1][2] * v[2][1]) - v[0][1] * (v[1][0] * v[2][2] - v[1][2] * v[2][0])
        + v[0][2] * (v[1][0] * v[2][1] - v[1][1] * v[2][0]);
    // 以三組對邊的乘積為邊長的三角形，面積除以體積的六倍就是外接球半徑。
    let (p, q, r) = (d(0, 1) * d(2, 3), d(0, 2) * d(1, 3), d(0, 3) * d(1, 2));
    let area = ((p + q + r) * (p + q - r) * (q + r - p) * (r + p - q)).max(0.0).sqrt() / 4.0;
    // 半徑 R 的正四面體，體積是 8 R³ / (9√3)。
    let ideal = 8.0 / (9.0 * 3f64.sqrt()) * area.powi(3);
    if v6 == 0.0 || ideal == 0.0 { 0.0 } else { v6.signum() * v6.powi(4) / 6.0 / ideal }
}

/// 三角形面上每個節點分到的 (有方向的面積, 面積)。`x` 是 3 個角點，或再加上 3 個邊中點。
pub fn face_weights(x: &[P3]) -> Vec<(P3, f64)> {
    let mut out = vec![([0.0; 3], 0.0); x.len()];
    for p in [[2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0], [1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0], [1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0]] {
        // 三角形是 L4 = 0 的四面體面。
        let l = [p[0], p[1], p[2], 0.0];
        // 邊中點依序在角點 12、23、31 之間，和 EDGES 的前三個相同。
        let (n, d) = (shape(l, if x.len() == 3 { 4 } else { 10 }), shape_derivative(l, if x.len() == 3 { 4 } else { 10 }));
        let id = |i: usize| if i < 3 { i } else { i + 1 };
        let along = |a: usize| -> P3 { std::array::from_fn(|b| x.iter().enumerate().map(|(i, x)| (d[id(i)][a] - d[id(i)][0]) * x[b]).sum()) };
        let (s, t) = (along(1), along(2));
        let normal = [s[1] * t[2] - s[2] * t[1], s[2] * t[0] - s[0] * t[2], s[0] * t[1] - s[1] * t[0]];
        let area = normal.iter().map(|c| c * c).sum::<f64>().sqrt();
        for (i, o) in out.iter_mut().enumerate() {
            (0..3).for_each(|a| o.0[a] += n[id(i)] * normal[a] / 6.0);
            o.1 += n[id(i)] * area / 6.0;
        }
    }
    out
}

struct Point {
    grad: Vec<P3>,
    weight: f64,
    at: L4,
}

impl Point {
    fn strain(&self, u: &[P3]) -> Voigt {
        let mut e = [0.0; 6];
        for (&[u, v, w], [x, y, z]) in u.iter().zip(&self.grad) {
            e[0] += x * u;
            e[1] += y * v;
            e[2] += z * w;
            e[3] += y * u + x * v;
            e[4] += z * u + x * w;
            e[5] += z * v + y * w;
        }
        e
    }
}

/// 算好的一個元素。
pub struct Tet {
    points: Vec<Point>,
}

impl Tet {
    /// `x` 是 4 或 10 個節點的位置。形狀不合格時沒有答案。
    pub fn new(x: &[P3]) -> Option<Self> {
        // 積分點都正常時，彎曲的角落仍可能翻面。
        if !valid(x) {
            return None;
        }
        let at = if x.len() == 4 { vec![[0.25; 4]] } else { gauss_points().to_vec() };
        let share = 1.0 / at.len() as f64;
        let points = at.into_iter().map(|at| gradient(x, at).map(|(grad, v)| Point { grad, weight: share * v, at })).collect::<Option<_>>()?;
        Some(Self { points })
    }

    /// 剛度矩陣，一列接一列；自由度順序是節點 1 的 x、y、z，節點 2 的 x、y、z……
    pub fn stiffness(&self, material: &Elastic) -> Vec<f64> {
        let n = self.points[0].grad.len();
        let mut k = vec![0.0; 9 * n * n];
        for p in &self.points {
            for (j, &[x, y, z]) in p.grad.iter().enumerate() {
                let strains = [[x, 0.0, 0.0, y, z, 0.0], [0.0, y, 0.0, x, 0.0, z], [0.0, 0.0, z, 0.0, x, y]];
                for (b, e) in strains.iter().enumerate() {
                    let s = material.stress(e);
                    for (i, &[x, y, z]) in p.grad.iter().enumerate() {
                        let f = [x * s[0] + y * s[3] + z * s[4], y * s[1] + x * s[3] + z * s[5], z * s[2] + x * s[4] + y * s[5]];
                        (0..3).for_each(|a| k[(3 * i + a) * 3 * n + 3 * j + b] += p.weight * f[a]);
                    }
                }
            }
        }
        k
    }

    /// 節點內力，等於剛度乘以位移。
    pub fn force(&self, material: &Elastic, u: &[P3]) -> Vec<P3> {
        let mut f = vec![[0.0; 3]; u.len()];
        for p in &self.points {
            let s = material.stress(&p.strain(u)).map(|s| p.weight * s);
            for (f, [x, y, z]) in f.iter_mut().zip(&p.grad) {
                f[0] += x * s[0] + y * s[3] + z * s[4];
                f[1] += y * s[1] + x * s[3] + z * s[5];
                f[2] += z * s[2] + x * s[4] + y * s[5];
            }
        }
        f
    }

    /// 各積分點的應力：C3D10 有 4 個，C3D4 有 1 個。
    pub fn stresses(&self, material: &Elastic, u: &[P3]) -> Vec<Voigt> {
        self.points.iter().map(|p| material.stress(&p.strain(u))).collect()
    }

    /// 把積分點的值外插到每個節點；四個積分點的值剛好決定一個線性分布。
    pub fn to_nodes(&self, values: &[Voigt]) -> Vec<Voigt> {
        let n = self.points[0].grad.len();
        if values.len() == 1 {
            return vec![values[0]; n];
        }
        // 第 i 個積分點的值 = b × 四個角點的和 + (1 - 4b) × 第 i 個角點，反過來解。
        let b = gauss_points()[0][1];
        let corner = |i: usize| -> Voigt {
            std::array::from_fn(|r| {
                let sum: f64 = values.iter().map(|v| v[r]).sum();
                (values[i][r] - b * sum) / (1.0 - 4.0 * b)
            })
        };
        let corners: [Voigt; 4] = std::array::from_fn(corner);
        corners.into_iter().chain(EDGES.iter().map(|&[i, j]| std::array::from_fn(|r| 0.5 * (corners[i][r] + corners[j][r])))).collect()
    }

    /// 每個節點分到的體積 ∫N dV，用來分配體積力。C3D10 的角點是負的。
    pub fn node_volumes(&self) -> Vec<f64> {
        let n = self.points[0].grad.len();
        let mut out = vec![0.0; n];
        for p in &self.points {
            out.iter_mut().zip(shape(p.at, n)).for_each(|(o, s)| *o += p.weight * s);
        }
        out
    }

    pub fn volume(&self) -> f64 {
        self.points.iter().map(|p| p.weight).sum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CORNERS: [P3; 4] = [[0.1, 0.0, 0.0], [2.0, 0.2, 0.0], [0.3, 1.5, 0.1], [0.2, 0.1, 1.2]];

    /// 邊中點稍微彎曲的十節點元素。
    fn curved() -> Vec<P3> {
        let mut x = straight();
        x[4][1] -= 0.05;
        x[9][2] += 0.04;
        x
    }

    fn straight() -> Vec<P3> {
        CORNERS.into_iter().chain(EDGES.map(|[i, j]| std::array::from_fn(|a| 0.5 * (CORNERS[i][a] + CORNERS[j][a])))).collect()
    }

    fn shapes() -> [Vec<P3>; 3] {
        [CORNERS.to_vec(), straight(), curved()]
    }

    fn material() -> Elastic {
        Elastic::new(200.0, 0.25).unwrap()
    }

    fn wiggle(n: usize) -> Vec<P3> {
        (0..n).map(|i| std::array::from_fn(|a| ((3 * i + a) as f64 * 1.7 + 0.4).sin())).collect()
    }

    fn close(got: &[f64], want: &[f64], tol: f64) {
        assert!(got.len() == want.len() && got.iter().zip(want).all(|(g, w)| (g - w).abs() <= tol), "得到 {got:?}，應為 {want:?}");
    }

    /// 位移是線性的，應變處處相同。
    fn linear(x: &[P3]) -> (Vec<P3>, Voigt) {
        const G: [P3; 3] = [[0.01, 0.02, -0.01], [0.03, -0.02, 0.04], [0.02, 0.01, 0.03]];
        let u = x.iter().map(|p| G.map(|row| (0..3).map(|a| row[a] * p[a]).sum())).collect();
        (u, [G[0][0], G[1][1], G[2][2], G[0][1] + G[1][0], G[0][2] + G[2][0], G[1][2] + G[2][1]])
    }

    /// 四個點要能精確積分二次式：∫ L_i L_j 的平均是 1/10（同一個）與 1/20。
    #[test]
    fn gauss_points_integrate_quadratics() {
        for i in 0..4 {
            for j in 0..4 {
                let mean = gauss_points().iter().map(|l| l[i] * l[j]).sum::<f64>() / 4.0;
                assert!((mean - if i == j { 0.1 } else { 0.05 }).abs() < 1e-15);
            }
        }
        assert!(gauss_points().iter().enumerate().all(|(i, l)| l[i] > 0.5), "依序靠近各角點");
    }

    #[test]
    fn shape_is_one_at_its_own_node() {
        let corners = (0..4).map(|i| std::array::from_fn(|j| f64::from(i == j)));
        let middles = EDGES.iter().map(|e| std::array::from_fn(|j| if e.contains(&j) { 0.5 } else { 0.0 }));
        for (i, l) in corners.chain(middles).enumerate() {
            close(&shape(l, 10), &(0..10).map(|j| f64::from(i == j)).collect::<Vec<_>>(), 1e-15);
        }
        assert_eq!(shape([0.1, 0.2, 0.3, 0.4], 4), [0.1, 0.2, 0.3, 0.4]);
    }

    #[test]
    fn shape_derivative_matches_finite_differences() {
        for n in [4, 10] {
            let l = [0.1, 0.2, 0.3, 0.4];
            for a in 0..4 {
                let at = |d: f64| {
                    let mut l = l;
                    l[a] += d;
                    shape(l, n)
                };
                let (plus, minus) = (at(1e-5), at(-1e-5));
                for (i, d) in shape_derivative(l, n).iter().enumerate() {
                    assert!((d[a] - (plus[i] - minus[i]) / 2e-5).abs() < 1e-9);
                }
            }
        }
    }

    #[test]
    fn gradient_recovers_positions() {
        for x in shapes() {
            let (g, _) = gradient(&x, [0.1, 0.2, 0.3, 0.4]).unwrap();
            for a in 0..3 {
                for b in 0..3 {
                    let got: f64 = x.iter().zip(&g).map(|(x, g)| x[a] * g[b]).sum();
                    assert!((got - f64::from(a == b)).abs() < 1e-12);
                }
            }
        }
        let mut turned = CORNERS;
        turned.swap(0, 1);
        assert!(gradient(&turned, [0.25; 4]).is_none());
    }

    #[test]
    fn valid_notices_a_folded_edge() {
        assert!(shapes().iter().all(|x| valid(x)));
        let mut folded = straight();
        folded[4] = CORNERS[2];
        assert!(!valid(&folded));
    }

    #[test]
    fn quality_of_regular_flat_and_inverted_tetrahedra() {
        let regular = [[1.0, 1.0, 1.0], [-1.0, 1.0, -1.0], [1.0, -1.0, -1.0], [-1.0, -1.0, 1.0]];
        assert!((quality(&regular) - 1.0).abs() < 1e-12);
        let [a, b, c, d] = regular;
        assert!((quality(&[b, a, c, d]) + 1.0).abs() < 1e-12);
        assert_eq!(quality(&[[0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0]]), 0.0);
    }

    /// 均勻壓力在直邊的二次三角形上，角點不受力，邊中點各三分之一。
    #[test]
    fn face_weights_share_the_area() {
        let x = [[0.0; 3], [2.0, 0.0, 0.0], [0.0, 3.0, 0.0]];
        for (directed, area) in face_weights(&x) {
            assert!((area - 1.0).abs() < 1e-12 && (directed[2] - 1.0).abs() < 1e-12);
        }
        let quadratic: Vec<P3> = x.into_iter().chain([[0, 1], [1, 2], [2, 0]].map(|[i, j]| std::array::from_fn(|a| 0.5 * (x[i][a] + x[j][a])))).collect();
        close(&face_weights(&quadratic).iter().map(|w| w.1).collect::<Vec<_>>(), &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0], 1e-12);
    }

    /// 封閉表面的有方向面積總和是 0，而且每個面都朝外。
    #[test]
    fn faces_point_outwards_and_close_the_element() {
        for x in shapes() {
            let count = if x.len() == 4 { 3 } else { 6 };
            let centre: P3 = std::array::from_fn(|a| x[..4].iter().map(|p| p[a]).sum::<f64>() / 4.0);
            let mut total = [0.0; 3];
            for f in FACES {
                let at: Vec<P3> = f[..count].iter().map(|&i| x[i]).collect();
                let area: P3 = std::array::from_fn(|a| face_weights(&at).iter().map(|w| w.0[a]).sum());
                assert!((0..3).map(|a| area[a] * (at[0][a] - centre[a])).sum::<f64>() > 0.0);
                (0..3).for_each(|a| total[a] += area[a]);
            }
            close(&total, &[0.0; 3], 1e-12);
        }
        for f in FACES {
            for i in 0..3 {
                let e = EDGES[f[3 + i] - 4];
                assert!(e.contains(&f[i]) && e.contains(&f[(i + 1) % 3]));
            }
        }
    }

    #[test]
    fn new_counts_points_and_refuses_bad_shapes() {
        assert_eq!(shapes().map(|x| Tet::new(&x).unwrap().points.len()), [1, 4, 4]);
        let mut turned = CORNERS;
        turned.swap(0, 1);
        assert!(Tet::new(&turned).is_none());
    }

    #[test]
    fn strain_and_stresses_are_exact_for_linear_fields() {
        for x in shapes() {
            let el = Tet::new(&x).unwrap();
            let (u, want) = linear(&x);
            for p in &el.points {
                close(&p.strain(&u), &want, 1e-14);
            }
            for s in el.stresses(&material(), &u) {
                close(&s, &material().stress(&want), 1e-11);
            }
        }
    }

    /// 純彎曲的位移是二次式，直邊的 C3D10 要完全正確。
    #[test]
    fn quadratic_elements_are_exact_in_bending() {
        let x = straight();
        // ν = 0：u = xy，v = -x²/2，應變只有 e11 = y。
        let u: Vec<P3> = x.iter().map(|p| [p[0] * p[1], -0.5 * p[0] * p[0], 0.0]).collect();
        let el = Tet::new(&x).unwrap();
        for p in &el.points {
            let y: f64 = shape(p.at, 10).iter().zip(&x).map(|(n, x)| n * x[1]).sum();
            close(&p.strain(&u), &[y, 0.0, 0.0, 0.0, 0.0, 0.0], 1e-13);
        }
    }

    #[test]
    fn stiffness_is_symmetric_and_matches_the_force() {
        for x in shapes() {
            let el = Tet::new(&x).unwrap();
            let (k, n) = (el.stiffness(&material()), 3 * x.len());
            let u = wiggle(x.len());
            let f = el.force(&material(), &u);
            for r in 0..n {
                let ku: f64 = (0..n).map(|c| k[r * n + c] * u[c / 3][c % 3]).sum();
                assert!((ku - f[r / 3][r % 3]).abs() < 1e-9);
                assert!((0..n).all(|c| (k[r * n + c] - k[c * n + r]).abs() < 1e-10));
            }
            // 平移與轉動都不受力。
            let turn: Vec<P3> = x.iter().map(|p| [1.0 - p[1], 2.0 + p[0], 3.0]).collect();
            close(el.force(&material(), &turn).as_flattened(), &vec![0.0; n], 1e-11);
        }
    }

    #[test]
    fn to_nodes_extrapolates_linear_values() {
        let x = straight();
        let el = Tet::new(&x).unwrap();
        let value = |p: P3| -> Voigt { std::array::from_fn(|r| r as f64 + p[0] - 2.0 * p[1] + 0.5 * p[2]) };
        let at_points: Vec<Voigt> = el.points.iter().map(|q| value(std::array::from_fn(|a| (0..4).map(|i| q.at[i] * x[i][a]).sum()))).collect();
        for (got, p) in el.to_nodes(&at_points).iter().zip(&x) {
            close(got, &value(*p), 1e-12);
        }
        assert_eq!(Tet::new(&CORNERS).unwrap().to_nodes(&[[7.0; 6]]), [[7.0; 6]; 4]);
    }

    #[test]
    fn volumes_add_up() {
        let v = Tet::new(&CORNERS).unwrap().volume();
        close(&Tet::new(&CORNERS).unwrap().node_volumes(), &[v / 4.0; 4], 1e-14);
        let el = Tet::new(&straight()).unwrap();
        assert!((el.volume() - v).abs() < 1e-13);
        close(&el.node_volumes(), &[-v / 20.0, -v / 20.0, -v / 20.0, -v / 20.0, v / 5.0, v / 5.0, v / 5.0, v / 5.0, v / 5.0, v / 5.0], 1e-13);
    }
}
