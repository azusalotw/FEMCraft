use crate::P3;

/// 六面體網格。節點順序和 Abaqus 的 C3D8 相同：1 到 4 是底面逆時針，5 到 8 在它們正上方（這裡從 0 編號）。
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub nodes: Vec<P3>,
    pub hexes: Vec<[usize; 8]>,
}

/// 元素的六個面，節點順序從外側看是逆時針。編號順序和 Abaqus 的 S1 到 S6 相同。
pub const HEX_FACES: [[usize; 4]; 6] =
    [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];

impl Mesh {
    /// 長方體的規則網格，三個方向各切 `n` 份。
    pub fn block(lo: P3, hi: P3, n: [usize; 3]) -> Self {
        let [nx, ny, nz] = n;
        let id = |i, j, k| i + (nx + 1) * (j + (ny + 1) * k);
        let at = |a: usize, i: usize| lo[a] + (hi[a] - lo[a]) * i as f64 / n[a] as f64;
        let mut mesh = Self::default();
        for k in 0..=nz {
            for j in 0..=ny {
                mesh.nodes.extend((0..=nx).map(|i| [at(0, i), at(1, j), at(2, k)]));
            }
        }
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let ring = |k| [id(i, j, k), id(i + 1, j, k), id(i + 1, j + 1, k), id(i, j + 1, k)];
                    let ([a, b, c, d], [e, f, g, h]) = (ring(k), ring(k + 1));
                    mesh.hexes.push([a, b, c, d, e, f, g, h]);
                }
            }
        }
        mesh
    }

    /// 符合條件的節點編號。
    pub fn nodes_where(&self, keep: impl Fn(P3) -> bool) -> Vec<usize> {
        (0..self.nodes.len()).filter(|&i| keep(self.nodes[i])).collect()
    }

    /// 表面：只屬於一個元素的面，以 (元素, 面) 表示。
    pub fn boundary(&self) -> Vec<(usize, usize)> {
        let mut seen = std::collections::BTreeMap::<[usize; 4], Vec<(usize, usize)>>::new();
        for (e, hex) in self.hexes.iter().enumerate() {
            for (f, face) in HEX_FACES.iter().enumerate() {
                let mut key = face.map(|i| hex[i]);
                key.sort_unstable();
                seen.entry(key).or_default().push((e, f));
            }
        }
        let mut out: Vec<_> = seen.into_values().filter(|v| v.len() == 1).map(|v| v[0]).collect();
        out.sort_unstable();
        out
    }

    pub fn face_nodes(&self, (element, face): (usize, usize)) -> [usize; 4] {
        HEX_FACES[face].map(|i| self.hexes[element][i])
    }
}
