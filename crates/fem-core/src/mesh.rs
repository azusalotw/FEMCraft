use crate::P3;
use serde::{Deserialize, Serialize};

/// 六面體網格。節點順序和 Abaqus 的 C3D8 相同：1 到 4 是底面逆時針，5 到 8 在它們正上方（這裡從 0 編號）。
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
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

#[cfg(test)]
mod tests {
    use super::*;

    fn two() -> Mesh {
        Mesh::block([1.0, 0.0, 0.0], [5.0, 3.0, 2.0], [2, 1, 1])
    }

    #[test]
    fn block_places_nodes_and_elements_regularly() {
        let m = two();
        assert_eq!(m.nodes.len(), 3 * 2 * 2);
        assert_eq!(m.nodes[..3], [[1.0, 0.0, 0.0], [3.0, 0.0, 0.0], [5.0, 0.0, 0.0]]);
        assert_eq!(m.nodes[11], [5.0, 3.0, 2.0]);
        assert_eq!(m.hexes, [[0, 1, 4, 3, 6, 7, 10, 9], [1, 2, 5, 4, 7, 8, 11, 10]]);
    }

    #[test]
    fn nodes_where_returns_matching_ids_in_order() {
        assert_eq!(two().nodes_where(|p| p[0] == 5.0), [2, 5, 8, 11]);
        assert!(two().nodes_where(|p| p[0] > 9.0).is_empty());
    }

    #[test]
    fn boundary_leaves_out_the_shared_face() {
        let outside = two().boundary();
        assert_eq!(outside.len(), 10);
        // 第 0 個元素的 +x 面和第 1 個元素的 -x 面貼在一起。
        assert!(!outside.contains(&(0, 3)) && !outside.contains(&(1, 5)));
        assert!(outside.is_sorted());
    }

    /// 每個面的節點從外側看是逆時針：法線要背向元素中心。
    #[test]
    fn face_nodes_run_counter_clockwise_from_outside() {
        let m = Mesh::block([-1.0; 3], [1.0; 3], [1; 3]);
        let outward = [[0.0, 0.0, -1.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]];
        for (face, want) in outward.into_iter().enumerate() {
            let x = m.face_nodes((0, face)).map(|i| m.nodes[i]);
            let side = |to: usize| -> P3 { std::array::from_fn(|a| (x[to][a] - x[0][a]) / 2.0) };
            let (a, b) = (side(1), side(3));
            let normal = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
            assert_eq!(normal, want, "第 {face} 面");
        }
    }
}
