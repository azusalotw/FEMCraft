use crate::{P3, tet};
use serde::{Deserialize, Serialize};

/// 實體網格。元素編號依序是六面體、四節點四面體、十節點四面體，節點順序都和 Abaqus 相同（這裡從 0 編號）。
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Mesh {
    pub nodes: Vec<P3>,
    /// C3D8 與 C3D8R：1 到 4 是底面逆時針，5 到 8 在它們正上方。
    pub hexes: Vec<[usize; 8]>,
    /// C3D4：從第 4 點看，1 到 3 是逆時針。
    pub tet4: Vec<[usize; 4]>,
    /// C3D10：前四個和 C3D4 相同，5 到 10 在 12、23、31、14、24、34 之間。
    pub tet10: Vec<[usize; 10]>,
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

    /// 每個六面體切成 6 個 C3D4，相鄰的六面體方向一致時切面會對齊（`block` 的網格就是）。
    pub fn into_tet4(mut self) -> Self {
        const AROUND: [[usize; 2]; 6] = [[1, 2], [2, 3], [3, 7], [7, 4], [4, 5], [5, 1]];
        let hexes = std::mem::take(&mut self.hexes);
        self.tet4.extend(hexes.iter().flat_map(|h| AROUND.map(|[a, b]| [h[0], h[a], h[b], h[6]])));
        self
    }

    /// C3D4 加上邊中點，變成 C3D10。新節點接在後面，放在直線的中點。
    pub fn into_tet10(mut self) -> Self {
        let mut middles = std::collections::HashMap::new();
        for t in std::mem::take(&mut self.tet4) {
            let mut all = [0; 10];
            all[..4].copy_from_slice(&t);
            for (k, [i, j]) in tet::EDGES.into_iter().enumerate() {
                let (a, b) = (t[i].min(t[j]), t[i].max(t[j]));
                all[4 + k] = *middles.entry((a, b)).or_insert_with(|| {
                    self.nodes.push(std::array::from_fn(|x| 0.5 * (self.nodes[a][x] + self.nodes[b][x])));
                    self.nodes.len() - 1
                });
            }
            self.tet10.push(all);
        }
        self
    }

    /// 元素數量。
    pub fn count(&self) -> usize {
        self.hexes.len() + self.tet4.len() + self.tet10.len()
    }

    /// 第 `e` 個元素的節點。
    pub fn element(&self, e: usize) -> &[usize] {
        let (hexes, tet4) = (self.hexes.len(), self.tet4.len());
        if e < hexes {
            &self.hexes[e]
        } else if e < hexes + tet4 {
            &self.tet4[e - hexes]
        } else {
            &self.tet10[e - hexes - tet4]
        }
    }

    /// 元素面的節點：角點從外側看是逆時針，後面接著依序在它們之間的邊中點（只有 C3D10 有）。
    pub fn facet(&self, (element, face): (usize, usize)) -> Vec<usize> {
        let nodes = self.element(element);
        let local: &[usize] = match nodes.len() {
            8 => &HEX_FACES[face],
            4 => &tet::FACES[face][..3],
            _ => &tet::FACES[face],
        };
        local.iter().map(|&i| nodes[i]).collect()
    }

    /// 表面：只屬於一個元素的面，以 (元素, 面) 表示。
    pub fn boundary(&self) -> Vec<(usize, usize)> {
        let mut seen = std::collections::BTreeMap::<Vec<usize>, Vec<(usize, usize)>>::new();
        for e in 0..self.count() {
            let (faces, corners) = if self.element(e).len() == 8 { (6, 4) } else { (4, 3) };
            for f in 0..faces {
                let mut key = self.facet((e, f));
                key.truncate(corners);
                key.sort_unstable();
                seen.entry(key).or_default().push((e, f));
            }
        }
        let mut out: Vec<_> = seen.into_values().filter(|v| v.len() == 1).map(|v| v[0]).collect();
        out.sort_unstable();
        out
    }

    /// 六面體的面的四個節點。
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

    /// 一個六面體旁邊放兩種四面體，編號依序排下去。
    fn mixed() -> Mesh {
        let mut m = Mesh::block([0.0; 3], [1.0; 3], [1; 3]);
        m.nodes.extend([[0.0; 3]; 14]);
        m.tet4.push([8, 9, 10, 11]);
        m.tet10.push(std::array::from_fn(|i| 12 + i));
        m
    }

    #[test]
    fn hexes_split_into_tetrahedra() {
        let m = two().into_tet4();
        assert_eq!((m.count(), m.tet4.len(), m.nodes.len()), (12, 12, 12));
        let volume = |m: &Mesh| (0..m.count()).map(|e| tet::Tet::new(&m.element(e).iter().map(|&i| m.nodes[i]).collect::<Vec<_>>()).unwrap().volume()).sum::<f64>();
        assert!((volume(&m) - 24.0).abs() < 1e-12);
        // 切面對齊時，表面每個四邊形剛好是兩個三角形。
        assert_eq!(m.boundary().len(), 20);
        let q = m.into_tet10();
        // 12 個頂點，加上 20 條格線、11 條面對角線（含中間的面）與 2 條體對角線的中點。
        assert_eq!((q.tet10.len(), q.nodes.len()), (12, 12 + 20 + 11 + 2));
        assert!((volume(&q) - 24.0).abs() < 1e-12 && q.boundary().len() == 20);
    }

    #[test]
    fn elements_are_numbered_by_kind() {
        let m = mixed();
        assert_eq!(m.count(), 3);
        assert_eq!([0, 1, 2].map(|e| m.element(e).len()), [8, 4, 10]);
        assert_eq!(m.element(1), [8, 9, 10, 11]);
    }

    #[test]
    fn facet_lists_corners_then_middles() {
        let m = mixed();
        assert_eq!(m.facet((0, 1)), m.face_nodes((0, 1)));
        assert_eq!(m.facet((1, 0)), [8, 10, 9]);
        assert_eq!(m.facet((2, 1)), [12, 13, 15, 16, 20, 19]);
        assert_eq!(m.boundary().len(), 6 + 4 + 4);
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
