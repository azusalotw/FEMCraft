//! 找射線會碰到哪些面：把面的外框由小到大一層一層包起來，不碰到外框就不必看裡面。

use crate::P3;

/// 一個外框裡最多放幾個面。
const LEAF: usize = 4;

/// 平行座標軸的外框。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bounds {
    pub lo: P3,
    pub hi: P3,
}

impl Bounds {
    pub const EMPTY: Self = Self { lo: [f64::INFINITY; 3], hi: [f64::NEG_INFINITY; 3] };

    pub fn around(points: impl IntoIterator<Item = P3>) -> Self {
        points.into_iter().fold(Self::EMPTY, |b, p| b.join(&Self { lo: p, hi: p }))
    }

    pub fn join(&self, other: &Self) -> Self {
        Self { lo: std::array::from_fn(|a| self.lo[a].min(other.lo[a])), hi: std::array::from_fn(|a| self.hi[a].max(other.hi[a])) }
    }

    pub fn touches(&self, other: &Self) -> bool {
        (0..3).all(|a| self.lo[a] <= other.hi[a] && other.lo[a] <= self.hi[a])
    }
}

/// 外框的樹。子節點一定排在父節點後面，所以由後往前就能更新全部外框。
#[derive(Clone, Debug)]
pub struct Tree {
    nodes: Vec<Node>,
    order: Vec<usize>,
}

#[derive(Clone, Debug)]
struct Node {
    bounds: Bounds,
    /// `order` 裡的範圍。
    first: usize,
    count: usize,
    /// 兩個子節點；沒有時就是最底層。
    children: Option<[usize; 2]>,
}

impl Tree {
    pub fn new(boxes: &[Bounds]) -> Self {
        let mut tree = Self { nodes: Vec::new(), order: (0..boxes.len()).collect() };
        tree.build(boxes, 0, boxes.len());
        tree
    }

    fn build(&mut self, boxes: &[Bounds], first: usize, count: usize) -> usize {
        let bounds = self.order[first..first + count].iter().fold(Bounds::EMPTY, |b, &i| b.join(&boxes[i]));
        let id = self.nodes.len();
        self.nodes.push(Node { bounds, first, count, children: None });
        if count > LEAF {
            let axis = (0..3).max_by(|&a, &b| (bounds.hi[a] - bounds.lo[a]).total_cmp(&(bounds.hi[b] - bounds.lo[b]))).unwrap_or(0);
            let half = count / 2;
            self.order[first..first + count].select_nth_unstable_by(half, |&i, &j| {
                (boxes[i].lo[axis] + boxes[i].hi[axis]).total_cmp(&(boxes[j].lo[axis] + boxes[j].hi[axis]))
            });
            let left = self.build(boxes, first, half);
            let right = self.build(boxes, first + half, count - half);
            self.nodes[id].children = Some([left, right]);
        }
        id
    }

    /// 面移動之後更新外框，分組不變。
    pub fn refit(&mut self, boxes: &[Bounds]) {
        for id in (0..self.nodes.len()).rev() {
            let Node { first, count, children, .. } = self.nodes[id];
            self.nodes[id].bounds = match children {
                Some([a, b]) => self.nodes[a].bounds.join(&self.nodes[b].bounds),
                None => self.order[first..first + count].iter().fold(Bounds::EMPTY, |b, &i| b.join(&boxes[i])),
            };
        }
    }

    /// 可能碰到 `area` 的面，寧可多給也不會漏。
    pub fn find(&self, area: &Bounds, found: &mut Vec<usize>) {
        found.clear();
        let mut waiting = vec![0];
        while let Some(id) = waiting.pop() {
            let node = &self.nodes[id];
            if node.bounds.touches(area) {
                match node.children {
                    Some(children) => waiting.extend(children),
                    None => found.extend(&self.order[node.first..node.first + node.count]),
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unit(x: f64) -> Bounds {
        Bounds { lo: [x, 0.0, 0.0], hi: [x + 1.0, 1.0, 1.0] }
    }

    #[test]
    fn around_and_join_cover_everything() {
        let b = Bounds::around([[1.0, 5.0, -1.0], [0.0, 7.0, 2.0]]);
        assert_eq!(b, Bounds { lo: [0.0, 5.0, -1.0], hi: [1.0, 7.0, 2.0] });
        assert_eq!(b.join(&Bounds::EMPTY), b);
        assert_eq!(unit(0.0).join(&unit(3.0)).hi, [4.0, 1.0, 1.0]);
    }

    #[test]
    fn touches_includes_the_border() {
        assert!(unit(0.0).touches(&unit(1.0)), "剛好碰到也算");
        assert!(!unit(0.0).touches(&unit(1.5)));
        assert!(!Bounds::EMPTY.touches(&unit(0.0)));
    }

    /// 和逐一檢查的答案比較。
    fn check(tree: &Tree, boxes: &[Bounds]) {
        let mut found = Vec::new();
        for i in 0..40 {
            let area = Bounds::around([[0.7 * f64::from(i) - 3.4, 0.2, 0.2], [0.7 * f64::from(i) - 2.6, 0.6, 0.6]]);
            tree.find(&area, &mut found);
            let want = (0..boxes.len()).filter(|&b| boxes[b].touches(&area));
            assert!(want.into_iter().all(|b| found.contains(&b)));
            assert!(found.len() <= 3 * LEAF, "只給附近的");
        }
    }

    #[test]
    fn new_build_and_find_miss_nothing() {
        let boxes: Vec<Bounds> = (0..23).map(|i| unit(f64::from(i * 7 % 23))).collect();
        let tree = Tree::new(&boxes);
        assert_eq!(tree.nodes[0].count, 23);
        assert!(tree.nodes.iter().enumerate().all(|(i, n)| n.children.is_none_or(|c| c[0] > i && c[1] > i)));
        check(&tree, &boxes);
        let mut found = vec![9];
        Tree::new(&[]).find(&unit(0.0), &mut found);
        assert!(found.is_empty());
    }

    #[test]
    fn refit_follows_moved_faces() {
        let mut boxes: Vec<Bounds> = (0..23).map(|i| unit(f64::from(i))).collect();
        let mut tree = Tree::new(&boxes);
        boxes.iter_mut().for_each(|b| *b = unit(b.lo[0] - 4.0));
        tree.refit(&boxes);
        check(&tree, &boxes);
    }
}
