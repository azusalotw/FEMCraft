//! 判斷實體是不是變形的長方體，並替它定出三個方向。

use fem_core::{HEX_FACES, hex8::CORNERS};
use fem_geom::{OrientedEdge, Solid};
use std::collections::BTreeMap;

#[derive(Clone, Copy, Debug, PartialEq, Eq, thiserror::Error)]
pub enum Unmeshable {
    #[error("有 {0} 個面，需要剛好 6 個")]
    Faces(usize),
    #[error("第 {} 面有孔，請切過孔中心", .0 + 1)]
    Hole(usize),
    #[error("第 {} 面有 {} 條邊，需要剛好 4 條", .0 + 1, .1)]
    Sides(usize, usize),
    #[error("面的連接方式不像長方體")]
    Shape,
}

pub struct Block {
    /// `edges[軸][i]`：平行於該軸的 4 條邊，i 的兩個位元是另外兩軸（依序）在 0 或 1 側。
    /// `forward` 表示邊的方向和軸相同。
    pub edges: [[OrientedEdge; 4]; 3],
    /// 幾何面的編號，順序和 `HEX_FACES` 相同。
    pub faces: [usize; 6],
}

pub fn check(solid: &Solid) -> Result<Block, Unmeshable> {
    let faces = solid.faces();
    // 先報告有孔的面，因為那最能告訴使用者該切哪裡。
    if let Some(i) = faces.iter().position(|f| f.loops.len() > 1) {
        return Err(Unmeshable::Hole(i));
    }
    if faces.len() != 6 {
        return Err(Unmeshable::Faces(faces.len()));
    }
    if let Some((i, n)) = faces.iter().map(|f| f.loops.iter().map(Vec::len).sum()).enumerate().find(|&(_, n)| n != 4) {
        return Err(Unmeshable::Sides(i, n));
    }
    build(solid).ok_or(Unmeshable::Shape)
}

fn build(solid: &Solid) -> Option<Block> {
    let ends = |e: usize| solid.edges()[e].vertices;
    let between: BTreeMap<[usize; 2], usize> = (0..solid.edges().len()).map(|e| (sorted(ends(e)), e)).collect();
    if between.len() != 12 || solid.edges().len() != 12 {
        return None;
    }
    let ring = |f: usize| -> Vec<usize> {
        solid.faces()[f].loops[0].iter().map(|e| ends(e.edge)[usize::from(!e.forward)]).collect()
    };
    let bottom = ring(0);
    let top: Vec<usize> = bottom.iter().map(|&v| {
        between.keys().find_map(|&[a, b]| {
            let other = if a == v { b } else if b == v { a } else { return None };
            (!bottom.contains(&other)).then_some(other)
        })
    }).collect::<Option<_>>()?;
    let mut corner: [usize; 8] = [bottom, top].concat().try_into().ok()?;
    if handedness(solid, &corner) < 0.0 {
        corner.rotate_left(4);
    }

    let at = |bits: [usize; 3]| {
        let c = bits.map(|b| if b == 1 { 1.0 } else { -1.0 });
        CORNERS.iter().position(|k| *k == c).map(|i| corner[i])
    };
    let mut edges = [[OrientedEdge { edge: 0, forward: true }; 4]; 3];
    for (axis, row) in edges.iter_mut().enumerate() {
        for (i, slot) in row.iter_mut().enumerate() {
            let mut bits = [0; 3];
            let [b, c] = others(axis);
            (bits[b], bits[c]) = (i & 1, i >> 1);
            let from = at(bits)?;
            bits[axis] = 1;
            let edge = *between.get(&sorted([from, at(bits)?]))?;
            *slot = OrientedEdge { edge, forward: ends(edge)[0] == from };
        }
    }
    let mut faces = [0; 6];
    for (slot, local) in faces.iter_mut().zip(HEX_FACES) {
        let mut want = local.map(|i| corner[i]);
        want.sort_unstable();
        *slot = (0..6).find(|&f| {
            let mut have = ring(f);
            have.sort_unstable();
            have == want
        })?;
    }
    Some(Block { edges, faces })
}

/// 另外兩個軸，由小到大。
pub fn others(axis: usize) -> [usize; 2] {
    [[1, 2], [0, 2], [0, 1]][axis]
}

fn sorted([a, b]: [usize; 2]) -> [usize; 2] {
    [a.min(b), a.max(b)]
}

/// 八個角的平均右手性；負值表示要把上下對調，元素體積才會是正的。
fn handedness(solid: &Solid, corner: &[usize; 8]) -> f64 {
    let x = corner.map(|v| solid.vertices()[v]);
    fem_core::hex8::signed_volume(&x)
}
