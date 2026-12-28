//! 單元測試共用的零件。

use fem_geom::{CutPlane, Cutter, P3, Solid, read_step};

fn load(step: &str) -> Solid {
    read_step(step).unwrap().solids.remove(0)
}

/// 半徑 20、高 60，上面接半徑 12、高 60。
pub fn shaft() -> Solid {
    load(include_str!("../../fem-geom/tests/data/shaft.step"))
}

/// 200×100×10 的板，中央孔半徑 20。
pub fn plate_hole() -> Solid {
    load(include_str!("../../fem-geom/tests/data/plate_hole.step"))
}

pub fn h_beam() -> Solid {
    load(include_str!("../../fem-geom/tests/data/h_beam.step"))
}

pub fn cut(parts: &[Solid], origin: P3, normal: P3) -> Vec<Solid> {
    let plane = Cutter::Plane(CutPlane::new(origin, normal).unwrap());
    parts.iter().flat_map(|p| p.split(&plane).unwrap()).collect()
}

/// 4×2×1 的長方體。
pub fn brick() -> Solid {
    Solid::block([0.0; 3], [4.0, 2.0, 1.0]).unwrap()
}

/// 底面是直角邊 2 的等腰直角三角形，高 3。
pub fn wedge() -> Solid {
    cut(&[Solid::block([0.0; 3], [2.0, 2.0, 3.0]).unwrap()], [0.0; 3], [1.0, -1.0, 0.0]).remove(0)
}

/// 四分之一的圓柱，半徑 20、高 40；兩端是三邊形，一個側面是曲面。
pub fn quarter() -> Solid {
    // 底面上還有一圈半徑 12 的線，兩端都切掉才是單純的扇形。
    let above = |z: f64, parts: Vec<Solid>| parts.into_iter().find(|p| (p.bounds().unwrap()[0][2] - z).abs() < 1.0).unwrap();
    let rest = above(10.0, cut(&[shaft()], [0.0, 0.0, 10.0], [0.0, 0.0, 1.0]));
    let middle = above(10.0, cut(&[rest], [0.0, 0.0, 50.0], [0.0, 0.0, 1.0]));
    cut(&cut(&[middle], [0.0; 3], [1.0, 0.0, 0.0]), [0.0; 3], [0.0, 1.0, 0.0]).remove(0)
}

pub fn face_at(s: &Solid, p: P3) -> usize {
    (0..s.faces().len()).find(|&f| s.face_contains(f, p, 1e-6)).unwrap()
}

pub fn edge_at(s: &Solid, p: P3) -> usize {
    (0..s.edges().len()).find(|&e| s.edge_distance(e, p).is_some_and(|d| d < 1e-6)).unwrap()
}

/// 三邊形的面。
pub fn triangle(s: &Solid) -> usize {
    s.faces().iter().position(|f| f.loops[0].len() == 3).unwrap()
}

/// 沿 x 長 `length` 的 H 型鋼，沒有孔；斷面中心在原點。根部可以有圓角。
pub fn rolled(h: f64, b: f64, tw: f64, tf: f64, r: f64, length: f64) -> Solid {
    let block = |y: f64, z: [f64; 2]| Solid::block([0.0, -y, z[0]], [length, y, z[1]]).unwrap();
    let (top, inner) = (h / 2.0, h / 2.0 - tf);
    let whole = Solid::union(&[block(b / 2.0, [-top, -inner]), block(tw / 2.0, [-inner, inner]), block(b / 2.0, [inner, top])]).unwrap();
    if r == 0.0 {
        return whole;
    }
    let roots = [[1.0, 1.0], [1.0, -1.0], [-1.0, 1.0], [-1.0, -1.0]].map(|[y, z]| [length / 2.0, y * tw / 2.0, z * inner]);
    whole.fillet(&roots, r).unwrap()
}

/// 沿 x 長 `length` 的方管，外形 b×h，厚 t。
pub fn tube(b: f64, h: f64, t: f64, length: f64) -> Solid {
    let block = |y: [f64; 2], z: [f64; 2]| Solid::block([0.0, y[0], z[0]], [length, y[1], z[1]]).unwrap();
    Solid::union(&[block([0.0, b], [0.0, t]), block([0.0, b], [h - t, h]), block([0.0, t], [t, h - t]), block([b - t, b], [t, h - t])]).unwrap()
}
