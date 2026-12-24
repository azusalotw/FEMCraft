//! 用 OpenCASCADE（另一套獨立的幾何核心）產生 STEP 樣本與對照體積。
//! 輸出：<dir>/*.step 與 <dir>/reference.csv（名稱, 體積, 切割平面, 兩側體積）。
use cadrum::{DVec3, Edge, Error, Solid};
use std::io::Write;

fn v(x: f64, y: f64, z: f64) -> DVec3 { DVec3::new(x, y, z) }
fn hole(x: f64, y: f64, r: f64, z0: f64, h: f64) -> Solid { Solid::cylinder(r, v(0., 0., h)).translate(v(x, y, z0)) }

fn main() -> Result<(), Error> {
    let dir = std::env::args().nth(1).expect("dir");
    std::fs::create_dir_all(&dir).unwrap();
    let beam = Solid::cube(v(0., 0., 0.), v(100., 20., 10.));
    let plate: Solid = (&Solid::cube(v(-100., -50., 0.), v(100., 50., 10.)) - &hole(0., 0., 20., -5., 20.)).build()?;
    // L 形托架：內角 R8，兩個螺栓孔
    let l: Vec<Edge> = Edge::polygon(&[v(0., 0., 0.), v(80., 0., 0.), v(80., 0., 10.), v(10., 0., 10.), v(10., 0., 70.), v(0., 0., 70.)])?;
    let l = Solid::extrude(&l, v(0., 40., 0.))?;
    let l = { let inner: Vec<&Edge> = l.iter_edge().filter(|e| { let (a, b) = (e.start_point(), e.end_point());
        [a, b].iter().all(|p| (p.x - 10.).abs() < 1e-6 && (p.z - 10.).abs() < 1e-6) }).collect(); assert_eq!(inner.len(), 1); l.fillet_edges(8., inner)? };
    let bracket: Solid = (&l - &hole(55., 20., 6., -5., 20.)).build()?;
    let side = Solid::cylinder(6., v(30., 0., 0.)).translate(v(-10., 20., 50.));
    let bracket: Solid = (&bracket - &side).build()?;
    // H 型鋼 H200x100x5.5x8，長 500，腹板開孔
    let (h, b, tw, tf) = (200., 100., 5.5, 8.);
    let p = [v(0., -b/2., 0.), v(0., b/2., 0.), v(0., b/2., tf), v(0., tw/2., tf), v(0., tw/2., h-tf), v(0., b/2., h-tf), v(0., b/2., h), v(0., -b/2., h), v(0., -b/2., h-tf), v(0., -tw/2., h-tf), v(0., -tw/2., tf), v(0., -b/2., tf)];
    let hsec = Solid::extrude(&Edge::polygon(&p)?, v(500., 0., 0.))?;
    let web = Solid::cylinder(30., v(0., 20., 0.)).translate(v(250., -10., 100.));
    let hbeam: Solid = (&hsec - &web).build()?;
    let shaft: Solid = (&Solid::cylinder(20., v(0., 0., 60.)) + &Solid::cylinder(12., v(0., 0., 120.))).build()?;

    let mut csv = std::fs::File::create(format!("{dir}/reference.csv")).unwrap();
    writeln!(csv, "name,volume,ox,oy,oz,nx,ny,nz,front,back").unwrap();
    // 切割平面：正切、斜切、通過孔中心
    for (name, s, o, n) in [
        ("beam", &beam, v(37., 0., 0.), v(1., 0., 0.)),
        ("beam", &beam, v(50., 10., 5.), v(1., 1., 0.3)),
        ("plate_hole", &plate, v(0., 0., 0.), v(1., 0., 0.)),
        ("plate_hole", &plate, v(0., 0., 0.), v(1., 1., 0.)),
        ("bracket", &bracket, v(18., 0., 0.), v(1., 0., 0.)),
        ("bracket", &bracket, v(0., 20., 0.), v(0., 1., 0.)),
        ("h_beam", &hbeam, v(250., 0., 0.), v(1., 0., 0.)),
        ("h_beam", &hbeam, v(0., 0., 8.), v(0., 0., 1.)),
        ("shaft", &shaft, v(0., 0., 60.), v(0., 0., 1.)),
        ("shaft", &shaft, v(0., 0., 0.), v(1., 0., 0.)),
    ] {
        let n = n.normalize();
        let side = |d: DVec3| -> Result<f64, Error> { Ok((s * &Solid::half_space(o, d)).build_vec()?.iter().map(Solid::volume).sum()) };
        writeln!(csv, "{name},{:.9},{},{},{},{},{},{},{:.9},{:.9}", s.volume(), o.x, o.y, o.z, n.x, n.y, n.z, side(n)?, side(-n)?).unwrap();
        Solid::write_step([s], &mut std::fs::File::create(format!("{dir}/{name}.step")).unwrap(), Default::default())?;
    }
    Ok(())
}
