//! 專案檔（.femcraft）：JSON，內含原始 STEP、建模的特徵、切割步驟與分析設定。
//!
//! 面和邊都用位置記錄，不用編號，所以幾何核心改版後編號變動也不受影響。
//! 網格與結果不存，開檔後重切重算就會得到一樣的東西。

use crate::{contact::Contact, dynamic::{Dynamic, Method}, files, nonlinear::Nonlinear, scene::{Cut, Scene}, shell::{Custom, Shell}, study::{self, Condition, Kind, Study}};
use fem_core::{ElementType, P3};
use fem_geom::feature::Feature;
use fem_mesh::Seeds;
use serde::{Deserialize, Serialize};
use std::path::Path;

/// 格式改到舊版讀不懂時加一。
/// 2：加入動態分析，舊版會把它當成靜力分析。
/// 3：加入殼元素。沒用到殼的檔案仍存成 2，只支援 2 的版本也能開。
/// 4：切割步驟加入邊上的點與面上的線。沒用到時仍存成 2 或 3。
/// 5：加入塑性與大變形，舊版會把它們忽略掉。沒用到時仍存成 2 到 4。
/// 6：加入接觸與初速度。沒用到時仍存成 2 到 5。
/// 7：殼加入自動抽中面與個別厚度。沒用到時仍存成較舊的格式。
/// 8：加入 C3D10、C3D4、S3R、B31。沒用到時仍存成較舊的格式。
/// 9：加入指定位移與卸載。沒用到時仍存成較舊的格式。
/// 10：加入內建建模的特徵。沒用到時仍存成較舊的格式。
const FORMAT: u32 = 10;

#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("{0}")]
    Io(#[from] std::io::Error),
    #[error("檔案內容不是 FEMCraft 專案，或已經損壞（{0}）")]
    Content(#[from] serde_json::Error),
    #[error("這個檔案由較新版的 FEMCraft 存出，請先更新程式")]
    Newer,
    #[error("無法重建模型：{0}")]
    Geometry(#[from] fem_geom::Error),
}

#[derive(Serialize, Deserialize)]
pub struct Project {
    format: u32,
    e: f64,
    nu: f64,
    element: Element,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    shell: Option<SavedShell>,
    #[serde(default)]
    method: Method,
    #[serde(default)]
    dynamic: Dynamic,
    #[serde(default)]
    nonlinear: Nonlinear,
    #[serde(default, skip_serializing_if = "Contact::is_default")]
    contact: Contact,
    conditions: Vec<SavedCondition>,
    size: f64,
    edges: Vec<SavedEdge>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    features: Vec<Feature>,
    cuts: Vec<Cut>,
    /// 從零開始建模時是空的。
    step: String,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
enum Element {
    C3D8,
    C3D8R,
    S4R,
    C3D10,
    C3D4,
    S3R,
    B31,
}

#[derive(Serialize, Deserialize)]
struct SavedShell {
    thickness: f64,
    outer: bool,
    /// 每個面內部的一點。
    faces: Vec<P3>,
    #[serde(default)]
    middle: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    custom: Vec<SavedThickness>,
}

#[derive(Serialize, Deserialize)]
struct SavedThickness {
    thickness: f64,
    /// 每個面內部的一點。
    faces: Vec<P3>,
}

#[derive(Serialize, Deserialize)]
struct SavedCondition {
    kind: Kind,
    /// 每個面內部的一點。
    faces: Vec<P3>,
}

#[derive(Serialize, Deserialize)]
struct SavedEdge {
    middle: P3,
    count: usize,
}

impl Project {
    pub fn capture(scene: &Scene, study: &Study, seeds: &Seeds) -> Self {
        let points = |faces: &[_]| faces.iter().filter_map(|&f| scene.point_on(f)).collect();
        let newer_shell = study.shell.middle || !study.shell.custom.is_empty();
        let uses_shell = study.element.is_shell() || !study.shell.faces.is_empty() || newer_shell
            || study.conditions.iter().any(|c| matches!(c.kind, Kind::Clamp(_)));
        let newer_element = study.element.is_tet() || matches!(study.element, study::Element::S3R | study::Element::B31);
        let uses_lines = scene.cuts.iter().any(|c| matches!(c, Cut::EdgePoint { .. } | Cut::FaceLine { .. }));
        let uses_contact = study.contact.on || study.conditions.iter().any(|c| matches!(c.kind, Kind::Velocity(_)));
        let uses_motion = study.moves() || (study.nonlinear.active() || study.contact.on) && study.nonlinear.release;
        Self {
            format: if !scene.features().is_empty() { FORMAT } else if uses_motion { 9 } else if newer_element { 8 } else if newer_shell { 7 } else if uses_contact { 6 } else if study.nonlinear.active() { 5 } else if uses_lines { 4 } else if uses_shell { 3 } else { 2 },
            e: study.e,
            nu: study.nu,
            element: match study.element {
                study::Element::Solid(ElementType::C3D8) => Element::C3D8,
                study::Element::Solid(ElementType::C3D8R { .. }) => Element::C3D8R,
                study::Element::S4R => Element::S4R,
                study::Element::C3D10 => Element::C3D10,
                study::Element::C3D4 => Element::C3D4,
                study::Element::S3R => Element::S3R,
                study::Element::B31 => Element::B31,
            },
            shell: uses_shell.then(|| SavedShell {
                thickness: study.shell.thickness,
                outer: study.shell.outer,
                faces: points(&study.shell.faces),
                middle: study.shell.middle,
                custom: study.shell.custom.iter().map(|c| SavedThickness { thickness: c.thickness, faces: points(&c.faces) }).collect(),
            }),
            method: study.method,
            dynamic: study.dynamic,
            nonlinear: study.nonlinear.clone(),
            contact: study.contact,
            conditions: study.conditions.iter().map(|c| SavedCondition {
                kind: c.kind,
                faces: points(&c.faces),
            }).collect(),
            size: seeds.size,
            edges: seeds.edges.iter().map(|(&(p, e), &count)| SavedEdge {
                middle: scene.parts[p].solid.edge_points(e, &[0.5])[0],
                count,
            }).collect(),
            features: scene.features().to_vec(),
            cuts: scene.cuts.clone(),
            step: scene.step.clone(),
        }
    }

    pub fn read(bytes: &[u8]) -> Result<Self, Error> {
        // 先只看版本，較新的格式才不會被說成損壞。
        #[derive(Deserialize)]
        struct Version {
            format: u32,
        }
        if serde_json::from_slice::<Version>(bytes)?.format > FORMAT {
            return Err(Error::Newer);
        }
        Ok(serde_json::from_slice(bytes)?)
    }

    pub fn write(&self, path: &Path) -> Result<(), Error> {
        Ok(files::write(path, &serde_json::to_vec_pretty(self)?)?)
    }

    /// 重建模型。最後一個值是找不到對應面或邊的設定數。
    pub fn restore(&self) -> Result<(Scene, Study, Seeds, usize), Error> {
        let mut scene = Scene::default();
        scene.rebuild(&self.step, self.features.clone())?;
        for &cut in &self.cuts {
            scene.cut(cut)?;
        }
        let mut missing = 0;
        let mut found = |id: Option<(usize, usize)>| {
            missing += usize::from(id.is_none());
            id
        };
        let conditions: Vec<Condition> = self.conditions.iter().map(|c| Condition {
            kind: c.kind,
            faces: c.faces.iter().filter_map(|&p| found(scene.face_at(p))).collect(),
        }).filter(|c| !c.faces.is_empty()).collect();
        let edges = self.edges.iter().filter_map(|e| found(scene.edge_at(e.middle)).map(|id| (id, e.count))).collect();
        let element = match self.element {
            Element::C3D8 => study::Element::Solid(ElementType::C3D8),
            Element::C3D8R => study::Element::Solid(ElementType::C3D8R),
            Element::S4R => study::Element::S4R,
            Element::C3D10 => study::Element::C3D10,
            Element::C3D4 => study::Element::C3D4,
            Element::S3R => study::Element::S3R,
            Element::B31 => study::Element::B31,
        };
        let shell = self.shell.as_ref().map_or_else(Shell::default, |s| Shell {
            thickness: s.thickness,
            outer: s.outer,
            faces: s.faces.iter().filter_map(|&p| found(scene.face_at(p))).collect(),
            middle: s.middle,
            custom: s.custom.iter().map(|c| Custom {
                thickness: c.thickness,
                faces: c.faces.iter().filter_map(|&p| found(scene.face_at(p))).collect(),
            }).filter(|c| !c.faces.is_empty()).collect(),
        });
        let study = Study { e: self.e, nu: self.nu, element, shell, conditions, method: self.method, dynamic: self.dynamic, nonlinear: self.nonlinear.clone(), contact: self.contact };
        Ok((scene, study, Seeds { size: self.size, edges, points: Vec::new() }, missing))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shaft() -> (Scene, Study, Seeds) {
        let mut scene = Scene::default();
        scene.load(include_str!("../../fem-geom/tests/data/shaft.step")).unwrap();
        // 小圓柱面上的一點，切出芯軸，再切階梯與十字。
        scene.cut(Cut::Face { point: [12.0, 0.0, 90.0] }).unwrap();
        for (origin, normal) in [([0.0, 0.0, 60.0], [0.0, 0.0, 1.0]), ([0.0; 3], [1.0, 0.0, 0.0]), ([0.0; 3], [0.0, 1.0, 0.0])] {
            scene.cut(Cut::Plane { origin, normal }).unwrap();
        }
        assert_eq!(scene.parts.len(), 12);
        let end = |z: f64| -> Vec<_> {
            (0..12).flat_map(|p| (0..scene.parts[p].solid.faces().len()).map(move |f| (p, f)))
                .filter(|&id| scene.point_on(id).is_some_and(|q| (q[2] - z).abs() < 1e-9)).collect()
        };
        let study = Study {
            nu: 0.25,
            element: study::Element::Solid(ElementType::C3D8),
            conditions: vec![
                Condition { kind: Kind::Fix([true, true, false]), faces: end(0.0) },
                Condition { kind: Kind::Pressure(3.5), faces: end(120.0) },
            ],
            method: Method::Explicit,
            dynamic: Dynamic { density: 2700.0, duration: 0.25, gradual: true },
            nonlinear: Nonlinear { plastic: true, table: vec![[110.0, 0.0], [150.0, 0.05], [160.0, 0.2]], large: true, increments: 7, ..Nonlinear::default() },
            ..Default::default()
        };
        assert_eq!(study.conditions.iter().map(|c| c.faces.len()).collect::<Vec<_>>(), [8, 4]);
        let seeds = Seeds { edges: [((0, 0), 6), ((5, 2), 4)].into(), ..Seeds::size(4.0) };
        (scene, study, seeds)
    }

    /// 殼面、厚度與固定端都要存下來；沒用到殼的檔案仍是舊格式。
    #[test]
    fn shells_are_saved_without_breaking_old_files() {
        let (scene, mut study, seeds) = shaft();
        study.nonlinear = Nonlinear::default();
        let old = Project::capture(&scene, &study, &seeds);
        assert_eq!(old.format, 2);
        assert!(!serde_json::to_string(&old).unwrap().contains("shell"));

        study.element = study::Element::S4R;
        study.shell = Shell { thickness: 2.5, outer: false, faces: study.conditions[0].faces.clone(), ..Shell::default() };
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 3);
        study.shell.middle = true;
        study.shell.set_custom(&study.conditions[1].faces.clone(), Some(4.0));
        study.conditions[1].kind = Kind::Clamp([true, false, true]);
        let bytes = serde_json::to_vec(&Project::capture(&scene, &study, &seeds)).unwrap();
        let (_, study2, _, missing) = Project::read(&bytes).unwrap().restore().unwrap();
        assert_eq!(missing, 0);
        assert_eq!((study2.element, &study2.conditions), (study.element, &study.conditions));
        assert_eq!(study2.shell, study.shell);
    }

    /// 每種元素都要存得下來；只有新的元素才需要新格式。
    #[test]
    fn every_element_is_saved() {
        let (scene, mut study, seeds) = shaft();
        study.nonlinear = Nonlinear::default();
        for (element, format) in study::Element::ALL.into_iter().zip([2, 2, 8, 8, 3, 8, 8]) {
            study.element = element;
            let bytes = serde_json::to_vec(&Project::capture(&scene, &study, &seeds)).unwrap();
            let project = Project::read(&bytes).unwrap();
            assert_eq!((project.format, project.restore().unwrap().1.element), (format, element));
        }
    }

    #[test]
    fn a_saved_project_comes_back_the_same() {
        let (scene, study, seeds) = shaft();
        let path = std::env::temp_dir().join(format!("femcraft-{}.femcraft", std::process::id()));
        Project::capture(&scene, &study, &seeds).write(&path).unwrap();
        let bytes = std::fs::read(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        let (scene2, study2, seeds2, missing) = Project::read(&bytes).unwrap().restore().unwrap();
        assert_eq!(missing, 0);
        assert_eq!(scene2.cuts, scene.cuts);
        assert_eq!((study2.e, study2.nu, study2.element), (study.e, study.nu, study.element));
        assert_eq!((study2.method, study2.dynamic), (study.method, study.dynamic));
        assert_eq!(study2.nonlinear, study.nonlinear);
        assert_eq!(study2.conditions, study.conditions);
        // 共用的邊可能記到相鄰的另一塊，切出的網格必須相同。
        let mesh = |s: &Scene, seeds: &Seeds| {
            let m = fem_mesh::mesh(&s.parts.iter().map(|p| &p.solid).collect::<Vec<_>>(), seeds).unwrap();
            (m.mesh.hexes, m.mesh.nodes)
        };
        assert!(mesh(&scene, &seeds) == mesh(&scene2, &seeds2));
    }

    /// 格式 1 沒有動態分析和非線性的欄位，要讀成線性靜力分析。
    #[test]
    fn older_files_are_static() {
        let (scene, study, seeds) = shaft();
        let mut json = serde_json::to_value(Project::capture(&scene, &study, &seeds)).unwrap();
        let fields = json.as_object_mut().unwrap();
        fields["format"] = 1.into();
        assert!(fields.remove("method").is_some() && fields.remove("dynamic").is_some() && fields.remove("nonlinear").is_some());
        let old = Project::read(json.to_string().as_bytes()).unwrap();
        assert_eq!((old.method, old.dynamic), (Method::Static, Dynamic::default()));
        assert_eq!(old.nonlinear, Nonlinear::default());
    }

    /// 只有用到塑性或大變形時，舊版才會算錯，才需要擋下舊版。
    #[test]
    fn linear_projects_stay_readable_by_older_versions() {
        let (scene, mut study, seeds) = shaft();
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 5);
        study.nonlinear = Nonlinear::default();
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 2);
    }

    /// 點、線、沿線切體都要能存檔重做；條件跟著面走，復原也一樣。
    #[test]
    fn points_and_lines_are_saved_and_undone() {
        let mut scene = Scene::default();
        scene.load(include_str!("../../fem-geom/tests/data/beam.step")).unwrap();
        let top = scene.face_at([50.0, 10.0, 10.0]).unwrap();
        let whole = scene.parts.clone();
        let (from, to) = ([30.0, 0.0, 10.0], [60.0, 20.0, 10.0]);
        assert!(scene.cut(Cut::EdgePoint { point: [50.0, 10.0, 10.0] }).is_err(), "不在邊上");
        assert!(scene.cut(Cut::EdgePoint { point: from }).unwrap());
        assert!(scene.cut(Cut::EdgePoint { point: from }).is_err(), "重複的點");
        assert!(scene.cut(Cut::EdgePoint { point: to }).unwrap());
        assert!(scene.cut(Cut::FaceLine { from: [0.0, 0.0, 10.0], to: [100.0, 0.0, 10.0] }).is_err(), "沿著原有的邊");
        assert!(scene.cut(Cut::FaceLine { from, to }).unwrap());
        assert_eq!(scene.parts[0].solid.faces().len(), 7);
        assert_eq!(scene.successors(&whole, top).len(), 2);

        let bytes = serde_json::to_vec(&Project::capture(&scene, &Study::default(), &Seeds::size(5.0))).unwrap();
        let project = Project::read(&bytes).unwrap();
        assert_eq!(project.format, 4);
        let (again, _, _, missing) = project.restore().unwrap();
        assert_eq!((missing, &again.cuts), (0, &scene.cuts));
        assert_eq!(again.points().collect::<Vec<_>>(), [from, to]);

        let line = (0..scene.parts[0].solid.edges().len()).find_map(|e| scene.parts[0].solid.line_plane(e)).unwrap();
        assert!(scene.cut(Cut::Plane { origin: line.origin, normal: line.normal }).unwrap());
        assert_eq!(scene.parts.len(), 2);
        assert!(scene.parts.iter().all(|p| p.meshable.is_ok()));
        for _ in 0..4 {
            scene.undo();
        }
        assert_eq!((scene.points().count(), scene.parts[0].solid.faces().len(), scene.can_undo()), (0, 6, false));
    }

    /// 圓柱面上也能畫線：沿軸向和沿圓周各一條。
    #[test]
    fn lines_on_a_cylinder() {
        let mut scene = Scene::default();
        scene.load(include_str!("../../fem-geom/tests/data/shaft.step")).unwrap();
        for normal in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]] {
            scene.cut(Cut::Plane { origin: [0.0; 3], normal }).unwrap();
        }
        let count = |s: &Scene| s.parts.iter().map(|p| p.solid.faces().len()).sum::<usize>();
        let before = count(&scene);
        // 大圓柱半徑由頂點量出，不寫死。
        let r = scene.parts.iter().flat_map(|p| p.solid.vertices()).map(|v| v[0].hypot(v[1])).fold(0.0, f64::max);
        let d = r / 2f64.sqrt();
        scene.cut(Cut::FaceLine { from: [r, 0.0, 20.0], to: [0.0, r, 20.0] }).unwrap();
        assert_eq!(count(&scene), before + 1);
        scene.cut(Cut::FaceLine { from: [d, d, 0.0], to: [d, d, 20.0] }).unwrap();
        assert_eq!(count(&scene), before + 2);
    }

    #[test]
    fn bad_files_are_refused() {
        assert!(matches!(Project::read(b"ISO-10303-21;"), Err(Error::Content(_))));
        assert!(matches!(Project::read(br#"{"format": 999, "new": true}"#), Err(Error::Newer)));
    }

    #[test]
    fn conditions_follow_the_faces_through_cuts_and_undo() {
        let mut scene = Scene::default();
        scene.load(include_str!("../../fem-geom/tests/data/beam.step")).unwrap();
        let top = scene.face_at([50.0, 10.0, 10.0]).unwrap();
        let whole = scene.parts.clone();
        scene.cut(Cut::Plane { origin: [30.0, 0.0, 0.0], normal: [1.0, 0.0, 0.0] }).unwrap();
        let halves = scene.successors(&whole, top);
        assert_eq!(halves.len(), 2);
        assert!(halves.iter().all(|&f| (scene.point_on(f).unwrap()[2] - 10.0).abs() < 1e-9));
        let cut = scene.parts.clone();
        scene.undo();
        assert_eq!(scene.successors(&cut, halves[1]), [top]);
    }

    /// 範例的底面本來就是圓盤和圓環兩個面，切割後都要保留條件。
    #[test]
    fn conditions_follow_a_disc_and_ring() {
        let mut scene = Scene::default();
        scene.load(include_str!("../../fem-geom/tests/data/shaft.step")).unwrap();
        let mut faces = vec![scene.face_at([5.0, 3.0, 0.0]).unwrap(), scene.face_at([15.0, 3.0, 0.0]).unwrap()];
        for (cut, count) in [
            (Cut::Plane { origin: [0.0, 0.0, 60.0], normal: [0.0, 0.0, 1.0] }, 2),
            (Cut::Face { point: [12.0, 0.0, 90.0] }, 2),
            (Cut::Plane { origin: [0.0; 3], normal: [1.0, 0.0, 0.0] }, 4),
            (Cut::Plane { origin: [0.0; 3], normal: [0.0, 1.0, 0.0] }, 8),
        ] {
            let old = scene.parts.clone();
            scene.cut(cut).unwrap();
            faces = faces.iter().flat_map(|&f| scene.successors(&old, f)).collect();
            faces.sort_unstable();
            faces.dedup();
            assert_eq!(faces.len(), count, "{cut:?}");
        }
    }

    #[test]
    fn contact_and_velocity_are_saved() {
        let scene = crate::testing::scene(crate::testing::BLOCKS);
        let top = crate::testing::face(&scene, [30.0, 30.0, 40.0]);
        let study = Study {
            contact: Contact { on: true, friction: 0.2 },
            conditions: vec![Condition { kind: Kind::Velocity([0.0, 0.0, -2.0]), faces: vec![top] }],
            ..Default::default()
        };
        let bytes = serde_json::to_vec(&Project::capture(&scene, &study, &Seeds::size(5.0))).unwrap();
        let (again, study2, _, missing) = Project::read(&bytes).unwrap().restore().unwrap();
        assert_eq!((missing, again.bodies()), (0, vec![0, 1]));
        assert_eq!((study2.contact, study2.conditions), (study.contact, study.conditions));
    }

    #[test]
    fn moves_and_release_are_saved() {
        let scene = crate::testing::scene(crate::testing::BEAM);
        let end = crate::testing::face(&scene, [100.0, 10.0, 5.0]);
        let study = Study {
            nonlinear: Nonlinear { plastic: true, release: true, back: true, ..Nonlinear::default() },
            conditions: vec![Condition { kind: Kind::Move([Some(0.0), None, Some(-2.5)]), faces: vec![end] }],
            ..Default::default()
        };
        let mut json = serde_json::to_value(Project::capture(&scene, &study, &Seeds::size(5.0))).unwrap();
        let (_, study2, _, missing) = Project::read(json.to_string().as_bytes()).unwrap().restore().unwrap();
        assert_eq!(missing, 0);
        assert_eq!((study2.nonlinear, study2.conditions), (study.nonlinear, study.conditions));
        // 舊檔案的非線性設定沒有卸載的欄位。
        let fields = json["nonlinear"].as_object_mut().unwrap();
        assert!(fields.remove("release").is_some() && fields.remove("back").is_some());
        let old = Project::read(json.to_string().as_bytes()).unwrap();
        assert!(old.nonlinear.plastic && !old.nonlinear.release && !old.nonlinear.back);
    }

    fn beam() -> Project {
        Project::capture(&crate::testing::scene(crate::testing::BEAM), &Study::default(), &Seeds::size(5.0))
    }

    #[test]
    fn capture_picks_the_oldest_format_that_works() {
        let mut scene = crate::testing::scene(crate::testing::BEAM);
        let (mut study, seeds) = (Study::default(), Seeds::size(5.0));
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 2);
        study.element = study::Element::S4R;
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 3);
        scene.cut(Cut::EdgePoint { point: [50.0, 0.0, 0.0] }).unwrap();
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 4);
        study.nonlinear.large = true;
        let old = Project::capture(&scene, &study, &seeds);
        assert_eq!(old.format, 5);
        assert!(!serde_json::to_string(&old).unwrap().contains("contact"));
        study.contact.on = true;
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 6);
        study.contact.on = false;
        study.conditions.push(Condition { kind: Kind::Velocity([1.0; 3]), faces: vec![(0, 0)] });
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 6);
        study.shell.middle = true;
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 7);
        study.nonlinear.release = true;
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 9);
        study.nonlinear.large = false;
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 7, "線性分析用不到卸載");
        study.element = study::Element::S3R;
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 8);
        study.conditions.push(Condition { kind: Kind::Move([None; 3]), faces: vec![(0, 0)] });
        assert_eq!(Project::capture(&scene, &study, &seeds).format, 9);
    }

    /// 自己建模的零件沒有 STEP，存的是每一步的做法。
    #[test]
    fn features_are_saved_as_steps() {
        use fem_geom::{feature::{Action, Extent, Feature, Kind as Make, Support}, sketch::Sketch};
        let mut sketch = Sketch::default();
        let q = sketch.add_point([30.0, 20.0]);
        sketch.add_rectangle(0, q);
        let step = Feature { id: 0, name: "拉伸 1".into(), kind: Make::Extrude { support: Support::Datum { axis: 2, offset: 0.0 }, sketch, extent: Extent::Blind(5.0), flip: false, action: Action::New(0) } };
        let mut scene = crate::scene::Scene::default();
        scene.set_features(vec![step]).unwrap();
        let project = Project::capture(&scene, &Study::default(), &Seeds::size(5.0));
        assert_eq!((project.format, FORMAT), (10, 10));
        let (back, ..) = Project::read(&serde_json::to_vec(&project).unwrap()).unwrap().restore().unwrap();
        assert_eq!(back.features(), scene.features());
        assert!((back.parts[0].volume - 3000.0).abs() < 1e-6 && back.step.is_empty());
        assert!(!serde_json::to_string(&beam()).unwrap().contains("features"), "舊的功能存成舊的格式");
    }

    #[test]
    fn read_tells_newer_files_from_damaged_ones() {
        assert!(matches!(Project::read(br#"{"format": 999, "new": true}"#), Err(Error::Newer)));
        for bad in ["", "不是 JSON", r#"{"format": 2}"#] {
            assert!(matches!(Project::read(bad.as_bytes()), Err(Error::Content(_))), "{bad}");
        }
    }

    #[test]
    fn write_leaves_no_temporary_file() {
        let dir = std::env::temp_dir().join(format!("femcraft-write-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("a.femcraft");
        std::fs::write(&path, "舊內容").unwrap();
        beam().write(&path).unwrap();
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
        assert!(Project::read(&std::fs::read(&path).unwrap()).is_ok());
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(matches!(beam().write(&path), Err(Error::Io(_))), "資料夾不存在");
    }

    #[test]
    fn restore_counts_settings_that_no_longer_fit() {
        let mut p = beam();
        p.conditions = vec![
            SavedCondition { kind: Kind::Pressure(1.0), faces: vec![[50.0, 10.0, 10.0], [0.0, 0.0, 999.0]] },
            SavedCondition { kind: Kind::Pressure(2.0), faces: vec![[0.0, 0.0, 999.0]] },
        ];
        p.edges = vec![SavedEdge { middle: [50.0, 0.0, 0.0], count: 3 }, SavedEdge { middle: [50.0, 5.0, 5.0], count: 3 }];
        let (_, study, seeds, missing) = p.restore().unwrap();
        assert_eq!((study.conditions.len(), study.conditions[0].faces.len(), seeds.edges.len(), missing), (1, 1, 1, 3));
        p.step = "壞掉".into();
        assert!(matches!(p.restore(), Err(Error::Geometry(_))));
    }
}
