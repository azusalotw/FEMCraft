//! 單元測試共用的模型與介面工具。只看介面的內容，不實際繪圖，所以不需要 GPU。

use crate::{App, scene::Scene, study::FaceId};
use eframe::egui::{Shape, Ui};
use egui_kittest::{Harness, kittest::Queryable};
use fem_core::P3;

/// 100×20×10 的方樑。
pub const BEAM: &str = include_str!("../../fem-geom/tests/data/beam.step");
/// H200×100×5.5×8，沿 x 長 500，底面在 z = 0；腹板中央有直徑 60 的孔。
pub const H_BEAM: &str = include_str!("../../fem-geom/tests/data/h_beam.step");
pub const SHAFT: &str = include_str!("../../fem-geom/tests/data/shaft.step");

/// 60×60×20 的底座，中央上面放一個邊長 20 的方塊，是兩個零件。
pub const BLOCKS: &str = include_str!("../../fem-geom/tests/data/two_blocks.step");

pub fn scene(step: &str) -> Scene {
    let mut s = Scene::default();
    s.load(step).unwrap();
    s
}

pub fn face(s: &Scene, at: P3) -> FaceId {
    s.face_at(at).unwrap()
}

/// 完整的視窗。測試的電腦沒有中文字型也要能跑，所以容許缺字。
pub fn window() -> Harness<'static, App> {
    let mut h = Harness::builder().allow_missing_glyphs().with_size([1200.0, 760.0]).build_eframe(|cc| App::new(cc));
    h.run();
    h
}

/// 只有一部分介面的視窗。
pub fn panel<'a, S>(size: [f32; 2], show: impl FnMut(&mut Ui, &mut S) + 'a, state: S) -> Harness<'a, S> {
    Harness::builder().allow_missing_glyphs().with_size(size).build_ui_state(show, state)
}

pub fn click<S>(h: &mut Harness<S>, label: &str) {
    h.get_by_label(label).click();
    h.run();
}

/// 直接畫在畫布上的文字，不是按鈕或標籤，用標籤找不到。
pub fn painted<S>(h: &Harness<S>) -> Vec<String> {
    fn collect(shape: &Shape, out: &mut Vec<String>) {
        match shape {
            Shape::Text(t) => out.push(t.galley.text().into()),
            Shape::Vec(all) => all.iter().for_each(|s| collect(s, out)),
            _ => {}
        }
    }
    let mut out = Vec::new();
    h.output().shapes.iter().for_each(|s| collect(&s.shape, &mut out));
    out
}
