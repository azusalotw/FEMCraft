//! 用軟體繪圖實際畫出視窗，並用滑鼠操作：載入範例、選面、切割、復原。
//! 圖片寫到 target/ui/，方便人工檢查。沒有可用的 GPU 或軟體驅動時會失敗。

use egui_kittest::{Harness, kittest::Queryable};
use eframe::egui::{Pos2, Vec2};
use femcraft::App;

fn harness() -> Harness<'static, App> {
    Harness::builder()
        .with_size(Vec2::new(1100.0, 700.0))
        .with_theme(eframe::egui::Theme::Light)
        .wgpu()
        .build_eframe(|cc| App::new(cc))
}

fn shot(h: &mut Harness<'static, App>, name: &str) -> image::RgbaImage {
    let img = h.render().unwrap();
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("ui");
    std::fs::create_dir_all(&dir).unwrap();
    img.save(dir.join(format!("{name}.png"))).unwrap();
    img
}

fn click(h: &mut Harness<'static, App>, label: &str) {
    h.get_by_label(label).click();
    h.run();
}

/// 接近選取用橘色的像素數。
fn orange(img: &image::RgbaImage) -> usize {
    img.pixels().filter(|p| p[0] > 100 && u32::from(p[2]) * 3 < u32::from(p[0]) && p[1] < p[0]).count()
}

#[test]
fn load_pick_cut_and_undo() {
    let mut h = harness();
    h.run();
    click(&mut h, "範例");
    click(&mut h, "有孔平板");
    h.get_by_label_contains("已讀入 有孔平板");
    let whole = shot(&mut h, "1-loaded");
    assert_eq!(orange(&whole), 0);

    click(&mut h, "在此切割");
    h.get_by_label("已切割，現在有 2 塊");
    click(&mut h, "Y");
    click(&mut h, "在此切割");
    h.get_by_label("已切割，現在有 4 塊");
    shot(&mut h, "2-quarters");

    // 靠近畫面中央但避開圓孔的位置。
    let at = Pos2::new(800.0, 350.0);
    h.hover_at(at);
    h.drag_at(at);
    h.drop_at(at);
    h.run();
    h.get_by_label_contains("選到第");
    assert!(orange(&shot(&mut h, "3-picked")) > 500);

    click(&mut h, "復原切割");
    click(&mut h, "復原切割");
    h.get_by_label_contains("第 1 塊：187433.6 mm³");
    assert!(h.query_by_label_contains("第 2 塊").is_none());
}
