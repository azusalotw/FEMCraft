//! 主視窗：左邊是操作與零件清單，中間是 3D 畫面。

use crate::{camera::Camera, fonts, scene::Scene, viewport};
use eframe::egui::{self, Button, DragValue, RichText, Sense, Ui};
use fem_geom::{CutPlane, FaceKind, read_step};
use std::path::Path;

const SAMPLES: &[(&str, &str)] = &[
    ("有孔平板", include_str!("../../fem-geom/tests/data/plate_hole.step")),
    ("L 型支架", include_str!("../../fem-geom/tests/data/bracket.step")),
    ("H 型鋼", include_str!("../../fem-geom/tests/data/h_beam.step")),
    ("階梯軸", include_str!("../../fem-geom/tests/data/shaft.step")),
];

pub struct App {
    scene: Scene,
    camera: Camera,
    /// 切割平面垂直於哪個軸，以及位置（mm）。
    axis: usize,
    offset: f64,
    message: String,
}

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        fonts::install(&cc.egui_ctx);
        cc.egui_ctx.set_theme(egui::Theme::Light);
        if let Some(rs) = &cc.wgpu_render_state {
            viewport::install(rs);
        }
        Self {
            scene: Scene::default(),
            camera: Camera::default(),
            axis: 0,
            offset: 0.0,
            message: "開啟 STEP 檔，或從範例開始".into(),
        }
    }

    pub fn open(&mut self, path: &Path) {
        // 舊的 STEP 檔可能含有非 UTF-8 的中文註解，不該因此整個讀不進來。
        match std::fs::read(path) {
            Ok(bytes) => {
                let name = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
                self.load(&name, &String::from_utf8_lossy(&bytes));
            }
            Err(e) => self.message = format!("無法開啟 {}：{e}", path.display()),
        }
    }

    fn load(&mut self, name: &str, step: &str) {
        let loaded = read_step(step).and_then(|read| self.scene.load(read.solids).map(|()| read.warnings));
        self.message = match loaded {
            Ok(warnings) => {
                if let Some(b) = self.scene.bounds() {
                    self.camera.fit(b);
                    self.offset = middle(b, self.axis);
                }
                let mut text = format!("已讀入 {name}，共 {} 個實體", self.scene.parts.len());
                if !warnings.is_empty() {
                    text += &format!("。注意：{}", warnings.join("；"));
                }
                text
            }
            Err(e) => format!("{name}：{e}"),
        };
    }

    fn cut(&mut self, plane: Option<CutPlane>) {
        let Some(plane) = plane else { return };
        self.message = match self.scene.cut(&plane) {
            Ok(0) => "這個平面沒有切到任何實體".into(),
            Ok(_) => format!("已切割，現在有 {} 塊", self.scene.parts.len()),
            Err(e) => format!("切割失敗，模型維持原狀：{e}"),
        };
    }

    fn tools(&mut self, ui: &mut Ui) {
        ui.heading("模型");
        ui.horizontal(|ui| {
            if ui.button("開啟 STEP…").clicked()
                && let Some(path) = rfd::FileDialog::new().add_filter("STEP", &["step", "stp", "STEP", "STP"]).pick_file()
            {
                self.open(&path);
            }
            ui.menu_button("範例", |ui| {
                for (name, step) in SAMPLES {
                    if ui.button(*name).clicked() {
                        self.load(name, step);
                        ui.close();
                    }
                }
            });
        });
        ui.separator();

        ui.heading("切割");
        let bounds = self.scene.bounds();
        ui.add_enabled_ui(bounds.is_some(), |ui| {
            ui.horizontal(|ui| {
                ui.label("垂直於");
                for (i, name) in ["X", "Y", "Z"].iter().enumerate() {
                    if ui.selectable_value(&mut self.axis, i, *name).clicked()
                        && let Some(b) = bounds
                    {
                        self.offset = middle(b, i);
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("位置");
                ui.add(DragValue::new(&mut self.offset).speed(0.5).suffix(" mm"));
                if ui.button("在此切割").clicked() {
                    let unit = std::array::from_fn(|i| f64::from(i == self.axis));
                    self.cut(CutPlane::new(unit.map(|u: f64| u * self.offset), unit).ok());
                }
            });
            let plane = self.scene.selected_plane();
            if ui.add_enabled(plane.is_some(), Button::new("沿選取的平面切割"))
                .on_disabled_hover_text("先在畫面上點一個平面").clicked()
            {
                self.cut(plane);
            }
            if ui.add_enabled(self.scene.can_undo(), Button::new("復原切割")).clicked() {
                self.scene.undo();
                self.message = "已復原".into();
            }
        });
        ui.separator();

        ui.heading("零件");
        egui::ScrollArea::vertical().show(ui, |ui| {
            for (i, p) in self.scene.parts.iter().enumerate() {
                let label = format!("第 {} 塊：{:.1} mm³，{} 個面", i + 1, p.volume, p.solid.faces().len());
                let picked = self.scene.selection.is_some_and(|s| s.part == i);
                ui.label(if picked { RichText::new(label).strong() } else { RichText::new(label) });
            }
        });
    }

    fn view(&mut self, ui: &mut Ui) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        if rect.width() < 1.0 || rect.height() < 1.0 {
            return;
        }
        let (w, h) = (f64::from(rect.width()), f64::from(rect.height()));
        let drag = response.drag_delta();
        let (dx, dy) = (f64::from(drag.x) / h, f64::from(drag.y) / h);
        // Mac 觸控板沒有中鍵，所以 Shift 加拖曳也能平移。
        let pan = ui.input(|i| i.modifiers.shift) || !response.dragged_by(egui::PointerButton::Primary);
        if pan {
            self.camera.pan(dx, dy);
        } else {
            self.camera.orbit(dx, dy);
        }
        if response.hovered() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta().y, i.zoom_delta()));
            self.camera.zoom(f64::from(pinch) * (f64::from(scroll) * 0.003).exp());
        }
        let aspect = w / h;
        if response.clicked()
            && let Some(p) = response.interact_pointer_pos()
        {
            let x = 2.0 * f64::from(p.x - rect.left()) / w - 1.0;
            let y = 1.0 - 2.0 * f64::from(p.y - rect.top()) / h;
            self.scene.pick(&self.camera.ray(x, y, aspect));
            self.message = self.describe_selection();
        }
        viewport::paint(ui.painter(), rect, self.scene.drawing(), self.camera.view_proj(aspect), self.camera.axes()[2]);
    }

    fn describe_selection(&self) -> String {
        let Some(s) = self.scene.selection else { return "沒有選到面".into() };
        let kind = match self.scene.parts[s.part].solid.faces().get(s.face as usize).map(|f| f.kind) {
            Some(FaceKind::Plane) => "平面",
            Some(FaceKind::Cylinder) => "圓柱面",
            Some(FaceKind::Cone) => "圓錐面",
            Some(FaceKind::Sphere) => "球面",
            Some(FaceKind::Torus) => "圓環面",
            _ => "自由曲面",
        };
        format!("選到第 {} 塊的第 {} 面（{kind}）", s.part + 1, s.face + 1)
    }
}

fn middle([lo, hi]: [fem_geom::P3; 2], axis: usize) -> f64 {
    0.5 * (lo[axis] + hi[axis])
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        egui::Panel::left("tools").default_size(250.0).show(ui, |ui| self.tools(ui));
        egui::Panel::bottom("status").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(&self.message);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.weak("拖曳：旋轉　Shift+拖曳：平移　捲動：縮放　點一下：選面");
                });
            });
        });
        egui::CentralPanel::no_frame().show(ui, |ui| self.view(ui));
    }
}
