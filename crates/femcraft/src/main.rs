#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

fn main() -> eframe::Result {
    let options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default().with_title("FEMCraft").with_inner_size([1280.0, 800.0]),
        ..Default::default()
    };
    // 可以在命令列直接給 STEP 檔。
    let file = std::env::args_os().nth(1);
    eframe::run_native("FEMCraft", options, Box::new(move |cc| {
        let mut app = femcraft::App::new(cc);
        if let Some(path) = file {
            app.open(std::path::Path::new(&path));
        }
        Ok(Box::new(app))
    }))
}
