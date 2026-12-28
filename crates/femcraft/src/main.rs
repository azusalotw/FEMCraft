#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result {
    #[cfg_attr(not(target_os = "macos"), expect(unused_mut))]
    let mut options = eframe::NativeOptions {
        viewport: eframe::egui::ViewportBuilder::default().with_title("FEMCraft").with_inner_size([1280.0, 800.0]),
        ..Default::default()
    };
    // 內建選單的「結束」（⌘Q）會直接終止程式，來不及提醒存檔。拿掉選單，改由視窗處理 ⌘Q。
    #[cfg(target_os = "macos")]
    {
        use winit::platform::macos::EventLoopBuilderExtMacOS;
        options.event_loop_builder = Some(Box::new(|builder| {
            builder.with_default_menu(false);
        }));
    }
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

/// 網頁版由頁面呼叫 `start`（見 src/web.rs）；Web Worker 也會載入這個程式，所以這裡什麼都不做。
#[cfg(target_arch = "wasm32")]
fn main() {
    use femcraft as _;
}
