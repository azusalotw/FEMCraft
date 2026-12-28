//! 用軟體繪圖實際畫出視窗，並用滑鼠操作。圖片寫到 target/tmp/ui/，方便人工檢查。
//! 沒有可用的 GPU 或軟體驅動時會失敗。

use eframe::egui::{Event, Key, Modifiers, Role, Pos2, Theme, Vec2, ViewportCommand, ViewportEvent, ViewportId};
use egui_kittest::{Harness, kittest::{NodeT, Queryable}};
use femcraft::App;

type Window = Harness<'static, App>;

fn window() -> Window {
    let mut h = Harness::builder().with_size(Vec2::new(1200.0, 760.0)).with_theme(Theme::Light).wgpu().build_eframe(|cc| App::new(cc));
    h.run();
    h
}

fn shot(h: &mut Window, name: &str) -> image::RgbaImage {
    let img = h.render().unwrap();
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("ui");
    std::fs::create_dir_all(&dir).unwrap();
    img.save(dir.join(format!("{name}.png"))).unwrap();
    img
}

fn click(h: &mut Window, label: &str) {
    h.get_by_label(label).click();
    h.run();
}

/// 打開某一頁，再按上面的按鈕。
fn press(h: &mut Window, tab: &str, button: &str) {
    open_tab(h, tab);
    h.get_by_role_and_label(Role::Button, button).click();
    h.run();
}

fn open_tab(h: &mut Window, tab: &str) {
    h.get_by_role_and_label(Role::Tab, tab).click();
    h.run();
}

/// 在開始畫面選範例。
fn sample(h: &mut Window, name: &str) {
    h.get_by_label("開始一個分析");
    click(h, name);
}

/// 已經有模型時，從選單換成範例。
fn replace(h: &mut Window, name: &str) {
    click(h, "範例");
    click(h, name);
}

/// 換元素，`family` 是工具列上的種類。
fn choose(h: &mut Window, family: &str, element: &str) {
    press(h, "網格", family);
    click(h, element);
}

/// 把條件加到已經選好的面。
fn load(h: &mut Window, kind: &str) {
    press(h, "載重", kind);
    click(h, "加到選取的面");
}

fn force(h: &mut Window, fz: &str) {
    press(h, "載重", "合力");
    enter(h, "Fz", fz);
    click(h, "加到選取的面");
}

/// 3D 畫面的大小會隨介面改變。測試裡的位置是以 (281, 0) 到 (1200, 735) 的畫面寫的，這裡換算成現在的位置。
fn place(h: &Window, x: f32, y: f32) -> Pos2 {
    let rect = h.get_by_label("3D 畫面").rect();
    rect.center() + (Pos2::new(x, y) - Pos2::new(740.0, 367.5)) * rect.height() / 735.0
}

fn pick(h: &mut Window, x: f32, y: f32) {
    let at = place(h, x, y);
    click_at(h, at.x, at.y);
}

fn click_at(h: &mut Window, x: f32, y: f32) {
    // 按下和放開之間不能跑畫面，模擬的時間會長到不算點一下。
    let at = Pos2::new(x, y);
    h.hover_at(at);
    h.drag_at(at);
    h.drop_at(at);
    h.run();
}

fn drag(h: &mut Window, from: Pos2, to: Pos2) {
    h.hover_at(from);
    h.drag_at(from);
    h.run();
    h.hover_at(to);
    h.drop_at(to);
    h.run();
}

fn count(img: &image::RgbaImage, pick: impl Fn([i32; 3]) -> bool) -> usize {
    img.pixels().filter(|p| pick([p[0], p[1], p[2]].map(i32::from))).count()
}

/// 接近選取用橘色。
fn orange([r, g, b]: [i32; 3]) -> bool {
    r > 100 && b * 3 < r && g < r && g * 3 > r
}

#[test]
fn cut_a_plate_and_undo() {
    let mut h = window();
    sample(&mut h, "有孔平板");
    h.get_by_label_contains("已讀入 有孔平板");
    h.get_by_label_contains("要再切割");
    shot(&mut h, "plate-1-loaded");

    click(&mut h, "在此切割");
    h.get_by_label("已切割，現在有 2 塊");
    click(&mut h, "Y");
    click(&mut h, "在此切割");
    h.get_by_label("已切割，現在有 4 塊");
    press(&mut h, "建模", "三點切割");
    shot(&mut h, "plate-2-vertices");
    press(&mut h, "建模", "復原");
    press(&mut h, "建模", "復原");
    h.get_by_label_contains("第 1 塊：187433.6 mm³");
    assert!(h.query_by_label_contains("第 2 塊").is_none());
}

/// 開始分析並等背景求解完成。計算中的轉圈動畫會一直重畫，所以只能逐格前進。
fn solve(h: &mut Window) {
    open_tab(h, "分析");
    h.get_by_label("開始分析").click();
    h.run_steps(3);
    for _ in 0..600 {
        h.step();
        if h.query_all_by_label_contains("計算中").next().is_none() {
            h.run();
            return;
        }
        std::thread::sleep(std::time::Duration::from_millis(100));
    }
    panic!("一分鐘還沒算完");
}

/// 水平拖曳一個畫面高度是轉半圈。範例零件轉半圈後看起來一樣，所以同一個位置會點到另一端。
fn half_turn(h: &mut Window) {
    let rect = h.get_by_label("3D 畫面").rect();
    let from = Pos2::new(rect.center().x - 0.5 * rect.height(), rect.bottom() - 20.0);
    drag(h, from, from + Vec2::new(rect.height(), 0.0));
}

fn select(h: &mut Window, places: &[(f32, f32)]) {
    for (i, &(x, y)) in places.iter().enumerate() {
        h.event(Event::ModifiersChanged(if i > 0 { Modifiers::COMMAND } else { Modifiers::NONE }));
        pick(h, x, y);
    }
    h.event(Event::ModifiersChanged(Modifiers::NONE));
    h.run();
    h.get_by_label_contains(&format!("共選 {} 個面", places.len()));
}

/// 一端固定、另一端受 1000 N：樑理論的端點位移是 0.96 mm。
#[test]
fn analyse_a_cantilever() {
    let mut h = window();
    shot(&mut h, "start");
    sample(&mut h, "方樑");
    select(&mut h, &[(995.0, 465.0)]);
    assert!(count(&shot(&mut h, "beam-1-selected"), orange) > 2000);
    load(&mut h, "合力");
    half_turn(&mut h);
    select(&mut h, &[(995.0, 465.0)]);
    load(&mut h, "固定");
    h.get_by_label("固定 XYZ（1 個面）");
    h.get_by_label("合力 (0, 0, -1000) N（1 個面）");
    shot(&mut h, "beam-1-loads");
    half_turn(&mut h);
    press(&mut h, "網格", "切網格");
    status(&h, "2500 個元素");
    shot(&mut h, "beam-2-mesh");
    solve(&mut h);
    let done = status(&h, "計算完成");
    let largest: f64 = done.split("最大位移 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
    // 厚度方向只有 5 個減積分元素，會比理論軟約 3%。Abaqus 手冊公布的 C3D8R 在 4 個元素時軟 6%、8 個時軟 1.5%。
    assert!((largest / 0.96 - 1.0).abs() < 0.04, "{done}");
    let img = shot(&mut h, "beam-3-result");
    assert!(count(&img, |[r, g, b]| b > 150 && r < 20 && g < 120) > 1000, "低應力區應為藍色");
    assert!(count(&img, |[r, g, b]| r > 150 && b < 20 && g < 120) > 100, "固定端應為紅色");

    abaqus_round_trip(&mut h, "beam", "TYPE=C3D8R,", "元素 1 積分點 1");

    // 改條件後舊結果必須消失，不能讓人誤看。
    h.get_all_by_label("刪除").next().unwrap().click();
    h.run();
    assert!(h.query_by_label("變形放大").is_none());
    open_tab(&mut h, "分析");
    h.get_by_label("還沒設定載重");
    assert!(h.query_by_label_contains("積分點應力：最大差").is_none());
}

/// 匯出 .inp，再拿一份 Abaqus 格式的結果比對。結果只寫一個明顯不同的位移，要能指出在哪裡。
fn abaqus_round_trip(h: &mut Window, name: &str, element: &str, place: &str) {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("{name}.inp"));
    h.state_mut().export_abaqus(&path);
    h.run();
    h.get_by_label_contains(&format!("abaqus job={name} interactive"));
    assert!(std::fs::read_to_string(&path).unwrap().contains(element));

    let path = path.with_extension("csv");
    let section = usize::from(place.contains("截面點"));
    std::fs::write(&path, format!("time,component,label,point,section,value\n1.0,U1,1,0,0,100.0\n1.0,S11,1,1,{section},1e9\n")).unwrap();
    h.state_mut().compare_abaqus(&path);
    h.run();
    h.get_by_label_contains("比對完成");
    h.get_by_label_contains("位移：最大差 100.00%");
    h.get_by_label_contains(place).scroll_to_me();
    h.run();
    shot(h, &format!("{name}-abaqus"));

    std::fs::write(&path, "").unwrap();
    h.state_mut().compare_abaqus(&path);
    h.run();
    h.get_by_label_contains("無法讀取");
}

/// 沒有網格或結果時，匯出與比對只說明原因。
#[test]
fn abaqus_tools_need_a_mesh_and_results() {
    let mut h = window();
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("nothing.inp");
    h.state_mut().export_abaqus(&path);
    h.run();
    h.get_by_label("還沒切網格");
    assert!(!path.exists());
    h.state_mut().compare_abaqus(&path);
    h.run();
    h.get_by_label("還沒有分析結果");
}

/// 同一根樑突然受力：最大位移約是靜力 0.96 mm 的兩倍，而且可以看不同時刻。
#[test]
fn analyse_a_suddenly_loaded_cantilever() {
    let mut h = window();
    sample(&mut h, "方樑");
    select(&mut h, &[(995.0, 465.0)]);
    load(&mut h, "合力");
    half_turn(&mut h);
    select(&mut h, &[(995.0, 465.0)]);
    load(&mut h, "固定");
    half_turn(&mut h);
    press(&mut h, "網格", "切網格");
    press(&mut h, "分析", "動態");
    // 最大位移約在 0.58 ms，算到 1 ms 就夠。
    let duration = |h: &Window| h.get_by_role_and_label(Role::SpinButton, "分析時間").rect().center();
    let at = duration(&h);
    click_at(&mut h, at.x, at.y);
    h.key_press_modifiers(Modifiers::COMMAND, Key::A);
    h.event(Event::Text("1".into()));
    h.key_press(Key::Enter);
    h.run();

    // 計算中可以停止。
    h.get_by_label("開始分析").click();
    h.run_steps(3);
    h.get_by_label("停止").click();
    h.run_steps(3);
    h.run();
    h.get_by_label("已停止計算");

    solve(&mut h);
    let done = status(&h, "計算完成");
    let largest: f64 = done.split("最大位移 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
    assert!((largest / (2.0 * 0.96) - 1.0).abs() < 0.05, "{done}");
    assert!(!done.contains("注意"), "{done}");
    let steps: usize = done.split("共 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
    assert!((4000..7000).contains(&steps), "分析時間要是輸入的 1 ms：{done}");
    let peak = shot(&mut h, "beam-4-explicit");
    click(&mut h, "下一刻");
    assert!(shot(&mut h, "beam-5-later") != peak, "換時刻後畫面要跟著變");
    h.get_by_label("播放").click();
    h.run_steps(5);
    click(&mut h, "暫停");

    // 改設定後舊結果必須消失。
    press(&mut h, "分析", "靜力");
    assert!(h.query_by_label("播放").is_none());
}

/// 方塊放在底座上：先用靜力往下壓，再用動態讓它往下撞。
#[test]
fn press_and_drop_a_block() {
    let mut h = window();
    sample(&mut h, "兩個方塊（接觸）");
    h.get_by_label_contains("共 2 個實體");
    press(&mut h, "網格", "元素大小");
    enter(&mut h, "邊長", "4");
    press(&mut h, "網格", "切網格");
    h.get_by_label_contains("改成「接觸」");
    press(&mut h, "連接", "接觸設定");
    click(&mut h, "接觸");
    press(&mut h, "網格", "切網格");
    h.get_by_label_contains("個節點，最差品質 1.00");
    shot(&mut h, "blocks-1-mesh");

    // 底座的兩個側面固定，方塊頂面加壓力。
    select(&mut h, &[(600.0, 510.0), (900.0, 500.0)]);
    load(&mut h, "固定");
    select(&mut h, &[(740.0, 240.0)]);
    load(&mut h, "壓力");
    solve(&mut h);
    let done = status(&h, "計算完成");
    // 平均是 10 MPa，方塊的邊緣會比較高。
    let pressure = number_after(&done, "最大接觸壓力 ");
    assert!((10.0..40.0).contains(&pressure) && !done.contains("注意"), "{done}");
    shot(&mut h, "blocks-2-pressed");
    click(&mut h, "顯示");
    click(&mut h, "接觸壓力 CPRESS (MPa)");
    // 接觸面朝下，被底座擋住，所以只看底座。
    click(&mut h, "零件");
    click(&mut h, "只看第 1 個");
    shot(&mut h, "blocks-3-pressure");

    press(&mut h, "分析", "動態");
    h.get_all_by_label("刪除").nth(1).unwrap().click();
    h.run();
    open_tab(&mut h, "載重");
    select(&mut h, &[(740.0, 240.0)]);
    load(&mut h, "初速度");
    h.get_by_label("初速度 (0, 0, -1) m/s（整個零件）");
    open_tab(&mut h, "分析");
    enter(&mut h, "分析時間", "0.03");
    solve(&mut h);
    let done = status(&h, "計算完成");
    // 兩根一樣的鋼棒以 1 m/s 對撞是 ρcv/2 = 20 MPa；底座比較大，邊緣也會比較高。
    let pressure = number_after(&done, "最大接觸壓力 ");
    assert!((20.0..100.0).contains(&pressure) && !done.contains("注意"), "{done}");
    shot(&mut h, "blocks-4-impact");
}

/// 在數字欄位裡輸入新的值。
fn enter(h: &mut Window, label: &str, value: &str) {
    h.get_by_role_and_label(Role::SpinButton, label).scroll_to_me();
    h.run();
    let at = h.get_by_role_and_label(Role::SpinButton, label).rect().center();
    click_at(h, at.x, at.y);
    h.key_press_modifiers(Modifiers::COMMAND, Key::A);
    h.event(Event::Text(value.into()));
    h.key_press(Key::Enter);
    h.run();
}

/// 狀態列的說明。模型樹和提示也可能有一樣的字，所以只找一般文字。
fn status(h: &Window, part: &str) -> String {
    let found = h.query_all_by_label_contains(part).find(|n| n.accesskit_node().role() == Role::Label);
    found.and_then(|n| n.value()).unwrap_or_else(|| panic!("沒有「{part}」"))
}

fn number_after(text: &str, before: &str) -> f64 {
    let rest = text.split(before).nth(1).unwrap_or_else(|| panic!("「{text}」裡沒有「{before}」"));
    rest.split([' ', '%']).next().unwrap().parse().unwrap()
}

/// 同一根樑，降伏應力 250 MPa 且不硬化時，由樑理論最多撐 1250 N；固定端限制側向收縮，實際會再高一些，但不超過 1.155 倍（1443 N）。
/// 1200 N 時根部降伏，1500 N 時撐不住。
#[test]
fn analyse_a_yielding_cantilever() {
    let mut h = window();
    sample(&mut h, "方樑");
    select(&mut h, &[(995.0, 465.0)]);
    force(&mut h, "-1200");
    half_turn(&mut h);
    select(&mut h, &[(995.0, 465.0)]);
    load(&mut h, "固定");
    half_turn(&mut h);
    press(&mut h, "網格", "切網格");
    press(&mut h, "材料", "塑性");
    click(&mut h, "會降伏（塑性）");
    shot(&mut h, "plastic-1-settings");
    // 應力往下掉的表不合理，要說明原因而且不能開始。
    enter(&mut h, "降伏應力 2", "200");
    h.get_by_label_contains("降伏應力表不合理");
    enter(&mut h, "降伏應力 2", "400");
    assert!(h.query_by_label_contains("降伏應力表不合理").is_none());
    solve(&mut h);
    let done = status(&h, "計算完成");
    assert!(number_after(&done, "最大位移 ") > 1.2 * 0.96 && number_after(&done, "最大塑性應變 ") > 0.05, "{done}");
    assert!(!done.contains("注意"), "{done}");
    h.get_by_label("載重 100.0%");
    let full = shot(&mut h, "plastic-2-mises");
    click(&mut h, "上一刻");
    h.get_by_label("載重 90.0%");
    assert!(shot(&mut h, "plastic-3-earlier") != full);

    // 拿掉硬化，載重加到 1500 N。
    press(&mut h, "材料", "塑性");
    h.get_all_by_label("刪除").nth(2).unwrap().click();
    h.run();
    h.get_all_by_label("刪除").next().unwrap().click();
    h.run();
    open_tab(&mut h, "載重");
    select(&mut h, &[(995.0, 465.0)]);
    force(&mut h, "-1500");
    solve(&mut h);
    let done = status(&h, "撐不住了");
    let reached = number_after(&done, "載重超過 ") * 15.0;
    assert!((1200.0..1443.0).contains(&reached), "{done}");
    h.get_by_label("載重 90.0%");
    press(&mut h, "結果", "載重曲線");
    h.get_by_label("載重–位移曲線");
    shot(&mut h, "plastic-4-limit");
}

/// 把樑的端面壓下 4 mm 再放手：根部降伏，所以只彈回一部分，彈回的量就是最大的力除以彈性剛度。
#[test]
fn press_a_cantilever_and_let_go() {
    let mut h = window();
    sample(&mut h, "方樑");
    select(&mut h, &[(995.0, 465.0)]);
    press(&mut h, "載重", "指定位移");
    enter(&mut h, "Uz 移動量", "-4");
    shot(&mut h, "release-1-move");
    click(&mut h, "加到選取的面");
    h.get_by_label("移動 Z -4 mm（1 個面）");
    half_turn(&mut h);
    select(&mut h, &[(995.0, 465.0)]);
    load(&mut h, "固定");
    half_turn(&mut h);
    press(&mut h, "網格", "元素大小");
    enter(&mut h, "邊長", "4");
    press(&mut h, "網格", "切網格");
    press(&mut h, "材料", "塑性");
    click(&mut h, "會降伏（塑性）");
    open_tab(&mut h, "分析");
    assert!(h.query_by_label("放手").is_none());
    click(&mut h, "加完後再放開（卸載）");
    h.get_by_label("放手");
    shot(&mut h, "release-2-settings");
    solve(&mut h);
    let done = status(&h, "計算完成");
    let (most, left, force) = (number_after(&done, "最大位移 "), number_after(&done, "放開後剩下 "), number_after(&done, "需要 "));
    assert!((4.0..4.1).contains(&most) && (1250.0..1700.0).contains(&force), "{done}");
    // 樑理論是每 1000 N 彎 0.96 mm；厚度只有兩三個減積分元素，會再軟一些。
    assert!(((most - left) / (0.96e-3 * force) - 1.0).abs() < 0.25, "{done}");
    h.get_by_label("完全放開");
    press(&mut h, "結果", "載重曲線");
    h.get_by_label("力–位移曲線 (N)");
    shot(&mut h, "release-3-left");
}

/// 10 萬 N 會讓線性分析的位移接近樑長，並不合理。
/// 大變形時 PL²/EI ≈ 3，由 elastica 的表，端點位移的大小約是樑長的 0.65 倍。
#[test]
fn analyse_a_far_bending_cantilever() {
    let mut h = window();
    sample(&mut h, "方樑");
    select(&mut h, &[(995.0, 465.0)]);
    force(&mut h, "-100000");
    half_turn(&mut h);
    select(&mut h, &[(995.0, 465.0)]);
    load(&mut h, "固定");
    half_turn(&mut h);
    press(&mut h, "網格", "切網格");
    solve(&mut h);
    let linear = status(&h, "計算完成");
    assert!(linear.contains("請打開「大變形」"), "{linear}");
    open_tab(&mut h, "分析");
    click(&mut h, "大變形（NLGEOM）");
    solve(&mut h);
    let done = status(&h, "計算完成");
    assert!((number_after(&done, "最大位移 ") / 65.0 - 1.0).abs() < 0.05, "{linear} / {done}");
    assert!(!done.contains("大變形"), "{done}");
    shot(&mut h, "large-1-result");
}

/// 有孔平板從切割到應力，全部用滑鼠操作。
#[test]
fn analyse_a_plate_with_a_hole() {
    let mut h = window();
    sample(&mut h, "有孔平板");
    click(&mut h, "在此切割");
    click(&mut h, "Y");
    click(&mut h, "在此切割");
    press(&mut h, "建模", "三點切割");
    for (x, y) in [(881.0, 499.0), (881.0, 525.0), (599.0, 209.0)] {
        pick(&mut h, x, y);
    }
    // 切完可以接著點，不必重按按鈕。
    h.get_by_label("已切割，現在有 6 塊");
    for (x, y) in [(413.0, 321.0), (413.0, 348.0), (1066.0, 387.0)] {
        pick(&mut h, x, y);
    }
    h.get_by_label("已切割，現在有 8 塊");
    assert!(h.query_by_label_contains("要再切割").is_none());
    let end = [(1020.0, 428.0), (928.0, 485.0)];
    open_tab(&mut h, "載重");
    select(&mut h, &end);
    load(&mut h, "壓力");
    half_turn(&mut h);
    select(&mut h, &end);
    load(&mut h, "固定");
    half_turn(&mut h);
    press(&mut h, "網格", "切網格");
    shot(&mut h, "plate-3-mesh");
    solve(&mut h);
    status(&h, "計算完成");
    shot(&mut h, "plate-4-result");
}

/// 階梯軸：沿圓柱面切割、逐邊份數、存檔再開檔。
#[test]
fn analyse_a_stepped_shaft_and_save_it() {
    let mut h = window();
    sample(&mut h, "階梯軸");
    // 切割前先設條件：頂面加壓、底面固定。
    select(&mut h, &[(740.0, 100.0)]);
    load(&mut h, "壓力");
    let tilt = |h: &mut Window, dy: f32| {
        let (from, to) = (place(h, 330.0, 400.0), place(h, 330.0, 400.0 + dy));
        drag(h, from, to);
    };
    tilt(&mut h, -234.0);
    select(&mut h, &[(740.0, 633.0), (655.0, 633.0)]);
    load(&mut h, "固定");
    tilt(&mut h, 234.0);
    // 沿階梯面、小圓柱面切，再切十字。
    for (x, y, blocks) in [(665.0, 380.0, 2), (720.0, 250.0, 3)] {
        press(&mut h, "建模", "沿面切割");
        select(&mut h, &[(x, y)]);
        click(&mut h, "沿選取的面切割");
        h.get_by_label(&format!("已切割，現在有 {blocks} 塊"));
    }
    press(&mut h, "建模", "平面切割");
    click(&mut h, "在此切割");
    click(&mut h, "Y");
    click(&mut h, "在此切割");
    h.get_by_label("已切割，現在有 12 塊");
    h.get_by_label("壓力 10 MPa（4 個面）");
    h.get_by_label("固定 XYZ（8 個面）");
    // 大圓柱前方的直邊用預設的 4 份。
    press(&mut h, "網格", "邊的份數");
    pick(&mut h, 678.0, 520.0);
    h.get_by_label("已選 1 條邊");
    click(&mut h, "設定");
    h.get_by_label("1 條邊各切 4 份，請重新切網格");
    shot(&mut h, "shaft-2-seeded");
    press(&mut h, "網格", "切網格");
    let meshed = status(&h, "個元素");
    shot(&mut h, "shaft-3-mesh");

    // 存檔後在新視窗開啟，要能得到同樣的網格並完成分析。
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("shaft.femcraft");
    h.state_mut().save(&path);
    h.run();
    h.get_by_label_contains("已存到");
    let mut h = window();
    h.state_mut().open(&path);
    h.run();
    h.get_by_label("固定 XYZ（8 個面）");
    press(&mut h, "網格", "切網格");
    assert_eq!(status(&h, "個元素"), meshed);
    solve(&mut h);
    status(&h, "計算完成");
    shot(&mut h, "shaft-4-result");
}

/// 同一根方樑改用 S4R：上表面當殼，兩端的面設條件，撓度要和樑理論一致。
#[test]
fn analyse_a_shell() {
    let mut h = window();
    sample(&mut h, "方樑");
    // 先選動態再換成殼：殼只做靜力分析，動態設定要藏起來。
    press(&mut h, "分析", "動態");
    choose(&mut h, "殼", "S4R");
    open_tab(&mut h, "分析");
    h.get_by_label("S4R 目前只能做線性靜力分析");
    assert!(h.query_by_label("分析時間").is_none());
    press(&mut h, "網格", "殼");
    select(&mut h, &[(740.0, 330.0)]);
    click(&mut h, "設為殼面");
    h.get_by_label("已指定 1 個殼面");
    shot(&mut h, "shell-1-faces");
    select(&mut h, &[(995.0, 465.0)]);
    load(&mut h, "合力");
    half_turn(&mut h);
    select(&mut h, &[(995.0, 465.0)]);
    load(&mut h, "固定");
    h.get_by_label("固定 XYZ 轉角（1 個面）");
    half_turn(&mut h);
    press(&mut h, "網格", "切網格");
    status(&h, "個元素");
    shot(&mut h, "shell-2-mesh");
    solve(&mut h);
    let done = status(&h, "計算完成");
    let largest: f64 = done.split("最大位移 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
    assert!((largest / 0.96 - 1.0).abs() < 0.03, "{done}");
    shot(&mut h, "shell-3-result");
    click(&mut h, "內側 SNEG");
    shot(&mut h, "shell-4-inner");
    abaqus_round_trip(&mut h, "shell", "TYPE=S4R,", "元素 1 截面點 1");

    // 換回實體元素時，殼的網格與結果都要消失。
    choose(&mut h, "六面體", "C3D8R");
    assert!(h.query_by_label("變形放大").is_none());
    open_tab(&mut h, "分析");
    h.get_by_label("還沒切網格");
}

/// 範例的 H 型鋼不用切割，自動抽中面就能分析：一端固定，另一端往下壓。
#[test]
fn analyse_a_whole_h_beam() {
    let mut h = window();
    sample(&mut h, "H 型鋼");
    choose(&mut h, "殼", "S4R");
    click(&mut h, "自動抽中面");
    h.get_by_label_contains("找到 3 塊板");
    shot(&mut h, "h-beam-1-plates");

    // 點翼板的端面，整個 H 形端面會一起選到。
    let end = [(979.0, 355.0)];
    select(&mut h, &end);
    load(&mut h, "合力");
    half_turn(&mut h);
    select(&mut h, &end);
    shot(&mut h, "h-beam-2-end");
    load(&mut h, "固定");
    h.get_by_label("固定 XYZ 轉角（1 個面）");
    half_turn(&mut h);
    press(&mut h, "網格", "切網格");
    status(&h, "個元素");
    shot(&mut h, "h-beam-3-mesh");
    solve(&mut h);
    let done = status(&h, "計算完成");
    let largest: f64 = done.split("最大位移 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
    // 樑理論：彎曲 0.0110 加剪切 0.0059。合力均勻加在整個端面時，翼板尖端會再往下彎約 0.0075
    // （沒有孔的樑和實體元素比過，見 fem-mesh 的 tests/middle.rs），孔又多一點。
    assert!((0.0244..0.0256).contains(&largest), "{done}");
    h.get_by_label("背面 SNEG");
    shot(&mut h, "h-beam-4-result");
    abaqus_round_trip(&mut h, "h_beam", "*ELSET, ELSET=SECTION-2", "截面點 1");

    // 存檔再開，仍然是自動抽中面。
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("h_beam.femcraft");
    h.state_mut().save(&path);
    let mut h = window();
    h.state_mut().open(&path);
    h.run();
    press(&mut h, "網格", "殼");
    h.get_by_label_contains("找到 3 塊板");
}

fn largest(h: &Window) -> f64 {
    let done = status(&h, "計算完成");
    done.split("最大位移 ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap()
}

/// 階梯軸不切割，直接切四面體分析。
#[test]
fn analyse_a_shaft_with_tetrahedra() {
    let mut h = window();
    sample(&mut h, "階梯軸");
    h.get_by_label_contains("要再切割");
    press(&mut h, "網格", "四面體");
    shot(&mut h, "elements-menu");
    click(&mut h, "C3D10");
    assert!(h.query_by_label_contains("要再切割").is_none());
    open_tab(&mut h, "分析");
    h.get_by_label("C3D10 目前只能做線性靜力分析");
    press(&mut h, "網格", "元素大小");
    enter(&mut h, "邊長", "6");
    press(&mut h, "網格", "切網格");
    status(&h, "個元素");
    let mesh = shot(&mut h, "tet-1-mesh");
    assert!(count(&mesh, |[r, g, b]| r < 60 && g < 60 && b < 60) > 2_000, "看得到元素邊線");
}

/// 範例的 H 型鋼當成一根樑：一端固定、另一端往下壓，撓度要和樑理論一致。
#[test]
fn analyse_a_beam_element() {
    let mut h = window();
    sample(&mut h, "H 型鋼");
    choose(&mut h, "樑", "B31");
    h.get_by_label_contains("I 形 高 200、寬 100、翼板 8、腹板 5.5，長 500");
    shot(&mut h, "beam-0-members");
    let end = [(979.0, 355.0)];
    select(&mut h, &end);
    load(&mut h, "合力");
    half_turn(&mut h);
    select(&mut h, &end);
    load(&mut h, "固定");
    half_turn(&mut h);
    press(&mut h, "網格", "切網格");
    status(&h, "個元素");
    shot(&mut h, "beam-1-mesh");
    solve(&mut h);
    // 彎曲 PL³/3EI，加上剪力變形 PL/kGA（k = 0.44）。
    let (e, i) = (210_000.0, (100.0 * 200f64.powi(3) - 94.5 * 184f64.powi(3)) / 12.0);
    let want = 1000.0 * 500f64.powi(3) / (3.0 * e * i) + 1000.0 * 500.0 / (0.44 * e / 2.6 * 2612.0);
    assert!((largest(&h) / want - 1.0).abs() < 0.02, "{} 應為 {want}", largest(&h));
    shot(&mut h, "beam-2-result");
    abaqus_round_trip(&mut h, "beam", "SECTION=I\n", "節點 1");
}

/// 有孔平板的上表面直接用三角形殼，不用切過孔。
#[test]
fn mesh_a_holed_plate_with_triangles() {
    let mut h = window();
    sample(&mut h, "有孔平板");
    choose(&mut h, "殼", "S3R");
    select(&mut h, &[(640.0, 380.0)]);
    click(&mut h, "設為殼面");
    press(&mut h, "網格", "切網格");
    status(&h, "個元素");
    shot(&mut h, "triangle-1-mesh");
}

/// 點切線、線切面、沿線切體。
#[test]
fn partition_with_points_and_lines() {
    let mut h = window();
    sample(&mut h, "方樑");
    press(&mut h, "建模", "點切線");
    let ends = [(751.0, 382.0), (729.0, 295.0)];
    for (i, (x, y)) in ends.into_iter().enumerate() {
        pick(&mut h, x, y);
        h.get_by_label("調整位置後按「加點」");
        if i == 0 {
            assert!(count(&shot(&mut h, "partition-1-point"), orange) > 100);
        }
        click(&mut h, "加點");
        h.get_by_label("已在邊上加點，切網格時這裡一定會有節點");
    }
    // 有修改時換模型要先問；取消後模型還在。
    replace(&mut h, "有孔平板");
    h.get_by_label("「方樑」有還沒存的修改");
    shot(&mut h, "partition-2-unsaved");
    click(&mut h, "取消");

    press(&mut h, "建模", "線切面");
    for (x, y) in ends {
        pick(&mut h, x, y);
    }
    h.get_by_label("已在面上畫線");
    h.get_by_label_contains("請沿線切體");
    // 只選到線一側的面。
    open_tab(&mut h, "載重");
    select(&mut h, &[(900.0, 390.0)]);
    let half = count(&shot(&mut h, "partition-3-half-selected"), orange);
    assert!((8_000..25_000).contains(&half), "{half}");
    load(&mut h, "壓力");

    press(&mut h, "建模", "沿線切體");
    shot(&mut h, "partition-4-line");
    pick(&mut h, 740.0, 338.0);
    h.get_by_label("已切割，現在有 2 塊");
    h.get_by_label("壓力 10 MPa（1 個面）");
    assert!(h.query_by_label_contains("請沿線切體").is_none());
    press(&mut h, "網格", "切網格");
    status(&h, "個元素");
    shot(&mut h, "partition-5-mesh");

    // 存檔後就不再問。
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("partition.femcraft");
    h.state_mut().save(&path);
    h.run();
    replace(&mut h, "有孔平板");
    h.get_by_label_contains("已讀入 有孔平板");
    assert!(h.query_by_label_contains("有還沒存的修改").is_none());
}

/// 送出關閉視窗的要求，回傳視窗有沒有被留住。
fn close(h: &mut Window) -> bool {
    h.input_mut().viewports.entry(ViewportId::ROOT).or_default().events.push(ViewportEvent::Close);
    h.step();
    h.output().viewport_output[&ViewportId::ROOT].commands.contains(&ViewportCommand::CancelClose)
}

#[test]
fn closing_asks_to_save_changes() {
    let mut h = window();
    assert!(!close(&mut h), "沒有模型時直接關閉");
    sample(&mut h, "方樑");
    assert!(!close(&mut h), "只載入沒修改時直接關閉");
    click(&mut h, "在此切割");
    assert!(close(&mut h));
    h.run();
    click(&mut h, "取消");
    assert!(h.query_by_label_contains("有還沒存的修改").is_none());
    assert!(close(&mut h));
    h.run();
    h.get_by_label("不存檔").click();
    h.step();
    assert!(h.output().viewport_output[&ViewportId::ROOT].commands.contains(&ViewportCommand::Close));
    assert!(!close(&mut h), "同意之後不再攔下");
}

/// 瀏覽器測試只能用座標點按鈕。工具列改了，就要更新 web/buttons.json。
#[test]
fn web_test_clicks_the_right_buttons() {
    let places: serde_json::Value = serde_json::from_str(include_str!("../../../web/buttons.json")).unwrap();
    let check = |h: &Window, role: Role, name: &str, at: &serde_json::Value| {
        let at = Pos2::new(at[0].as_f64().unwrap() as f32, at[1].as_f64().unwrap() as f32);
        let rect = h.get_by_role_and_label(role, name).rect();
        assert!(rect.shrink(4.0).contains(at), "「{name}」在 {rect:?}，不是 {at:?}");
    };
    let mut h = window();
    sample(&mut h, "方樑");
    for (name, at) in places["tabs"].as_object().unwrap() {
        check(&h, Role::Tab, name, at);
    }
    for (name, button) in places["buttons"].as_object().unwrap() {
        if let Some(tab) = button["tab"].as_str() {
            open_tab(&mut h, tab);
        }
        check(&h, Role::Button, name, &button["at"]);
    }
}

/// 在草圖畫布上點 (u, v) mm。`half` 是畫布一開始看到的範圍：原點在中央，短邊的八成是 `2 * half`。
fn click_sketch(h: &mut Window, half: f32, u: f32, v: f32) {
    let rect = h.get_by_label("草圖畫布").rect();
    let scale = 0.8 * rect.width().min(rect.height()) / (2.0 * half);
    let at = rect.center() + Vec2::new(u, -v) * scale;
    click_at(h, at.x, at.y);
}

/// 工具列上的按鈕；草圖的工具沒有分頁。
fn tool(h: &mut Window, name: &str) {
    h.get_by_role_and_label(Role::Button, name).click();
    h.run();
}

/// 從零開始：畫底板、鑽孔、倒圓角，再改尺寸，最後切網格分析。
#[test]
fn model_a_plate_from_nothing() {
    let mut h = window();
    click(&mut h, "自己畫零件");
    shot(&mut h, "model-1-plane");
    click(&mut h, "開始畫草圖");
    tool(&mut h, "矩形");
    click_sketch(&mut h, 60.0, 0.0, 0.0);
    click_sketch(&mut h, 60.0, 50.0, 30.0);
    shot(&mut h, "model-2-rectangle");
    enter(&mut h, "線 1 長度", "80");
    enter(&mut h, "線 2 長度", "40");
    status(&h, "所有線條都已經固定");
    shot(&mut h, "model-3-dimensions");
    tool(&mut h, "完成草圖");
    enter(&mut h, "深度", "10");
    shot(&mut h, "model-4-depth");
    click(&mut h, "完成");
    h.get_by_label("第 1 塊：32000.0 mm³");
    shot(&mut h, "model-5-plate");

    // 在頂面畫圓，貫穿成孔。
    press(&mut h, "建模", "拉伸");
    click(&mut h, "上");
    let rect = h.get_by_label("3D 畫面").rect();
    click_at(&mut h, rect.center().x, rect.center().y);
    h.get_by_label("草圖會畫在選取的平面上");
    click(&mut h, "開始畫草圖");
    tool(&mut h, "圓");
    for (u, v) in [("40", "20"), ("50", "20")] {
        enter(&mut h, "水平", u);
        enter(&mut h, "垂直", v);
        click(&mut h, "點這個座標");
    }
    enter(&mut h, "圓 1 直徑", "16");
    shot(&mut h, "model-6-hole");
    tool(&mut h, "完成草圖");
    click(&mut h, "挖掉");
    click(&mut h, "貫穿");
    click(&mut h, "斜");
    shot(&mut h, "model-7-cut");
    click(&mut h, "完成");
    let hole = std::f64::consts::PI * 64.0 * 10.0;
    h.get_by_label(&format!("第 1 塊：{:.1} mm³", 32000.0 - hole));
    shot(&mut h, "model-8-plate");

    // 改底板的厚度，孔跟著變深。
    click(&mut h, "拉伸 1：10 mm");
    enter(&mut h, "深度", "20");
    click(&mut h, "完成");
    h.get_by_label(&format!("第 1 塊：{:.1} mm³", 2.0 * (32000.0 - hole)));
    shot(&mut h, "model-9-thicker");
    press(&mut h, "建模", "復原");
    h.get_by_label(&format!("第 1 塊：{:.1} mm³", 32000.0 - hole));
}

/// 旋轉做管子，再切網格。
#[test]
fn model_a_pipe_by_revolving() {
    let mut h = window();
    click(&mut h, "自己畫零件");
    tool(&mut h, "旋轉");
    click(&mut h, "XZ（前視）");
    click(&mut h, "開始畫草圖");
    tool(&mut h, "矩形");
    click_sketch(&mut h, 60.0, 20.0, 0.0);
    click_sketch(&mut h, 60.0, 30.0, 40.0);
    tool(&mut h, "完成草圖");
    enter(&mut h, "角度", "90");
    shot(&mut h, "pipe-1-angle");
    click(&mut h, "完成");
    h.get_by_label(&format!("第 1 塊：{:.1} mm³", std::f64::consts::PI * 500.0 * 40.0 / 4.0));
    press(&mut h, "網格", "切網格");
    status(&h, "個元素");
    shot(&mut h, "pipe-2-mesh");
}
