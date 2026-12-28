//! 上方的檔案列、分頁與工具列，以及每個按鈕現在能不能用。

use super::{App, SAMPLES, View, guard, tool::{Command, Item, Tab, Tool}};
use crate::{abaqus, dynamic::Method, files::{self, Purpose}, icons::{Icon, square}, study::Element, theme};
use eframe::egui::{self, Button, Color32, FontId, Frame, Key, Margin, Modifiers, Response, Role, Sense, Stroke, Ui, WidgetInfo, pos2, vec2};

const HEIGHT: f32 = 84.0;
const UNFINISHED: &str = "先在左下角按「完成」或「取消」";

impl App {
    /// 最上面一列：檔案、範例、專案名稱。
    pub(super) fn top_bar(&mut self, ui: &mut Ui) {
        let ready = !self.scene.parts.is_empty();
        if ready && ui.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::S)) {
            self.save_somewhere();
        }
        ui.horizontal(|ui| {
            bar_style(ui);
            ui.label(egui::RichText::new("FEMCraft").strong().color(Color32::WHITE));
            ui.menu_button("檔案", |ui| {
                menu_style(ui);
                if ui.button("新模型").on_hover_text("從空白開始，自己畫零件").clicked() {
                    self.replace(guard::Next::Empty);
                }
                if ui.button("開啟…").on_hover_text(Command::Open.help()).clicked() {
                    self.ask_file(Purpose::Open, ui.ctx());
                }
                if ui.add_enabled(ready, Button::new("儲存").shortcut_text("⌘/Ctrl+S")).clicked() {
                    self.save_somewhere();
                }
                // 瀏覽器每次存檔都是下載新的檔案，沒有另存的分別。
                if !cfg!(target_arch = "wasm32") && ui.add_enabled(ready, Button::new("另存…")).clicked() {
                    self.save_as();
                }
                ui.separator();
                if ui.add_enabled(self.meshed(), Button::new("匯出 Abaqus 輸入檔…")).on_disabled_hover_text("還沒切網格").clicked() {
                    self.run(Command::Export, ui.ctx());
                }
            });
            ui.menu_button("範例", |ui| {
                menu_style(ui);
                self.samples(ui);
            });
            ui.add_space(4.0);
            if quick(ui, Icon::Open, "開啟", true).clicked() {
                self.ask_file(Purpose::Open, ui.ctx());
            }
            if quick(ui, Icon::Save, "存檔", ready).clicked() {
                self.save_somewhere();
            }
            if ready {
                ui.add_space(12.0);
                ui.add(egui::Label::new(&self.name).truncate());
            }
        });
    }

    /// 範例的按鈕，選單和開始畫面共用。
    pub(super) fn samples(&mut self, ui: &mut Ui) {
        for (name, step) in SAMPLES {
            if ui.button(*name).clicked() {
                self.replace(guard::Next::Sample(name, step));
                ui.close();
            }
        }
    }

    pub(super) fn tabs(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            for tab in Tab::ALL {
                let response = ui.add_enabled_ui(self.making.is_none() || self.tool.tab() == tab, |ui| tab_button(ui, tab, self.tool.tab() == tab)).inner;
                if response.on_hover_text(tab.help()).on_disabled_hover_text(UNFINISHED).clicked() && self.making.is_none() {
                    self.open_tab(tab);
                }
            }
        });
    }

    /// 目前這一頁的按鈕；畫草圖時換成畫圖的工具。
    pub(super) fn ribbon(&mut self, ui: &mut Ui) {
        if self.draft.is_some() {
            self.draft_ribbon(ui);
            return;
        }
        let groups: Vec<_> = self.tool.tab().groups().iter().map(|(name, items)| (*name, items.iter().map(|&item| Press {
            id: item, icon: item.icon(), name: item.name(), help: item.help(), selected: item == Item::Tool(self.tool), blocked: self.blocked(item),
        }).collect())).collect();
        match buttons(ui, &groups) {
            Some(Item::Tool(tool)) => self.press_tool(tool),
            Some(Item::Command(command)) => self.run(command, ui.ctx()),
            None => {}
        }
    }

    /// 再按一次正在點選的工具，就回到這一頁的第一個工具。
    fn press_tool(&mut self, tool: Tool) {
        if self.making.is_some() {
            return;
        }
        if tool == self.tool && tool.pick() != super::Pick::Face {
            self.open_tab(tool.tab());
        } else {
            self.open_tool(tool);
        }
    }

    pub(super) fn open_tab(&mut self, tab: Tab) {
        self.open_tool(match tab {
            // 先看目前用的，不要一打開就換掉使用者的選擇。
            Tab::Solve => self.method_tool(),
            Tab::Mesh => Tool::Size,
            Tab::Model => self.first_model_tool(),
            _ => tab.tools().next().unwrap_or(Tool::CutPlane),
        });
    }

    /// 有零件時多半是要切割，沒有零件時要先做一個。
    pub(super) fn first_model_tool(&self) -> Tool {
        if self.scene.parts.is_empty() { Tool::Extrude } else { Tool::CutPlane }
    }

    /// 目前的分析方法。有些元素只能做靜力分析。
    pub(super) fn method_tool(&self) -> Tool {
        if self.study.method == Method::Explicit && !self.study.element.linear_only() { Tool::Explicit } else { Tool::Static }
    }

    pub(super) fn open_tool(&mut self, tool: Tool) {
        if self.scene.parts.is_empty() && tool.builds() && !self.tool.builds() {
            // 還沒有零件時，先看原點附近。
            self.camera.fit([[-60.0; 3], [60.0; 3]]);
        }
        self.tool = tool;
        self.pick = tool.pick();
        let method = match tool {
            Tool::Static => Method::Static,
            Tool::Explicit => Method::Explicit,
            _ => self.study.method,
        };
        // 只能做靜力的元素本來就不看這個設定，不要動到它。
        if method != self.study.method && !self.study.element.linear_only() {
            self.study.method = method;
            self.study_changed();
        }
        // 換到看得到相關內容的畫面。
        let view = match tool.tab() {
            _ if tool == Tool::EdgeCount => View::Geometry,
            Tab::Model | Tab::Contact | Tab::Load => View::Geometry,
            Tab::Mesh if self.meshed() => View::Mesh,
            Tab::Result if self.solved() => View::Result,
            _ => self.view,
        };
        if view != self.view {
            self.show(view);
        }
        if let Some(text) = tool.prompt().filter(|_| self.blocked(Item::Tool(tool)).is_none()) {
            self.message = text.into();
        }
    }

    pub(super) fn busy(&self) -> bool {
        self.solving.is_some() || self.shell.solving.is_some() || self.beam.solving.is_some()
    }

    /// 現在還不能用的原因。
    pub(super) fn blocked(&self, item: Item) -> Option<String> {
        if item == Item::Command(Command::Open) {
            return None;
        }
        // 正在用的工具不算，不然它的設定面板就打不開了。
        if self.making.is_some() && item != Item::Tool(self.tool) {
            return Some(UNFINISHED.into());
        }
        if item == Item::Command(Command::Undo) {
            return (!self.scene.can_undo()).then(|| "還沒有可以復原的步驟".into());
        }
        if self.scene.parts.is_empty() {
            return (!matches!(item, Item::Tool(t) if t.builds())).then(|| "先用「拉伸」或「方塊」做零件，或開啟檔案".into());
        }
        let element = self.study.element;
        let linear = || element.linear_only().then(|| format!("{} 目前只能做線性靜力分析", element.name()));
        let unless = |ok: bool, why: &str| (!ok).then(|| why.to_string());
        match item {
            Item::Tool(tool) => match tool {
                Tool::SplitBody => unless(self.scene.parts.iter().any(|p| !p.lines.is_empty()), "還沒有線。先用「線切面」畫線"),
                Tool::Contact => unless(self.scene.is_assembly(), "只有一個零件，不必設定").or_else(linear),
                Tool::Plastic | Tool::Explicit => linear(),
                Tool::Move => unless(element.linear_only() || self.study.method == Method::Static, "只用在靜力分析。先到「分析」選「靜力」"),
                Tool::Velocity => linear().or_else(|| unless(self.study.method == Method::Explicit, "只用在動態分析。先到「分析」選「動態」")),
                Tool::Contour | Tool::Compare => unless(self.solved(), "還沒有分析結果"),
                Tool::Curve => unless(self.results.as_ref().is_some_and(|r| !r.curve.is_empty()), "塑性、大變形或接觸的靜力分析算完才有"),
                _ => None,
            },
            Item::Command(command) => match command {
                Command::Mesh => self.unmeshable().map(Into::into),
                Command::Solve if self.busy() => Some("正在計算".into()),
                Command::Solve => self.unsolvable(),
                Command::Stop => unless(self.solving.is_some() && (self.study.method == Method::Explicit || self.study.iterates()), "現在沒有可以停止的計算"),
                Command::Export => unless(self.meshed(), "還沒切網格"),
                _ => None,
            },
        }
    }

    /// 還不能切網格的原因。
    fn unmeshable(&self) -> Option<&'static str> {
        let (ready, why) = match self.study.element {
            e if e.is_tet() => return None,
            Element::B31 => (self.beam.ready(), "模型樹上標示的塊不能用樑，請切開或改用其他元素"),
            e if e.is_shell() => (
                self.study.shell.ready(&self.scene, self.shell.plates.as_ref(), e == Element::S3R),
                if self.study.shell.middle { "這個零件還不能自動抽中面" } else { "先到「殼」指定殼面；標示的面要再切割" },
            ),
            _ => (self.scene.parts.iter().all(|p| p.meshable.is_ok()), "模型樹上標示的塊要先再切割，或改用四面體"),
        };
        (!ready).then_some(why)
    }

    /// 還不能開始分析的原因。
    pub(super) fn unsolvable(&self) -> Option<String> {
        if !self.meshed() {
            return Some("還沒切網格".into());
        }
        self.study.missing().map(Into::into).or_else(|| self.study.analysis().err().map(|e| e.to_string()))
    }

    pub(super) fn run(&mut self, command: Command, ctx: &egui::Context) {
        match command {
            Command::Open => self.ask_file(Purpose::Open, ctx),
            Command::Undo => self.undo(),
            Command::Steel => self.set_material(210_000.0, 0.3, 7850.0, command.name()),
            Command::Aluminium => self.set_material(70_000.0, 0.33, 2700.0, command.name()),
            Command::Mesh => self.build_mesh(),
            Command::Solve => self.solve(ctx),
            Command::Stop => {
                self.solving = None;
                self.message = "已停止計算".into();
            }
            Command::Export => {
                if let Some(path) = files::ask_where("Abaqus 輸入檔", "inp", format!("{}.inp", abaqus::job_name(&self.name))) {
                    self.export_abaqus(&path);
                }
            }
        }
    }

    fn set_material(&mut self, e: f64, nu: f64, density: f64, name: &str) {
        (self.study.e, self.study.nu, self.study.dynamic.density) = (e, nu, density);
        self.study_changed();
        self.message = format!("材料已改成{name}。降伏應力要在「塑性」另外填");
    }
}

/// 工具列上的一個按鈕。
pub(super) struct Press<T> {
    pub id: T,
    pub icon: Icon,
    pub name: &'static str,
    pub help: &'static str,
    pub selected: bool,
    /// 現在不能按的原因。
    pub blocked: Option<String>,
}

/// 一排分組的按鈕，回傳按了哪一個。視窗太窄時可以左右捲動。
pub(super) fn buttons<T: Copy>(ui: &mut Ui, groups: &[(&'static str, Vec<Press<T>>)]) -> Option<T> {
    ui.set_height(HEIGHT);
    let mut pressed = None;
    egui::ScrollArea::horizontal().id_salt("ribbon").auto_shrink(false).show(ui, |ui| {
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            for (i, (name, items)) in groups.iter().enumerate() {
                if i > 0 {
                    let (rect, _) = ui.allocate_exact_size(vec2(9.0, HEIGHT), Sense::hover());
                    ui.painter().vline(rect.center().x, rect.shrink(6.0).y_range(), Stroke::new(1.0, theme::LINE));
                }
                // 按鈕少的時候，寬度也要放得下組名。
                let name = ui.painter().layout_no_wrap((*name).into(), FontId::proportional(11.0), theme::FAINT);
                let group = ui.horizontal_top(|ui| {
                    ui.set_min_width(name.size().x + 6.0);
                    for item in items {
                        let response = ui.add_enabled_ui(item.blocked.is_none(), |ui| big_button(ui, item.icon, item.name, item.selected)).inner;
                        if response.on_hover_text(item.help).on_disabled_hover_text(item.blocked.as_deref().unwrap_or_default()).clicked() {
                            pressed = Some(item.id);
                        }
                    }
                }).response.rect;
                ui.painter().galley(pos2(group.center().x - 0.5 * name.size().x, group.top() + HEIGHT - 3.0 - name.size().y), name, theme::FAINT);
            }
        });
    });
    pressed
}

/// 深色列上的按鈕。
fn bar_style(ui: &mut Ui) {
    let v = ui.visuals_mut();
    v.override_text_color = Some(theme::BAR_TEXT);
    for (state, fill) in [(&mut v.widgets.inactive, Color32::TRANSPARENT), (&mut v.widgets.hovered, Color32::from_white_alpha(28)),
        (&mut v.widgets.active, theme::ACCENT), (&mut v.widgets.open, theme::ACCENT)] {
        state.weak_bg_fill = fill;
        state.bg_stroke = Stroke::NONE;
    }
}

/// 選單是白底，不能沿用深色列的字色。
fn menu_style(ui: &mut Ui) {
    ui.visuals_mut().override_text_color = None;
    ui.set_min_width(150.0);
}

/// 只有圖示的小按鈕。
fn quick(ui: &mut Ui, icon: Icon, name: &str, ready: bool) -> Response {
    ui.add_enabled_ui(ready, |ui| {
        let (rect, response) = ui.allocate_exact_size(vec2(28.0, 24.0), Sense::click());
        response.widget_info(|| WidgetInfo::labeled(Role::Button, ui.is_enabled(), name));
        let state = ui.style().interact(&response);
        ui.painter().rect_filled(rect, state.corner_radius, state.weak_bg_fill);
        icon.paint(ui.painter(), square(rect.center(), 18.0), theme::BAR_TEXT, Color32::from_rgb(120, 180, 250));
        response
    }).inner.on_hover_text(name)
}

fn tab_button(ui: &mut Ui, tab: Tab, selected: bool) -> Response {
    let text = ui.painter().layout_no_wrap(tab.name().into(), FontId::proportional(14.0), Color32::PLACEHOLDER);
    let (rect, response) = ui.allocate_exact_size(vec2(text.size().x + 30.0, 28.0), Sense::click());
    response.widget_info(|| WidgetInfo::selected(Role::Tab, ui.is_enabled(), selected, tab.name()));
    let lit = response.hovered() || response.has_focus();
    let (fill, ink) = if selected {
        (theme::RIBBON, theme::ACCENT)
    } else if lit {
        (Color32::from_white_alpha(28), Color32::WHITE)
    } else {
        (Color32::TRANSPARENT, theme::BAR_TEXT)
    };
    let round = egui::CornerRadius { nw: 6, ne: 6, sw: 0, se: 0 };
    ui.painter().rect_filled(rect, round, fill);
    ui.painter().galley(rect.center() - 0.5 * text.size(), text, ink);
    response
}

/// 圖示在上、名稱在下的按鈕。
fn big_button(ui: &mut Ui, icon: Icon, name: &str, selected: bool) -> Response {
    let text = ui.painter().layout_no_wrap(name.into(), FontId::proportional(12.5), Color32::PLACEHOLDER);
    let (rect, response) = ui.allocate_exact_size(vec2((text.size().x + 14.0).max(60.0), 62.0), Sense::click());
    let enabled = ui.is_enabled();
    response.widget_info(|| WidgetInfo::selected(Role::Button, enabled, selected, name));
    let lit = enabled && (response.hovered() || response.has_focus());
    let (fill, line) = if selected {
        (theme::ACCENT_SOFT, theme::ACCENT)
    } else if lit {
        (theme::HOVER, theme::LINE)
    } else {
        (Color32::TRANSPARENT, Color32::TRANSPARENT)
    };
    let inside = rect.shrink(1.0);
    ui.painter().rect(inside, 6.0, fill, Stroke::new(1.0, line), egui::StrokeKind::Inside);
    icon.paint(ui.painter(), square(pos2(rect.center().x, rect.top() + 24.0), 28.0), theme::INK, theme::ACCENT);
    ui.painter().galley(pos2(rect.center().x - 0.5 * text.size().x, rect.top() + 42.0), text, theme::INK);
    response
}

/// 檔案列與分頁的底色。
pub(super) fn bar_frame() -> Frame {
    Frame::new().fill(theme::BAR).inner_margin(Margin { left: 8, right: 8, top: 4, bottom: 0 })
}

pub(super) fn ribbon_frame() -> Frame {
    Frame::new().fill(theme::RIBBON).inner_margin(Margin { left: 8, right: 8, top: 4, bottom: 0 })
}

#[cfg(test)]
mod tests {
    use super::super::{Pick, tests::{beam, blocks, loaded, only, select, solved, TOP}};
    use super::*;
    use crate::testing::{click, panel, window};
    use egui_kittest::kittest::{NodeT, Queryable};

    fn all() -> impl Iterator<Item = Item> {
        Tab::ALL.into_iter().flat_map(|t| t.groups().iter().flat_map(|g| g.1.iter().copied()))
    }

    #[test]
    fn top_bar_has_files_and_samples() {
        let mut h = only(window().into_state(), |ui, a| a.top_bar(ui));
        assert!(h.get_by_label("存檔").accesskit_node().is_disabled(), "還沒有模型");
        click(&mut h, "範例");
        click(&mut h, "方樑");
        assert_eq!(h.state().name, "方樑");
        assert!(!h.get_by_label("存檔").accesskit_node().is_disabled());
        click(&mut h, "檔案");
        ["開啟…", "另存…"].iter().for_each(|t| { h.get_by_label(t); });
        assert!(h.get_by_label("匯出 Abaqus 輸入檔…").accesskit_node().is_disabled());
    }

    #[test]
    fn save_key_writes_the_file() {
        let path = std::env::temp_dir().join(format!("femcraft-ribbon-{}.femcraft", std::process::id()));
        let mut a = beam().into_state();
        a.path = Some(path.clone());
        let mut h = only(a, |ui, a| a.top_bar(ui));
        h.key_press_modifiers(Modifiers::COMMAND, Key::S);
        h.run();
        assert!(path.exists() && h.state().message.starts_with("已存到"));
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn samples_ask_before_replacing_changes() {
        let mut a = beam().into_state();
        a.study.nu = 0.1;
        let mut h = only(a, |ui, a| a.samples(ui));
        click(&mut h, "階梯軸");
        assert_eq!(h.state().name, "方樑", "要先問");
    }

    #[test]
    fn tabs_and_ribbon_show_one_category() {
        let mut h = only(solved().into_state(), |ui, a| { a.tabs(ui); ui.scope(|ui| a.ribbon(ui)); });
        for tab in Tab::ALL {
            h.get_by_role_and_label(Role::Tab, tab.name()).click();
            h.run();
            assert_eq!(h.state().tool.tab(), tab);
            for item in all() {
                let shown = h.query_by_role_and_label(Role::Button, item.name()).is_some();
                assert_eq!(shown, tab.groups().iter().any(|g| g.1.contains(&item)), "{} 在「{}」", item.name(), tab.name());
            }
        }
    }

    #[test]
    fn pressing_a_picking_tool_again_leaves_it() {
        let mut h = only(beam().into_state(), |ui, a| a.ribbon(ui));
        click(&mut h, "三點切割");
        assert!(h.state().pick == Pick::Vertex(Vec::new()) && h.state().message == "請在畫面上點三個頂點");
        click(&mut h, "三點切割");
        assert!(h.state().pick == Pick::Face && h.state().tool == Tool::CutPlane);
        click(&mut h, "沿線切體");
        assert!(h.state().tool == Tool::CutPlane, "還沒有線");
        let a = h.state_mut();
        a.press_tool(Tool::CutFace);
        a.press_tool(Tool::CutFace);
        assert!(a.tool == Tool::CutFace, "不是點選工具就留著");
    }

    #[test]
    fn open_tab_keeps_the_chosen_method() {
        let mut a = solved().into_state();
        a.open_tab(Tab::Solve);
        assert!(a.tool == Tool::Static && a.solved(), "只是看看，結果要留著");
        a.study.method = Method::Explicit;
        a.open_tab(Tab::Solve);
        assert!(a.tool == Tool::Explicit && a.solved());
        a.set_element(Element::S4R);
        a.open_tab(Tab::Solve);
        assert!(a.tool == Tool::Static && a.study.method == Method::Explicit, "殼不看這個設定，換回來還在");
        a.open_tab(Tab::Mesh);
        assert_eq!(a.tool, Tool::Size);
    }

    #[test]
    fn method_tool_follows_the_study() {
        let mut a = beam().into_state();
        assert_eq!(a.method_tool(), Tool::Static);
        a.study.method = Method::Explicit;
        assert_eq!(a.method_tool(), Tool::Explicit);
        a.study.element = Element::B31;
        assert_eq!(a.method_tool(), Tool::Static);
    }

    #[test]
    fn open_tool_shows_the_matching_view() {
        let mut a = solved().into_state();
        for (tool, view) in [(Tool::Fix, View::Geometry), (Tool::Size, View::Mesh), (Tool::Elastic, View::Mesh), (Tool::Contour, View::Result), (Tool::EdgeCount, View::Geometry)] {
            a.open_tool(tool);
            assert!(a.view == view, "{tool:?}");
        }
        assert!(a.pick == Pick::Edge(Vec::new()));
        a.open_tool(Tool::Explicit);
        assert!(a.study.method == Method::Explicit && !a.solved(), "換方法後舊結果作廢");
    }

    #[test]
    fn blocked_explains_why() {
        let empty = window().into_state();
        assert!(all().all(|i| empty.blocked(i).is_none() == (i == Item::Command(Command::Open) || matches!(i, Item::Tool(t) if t.builds()))));
        let why = |a: &App, i: Item| a.blocked(i).unwrap_or_default();
        let mut a = beam().into_state();
        for (item, text) in [
            (Item::Tool(Tool::SplitBody), "還沒有線"), (Item::Tool(Tool::Contact), "只有一個零件"), (Item::Tool(Tool::Velocity), "只用在動態"),
            (Item::Tool(Tool::Contour), "還沒有分析結果"), (Item::Tool(Tool::Curve), "塑性、大變形"), (Item::Command(Command::Undo), "還沒有可以復原"),
            (Item::Command(Command::Solve), "還沒切網格"), (Item::Command(Command::Stop), "現在沒有"), (Item::Command(Command::Export), "還沒切網格"),
        ] {
            assert!(why(&a, item).starts_with(text), "{item:?}：{}", why(&a, item));
        }
        a.study.element = Element::C3D10;
        assert_eq!(why(&a, Item::Tool(Tool::Plastic)), "C3D10 目前只能做線性靜力分析");
        a.study.method = Method::Explicit;
        assert!(a.blocked(Item::Tool(Tool::Move)).is_none(), "這種元素一定是靜力分析");
        a.study.element = Element::Solid(fem_core::ElementType::C3D8);
        assert!(why(&a, Item::Tool(Tool::Move)).starts_with("只用在靜力"));
        let a = solved().into_state();
        assert!([Item::Tool(Tool::Contour), Item::Tool(Tool::Compare), Item::Command(Command::Export), Item::Command(Command::Solve)].iter().all(|&i| a.blocked(i).is_none()));
        assert!(blocks(true).blocked(Item::Tool(Tool::Contact)).is_none());
    }

    #[test]
    fn unmeshable_depends_on_the_element() {
        let mut a = window().into_state();
        a.import("軸", crate::testing::SHAFT);
        assert!(a.unmeshable().unwrap().contains("改用四面體"));
        a.set_element(Element::C3D4);
        assert_eq!(a.unmeshable(), None);
        a.set_element(Element::B31);
        assert!(a.unmeshable().unwrap().contains("不能用樑"));
        a.set_element(Element::S4R);
        assert!(a.unmeshable().unwrap().contains("指定殼面"));
        a.study.shell.middle = true;
        a.find_shapes();
        assert!(a.unmeshable().unwrap().contains("抽中面"));
    }

    #[test]
    fn unsolvable_lists_the_next_missing_thing() {
        let mut a = loaded().into_state();
        assert_eq!(a.unsolvable(), None);
        a.study.nonlinear.plastic = true;
        a.study.nonlinear.table.clear();
        assert!(a.unsolvable().unwrap().contains("降伏應力表不合理"));
        a.study.conditions.pop();
        assert_eq!(a.unsolvable().unwrap(), "還沒設定載重");
        a.mesh_outdated();
        assert_eq!(a.unsolvable().unwrap(), "還沒切網格");
    }

    /// 開檔與匯出會跳出系統視窗，只測其他的。
    #[test]
    fn run_does_what_the_button_says() {
        let ctx = egui::Context::default();
        let mut a = loaded().into_state();
        a.run(Command::Aluminium, &ctx);
        assert_eq!((a.study.e, a.study.nu, a.study.dynamic.density), (70_000.0, 0.33, 2700.0));
        a.run(Command::Steel, &ctx);
        assert!(a.study.e == 210_000.0 && a.message.contains("結構鋼"));
        a.mesh_outdated();
        a.run(Command::Mesh, &ctx);
        assert!(a.mesh.is_some());
        a.study.nonlinear.large = true;
        a.run(Command::Solve, &ctx);
        assert!(a.busy() && a.blocked(Item::Command(Command::Stop)).is_none());
        a.run(Command::Stop, &ctx);
        assert!(!a.busy() && a.message == "已停止計算");
        a.cut(super::super::tests::x(30.0));
        a.run(Command::Undo, &ctx);
        assert_eq!(a.scene.parts.len(), 1);
    }

    #[test]
    fn set_material_forgets_old_results() {
        let mut a = solved().into_state();
        a.set_material(1.0, 0.2, 3.0, "測試");
        assert!(!a.solved() && a.study.e == 1.0);
    }

    #[test]
    fn styles_make_text_readable_on_their_background() {
        let mut h = panel([300.0, 100.0], |ui, colors: &mut Vec<Option<Color32>>| {
            colors.clear();
            bar_style(ui);
            colors.push(ui.visuals().override_text_color);
            menu_style(ui);
            colors.push(ui.visuals().override_text_color);
        }, Vec::new());
        h.run();
        assert_eq!(*h.state(), [Some(theme::BAR_TEXT), None]);
    }

    #[test]
    fn buttons_report_clicks_and_state() {
        let mut h = panel([400.0, 200.0], |ui, n: &mut [usize; 3]| {
            n[0] += usize::from(quick(ui, Icon::Save, "小", true).clicked());
            n[1] += usize::from(tab_button(ui, Tab::Mesh, true).clicked());
            n[2] += usize::from(ui.add_enabled_ui(false, |ui| big_button(ui, Icon::Mesh, "大", false)).inner.clicked());
        }, [0; 3]);
        h.run();
        ["小", "網格", "大"].iter().for_each(|t| click(&mut h, t));
        assert_eq!(*h.state(), [1, 1, 0], "停用的按鈕不能按");
        assert_eq!(h.get_by_label("網格").accesskit_node().toggled(), Some(egui::accesskit::Toggled::True));
        assert!(h.get_by_label("大").accesskit_node().is_disabled());
    }

    #[test]
    fn buttons_return_the_pressed_one() {
        let mut h = panel([400.0, 200.0], |ui, last: &mut Option<u8>| {
            let press = |id, name, blocked| Press { id, icon: Icon::Mesh, name, help: "說明", selected: false, blocked };
            *last = buttons(ui, &[("甲", vec![press(1, "一", None)]), ("乙", vec![press(2, "二", Some("不行".into()))])]).or(*last);
        }, None);
        h.run();
        click(&mut h, "二");
        assert_eq!(*h.state(), None);
        click(&mut h, "一");
        assert_eq!(*h.state(), Some(1));
    }

    #[test]
    fn first_model_tool_depends_on_the_model() {
        assert_eq!((window().into_state().first_model_tool(), beam().into_state().first_model_tool()), (Tool::Extrude, Tool::CutPlane));
    }

    #[test]
    fn frames_have_their_own_colors() {
        assert_eq!((bar_frame().fill, ribbon_frame().fill), (theme::BAR, theme::RIBBON));
    }

    #[test]
    fn conditions_need_selected_faces_not_a_free_tool() {
        let mut a = beam().into_state();
        select(&mut a, TOP);
        a.open_tool(Tool::Pressure);
        assert_eq!(a.scene.selection.len(), 1, "先選面再按工具也可以");
    }
}
