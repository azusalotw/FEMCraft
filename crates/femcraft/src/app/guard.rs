//! 有還沒存的修改時，關閉視窗或換檔之前先問。

use super::App;
use crate::{file::Project, files::Chosen};
use eframe::egui::{Context, Id, Key, Modal, Modifiers, ViewportCommand};

/// 問完之後要做的事。
#[derive(Clone)]
pub(super) enum Next {
    Close,
    Empty,
    Open(Chosen),
    Sample(&'static str, &'static str),
}

#[derive(Default)]
pub(super) struct Guard {
    /// 上次存檔或載入時的內容。
    saved: Vec<u8>,
    waiting: Option<Next>,
    /// 已經同意關閉，不再攔下。
    closing: bool,
}

impl App {
    fn content(&self) -> Vec<u8> {
        if self.scene.parts.is_empty() {
            return Vec::new();
        }
        serde_json::to_vec(&Project::capture(&self.scene, &self.study, &self.seeds)).unwrap_or_default()
    }

    /// 有還沒存的修改。
    pub(crate) fn unsaved(&self) -> bool {
        self.content() != self.guard.saved
            || self.draft.as_ref().is_some_and(|d| d.changed())
            || self.making.as_ref().is_some_and(|m| m.feature.kind != m.before)
    }

    /// 正在問要不要存檔。
    pub(super) fn asking(&self) -> bool {
        self.guard.waiting.is_some()
    }

    /// 目前的內容不需要再存。
    pub(super) fn mark_saved(&mut self) {
        self.guard.saved = self.content();
    }

    /// 換成另一個模型。有修改時先問。
    pub(super) fn replace(&mut self, next: Next) {
        if self.unsaved() {
            self.guard.waiting = Some(next);
        } else {
            self.proceed(next, None);
        }
    }

    fn proceed(&mut self, next: Next, ctx: Option<&Context>) {
        match next {
            Next::Close => {
                self.guard.closing = true;
                if let Some(ctx) = ctx {
                    ctx.send_viewport_cmd(ViewportCommand::Close);
                }
            }
            Next::Empty => self.start_empty(),
            Next::Open(file) => self.open_file(&file),
            Next::Sample(name, step) => self.import(name, step),
        }
    }

    /// 攔下關閉視窗，並顯示詢問。
    pub(super) fn guard_window(&mut self, ctx: &Context) {
        // macOS 內建選單的「結束」會直接終止程式，所以改由這裡處理 ⌘Q（見 main.rs）。
        if cfg!(target_os = "macos") && ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::Q)) {
            ctx.send_viewport_cmd(ViewportCommand::Close);
        }
        if ctx.input(|i| i.viewport().close_requested()) && !self.guard.closing && self.unsaved() {
            ctx.send_viewport_cmd(ViewportCommand::CancelClose);
            self.guard.waiting = Some(Next::Close);
        }
        let Some(next) = self.guard.waiting.clone() else { return };
        let (mut save, mut discard, mut cancel) = (false, false, ctx.input(|i| i.key_pressed(Key::Escape)));
        Modal::new(Id::unique("unsaved")).show(ctx, |ui| {
            ui.set_max_width(320.0);
            ui.heading(format!("「{}」有還沒存的修改", if self.name.is_empty() { "新零件" } else { &self.name }));
            ui.label("不存檔的話，這些修改會不見。");
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                save = ui.button("先存檔").clicked();
                discard = ui.button("不存檔").clicked();
                cancel |= ui.button("取消").clicked();
            });
        });
        if save {
            self.save_somewhere();
            // 取消選檔或存檔失敗時留在原地，不能把修改丟掉。
            discard = !self.unsaved();
        }
        if save || discard || cancel {
            self.guard.waiting = None;
        }
        if discard {
            self.proceed(next, Some(ctx));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{scene::Cut, testing::{BEAM, SHAFT, click, window}};
    use eframe::egui::{ViewportEvent, ViewportId};
    use egui_kittest::{Harness, kittest::Queryable};

    const CUT: Cut = Cut::Plane { origin: [30.0, 0.0, 0.0], normal: [1.0, 0.0, 0.0] };

    /// 載入方樑並切一刀，還沒存檔。
    fn edited() -> Harness<'static, App> {
        let mut h = window();
        h.state_mut().import("方樑", BEAM);
        h.state_mut().cut(CUT);
        h.run();
        h
    }

    #[test]
    fn content_is_empty_without_a_model() {
        let mut h = window();
        let a = h.state_mut();
        a.study.e = 1.0;
        assert!(a.content().is_empty());
        a.import("方樑", BEAM);
        assert!(Project::read(&a.content()).is_ok());
    }

    #[test]
    fn unsaved_until_mark_saved() {
        let mut h = edited();
        assert!(h.state().unsaved());
        h.state_mut().mark_saved();
        assert!(!h.state().unsaved());
        h.state_mut().study.nu = 0.1;
        assert!(h.state().unsaved(), "設定改了也要存");
    }

    #[test]
    fn replace_asks_only_with_changes() {
        let mut h = edited();
        let a = h.state_mut();
        a.replace(Next::Sample("階梯軸", SHAFT));
        assert!(a.asking() && a.name == "方樑");
        a.guard.waiting = None;
        a.mark_saved();
        a.replace(Next::Sample("階梯軸", SHAFT));
        assert!(!a.asking() && a.name == "階梯軸");
    }

    #[test]
    fn proceed_does_what_was_asked() {
        let mut h = window();
        let a = h.state_mut();
        a.proceed(Next::Sample("方樑", BEAM), None);
        assert_eq!(a.scene.parts.len(), 1);
        a.proceed(Next::Empty, None);
        assert!(a.scene.parts.is_empty());
        a.import("方樑", BEAM);
        a.proceed(Next::Open(std::path::Path::new("沒有這個檔案.step").into()), None);
        assert!(a.message.starts_with("無法開啟"));
        a.proceed(Next::Close, None);
        assert!(a.guard.closing);
    }

    #[test]
    fn guard_window_offers_save_discard_and_cancel() {
        let path = std::env::temp_dir().join(format!("femcraft-guard-{}.femcraft", std::process::id()));
        for (button, name, saved) in [("取消", "方樑", false), ("不存檔", "階梯軸", false), ("先存檔", "階梯軸", true)] {
            let mut h = edited();
            h.state_mut().path = Some(path.clone());
            h.state_mut().replace(Next::Sample("階梯軸", SHAFT));
            h.run();
            h.get_by_label("「方樑」有還沒存的修改");
            click(&mut h, button);
            assert_eq!((h.state().name.as_str(), path.exists()), (name, saved), "{button}");
            assert!(h.state().guard.waiting.is_none());
        }
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn guard_window_stops_closing_with_changes() {
        let mut h = edited();
        h.input_mut().viewports.entry(ViewportId::ROOT).or_default().events.push(ViewportEvent::Close);
        h.step();
        assert!(h.output().viewport_output[&ViewportId::ROOT].commands.contains(&ViewportCommand::CancelClose));
        assert!(matches!(h.state().guard.waiting, Some(Next::Close)));
    }
}
