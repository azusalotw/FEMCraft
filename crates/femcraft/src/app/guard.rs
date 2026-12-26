//! 有還沒存的修改時，關閉視窗或換檔之前先問。

use super::App;
use crate::file::Project;
use eframe::egui::{Context, Id, Key, Modal, Modifiers, ViewportCommand};
use std::path::PathBuf;

/// 問完之後要做的事。
#[derive(Clone)]
pub(super) enum Next {
    Close,
    Open(PathBuf),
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

    /// 目前的內容不需要再存。
    pub(super) fn mark_saved(&mut self) {
        self.guard.saved = self.content();
    }

    /// 換成另一個模型。有修改時先問。
    pub(super) fn replace(&mut self, next: Next) {
        if self.content() == self.guard.saved {
            self.proceed(next, None);
        } else {
            self.guard.waiting = Some(next);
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
            Next::Open(path) => self.open(&path),
            Next::Sample(name, step) => self.import(name, step),
        }
    }

    /// 攔下關閉視窗，並顯示詢問。
    pub(super) fn guard_window(&mut self, ctx: &Context) {
        // macOS 內建選單的「結束」會直接終止程式，所以改由這裡處理 ⌘Q（見 main.rs）。
        if cfg!(target_os = "macos") && ctx.input_mut(|i| i.consume_key(Modifiers::COMMAND, Key::Q)) {
            ctx.send_viewport_cmd(ViewportCommand::Close);
        }
        if ctx.input(|i| i.viewport().close_requested()) && !self.guard.closing && self.content() != self.guard.saved {
            ctx.send_viewport_cmd(ViewportCommand::CancelClose);
            self.guard.waiting = Some(Next::Close);
        }
        let Some(next) = self.guard.waiting.clone() else { return };
        let (mut save, mut discard, mut cancel) = (false, false, ctx.input(|i| i.key_pressed(Key::Escape)));
        Modal::new(Id::unique("unsaved")).show(ctx, |ui| {
            ui.set_max_width(320.0);
            ui.heading(format!("「{}」有還沒存的修改", self.name));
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
            discard = self.content() == self.guard.saved;
        }
        if save || discard || cancel {
            self.guard.waiting = None;
        }
        if discard {
            self.proceed(next, Some(ctx));
        }
    }
}
