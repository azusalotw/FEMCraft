//! 動態（explicit）分析的介面：選方法、填設定、說明結果、播放不同時刻。

use crate::contour::State;
use eframe::egui::{self, Button, ComboBox, DragValue, Slider, Ui};
use fem_core::{Amplitude, Explicit, History};
use serde::{Deserialize, Serialize};
use std::time::Duration;

/// 除了開始的時刻以外，記錄幾個時刻供播放。
const FRAMES: usize = 60;
/// 播放一次要幾秒。
const PLAY_SECONDS: f64 = 4.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Method {
    /// 靜力分析，用 implicit 求解器。
    #[default]
    Static,
    Explicit,
}

/// 使用者填的單位，換算後才交給求解器。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Dynamic {
    /// kg/m³
    pub density: f64,
    /// ms
    pub duration: f64,
    /// 慢慢加力，而不是瞬間加上。
    pub gradual: bool,
}

impl Default for Dynamic {
    fn default() -> Self {
        // 一般結構鋼。
        Self { density: 7850.0, duration: 5.0, gradual: false }
    }
}

impl Dynamic {
    /// 換成 mm、N、MPa、秒對應的單位：1 kg/m³ = 1e-12 公噸/mm³。
    pub fn settings(&self) -> Explicit {
        Explicit {
            density: self.density * 1e-12,
            duration: self.duration * 1e-3,
            amplitude: if self.gradual { Amplitude::Smooth } else { Amplitude::Instant },
            frames: FRAMES,
        }
    }

    /// 結果有哪些地方要提醒使用者。`diagonal` 是模型的大小。
    pub fn warnings(&self, h: &History, largest: f64, diagonal: f64) -> String {
        let mut out = String::new();
        let peak = |f: fn(&fem_core::Energy) -> f64| h.frames.iter().map(|x| f(&x.energy)).fold(0.0, f64::max);
        let hourglass = peak(|e| e.hourglass) / peak(|e| e.strain);
        if hourglass > 0.05 {
            out += &format!("。注意：沙漏能量佔 {:.0}%，網格太粗，請縮小元素", 100.0 * hourglass);
        }
        if largest > 0.1 * diagonal {
            out += "。注意：位移很大，但本程式只適用小變形，請檢查固定、載重與單位";
        }
        if let Some(e) = h.frames.last().map(|f| f.energy)
            && self.gradual && e.kinetic > 0.05 * e.strain
        {
            out += "。注意：力加完時零件還在晃動，想得到靜止的結果請加長分析時間";
        }
        out
    }
}

/// 方法與動態設定。有改動時回傳 `true`。
pub fn settings(ui: &mut Ui, method: &mut Method, d: &mut Dynamic) -> bool {
    let before = (*method, *d);
    ui.horizontal(|ui| {
        ui.selectable_value(method, Method::Static, "靜力（implicit）").on_hover_text(
            "找出受力平衡、完全靜止時的樣子。要解一次很大的聯立方程式，不需要密度和時間。\n適合：慢慢壓、掛重物、長期受力。");
        ui.selectable_value(method, Method::Explicit, "動態（explicit）").on_hover_text(
            "把時間切成很多小步，一步一步算出零件怎麼動。每一步很快，但步數常常上萬。\n適合：敲擊、突然受力、振動。");
    });
    ui.weak(match method {
        Method::Static => "算受力後靜止下來的樣子",
        Method::Explicit => "算受力後每一刻怎麼動",
    });
    if *method == Method::Explicit {
        ui.horizontal(|ui| {
            let label = ui.label("密度").id;
            ui.add(DragValue::new(&mut d.density).speed(10.0).range(1e-3..=1e6).suffix(" kg/m³")).labelled_by(label)
                .on_hover_text("越重動得越慢。鋼 7850、鋁 2700");
        });
        ui.horizontal(|ui| {
            let label = ui.label("分析時間").id;
            ui.add(DragValue::new(&mut d.duration).speed(0.05).range(1e-6..=1e6).max_decimals(6).suffix(" ms")).labelled_by(label)
                .on_hover_text("從開始受力算起，要看多久。1 ms 是千分之一秒。\n時間越長、元素越小，步數越多，算得越久。\n不確定時先算短一點，看到振動不完整再加長。");
        });
        ComboBox::from_label("加力方式").selected_text(amplitude(d.gradual)).show_ui(ui, |ui| {
            for gradual in [false, true] {
                ui.selectable_value(&mut d.gradual, gradual, amplitude(gradual));
            }
        }).response.on_hover_text("瞬間加上：零件會來回振動，最大位移約是靜力的兩倍。\n慢慢加上：在整段分析時間內加到全部，時間夠長時結果接近靜力。");
    }
    before != (*method, *d)
}

fn amplitude(gradual: bool) -> &'static str {
    if gradual { "慢慢加上" } else { "瞬間加上" }
}

/// 計算中顯示的文字。
pub fn progress(done: f64, left: Duration) -> String {
    let seconds = left.as_secs();
    let left = match seconds {
        _ if done < 0.01 => return format!("計算中… {:.0}%", 100.0 * done),
        0..60 => format!("{} 秒", seconds + 1),
        60..3600 => format!("{} 分鐘", seconds / 60 + 1),
        _ => format!("{:.1} 小時", seconds as f64 / 3600.0),
    };
    format!("計算中… {:.0}%，大約還要 {left}", 100.0 * done)
}

/// 播放動態結果的時間列。
#[derive(Default)]
pub struct Player {
    /// 正在播放時，已經播到第幾秒。
    playing: Option<f64>,
}

impl Player {
    /// 換到另一個時刻時回傳 `true`，`shown` 是目前顯示的時刻。
    pub fn show(&mut self, ui: &mut Ui, states: &[State], shown: &mut usize) -> bool {
        let before = *shown;
        let last = states.len() - 1;
        if let Some(at) = &mut self.playing {
            *at = (*at + f64::from(ui.input(|i| i.stable_dt))) % PLAY_SECONDS;
            *shown = ((*at / PLAY_SECONDS * states.len() as f64) as usize).min(last);
            ui.ctx().request_repaint();
        }
        ui.horizontal(|ui| {
            if ui.button(if self.playing.is_some() { "暫停" } else { "播放" }).clicked() {
                self.playing = match self.playing {
                    Some(_) => None,
                    // 已經在最後時從頭播。
                    None if *shown == last => Some(0.0),
                    None => Some(*shown as f64 / states.len() as f64 * PLAY_SECONDS),
                };
            }
            if ui.add_enabled(*shown > 0, Button::new("上一刻")).clicked() {
                *shown -= 1;
                self.playing = None;
            }
            if ui.add_enabled(*shown < last, Button::new("下一刻")).clicked() {
                *shown += 1;
                self.playing = None;
            }
            ui.label(format!("t = {:.4} ms", 1e3 * states[*shown].time));
            ui.spacing_mut().slider_width = (ui.available_width() - 8.0).max(50.0);
            let slider = ui.add(Slider::new(shown, 0..=last).show_value(false));
            slider.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Slider, true, "時刻"));
            if slider.changed() {
                self.playing = None;
            }
        });
        *shown != before
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn units_are_converted_for_the_solver() {
        let s = Dynamic { density: 7850.0, duration: 2.0, gradual: true }.settings();
        assert!((s.density / 7.85e-9 - 1.0).abs() < 1e-12);
        assert!((s.duration / 2e-3 - 1.0).abs() < 1e-12);
        assert_eq!(s.amplitude, Amplitude::Smooth);
        // 鋼的縱波波速約 5.9 km/s，單位是 mm/s。
        let speed = fem_core::Elastic::new(210_000.0, 0.3).unwrap().wave_speed(s.density);
        assert!((5.8e6..6.1e6).contains(&speed), "{speed}");
    }
}
