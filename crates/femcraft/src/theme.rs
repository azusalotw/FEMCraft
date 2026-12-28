//! 介面的顏色、字級與間距。

use eframe::egui::{Color32, Context, CornerRadius, FontFamily, FontId, Stroke, TextStyle, Visuals, vec2};

/// 最上面一列。
pub const BAR: Color32 = Color32::from_rgb(28, 40, 56);
pub const BAR_TEXT: Color32 = Color32::from_rgb(214, 222, 232);
/// 工具列與面板的標題。
pub const RIBBON: Color32 = Color32::from_rgb(252, 253, 254);
pub const PANEL: Color32 = Color32::from_rgb(244, 246, 249);
pub const LINE: Color32 = Color32::from_rgb(214, 220, 228);
pub const INK: Color32 = Color32::from_rgb(36, 45, 57);
/// 次要的文字。在 `PANEL` 上的對比要超過 4.5。
pub const FAINT: Color32 = Color32::from_rgb(92, 103, 118);
pub const ACCENT: Color32 = Color32::from_rgb(24, 98, 188);
pub const ACCENT_SOFT: Color32 = Color32::from_rgb(218, 232, 249);
pub const HOVER: Color32 = Color32::from_rgb(234, 239, 246);
pub const GOOD: Color32 = Color32::from_rgb(28, 128, 76);
pub const WARN: Color32 = Color32::from_rgb(176, 72, 16);

pub fn install(ctx: &Context) {
    ctx.all_styles_mut(|style| {
        for (text, size) in [(TextStyle::Small, 11.0), (TextStyle::Body, 13.0), (TextStyle::Button, 13.0), (TextStyle::Heading, 15.0)] {
            style.text_styles.insert(text, FontId::new(size, FontFamily::Proportional));
        }
        style.spacing.item_spacing = vec2(6.0, 6.0);
        style.spacing.button_padding = vec2(8.0, 3.0);
        style.spacing.interact_size.y = 22.0;
        style.visuals = visuals();
    });
}

fn visuals() -> Visuals {
    let mut v = Visuals::light();
    v.panel_fill = PANEL;
    v.window_fill = Color32::WHITE;
    v.window_stroke = Stroke::new(1.0, LINE);
    v.weak_text_color = Some(FAINT);
    v.selection.bg_fill = ACCENT_SOFT;
    v.selection.stroke = Stroke::new(1.0, ACCENT);
    v.hyperlink_color = ACCENT;
    let w = &mut v.widgets;
    for (state, fill, line) in [
        (&mut w.noninteractive, PANEL, LINE),
        (&mut w.inactive, Color32::WHITE, Color32::from_rgb(190, 199, 210)),
        (&mut w.hovered, HOVER, ACCENT),
        (&mut w.active, ACCENT_SOFT, ACCENT),
        (&mut w.open, ACCENT_SOFT, ACCENT),
    ] {
        state.weak_bg_fill = fill;
        state.bg_fill = fill;
        state.bg_stroke = Stroke::new(1.0, line);
        state.fg_stroke = Stroke::new(1.0, INK);
        state.corner_radius = CornerRadius::same(5);
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    /// WCAG 的對比。
    fn contrast(a: Color32, b: Color32) -> f32 {
        let light = |c: Color32| {
            let [r, g, b] = [c.r(), c.g(), c.b()].map(|v| {
                let v = f32::from(v) / 255.0;
                if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) }
            });
            0.2126 * r + 0.7152 * g + 0.0722 * b
        };
        let (a, b) = (light(a) + 0.05, light(b) + 0.05);
        a.max(b) / a.min(b)
    }

    #[test]
    fn visuals_are_readable() {
        let v = visuals();
        for (text, back) in [
            (INK, PANEL), (INK, ACCENT_SOFT), (FAINT, PANEL), (FAINT, RIBBON), (ACCENT, ACCENT_SOFT), (WARN, PANEL), (BAR_TEXT, BAR),
            (v.widgets.inactive.fg_stroke.color, v.widgets.inactive.weak_bg_fill),
        ] {
            assert!(contrast(text, back) > 4.5, "{text:?} 在 {back:?} 上看不清楚：{}", contrast(text, back));
        }
        assert!(contrast(GOOD, PANEL) > 3.0);
    }

    #[test]
    fn install_changes_both_themes() {
        let ctx = Context::default();
        install(&ctx);
        for theme in [eframe::egui::Theme::Light, eframe::egui::Theme::Dark] {
            let style = ctx.style_of(theme);
            assert_eq!((style.visuals.panel_fill, style.text_styles[&TextStyle::Heading].size), (PANEL, 15.0));
        }
    }
}
