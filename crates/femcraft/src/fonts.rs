//! egui 內建字型沒有中文，改用作業系統的字型。

use eframe::egui::{Context, FontData, FontDefinitions, FontFamily};
use std::sync::Arc;

/// (檔案, 字型集裡的第幾個)，用第一個存在的。
const CANDIDATES: &[(&str, u32)] = &[
    // macOS：黑體-繁、冬青黑體、Arial Unicode。蘋方在新版 macOS 不是一般檔案，不能靠它。
    ("/System/Library/Fonts/STHeiti Medium.ttc", 0),
    ("/System/Library/Fonts/Hiragino Sans GB.ttc", 0),
    ("/System/Library/Fonts/Supplemental/Arial Unicode.ttf", 0),
    ("/Library/Fonts/Arial Unicode.ttf", 0),
    // Linux 的 Noto 字型集，第 3 個是繁體中文。
    ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 3),
    ("C:\\Windows\\Fonts\\msjh.ttc", 0),
];

pub fn install(ctx: &Context) {
    let Some((bytes, index)) = CANDIDATES.iter().find_map(|&(p, i)| std::fs::read(p).ok().map(|b| (b, i))) else {
        eprintln!("找不到中文字型，介面文字可能顯示成方框");
        return;
    };
    let mut fonts = FontDefinitions::default();
    let mut data = FontData::from_owned(bytes);
    data.index = index;
    fonts.font_data.insert("cjk".into(), Arc::new(data));
    for family in [FontFamily::Proportional, FontFamily::Monospace] {
        fonts.families.entry(family).or_default().push("cjk".into());
    }
    ctx.set_fonts(fonts);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 有字型的電腦上中文要顯示得出來；沒有時只是少了字，不能當掉。
    #[test]
    fn install_adds_a_chinese_font_when_there_is_one() {
        let ctx = Context::default();
        install(&ctx);
        // 新字型從下一個畫面開始生效。
        ctx.run_ui(Default::default(), |_| {}).textures_delta.clear();
        let found = CANDIDATES.iter().any(|c| std::path::Path::new(c.0).exists());
        ctx.fonts(|f| {
            assert_eq!(f.definitions().font_data.contains_key("cjk"), found);
            for family in [FontFamily::Proportional, FontFamily::Monospace] {
                assert_eq!(f.definitions().families[&family].last().is_some_and(|n| n == "cjk"), found);
            }
        });
    }
}
