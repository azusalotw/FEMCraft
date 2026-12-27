//! egui 內建字型沒有中文，改用作業系統的字型。瀏覽器讀不到系統字型，所以網頁版自己帶一份。

use eframe::egui::{Context, FontData, FontDefinitions, FontFamily};
use std::sync::Arc;

#[cfg(any(target_arch = "wasm32", test))]
const EMBEDDED: &[u8] = include_bytes!("../assets/NotoSansTC-subset.ttf");

/// (檔案, 字型集裡的第幾個)，用第一個存在的。
#[cfg(not(target_arch = "wasm32"))]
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

#[cfg(not(target_arch = "wasm32"))]
fn chinese() -> Option<FontData> {
    CANDIDATES.iter().find_map(|&(path, index)| {
        let mut data = FontData::from_owned(std::fs::read(path).ok()?);
        data.index = index;
        Some(data)
    })
}

#[cfg(target_arch = "wasm32")]
fn chinese() -> Option<FontData> {
    Some(FontData::from_static(EMBEDDED))
}

pub fn install(ctx: &Context) {
    match chinese() {
        Some(data) => set(ctx, data),
        None => eprintln!("找不到中文字型，介面文字可能顯示成方框"),
    }
}

fn set(ctx: &Context, data: FontData) {
    let mut fonts = FontDefinitions::default();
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

    #[test]
    fn chinese_uses_the_first_font_that_exists() {
        let expected = CANDIDATES.iter().find(|c| std::path::Path::new(c.0).exists()).map(|c| c.1);
        assert_eq!(chinese().map(|d| d.index), expected);
    }

    /// 介面加了新的字，網頁版的字型就要重做（tools/web-font.py）。
    #[test]
    fn set_covers_every_character_in_the_source() {
        fn sources(dir: &std::path::Path, out: &mut String) {
            for entry in std::fs::read_dir(dir).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    sources(&path, out);
                } else if path.extension().is_some_and(|e| e == "rs") {
                    *out += &std::fs::read_to_string(&path).unwrap();
                }
            }
        }
        let mut text = String::new();
        sources(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(".."), &mut text);
        let ctx = Context::default();
        set(&ctx, FontData::from_static(EMBEDDED));
        ctx.run_ui(Default::default(), |_| {}).textures_delta.clear();
        // 從中文標點開始；英文與符號由 egui 內建的字型顯示。
        let mut missing: Vec<char> = text.chars().filter(|&c| c >= '\u{2e80}').collect();
        missing.sort_unstable();
        missing.dedup();
        assert!(missing.len() > 500);
        ctx.fonts_mut(|f| missing.retain(|&c| !f.has_glyph(&eframe::egui::FontId::proportional(14.0), c)));
        assert!(missing.is_empty(), "網頁版的字型缺字：{missing:?}");
    }
}
