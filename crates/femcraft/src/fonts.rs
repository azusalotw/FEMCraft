//! egui 內建字型沒有中文，所以優先用作業系統的字型。瀏覽器讀不到系統字型，
//! 系統字型也可能缺字（微軟正黑體沒有 ⌘），所以最後再接上程式自己帶的一份。

use eframe::egui::{Context, FontData, FontDefinitions, FontFamily};
use std::sync::Arc;

/// 只含常用字和介面用到的字。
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

/// 系統的中文字型。
#[cfg(not(target_arch = "wasm32"))]
fn system() -> Option<FontData> {
    CANDIDATES.iter().find_map(|&(path, index)| {
        let mut data = FontData::from_owned(std::fs::read(path).ok()?);
        data.index = index;
        Some(data)
    })
}

#[cfg(target_arch = "wasm32")]
fn system() -> Option<FontData> {
    None
}

pub fn install(ctx: &Context) {
    set(ctx, system());
}

fn set(ctx: &Context, system: Option<FontData>) {
    let mut fonts = FontDefinitions::default();
    for (name, data) in [("system", system), ("embedded", Some(FontData::from_static(EMBEDDED)))] {
        let Some(data) = data else { continue };
        fonts.font_data.insert(name.into(), Arc::new(data));
        for family in [FontFamily::Proportional, FontFamily::Monospace] {
            fonts.families.entry(family).or_default().push(name.into());
        }
    }
    ctx.set_fonts(fonts);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 優先用系統的字型，自己帶的一定排在最後。
    #[test]
    fn install_puts_the_embedded_font_last() {
        let ctx = Context::default();
        install(&ctx);
        // 新字型從下一個畫面開始生效。
        ctx.run_ui(Default::default(), |_| {}).textures_delta.clear();
        ctx.fonts(|f| for family in [FontFamily::Proportional, FontFamily::Monospace] {
            let names = &f.definitions().families[&family];
            assert_eq!(names.last().unwrap(), "embedded");
            assert_eq!(names.contains(&"system".into()), system().is_some());
        });
    }

    #[test]
    fn system_uses_the_first_font_that_exists() {
        let expected = CANDIDATES.iter().find(|c| std::path::Path::new(c.0).exists()).map(|c| c.1);
        assert_eq!(system().map(|d| d.index), expected);
    }

    /// 沒有系統字型也要顯示得出所有的字。介面加了新的字，內建的字型就要重做（tools/web-font.py）。
    #[test]
    fn set_covers_every_character_in_the_source() {
        fn sources(dir: &std::path::Path, out: &mut String) {
            for entry in std::fs::read_dir(dir).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    sources(&path, out);
                } else if path.extension().is_some_and(|e| e == "rs") && !path.ends_with("main.rs") {
                    // main.rs 的字印在終端機，不用這個字型。
                    *out += &std::fs::read_to_string(&path).unwrap();
                }
            }
        }
        let mut text = String::new();
        sources(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(".."), &mut text);
        let ctx = Context::default();
        set(&ctx, None);
        ctx.run_ui(Default::default(), |_| {}).textures_delta.clear();
        // 註解不會顯示在畫面上。
        let mut missing: Vec<char> = text.lines().flat_map(|l| l.split("//").next()).flat_map(str::chars).filter(|&c| !c.is_ascii()).collect();
        missing.sort_unstable();
        missing.dedup();
        assert!(missing.len() > 500);
        ctx.fonts_mut(|f| missing.retain(|&c| !f.has_glyph(&eframe::egui::FontId::proportional(14.0), c)));
        assert!(missing.is_empty(), "內建的字型缺字：{missing:?}");
    }
}
