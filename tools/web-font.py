#!/usr/bin/env python3
"""產生程式內建的中文字型：Noto Sans TC 只留常用字和程式裡用到的字。

瀏覽器讀不到作業系統的字型，系統字型也可能缺字，所以要自己帶。完整字型有 12 MB，太大。
介面加了新的字之後要重跑：fonts.rs 的測試會指出缺字。

用法：pip install fonttools，再執行
    python3 tools/web-font.py 'NotoSansTC[wght].ttf'
原始字型：https://github.com/google/fonts/tree/main/ofl/notosanstc
"""
import pathlib
import sys

from fontTools import subset
from fontTools.ttLib import TTFont
from fontTools.varLib import instancer

ROOT = pathlib.Path(__file__).resolve().parent.parent


def common():
    """Big5 的符號與常用字（5401 個）。"""
    trail = [*range(0x40, 0x7F), *range(0xA1, 0xFF)]
    codes = (bytes([a, b]) for a in range(0xA1, 0xC7) for b in trail)
    return {c for code in codes for c in code.decode("big5", "ignore")}


def used():
    """原始碼裡出現的字。"""
    return {c for f in ROOT.glob("crates/*/src/**/*.rs") for c in f.read_text("utf-8")}


def main(source):
    font = instancer.instantiateVariableFont(TTFont(source), {"wght": 400})
    options = subset.Options(hinting=False, layout_features=[], name_IDs=[0, 1, 2, 13, 14], notdef_outline=True)
    chosen = subset.Subsetter(options)
    chosen.populate(unicodes={ord(c) for c in common() | used() if c.isprintable() or c == "\u3000"} | set(range(0x20, 0x7F)))
    chosen.subset(font)
    font.save(ROOT / "crates/femcraft/assets/NotoSansTC-subset.ttf")


if __name__ == "__main__":
    main(sys.argv[1])
