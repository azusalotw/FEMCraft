#!/bin/sh
# 產生網頁版：一個資料夾的靜態檔案，放到任何網站空間都能用。用法：packaging/web.sh 輸出目錄
# 需要 rustup target add wasm32-unknown-unknown，以及和 Cargo.lock 同版的 wasm-bindgen。
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
wanted=$(sed -n '/^name = "wasm-bindgen"$/{n;s/version = "\(.*\)"/\1/p;}' "$root/Cargo.lock")
if [ "$(wasm-bindgen --version 2>/dev/null)" != "wasm-bindgen $wanted" ]; then
    echo "請先執行：cargo install wasm-bindgen-cli --locked --version $wanted" >&2
    exit 1
fi
mkdir -p "$1"
out=$(cd "$1" && pwd)
cd "$root"
cargo build --locked --profile web --target wasm32-unknown-unknown -p femcraft
wasm-bindgen --target web --no-typescript --remove-name-section --remove-producers-section \
    --out-dir "$out" target/wasm32-unknown-unknown/web/femcraft.wasm
cp web/index.html web/main.js web/worker.js crates/femcraft/assets/NotoSansTC-OFL.txt "$out/"
gzip -9nc "$out/femcraft_bg.wasm" > "$out/femcraft.bin"
rm "$out/femcraft_bg.wasm"
wc -c < "$out/femcraft.bin" | tr -d ' ' > "$out/size.json"
ls -l "$out"
