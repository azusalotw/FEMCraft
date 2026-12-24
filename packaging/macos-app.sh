#!/bin/sh
# 把 target/release/femcraft 包成 FEMCraft.app。用法：packaging/macos-app.sh 輸出目錄
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
version=$(sed -n 's/^version = "\(.*\)"/\1/p' "$root/Cargo.toml" | head -1)
app="$1/FEMCraft.app"
mkdir -p "$app/Contents/MacOS"
cp "$root/target/release/femcraft" "$app/Contents/MacOS/"
cat > "$app/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleName</key><string>FEMCraft</string>
<key>CFBundleExecutable</key><string>femcraft</string>
<key>CFBundleIdentifier</key><string>io.github.azusalotw.femcraft</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleShortVersionString</key><string>$version</string>
<key>CFBundleDevelopmentRegion</key><string>zh-Hant</string>
<key>NSHighResolutionCapable</key><true/>
</dict></plist>
PLIST
# 沒有付費的 Apple 開發者憑證，只做本機簽章。
codesign --force --sign - "$app"
