# FEMCraft

用 Rust 寫的開源有限元素分析軟體，操作流程參考 Abaqus：匯入幾何、切割、切網格、選元素、分析、看結果。主要在 macOS 上使用。

![把有孔平板切成四塊](docs/screenshot.png)

目前在階段 0，只有幾何的部分：

- 讀取 STEP 檔，長度單位換算成 mm
- 旋轉、平移、縮放，點選面
- 用平面切割實體，可以復原
- 計算各塊體積

還不能切網格，也還不能分析。

## 執行

需要 [Rust](https://rustup.rs) 1.95 以上。Mac 還要先執行 `xcode-select --install`。

```sh
cargo run --release -p femcraft
cargo run --release -p femcraft -- 零件.step   # 直接開檔
```

第一次編譯要十幾分鐘，因為包含整個幾何核心。沒有 STEP 檔時，可以從「範例」選單開始。

## 目錄

| 位置 | 內容 |
| --- | --- |
| `crates/fem-geom` | 幾何：讀 STEP、切割、找相鄰零件的共用面、點選。只有這裡使用 [SolidCraft](https://github.com/tangency-labs/solidcraft) 核心 |
| `crates/fem-core` | 有限元素核心：C3D8、C3D8R、線性靜力求解，已和理論解比對，還沒接到介面 |
| `crates/femcraft` | 桌面程式：egui 介面與 wgpu 3D 畫面 |
| `tools/occt-check` | 用 OpenCASCADE 產生測試零件與對照體積，平常不需要執行 |

## 測試

```sh
cargo test
```

幾何測試把切割後的體積和 OpenCASCADE 的結果比較，容許相對誤差 1e-6。介面測試會實際畫出視窗並模擬滑鼠操作，圖片存在 `target/tmp/ui/`。

## 後續階段

1. C3D8 與 C3D8R 實體元素、六面體網格、線性靜力分析、應力雲圖
2. S4R 殼元素
3. 非線性與 explicit 動力分析
