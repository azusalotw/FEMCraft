# FEMCraft

用 Rust 寫的開源有限元素分析軟體，操作流程參考 Abaqus：匯入幾何、切割、切網格、選元素、分析、看結果。主要在 macOS 上使用。

![有孔平板受壓的 Mises 應力](docs/screenshot.png)

## 現在能做什麼

單位固定用 mm、N、MPa。

1. **匯入與切割**：讀 STEP 檔；用平行座標軸的平面、三個頂點，或選取的面（平面、圓柱面、圓錐面會自動延伸）切割，可以復原。
2. **網格**：六面體網格，相鄰的塊共用節點。可以切的形狀是變形的長方體，以及端面為三、五、六邊形的柱體（例如切成四等分的圓軸）。其他形狀會標示原因，要再切割。可以指定整體元素大小，也可以選邊指定份數。
3. **元素**：C3D8（B-bar）與 C3D8R（一點積分加沙漏控制）。
4. **條件**：在選取的面上設定固定、壓力或合力。切割與復原時，條件會跟著面走。
5. **分析與結果**：等向性線彈性、小變形的靜力分析；顯示應力與位移雲圖、放大變形。
6. **存檔**：專案存成 `.femcraft`（JSON），內含原始 STEP、切割步驟與設定。網格與結果不存，開檔後重切重算即可。

還不支援：殼元素、非線性、接觸、動力分析。

### 和 Abaqus 不同的地方

- C3D8R 的沙漏剛度係數是自己選的，結果不會和 Abaqus 完全相同。
- C3D8R 的應力只在元素中心計算，節點值是相鄰元素的平均，沒有外插到表面，所以表面的應力峰值會偏低。要看表面應力時，請用 C3D8 或把網格切細。

## 執行

需要 [Rust](https://rustup.rs) 1.95 以上。Mac 還要先執行 `xcode-select --install`。

```sh
cargo run --release -p femcraft
cargo run --release -p femcraft -- 零件.step   # 直接開檔，也可以是 .femcraft
```

第一次編譯要十幾分鐘，因為包含整個幾何核心。沒有 STEP 檔時，可以從「範例」選單開始。

## 目錄

| 位置 | 內容 |
| --- | --- |
| `crates/fem-geom` | 幾何：讀 STEP、切割、找相鄰零件的共用面、點選。只有這裡使用 [SolidCraft](https://github.com/tangency-labs/solidcraft) 核心 |
| `crates/fem-core` | 有限元素核心：C3D8、C3D8R、線性靜力求解，已和理論解比對 |
| `crates/fem-mesh` | 六面體網格，以及幾何面和元素面的對應 |
| `crates/femcraft` | 桌面程式：egui 介面與 wgpu 3D 畫面 |
| `tools/occt-check` | 用 OpenCASCADE 產生測試零件與對照體積，平常不需要執行 |

## 測試

```sh
cargo test
```

幾何測試把切割後的體積和 OpenCASCADE 的結果比較，容許相對誤差 1e-6。介面測試會實際畫出視窗並模擬滑鼠操作，圖片存在 `target/tmp/ui/`。

## 後續階段

1. S4R 殼元素
2. explicit 動力分析
3. 非線性分析

## 授權

可任選 [MIT](LICENSE-MIT) 或 [Apache-2.0](LICENSE-APACHE)。除非另外聲明，提交到本專案的貢獻也以同樣的雙授權提供。
