# 和 Abaqus 對照

這裡有 33 題，網格、材料、載重、拘束都已經寫在 `.inp` 裡，直接交給 Abaqus 算就好，不必開 CAE 設定。每題都不到 1000 個節點，免費的 Abaqus Learning Edition 也能算。

## 怎麼做

1. 把這個資料夾複製到裝有 Abaqus 的電腦，在資料夾裡開啟命令列。
2. 先跑靜力的 29 題。Windows 的命令提示字元可以貼這一行，一次跑完：

   ```bat
   for %f in (single_*.inp coarse_*.inp linear_*.inp cylinder_*.inp twist_*.inp hbeam_*.inp plastic_*.inp large_*.inp bending_*.inp contact_*.inp unload_*.inp springback_*.inp cantilever_*.inp portal_*.inp) do call abaqus job=%~nf interactive
   ```

   也可以逐題執行，把 `<題目>` 換成下表的名稱（不加 `.inp`）：

   ```sh
   abaqus job=<題目> interactive
   ```

3. 再跑四題動態分析。它們要用雙精度，算完還要轉檔：

   ```sh
   abaqus job=explicit_c3d8 double=both interactive
   abaqus job=explicit_c3d8r double=both interactive
   abaqus job=explicit_impact_c3d8 double=both interactive
   abaqus job=explicit_impact_c3d8r double=both interactive
   abaqus python odb_to_csv.py explicit_c3d8.odb explicit_c3d8r.odb explicit_impact_c3d8.odb explicit_impact_c3d8r.odb
   ```

4. 把下面的檔案傳回來，或放進 `results/`，檔名不要改：
   - 動態的四題：`.csv`
   - 其他 29 題：`.dat`
   - 有題目算不完時，再加上那一題的 `.msg` 和 `.sta`
5. 也請告訴我們 Abaqus 的版本。

時間不夠時，先跑最前面的三題 `single_`，它們最有用。

## 題目

| 題目 | 內容 | 用來確認 | 容許差 |
| --- | --- | --- | --- |
| `single_c3d8r` | 單一元素逐一給基本變形，反力就是剛度矩陣 | 沙漏剛度公式，以及歪斜元素 | 1% |
| `single_s4r` | 同上，6 個自由度 | 殼的沙漏、橫向剪切、繞法線轉角的剛度 | 1% |
| `single_c3d8` | 同上 | 全積分的 B-bar 算法 | 1% |
| `single_c3d10`、`single_c3d4`、`single_s3r` | 單一元素逐一移動一個節點，反力就是剛度矩陣 | 四面體與三角形殼的剛度 | 1% |
| `coarse_c3d8r` | 厚度方向只有兩個元素的懸臂樑 | 沙漏影響很大時的位移 | 1% |
| `linear_c3d10`、`linear_c3d4` | 四面體切的懸臂樑，壓力加合力 | 位移、反力、積分點應力 | 1% |
| `cantilever_b31` | 五種斷面各一根斜的懸臂樑，端點受力與力矩 | 斷面性質、剪力、內力的方向 | 2% |
| `portal_b31` | 門形架，方管柱加 I 形樑 | 不同斷面相接 | 2% |
| `linear_c3d8`、`linear_c3d8r` | 歪斜網格的懸臂樑，壓力加合力 | 位移、反力、積分點應力 | 1% |
| `cylinder_s4r` | 受壓圓柱的八分之一 | 薄殼彎曲 | 1% |
| `cylinder_s3r` | 同上，用三角形切 | 三角形殼的彎曲 | 3% |
| `twist_s4r` | 扭轉的板，網格在外表面 | 不是平面的元素、偏移、壓力方向 | 3% |
| `hbeam_s4r` | H 型鋼懸臂樑，端面受力 | 板互相垂直相接、翼板與腹板厚度不同 | 3% |
| `plastic_c3d8`、`plastic_c3d8r` | 厚壁圓筒由內往外降伏 | 塑性 | 3% |
| `large_c3d8`、`large_c3d8r` | 細長樑大變形，壓力跟著轉向 | 大變形 | 3% |
| `bending_c3d8`、`bending_c3d8r` | 樑受彎，降伏加大變形 | 塑性加大變形 | 5% |
| `unload_c3d8`、`unload_c3d8r` | 和 `plastic` 相同，再把壓力減到 0 | 卸載與殘留應力 | 3% |
| `springback_c3d8`、`springback_c3d8r` | 把樑的端面壓下 8 mm 再放手 | 指定位移、放手、永久變形 | 5% |
| `explicit_c3d8`、`explicit_c3d8r` | 懸臂樑動態受力 | 動態分析 | 5% |
| `contact_c3d8`、`contact_c3d8r` | 方塊放在底座上，網格對不上，往下壓又往旁邊推 | 接觸與摩擦 | 5% |
| `explicit_impact_c3d8`、`explicit_impact_c3d8r` | 方塊以 1 m/s 撞底座 | 碰撞 | 10% |

容許差是最大的差除以 Abaqus 那一組結果的最大絕對值。這是我們暫定的，看過第一批結果再調整。

## 比對

```sh
cargo run --release -p fem-abaqus -- compare   # 逐題列出最大差、均方根，以及差最多的位置
cargo test -p fem-abaqus                       # results/ 裡有的題目會自動檢查，還沒有的會略過
```

比對的是節點位移、反力，以及每個積分點的應力、塑性應變和樑的內力，不經過外插與平均。沒有列出的值，Abaqus 的 `.dat` 會省略（整列都是 0），比對時當作 0。

自己的模型也可以比：在軟體的「分析」頁按「匯出 .inp」，在 Abaqus 算完後到「結果」頁按「比對結果」選 `.dat` 或 `.csv`。

改了題目後，要重新執行 `cargo run -p fem-abaqus -- write`，舊的 Abaqus 結果也要重算。

## 還沒確認的事

`unload` 與 `springback` 各有兩個 step，時刻 1 到 2 是放開的過程。放手那一面在放開途中的反力，這裡列出還沒放掉的力，Abaqus 可能列成 0；如果只有這一項對不上，請以時刻 1 和 2 為準。

這裡沒有 Abaqus，`.inp` 與讀取程式是照公開手冊寫的，還沒有實際跑過。Abaqus 如果不接受檔案，或比對時讀不出結果，請把那一題的 `.dat` 傳回來，裡面有錯誤訊息。
