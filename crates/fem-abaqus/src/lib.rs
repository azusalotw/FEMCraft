//! 和 Abaqus 比對結果。
//!
//! 1. `inp`：把模型寫成 Abaqus 輸入檔，網格、材料、載重、拘束和元素設定都相同。
//! 2. `read`：讀 Abaqus 算完的結果（`.dat`，或用 `odb_to_csv.py` 轉出的 `.csv`）。
//! 3. `compare`：在同一個節點、同一個積分點比較，不經過外插與平均。
//! 4. `cases`：一組比對題目。
//!
//! 只依據公開文件的檔案格式。節點與元素編號是這裡的編號加一。

pub mod cases;
mod compare;
mod frame;
mod inp;
mod read;

pub use compare::{Difference, Report, compare};
pub use frame::Frame;
pub use inp::{Step, beam, shell, solid};
pub use read::{Error, content, csv, dat, file};
