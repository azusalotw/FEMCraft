//! 有限元素核心。不碰幾何核心也不碰介面，可以單獨測試。
//!
//! 單位由使用者自行一致；本專案其他部分用 mm、N、MPa（與 Abaqus 常見用法相同），
//! 動態分析的時間用秒時，密度必須是 公噸/mm³（鋼是 7.85e-9）。
//! 應力與應變分量的順序和 Abaqus 相同：11、22、33、12、13、23，剪應變用工程剪應變。

mod explicit;
mod finite;
pub mod hex8;
pub mod shell4;
mod material;
mod mesh;
mod nonlinear;
mod plastic;
mod shell;
mod solve;
mod symmetric;
mod system;

pub use explicit::{Amplitude, Energy, Explicit, Frame, History, Progress};
pub use hex8::ElementType;
pub use material::Elastic;
pub use mesh::{HEX_FACES, Mesh};
pub use nonlinear::{Balance, End, Increment, Nonlinear, Path, Trial};
pub use plastic::Hardening;
pub use shell::{QuadMesh, Section, ShellLoad, ShellModel, ShellSolution};
pub use solve::{Load, Model, Solution, mises};

use serde::{Deserialize, Serialize};

pub type P3 = [f64; 3];
/// 11、22、33、12、13、23。
pub type Voigt = [f64; 6];

#[derive(Debug, thiserror::Error, PartialEq, Serialize, Deserialize)]
pub enum Error {
    #[error("材料參數不合理：需要 E > 0 且 -1 < ν < 0.5，得到 E = {e}、ν = {nu}")]
    Material { e: f64, nu: f64 },
    #[error("第 {0} 個元素形狀太扭曲，或節點順序相反（Jacobian 不為正）")]
    Distorted(usize),
    #[error("殼的厚度必須大於 0")]
    Thickness,
    #[error("節點編號 {0} 不存在")]
    NoNode(usize),
    #[error("方程式無法求解：模型的拘束可能不足，還能自由移動或轉動")]
    Singular,
    #[error("動態分析的密度和分析時間都必須大於 0")]
    Dynamic,
    #[error("動態分析目前只支援固定，不支援指定不為 0 的位移")]
    Prescribed,
    #[error("計算發散：位移變成無限大")]
    Diverged,
    #[error("降伏應力表不合理：第一列的塑性應變必須是 0，往下塑性應變要遞增，應力要大於 0 而且不能變小")]
    Hardening,
    #[error("第一小段載重就算不出來：載重可能遠超過零件能承受的，請檢查大小與單位")]
    NoProgress,
    #[error("已停止計算")]
    Stopped,
}

pub type Result<T> = std::result::Result<T, Error>;
