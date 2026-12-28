//! 有限元素核心。不碰幾何核心也不碰介面，可以單獨測試。
//!
//! 單位由使用者自行一致；本專案其他部分用 mm、N、MPa（與 Abaqus 常見用法相同），
//! 動態分析的時間用秒時，密度必須是 公噸/mm³（鋼是 7.85e-9）。
//! 應力與應變分量的順序和 Abaqus 相同：11、22、33、12、13、23，剪應變用工程剪應變。

mod beam;
mod contact;
mod explicit;
mod finite;
pub mod hex8;
pub mod shell3;
pub mod shell4;
mod material;
mod mesh;
mod nonlinear;
mod plastic;
mod search;
mod shell;
mod solve;
mod symmetric;
mod system;
pub mod tet;

pub use beam::{BeamLoad, BeamModel, BeamSolution, Profile, Properties};
pub use contact::{Contact, ContactPair};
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
    #[error("樑的斷面尺寸不合理：都必須大於 0，而且壁厚要放得進去")]
    Profile,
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
    #[error("接觸設定不合理：摩擦係數必須大於或等於 0，而且每個元素都要指定屬於哪個零件")]
    Friction,
    #[error("有零件一開始就重疊得太深，請檢查零件的位置，或縮小元素讓曲面更準確")]
    Overlap,
    #[error("有零件只靠接觸撐著，還能自由滑動或分開。請固定它會滑動的方向，或設定摩擦；一開始沒有碰到的零件也要先固定")]
    Loose,
    #[error("有接觸時不能用線性靜力分析，請用非線性靜力或動態分析")]
    NeedsNonlinear,
    #[error("初速度的數量必須和節點一樣多")]
    Velocity,
    #[error("四面體元素目前只能做線性靜力分析，不能用塑性、大變形、接觸或動態分析")]
    TetNeedsLinear,
    #[error("已停止計算")]
    Stopped,
}

pub type Result<T> = std::result::Result<T, Error>;
