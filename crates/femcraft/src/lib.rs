//! FEMCraft 的介面，桌面版與網頁版共用。

mod abaqus;
mod app;
mod background;
mod beam;
mod camera;
mod contact;
mod contour;
mod dynamic;
mod file;
mod files;
mod fonts;
mod icons;
mod motion;
mod nonlinear;
mod scene;
mod shell;
mod study;
#[cfg(test)]
mod testing;
mod theme;
mod viewport;
#[cfg(target_arch = "wasm32")]
mod web;

pub use app::App;
