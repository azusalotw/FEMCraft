//! FEMCraft 桌面程式。

mod abaqus;
mod app;
mod camera;
mod contour;
mod dynamic;
mod file;
mod fonts;
mod nonlinear;
mod scene;
mod shell;
mod study;
#[cfg(test)]
mod testing;
mod viewport;

pub use app::App;
