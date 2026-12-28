//! 工具列的圖示。都是自己用線條畫的，放大也清楚，不必帶圖檔。

use eframe::egui::{Color32, Painter, Pos2, Rect, Stroke, pos2, vec2};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Icon {
    Open, Save, Undo,
    CutPlane, CutPoints, CutFace, SplitEdge, SplitFace, SplitBody,
    Steel, Aluminium, Elastic, Plastic, Density, Contact,
    Hex, Tet, Shell, Beam, Size, EdgeCount, Mesh,
    Fix, Move, Pressure, Force, Velocity,
    Static, Explicit, Run, Stop, Export, Contour, Curve, Compare,
}

/// 座標以 24×24 為準，y 往下。
enum Shape {
    /// 主要線條。
    Ink(&'static [[f32; 2]]),
    /// 強調的線條。
    Accent(&'static [[f32; 2]]),
    /// 強調色的凸多邊形。
    Fill(&'static [[f32; 2]]),
    /// 圓心、半徑。
    Circle([f32; 2], f32),
    Dot([f32; 2], f32),
}

use Shape::{Accent, Circle, Dot, Fill, Ink};

/// 立體方塊的外框，很多圖示共用。
const BOX: Shape = Ink(&[[3.0, 8.0], [12.0, 3.5], [21.0, 8.0], [21.0, 17.0], [12.0, 21.0], [3.0, 17.0], [3.0, 8.0], [12.0, 12.0], [21.0, 8.0]]);
const BOX_EDGE: Shape = Ink(&[[12.0, 12.0], [12.0, 21.0]]);
const AXES: Shape = Ink(&[[4.0, 3.0], [4.0, 20.0], [21.0, 20.0]]);
const PAGE: Shape = Ink(&[[13.0, 21.0], [5.0, 21.0], [5.0, 3.0], [13.0, 3.0], [18.0, 8.0], [18.0, 11.0]]);
const GROUND: Shape = Ink(&[[3.0, 17.0], [21.0, 17.0]]);

impl Icon {
    fn shapes(self) -> &'static [Shape] {
        match self {
            Self::Open => &[Ink(&[[3.0, 19.0], [3.0, 5.0], [9.0, 5.0], [11.0, 8.0], [19.0, 8.0], [19.0, 11.0]]), Accent(&[[3.0, 19.0], [6.5, 11.0], [22.0, 11.0], [18.5, 19.0], [3.0, 19.0]])],
            Self::Save => &[Ink(&[[4.0, 4.0], [17.0, 4.0], [20.0, 7.0], [20.0, 20.0], [4.0, 20.0], [4.0, 4.0]]), Ink(&[[8.0, 4.0], [8.0, 9.0], [15.0, 9.0], [15.0, 4.0]]), Accent(&[[8.0, 20.0], [8.0, 13.5], [16.0, 13.5], [16.0, 20.0]])],
            Self::Undo => &[Accent(&[[9.0, 4.0], [4.0, 9.0], [9.0, 14.0]]), Ink(&[[4.0, 9.0], [15.0, 9.0], [19.0, 11.5], [20.0, 15.0], [18.5, 18.5], [15.0, 20.0], [10.0, 20.0]])],
            Self::CutPlane => &[BOX, Accent(&[[9.0, 1.5], [9.0, 16.0], [15.0, 22.5], [15.0, 8.0], [9.0, 1.5]])],
            Self::CutPoints => &[BOX, Accent(&[[12.0, 3.5], [21.0, 17.0], [3.0, 17.0], [12.0, 3.5]]), Dot([12.0, 3.5], 2.2), Dot([21.0, 17.0], 2.2), Dot([3.0, 17.0], 2.2)],
            Self::CutFace => &[BOX, BOX_EDGE, Fill(&[[3.0, 8.0], [12.0, 3.5], [21.0, 8.0], [12.0, 12.0]])],
            Self::SplitEdge => &[Ink(&[[4.0, 19.0], [20.0, 5.0]]), Circle([4.0, 19.0], 1.8), Circle([20.0, 5.0], 1.8), Dot([12.0, 12.0], 3.0)],
            Self::SplitFace => &[Ink(&[[7.0, 5.0], [22.0, 5.0], [17.0, 19.0], [2.0, 19.0], [7.0, 5.0]]), Accent(&[[14.5, 5.0], [9.5, 19.0]]), Dot([14.5, 5.0], 2.0), Dot([9.5, 19.0], 2.0)],
            Self::SplitBody => &[BOX, BOX_EDGE, Accent(&[[7.5, 5.8], [16.5, 10.0], [16.5, 19.0]]), Accent(&[[7.5, 5.8], [16.5, 10.0]])],
            Self::Steel => &[Ink(&[[4.0, 4.0], [20.0, 4.0], [20.0, 7.5], [13.8, 7.5], [13.8, 16.5], [20.0, 16.5], [20.0, 20.0], [4.0, 20.0], [4.0, 16.5], [10.2, 16.5], [10.2, 7.5], [4.0, 7.5], [4.0, 4.0]])],
            Self::Aluminium => &[Ink(&[[4.0, 4.0], [20.0, 4.0], [20.0, 20.0], [4.0, 20.0], [4.0, 4.0]]), Accent(&[[8.0, 8.0], [16.0, 8.0], [16.0, 16.0], [8.0, 16.0], [8.0, 8.0]])],
            Self::Elastic => &[AXES, Accent(&[[4.0, 20.0], [18.0, 5.0]])],
            Self::Plastic => &[AXES, Accent(&[[4.0, 20.0], [9.0, 10.0], [13.0, 7.5], [20.0, 6.0]]), Dot([9.0, 10.0], 2.0)],
            Self::Density => &[Ink(&[[6.0, 9.0], [18.0, 9.0], [21.0, 20.0], [3.0, 20.0], [6.0, 9.0]]), Circle([12.0, 6.0], 3.0), Accent(&[[9.0, 14.5], [15.0, 14.5]])],
            Self::Contact => &[Ink(&[[3.0, 13.0], [21.0, 13.0], [21.0, 21.0], [3.0, 21.0], [3.0, 13.0]]), Ink(&[[7.0, 3.0], [17.0, 3.0], [17.0, 11.0], [7.0, 11.0], [7.0, 3.0]]), Accent(&[[7.0, 12.0], [17.0, 12.0]])],
            Self::Hex => &[BOX, BOX_EDGE, Accent(&[[7.5, 5.8], [16.5, 10.0], [16.5, 19.0]]), Accent(&[[16.5, 5.8], [7.5, 10.0], [7.5, 19.0]])],
            Self::Tet => &[Ink(&[[12.0, 3.0], [21.0, 17.0], [10.0, 21.0], [3.0, 15.0], [12.0, 3.0], [10.0, 21.0]]), Accent(&[[3.0, 15.0], [21.0, 17.0]])],
            Self::Shell => &[Ink(&[[3.0, 13.0], [10.0, 6.0], [21.0, 9.0], [14.0, 17.0], [3.0, 13.0]]), Accent(&[[6.5, 9.5], [17.5, 13.0]]), Accent(&[[15.5, 7.5], [8.5, 15.0]])],
            Self::Beam => &[Ink(&[[4.0, 19.0], [20.0, 5.0]]), Dot([4.0, 19.0], 2.2), Dot([12.0, 12.0], 2.2), Dot([20.0, 5.0], 2.2)],
            Self::Size => &[Ink(&[[4.0, 4.0], [20.0, 4.0], [20.0, 14.0], [4.0, 14.0], [4.0, 4.0]]), Ink(&[[12.0, 4.0], [12.0, 14.0]]), Accent(&[[4.0, 19.0], [12.0, 19.0]]), Accent(&[[4.0, 17.0], [4.0, 21.0]]), Accent(&[[12.0, 17.0], [12.0, 21.0]])],
            Self::EdgeCount => &[Ink(&[[4.0, 5.0], [20.0, 5.0], [20.0, 18.0], [4.0, 18.0], [4.0, 5.0]]), Accent(&[[4.0, 18.0], [20.0, 18.0]]), Dot([4.0, 18.0], 2.0), Dot([9.3, 18.0], 2.0), Dot([14.7, 18.0], 2.0), Dot([20.0, 18.0], 2.0)],
            Self::Mesh => &[Ink(&[[3.0, 4.0], [21.0, 4.0], [21.0, 20.0], [3.0, 20.0], [3.0, 4.0]]), Accent(&[[9.0, 4.0], [9.0, 20.0]]), Accent(&[[15.0, 4.0], [15.0, 20.0]]), Accent(&[[3.0, 9.3], [21.0, 9.3]]), Accent(&[[3.0, 14.7], [21.0, 14.7]])],
            Self::Fix => &[Accent(&[[12.0, 5.0], [18.0, 17.0], [6.0, 17.0], [12.0, 5.0]]), GROUND, Ink(&[[7.0, 17.0], [4.0, 21.0]]), Ink(&[[12.0, 17.0], [9.0, 21.0]]), Ink(&[[17.0, 17.0], [14.0, 21.0]])],
            Self::Move => &[Ink(&[[3.0, 4.0], [21.0, 4.0]]), Accent(&[[3.0, 20.0], [21.0, 20.0]]), Accent(&[[12.0, 4.0], [12.0, 17.0]]), Accent(&[[8.0, 13.0], [12.0, 17.0], [16.0, 13.0]])],
            Self::Pressure => &[GROUND, Ink(&[[3.0, 21.0], [21.0, 21.0]]), Accent(&[[5.0, 4.0], [19.0, 4.0]]), Accent(&[[5.0, 4.0], [5.0, 14.0], [3.0, 11.0]]), Accent(&[[12.0, 4.0], [12.0, 14.0], [10.0, 11.0]]), Accent(&[[19.0, 4.0], [19.0, 14.0], [17.0, 11.0]])],
            Self::Force => &[GROUND, Ink(&[[3.0, 21.0], [21.0, 21.0]]), Accent(&[[12.0, 3.0], [12.0, 15.0]]), Accent(&[[7.5, 10.5], [12.0, 15.0], [16.5, 10.5]])],
            Self::Velocity => &[Ink(&[[3.0, 8.0], [10.0, 8.0], [10.0, 16.0], [3.0, 16.0], [3.0, 8.0]]), Accent(&[[13.0, 12.0], [22.0, 12.0]]), Accent(&[[18.5, 8.5], [22.0, 12.0], [18.5, 15.5]])],
            Self::Static => &[Ink(&[[12.0, 4.0], [12.0, 20.0]]), Ink(&[[7.0, 20.0], [17.0, 20.0]]), Ink(&[[4.0, 7.0], [20.0, 7.0]]), Accent(&[[4.0, 7.0], [1.8, 14.0], [6.2, 14.0], [4.0, 7.0]]), Accent(&[[20.0, 7.0], [17.8, 14.0], [22.2, 14.0], [20.0, 7.0]])],
            Self::Explicit => &[Ink(&[[2.0, 12.0], [22.0, 12.0]]), Accent(&[[2.0, 12.0], [5.0, 12.0], [8.0, 3.0], [12.0, 21.0], [15.0, 7.0], [17.5, 14.0], [19.0, 12.0], [22.0, 12.0]])],
            Self::Run => &[Fill(&[[7.0, 4.0], [20.0, 12.0], [7.0, 20.0]])],
            Self::Stop => &[Fill(&[[6.0, 6.0], [18.0, 6.0], [18.0, 18.0], [6.0, 18.0]])],
            Self::Export => &[PAGE, Accent(&[[11.0, 16.0], [22.0, 16.0]]), Accent(&[[18.5, 12.5], [22.0, 16.0], [18.5, 19.5]])],
            Self::Contour => &[Ink(&[[8.0, 4.0], [21.0, 4.0], [21.0, 20.0], [8.0, 20.0], [8.0, 4.0]]), Accent(&[[8.0, 15.0], [13.0, 14.0], [16.0, 9.0], [21.0, 8.0]]), Accent(&[[13.0, 20.0], [17.0, 17.5], [21.0, 13.0]]), Dot([4.0, 5.5], 1.7), Dot([4.0, 12.0], 1.7), Dot([4.0, 18.5], 1.7)],
            Self::Curve => &[AXES, Accent(&[[4.0, 20.0], [8.0, 11.0], [13.0, 7.0], [20.0, 5.0]]), Dot([13.0, 7.0], 2.0)],
            Self::Compare => &[Ink(&[[3.0, 5.0], [10.0, 5.0], [10.0, 20.0], [3.0, 20.0], [3.0, 5.0]]), Ink(&[[14.0, 5.0], [21.0, 5.0], [21.0, 20.0], [14.0, 20.0], [14.0, 5.0]]), Accent(&[[5.5, 10.0], [7.5, 10.0]]), Accent(&[[16.5, 10.0], [18.5, 10.0]]), Accent(&[[5.5, 15.0], [7.5, 15.0]]), Accent(&[[16.5, 15.0], [18.5, 15.0]])],
        }
    }

    /// 畫滿 `rect`。
    pub fn paint(self, painter: &Painter, rect: Rect, ink: Color32, accent: Color32) {
        let s = rect.width() / 24.0;
        let at = |&[x, y]: &[f32; 2]| -> Pos2 { rect.min + s * vec2(x, y) };
        let line = |points: &[[f32; 2]], color| painter.line(points.iter().map(at).collect(), Stroke::new((1.5 * s).max(1.2), color));
        for shape in self.shapes() {
            match shape {
                Ink(points) => { line(points, ink); }
                Accent(points) => { line(points, accent); }
                Fill(points) => { painter.add(eframe::egui::Shape::convex_polygon(points.iter().map(at).collect(), accent, Stroke::NONE)); }
                Circle(c, r) => { painter.circle_stroke(at(c), s * r, Stroke::new((1.5 * s).max(1.2), ink)); }
                Dot(c, r) => { painter.circle_filled(at(c), s * r, accent); }
            }
        }
    }
}

/// 邊長 `size`、中心在 `center` 的方框。
pub fn square(center: Pos2, size: f32) -> Rect {
    Rect::from_center_size(pos2(center.x.round(), center.y.round()), vec2(size, size))
}

#[cfg(test)]
mod tests {
    use super::*;
    use eframe::egui::Context;

    const ALL: [Icon; 35] = [
        Icon::Open, Icon::Save, Icon::Undo, Icon::CutPlane, Icon::CutPoints, Icon::CutFace, Icon::SplitEdge, Icon::SplitFace, Icon::SplitBody,
        Icon::Steel, Icon::Aluminium, Icon::Elastic, Icon::Plastic, Icon::Density, Icon::Contact, Icon::Hex, Icon::Tet, Icon::Shell, Icon::Beam,
        Icon::Size, Icon::EdgeCount, Icon::Mesh, Icon::Fix, Icon::Move, Icon::Pressure, Icon::Force, Icon::Velocity, Icon::Static, Icon::Explicit,
        Icon::Run, Icon::Stop, Icon::Export, Icon::Contour, Icon::Curve, Icon::Compare,
    ];

    #[test]
    fn shapes_stay_inside_the_square() {
        for icon in ALL {
            assert!(!icon.shapes().is_empty());
            for shape in icon.shapes() {
                let points = match shape {
                    Ink(p) | Accent(p) | Fill(p) => p.to_vec(),
                    Circle([x, y], r) | Dot([x, y], r) => vec![[x - r, y - r], [x + r, y + r]],
                };
                assert!(points.iter().flatten().all(|v| (0.0..=24.0).contains(v)), "{icon:?} 畫到外面了");
            }
        }
    }

    #[test]
    fn paint_draws_every_shape_in_the_rectangle() {
        let rect = square(pos2(100.0, 50.0), 48.0);
        for icon in ALL {
            let mut output = Context::default().run_ui(Default::default(), |ui| icon.paint(ui.painter(), rect, Color32::BLACK, Color32::RED));
            output.textures_delta.clear();
            assert_eq!(output.shapes.len(), icon.shapes().len());
            assert!(output.shapes.iter().all(|s| rect.expand(2.0).contains_rect(s.shape.visual_bounding_rect())), "{icon:?}");
        }
    }

    #[test]
    fn square_is_centered_on_whole_pixels() {
        assert_eq!(square(pos2(10.4, 20.6), 4.0), Rect::from_min_max(pos2(8.0, 19.0), pos2(12.0, 23.0)));
    }
}
