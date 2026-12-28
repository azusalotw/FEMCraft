//! 功能的分類。上方每一頁是一類工作，順序和分析的流程相同；每一頁再分成幾組按鈕。
//!
//! 加新功能時：在 `Tool` 或 `Command` 加一項，放進 `Tab::groups`，再到 `panel.rs` 寫它的設定面板。

use super::Pick;
use crate::{icons::Icon, study::Element};
use fem_core::ElementType;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Tab {
    Model,
    Material,
    Contact,
    Mesh,
    Load,
    Solve,
    Result,
}

/// 有設定要填，或要在畫面上點選的功能。選了之後，左下角顯示它的設定。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Tool {
    Extrude,
    Revolve,
    Block,
    Cylinder,
    Fillet,
    Chamfer,
    CutPlane,
    CutPoints,
    CutFace,
    SplitEdge,
    SplitFace,
    SplitBody,
    Elastic,
    Plastic,
    Density,
    Contact,
    Hex,
    Tet,
    Shell,
    Beam,
    Size,
    EdgeCount,
    Fix,
    Move,
    Pressure,
    Force,
    Velocity,
    Static,
    Explicit,
    Contour,
    Curve,
    Compare,
}

/// 按了就做的功能。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Command {
    Open,
    Undo,
    Steel,
    Aluminium,
    Mesh,
    Solve,
    Stop,
    Export,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Item {
    Tool(Tool),
    Command(Command),
}

use Item::{Command as Do, Tool as Use};

impl Tab {
    pub const ALL: [Self; 7] = [Self::Model, Self::Material, Self::Contact, Self::Mesh, Self::Load, Self::Solve, Self::Result];

    pub fn name(self) -> &'static str {
        match self {
            Self::Model => "建模",
            Self::Material => "材料",
            Self::Contact => "連接",
            Self::Mesh => "網格",
            Self::Load => "載重",
            Self::Solve => "分析",
            Self::Result => "結果",
        }
    }

    pub fn help(self) -> &'static str {
        match self {
            Self::Model => "自己畫零件或匯入，再切割成容易切網格的形狀",
            Self::Material => "零件是什麼材料",
            Self::Contact => "零件之間是黏在一起，還是會分開、滑動",
            Self::Mesh => "選元素種類與大小，切網格",
            Self::Load => "哪裡固定、哪裡受力",
            Self::Solve => "選分析方法，開始計算",
            Self::Result => "看應力、位移，和 Abaqus 比對",
        }
    }

    /// (組名, 按鈕)
    pub fn groups(self) -> &'static [(&'static str, &'static [Item])] {
        match self {
            Self::Model => &[
                ("建立形狀", &[Use(Tool::Extrude), Use(Tool::Revolve), Use(Tool::Block), Use(Tool::Cylinder)]),
                ("修飾", &[Use(Tool::Fillet), Use(Tool::Chamfer)]),
                ("匯入", &[Do(Command::Open)]),
                ("切割實體", &[Use(Tool::CutPlane), Use(Tool::CutPoints), Use(Tool::CutFace)]),
                ("分割邊與面", &[Use(Tool::SplitEdge), Use(Tool::SplitFace), Use(Tool::SplitBody)]),
                ("編輯", &[Do(Command::Undo)]),
            ],
            Self::Material => &[
                ("常用材料", &[Do(Command::Steel), Do(Command::Aluminium)]),
                ("材料性質", &[Use(Tool::Elastic), Use(Tool::Plastic), Use(Tool::Density)]),
            ],
            Self::Contact => &[("零件之間", &[Use(Tool::Contact)])],
            Self::Mesh => &[
                ("元素種類", &[Use(Tool::Hex), Use(Tool::Tet), Use(Tool::Shell), Use(Tool::Beam)]),
                ("大小", &[Use(Tool::Size), Use(Tool::EdgeCount)]),
                ("產生", &[Do(Command::Mesh)]),
            ],
            Self::Load => &[
                ("拘束", &[Use(Tool::Fix), Use(Tool::Move)]),
                ("受力", &[Use(Tool::Pressure), Use(Tool::Force)]),
                ("一開始的狀態", &[Use(Tool::Velocity)]),
            ],
            Self::Solve => &[
                ("分析方法", &[Use(Tool::Static), Use(Tool::Explicit)]),
                ("計算", &[Do(Command::Solve), Do(Command::Stop)]),
                ("和 Abaqus 對照", &[Do(Command::Export)]),
            ],
            Self::Result => &[
                ("顯示", &[Use(Tool::Contour), Use(Tool::Curve)]),
                ("和 Abaqus 對照", &[Use(Tool::Compare)]),
            ],
        }
    }

    pub fn tools(self) -> impl Iterator<Item = Tool> {
        self.groups().iter().flat_map(|g| g.1).filter_map(|i| if let Use(t) = i { Some(*t) } else { None })
    }
}

impl Tool {
    pub fn tab(self) -> Tab {
        Tab::ALL.into_iter().find(|t| t.tools().any(|x| x == self)).unwrap_or(Tab::Model)
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Extrude => "拉伸",
            Self::Revolve => "旋轉",
            Self::Block => "方塊",
            Self::Cylinder => "圓柱",
            Self::Fillet => "圓角",
            Self::Chamfer => "倒角",
            Self::CutPlane => "平面切割",
            Self::CutPoints => "三點切割",
            Self::CutFace => "沿面切割",
            Self::SplitEdge => "點切線",
            Self::SplitFace => "線切面",
            Self::SplitBody => "沿線切體",
            Self::Elastic => "彈性",
            Self::Plastic => "塑性",
            Self::Density => "密度",
            Self::Contact => "接觸設定",
            Self::Hex => "六面體",
            Self::Tet => "四面體",
            Self::Shell => "殼",
            Self::Beam => "樑",
            Self::Size => "元素大小",
            Self::EdgeCount => "邊的份數",
            Self::Fix => "固定",
            Self::Move => "指定位移",
            Self::Pressure => "壓力",
            Self::Force => "合力",
            Self::Velocity => "初速度",
            Self::Static => "靜力",
            Self::Explicit => "動態",
            Self::Contour => "雲圖",
            Self::Curve => "載重曲線",
            Self::Compare => "比對結果",
        }
    }

    /// 一兩句說明，顯示在設定面板上，也是按鈕的提示。
    pub fn help(self) -> &'static str {
        match self {
            Self::Extrude => "在平面上畫輪廓，再拉出厚度。可以做新零件、加到零件上，或挖掉材料",
            Self::Revolve => "在平面上畫輪廓，再繞一條軸旋轉。適合軸、輪子和管子",
            Self::Block => "直接輸入長寬高，不必畫草圖",
            Self::Cylinder => "直接輸入半徑和高度。也可以選「挖掉」來鑽孔",
            Self::Fillet => "把選取的邊磨成圓的。內凹的邊會補上材料，可以減少應力集中",
            Self::Chamfer => "把選取的邊斜切掉，兩邊切掉一樣長",
            Self::CutPlane => "用垂直於 X、Y 或 Z 軸的平面切開零件。藍框是要切的位置",
            Self::CutPoints => "在畫面上點三個頂點，用通過它們的平面切開零件",
            Self::CutFace => "點一個平面、圓柱面或圓錐面，把它延伸出去切開零件",
            Self::SplitEdge => "在邊上加點。切網格時這裡一定會有節點，也可以拿來畫線或決定切割平面",
            Self::SplitFace => "在面的邊界上點兩個點，畫一條線把面分開。常用來限定載重的範圍，或分割殼面。需要新的點時，先用「點切線」",
            Self::SplitBody => "點一條畫在平面上的藍線，沿它垂直切開實體。要先用「線切面」畫線",
            Self::Elastic => "材料有多硬。每種分析都要",
            Self::Plastic => "材料受力太大會不會留下永久變形。只用在六面體的靜力分析",
            Self::Density => "只用在動態分析：越重動得越慢",
            Self::Contact => "有兩個以上的零件時，決定它們怎麼互相影響",
            Self::Hex => "一般實體零件最準、最快的選擇，但形狀要能切成一塊塊的六面體",
            Self::Tet => "形狀複雜的零件用這個，不必切割",
            Self::Shell => "薄板用這個，用一個面加上厚度代表",
            Self::Beam => "細長的桿件用這個，用一條線加上斷面代表",
            Self::Size => "元素越小越準，但算得越久",
            Self::EdgeCount => "在畫面上點邊（⌘ 或 Ctrl 可選多條），指定要切成幾份。對面平行的邊、相鄰塊共用的邊會跟著一樣",
            Self::Fix => "讓選取的面不能移動",
            Self::Move => "直接說選取的面要移動多少，算完會列出需要多大的力。只用在靜力分析",
            Self::Pressure => "垂直往零件內壓，單位是每平方毫米多少牛頓（MPa）",
            Self::Force => "總共多少力，平均分布在選取的面上",
            Self::Velocity => "分析開始時零件已經在動，用來模擬碰撞或掉落",
            Self::Static => "implicit。找出受力平衡、完全靜止時的樣子。適合慢慢壓、掛重物、長期受力",
            Self::Explicit => "explicit。把時間切成很多小步，算出每一刻怎麼動。適合敲擊、突然受力、碰撞",
            Self::Contour => "用顏色表示應力或位移的大小",
            Self::Curve => "看零件還能撐多少。塑性、大變形或接觸的靜力分析才有",
            Self::Compare => "和 Abaqus 算出來的結果逐點比較",
        }
    }

    pub fn icon(self) -> Icon {
        match self {
            Self::Extrude => Icon::Extrude,
            Self::Revolve => Icon::Revolve,
            Self::Block => Icon::Block,
            Self::Cylinder => Icon::Cylinder,
            Self::Fillet => Icon::Fillet,
            Self::Chamfer => Icon::Chamfer,
            Self::CutPlane => Icon::CutPlane,
            Self::CutPoints => Icon::CutPoints,
            Self::CutFace => Icon::CutFace,
            Self::SplitEdge => Icon::SplitEdge,
            Self::SplitFace => Icon::SplitFace,
            Self::SplitBody => Icon::SplitBody,
            Self::Elastic => Icon::Elastic,
            Self::Plastic => Icon::Plastic,
            Self::Density => Icon::Density,
            Self::Contact => Icon::Contact,
            Self::Hex => Icon::Hex,
            Self::Tet => Icon::Tet,
            Self::Shell => Icon::Shell,
            Self::Beam => Icon::Beam,
            Self::Size => Icon::Size,
            Self::EdgeCount => Icon::EdgeCount,
            Self::Fix => Icon::Fix,
            Self::Move => Icon::Move,
            Self::Pressure => Icon::Pressure,
            Self::Force => Icon::Force,
            Self::Velocity => Icon::Velocity,
            Self::Static => Icon::Static,
            Self::Explicit => Icon::Explicit,
            Self::Contour => Icon::Contour,
            Self::Curve => Icon::Curve,
            Self::Compare => Icon::Compare,
        }
    }

    /// 沒有零件時也能用，會做出新的形狀。
    pub fn builds(self) -> bool {
        matches!(self, Self::Extrude | Self::Revolve | Self::Block | Self::Cylinder)
    }

    /// 用這個工具時，在畫面上點一下會選到什麼。
    pub fn pick(self) -> Pick {
        match self {
            Self::CutPoints => Pick::Vertex(Vec::new()),
            Self::SplitEdge => Pick::Split(None, 0.5),
            Self::SplitFace => Pick::Line(Vec::new()),
            Self::SplitBody => Pick::Along,
            Self::EdgeCount | Self::Fillet | Self::Chamfer => Pick::Edge(Vec::new()),
            _ => Pick::Face,
        }
    }

    /// 選了工具之後，提示接下來要點什麼。
    pub fn prompt(self) -> Option<&'static str> {
        Some(match self {
            Self::CutPoints => "請在畫面上點三個頂點",
            Self::CutFace => "請在畫面上點一個平面、圓柱面或圓錐面",
            Self::SplitEdge => "請在畫面上點一條邊",
            Self::SplitFace => "請點同一個面上的兩個點",
            Self::SplitBody => "請點一條藍色的線",
            Self::EdgeCount | Self::Fillet | Self::Chamfer => "請在畫面上點一條邊（⌘ 或 Ctrl 可選多條）",
            Self::Fix | Self::Move | Self::Pressure | Self::Force | Self::Velocity => "請在畫面上點選面（⌘ 或 Ctrl 可選多個）",
            _ => return None,
        })
    }

    /// 這一類有哪些元素可以選。
    pub fn elements(self) -> &'static [Element] {
        match self {
            Self::Hex => &[Element::Solid(ElementType::C3D8R), Element::Solid(ElementType::C3D8)],
            Self::Tet => &[Element::C3D10, Element::C3D4],
            Self::Shell => &[Element::S4R, Element::S3R],
            Self::Beam => &[Element::B31],
            _ => &[],
        }
    }
}

impl Command {
    pub fn name(self) -> &'static str {
        match self {
            Self::Open => "開啟檔案",
            Self::Undo => "復原",
            Self::Steel => "結構鋼",
            Self::Aluminium => "鋁合金",
            Self::Mesh => "切網格",
            Self::Solve => "開始分析",
            Self::Stop => "停止",
            Self::Export => "匯出 .inp",
        }
    }

    pub fn help(self) -> &'static str {
        match self {
            Self::Open => "STEP 檔或 FEMCraft 專案",
            Self::Undo => "回到上一次建模、切割或分割之前",
            Self::Steel => "E = 210000 MPa、ν = 0.3、密度 7850 kg/m³",
            Self::Aluminium => "E = 70000 MPa、ν = 0.33、密度 2700 kg/m³",
            Self::Mesh => "依照元素種類與大小切網格",
            Self::Solve => "在背景計算，算完會自動顯示結果",
            Self::Stop => "放棄這次計算",
            Self::Export => "寫成 Abaqus 輸入檔，網格、材料、拘束與載重都和這裡相同",
        }
    }

    pub fn icon(self) -> Icon {
        match self {
            Self::Open => Icon::Open,
            Self::Undo => Icon::Undo,
            Self::Steel => Icon::Steel,
            Self::Aluminium => Icon::Aluminium,
            Self::Mesh => Icon::Mesh,
            Self::Solve => Icon::Run,
            Self::Stop => Icon::Stop,
            Self::Export => Icon::Export,
        }
    }
}

impl Item {
    pub fn name(self) -> &'static str {
        match self {
            Use(t) => t.name(),
            Do(c) => c.name(),
        }
    }

    pub fn help(self) -> &'static str {
        match self {
            Use(t) => t.help(),
            Do(c) => c.help(),
        }
    }

    pub fn icon(self) -> Icon {
        match self {
            Use(t) => t.icon(),
            Do(c) => c.icon(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    fn items() -> Vec<Item> {
        Tab::ALL.into_iter().flat_map(|t| t.groups().iter().flat_map(|g| g.1.iter().copied())).collect()
    }

    /// 測試和報讀軟體都靠名稱找按鈕，所以不能重複。
    #[test]
    fn names_are_unique_and_everything_has_help() {
        let all = items();
        let names: BTreeSet<_> = all.iter().map(|i| i.name()).chain(Tab::ALL.map(Tab::name)).collect();
        assert_eq!(names.len(), all.len() + Tab::ALL.len());
        assert!(all.iter().all(|i| !i.help().is_empty()) && Tab::ALL.iter().all(|t| !t.help().is_empty()));
    }

    #[test]
    fn icons_are_all_different() {
        let icons: BTreeSet<_> = items().iter().map(|i| format!("{:?}", i.icon())).collect();
        assert_eq!(icons.len(), items().len());
    }

    #[test]
    fn tab_is_where_the_button_is() {
        for tab in Tab::ALL {
            assert!(tab.tools().count() > 0 && tab.tools().all(|t| t.tab() == tab));
        }
        assert_eq!((Tool::Plastic.tab(), Tool::Compare.tab()), (Tab::Material, Tab::Result));
    }

    #[test]
    fn pick_and_prompt_go_together() {
        for tool in Tab::ALL.into_iter().flat_map(Tab::tools) {
            assert!(tool.pick() == Pick::Face || tool.prompt().is_some(), "{tool:?} 要說明點什麼");
        }
        assert!(Tool::SplitBody.pick() == Pick::Along && Tool::Size.prompt().is_none());
    }

    #[test]
    fn builds_needs_no_model() {
        let all: Vec<Tool> = Tab::ALL.into_iter().flat_map(Tab::tools).filter(|t| t.builds()).collect();
        assert_eq!(all, [Tool::Extrude, Tool::Revolve, Tool::Block, Tool::Cylinder]);
    }

    /// 每種元素剛好屬於一類。
    #[test]
    fn elements_cover_every_type_once() {
        let listed: Vec<_> = Tab::Mesh.tools().flat_map(|t| t.elements().iter().map(|e| e.name())).collect();
        assert_eq!(listed, Element::ALL.map(Element::name));
        assert!(Tool::Size.elements().is_empty());
    }
}
