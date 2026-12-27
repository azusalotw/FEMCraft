//! 選檔、讀檔、寫檔。瀏覽器不能直接碰使用者的硬碟，所以選檔時就連內容一起拿，寫檔則變成下載。

use std::{borrow::Cow, io, path::{Path, PathBuf}, sync::mpsc::{Receiver, Sender, channel}};

/// 選來的檔案要做什麼。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    Open,
    Compare,
}

impl Purpose {
    /// (說明, 副檔名)
    fn filter(self) -> (&'static str, &'static [&'static str]) {
        match self {
            Self::Open => ("STEP 或 FEMCraft 專案", &["step", "stp", "STEP", "STP", "femcraft"]),
            Self::Compare => ("Abaqus 結果", &["dat", "csv"]),
        }
    }
}

/// 使用者選的檔案。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Chosen {
    /// 瀏覽器裡只有檔名。
    pub path: PathBuf,
    /// 只有瀏覽器會先讀好內容。
    pub bytes: Option<Vec<u8>>,
}

impl From<&Path> for Chosen {
    fn from(path: &Path) -> Self {
        Self { path: path.into(), bytes: None }
    }
}

impl Chosen {
    pub fn read(&self) -> io::Result<Cow<'_, [u8]>> {
        match &self.bytes {
            Some(bytes) => Ok(bytes.into()),
            None => std::fs::read(&self.path).map(Cow::Owned),
        }
    }
}

/// 選好的檔案放在這裡，等介面下一次更新時來拿。瀏覽器要等一陣子才會有答案。
pub struct Inbox {
    send: Sender<(Purpose, Chosen)>,
    receive: Receiver<(Purpose, Chosen)>,
}

impl Default for Inbox {
    fn default() -> Self {
        let (send, receive) = channel();
        Self { send, receive }
    }
}

impl Inbox {
    /// 請使用者選檔。選好時呼叫 `wake`。
    pub fn ask(&self, purpose: Purpose, wake: impl Fn() + 'static) {
        let (name, extensions) = purpose.filter();
        #[cfg(not(target_arch = "wasm32"))]
        if let Some(path) = rfd::FileDialog::new().add_filter(name, extensions).pick_file() {
            self.put(purpose, Chosen { path, bytes: None });
            wake();
        }
        #[cfg(target_arch = "wasm32")]
        {
            let _ = name;
            let send = self.send.clone();
            crate::web::pick(extensions, move |name, bytes| {
                let _ = send.send((purpose, Chosen { path: name.into(), bytes: Some(bytes) }));
                wake();
            });
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn put(&self, purpose: Purpose, chosen: Chosen) {
        let _ = self.send.send((purpose, chosen));
    }

    pub fn take(&self) -> Option<(Purpose, Chosen)> {
        self.receive.try_recv().ok()
    }
}

/// 問要存到哪裡。瀏覽器固定存到下載資料夾，所以直接用建議的檔名。
#[cfg_attr(target_arch = "wasm32", expect(unused_variables))]
pub fn ask_where(name: &str, extension: &str, suggested: String) -> Option<PathBuf> {
    #[cfg(not(target_arch = "wasm32"))]
    return rfd::FileDialog::new().add_filter(name, &[extension]).set_file_name(suggested).save_file();
    #[cfg(target_arch = "wasm32")]
    Some(suggested.into())
}

/// 先寫到旁邊的暫存檔再換名，中途失敗也不會毀掉原本的檔案。
#[cfg(not(target_arch = "wasm32"))]
pub fn write(path: &Path, bytes: &[u8]) -> io::Result<()> {
    let mut name = path.file_name().unwrap_or_default().to_owned();
    name.push(".tmp");
    let temporary = path.with_file_name(name);
    std::fs::write(&temporary, bytes)?;
    std::fs::rename(&temporary, path)
}

#[cfg(target_arch = "wasm32")]
pub fn write(path: &Path, bytes: &[u8]) -> io::Result<()> {
    crate::web::download(&path.to_string_lossy(), bytes).map_err(|_| io::Error::other("瀏覽器不允許下載"))
}

/// 寫檔成功後的說明。
pub fn written(path: &Path) -> String {
    if cfg!(target_arch = "wasm32") { format!("已下載 {}", path.display()) } else { format!("已存到 {}", path.display()) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temporary(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!("femcraft-files-{}-{name}", std::process::id()))
    }

    #[test]
    fn filter_lists_what_can_be_read() {
        assert!(Purpose::Open.filter().1.contains(&"femcraft") && Purpose::Open.filter().1.contains(&"stp"));
        assert_eq!(Purpose::Compare.filter().1, ["dat", "csv"]);
    }

    #[test]
    fn read_prefers_the_given_content() {
        let path = temporary("read.txt");
        let mut chosen = Chosen::from(path.as_path());
        assert!(chosen.bytes.is_none() && chosen.read().is_err(), "檔案不存在");
        std::fs::write(&path, "硬碟").unwrap();
        assert_eq!(*chosen.read().unwrap(), *"硬碟".as_bytes());
        std::fs::remove_file(&path).unwrap();
        chosen.bytes = Some(b"web".to_vec());
        assert_eq!(*chosen.read().unwrap(), *b"web");
    }

    /// `ask` 和 `ask_where` 會跳出系統的選檔視窗，不能自動測試，只測後面的流程。
    #[test]
    fn put_and_take_keep_the_order() {
        let inbox = Inbox::default();
        assert_eq!(inbox.take(), None);
        let file = |name: &str| Chosen::from(Path::new(name));
        inbox.put(Purpose::Open, file("a.step"));
        inbox.put(Purpose::Compare, file("b.dat"));
        assert_eq!(inbox.take(), Some((Purpose::Open, file("a.step"))));
        assert_eq!(inbox.take(), Some((Purpose::Compare, file("b.dat"))));
        assert_eq!(inbox.take(), None);
    }

    #[test]
    fn write_replaces_the_file_and_leaves_nothing_behind() {
        let dir = temporary("write");
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("零件.femcraft");
        std::fs::write(&path, "舊內容").unwrap();
        write(&path, b"new").unwrap();
        assert_eq!(std::fs::read(&path).unwrap(), b"new");
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(write(&path, b"new").is_err(), "資料夾不存在");
    }

    #[test]
    fn written_says_where() {
        assert_eq!(written(Path::new("a.femcraft")), "已存到 a.femcraft");
    }
}
