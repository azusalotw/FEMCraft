//! 在背景計算。桌面版開一個執行緒；瀏覽器沒有執行緒可用，改開一個 Web Worker，
//! 在裡面再載入一份程式，工作與結果都轉成位元組傳送。

use serde::{Serialize, de::DeserializeOwned};
use std::sync::mpsc::Receiver;

pub trait Job: Serialize + DeserializeOwned + Send + 'static {
    type Message: Serialize + DeserializeOwned + Send + 'static;
    /// 執行緒的名稱。Web Worker 也用它決定要做哪一種計算。
    const NAME: &str;

    /// `send` 回傳 `false` 表示已經沒有人在等，可以停止。
    fn run(self, send: &(dyn Fn(Self::Message) -> bool + Sync));
}

/// 開始計算。每次有新消息，或計算結束時，就呼叫 `wake`。計算中途當掉時，接收端會發現對方已經離開。
#[cfg(not(target_arch = "wasm32"))]
pub fn start<J: Job>(job: J, wake: impl Fn() + Send + Sync + 'static) -> Receiver<J::Message> {
    let (sender, receiver) = std::sync::mpsc::channel();
    // 開不成時丟掉傳送端，介面就會顯示計算停止。
    let _ = std::thread::Builder::new().name(J::NAME.into()).spawn(move || {
        let sender = std::sync::Mutex::new(sender);
        job.run(&|message| {
            let wanted = sender.lock().is_ok_and(|s| s.send(message).is_ok());
            wake();
            wanted
        });
    });
    receiver
}

#[cfg(target_arch = "wasm32")]
pub fn start<J: Job>(job: J, wake: impl Fn() + Send + Sync + 'static) -> Receiver<J::Message> {
    let (sender, receiver) = std::sync::mpsc::channel();
    // 開不成時丟掉傳送端，介面就會顯示計算停止。
    if let Ok(bytes) = postcard::to_allocvec(&job) {
        drop(job);
        crate::web::start_worker(J::NAME, &bytes, move |message| {
            let wanted = message.and_then(|m| postcard::from_bytes(m).ok()).is_some_and(|m| sender.send(m).is_ok());
            wake();
            wanted
        });
    }
    receiver
}

/// Web Worker 這一邊：還原工作、計算，用 `reply` 送回每個消息。
/// 沒有人在等時，主畫面會直接關掉 Web Worker，所以這裡一律繼續算。
#[cfg(any(target_arch = "wasm32", test))]
fn work<J: Job>(job: &[u8], reply: &(dyn Fn(Vec<u8>) + Sync)) {
    let Ok(job) = postcard::from_bytes::<J>(job) else { return };
    job.run(&|message| {
        if let Ok(bytes) = postcard::to_allocvec(&message) {
            reply(bytes);
        }
        true
    });
}

/// 依名稱決定做哪一種計算。
#[cfg(any(target_arch = "wasm32", test))]
pub fn dispatch(name: &str, job: &[u8], reply: &(dyn Fn(Vec<u8>) + Sync)) {
    use {crate::study::Solid, fem_core::{BeamModel, ShellModel}};
    match name {
        Solid::NAME => work::<Solid>(job, reply),
        ShellModel::NAME => work::<ShellModel>(job, reply),
        BeamModel::NAME => work::<BeamModel>(job, reply),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::{Arc, Mutex, atomic::{AtomicUsize, Ordering}};

    /// 從 1 數到指定的數；0 會當掉。
    #[derive(serde::Serialize, serde::Deserialize)]
    struct Count(u32);

    impl Job for Count {
        type Message = u32;
        const NAME: &str = "count";

        fn run(self, send: &(dyn Fn(u32) -> bool + Sync)) {
            assert!(self.0 > 0, "測試用的當機");
            let _ = (1..=self.0).all(send);
        }
    }

    #[test]
    fn start_delivers_every_message_and_wakes() {
        let woken = Arc::new(AtomicUsize::new(0));
        let count = woken.clone();
        let all: Vec<u32> = start(Count(3), move || { count.fetch_add(1, Ordering::SeqCst); }).iter().collect();
        assert_eq!((all, woken.load(Ordering::SeqCst)), (vec![1, 2, 3], 3));
    }

    #[test]
    fn start_disconnects_after_a_crash() {
        assert!(start(Count(0), || {}).recv().is_err());
    }

    #[test]
    fn work_replies_with_bytes() {
        let out = Mutex::new(Vec::new());
        let reply = |bytes: Vec<u8>| out.lock().unwrap().push(postcard::from_bytes::<u32>(&bytes).unwrap());
        work::<Count>(&postcard::to_allocvec(&Count(3)).unwrap(), &reply);
        work::<Count>(&[], &reply);
        assert_eq!(*out.lock().unwrap(), [1, 2, 3], "看不懂的工作不做事");
    }

    /// 模型與結果轉成位元組再轉回來，要和直接計算的完全相同。
    #[test]
    fn dispatch_gives_the_same_answer_as_a_direct_solve() {
        use crate::study::{Analysis, Outcome, Solid, Update};
        use fem_core::{BeamLoad, BeamModel, BeamSolution, Elastic, ElementType, Load, Mesh, Model, Profile, QuadMesh, Section, ShellLoad, ShellModel, ShellSolution};
        let run = |name: &str, job: Vec<u8>| {
            let out = Mutex::new(Vec::new());
            dispatch(name, &job, &|m| out.lock().unwrap().push(m));
            out.into_inner().unwrap()
        };
        let steel = Elastic::new(210_000.0, 0.3).unwrap();
        let mut model = Model::new(Mesh::block([0.0; 3], [20.0, 10.0, 10.0], [4, 2, 2]), steel, ElementType::C3D8R);
        model.fix(model.mesh.nodes_where(|x| x[0] == 0.0), &[0, 1, 2]);
        model.loads.push(Load::Body { force: [0.0, 0.0, -1.0] });
        let direct = model.solve().unwrap();
        let out = run(Solid::NAME, postcard::to_allocvec(&Solid { model, analysis: Analysis::Linear }).unwrap());
        let Ok(Update::Done(Ok(Outcome::Static(s)))) = postcard::from_bytes(&out[0]) else { panic!("沒有算完") };
        assert_eq!((out.len(), s.displacement, s.stress), (1, direct.displacement, direct.stress));

        let mesh = QuadMesh { nodes: vec![[0.0; 3], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]], quads: vec![[0, 1, 2, 3]], tris: Vec::new() };
        let mut shell = ShellModel::new(mesh, steel, Section { thickness: 0.1, middle: 0.0 });
        shell.fix([0, 3], &[0, 1, 2, 3, 4, 5]);
        shell.loads.push(ShellLoad::Pressure { element: 0, pressure: 1.0 });
        let direct = shell.solve().unwrap();
        let out = run(ShellModel::NAME, postcard::to_allocvec(&shell).unwrap());
        let answer: fem_core::Result<ShellSolution> = postcard::from_bytes(&out[0]).unwrap();
        assert_eq!(answer.unwrap().displacement, direct.displacement);

        let mut beam = BeamModel {
            nodes: vec![[0.0; 3], [100.0, 0.0, 0.0]], lines: vec![[0, 1]], sections: vec![(Profile::Circ { r: 5.0 }, [0.0, 1.0, 0.0])],
            material: steel, loads: vec![BeamLoad::Node { node: 1, force: [0.0, 0.0, 1.0], moment: [0.0; 3] }], fixed: Default::default(),
        };
        beam.fix([0], &[0, 1, 2, 3, 4, 5]);
        let direct = beam.solve().unwrap();
        let out = run(BeamModel::NAME, postcard::to_allocvec(&beam).unwrap());
        let answer: fem_core::Result<BeamSolution> = postcard::from_bytes(&out[0]).unwrap();
        assert_eq!(answer.unwrap().displacement, direct.displacement);
        assert!(run("沒有這種計算", Vec::new()).is_empty());
    }
}
