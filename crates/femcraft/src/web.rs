//! 只有網頁版才有的部分：啟動、Web Worker、選檔與下載。頁面在 `web/` 資料夾。
//!
//! 這裡都是直接呼叫瀏覽器的程式，由 `web/test.mjs` 在真正的瀏覽器裡測試。

use crate::{App, background};
use web_sys::{
    BeforeUnloadEvent, Blob, DedicatedWorkerGlobalScope, Event, HtmlAnchorElement, HtmlCanvasElement,
    HtmlInputElement, MessageEvent, Url, Worker, WorkerOptions, WorkerType,
};
use std::{cell::RefCell, rc::Rc};
use wasm_bindgen::prelude::*;
use wasm_bindgen_futures::{JsFuture, spawn_local};

/// 頁面載入後，在畫布上啟動程式。
#[wasm_bindgen]
pub async fn start(canvas: HtmlCanvasElement) -> Result<(), JsValue> {
    let runner = eframe::WebRunner::new();
    runner.start(canvas, eframe::WebOptions::default(), Box::new(|cc| Ok(Box::new(App::new(cc))))).await?;
    // 有還沒存的修改時，關閉或重新整理分頁前由瀏覽器詢問。
    let ask = Closure::<dyn FnMut(BeforeUnloadEvent)>::new(move |event: BeforeUnloadEvent| {
        if runner.app_mut::<App>().is_some_and(|app| app.unsaved()) {
            event.prevent_default();
        }
    });
    window()?.add_event_listener_with_callback("beforeunload", ask.into_js_value().unchecked_ref())
}

/// 在 Web Worker 裡計算，每個消息用 `postMessage` 送回主畫面。
#[wasm_bindgen]
pub fn work(name: &str, job: &[u8]) {
    background::dispatch(name, job, &|message| {
        let bytes = js_sys::Uint8Array::from(message.as_slice());
        let scope: DedicatedWorkerGlobalScope = js_sys::global().unchecked_into();
        // 直接移交記憶體，不必再複製一次。
        let _ = scope.post_message_with_transfer(&bytes, &js_sys::Array::of1(&bytes.buffer()));
    });
}

/// 畫布裡的字，螢幕閱讀器與自動測試都讀不到，所以把狀態列同步到頁面上看不見的元素。
pub fn announce(message: &str) {
    let place = window().ok().and_then(|w| w.document()).and_then(|d| d.get_element_by_id("message"));
    if let Some(e) = place.filter(|e| e.text_content().as_deref() != Some(message)) {
        e.set_text_content(Some(message));
    }
}

fn window() -> Result<web_sys::Window, JsValue> {
    web_sys::window().ok_or_else(|| "沒有視窗".into())
}

fn element<T: JsCast>(tag: &str) -> Result<T, JsValue> {
    let document = window()?.document().ok_or("沒有頁面")?;
    Ok(document.create_element(tag)?.unchecked_into())
}

/// 開一個 Web Worker。每個消息呼叫一次 `receive`，結束或當掉時給 `None`；`receive` 回傳 `false` 就關掉。
pub fn start_worker(name: &str, job: &[u8], receive: impl FnMut(Option<&[u8]>) -> bool + 'static) {
    let options = WorkerOptions::new();
    options.set_type(WorkerType::Module);
    let Ok(worker) = Worker::new_with_options("worker.js", &options) else { return };
    let state = Rc::new(RefCell::new(Some(receive)));
    let handle = worker.clone();
    let on_message = Closure::<dyn FnMut(Event)>::new(move |event: Event| {
        // 錯誤事件沒有內容，和結束時送來的 null 一樣當成 `None`。
        let bytes = event.dyn_ref::<MessageEvent>().and_then(|m| m.data().dyn_into::<js_sys::Uint8Array>().ok()).map(|a| a.to_vec());
        let mut state = state.borrow_mut();
        let wanted = state.as_mut().is_some_and(|receive| receive(bytes.as_deref()));
        if !wanted {
            handle.terminate();
            *state = None;
        }
    }).into_js_value();
    worker.set_onmessage(Some(on_message.unchecked_ref()));
    worker.set_onerror(Some(on_message.unchecked_ref()));
    // 編譯好的程式直接給 Web Worker 用，不必重新下載。
    let job = js_sys::Uint8Array::from(job);
    let _ = worker.post_message_with_transfer(&js_sys::Array::of3(&wasm_bindgen::module(), &name.into(), &job), &js_sys::Array::of1(&job.buffer()));
}

/// 請使用者選一個檔案，讀完後把檔名與內容交給 `done`。
pub fn pick(extensions: &[&str], done: impl FnOnce(String, Vec<u8>) + 'static) {
    let Ok(input) = element::<HtmlInputElement>("input") else { return };
    input.set_type("file");
    input.set_accept(&extensions.iter().map(|e| format!(".{e}")).collect::<Vec<_>>().join(","));
    let chosen = input.clone();
    let on_change = Closure::once_into_js(move || {
        let Some(file) = chosen.files().and_then(|f| f.get(0)) else { return };
        spawn_local(async move {
            if let Ok(buffer) = JsFuture::from(file.array_buffer()).await {
                done(file.name(), js_sys::Uint8Array::new(&buffer).to_vec());
            }
        });
    });
    input.set_onchange(Some(on_change.unchecked_ref()));
    input.click();
}

pub fn download(name: &str, bytes: &[u8]) -> Result<(), JsValue> {
    let blob = Blob::new_with_u8_array_sequence(&js_sys::Array::of1(&js_sys::Uint8Array::from(bytes)))?;
    let url = Url::create_object_url_with_blob(&blob)?;
    let link: HtmlAnchorElement = element("a")?;
    link.set_href(&url);
    link.set_download(name);
    link.click();
    // 網址要留到瀏覽器開始下載之後。
    let revoke = Closure::once_into_js(move || { let _ = Url::revoke_object_url(&url); });
    window()?.set_timeout_with_callback_and_timeout_and_arguments_0(revoke.unchecked_ref(), 60_000)?;
    Ok(())
}
