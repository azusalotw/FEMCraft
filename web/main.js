// 下載程式（顯示進度）、啟動，失敗時說明原因。
const status = document.getElementById('status');
const text = document.getElementById('text');
const progress = document.getElementById('progress');

function fail(message) {
  status.hidden = false;
  progress.hidden = true;
  text.textContent = message;
}

/** 程式先用 gzip 壓縮好再放上網站，傳輸量約是三分之一。壓縮後的大小在打包時寫進 size.json，用來算進度。 */
async function download() {
  const [response, total] = await Promise.all([
    fetch('femcraft.bin'),
    fetch('size.json').then((r) => r.json()).catch(() => 0),
  ]);
  if (!response.ok) throw new Error(`下載失敗（${response.status}）`);
  let received = 0;
  const counted = response.body.pipeThrough(new TransformStream({
    transform(chunk, controller) {
      received += chunk.length;
      if (total) progress.value = received / total;
      controller.enqueue(chunk);
    },
  }));
  return new Response(counted.pipeThrough(new DecompressionStream('gzip')), { headers: { 'Content-Type': 'application/wasm' } });
}

try {
  const { default: init, start } = await import('./femcraft.js');
  await init({ module_or_path: download() });
  await start(document.getElementById('canvas'));
  status.hidden = true;
  // 程式當掉後畫面不會再更新，要告訴使用者。
  addEventListener('error', (event) => {
    if (event.error instanceof WebAssembly.RuntimeError) fail('程式發生錯誤，請重新整理頁面。');
  });
} catch (error) {
  console.error(error);
  fail(`無法啟動：${error?.message ?? error}。請用新版的 Chrome、Edge、Firefox 或 Safari，並確認沒有關閉硬體加速。`);
}
