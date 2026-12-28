// 在真正的瀏覽器裡走完整個流程：開檔、切網格、各種分析、存檔。
// 用法：node web/test.mjs 網頁版資料夾 [截圖資料夾]。需要 playwright。
import assert from 'node:assert/strict';
import { createReadStream, existsSync, mkdirSync, readFileSync } from 'node:fs';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { extname, join, normalize } from 'node:path';

const { chromium } = createRequire(import.meta.url)('playwright');
const [site, shots] = process.argv.slice(2);
if (shots) mkdirSync(shots, { recursive: true });
const types = { '.html': 'text/html', '.js': 'text/javascript', '.wasm': 'application/wasm', '.json': 'application/json' };
const server = createServer((request, response) => {
  const path = join(site, normalize(new URL(request.url, 'http://x').pathname).replace(/\/$/, '/index.html'));
  if (!existsSync(path)) return response.writeHead(404).end();
  response.writeHead(200, { 'Content-Type': types[extname(path)] ?? 'application/octet-stream' });
  createReadStream(path).pipe(response);
});
await new Promise((done) => server.listen(0, done));

// 題目和桌面版的單元測試共用，兩邊的結果要完全相同。介面畫在畫布上，所以按鈕要用座標點，
// 座標在 buttons.json，由桌面版的介面測試（tests/ui.rs）確認還對得到按鈕。
const read = (path) => readFileSync(new URL(path, import.meta.url), 'utf8');
const part = (name) => read(`../crates/fem-geom/tests/data/${name}.step`);
const step = part('beam');
const cases = JSON.parse(read('cases.json'));
const { tabs, buttons } = JSON.parse(read('buttons.json'));

// 沒有 UTF-8 語系時，瀏覽器存不了中文檔名。
const browser = await chromium.launch({ env: { ...process.env, LC_ALL: 'C.UTF-8' }, args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] });
try {
  const page = await browser.newPage({ viewport: { width: 1280, height: 1000 } });
  const problems = [];
  page.on('pageerror', (e) => problems.push(String(e)));
  page.on('console', (m) => m.type() === 'error' && problems.push(m.text()));
  await page.goto(`http://localhost:${server.address().port}/`);
  await page.locator('#status').waitFor({ state: 'hidden', timeout: 60_000 });
  const message = async (pattern) => {
    await page.waitForFunction((p) => new RegExp(p).test(document.getElementById('message').textContent), pattern, { timeout: 90_000 })
      .catch(async () => assert.fail(`等不到「${pattern}」，目前是「${await page.locator('#message').textContent()}」${problems}`));
    return page.locator('#message').textContent();
  };
  const shot = (name) => shots && page.screenshot({ path: join(shots, `${name}.png`) });
  await message('開啟 STEP 檔');
  await shot('start');
  // 像真人一樣先移過去再按，不會漏掉。
  const click = async (x, y) => {
    await page.mouse.move(x, y);
    await page.waitForTimeout(100);
    await page.mouse.click(x, y, { delay: 50 });
  };
  // 按鈕在某一頁的工具列上時，要先打開那一頁。
  const press = async (name) => {
    const { tab, at } = buttons[name];
    if (tab) {
      await click(...tabs[tab]);
      await page.waitForTimeout(100);
    }
    await click(...at);
  };
  const open = async (name, project) => {
    const [chooser] = await Promise.all([page.waitForEvent('filechooser'), press('開啟')]);
    await chooser.setFiles({ name: `${name}.femcraft`, mimeType: 'application/json', buffer: Buffer.from(JSON.stringify(project)) });
    await message(`已開啟 ${name}`);
  };
  for (const { name, step: file = 'beam', project, expected } of cases) {
    await open(name, { ...project, step: file && part(file) });
    await page.waitForTimeout(300);
    await press('切網格');
    await message('個元素');
    await press('開始分析');
    const text = await message('計算完成|無法|停止');
    console.log(`${name}：${text}`);
    assert.equal(text, expected, name);
    await page.waitForTimeout(300);
    await shot(name);
  }

  // 存檔變成下載，內容要能再打開；改過還沒存時，離開頁面要先詢問。
  const [saved] = await Promise.all([page.waitForEvent('download'), press('存檔')]);
  assert.equal(saved.suggestedFilename(), '殼.femcraft');
  const project = JSON.parse(readFileSync(await saved.path(), 'utf8'));
  assert.deepEqual([project.element, project.conditions.length, project.step], ['S4R', 2, step]);
  await open('存檔', project);
  const leave = async () => {
    let asked = false;
    page.once('dialog', (d) => { asked = d.type() === 'beforeunload'; d.accept(); });
    await page.reload();
    await page.locator('#status').waitFor({ state: 'hidden', timeout: 60_000 });
    return asked;
  };
  await press('鋁合金');
  await message('材料已改成');
  assert.ok(await leave(), '有修改時要詢問');
  await open('存檔', project);
  assert.ok(!(await leave()), '沒有修改就不用問');
  assert.deepEqual(problems, []);
} finally {
  await browser.close();
  server.close();
}
