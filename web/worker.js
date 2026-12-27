// 在背景計算一個工作。主畫面送來 [編譯好的程式, 工作名稱, 工作內容]，結束或當掉時送回 null。
import init, { work } from './femcraft.js';

onmessage = async ({ data: [module, name, job] }) => {
  try {
    await init({ module_or_path: module });
    work(name, job);
  } catch (error) {
    console.error(error);
  }
  postMessage(null);
};
