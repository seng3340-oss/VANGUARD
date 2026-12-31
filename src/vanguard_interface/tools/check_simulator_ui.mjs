// Inspect only the simulator's own Chrome profile and dashboard tab.
import { writeFile } from "node:fs/promises";
import { setTimeout as delay } from "node:timers/promises";

const [debug, dashboard, cycle, image] = process.argv.slice(2);
const deadline = Date.now() + 35000;
let tab;
while (!tab && Date.now() < deadline) {
  const tabs = await fetch(debug + "/json/list").then(r => r.json());
  tab = tabs.find(t => t.type === "page" && t.url === dashboard + "/");
  if (!tab) await delay(200);
}
if (!tab) throw Error("Dashboard window unavailable");
const socket = new WebSocket(tab.webSocketDebuggerUrl);
await new Promise((resolve, reject) => {
  socket.onopen = resolve;
  socket.onerror = reject;
});
let seq = 0;
function send(method, params) {
  const id = ++seq;
  return new Promise(resolve => {
    function receive({data}) {
      const reply = JSON.parse(data);
      if (reply.id !== id) return;
      socket.removeEventListener("message", receive);
      resolve(reply.result);
    }
    socket.addEventListener("message", receive);
    socket.send(JSON.stringify({id, method, params}));
  });
}
try {
  while (true) {
    const result = await send("Runtime.evaluate", {returnByValue: true, expression: `
      (() => { const panel = document.querySelector("details");
        if (!panel || !panel.querySelector("summary")?.textContent.includes("AMR 도킹 작업")) return false;
        panel.open = true;
        return ${cycle ? `panel.querySelector("code")?.textContent === ${JSON.stringify(cycle)}
          && panel.querySelector("summary").textContent.includes("두 대 도킹 완료")
          && panel.querySelectorAll("tbody tr").length === 12` : "true"};
      })()`});
    if (result?.result?.value) break;
    if (Date.now() >= deadline) throw Error("Task monitor did not show the expected cycle");
    await delay(250);
  }
  if (image) {
    const shot = await send("Page.captureScreenshot", {format:"png"});
    await writeFile(image, Buffer.from(shot.data, "base64"));
  }
} finally {
  socket.close();
}
