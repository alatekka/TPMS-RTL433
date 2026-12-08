// واجهة حية لتحليل حساسات الإطارات (TPMS) من جهاز RTL-SDR عبر rtl_433
// التشغيل: node tools/tpms-live/server.mjs   ثم افتح http://127.0.0.1:8434
// يشغّل rtl_433 ويقرأ مخرجاته JSON سطراً سطراً، ويبثها للصفحة عبر Server-Sent Events.
// يعيد تشغيل rtl_433 تلقائياً إذا توقف (rtl_433 على ويندوز ينهار أحياناً بسبب libusb).
import { createServer } from "node:http";
import { spawn } from "node:child_process";
import { readFileSync, existsSync, mkdirSync, appendFileSync } from "node:fs";
import { join, dirname } from "node:path";
import { fileURLToPath } from "node:url";

const HERE = dirname(fileURLToPath(import.meta.url));
const EXE = join(HERE, "..", "rtl_433", "rtl_433-rtlsdr.exe");
const PORT = Number(process.env.PORT || 8434);
const LOG_DIR = join(HERE, "logs");

// كل مفككات TPMS في rtl_433 25.12 (من: rtl_433 -R help | grep TPMS)
const TPMS_IDS = [59, 60, 82, 88, 89, 90, 95, 110, 123, 140, 156, 168, 180, 186, 201, 203, 208, 212, 225, 226, 241, 248, 252, 257, 275];

const cfg = { freq: "433.92M", rate: "1000k", gain: "auto", all: false };
let child = null, restarts = 0, stopping = false, startedAt = 0;
const clients = new Set();
const recent = [];           // آخر الإطارات لمن يفتح الصفحة لاحقاً
const status = { running: false, device: "", tuner: "", error: "", noise: null, level: null, frames: 0 };

function broadcast(type, data) {
  const msg = `event: ${type}\ndata: ${JSON.stringify(data)}\n\n`;
  for (const res of clients) res.write(msg);
}

function args() {
  const a = ["-f", cfg.freq, "-s", cfg.rate, "-F", "json", "-F", "log", "-M", "level", "-M", "protocol", "-M", "noise:1"];  // ملاحظة: -M time:unix:usec يجعل rtl_433 25.12 ينهار على ويندوز
  if (cfg.gain !== "auto") a.push("-g", cfg.gain);
  if (!cfg.all) for (const id of TPMS_IDS) a.push("-R", String(id));
  return a;
}

function onLine(line) {
  line = line.replace(/\x1b\[[0-9;]*m/g, "").trim();
  if (!line) return;
  if (line.startsWith("{")) {
    let j; try { j = JSON.parse(line); } catch { return; }
    j._rx = Date.now();
    status.frames++;
    recent.push(j); if (recent.length > 500) recent.shift();
    try { appendFileSync(join(LOG_DIR, new Date().toISOString().slice(0, 10) + ".jsonl"), JSON.stringify(j) + "\n"); } catch { /* السجل اختياري */ }
    broadcast("frame", j);
    return;
  }
  // رسائل نصية من -F log: مستوى الإشارة والضجيج كل ثانية، والجهاز، والأخطاء
  let m;
  if ((m = line.match(/Current (?:signal|noise) level (-?[\d.]+) dB, estimated noise (-?[\d.]+) dB/))) {
    status.level = Number(m[1]); status.noise = Number(m[2]);
    broadcast("level", { t: Date.now(), level: status.level, noise: status.noise });
  } else if ((m = line.match(/Using device \d+: (.+)$/))) { status.device = m[1]; broadcast("status", status); }
  else if (/ERROR|error|failed|No supported devices/i.test(line)) { status.error = line; broadcast("status", status); broadcast("log", line); }
  else broadcast("log", line);
}

function lineReader(stream, fn) {
  let buf = "";
  stream.setEncoding("utf8");
  stream.on("data", (d) => { buf += d; let i; while ((i = buf.indexOf("\n")) >= 0) { fn(buf.slice(0, i)); buf = buf.slice(i + 1); } });
}

function start() {
  if (!existsSync(EXE)) { status.error = "rtl_433 غير موجود: " + EXE; broadcast("status", status); return; }
  status.error = ""; startedAt = Date.now();
  child = spawn(EXE, args(), { cwd: dirname(EXE), windowsHide: true });
  status.running = true; broadcast("status", { ...status, cfg });
  lineReader(child.stdout, onLine);
  lineReader(child.stderr, (l) => {
    const t = l.trim(); if (!t) return;
    const m = t.match(/Found (.+) tuner/); if (m) status.tuner = m[1];
    onLine(t);
  });
  child.on("exit", (code) => {
    status.running = false; child = null; broadcast("status", { ...status, cfg });
    if (stopping) return;
    // إعادة التشغيل؛ أبطأ إذا كان ينهار فور بدئه
    const quick = Date.now() - startedAt < 5000;
    restarts++;
    broadcast("log", `rtl_433 توقف (${code}) — إعادة التشغيل`);
    setTimeout(start, quick ? 3000 : 500);
  });
}

function restart() {
  if (child) { child.removeAllListeners("exit"); child.on("exit", () => { status.running = false; setTimeout(start, 800); }); child.kill(); }
  else start();
}

mkdirSync(LOG_DIR, { recursive: true });
const PAGE = join(HERE, "index.html");

createServer((req, res) => {
  const url = new URL(req.url, "http://x");
  if (url.pathname === "/") {
    res.writeHead(200, { "content-type": "text/html; charset=utf-8", "cache-control": "no-store" });
    return res.end(readFileSync(PAGE));
  }
  if (url.pathname === "/events") {
    res.writeHead(200, { "content-type": "text/event-stream", "cache-control": "no-store", connection: "keep-alive" });
    res.write(`event: status\ndata: ${JSON.stringify({ ...status, cfg })}\n\n`);
    res.write(`event: history\ndata: ${JSON.stringify(recent)}\n\n`);
    clients.add(res);
    req.on("close", () => clients.delete(res));
    return;
  }
  if (url.pathname === "/config" && req.method === "POST") {
    let body = "";
    req.on("data", (d) => { body += d; if (body.length > 2000) req.destroy(); });
    req.on("end", () => {
      try {
        const b = JSON.parse(body || "{}");
        if (["433.92M", "315M", "434.2M", "433.8M"].includes(b.freq)) cfg.freq = b.freq;
        if (["250k", "1000k", "1024k"].includes(b.rate)) cfg.rate = b.rate;
        if (b.gain === "auto" || (/^\d{1,2}(\.\d)?$/.test(String(b.gain)) && Number(b.gain) <= 50)) cfg.gain = String(b.gain);
        if (typeof b.all === "boolean") cfg.all = b.all;
        restart();
        res.writeHead(200, { "content-type": "application/json" }); res.end(JSON.stringify(cfg));
      } catch { res.writeHead(400); res.end(); }
    });
    return;
  }
  res.writeHead(404); res.end();
}).listen(PORT, "127.0.0.1", () => {
  console.log(`TPMS live: http://127.0.0.1:${PORT}`);
  start();
});

setInterval(() => broadcast("ping", Date.now()), 15000);
for (const s of ["SIGINT", "SIGTERM"]) process.on(s, () => { stopping = true; if (child) child.kill(); process.exit(0); });
