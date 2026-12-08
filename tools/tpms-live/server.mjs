// واجهة حية لتحليل حساسات الإطارات (TPMS) من جهاز RTL-SDR عبر rtl_433
// التشغيل: node tools/tpms-live/server.mjs   ثم افتح http://127.0.0.1:8434
//
// - يشغّل rtl_433 ويقرأ الإطارات المفكوكة (JSON) ويبثها للصفحة عبر Server-Sent Events.
// - يكتب rtl_433 نبضات كل حزمة في ملف ook (-W)، والخادم يتابعه: الحزمة الكبيرة التي لم يفكها
//   أي مفكك تظهر في «الإشارات المجهولة» مع نبضاتها، وتُحفظ للتحليل والإعادة.
// - مسح عدة ترددات (-f متعددة مع -H).
// - مقارنة مع جهاز ESP32 (R3 / DEV / V3) عبر المنفذ التسلسلي.
// - سجلات يومية في logs/ للإعادة والتصدير.
// يعيد تشغيل rtl_433 تلقائياً إذا توقف (rtl_433 على ويندوز ينهار أحياناً بسبب libusb).
import { createServer } from "node:http";
import { spawn } from "node:child_process";
import { readFileSync, writeFileSync, existsSync, mkdirSync, appendFileSync, readdirSync, statSync, openSync, readSync, closeSync, createReadStream } from "node:fs";
import { join, dirname } from "node:path";
import { fileURLToPath } from "node:url";

const HERE = dirname(fileURLToPath(import.meta.url));
const EXE = join(HERE, "..", "rtl_433", "rtl_433-rtlsdr.exe");
const PORT = Number(process.env.PORT || 8434);
const LOG_DIR = join(HERE, "logs");
const PULSE_FILE = join(LOG_DIR, "pulses.ook");     // يُكتب من جديد عند كل تشغيل لـ rtl_433
const PULSE_MAX = 40 * 1024 * 1024;                   // بعده يُعاد تشغيل rtl_433 ليبدأ الملف من الصفر

// كل مفككات TPMS في rtl_433 25.12 (من: rtl_433 -R help | grep TPMS)
const TPMS_IDS = [59, 60, 82, 88, 89, 90, 95, 110, 123, 140, 156, 168, 180, 186, 201, 203, 208, 212, 225, 226, 241, 248, 252, 257, 275];
const FREQS = ["433.92M", "434.2M", "433.8M", "315M"];

const cfg = { freq: "433.92M", scan: [], hop: 20, rate: "1000k", gain: "auto", all: false, minPulses: 20 };
let child = null, stopping = false, startedAt = 0;
const clients = new Set();
const recent = [];           // آخر الإطارات لمن يفتح الصفحة لاحقاً
const unknowns = [];         // آخر الإشارات المجهولة
const status = { running: false, device: "", tuner: "", error: "", tuned: "", noise: null, level: null, frames: 0, packets: 0, unknown: 0, serial: null };

const day = () => new Date().toLocaleDateString("en-CA");      // YYYY-MM-DD بالتوقيت المحلي
const log = (name, obj) => { try { appendFileSync(join(LOG_DIR, name), JSON.stringify(obj) + "\n"); } catch { /* السجل اختياري */ } };

function broadcast(type, data) {
  const msg = `event: ${type}\ndata: ${JSON.stringify(data)}\n\n`;
  for (const res of clients) res.write(msg);
}
const pubStatus = () => broadcast("status", { ...status, cfg });

function args() {
  const a = [];
  const freqs = cfg.scan.length > 1 ? cfg.scan : [cfg.freq];
  for (const f of freqs) a.push("-f", f);
  if (freqs.length > 1) a.push("-H", String(cfg.hop));
  // ملاحظة: -M time:unix:usec يجعل rtl_433 25.12 ينهار على ويندوز
  a.push("-s", cfg.rate, "-F", "json", "-F", "log", "-M", "level", "-M", "protocol", "-M", "noise:1", "-W", PULSE_FILE);
  if (cfg.gain !== "auto") a.push("-g", cfg.gain);
  if (!cfg.all) for (const id of TPMS_IDS) a.push("-R", String(id));
  return a;
}

// ===== الإطارات المفكوكة =====
function onFrame(j) {
  j._rx = Date.now();
  status.frames++;
  const pk = matchPacket(j);
  if (pk) { j._pk = pk.n; pk.decoded = true; j._pulses = pulsesOf(pk); }
  recent.push(j); if (recent.length > 1000) recent.shift();
  log(day() + ".jsonl", j);
  broadcast("frame", j);
}

function onLine(line) {
  line = line.replace(/\x1b\[[0-9;]*m/g, "").trim();
  if (!line) return;
  if (line.startsWith("{")) { try { onFrame(JSON.parse(line)); } catch { /* سطر ناقص */ } return; }
  // رسائل نصية من -F log: مستوى الإشارة والضجيج كل ثانية، والتردد، والجهاز، والأخطاء
  let m;
  if ((m = line.match(/Current (?:signal|noise) level (-?[\d.]+) dB, estimated noise (-?[\d.]+) dB/))) {
    status.level = Number(m[1]); status.noise = Number(m[2]);
    broadcast("level", { t: Date.now(), level: status.level, noise: status.noise });
  } else if ((m = line.match(/Tuned to ([\d.]+)\s*MHz/i))) { status.tuned = m[1]; pubStatus(); broadcast("log", line); }
  else if ((m = line.match(/Using device \d+: (.+)$/))) { status.device = m[1]; pubStatus(); }
  else if ((m = line.match(/Found (.+) tuner/))) { status.tuner = m[1]; }
  else if (/ERROR|failed|No supported devices/i.test(line)) { status.error = line; pubStatus(); broadcast("log", line); }
  else broadcast("log", line);
}

function lineReader(stream, fn) {
  let buf = "";
  stream.setEncoding("utf8");
  stream.on("data", (d) => { buf += d; let i; while ((i = buf.indexOf("\n")) >= 0) { fn(buf.slice(0, i)); buf = buf.slice(i + 1); } });
}

// ===== نبضات الحزم (ملف ook يكتبه rtl_433) =====
// كل حزمة: ;received <وقت> ثم ;fsk|;ook N pulses ثم ;freq1 ;freq2 ;rssi ;snr ;noise ثم أزواج "نبضة فجوة" بالميكروثانية ثم ;end
let pulsePos = 0, pulseBuf = "", pkt = null, pktN = 0;
const packets = [];          // آخر الحزم الكبيرة (للربط مع الإطارات)

function readPulses() {
  if (!existsSync(PULSE_FILE)) return;
  let size; try { size = statSync(PULSE_FILE).size; } catch { return; }
  if (size < pulsePos) { pulsePos = 0; pulseBuf = ""; pkt = null; }     // ملف جديد
  if (size === pulsePos) return;
  const len = Math.min(size - pulsePos, 4 * 1024 * 1024);
  const buf = Buffer.alloc(len);
  let fd; try { fd = openSync(PULSE_FILE, "r"); readSync(fd, buf, 0, len, pulsePos); } catch { return; } finally { if (fd !== undefined) closeSync(fd); }
  pulsePos += len;
  pulseBuf += buf.toString("latin1");
  let i;
  while ((i = pulseBuf.indexOf("\n")) >= 0) { pulseLine(pulseBuf.slice(0, i).trim()); pulseBuf = pulseBuf.slice(i + 1); }
  if (size > PULSE_MAX && child) { broadcast("log", "ملف النبضات كبر — إعادة تشغيل rtl_433"); restart(); }
}

function pulseLine(l) {
  if (!l) return;
  if (l.startsWith(";received")) { pkt = { received: l.slice(10).trim(), d: [] }; return; }
  if (!pkt) return;
  let m;
  if ((m = l.match(/^;(fsk|ook) (\d+) pulses/))) { pkt.mod = m[1].toUpperCase(); pkt.count = +m[2]; return; }
  if ((m = l.match(/^;(freq1|freq2|rssi|snr|noise) (-?[\d.]+)/))) { pkt[m[1]] = +m[2]; return; }
  if (l === ";end") { onPacket(pkt); pkt = null; return; }
  if (l[0] === ";") return;
  const [p, g] = l.split(/\s+/).map(Number);
  if (pkt.d.length < 4000 && Number.isFinite(p)) pkt.d.push(p, Number.isFinite(g) ? g : 0);
}

function onPacket(p) {
  status.packets++;
  if (!p.count || p.count < cfg.minPulses) return;        // نبضات ضجيج قصيرة
  // ضجيج الموالف: نبضات كثيرة لكن قصيرة جداً (وسيط المدد أقل من 20 µs)
  const ds = p.d.filter((v) => v > 0).sort((a, b) => a - b);
  if (!ds.length || ds[Math.floor(ds.length / 2)] < 20) return;
  p.n = ++pktN; p.t = Date.now(); p.decoded = false;
  if (p.freq1) p.freq1 = p.freq1 / 1e6;
  if (p.freq2) p.freq2 = p.freq2 / 1e6;
  // إطار مفكوك وصل قبل أن تُكتب الحزمة في الملف
  for (const f of recent.slice(-20)) if (!f._pk && near(f, p)) { f._pk = p.n; f._pulses = pulsesOf(p); p.decoded = true; broadcast("link", { rx: f._rx, model: f.model, id: f.id, pk: p.n, pulses: f._pulses }); }
  packets.push(p); if (packets.length > 300) packets.shift();
  // ننتظر قليلاً: إن لم يفكها أي مفكك فهي مجهولة
  setTimeout(() => {
    if (p.decoded) return;
    status.unknown++;
    const u = { n: p.n, t: p.t, received: p.received, mod: p.mod, count: p.count, freq1: p.freq1, freq2: p.freq2, rssi: p.rssi, snr: p.snr, noise: p.noise, d: p.d };
    unknowns.push(u); if (unknowns.length > 200) unknowns.shift();
    log("unknown-" + day() + ".jsonl", u);
    broadcast("unknown", u);
  }, 2500);
}

const pulsesOf = (p) => ({ mod: p.mod, count: p.count, d: p.d });

// الإطار والحزمة نفس الإشارة: نفس التردد تقريباً وخلال ثوانٍ
function near(f, p) {
  if (Math.abs((f._rx || 0) - p.t) > 4000) return false;
  if (f.freq1 == null || p.freq1 == null) return true;
  return Math.abs(f.freq1 - p.freq1) < 0.003;
}
function matchPacket(f) {
  for (let i = packets.length - 1; i >= 0; i--) { const p = packets[i]; if (!p.decoded && near(f, p)) return p; }
  for (let i = packets.length - 1; i >= 0; i--) { const p = packets[i]; if (near(f, p)) return p; }   // نفس الحزمة فكها مفككان
  return null;
}
setInterval(readPulses, 300);

// التردد الحالي: rtl_433 لا يطبع عند التنقل، فنحسبه من جدول المسح (يبدأ بأول تردد عند التشغيل)
setInterval(() => {
  if (!status.running) return;
  const freqs = cfg.scan.length > 1 ? cfg.scan : [cfg.freq];
  const f = freqs[Math.floor((Date.now() - startedAt) / 1000 / cfg.hop) % freqs.length].replace("M", "");
  if (f !== status.tuned) { status.tuned = f; pubStatus(); }
}, 1000);

// ===== تشغيل rtl_433 =====
function start() {
  if (!existsSync(EXE)) { status.error = "rtl_433 غير موجود: " + EXE; pubStatus(); return; }
  status.error = ""; startedAt = Date.now();
  pulsePos = 0; pulseBuf = ""; pkt = null;
  child = spawn(EXE, args(), { cwd: dirname(EXE), windowsHide: true });
  status.running = true; pubStatus();
  lineReader(child.stdout, onLine);
  lineReader(child.stderr, onLine);
  child.on("exit", (code) => {
    status.running = false; child = null; pubStatus();
    if (stopping) return;
    const quick = Date.now() - startedAt < 5000;          // أبطأ إذا كان ينهار فور بدئه
    broadcast("log", `rtl_433 توقف (${code}) — إعادة التشغيل`);
    setTimeout(start, quick ? 3000 : 500);
  });
}

function restart() {
  if (child) { child.removeAllListeners("exit"); child.on("exit", () => { status.running = false; setTimeout(start, 800); }); child.kill(); }
  else start();
}

// ===== جهاز ESP32 على المنفذ التسلسلي (للمقارنة) =====
// R3 و DEV يطبعان "[RF] {json rtl_433}". V3 Receiver يطبع {"t":"P","id":..,"k":kPa,"c":°C,"r":rssi} بعد الأمر "log on".
let serialProc = null;
const PS = "powershell.exe";

function listPorts() {
  return new Promise((resolve) => {
    const p = spawn(PS, ["-NoProfile", "-Command", "Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match '\\(COM\\d+\\)' } | ForEach-Object { $_.Name }"], { windowsHide: true });
    let out = ""; p.stdout.on("data", (d) => (out += d));
    p.on("exit", () => resolve(out.split(/\r?\n/).map((s) => s.trim()).filter(Boolean).map((name) => ({ port: (name.match(/\((COM\d+)\)/) || [])[1], name })).filter((x) => x.port)));
    p.on("error", () => resolve([]));
  });
}

function espPacket(line) {
  const i = line.indexOf("{"), k = line.lastIndexOf("}");
  if (i < 0 || k < i) return null;
  let j; try { j = JSON.parse(line.slice(i, k + 1)); } catch { return null; }
  if (j.t === "P" && j.id) return { id: String(j.id), kPa: j.k != null ? +j.k : null, temp: j.c != null ? +j.c : null, rssi: j.r ?? null, protocol: j.p, model: null, src: "V3" };
  if (j.id != null && (j.model || j.type)) {
    const kPa = j.pressure_kPa ?? (j.pressure_PSI != null ? j.pressure_PSI * 6.894757 : j.pressure_bar != null ? j.pressure_bar * 100 : null);
    return { id: String(j.id), kPa, temp: j.temperature_C ?? null, rssi: j.rssi ?? null, protocol: j.protocol, model: j.model, src: line.startsWith("[RF-REJ]") ? "rejected" : "RF" };
  }
  return null;
}

function openSerial(port) {
  closeSerial();
  const ps = `$p = New-Object System.IO.Ports.SerialPort '${port}', 115200, 'None', 8, 'One'; $p.DtrEnable = $false; $p.RtsEnable = $false; $p.ReadTimeout = 1000; $p.NewLine = "\`n";
try { $p.Open() } catch { [Console]::Out.WriteLine('!ERR ' + $_.Exception.Message); exit 1 }
[Console]::Out.WriteLine('!OPEN'); $p.WriteLine('log on')
while ($true) { try { $l = $p.ReadLine(); [Console]::Out.WriteLine($l); [Console]::Out.Flush() } catch [System.TimeoutException] { } }`;
  serialProc = spawn(PS, ["-NoProfile", "-Command", ps], { windowsHide: true });
  status.serial = { port, open: false, packets: 0 }; pubStatus();
  lineReader(serialProc.stdout, (l) => {
    l = l.replace(/\r$/, "");
    if (l === "!OPEN") { status.serial.open = true; pubStatus(); return; }
    if (l.startsWith("!ERR")) { status.serial.error = l.slice(5); pubStatus(); return; }
    const p = espPacket(l);
    if (p) { p._rx = Date.now(); status.serial.packets++; log("esp-" + day() + ".jsonl", p); broadcast("esp", p); }
    else if (l.trim()) broadcast("esplog", l.slice(0, 300));
  });
  serialProc.on("exit", () => { if (status.serial && status.serial.port === port) { status.serial.open = false; pubStatus(); } serialProc = null; });
}
function closeSerial() { if (serialProc) { serialProc.removeAllListeners("exit"); serialProc.kill(); serialProc = null; } status.serial = null; pubStatus(); }

// ===== الإطارات المثبّتة (للمتابعة) =====
// تُحفظ في pins.json بجانب الخادم: { "<model>/<id>": { model, id, name, pos, added } }
const PINS_FILE = join(HERE, "pins.json");
const POS = ["", "FL", "FR", "RL", "RR", "SP"];
let pins = {};
try { pins = JSON.parse(readFileSync(PINS_FILE, "utf8")); } catch { pins = {}; }
function savePins() { try { writeFileSync(PINS_FILE, JSON.stringify(pins, null, 1)); } catch { /* */ } broadcast("pins", pins); }

// ===== السجلات (للإعادة) =====
const LOG_RE = /^(?:(unknown|esp)-)?(\d{4}-\d{2}-\d{2})\.jsonl$/;
function listLogs() {
  const days = {};
  for (const f of readdirSync(LOG_DIR)) {
    const m = f.match(LOG_RE); if (!m) continue;
    const d = (days[m[2]] ||= { day: m[2], frames: 0, unknown: 0, esp: 0 });
    const n = readFileSync(join(LOG_DIR, f), "utf8").split("\n").filter(Boolean).length;
    d[m[1] || "frames"] = n;
  }
  return Object.values(days).sort((a, b) => b.day.localeCompare(a.day));
}

// ===== HTTP =====
mkdirSync(LOG_DIR, { recursive: true });
const PAGE = join(HERE, "index.html");
const json = (res, data, code = 200) => { res.writeHead(code, { "content-type": "application/json; charset=utf-8", "cache-control": "no-store" }); res.end(JSON.stringify(data)); };
const body = (req) => new Promise((resolve) => { let b = ""; req.on("data", (d) => { b += d; if (b.length > 4000) req.destroy(); }); req.on("end", () => { try { resolve(JSON.parse(b || "{}")); } catch { resolve(null); } }); });

createServer(async (req, res) => {
  const url = new URL(req.url, "http://x");
  const p = url.pathname;
  if (p === "/") {
    res.writeHead(200, { "content-type": "text/html; charset=utf-8", "cache-control": "no-store" });
    return res.end(readFileSync(PAGE));
  }
  if (p === "/events") {
    res.writeHead(200, { "content-type": "text/event-stream", "cache-control": "no-store", connection: "keep-alive" });
    res.write(`event: status\ndata: ${JSON.stringify({ ...status, cfg })}\n\n`);
    res.write(`event: pins\ndata: ${JSON.stringify(pins)}\n\n`);
    res.write(`event: history\ndata: ${JSON.stringify({ frames: recent, unknowns })}\n\n`);
    clients.add(res);
    req.on("close", () => clients.delete(res));
    return;
  }
  if (p === "/config" && req.method === "POST") {
    const b = await body(req); if (!b) return json(res, { error: "bad json" }, 400);
    if (FREQS.includes(b.freq)) cfg.freq = b.freq;
    if (Array.isArray(b.scan)) cfg.scan = b.scan.filter((f) => FREQS.includes(f)).slice(0, 4);
    if (Number.isInteger(b.hop) && b.hop >= 5 && b.hop <= 600) cfg.hop = b.hop;
    if (["250k", "1000k", "1024k"].includes(b.rate)) cfg.rate = b.rate;
    if (b.gain === "auto" || (/^\d{1,2}(\.\d)?$/.test(String(b.gain)) && Number(b.gain) <= 50)) cfg.gain = String(b.gain);
    if (typeof b.all === "boolean") cfg.all = b.all;
    if (Number.isInteger(b.minPulses) && b.minPulses >= 8 && b.minPulses <= 500) cfg.minPulses = b.minPulses;
    restart();
    return json(res, cfg);
  }
  if (p === "/pins" && req.method === "POST") {
    const b = await body(req); if (!b) return json(res, { error: "bad json" }, 400);
    const model = String(b.model ?? "").slice(0, 60), id = String(b.id ?? "").slice(0, 40), k = `${model}/${id}`;
    if (!model || !id) return json(res, { error: "model and id required" }, 400);
    if (b.remove) delete pins[k];
    else pins[k] = { model, id, name: String(b.name ?? pins[k]?.name ?? "").slice(0, 40), pos: POS.includes(b.pos) ? b.pos : pins[k]?.pos || "", added: pins[k]?.added || Date.now() };
    savePins();
    return json(res, pins);
  }
  if (p === "/ports") return json(res, await listPorts());
  if (p === "/serial" && req.method === "POST") {
    const b = await body(req); if (!b) return json(res, { error: "bad json" }, 400);
    if (b.port && /^COM\d{1,3}$/.test(b.port)) openSerial(b.port); else closeSerial();
    return json(res, status.serial);
  }
  if (p === "/logs") return json(res, listLogs());
  const lm = p.match(/^\/logs\/((?:(?:unknown|esp)-)?\d{4}-\d{2}-\d{2}\.jsonl)$/);
  if (lm && existsSync(join(LOG_DIR, lm[1]))) {
    res.writeHead(200, { "content-type": "application/x-ndjson; charset=utf-8", "cache-control": "no-store" });
    return createReadStream(join(LOG_DIR, lm[1])).pipe(res);
  }
  res.writeHead(404); res.end();
}).listen(PORT, "127.0.0.1", () => {
  console.log(`TPMS live: http://127.0.0.1:${PORT}`);
  start();
});

setInterval(() => broadcast("ping", Date.now()), 15000);
for (const s of ["SIGINT", "SIGTERM"]) process.on(s, () => { stopping = true; if (child) child.kill(); closeSerial(); process.exit(0); });
