/*
  เครื่องจ่ายยาจำลอง: ทำตัวเหมือน ESP32-S3 CAM + บอร์ดหลัก
  ใช้ทดสอบเว็บแอปโดยไม่ต้องมีฮาร์ดแวร์

    cd simulator && npm install && npm start
    แล้วในเว็บแอป แท็บ SETTING ใส่ที่อยู่ ws://localhost:81 กด "ทดสอบเชื่อมต่อ"

  ตัวเลือก:
    PORT=8081 npm start          เปลี่ยนพอร์ต
    TAKE_AFTER=10 npm start      หยิบยาอัตโนมัติหลังจ่ายกี่วินาที (0 = ไม่หยิบ ใช้ปุ่ม t แทน)
    REMIND=300                   เปิดเพลงซ้ำทุกกี่วินาทีถ้ายายังอยู่ (เครื่องจริง 300)
    NO_PILL=1                    จำลองว่าเซนเซอร์ไม่พบยาหลังดัน
    CAM_FAIL=1                   จำลองว่ากล้องเสีย

  ปุ่มในเทอร์มินัล:  t = หยิบยาออกจากถาด   p = วางยากลับ   q = ออก
*/
const { WebSocketServer } = require("ws");

const PORT = +(process.env.PORT || 81);
const TAKE_AFTER = +(process.env.TAKE_AFTER ?? 10);
const REMIND = +(process.env.REMIND || 300);
const MAX_RINGS = 3;
const MISSED_MS = 60 * 60 * 1000;
const TEST_TIMEOUT_MS = 2 * 60 * 1000;
const NO_PILL = process.env.NO_PILL === "1";
const CAM_FAIL = process.env.CAM_FAIL === "1";

const wss = new WebSocketServer({ port: PORT });
let clockOffset = 0;                 // เวลาเครื่อง = เวลาคอม + offset (ตั้งจากคำสั่ง time)
let floors = [];                     // [{date, slots:[{on,h,m,done}]}]  index = floor-1
let cur = { f: 1, s: 1 };
let pill = false;
let dose = null;                     // {f,s,mode,scheduled,start,lastRing,rings,timer}
let busy = Promise.resolve();

const now = () => new Date(Date.now() + clockOffset);
const two = n => String(n).padStart(2, "0");
const isoDate = d => `${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())}`;
const hms = d => `${two(d.getHours())}:${two(d.getMinutes())}:${two(d.getSeconds())}`;
const sleep = ms => new Promise(r => setTimeout(r, ms));

function send(o) {
  if (process.env.DROP_STEPS && (o.type === "dose" || o.type === "test")) return;   // ทดสอบ: จำลองข้อความทีละขั้นหาย
  const s = JSON.stringify(o);
  for (const c of wss.clients) if (c.readyState === 1) c.send(s);
  const short = o.img ? { ...o, img: o.img.slice(0, 40) + "…" } : o;
  console.log("→ เว็บ", JSON.stringify(short));
}
const log = msg => send({ type: "log", msg });

// ภาพจำลองจากกล้อง (SVG) ให้เห็นว่าเป็นภาพตอนจ่ายหรือตอนหยิบ
function photo(f, s, phase) {
  if (CAM_FAIL) return send({ type: "photo_error", floor: f, slot: s, phase, msg: "กล้องไม่พร้อม (จำลอง)" });
  const base = phase.replace(/^test_/, "");
  const label = { dispensed: "ยาลงถาดแล้ว", taken: "หยิบยาแล้ว", manual: "ถ่ายจากเว็บ", test: "ทดสอบกล้อง" }[base] || phase;
  const bg = { dispensed: "#ffc928", taken: "#16875a", manual: "#1546b8", test: "#7a3cc4" }[base] || "#555";
  const svg = `<svg xmlns="http://www.w3.org/2000/svg" width="640" height="480"><rect width="640" height="480" fill="${bg}"/>` +
    `<text x="320" y="200" font-size="48" text-anchor="middle" fill="#fff" font-family="sans-serif">ชั้น ${f} · ช่อง ${s}</text>` +
    `<text x="320" y="280" font-size="40" text-anchor="middle" fill="#fff" font-family="sans-serif">${label}</text>` +
    `<text x="320" y="350" font-size="28" text-anchor="middle" fill="#fff" font-family="monospace">${hms(now())} (จำลอง)</text>` +
    (phase === "dispensed" ? `<circle cx="320" cy="420" r="26" fill="#fff"/>` : "") + `</svg>`;
  send({ type: "photo", floor: f, slot: s, phase, at: Date.now(),
         img: "data:image/svg+xml;base64," + Buffer.from(svg).toString("base64") });
}

async function moveTo(f, s) {
  cur = { f, s };
  send({ floor: f, slot: s, state: "moving" });
  await sleep(1200);
  send({ floor: f, slot: s, state: "ready" });
}
async function pushPill() {
  send({ floor: cur.f, slot: cur.s, state: "dispensing" });
  await sleep(1200);
  send({ floor: cur.f, slot: cur.s, state: "ready" });
}

function ring() {
  dose.rings++;
  dose.lastRing = Date.now();
  console.log(`♪ เล่นเพลงเตือน ครั้งที่ ${dose.rings} (ชั้น ${dose.f} ช่อง ${dose.s})`);
}

// ความคืบหน้างานล่าสุด แนบไปกับ status (เหมือนบอร์ดจริง): o ผ่าน x ไม่ผ่าน r กำลังทำ w รอ - ข้าม
let job = null;
function jobStep(step, ok) {
  if (step === "start") { job = { type: dose.scheduled ? "dose" : "test", id: Date.now(), floor: dose.f, slot: dose.s, st: "rwwwwww".split(""), done: false, ok: false }; return; }
  if (!job) return;
  const c = ok ? "o" : "x", st = job.st;
  if (step === "move") { st[0] = c; st[1] = "r"; }
  else if (step === "push") { st[1] = c; st[2] = "r"; }
  else if (step === "pill") { st[2] = c; if (ok) st[3] = "r"; }
  else if (step === "ring") { st[4] = "o"; if (st[2] === "o" && (st[5] === "w" || st[5] === "r")) st[5] = "r"; }
  else if (step === "taken") { st[5] = c; if (ok) st[6] = "r"; }
  else if (step === "done") { job.done = true; job.ok = ok; for (let i = 0; i < 7; i++) if (st[i] === "w") st[i] = "-"; }
}
const testStep = (step, ok, msg) => {
  if (dose && (dose.mode === "test" || dose.scheduled)) jobStep(step, ok);
  // ทดสอบ -> "test" (หน้า SETTING) · มื้อยาตามตาราง -> "dose" (หน้า START) เหมือนบอร์ดจริง
  if (dose && (dose.mode === "test" || dose.scheduled))
    send({ type: dose.scheduled ? "dose" : "test", floor: dose.f, slot: dose.s, step, ok, ...(msg ? { msg } : {}) });
};
const phaseOf = p => (dose && dose.scheduled ? p : "test_" + p);

async function startDose(f, s, mode) {
  if (dose) {
    clearTimeout(dose.timer);
    testStep("taken", false, "ถูกแทรกด้วยคำสั่งใหม่"); testStep("done", false);
    log(`ปิดงานชั้น ${dose.f} ช่อง ${dose.s} เพราะมีงานใหม่`);
  }
  dose = { f, s, mode, scheduled: mode === "scheduled", start: 0, lastRing: 0, rings: 0, active: false };
  testStep("start", true);
  await moveTo(f, s); testStep("move", true);
  await pushPill(); testStep("push", true);
  if (dose.scheduled) floors[f - 1].slots[s - 1].done = "dispensed";
  dose.start = Date.now();
  await sleep(500);
  pill = !NO_PILL;
  if (pill) {
    photo(f, s, phaseOf("dispensed"));
    log(`ยาลงถาดแล้ว ชั้น ${f} ช่อง ${s}`);
    testStep("pill", true, "ค่าเซนเซอร์ 640");
  } else {
    log(`เซนเซอร์ไม่พบยาในถาด ชั้น ${f} ช่อง ${s} ตรวจช่องยา/เซนเซอร์`);
    testStep("pill", false, "ไม่พบยาภายใน 5 วินาที (ค่าเซนเซอร์ 3480)");
  }
  if (mode === "test") {
    testStep("ring", true); ring();
    if (!pill) { testStep("taken", false, "ข้าม เพราะไม่พบยาในถาด"); testStep("done", false); dose = null; return; }
  } else if (dose.scheduled) { testStep("ring", true); ring(); }
  dose.active = true;
  if (TAKE_AFTER > 0 && pill) dose.timer = setTimeout(() => { pill = false; }, TAKE_AFTER * 1000);
}

function tick() {
  const n = now();
  // ติดตามมื้อปัจจุบัน
  if (dose && dose.active) {
    if (!pill) {
      if (dose.scheduled) {
        send({ type: "taken", floor: dose.f, slot: dose.s, at: `${isoDate(n)}T${hms(n)}` });
        floors[dose.f - 1].slots[dose.s - 1].done = "taken";
      } else log(`หยิบยาออกจากถาดแล้ว (ทดสอบ) ชั้น ${dose.f} ช่อง ${dose.s}`);
      photo(dose.f, dose.s, phaseOf("taken"));
      testStep("taken", true); testStep("done", true);
      dose = null;
    } else if (dose.mode === "test" && Date.now() - dose.start >= TEST_TIMEOUT_MS) {
      testStep("taken", false, "ไม่ได้หยิบยาภายใน 2 นาที"); testStep("done", false);
      dose = null;
    } else if (dose.scheduled && dose.rings < MAX_RINGS && Date.now() - dose.lastRing >= REMIND * 1000) {
      log(`ยังไม่ได้หยิบยา เตือนครั้งที่ ${dose.rings + 1}`);
      testStep("ring", true, `เตือนครั้งที่ ${dose.rings + 1}`);
      ring();
    } else if (Date.now() - dose.start >= MISSED_MS) {
      log(`ไม่ได้รับยา ชั้น ${dose.f} ช่อง ${dose.s}`);
      testStep("taken", false, "ไม่ได้หยิบยาภายใน 60 นาที"); testStep("done", false);
      dose = null;
    }
  }
  // ถึงเวลาจ่าย?
  const today = isoDate(n), nowMin = n.getHours() * 60 + n.getMinutes();
  floors.forEach((fl, fi) => {
    if (!fl || fl.date !== today) return;
    fl.slots.forEach((sl, si) => {
      if (!sl.on || sl.done) return;
      const due = sl.h * 60 + sl.m;
      if (nowMin >= due && nowMin <= due + 2) {
        sl.done = "busy";
        busy = busy.then(() => startDose(fi + 1, si + 1, "scheduled"));
      } else if (nowMin > due + 2) {
        sl.done = "missed";
      }
    });
  });
}

function applySchedule(data) {
  const old = floors;
  floors = [];
  let days = 0, count = 0;
  for (const fo of data?.floors || []) {
    if (fo.floor < 1 || fo.floor > 7) continue;
    const prev = old.find(x => x && x.date === fo.date);
    floors[fo.floor - 1] = {
      date: fo.date,
      slots: Array.from({ length: 6 }, (_, i) => {
        const so = (fo.slots || []).find(x => x.slot === i + 1) || {};
        const [h, m] = (so.time || "0:0").split(":").map(Number);
        const on = !!so.on && !!so.time;
        if (on) count++;
        const p = prev?.slots[i];
        const done = p && p.on === on && p.h === h && p.m === m ? p.done : null;
        return { on, h, m, done };
      }),
    };
    days++;
  }
  log(`รับตารางเวลา ${days} วัน ${count} มื้อแล้ว`);
}

function handle(o) {
  const f = o.floor | 0, s = o.slot | 0, ok = f >= 1 && f <= 7 && s >= 1 && s <= 6;
  switch (o.cmd) {
    case "time": {
      const t = new Date(o.y, o.mo - 1, o.d, o.h, o.mi, o.s);
      clockOffset = t - Date.now();
      log(`ตั้งเวลาเครื่องตามเว็บแล้ว ${hms(now())}`);
      break;
    }
    case "schedule": applySchedule(o.data); break;
    case "goto": if (ok) busy = busy.then(() => moveTo(f, s)); break;
    case "dispense": if (ok) busy = busy.then(() => startDose(f, s, "manual")); break;
    case "test":
      if (ok) busy = busy.then(() => startDose(f, s, "test"));
      else log("คำสั่ง test ต้องระบุชั้น 1-7 และช่อง 1-6");
      break;
    case "cancel":
      if (dose && !dose.scheduled) {
        clearTimeout(dose.timer);
        if (dose.mode === "test") { testStep("taken", false, "ยกเลิกการทดสอบ"); testStep("done", false); }
        log("ยกเลิกแล้ว"); dose = null;
      }
      break;
    case "capture": photo(f, s, o.phase || "manual"); break;
    case "calibrate": log(`จำค่าเซนเซอร์ (${o.state || "empty"}) = ${pill ? 2400 : 300} (จำลอง)`); break;
    case "ir": log(`ค่าเซนเซอร์ตรวจยา = ${pill ? 640 : 3480} (${pill ? "มียา" : "ไม่มียา"})`); break;
    case "stop": console.log("■ หยุดเพลง"); break;
    default: log(`ไม่รู้จักคำสั่ง ${o.cmd}`);
  }
}

wss.on("connection", (ws, req) => {
  console.log("เว็บเชื่อมต่อจาก", req.socket.remoteAddress);
  ws.send(JSON.stringify({ type: "log", msg: "กล้อง: เชื่อมต่อเครื่องจ่ายยาแล้ว (จำลอง)" }));
  ws.on("message", buf => {
    let o;
    try { o = JSON.parse(buf.toString()); } catch { return; }
    console.log("← เว็บ", JSON.stringify(o).slice(0, 200));
    handle(o);
  });
});

setInterval(() => send({ type: "status", rtc: hms(now()), floor: cur.f, slot: cur.s, pill, ir: pill ? 640 : 3480,
  ...(job ? { job: { ...job, st: job.st.join("") } } : {}) }), 2000);
setInterval(tick, 1000);

if (process.stdin.isTTY) {
  process.stdin.setRawMode(true);
  process.stdin.on("data", k => {
    k = k.toString();
    if (k === "t") { pill = false; console.log("(หยิบยาออกจากถาด)"); }
    if (k === "p") { pill = true; console.log("(วางยาในถาด)"); }
    if (k === "q" || k === "\u0003") process.exit(0);
  });
}
console.log(`เครื่องจ่ายยาจำลองพร้อมที่ ws://localhost:${PORT}  (t = หยิบยา, p = วางยา, q = ออก)`);
