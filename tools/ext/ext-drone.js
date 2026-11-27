/* ══════════════════════════════════════════════════════════════════
   ext-drone.js — Blocky2ino 擴展板「✈ 無人機任務板」
   ------------------------------------------------------------------
   給非工程背景學員：在 2D 空拍地圖上用積木排無人機任務。
   機載相機會從地圖上裁出無人機正下方的畫面，真的交給 YOLO 偵測。

   載入方式（B2iTool.html 檔尾「預留位置」）：
       <script src="ext/ext-drone.js"></script>
   雲端（GAS）版要改用絕對網址，例如 https://你的帳號.github.io/…/tools/ext/ext-drone.js

   檔案位置（相對於本檔）：
       ../../素材/地圖/*.png / *.jpg    任務地圖；同名 .json 是答案檔（可選）
       ../assets/models/        yolov8n_320.onnx、yolov8n.onnx

   飛行指令照 MAVLink 的概念命名（takeoff／goto／loiter／RTL／land），
   程式碼窗格顯示「C++ 風格」「Python（pymavlink 風格）」的示意程式，方便日後接 SITL 或實機。
   ══════════════════════════════════════════════════════════════════ */
(function () {
'use strict';
if (!window.B2iBoard) { console.error('[ext-drone] 找不到 B2iBoard API'); return; }

var BOARD_ID = 'drone';
var SCRIPT_BASE = (function () {
  var s = document.currentScript;
  if (s && s.src) return s.src.slice(0, s.src.lastIndexOf('/') + 1);
  return new URL('ext/', location.href).href;
})();
var MAP_BASE = new URL('../../素材/地圖/', SCRIPT_BASE).href;
var LOCAL_ASSETS = new URL('../assets/', SCRIPT_BASE).href;
var ASSET_BASE_DEFAULT = 'https://chaochonyang.github.io/pi-sim-assets/';
var ASSET_FALLBACK = {
  'ort/ort.wasm.min.js': ['https://cdn.jsdelivr.net/npm/onnxruntime-web@1.17.3/dist/ort.wasm.min.js'],
  'models/yolov8n.onnx': ['https://raw.githubusercontent.com/Hyuto/yolov8-onnxruntime-web/master/public/model/yolov8n.onnx']
};

var MAPS = [
  { id: 'C0', file: 'C0_公園.jpg', name: 'C0 社區公園（練習）', width_m: 55, home: [4, 4] },
  { id: 'C1', file: 'C1_河岸搜救.jpg', name: 'C1 河岸搜救', width_m: 50, home: [4, 4] },
  { id: 'C2', file: 'C2_農田巡檢.jpg', name: 'C2 農田巡檢', width_m: 45, home: [4, 4] },
  { id: 'C3', file: 'C3_停車場.jpg', name: 'C3 停車場計數', width_m: 50, home: [4, 4] },
  { id: 'TMP', file: 'TMP_暫時地圖.png', name: '暫時地圖（開發用）', width_m: 40, home: [4, 4] }
];

var CLASSES = [['人', 'person'], ['汽車', 'car'], ['卡車', 'truck'], ['公車', 'bus'], ['機車', 'motorcycle'], ['腳踏車', 'bicycle'], ['船', 'boat'], ['傘', 'umbrella'], ['任何東西', 'any']];
var SYN = { person: ['person', 'people', 'pedestrian'], car: ['car', 'van'], truck: ['truck'], bus: ['bus'], motorcycle: ['motorcycle', 'motor'], bicycle: ['bicycle'], boat: ['boat'], umbrella: ['umbrella'] };
var ZH = {}; CLASSES.forEach(function (c) { ZH[c[1]] = c[0]; }); ZH.people = '人'; ZH.pedestrian = '人'; ZH.van = '廂型車';
var COLORS = [['黃褐色（枯黃）', 'tan'], ['褐色（泥水）', 'brown'], ['綠色', 'green'], ['藍色（水）', 'blue'], ['白色', 'white']];
var COCO = ['person','bicycle','car','motorcycle','airplane','bus','train','truck','boat','traffic light','fire hydrant','stop sign','parking meter','bench','bird','cat','dog','horse','sheep','cow','elephant','bear','zebra','giraffe','backpack','umbrella','handbag','tie','suitcase','frisbee','skis','snowboard','sports ball','kite','baseball bat','baseball glove','skateboard','surfboard','tennis racket','bottle','wine glass','cup','fork','knife','spoon','bowl','banana','apple','sandwich','orange','broccoli','carrot','hot dog','pizza','donut','cake','chair','couch','potted plant','bed','dining table','toilet','tv','laptop','mouse','remote','keyboard','cell phone','microwave','oven','toaster','sink','refrigerator','book','clock','vase','scissors','teddy bear','hair drier','toothbrush'];

var FOV = 60 * Math.PI / 180;      // 相機水平視角
var CLIMB = 2;                     // 升降速度 m/s
var BAT_RATE = 0.35;               // 空中每秒耗電 %
var ALT_MIN = 2, ALT_MAX = 60;
var MATCH_R = 3;                   // 同一個目標的判定距離（公尺）

/* ── 狀態 ── */
var D = {
  x: 4, y: 4, alt: 0, hd: 0, bat: 100, speed: 5, flying: false, mode: '待命',
  trail: [], pins: [], handled: [], log: [],
  map: null, img: null, ppm: 48, wm: 40, hm: 22.5, answers: null, showAns: false,
  conf: 0.25, rate: 1, editAns: false, ansCls: 'person',
  camDets: [], camPose: null, flightT: 0, warned: {}, result: null, mouse: null
};
var root = null, mapCv = null, camCv = null, camWork = document.createElement('canvas'), rafId = 0, autoTimer = 0;
var saved = null;

function $(id) { return (window.BD || document).getElementById(id); }
function esc(s) { return String(s).replace(/[&<>"]/g, function (c) { return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]; }); }
function r1(v) { return Math.round(v * 10) / 10; }
function zhc(c) { return ZH[c] || c; }
function active() { return B2iBoard.active === BOARD_ID; }
function fmtT(s) { s = Math.round(s); return Math.floor(s / 60) + ':' + String(s % 60).padStart(2, '0'); }

/* ══════════════════════════════════════════════════════════════════
   1. YOLO（ONNX Runtime Web，和 ai_lab.html 相同）
   ══════════════════════════════════════════════════════════════════ */
var Y = { model: null, loading: null, chain: Promise.resolve(), status: '尚未載入', custom: null };
function assetURLs(rel) {
  var list = [];
  if (location.protocol !== 'file:' || LOCAL_ASSETS.indexOf('file:') !== 0) list.push(LOCAL_ASSETS + rel);
  list.push(ASSET_BASE_DEFAULT + rel);
  return list.concat(ASSET_FALLBACK[rel] || []);
}
function loadScript(rel, check) {
  var urls = assetURLs(rel), i = 0;
  return new Promise(function (res, rej) {
    (function next() {
      if (i >= urls.length) return rej(new Error('無法載入 ' + rel));
      var u = urls[i++], s = document.createElement('script'); s.src = u;
      s.onload = function () { if (check && !check()) { s.remove(); next(); } else res(u); };
      s.onerror = function () { s.remove(); next(); };
      document.head.appendChild(s);
    })();
  });
}
async function fetchAsset(rel) {
  var urls = assetURLs(rel), last;
  for (var i = 0; i < urls.length; i++) {
    try { var r = await fetch(urls[i], { mode: 'cors' }); if (!r.ok) throw new Error('HTTP ' + r.status); return new Uint8Array(await r.arrayBuffer()); }
    catch (e) { last = e; }
  }
  throw new Error('下載失敗：' + rel + (last ? '（' + last.message + '）' : ''));
}
function readMeta(bytes) {
  var txt = new TextDecoder('latin1').decode(bytes.subarray(Math.max(0, bytes.length - 65536))), meta = {};
  var nm = txt.match(/\{0: '[\s\S]*?'\}/), m, re = /(\d+): '([^']*)'/g;
  if (nm) { meta.names = []; while ((m = re.exec(nm[0]))) meta.names[+m[1]] = m[2]; }
  var sz = txt.match(/imgsz[\s\S]{0,6}\[(\d+), (\d+)\]/); if (sz) meta.size = +sz[1];
  return meta;
}
async function createModel(bytes, label) {
  if (typeof ort === 'undefined') {
    var u = await loadScript('ort/ort.wasm.min.js', function () { return typeof ort !== 'undefined'; });
    ort.env.wasm.wasmPaths = u.slice(0, u.lastIndexOf('/') + 1); ort.env.wasm.numThreads = 1;
  }
  var session = await ort.InferenceSession.create(bytes, { executionProviders: ['wasm'], graphOptimizationLevel: 'all' });
  var meta = readMeta(bytes), sizes = [meta.size, 320, 640].filter(function (v, i, a) { return v && a.indexOf(v) === i; }), size = 0, dims;
  for (var i = 0; i < sizes.length && !size; i++) {
    try { var o = await session.run({ [session.inputNames[0]]: new ort.Tensor('float32', new Float32Array(3 * sizes[i] * sizes[i]), [1, 3, sizes[i], sizes[i]]) }); dims = o[session.outputNames[0]].dims; size = sizes[i]; } catch (e) { /* 試下一個尺寸 */ }
  }
  if (!size) throw new Error('模型格式不支援');
  var nc = dims[1] - 4;
  var names = meta.names && meta.names.length === nc ? meta.names : (nc === 80 ? COCO : Array.from({ length: nc }, function (_, i) { return 'class' + i; }));
  return { session: session, size: size, names: names, label: label };
}
function loadYolo() {
  if (!Y.loading) Y.loading = (async function () {
    setYStatus('AI 模型下載中…');
    var bytes, label;
    try { bytes = await fetchAsset('models/yolov8n_320.onnx'); label = 'YOLOv8n（輸入 320）'; }
    catch (e) { bytes = await fetchAsset('models/yolov8n.onnx'); label = 'YOLOv8n（輸入 640）'; }
    Y.model = await createModel(bytes, label);
    setYStatus('AI：' + label);
  })().catch(function (e) { Y.loading = null; setYStatus('AI 模型載入失敗：' + e.message); throw e; });
  return Y.loading;
}
function setYStatus(t) { Y.status = t; var e = $('drYolo'); if (e) e.textContent = t; }
function curModel() { return Y.custom || Y.model; }
var lb = document.createElement('canvas');
async function yoloRun(src) {
  var M = curModel(), S = M.size, w = src.width, h = src.height;
  var r = Math.min(S / w, S / h), nw = Math.round(w * r), nh = Math.round(h * r), px = Math.floor((S - nw) / 2), py = Math.floor((S - nh) / 2);
  lb.width = S; lb.height = S;
  var g = lb.getContext('2d', { willReadFrequently: true });
  g.fillStyle = 'rgb(114,114,114)'; g.fillRect(0, 0, S, S); g.drawImage(src, px, py, nw, nh);
  var d = g.getImageData(0, 0, S, S).data, N = S * S, arr = new Float32Array(3 * N);
  for (var i = 0, j = 0; i < N; i++, j += 4) { arr[i] = d[j] / 255; arr[N + i] = d[j + 1] / 255; arr[2 * N + i] = d[j + 2] / 255; }
  var out = await M.session.run({ [M.session.inputNames[0]]: new ort.Tensor('float32', arr, [1, 3, S, S]) });
  var t = out[M.session.outputNames[0]], o = t.data, A = t.dims[2], nc = t.dims[1] - 4, cands = [];
  for (var a = 0; a < A; a++) {
    var best = -1, bs = 0.1;
    for (var c = 0; c < nc; c++) { var v = o[(4 + c) * A + a]; if (v > bs) { bs = v; best = c; } }
    if (best < 0) continue;
    var cx = o[a], cy = o[A + a], bw = o[2 * A + a], bh = o[3 * A + a];
    cands.push([(cx - bw / 2 - px) / r, (cy - bh / 2 - py) / r, (cx + bw / 2 - px) / r, (cy + bh / 2 - py) / r, bs, M.names[best]]);
  }
  cands.sort(function (p, q) { return q[4] - p[4]; });
  var keep = [], area = function (b) { return (b[2] - b[0]) * (b[3] - b[1]); };
  cands.forEach(function (b) {
    if (keep.length >= 100) return;
    for (var k = 0; k < keep.length; k++) {
      var q = keep[k]; if (q[5] !== b[5]) continue;
      var ix = Math.max(0, Math.min(q[2], b[2]) - Math.max(q[0], b[0])), iy = Math.max(0, Math.min(q[3], b[3]) - Math.max(q[1], b[1])), it = ix * iy;
      if (it / (area(q) + area(b) - it) > 0.45) return;
    }
    keep.push(b);
  });
  return keep;
}

/* ══════════════════════════════════════════════════════════════════
   2. 地圖與相機
   ══════════════════════════════════════════════════════════════════ */
function mapById(id) { return MAPS.filter(function (m) { return m.id === id; })[0]; }
function loadMap(id, fallback) {
  var m = mapById(id) || MAPS[0];
  return new Promise(function (res) {
    var img = new Image(); img.crossOrigin = 'anonymous';
    img.onload = function () {
      D.map = Object.assign({}, m); D.img = img; D.answers = null; D.showAns = false; D.result = null;
      D.wm = m.width_m; D.ppm = img.width / D.wm; D.hm = img.height / D.ppm;
      fetch(MAP_BASE + encodeURIComponent(m.file.replace(/\.(png|jpe?g)$/i, '.json'))).then(function (r) { return r.ok ? r.json() : null; }).then(function (a) {
        if (a && D.map && D.map.id === m.id) {
          D.answers = a.targets || [];
          if (a.width_m) { D.map.width_m = a.width_m; D.wm = a.width_m; D.ppm = img.width / D.wm; D.hm = img.height / D.ppm; }
          if (a.home) D.map.home = a.home;
          if (!B.on) resetDrone();
        }
        uiSync();
      }).catch(function () {});
      if (!B.on) resetDrone();
      var sel = $('drMap'); if (sel) sel.value = m.id;
      uiSync(); res(true);
    };
    img.onerror = function () {
      if (fallback !== false && m.id !== 'TMP') { log('⚠ 找不到地圖「' + m.name + '」（' + m.file + '），先改用暫時地圖'); loadMap('TMP', false).then(res); }
      else { log('⚠ 地圖載入失敗：' + m.file); res(false); }
    };
    img.src = MAP_BASE + encodeURIComponent(m.file);
  });
}
function home() { return (D.map && D.map.home) || [4, 4]; }
function resetDrone() {
  var h = home();
  Object.assign(D, { x: h[0], y: h[1], alt: 0, hd: 0, bat: 100, speed: 5, flying: false, mode: '待命', trail: [], pins: [], handled: [], camDets: [], camPose: null, flightT: 0, warned: {}, result: null, showAns: false });
  D.trail.push([D.x, D.y]);
  uiSync();
}
function footprint(alt) { var w = 2 * Math.max(alt, 0.5) * Math.tan(FOV / 2); return { w: w, h: w * 0.75 }; }
/* 裁出無人機正下方的地面畫面（北方朝上） */
function renderCam(dst, size) {
  var M = curModel(), S = size || (M ? M.size : 320);
  dst.width = S; dst.height = Math.round(S * 0.75);
  var g = dst.getContext('2d', { willReadFrequently: true });
  g.fillStyle = '#5a5a5a'; g.fillRect(0, 0, dst.width, dst.height);
  if (!D.img || D.alt < 0.3) return false;
  var fp = footprint(D.alt), sw = fp.w * D.ppm, sh = fp.h * D.ppm;
  var sx = D.x * D.ppm - sw / 2, sy = D.img.height - D.y * D.ppm - sh / 2;
  g.imageSmoothingQuality = 'high';
  g.drawImage(D.img, sx, sy, sw, sh, 0, 0, dst.width, dst.height);
  return true;
}
function samePose(p) { return p && Math.abs(p.x - D.x) < 0.05 && Math.abs(p.y - D.y) < 0.05 && Math.abs(p.alt - D.alt) < 0.05 && p.model === curModel(); }
/* 拍一張、跑 YOLO，回傳世界座標的偵測結果 */
function detectNow() {
  var job = Y.chain.then(async function () {
    if (!curModel()) await loadYolo();
    if (samePose(D.camPose)) return D.camDets;
    var pose = { x: D.x, y: D.y, alt: D.alt, model: curModel() };
    if (!renderCam(camWork)) { D.camDets = []; D.camPose = pose; return []; }
    var boxes;
    try { boxes = await yoloRun(camWork); }
    catch (e) {
      if (String(e && e.name) === 'SecurityError' || /tainted|cross-origin/i.test(String(e && e.message))) throw new Error('瀏覽器不讓 AI 讀地圖：請用網址開啟本頁，不要直接雙擊檔案');
      throw e;
    }
    var fp = footprint(pose.alt), W = camWork.width, H = camWork.height;
    D.camDets = boxes.map(function (b) {
      var cx = (b[0] + b[2]) / 2, cy = (b[1] + b[3]) / 2;
      return { box: b, cls: b[5], conf: b[4], x: pose.x + (cx / W - 0.5) * fp.w, y: pose.y - (cy / H - 0.5) * fp.h };
    });
    D.camPose = pose;
    return D.camDets;
  });
  Y.chain = job.catch(function () {});
  return job;
}
function matchCls(name, cls) { if (cls === 'any') return true; return (SYN[cls] || [cls]).indexOf(String(name).toLowerCase()) >= 0; }
function confident(dets, cls) { return dets.filter(function (d) { return d.conf >= D.conf && matchCls(d.cls, cls); }); }
function isKnown(t, cls) {
  return D.pins.concat(D.handled).some(function (p) { return (p.cls === cls || cls === 'any' || p.cls === t.cls) && Math.hypot(p.x - t.x, p.y - t.y) < MATCH_R; });
}
function newTargets(dets, cls) { return confident(dets, cls).filter(function (t) { return !isKnown(t, cls); }); }
/* 顏色比例（農田巡檢用：YOLO 沒有「枯黃」「積水」這些類別） */
function colorRatio(color) {
  if (!renderCam(camWork, 160)) return 0;
  var d = camWork.getContext('2d').getImageData(0, 0, camWork.width, camWork.height).data, hit = 0, n = d.length / 4;
  for (var i = 0; i < d.length; i += 4) {
    var r = d[i] / 255, g = d[i + 1] / 255, b = d[i + 2] / 255, mx = Math.max(r, g, b), mn = Math.min(r, g, b), c = mx - mn, s = mx ? c / mx : 0, h = 0;
    if (c) h = mx === r ? 60 * (((g - b) / c) % 6) : mx === g ? 60 * ((b - r) / c + 2) : 60 * ((r - g) / c + 4);
    if (h < 0) h += 360;
    var ok = color === 'tan' ? (h >= 28 && h <= 60 && s > 0.3 && mx > 0.4)
      : color === 'brown' ? (h >= 10 && h <= 40 && s > 0.25 && mx > 0.15 && mx < 0.6)
      : color === 'green' ? (h > 65 && h < 170 && s > 0.2 && mx > 0.15)
      : color === 'blue' ? (h >= 180 && h <= 250 && s > 0.2)
      : color === 'white' ? (s < 0.12 && mx > 0.8) : false;
    if (ok) hit++;
  }
  D.camPose = null;
  return Math.round(hit / n * 100);
}

/* ══════════════════════════════════════════════════════════════════
   3. 飛行模擬（積木呼叫 window.B2iDrone.*）
   ══════════════════════════════════════════════════════════════════ */
var lastT = 0;
function chk() { if (!B.on) throw new Error('_stopped_'); }
function sleep(ms) { return new Promise(function (r) { setTimeout(r, ms); }); }
async function step() {
  chk(); await sleep(33); chk();
  var now = performance.now(), dt = Math.min(0.1, (now - lastT) / 1000) * D.rate; lastT = now;
  if (D.flying) {
    D.bat -= dt * BAT_RATE; D.flightT += dt;
    if (D.bat <= 20 && !D.warned.b20) { D.warned.b20 = 1; log('🔋 電量剩 20% 以下，該返航了'); }
    if (D.bat <= 0) {
      D.bat = 0; D.flying = false; D.alt = 0; D.mode = '電量耗盡';
      log('💥 電量耗盡，無人機墜落');
      throw new Error('電量耗盡，無人機墜落！記得在電量低時返航');
    }
  }
  return dt;
}
function begin() { chk(); lastT = performance.now(); }
function needAir() { if (!D.flying) throw new Error('無人機還沒起飛：請先放「起飛」積木'); }
function num(v, name) { v = +v; if (!isFinite(v)) throw new Error(name + '要填數字'); return v; }
function pushTrail() { var t = D.trail[D.trail.length - 1]; if (!t || Math.hypot(t[0] - D.x, t[1] - D.y) > 0.3) D.trail.push([D.x, D.y]); if (D.trail.length > 4000) D.trail.shift(); }
function clampXY(x, y) {
  var cx = Math.max(0.5, Math.min(D.wm - 0.5, x)), cy = Math.max(0.5, Math.min(D.hm - 0.5, y));
  if (cx !== x || cy !== y) log('⚠ (' + r1(x) + ', ' + r1(y) + ') 超出地圖範圍，改飛到 (' + r1(cx) + ', ' + r1(cy) + ')');
  return [cx, cy];
}
async function climbTo(a) {
  a = Math.max(ALT_MIN, Math.min(ALT_MAX, a)); begin();
  while (Math.abs(D.alt - a) > 0.02) { var dt = await step(), s = CLIMB * dt; D.alt += Math.max(-s, Math.min(s, a - D.alt)); }
  D.alt = a;
}
async function flyTo(tx, ty, watch) {
  needAir();
  var p = clampXY(num(tx, 'x'), num(ty, 'y')); tx = p[0]; ty = p[1];
  D.mode = '飛行中'; begin();
  var since = 0;
  for (;;) {
    var dx = tx - D.x, dy = ty - D.y, dist = Math.hypot(dx, dy);
    if (dist < 0.05) { D.x = tx; D.y = ty; break; }
    var dt = await step(), s = Math.min(dist, D.speed * dt);
    D.hd = Math.atan2(dx, dy); D.x += dx / dist * s; D.y += dy / dist * s; pushTrail();
    if (watch) {
      since += dt;
      if (since >= 0.25) {
        since = 0;
        var found = newTargets(await detectNow(), watch.cls);
        if (found.length) {
          D.mode = '發現目標';
          log('👀 途中發現' + zhc(watch.cls) + '（' + found.map(function (t) { return '(' + r1(t.x) + ', ' + r1(t.y) + ')'; }).join('、') + '）');
          D.lastFound = found;
          await watch.fn();
          found.forEach(function (t) { D.handled.push({ cls: watch.cls, x: t.x, y: t.y }); });
          D.mode = '飛行中'; begin();
        }
        lastT = performance.now();
      }
    }
  }
  D.mode = '盤旋';
}
async function hoverFor(sec) {
  needAir(); sec = Math.max(0, num(sec, '秒數')); D.mode = '盤旋'; begin();
  var t = 0; while (t < sec) t += await step();
}
async function orbit(r) {
  needAir(); r = Math.max(1, num(r, '半徑'));
  var cx = D.x, cy = D.y;
  await flyTo(cx, cy + r); D.mode = '繞圈'; begin();
  var ang = 0, total = 2 * Math.PI;
  while (ang < total) {
    var dt = await step(); ang = Math.min(total, ang + D.speed * dt / r);
    D.x = cx + r * Math.sin(ang); D.y = cy + r * Math.cos(ang); D.hd = ang + Math.PI / 2; pushTrail();
  }
  await flyTo(cx, cy);
}
async function land() {
  if (!D.flying) return;
  D.mode = '降落中'; begin();
  while (D.alt > 0) { var dt = await step(); D.alt = Math.max(0, D.alt - CLIMB * 1.2 * dt); }
  D.flying = false; D.mode = '已降落';
  log('🛬 已降落在 (' + r1(D.x) + ', ' + r1(D.y) + ')');
}
async function rtl() {
  if (!D.flying) return;
  var h = home();
  log('🏠 返航');
  if (D.alt < 5) await climbTo(5);
  D.mode = '返航'; await flyTo(h[0], h[1]); D.mode = '返航';
  await land();
}

var API = window.B2iDrone = {
  takeoff: async function (a) {
    a = num(a, '高度');
    if (D.flying) return climbTo(a);
    if (D.bat <= 0) throw new Error('沒電了，按「↺ 重設」換電池');
    D.flying = true; D.mode = '起飛中';
    log('🛫 起飛到 ' + r1(Math.max(ALT_MIN, Math.min(ALT_MAX, a))) + ' 公尺');
    await climbTo(a); D.mode = '盤旋';
  },
  goto: function (x, y) { return flyTo(x, y); },
  gotoWatch: function (x, y, cls, fn) { return flyTo(x, y, { cls: cls, fn: fn }); },
  move: function (dir, m) {
    needAir(); m = num(m, '距離');
    var v = { N: [0, 1], S: [0, -1], E: [1, 0], W: [-1, 0] }[dir] || [0, 1];
    return flyTo(D.x + v[0] * m, D.y + v[1] * m);
  },
  setAlt: async function (a) { needAir(); D.mode = '升降中'; await climbTo(num(a, '高度')); D.mode = '盤旋'; },
  hover: hoverFor,
  orbit: orbit,
  rtl: rtl,
  land: land,
  setSpeed: function (v) { v = num(v, '速度'); D.speed = Math.max(0.5, Math.min(15, v)); if (v !== D.speed) log('⚠ 速度限制在 0.5～15 公尺/秒'); },
  cmd: async function (n) {
    var k = Number(n);
    if (!Number.isInteger(k) || k < 0 || k > 7) { log('⚠ 「' + n + '」不是 0～7 的指令，略過'); return; }
    var acts = []; if (k & 2) acts.push('升高'); if (k & 1) acts.push('懸停'); if (k & 4) acts.push('繞圈');
    log('🤖 AI 指令 ' + k + '：' + (acts.join(' + ') || '待命'));
    if (!k) return hoverFor(D.flying ? 1 : 0);
    if (!D.flying) await API.takeoff(5);
    if (k & 2) await climbTo(12);
    if (k & 1) await hoverFor(3);
    if (k & 4) await orbit(5);
  },
  end: async function () { log('🏁 結束任務'); await rtl(); B.on = false; throw new Error('_stopped_'); },
  finish: async function () { if (D.flying && B.on) { log('ℹ 程式跑完了，無人機自動返航'); await rtl(); } },
  see: async function (cls) { return newOrAll(await detectNow(), cls).length > 0; },
  count: async function (cls) { return confident(await detectNow(), cls).length; },
  seenPos: async function (cls, axis) {
    var list = confident(await detectNow(), cls);
    if (!list.length) return -1;
    list.sort(function (a, b) { return Math.hypot(a.x - D.x, a.y - D.y) - Math.hypot(b.x - D.x, b.y - D.y); });
    return r1(axis === 'y' ? list[0].y : list[0].x);
  },
  mark: async function (cls) {
    var list = newTargets(await detectNow(), cls);
    if (!list.length) { log('📍 沒有新的' + zhc(cls) + '可以標記'); return; }
    list.forEach(function (t) {
      var c = cls === 'any' ? String(t.cls).toLowerCase() : cls;
      D.pins.push({ cls: c, x: r1(t.x), y: r1(t.y) });
      log('📍 標記' + zhc(c) + '：(' + r1(t.x) + ', ' + r1(t.y) + ')');
    });
  },
  markHere: function (label) {
    label = String(label == null ? '' : label).trim() || '記號';
    D.pins.push({ cls: label, x: r1(D.x), y: r1(D.y) });
    log('📍 在 (' + r1(D.x) + ', ' + r1(D.y) + ') 做記號：' + label);
  },
  color: function (c) { return colorRatio(c); },
  get: function (p) { return p === 'x' ? r1(D.x) : p === 'y' ? r1(D.y) : p === 'alt' ? r1(D.alt) : p === 'bat' ? Math.round(D.bat) : 0; },
  report: function (v) {
    var t = (typeof v === 'number' && !Number.isInteger(v)) ? v.toFixed(1) : String(v);
    log('💬 ' + t);
  }
};
/* 「相機看到…嗎」：看到任何符合的就算（含已標記過的） */
function newOrAll(dets, cls) { return confident(dets, cls); }

/* ══════════════════════════════════════════════════════════════════
   4. 積木
   ══════════════════════════════════════════════════════════════════ */
var CF = '#1565C0', CC = '#E65100', CS = '#00838F';
function defineDroneBlocks(GA, GM, GJ, Blockly) {
  var BB = Blockly.Blocks;
  function stmt(b, c, tip) { b.setColour(c); b.setPreviousStatement(true, null); b.setNextStatement(true, null); b.setInputsInline(true); if (tip) b.setTooltip(tip); }
  function numIn(b, name, label) { return b.appendValueInput(name).setCheck('Number').appendField(label); }
  var clsField = function () { return new Blockly.FieldDropdown(CLASSES); };

  BB.dr_takeoff = { init: function () { numIn(this, 'ALT', '🛫 起飛到'); this.appendDummyInput().appendField('公尺高'); stmt(this, CF, 'MAV_CMD_NAV_TAKEOFF：從地面起飛，爬升到指定高度（2～60 公尺）'); } };
  BB.dr_goto = { init: function () { numIn(this, 'X', '✈ 飛到 x'); numIn(this, 'Y', 'y'); stmt(this, CF, 'MAV_CMD_NAV_WAYPOINT：直線飛到地圖上的座標（公尺）。滑鼠移到地圖上可以看座標'); } };
  BB.dr_goto_watch = { init: function () {
    numIn(this, 'X', '✈ 飛到 x'); numIn(this, 'Y', 'y');
    this.appendDummyInput().appendField('，途中看到').appendField(clsField(), 'CLS').appendField('時先做：');
    this.appendStatementInput('DO');
    this.appendDummyInput().appendField('（做完繼續飛）');
    this.setInputsInline(true); this.setColour(CF); this.setPreviousStatement(true, null); this.setNextStatement(true, null);
    this.setTooltip('一邊飛一邊用相機找。看到「還沒標記過」的目標時，先做裡面的積木，再繼續飛向目的地');
  } };
  BB.dr_move = { init: function () { this.appendDummyInput().appendField('➡ 往').appendField(new Blockly.FieldDropdown([['北（上）', 'N'], ['南（下）', 'S'], ['東（右）', 'E'], ['西（左）', 'W']]), 'DIR'); numIn(this, 'M', '飛'); this.appendDummyInput().appendField('公尺'); stmt(this, CF); } };
  BB.dr_alt = { init: function () { numIn(this, 'ALT', '↕ 升降到'); this.appendDummyInput().appendField('公尺高'); stmt(this, CF, '飛得高看得廣，但東西變小、AI 比較難認出來'); } };
  BB.dr_hover = { init: function () { numIn(this, 'S', '⏸ 盤旋'); this.appendDummyInput().appendField('秒'); stmt(this, CF, 'MAV_CMD_NAV_LOITER_TIME：停在原地'); } };
  BB.dr_orbit = { init: function () { numIn(this, 'R', '🔄 繞圈 半徑'); this.appendDummyInput().appendField('公尺'); stmt(this, CF, '以目前位置為中心繞一圈，再回到中心'); } };
  BB.dr_rtl = { init: function () { this.appendDummyInput().appendField('🏠 返航並降落'); stmt(this, CF, 'MAV_CMD_NAV_RETURN_TO_LAUNCH：飛回起飛點（H）降落'); } };
  BB.dr_land = { init: function () { this.appendDummyInput().appendField('🛬 原地降落'); stmt(this, CF, 'MAV_CMD_NAV_LAND'); } };
  BB.dr_speed = { init: function () { numIn(this, 'V', '⚙ 飛行速度設為'); this.appendDummyInput().appendField('公尺/秒'); stmt(this, CF); } };
  BB.dr_cmd = { init: function () { numIn(this, 'N', '🤖 執行 AI 指令'); this.appendDummyInput().appendField('（1 懸停・2 升高・4 繞圈，可相加）'); stmt(this, CF, '和 3D 模擬器、YOLO 課相同的編碼'); } };
  BB.dr_end = { init: function () { this.appendDummyInput().appendField('🏁 結束任務（自動返航）'); this.setColour(CF); this.setPreviousStatement(true, null); this.setTooltip('返航降落後停止程式'); } };

  BB.dr_see = { init: function () { this.appendDummyInput().appendField('📷 相機看到').appendField(clsField(), 'CLS').appendField('嗎？'); this.setOutput(true, 'Boolean'); this.setColour(CC); this.setTooltip('拍一張交給 AI 判斷。信心度門檻在右邊面板調整'); } };
  BB.dr_count = { init: function () { this.appendDummyInput().appendField('📷 相機裡').appendField(clsField(), 'CLS').appendField('的數量'); this.setOutput(true, 'Number'); this.setColour(CC); } };
  BB.dr_seenpos = { init: function () { this.appendDummyInput().appendField('📷 看到的').appendField(clsField(), 'CLS').appendField('位置').appendField(new Blockly.FieldDropdown([['x', 'x'], ['y', 'y']]), 'AX'); this.setOutput(true, 'Number'); this.setColour(CC); this.setTooltip('最靠近無人機的那一個；沒看到時是 -1'); } };
  BB.dr_mark = { init: function () { this.appendDummyInput().appendField('📍 標記看到的').appendField(clsField(), 'CLS'); stmt(this, CC, '把相機裡「還沒標記過」的目標插上旗子，並回報座標（對答案時用）'); } };
  BB.dr_markhere = { init: function () { this.appendDummyInput().appendField('📍 在目前位置做記號').appendField(new Blockly.FieldTextInput('異常'), 'TXT'); stmt(this, CC); } };
  BB.dr_color = { init: function () { this.appendDummyInput().appendField('🎨 相機畫面中').appendField(new Blockly.FieldDropdown(COLORS), 'COL').appendField('的比例 %'); this.setOutput(true, 'Number'); this.setColour(CC); this.setTooltip('YOLO 認不出「枯黃」「積水」，改用顏色判斷'); } };
  BB.dr_get = { init: function () { this.appendDummyInput().appendField('📍 目前').appendField(new Blockly.FieldDropdown([['位置 x', 'x'], ['位置 y', 'y'], ['高度', 'alt'], ['電量 %', 'bat']]), 'P'); this.setOutput(true, 'Number'); this.setColour(CS); } };
  BB.dr_report = { init: function () { this.appendValueInput('V').appendField('💬 回報'); stmt(this, CS, 'MAVLink STATUSTEXT：把訊息送回地面站（顯示在任務紀錄）'); } };

  /* ── 模擬器（JS） ── */
  function vj(b, k, d) { return GJ.valueToCode(b, k, 99) || d || '0'; }
  var J = GJ.forBlock, P = 'await B2iDrone.';
  J.dr_takeoff = function (b) { return P + 'takeoff(' + vj(b, 'ALT', '10') + ');\n'; };
  J.dr_goto = function (b) { return P + 'goto(' + vj(b, 'X') + ',' + vj(b, 'Y') + ');\n'; };
  J.dr_goto_watch = function (b) { return P + 'gotoWatch(' + vj(b, 'X') + ',' + vj(b, 'Y') + ',' + JSON.stringify(b.getFieldValue('CLS')) + ',async function(){\n' + GJ.statementToCode(b, 'DO') + '});\n'; };
  J.dr_move = function (b) { return P + 'move(' + JSON.stringify(b.getFieldValue('DIR')) + ',' + vj(b, 'M', '5') + ');\n'; };
  J.dr_alt = function (b) { return P + 'setAlt(' + vj(b, 'ALT', '10') + ');\n'; };
  J.dr_hover = function (b) { return P + 'hover(' + vj(b, 'S', '3') + ');\n'; };
  J.dr_orbit = function (b) { return P + 'orbit(' + vj(b, 'R', '5') + ');\n'; };
  J.dr_rtl = function () { return P + 'rtl();\n'; };
  J.dr_land = function () { return P + 'land();\n'; };
  J.dr_speed = function (b) { return 'B2iDrone.setSpeed(' + vj(b, 'V', '5') + ');\n'; };
  J.dr_cmd = function (b) { return P + 'cmd(' + vj(b, 'N') + ');\n'; };
  J.dr_end = function () { return P + 'end();\n'; };
  J.dr_see = function (b) { return ['(' + P + 'see(' + JSON.stringify(b.getFieldValue('CLS')) + '))', 0]; };
  J.dr_count = function (b) { return ['(' + P + 'count(' + JSON.stringify(b.getFieldValue('CLS')) + '))', 0]; };
  J.dr_seenpos = function (b) { return ['(' + P + 'seenPos(' + JSON.stringify(b.getFieldValue('CLS')) + ',' + JSON.stringify(b.getFieldValue('AX')) + '))', 0]; };
  J.dr_mark = function (b) { return P + 'mark(' + JSON.stringify(b.getFieldValue('CLS')) + ');\n'; };
  J.dr_markhere = function (b) { return 'B2iDrone.markHere(' + JSON.stringify(b.getFieldValue('TXT')) + ');\n'; };
  J.dr_color = function (b) { return ['B2iDrone.color(' + JSON.stringify(b.getFieldValue('COL')) + ')', 0]; };
  J.dr_get = function (b) { return ['B2iDrone.get(' + JSON.stringify(b.getFieldValue('P')) + ')', 0]; };
  J.dr_report = function (b) { return 'B2iDrone.report(' + vj(b, 'V', '""') + ');\n'; };

  /* ── 程式碼窗格：C++ 風格／Python（pymavlink 風格）示意 ── */
  function gen(G, sc, cm) {
    var F = G.forBlock, end = sc ? ';' : '';
    function v(b, k, d) { return G.valueToCode(b, k, 99) || d || '0'; }
    function q(s) { return '"' + String(s).replace(/"/g, '\\"') + '"'; }
    function line(code, note) { return code + end + (note ? '   ' + cm + ' ' + note : '') + '\n'; }
    F.dr_takeoff = function (b) { return line('drone.takeoff(' + v(b, 'ALT', '10') + ')', 'MAV_CMD_NAV_TAKEOFF'); };
    F.dr_goto = function (b) { return line('drone.goto(' + v(b, 'X') + ', ' + v(b, 'Y') + ')', 'MAV_CMD_NAV_WAYPOINT'); };
    F.dr_goto_watch = function (b) {
      var c = q(b.getFieldValue('CLS')), body = G.statementToCode(b, 'DO'), I = G.INDENT;
      return sc
        ? 'while (drone.flyingTo(' + v(b, 'X') + ', ' + v(b, 'Y') + ')) {   ' + cm + ' 一邊飛一邊檢查相機\n' + I + 'if (camera.seesNew(' + c + ')) {\n' + body.replace(/^/gm, I) + I + '}\n}\n'
        : 'while drone.flying_to(' + v(b, 'X') + ', ' + v(b, 'Y') + '):   ' + cm + ' 一邊飛一邊檢查相機\n' + I + 'if camera.sees_new(' + c + '):\n' + (body ? body.replace(/^/gm, I) : I + I + 'pass\n');
    };
    F.dr_move = function (b) { return line('drone.move(' + q(b.getFieldValue('DIR')) + ', ' + v(b, 'M', '5') + ')', '以目前位置為準'); };
    F.dr_alt = function (b) { return line('drone.set_altitude(' + v(b, 'ALT', '10') + ')', 'MAV_CMD_DO_CHANGE_ALTITUDE'); };
    F.dr_hover = function (b) { return line('drone.loiter(' + v(b, 'S', '3') + ')', 'MAV_CMD_NAV_LOITER_TIME'); };
    F.dr_orbit = function (b) { return line('drone.orbit(' + v(b, 'R', '5') + ')', 'MAV_CMD_DO_ORBIT'); };
    F.dr_rtl = function () { return line('drone.return_to_launch()', 'MAV_CMD_NAV_RETURN_TO_LAUNCH'); };
    F.dr_land = function () { return line('drone.land()', 'MAV_CMD_NAV_LAND'); };
    F.dr_speed = function (b) { return line('drone.set_speed(' + v(b, 'V', '5') + ')', 'MAV_CMD_DO_CHANGE_SPEED'); };
    F.dr_cmd = function (b) { return line('drone.ai_command(' + v(b, 'N') + ')', '1 懸停・2 升高・4 繞圈'); };
    F.dr_end = function () { return line('drone.return_to_launch()', '結束任務') + (sc ? 'return;\n' : 'return\n'); };
    F.dr_see = function (b) { return ['camera.sees(' + q(b.getFieldValue('CLS')) + ')', 0]; };
    F.dr_count = function (b) { return ['camera.count(' + q(b.getFieldValue('CLS')) + ')', 0]; };
    F.dr_seenpos = function (b) { return ['camera.position(' + q(b.getFieldValue('CLS')) + ').' + b.getFieldValue('AX'), 0]; };
    F.dr_mark = function (b) { return line('mission.mark(camera.new_targets(' + q(b.getFieldValue('CLS')) + '))', '回報座標給地面站'); };
    F.dr_markhere = function (b) { return line('mission.mark_here(' + q(b.getFieldValue('TXT')) + ')'); };
    F.dr_color = function (b) { return ['camera.color_ratio(' + q(b.getFieldValue('COL')) + ')', 0]; };
    F.dr_get = function (b) { return [{ x: 'drone.x', y: 'drone.y', alt: 'drone.altitude', bat: 'drone.battery' }[b.getFieldValue('P')], 0]; };
    F.dr_report = function (b) { return line('drone.report(' + v(b, 'V', '""') + ')', 'STATUSTEXT'); };
  }
  gen(GA, true, '//'); gen(GM, false, '#');
}

/* 任務程式的外框：沿用核心的 b2i_prog 積木，但在本板換掉標籤與產生器 */
var PROG_LABEL = { B2I_PROG: '✈ 無人機任務', B2I_SETUP: '開始時（做一次）', B2I_LOOP: '之後一直重複' };
function progGJ(b) {
  var J = window.GJ;
  J._arr = {};
  var st = J.statementToCode(b, 'SETUP'), lp = J.statementToCode(b, 'LOOP');
  st = Object.values(J._arr).join('') + st;
  return st + (lp.trim() ? 'while(B.on){\n' + lp + J.INDENT + 'await B.tick();\n}\n' : '') + 'await B2iDrone.finish();\n';
}
function progGA(b) {
  var G = window.GA, s = G.statementToCode(b, 'SETUP'), l = G.statementToCode(b, 'LOOP');
  return '// 無人機任務（C++ 風格示意，不是 Arduino 程式）\n// 指令名稱對應 MAVLink，日後可接 ArduPilot SITL 或實機\n\nvoid mission() {\n' + s + (l.trim() ? '  while (true) {\n' + l.replace(/^/gm, '  ') + '  }\n' : '') + '}\n';
}
function progGM(b) {
  var G = window.GM, s = G.statementToCode(b, 'SETUP'), l = G.statementToCode(b, 'LOOP');
  return '# 無人機任務（Python 示意，指令名稱照 pymavlink／MAVLink）\nfrom mission_kit import drone, camera, mission\n\n' + (s || '') + (l.trim() ? 'while True:\n' + l : '') + (s || l.trim() ? '' : 'pass\n');
}

function droneToolbox() {
  function sh(n) { return { shadow: { type: 'math_number', fields: { NUM: n } } }; }
  return { kind: 'categoryToolbox', contents: [
    { kind: 'category', name: '✈ 任務', colour: '#BF360C', contents: [{ kind: 'block', type: 'b2i_prog' }] },
    { kind: 'category', name: '🛫 飛行', colour: CF, contents: [
      { kind: 'block', type: 'dr_takeoff', inputs: { ALT: sh(10) } },
      { kind: 'block', type: 'dr_goto', inputs: { X: sh(20), Y: sh(15) } },
      { kind: 'block', type: 'dr_goto_watch', inputs: { X: sh(20), Y: sh(15) } },
      { kind: 'block', type: 'dr_move', inputs: { M: sh(5) } },
      { kind: 'block', type: 'dr_alt', inputs: { ALT: sh(15) } },
      { kind: 'block', type: 'dr_hover', inputs: { S: sh(3) } },
      { kind: 'block', type: 'dr_orbit', inputs: { R: sh(5) } },
      { kind: 'block', type: 'dr_rtl' }, { kind: 'block', type: 'dr_land' },
      { kind: 'block', type: 'dr_speed', inputs: { V: sh(5) } },
      { kind: 'block', type: 'dr_cmd', inputs: { N: sh(1) } },
      { kind: 'block', type: 'dr_end' }] },
    { kind: 'category', name: '📷 相機 AI', colour: CC, contents: [
      { kind: 'block', type: 'dr_see' }, { kind: 'block', type: 'dr_count' }, { kind: 'block', type: 'dr_seenpos' },
      { kind: 'block', type: 'dr_mark' }, { kind: 'block', type: 'dr_markhere' }, { kind: 'block', type: 'dr_color' }] },
    { kind: 'category', name: '📍 狀態與回報', colour: CS, contents: [
      { kind: 'block', type: 'dr_get' },
      { kind: 'block', type: 'dr_report', inputs: { V: { shadow: { type: 'text', fields: { TEXT: '發現目標！' } } } } }] },
    { kind: 'sep' },
    { kind: 'category', name: '🔀 判斷與重複', colour: '#1565C0', contents: [
      { kind: 'block', type: 'controls_if' }, { kind: 'block', type: 'controls_if', extraState: { hasElse: true } },
      { kind: 'block', type: 'controls_repeat_ext', inputs: { TIMES: sh(3) } },
      { kind: 'block', type: 'controls_whileUntil' },
      { kind: 'block', type: 'logic_compare' }, { kind: 'block', type: 'logic_operation' }, { kind: 'block', type: 'logic_negate' }, { kind: 'block', type: 'logic_boolean' }] },
    { kind: 'category', name: '🔢 數字', colour: '#00695C', contents: [
      { kind: 'block', type: 'math_number' }, { kind: 'block', type: 'math_arithmetic' },
      { kind: 'block', type: 'math_random_int', inputs: { FROM: sh(1), TO: sh(10) } }] },
    { kind: 'category', name: '🧮 變數', colour: '#C62828', custom: 'VARIABLE' },
    { kind: 'category', name: '💬 文字', colour: '#546E7A', contents: [{ kind: 'block', type: 'text' }] }
  ] };
}

/* ── 範例（XML 產生器） ── */
function X(type, o) {
  o = o || {};
  var s = '<block type="' + type + '">';
  Object.keys(o.f || {}).forEach(function (k) { s += '<field name="' + k + '">' + esc(o.f[k]) + '</field>'; });
  Object.keys(o.v || {}).forEach(function (k) { s += '<value name="' + k + '">' + o.v[k] + '</value>'; });
  Object.keys(o.s || {}).forEach(function (k) { s += '<statement name="' + k + '">' + chain(o.s[k]) + '</statement>'; });
  return s + '</block>';
}
function chain(list) { return list.reduceRight(function (next, b) { return next ? b.replace(/<\/block>$/, '<next>' + next + '</next></block>') : b; }, ''); }
function N(n) { return '<block type="math_number"><field name="NUM">' + n + '</field></block>'; }
function TX(t) { return '<block type="text"><field name="TEXT">' + esc(t) + '</field></block>'; }
function prog(setup, loop) { return '<xml xmlns="https://developers.google.com/blockly/xml">' + X('b2i_prog', { s: { SETUP: setup || [], LOOP: loop || [] } }).replace('<block type="b2i_prog">', '<block type="b2i_prog" x="20" y="20">') + '</xml>'; }
var take = function (a) { return X('dr_takeoff', { v: { ALT: N(a) } }); };
var go = function (x, y) { return X('dr_goto', { v: { X: N(x), Y: N(y) } }); };
var hov = function (s) { return X('dr_hover', { v: { S: N(s) } }); };
var say = function (t) { return X('dr_report', { v: { V: TX(t) } }); };
var watch = function (x, y, body) { return X('dr_goto_watch', { f: { CLS: 'person' }, v: { X: N(x), Y: N(y) }, s: { DO: body } }); };
var found = function () { return [X('dr_mark', { f: { CLS: 'person' } }), hov(3), say('發現有人，已回報座標')]; };
var EXAMPLES = {
  dr_basic: prog([take(10), go(28, 18), hov(3), X('dr_rtl')]),
  dr_patrol: prog([take(10), go(20, 17), go(30, 15), go(40, 10), go(50, 20), X('dr_rtl')]),
  dr_watch: prog([take(5), watch(20, 17, found()), watch(30, 15, found()), watch(40, 10, found()), watch(50, 20, found()), X('dr_rtl')]),
  dr_lowbat: prog([take(10)], [go(20, 17), go(30, 15), go(40, 10), go(50, 20),
    X('controls_if', { v: { IF0: X('logic_compare', { f: { OP: 'LT' }, v: { A: X('dr_get', { f: { P: 'bat' } }), B: N(30) } }) }, s: { DO0: [say('電量低於 30%，返航'), X('dr_end')] } })]),
  dr_cmd: prog([take(5), X('dr_cmd', { v: { N: N(2) } }), X('dr_cmd', { v: { N: N(1) } }), X('dr_cmd', { v: { N: N(4) } }), X('dr_cmd', { v: { N: N(5) } }), X('dr_rtl')]),
  dr_sar: prog([take(8), watch(5, 18, found()), watch(45, 18, found()), watch(45, 10, found()), watch(5, 10, found()), say('第一輪掃描完成：請接著把整張地圖掃完'), X('dr_rtl')]),
  dr_farm: prog([take(15), go(7, 13),
    X('controls_if', { v: { IF0: X('logic_compare', { f: { OP: 'GT' }, v: { A: X('dr_color', { f: { COL: 'tan' } }), B: N(8) } }) }, s: { DO0: [X('dr_markhere', { f: { TXT: '異常' } }), say('這裡的稻子顏色不對')] } }),
    say('只檢查了一個點：請改成巡完整片農田'), X('dr_rtl')]),
  dr_count: prog([take(25), go(25, 14), hov(2),
    X('dr_report', { v: { V: X('dr_count', { f: { CLS: 'car' } }) } }), say('↑ 這是相機看到的車子數量'), X('dr_rtl')])
};
var EX_LIST = [
  ['dr_basic', { zh: '✈ 第一次飛行：起飛、飛到、返航' }],
  ['dr_patrol', { zh: '🗺 練習 A：四個航點的巡邏' }],
  ['dr_watch', { zh: '👀 練習 B：巡邏時看到人就盤旋回報' }],
  ['dr_lowbat', { zh: '🔋 練習 C：一直巡邏，電量低就返航' }],
  ['dr_cmd', { zh: '🤖 AI 指令 1／2／4（和 3D 模擬器相同）' }],
  ['dr_sar', { zh: '🆘 任務：河岸搜救（起始檔）' }],
  ['dr_farm', { zh: '🌾 任務：農田巡檢（起始檔）' }],
  ['dr_count', { zh: '🚗 任務：停車場計數（起始檔）' }]
];
var EX_MAP = { dr_basic: 'C0', dr_patrol: 'C0', dr_watch: 'C0', dr_lowbat: 'C0', dr_cmd: 'C0', dr_sar: 'C1', dr_farm: 'C2', dr_count: 'C3' };

/* ══════════════════════════════════════════════════════════════════
   5. 畫面
   ══════════════════════════════════════════════════════════════════ */
var CSS = [
  '#drRoot{position:absolute;inset:0;display:grid;grid-template-columns:minmax(0,1fr) 300px;background:#0c0f1a;color:#dfe6f3;font:13px/1.5 "Noto Sans TC","Microsoft JhengHei",sans-serif}',
  '#drRoot.narrow{grid-template-columns:minmax(0,1fr);grid-template-rows:minmax(220px,60%) minmax(0,1fr)}#drRoot.narrow #drSide{border-left:0;border-top:1px solid #2a2e45}#drRoot.narrow #drCamCv{max-width:320px}',
  '#drMapWrap{position:relative;min-width:0;min-height:0}',
  '#drMapCv{position:absolute;inset:0;width:100%;height:100%;cursor:crosshair}',
  '#drHud{position:absolute;left:8px;top:8px;background:rgba(10,14,24,.78);border-radius:8px;padding:4px 10px;pointer-events:none;font-size:12px}',
  '#drMouse{position:absolute;left:8px;bottom:8px;background:rgba(10,14,24,.78);border-radius:8px;padding:3px 9px;pointer-events:none;font-size:12px}',
  '#drSide{border-left:1px solid #2a2e45;overflow:auto;padding:8px 10px;display:flex;flex-direction:column;gap:8px;min-height:0}',
  '#drSide h4{margin:2px 0;font-size:12px;color:#9fb0cc;font-weight:600}',
  '#drCamCv{width:100%;aspect-ratio:4/3;background:#333;border-radius:6px;display:block}',
  '#drCamCap{font-size:11px;color:#9fb0cc}',
  '.drStat{display:grid;grid-template-columns:auto 1fr;gap:1px 10px}.drStat b{font-weight:600;color:#fff}',
  '.drBat{height:8px;background:#2a2e45;border-radius:4px;overflow:hidden;margin-top:2px}.drBat i{display:block;height:100%;background:#2ecc71}',
  '#drSide select,#drSide button,#drSide input[type=file]::file-selector-button{font:inherit;color:#dfe6f3;background:#1b2038;border:1px solid #2f3555;border-radius:6px;padding:3px 8px;cursor:pointer}',
  '#drSide select{width:100%}',
  '.drRow{display:flex;gap:6px;flex-wrap:wrap}.drRow>*{flex:1}',
  '.drSeg button.on{background:#2f6fd6;border-color:#2f6fd6;color:#fff}',
  '#drConf{width:100%}',
  '#drLog{background:#080b14;border-radius:6px;padding:4px 6px;min-height:80px;max-height:180px;overflow:auto;font-size:12px}',
  '#drLog div{border-bottom:1px solid #161a2c;padding:1px 0}',
  '#drScore{background:#14301f;border-radius:6px;padding:6px 8px;font-size:12px}#drScore:empty{display:none}',
  '.drSmall{font-size:11px;color:#8a97ad}',
  '#drAns{border:1px dashed #6b5a2a;border-radius:6px;padding:6px}#drAns[hidden]{display:none}' +
  '#drBigBtn{border:1px solid var(--border);background:var(--bg2);color:var(--dim);padding:4px 10px;border-radius:16px;font-size:10.5px;font-weight:700;cursor:pointer;white-space:nowrap}' +
  '#drBigBtn:hover,#drBigBtn.on{color:var(--teal);border-color:var(--teal)}' +
  '#cpB.dr-big{position:fixed!important;left:0!important;top:0!important;width:100vw!important;height:100vh!important;max-height:none!important;z-index:9000;background:#0c0f1a;display:flex;flex-direction:column}',
  '#drYolo{font-size:11px;color:#8a97ad}'
].join('\n');
var HTML =
  '<div id="drMapWrap"><canvas id="drMapCv"></canvas><div id="drHud"></div><div id="drMouse" hidden></div></div>' +
  '<div id="drSide">' +
  '<div><h4>🗺 地圖</h4><select id="drMap">' + MAPS.map(function (m) { return '<option value="' + m.id + '">' + esc(m.name) + '</option>'; }).join('') + '</select></div>' +
  '<div><h4>📷 機載相機</h4><canvas id="drCamCv" width="320" height="240"></canvas><div id="drCamCap"></div><div id="drYolo"></div></div>' +
  '<div class="drStat" id="drStat"></div>' +
  '<div><h4>AI 信心度門檻 <span id="drConfV">0.25</span></h4><input type="range" id="drConf" min="0.1" max="0.9" step="0.05" value="0.25"></div>' +
  '<div><h4>模擬速度</h4><div class="drRow drSeg" id="drRate"><button data-r="1" class="on">1×</button><button data-r="2">2×</button><button data-r="4">4×</button></div></div>' +
  '<div class="drRow"><button id="drScoreBtn" title="和地圖的答案檔比對">📊 對答案</button><button id="drReset">↺ 重設</button></div>' +
  '<div id="drScore"></div>' +
  '<div><h4>📝 任務紀錄</h4><div id="drLog"></div></div>' +
  '<div class="drRow"><button id="drExp">💾 匯出任務</button><button id="drImp">📂 讀入任務</button></div>' +
  '<div class="drRow"><button id="drModel" title="單元 4 訓練出來的空拍模型">🧠 換成我的模型</button></div>' +
  '<button id="drAnsBtn" class="drSmall">✏ 老師：標答案</button>' +
  '<div id="drAns" hidden><div class="drSmall">在地圖上點一下新增目標，點已有的目標刪除。</div>' +
  '<div class="drRow" style="margin-top:4px"><select id="drAnsCls"><option value="person">人</option><option value="car">汽車</option><option value="異常">異常（農田）</option><option value="空位">空車位</option><option value="H">🏠 起飛點（點一下移動 H）</option></select></div>' +
  '<div class="drSmall" id="drAnsCount"></div>' +
  '<div class="drRow" style="margin-top:4px"><button id="drAnsDl">⬇ 下載答案檔</button></div></div>' +
  '</div>';

function log(t) {
  D.log.push(t); if (D.log.length > 300) D.log.shift();
  var el = $('drLog');
  if (el) { var d = el.ownerDocument.createElement('div'); d.textContent = t; el.appendChild(d); while (el.childNodes.length > 300) el.removeChild(el.firstChild); el.scrollTop = el.scrollHeight; }
  try { if (window.serialDivider) serialDivider('✈ ' + t); } catch (e) { /* 忽略 */ }
}
function uiSync() {
  var s = $('drStat'); if (!s) return;
  var ac = $('drAnsCount');
  if (ac && D.editAns) {
    var cnt = {}; (D.answers || []).forEach(function (t) { cnt[zhc(t.cls)] = (cnt[zhc(t.cls)] || 0) + 1; });
    ac.textContent = '已標：' + (Object.keys(cnt).map(function (k) { return k + ' ' + cnt[k]; }).join('、') || '（還沒有）') +
      '｜起飛點 H：x ' + home()[0] + '　y ' + home()[1] + '｜地圖寬 ' + D.wm + ' 公尺';
  }
  var bc = D.bat > 50 ? '#2ecc71' : D.bat > 20 ? '#f1c40f' : '#e74c3c';
  s.innerHTML = '<span>狀態</span><b>' + esc(D.mode) + '</b><span>位置</span><b>x ' + r1(D.x) + '　y ' + r1(D.y) + '</b>' +
    '<span>高度</span><b>' + r1(D.alt) + ' 公尺</b><span>速度</span><b>' + r1(D.speed) + ' 公尺/秒</b>' +
    '<span>飛行時間</span><b>' + fmtT(D.flightT) + '</b>' +
    '<span>電量</span><b>' + Math.round(D.bat) + '%<div class="drBat"><i style="width:' + Math.max(0, D.bat) + '%;background:' + bc + '"></i></div></b>';
  var fp = footprint(D.alt), cap = $('drCamCap');
  if (cap) cap.textContent = D.alt < 0.3 ? '還沒起飛：相機看到的是地面上的起飛墊' : '高度 ' + r1(D.alt) + ' 公尺｜畫面涵蓋地面 ' + r1(fp.w) + ' × ' + r1(fp.h) + ' 公尺';
  var sc = $('drScore'); if (sc) sc.innerHTML = D.result || '';
  var hud = $('drHud'); if (hud) hud.textContent = (D.map ? D.map.name : '載入地圖中…') + (D.map ? '｜' + r1(D.wm) + ' × ' + r1(D.hm) + ' 公尺' : '');
}

/* 地圖繪製 */
var view = { s: 1, ox: 0, oy: 0 };
function w2s(x, y) { return [view.ox + x * D.ppm * view.s, view.oy + (D.img.height - y * D.ppm) * view.s]; }
function s2w(px, py) { return [(px - view.ox) / view.s / D.ppm, (D.img.height - (py - view.oy) / view.s) / D.ppm]; }
function drawMap() {
  var cv = mapCv; if (!cv) return;
  var dpr = window.devicePixelRatio || 1, cw = cv.clientWidth, ch = cv.clientHeight;
  if (!cw || !ch) return;
  if (cv.width !== Math.round(cw * dpr) || cv.height !== Math.round(ch * dpr)) { cv.width = Math.round(cw * dpr); cv.height = Math.round(ch * dpr); }
  var g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0);
  g.fillStyle = '#0c0f1a'; g.fillRect(0, 0, cw, ch);
  if (!D.img) { g.fillStyle = '#8a97ad'; g.font = '14px sans-serif'; g.fillText('地圖載入中…', 20, 40); return; }
  var iw = D.img.width, ih = D.img.height;
  view.s = Math.min(cw / iw, ch / ih); view.ox = (cw - iw * view.s) / 2; view.oy = (ch - ih * view.s) / 2;
  g.drawImage(D.img, view.ox, view.oy, iw * view.s, ih * view.s);
  var m = D.ppm * view.s;
  /* 格線：每 5 公尺，10 公尺標數字 */
  g.lineWidth = 1; g.font = '11px sans-serif';
  for (var x = 0; x <= D.wm + 0.01; x += 5) {
    var p = w2s(x, 0); g.strokeStyle = x % 10 ? 'rgba(255,255,255,.14)' : 'rgba(255,255,255,.3)';
    g.beginPath(); g.moveTo(p[0], view.oy); g.lineTo(p[0], view.oy + ih * view.s); g.stroke();
    if (!(x % 10)) { g.fillStyle = 'rgba(255,255,255,.85)'; g.fillText(String(x), p[0] + 2, view.oy + ih * view.s - 3); }
  }
  for (var y = 0; y <= D.hm + 0.01; y += 5) {
    var q = w2s(0, y); g.strokeStyle = y % 10 ? 'rgba(255,255,255,.14)' : 'rgba(255,255,255,.3)';
    g.beginPath(); g.moveTo(view.ox, q[1]); g.lineTo(view.ox + iw * view.s, q[1]); g.stroke();
    if (!(y % 10) && y) { g.fillStyle = 'rgba(255,255,255,.85)'; g.fillText(String(y), view.ox + 3, q[1] - 3); }
  }
  /* 起飛點 */
  var h = w2s(home()[0], home()[1]), hr = Math.max(9, 1.2 * m);
  g.fillStyle = 'rgba(255,152,0,.85)'; g.beginPath(); g.arc(h[0], h[1], hr, 0, 7); g.fill();
  g.fillStyle = '#fff'; g.font = 'bold ' + Math.round(hr * 1.1) + 'px sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('H', h[0], h[1] + 1);
  g.textAlign = 'start'; g.textBaseline = 'alphabetic';
  /* 答案 */
  if ((D.showAns || D.editAns) && D.answers) {
    D.answers.forEach(function (t) {
      var a = w2s(t.x, t.y), r = (t.r || MATCH_R) * m;
      g.lineWidth = 2; g.strokeStyle = D.editAns ? '#ffd54f' : (t._hit ? '#2ecc71' : '#e74c3c');
      g.setLineDash([5, 4]); g.beginPath(); g.arc(a[0], a[1], r, 0, 7); g.stroke(); g.setLineDash([]);
      g.fillStyle = g.strokeStyle; g.font = '11px sans-serif'; g.fillText(zhc(t.cls), a[0] + r + 2, a[1] + 4);
    });
  }
  /* 航跡 */
  if (D.trail.length > 1) {
    g.strokeStyle = 'rgba(255,170,40,.9)'; g.lineWidth = 2; g.beginPath();
    D.trail.forEach(function (t, i) { var p = w2s(t[0], t[1]); if (i) g.lineTo(p[0], p[1]); else g.moveTo(p[0], p[1]); });
    g.stroke();
  }
  /* 旗子 */
  D.pins.forEach(function (p) {
    var a = w2s(p.x, p.y);
    g.strokeStyle = '#fff'; g.lineWidth = 2; g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(a[0], a[1] - 22); g.stroke();
    g.fillStyle = '#e53935'; g.beginPath(); g.moveTo(a[0], a[1] - 22); g.lineTo(a[0] + 14, a[1] - 17); g.lineTo(a[0], a[1] - 12); g.fill();
    g.fillStyle = '#fff'; g.font = 'bold 11px sans-serif'; g.fillText(zhc(p.cls), a[0] + 3, a[1] - 25);
  });
  /* 相機範圍 */
  if (D.alt > 0.3) {
    var fp = footprint(D.alt), c0 = w2s(D.x - fp.w / 2, D.y + fp.h / 2);
    g.strokeStyle = '#4dd0e1'; g.lineWidth = 2; g.setLineDash([6, 4]); g.strokeRect(c0[0], c0[1], fp.w * m, fp.h * m); g.setLineDash([]);
    if (D.camPose && samePose(D.camPose)) D.camDets.forEach(function (d) {
      if (d.conf < D.conf) return;
      var p = w2s(d.x, d.y); g.fillStyle = '#4dd0e1'; g.beginPath(); g.arc(p[0], p[1], 4, 0, 7); g.fill();
    });
  }
  /* 無人機 */
  var dp = w2s(D.x, D.y), sz = Math.max(14, 0.9 * m) * (1 + D.alt / 60);
  g.fillStyle = 'rgba(0,0,0,.35)'; g.beginPath(); g.arc(dp[0] + D.alt * 0.25 * m * 0.2, dp[1] + D.alt * 0.25 * m * 0.2, sz * 0.7, 0, 7); g.fill();
  g.save(); g.translate(dp[0], dp[1]); g.rotate(D.hd);
  g.strokeStyle = '#222'; g.lineWidth = 3; g.beginPath(); g.moveTo(-sz * 0.6, -sz * 0.6); g.lineTo(sz * 0.6, sz * 0.6); g.moveTo(sz * 0.6, -sz * 0.6); g.lineTo(-sz * 0.6, sz * 0.6); g.stroke();
  [[-1, -1], [1, -1], [1, 1], [-1, 1]].forEach(function (k) { g.fillStyle = D.flying ? 'rgba(200,230,255,.85)' : '#9aa'; g.beginPath(); g.arc(k[0] * sz * 0.6, k[1] * sz * 0.6, sz * 0.32, 0, 7); g.fill(); });
  g.fillStyle = '#ff7043'; g.beginPath(); g.moveTo(0, -sz * 0.55); g.lineTo(sz * 0.22, -sz * 0.1); g.lineTo(-sz * 0.22, -sz * 0.1); g.fill();
  g.fillStyle = '#263238'; g.fillRect(-sz * 0.2, -sz * 0.1, sz * 0.4, sz * 0.35);
  g.restore();
}
function drawCam() {
  if (!camCv) return;
  renderCam(camCv, 320);
  var g = camCv.getContext('2d');
  if (D.alt < 0.3) { g.fillStyle = '#ff9800'; g.beginPath(); g.arc(160, 120, 70, 0, 7); g.fill(); g.fillStyle = '#fff'; g.font = 'bold 80px sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText('H', 160, 124); g.textAlign = 'start'; g.textBaseline = 'alphabetic'; return; }
  if (!D.camPose || !samePose(D.camPose)) return;
  var k = 320 / camWork.width;
  D.camDets.forEach(function (d) {
    if (d.conf < D.conf) return;
    var b = d.box, col = matchCls(d.cls, 'person') ? '#ff3b30' : matchCls(d.cls, 'car') ? '#1e88ff' : '#ffb300';
    g.strokeStyle = col; g.lineWidth = 2; g.strokeRect(b[0] * k, b[1] * k, (b[2] - b[0]) * k, (b[3] - b[1]) * k);
    var t = zhc(String(d.cls).toLowerCase()) + ' ' + d.conf.toFixed(2); g.font = 'bold 12px sans-serif';
    var tw = g.measureText(t).width + 6; g.fillStyle = col; g.fillRect(b[0] * k, b[1] * k - 15, tw, 15); g.fillStyle = '#fff'; g.fillText(t, b[0] * k + 3, b[1] * k - 3);
  });
}
var uiTick = 0;
function frame() {
  if (!active()) { rafId = 0; return; }
  drawMap(); drawCam();
  if (++uiTick % 6 === 0) uiSync();
  rafId = requestAnimationFrame(frame);
}
/* 沒在跑積木時，相機也持續偵測，讓學員看見 AI 在做什麼 */
function autoDetect() {
  if (!active()) return;
  if (D.alt > 0.3 && Y.model && !samePose(D.camPose)) detectNow().catch(function (e) { setYStatus('⚠ ' + e.message); });
}

/* 對答案 */
function score() {
  if (!D.answers || !D.answers.length) { D.result = '這張地圖還沒有答案檔（老師可以用下面的「標答案」建立）'; uiSync(); return; }
  var pins = D.pins.map(function (p) { return Object.assign({ used: false }, p); }), byCls = {};
  D.answers.forEach(function (t) {
    t._hit = false;
    var best = null, bd = 1e9;
    pins.forEach(function (p) {
      if (p.used || !(p.cls === t.cls || matchCls(p.cls, t.cls))) return;
      var d = Math.hypot(p.x - t.x, p.y - t.y); if (d <= (t.r || MATCH_R) && d < bd) { bd = d; best = p; }
    });
    if (best) { best.used = true; t._hit = true; }
    var c = byCls[t.cls] = byCls[t.cls] || { hit: 0, all: 0 }; c.all++; if (t._hit) c.hit++;
  });
  var wrong = pins.filter(function (p) { return !p.used; }).length;
  D.showAns = true;
  D.result = '<b>對答案</b><br>' + Object.keys(byCls).map(function (k) { return '找到' + esc(zhc(k)) + ' ' + byCls[k].hit + ' / ' + byCls[k].all; }).join('<br>') +
    '<br>標錯（附近沒有目標）' + wrong + ' 個<br>飛行時間 ' + fmtT(D.flightT) + '｜剩餘電量 ' + Math.round(D.bat) + '%' +
    '<br><span class="drSmall">綠圈＝找到　紅圈＝漏掉</span>';
  uiSync();
}

/* 匯出／讀入（格式和自由接線板的專案檔相同，多了 board 與 drone 欄位，雲端存檔也走這裡） */
function exportProject() {
  var data = { version: 1, board: BOARD_ID, parts: [], connections: [], drone: { map: D.map ? D.map.id : 'C0', conf: D.conf } };
  try { data.blocks = Blockly.Xml.domToText(Blockly.Xml.workspaceToDom(workspace)); } catch (e) { /* 忽略 */ }
  return data;
}
function importProject(obj) {
  if (!active()) B2iBoard.switchTo(BOARD_ID);
  if (obj.drone) {
    if (obj.drone.conf) setConf(obj.drone.conf);
    if (obj.drone.map) loadMap(obj.drone.map);
  }
  if (obj.blocks) {
    var t2d = (Blockly.utils && Blockly.utils.xml && Blockly.utils.xml.textToDom) || Blockly.Xml.textToDom;
    workspace.clear(); Blockly.Xml.domToWorkspace(t2d(obj.blocks), workspace);
  }
  return 'project';
}
function download(name, text) {
  var a = document.createElement('a'); a.href = URL.createObjectURL(new Blob([text], { type: 'application/json' })); a.download = name; a.click();
  setTimeout(function () { URL.revokeObjectURL(a.href); }, 3000);
}
function setConf(v) { D.conf = +v; var c = $('drConf'); if (c) c.value = D.conf; var t = $('drConfV'); if (t) t.textContent = D.conf.toFixed(2); }

function bindUI() {
  var wrap = $('drMapWrap');
  $('drMap').addEventListener('change', function (e) { if (B.on) { log('⚠ 任務執行中不能換地圖'); e.target.value = D.map.id; return; } loadMap(e.target.value); });
  $('drConf').addEventListener('input', function (e) { setConf(e.target.value); });
  $('drRate').addEventListener('click', function (e) {
    var r = e.target.dataset && e.target.dataset.r; if (!r) return; D.rate = +r;
    [].forEach.call($('drRate').children, function (b) { b.classList.toggle('on', b === e.target); });
  });
  $('drReset').addEventListener('click', function () { if (B.on) simStop(); setTimeout(function () { resetDrone(); log('↺ 已重設：無人機回到起飛點、電池充滿'); }, 80); });
  $('drScoreBtn').addEventListener('click', function () { if (D.showAns && D.result) { D.showAns = false; D.result = null; uiSync(); } else score(); });
  $('drExp').addEventListener('click', function () { var d = new Date(); download('無人機任務_' + (d.getMonth() + 1) + d.getDate() + '_' + d.getHours() + d.getMinutes() + '.json', JSON.stringify({ fmt: 'b2iwiring', v: 1, project: exportProject(), savedAt: d.toISOString() })); });
  $('drImp').addEventListener('click', function () {
    var inp = document.createElement('input'); inp.type = 'file'; inp.accept = '.json';
    inp.onchange = function () { var f = inp.files[0]; if (!f) return; f.text().then(function (t) { try { var o = JSON.parse(t); importProject(o.project || o); log('📂 已讀入 ' + f.name); } catch (e) { log('⚠ 讀入失敗：' + e.message); } }); };
    inp.click();
  });
  $('drModel').addEventListener('click', function () {
    var inp = document.createElement('input'); inp.type = 'file'; inp.accept = '.onnx';
    inp.onchange = async function () {
      var f = inp.files[0]; if (!f) return;
      try { setYStatus('載入你的模型…'); Y.custom = await createModel(new Uint8Array(await f.arrayBuffer()), '我的模型（' + f.name + '）'); D.camPose = null; setYStatus('AI：' + Y.custom.label + '，認得 ' + Y.custom.names.join('、')); log('🧠 已換成 ' + f.name); }
      catch (e) { setYStatus('⚠ 模型載入失敗：' + e.message); }
    };
    inp.click();
  });
  $('drAnsBtn').addEventListener('click', function () {
    D.editAns = !D.editAns; $('drAns').hidden = !D.editAns;
    if (D.editAns && !D.answers) D.answers = [];
    $('drAnsBtn').textContent = D.editAns ? '✏ 標答案中（再按一下結束）' : '✏ 老師：標答案';
    uiSync();
  });
  $('drAnsCls').addEventListener('change', function (e) { D.ansCls = e.target.value; });
  $('drAnsDl').addEventListener('click', function () {
    if (!D.map) return;
    download(D.map.file.replace(/\.(png|jpe?g)$/i, '.json'), JSON.stringify({ map: D.map.file, width_m: D.map.width_m, home: home(), targets: (D.answers || []).map(function (t) { var o = { cls: t.cls, x: t.x, y: t.y }; if (t.r) o.r = t.r; return o; }) }, null, 1));
  });
  mapCv.addEventListener('mousemove', function (e) {
    if (!D.img) return;
    var r = mapCv.getBoundingClientRect(), w = s2w(e.clientX - r.left, e.clientY - r.top), mm = $('drMouse');
    var inside = w[0] >= 0 && w[1] >= 0 && w[0] <= D.wm && w[1] <= D.hm;
    mm.hidden = !inside; if (inside) mm.textContent = '滑鼠位置　x ' + r1(w[0]) + '　y ' + r1(w[1]) + '（公尺）';
  });
  mapCv.addEventListener('mouseleave', function () { $('drMouse').hidden = true; });
  mapCv.addEventListener('click', function (e) {
    if (!D.editAns || !D.img) return;
    var r = mapCv.getBoundingClientRect(), w = s2w(e.clientX - r.left, e.clientY - r.top);
    if (w[0] < 0 || w[1] < 0 || w[0] > D.wm || w[1] > D.hm) return;
    if (D.ansCls === 'H') { D.map.home = [r1(w[0]), r1(w[1])]; if (!B.on) resetDrone(); uiSync(); return; }
    var i = D.answers.findIndex(function (t) { return Math.hypot(t.x - w[0], t.y - w[1]) < 1.5; });
    if (i >= 0) D.answers.splice(i, 1);
    else D.answers.push({ cls: D.ansCls, x: r1(w[0]), y: r1(w[1]), r: D.ansCls === '異常' ? 6 : undefined });
    uiSync();
  });
  if (window.ResizeObserver) {
    resizeObs = new ResizeObserver(function () { if (root) root.classList.toggle('narrow', root.clientWidth < 620); });
    resizeObs.observe(root);
  }
}
var resizeObs = null;

/* ══════════════════════════════════════════════════════════════════
   6. 掛載／卸載
   ══════════════════════════════════════════════════════════════════ */
function reloadWorkspace() {
  if (!window.workspace) return;
  try { var x = Blockly.Xml.workspaceToDom(workspace); workspace.clear(); Blockly.Xml.domToWorkspace(x, workspace); } catch (e) { console.warn('[ext-drone] reload', e); }
}
function paneLabel(id) { var p = window.cpEl ? cpEl(id) : $(id); return p ? p.querySelector('.blbl') : null; }
function mount() {
  var wrap = $('boardWrap'); if (!wrap) return;
  var st = $('bdStage'); if (st) st.style.display = 'none';
  root = $('drRoot');
  if (!root) { root = wrap.ownerDocument.createElement('div'); root.id = 'drRoot'; root.innerHTML = HTML; wrap.appendChild(root); }
  mapCv = $('drMapCv'); camCv = $('drCamCv');
  bindUI();
  saved = { bl: {}, gj: GJ.forBlock.b2i_prog, ga: GA.forBlock.b2i_prog, gm: GM.forBlock.b2i_prog, tb: window.makeToolbox, hide: [] };
  ['zh', 'en', 'vi'].forEach(function (l) { saved.bl[l] = {}; Object.keys(PROG_LABEL).forEach(function (k) { saved.bl[l][k] = BL[l][k]; BL[l][k] = PROG_LABEL[k]; }); });
  applyBlockLabels(lang);
  GJ.forBlock.b2i_prog = progGJ; GA.forBlock.b2i_prog = progGA; GM.forBlock.b2i_prog = progGM;
  window.makeToolbox = droneToolbox;
  var la = paneLabel('cpA'), lm = paneLabel('cpM');
  saved.la = la && la.textContent; saved.lm = lm && lm.textContent;
  if (la) la.textContent = 'C++ 風格（示意）'; if (lm) lm.textContent = 'Python（pymavlink 風格示意）';
  ['detachBtn', 'b3dBtn', 'brCap'].forEach(function (id) { var e = $(id); if (e) { saved.hide.push([e, e.style.display]); e.style.display = 'none'; } });
  addBigBtn();
  var hasDrone = window.workspace && workspace.getAllBlocks(false).some(function (b) { return /^dr_/.test(b.type); });
  if (hasDrone) reloadWorkspace(); else setTimeout(function () { loadEx('dr_basic'); }, 0);
  setConf(D.conf);
  if (!D.map) loadMap('C0'); else { $('drMap').value = D.map.id; resetDrone(); }
  loadYolo().then(function () { D.camPose = null; }).catch(function () {});
  if (!rafId) rafId = requestAnimationFrame(frame);
  clearInterval(autoTimer); autoTimer = setInterval(autoDetect, 300);
  uiSync();
}
/* ⛶ 放大：讓整個無人機面板（含「▶ 執行」）蓋滿瀏覽器視窗，再按一次或按 Esc 還原 */
function setBig(on) {
  var cp = $('cpB'), b = $('drBigBtn'); if (!cp) return;
  cp.classList.toggle('dr-big', on);
  if (b) { b.textContent = on ? '⤡ 還原（Esc）' : '⛶ 放大'; b.classList.toggle('on', on); }
  if (window.workspace && !on) setTimeout(function () { Blockly.svgResize(workspace); }, 50);
}
function bigKey(e) { if (e.key === 'Escape' && $('cpB') && $('cpB').classList.contains('dr-big')) setBig(false); }
function addBigBtn() {
  if ($('drBigBtn')) return;
  var ref = $('detachBtn') || $('simRunBtn'); if (!ref) return;
  var b = document.createElement('button');
  b.id = 'drBigBtn'; b.textContent = '⛶ 放大'; b.title = '地圖和相機放大到整個視窗（再按一次或按 Esc 還原）';
  b.addEventListener('click', function () { setBig(!$('cpB').classList.contains('dr-big')); });
  ref.parentNode.insertBefore(b, ref.nextSibling);
  document.addEventListener('keydown', bigKey);
}
function removeBigBtn() {
  setBig(false);
  var b = $('drBigBtn'); if (b) b.remove();
  document.removeEventListener('keydown', bigKey);
}
function unmount() {
  removeBigBtn();
  clearInterval(autoTimer); autoTimer = 0;
  if (resizeObs) { resizeObs.disconnect(); resizeObs = null; }
  if (rafId) { cancelAnimationFrame(rafId); rafId = 0; }
  if (saved) {
    ['zh', 'en', 'vi'].forEach(function (l) { Object.assign(BL[l], saved.bl[l]); });
    applyBlockLabels(lang);
    GJ.forBlock.b2i_prog = saved.gj; GA.forBlock.b2i_prog = saved.ga; GM.forBlock.b2i_prog = saved.gm;
    window.makeToolbox = saved.tb;
    var la = paneLabel('cpA'), lm = paneLabel('cpM');
    if (la && saved.la) la.textContent = saved.la; if (lm && saved.lm) lm.textContent = saved.lm;
    saved.hide.forEach(function (h) { h[0].style.display = h[1]; });
    saved = null;
  }
  if (root) { root.remove(); root = null; } mapCv = camCv = null;
  var st = $('bdStage'); if (st) st.style.display = '';
  reloadWorkspace();
}

B2iBoard.register({
  id: BOARD_ID,
  name: { zh: '✈ 無人機任務板', en: '✈ Drone Mission', vi: '✈ Drone Mission' },
  html: '',
  css: CSS,
  wires: [],
  paintList: [],
  paintPin: function () {},
  stateInit: function () {},
  bindUI: mount,
  onLeave: unmount,
  exList: EX_LIST,
  examples: EXAMPLES,
  defineBlocks: defineDroneBlocks,
  beforeRun: function () {
    if (!D.img) { log('⚠ 地圖還沒載入'); return false; }
    var keepLog = $('drLog'); if (keepLog) keepLog.innerHTML = '';
    D.log = [];
    resetDrone();
    log('▶ 任務開始（地圖：' + D.map.name + '）');
  },
  afterRun: function () {
    if (D.flying) { D.mode = '任務中止（停在空中）'; log('⏹ 任務中止：無人機還在空中，按「↺ 重設」回到起飛點'); }
    else log('⏹ 任務結束｜飛行時間 ' + fmtT(D.flightT) + '｜剩餘電量 ' + Math.round(D.bat) + '%｜標記 ' + D.pins.length + ' 個');
    uiSync();
  },
  onLoadEx: function (name) { if (EX_MAP[name] && (!D.map || D.map.id !== EX_MAP[name])) loadMap(EX_MAP[name]); }
});

/* 雲端存檔／讀檔都經過 B2iWiring：無人機板啟用時改存無人機專案 */
(function patchSave() {
  var W = window.B2iWiring; if (!W) return;
  var oe = W.exportData, oi = W.importData;
  W.exportData = function () { return active() ? exportProject() : oe.apply(W, arguments); };
  W.importData = function (obj) { return obj && obj.board === BOARD_ID ? importProject(obj) : oi.apply(W, arguments); };
})();

/* 一開啟就切到無人機板（課程用的 B2iTool.html 只載入這一塊擴展板） */
window.addEventListener('load', function () { setTimeout(function () { if (B2iBoard.boards[BOARD_ID] && !active()) B2iBoard.switchTo(BOARD_ID); }, 0); });

})();
