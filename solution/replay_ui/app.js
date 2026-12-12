"use strict";

// Do not present a capped legacy Q3 game as a qualified result.
function q3Qualified(game) {
  const r = game.result;
  if (Number(game.scenario?.question ?? r.question) !== 3) return true;
  if (r.q3_eligibility?.rule === "q3.full-field.v1") return r.q3_eligibility.eligible === true;
  return Number.isInteger(r.total) && r.total < 16 && r.complete === true &&
    r.course_strategy?.coverage_certificate === true && r.course_strategy?.count_cap_unruled_out === false;
}



const $ = (id) => document.getElementById(id);
const map = $("map");
const ctx = map.getContext("2d");
const seek = $("seek");
const online = window.replayOnline;
let replayDownload;
const controls = [seek, $("restart"), $("play"), $("finish")];
const state = { game: null, steps: [], route: [], time: 0, end: 0, lastBite: null, span: 2140, playing: false, frame: 0, busy: false,
  robotView: false, logRows: [], logShown: 0, logActive: -1 };
const editorState = { maps: { 3: [], 4: [] }, question: 3, active: false, selected: null, drag: null,
  view: { width: 0, height: 0, scale: 1, ox: 0, oy: 0 } };
const EDITOR_KEY = "flatbread-maps-v1";
const MAX_BREADS = 16;
const labels = { move: "直线行走", switch: "切换频道", listen: "停车测向", identify: "近距识别", eat: "接触取食" };
const reception = { absent: "无信号", strong: "近场过强", bearing: "取得示向度" };
const theme = getComputedStyle(document.documentElement);
const breadColors = ["--food", "--first", "--second", "--repeat", "--eaten"].map((name) => theme.getPropertyValue(name).trim());

function formatTime(seconds) {
  const whole = Math.max(0, Math.floor(seconds));
  const pad = (value) => String(value).padStart(2, "0");
  const h = Math.floor(whole / 3600);
  return `${h ? `${pad(h)}:` : ""}${pad(Math.floor(whole / 60) % 60)}:${pad(whole % 60)}`;
}

function meanAtStop(result) {
  const elapsed = result.time_until_strategy_stops_s;
  return Number.isFinite(elapsed) && elapsed >= 0 && Number.isInteger(result.total) && result.total > 0
    ? elapsed / result.total : NaN;
}

async function request(path, body) {
  if (online) return online.request(path, body);
  const response = await fetch(path, body === undefined ? {} : {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
  });
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || "请求失败");
  return data;
}

function tell(message = "") { $("message").textContent = message; }
const metric = (n, digits = 1) => Number.isFinite(n) && n >= 0 ? n.toFixed(digits) : "—";
function evidenceOf(game) {
  const r = game?.result || {}, s = r.course_strategy || {}, q = Number(game?.scenario?.question ?? r.question);
  const record = q === 3 && r.q3_eligibility?.rule === "q3.full-field.v1" ? r.q3_eligibility : null;
  const values = [record?.full_field, s.coverage_certificate].filter(v => typeof v === "boolean");
  const certificate = values.includes(false) ? false : values.includes(true) ? true : null;
  const explicit = q === 3 ? record?.eligible : q === 4 ? s.eligible_for_course_acceptance : null;
  let eligible = null;
  if (r.complete === false || explicit === false || certificate === false || s.count_cap_unruled_out === true) eligible = false;
  else if (Number.isFinite(meanAtStop(r)) && r.complete === true && certificate === true && explicit === true && r.eaten === r.total && Number.isInteger(r.total) && r.total > 0) eligible = true;
  return {certificate, eligible};
}
function evidenceWords(value, yes, no) { return value === true ? yes : value === false ? no : "未验证"; }
function runStatus(mode, label, detail = "") {
  $("run-state").parentElement.dataset.state = mode;
  $("run-state").textContent = label; $("run-detail").textContent = detail;
}
function showReceipt(game, visible) {
  const ev = evidenceOf(game);
  for (const [id, value, yes, no] of [["coverage",ev.certificate,"已确认","未覆盖全域"],["eligibility",ev.eligible,"可计时","不计时"]]) {
    const el = $(id); el.dataset.tone = !visible ? "" : value === true ? "good" : value === false ? "warn" : "";
    el.textContent = visible ? evidenceWords(value,yes,no) : game ? "回放结束后显示" : "未验证";
  }
  $("evidence-note").textContent = visible && ev.eligible === false ? "本局耗时仅供复盘，不计入验收。" :
    "读取回放中的覆盖证据，不作为正式盲测结论。";
}
function setRunControls(busy) {
  state.busy = busy;
  [$("new-game"), $("new-series"), $("seed"), $("editor-run"), ...document.querySelectorAll('input[name="question"]')].forEach(el => { el.disabled = busy; });
  $("loading").hidden = !busy;
  $("empty-map").hidden = busy || !!state.game || editorState.active;
}
function runStarted(question, seed, custom = false) {
  setRunControls(true); pause();
  const detail = `Q${question} · ${custom ? "自定地图 · " : ""}${seed == null ? "随机种子" : "种子 " + seed}`;
  runStatus("busy", "运行中", detail); $("loading-copy").textContent = "正在运行" + (custom ? "自定义地图" : "模拟");
}
function runFinished(game) {
  runStatus("done", "已生成回放", `Q${game.scenario.question} · 种子 ${game.scenario.seed}`);
}

function loadGame(game, autoplay = false) {
  if (editorState.active) setEditorActive(false);
  pause();
  state.game = game;
  let position = [0, 0];
  let elapsed = 0;
  state.lastBite = null;
  state.route = [position];
  state.steps = game.result.actions.map((action) => {
    const step = { ...action, begin: elapsed, from: position };
    elapsed = action.elapsed_s;
    position = action.position_m;
    if (action.action === "move") state.route.push(position);
    if (action.action === "eat" && action.result === true) state.lastBite = elapsed;
    return step;
  });
  state.end = Number.isFinite(game.result.time_until_strategy_stops_s) ? game.result.time_until_strategy_stops_s : elapsed;
  state.time = 0;
  state.span = Math.max(2000, ...state.route.flat().map(Math.abs)) + 140;
  seek.max = Math.max(0.01, state.end);
  controls.forEach((control) => { control.disabled = false; });
  $("finish").disabled = state.lastBite === null;
  const result = game.result;
  const verdict = $("verdict");
  verdict.classList.toggle("pass", result.complete === true);
  verdict.textContent = result.complete === true ? "已收齐" : result.complete === false ? "未收齐" : "未验证";
  $("readout-source").textContent = `当前回放 · Q${game.scenario.question} · 种子 ${game.scenario.seed}` + (game.custom ? " · 自定地图" : "");
  const download = $("download");
  if (online) {
    if (replayDownload) URL.revokeObjectURL(replayDownload);
    replayDownload = URL.createObjectURL(new Blob([JSON.stringify(game)], { type: "application/json" }));
    download.href = replayDownload;
    download.download = `flatbread-q${game.scenario.question}-${game.scenario.seed}${game.custom ? "-map" : ""}.json`;
  } else {
    download.href = `/api/games/${game.id}?download=1`;
  }
  download.hidden = false;
  document.querySelectorAll(".history-item").forEach((item) => {
    item.setAttribute("aria-current", String(item.dataset.id === game.id));
  });
  loadLog();
  showGameDetails();
  render();
  if (autoplay) play();
}

function stateAt(time) {
  const trace = [[0, 0]];
  const visits = new Map();
  const eaten = new Set();
  const channelStations = new Map();
  const signals = new Map();
  const located = new Map();
  let current = [0, 0];
  let motion = [0, 0];
  let action = null;
  let completed = 0;
  for (const step of state.steps) {
    if (step.elapsed_s > time) {
      action = step;
      if (step.action === "move") {
        const part = Math.min(1, Math.max(0, (time - step.begin) / step.duration_s));
        motion = [step.position_m[0] - step.from[0], step.position_m[1] - step.from[1]];
        current = [step.from[0] + motion[0] * part, step.from[1] + motion[1] * part];
        trace.push(current);
      }
      break;
    }
    completed++;
    current = step.position_m;
    if (step.action === "move") {
      trace.push(current);
      motion = [current[0] - step.from[0], current[1] - step.from[1]];
    } else if (step.action === "listen") {
      const key = current.join(",");
      visits.set(key, current);
      if (step.result === "bearing" || step.result === "strong") {
        if (!channelStations.has(step.channel)) channelStations.set(step.channel, new Set());
        const stations = channelStations.get(step.channel);
        stations.add(key);
        const stage = Math.min(3, stations.size);
        signals.set(step.channel, { point: current, bearing: step.bearing_deg, stage });
      }
    } else if (step.action === "identify" && Array.isArray(step.result)) {
      located.set(step.channel, step.result);
    } else if (step.action === "eat" && step.result) {
      eaten.add(step.channel);
      located.set(step.channel, current);
    }
  }
  return { trace, visits, signals, located, eaten, current, motion, action, completed };
}

function draw(playback) {
  if (editorState.active) { drawEditor(); return; }
  const width = map.clientWidth;
  const height = map.clientHeight;
  if (!width || !height) return;
  const dpi = Math.min(2, window.devicePixelRatio || 1);
  const bw = Math.round(width * dpi);
  const bh = Math.round(height * dpi);
  if (map.width !== bw || map.height !== bh) { map.width = bw; map.height = bh; }
  ctx.setTransform(dpi, 0, 0, dpi, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const span = state.robotView ? Math.max(2000, ...playback.trace.flat().map(Math.abs)) + 140 : state.span;
  const scale = Math.max(0.015, Math.min(width - 35, height - 42) / (2 * span));
  const ox = width / 2;
  const oy = height / 2;
  const xp = (x) => ox + x * scale;
  const yp = (y) => oy - y * scale;
  const circle = (x, y, r, fill, stroke) => {
    ctx.beginPath(); ctx.arc(xp(x), yp(y), r, 0, 2 * Math.PI);
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.stroke(); }
  };
  const line = (points, color, widthValue) => {
    if (!points.length) return;
    ctx.beginPath();
    points.forEach(([x, y], i) => { if (i) ctx.lineTo(xp(x), yp(y)); else ctx.moveTo(xp(x), yp(y)); });
    ctx.strokeStyle = color; ctx.lineWidth = widthValue; ctx.stroke();
  };
  const breadMarker = (channel, x, y, kind, bearingOnly = false) => {
    const cx = xp(x);
    const cy = yp(y);
    const color = breadColors[kind];
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.1;
    ctx.beginPath(); ctx.arc(cx, cy, 8.3, 0, 2 * Math.PI);
    ctx.fillStyle = bearingOnly ? "#fcfefa" : color;
    ctx.fill();
    if (bearingOnly) ctx.setLineDash([2, 2]);
    else ctx.strokeStyle = "#fcfefa";
    ctx.stroke();
    ctx.font = "750 9.5px system-ui";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillStyle = bearingOnly ? color : kind ? "#ffffff" : "#302615";
    ctx.fillText(String(channel), cx, cy + 0.25);
    ctx.restore();
  };
  ctx.lineWidth = 1.4;
  circle(0, 0, 1800 * scale, "#e6f1e9", "#9cb8a6");
  for (let n = -2000; n <= 2000; n += 500) {
    line([[n, -1950], [n, 1950]], n === 0 ? "#a9c4b2" : "#d6e5da", n === 0 ? 1.2 : 0.65);
    line([[-1950, n], [1950, n]], n === 0 ? "#a9c4b2" : "#d6e5da", n === 0 ? 1.2 : 0.65);
    if (n && n % (width < 650 ? 1000 : 500) === 0) {
      ctx.fillStyle = "#60796b"; ctx.font = "10px system-ui";
      ctx.fillText(String(n), xp(n) - 12, yp(0) + 13);
      ctx.fillText(String(n), xp(0) + 5, yp(n) + 4);
    }
  }
  ctx.fillStyle = "#4c6c5c"; ctx.font = "700 11px system-ui";
  ctx.fillText("x (m)", xp(1920) + 3, yp(0) - 7);
  ctx.fillText("y (m)", xp(0) - 34, yp(1920) - 2);

  const showFood = $("show-targets").checked;
  const showCover = !state.robotView && $("show-cover").checked && showFood;
  const breads = state.robotView
    ? Array.from(playback.located, ([channel, position]) => ({ channel, position, direction_deg: null }))
    : state.game?.scenario.flatbreads || [];
  if (showCover) {
    for (const bread of breads) {
      if (playback.eaten.has(bread.channel)) continue;
      const [x, y] = bread.position;
      const radius = bread.reception_radius * scale;
      if (bread.direction_deg === null) circle(x, y, radius, "#35806312", "#31846835");
      else {
        const angle = -bread.direction_deg * Math.PI / 180;
        ctx.beginPath(); ctx.moveTo(xp(x), yp(y));
        ctx.arc(xp(x), yp(y), radius, angle - Math.PI / 2, angle + Math.PI / 2);
        ctx.closePath(); ctx.fillStyle = "#bd713919"; ctx.fill(); ctx.strokeStyle = "#a35e333a"; ctx.stroke();
      }
    }
  }
  if (!state.robotView && $("show-route").checked) {
    ctx.setLineDash([4, 6]); line(state.route, "#60978391", 1.2); ctx.setLineDash([]);
  }
  const pendingMarkers = [];
  if (state.robotView && showFood) {
    for (const [channel, signal] of playback.signals) {
      if (playback.located.has(channel)) continue;
      const [x, y] = signal.point;
      const color = breadColors[signal.stage];
      if (Number.isFinite(signal.bearing)) {
        const angle = signal.bearing * Math.PI / 180;
        const dx = Math.cos(angle);
        const dy = Math.sin(angle);
        const along = x * dx + y * dy;
        const reach = Math.min(1500, Math.max(0, -along + Math.sqrt(Math.max(0, along ** 2 + 1800 ** 2 - x ** 2 - y ** 2))));
        ctx.setLineDash([5, 4]);
        line([[x, y], [x + reach * dx, y + reach * dy]], color, 1.1);
        ctx.setLineDash([]);
        pendingMarkers.push([channel, x + reach * 0.56 * dx, y + reach * 0.56 * dy, signal.stage]);
      } else {
        pendingMarkers.push([channel, x, y, signal.stage]);
      }
    }
  }
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  line(playback.trace, "#227b61", 2.3);
  for (const [x, y] of playback.visits.values()) {
    ctx.lineWidth = 1;
    circle(x, y, 3, "#84998d", "#fcfefa");
  }
  for (const bread of breads) {
    const collected = playback.eaten.has(bread.channel);
    if (!collected && !showFood) continue;
    const [x, y] = bread.position;
    if (!collected && bread.direction_deg !== null) {
      const theta = bread.direction_deg * Math.PI / 180;
      const tip = [x + 185 * Math.cos(theta), y + 185 * Math.sin(theta)];
      line([[x, y], tip], "#9a5835", 1.6);
      line([[tip[0] - 56 * Math.cos(theta - 0.45), tip[1] - 56 * Math.sin(theta - 0.45)], tip,
        [tip[0] - 56 * Math.cos(theta + 0.45), tip[1] - 56 * Math.sin(theta + 0.45)]], "#9a5835", 1.6);
    }
    breadMarker(bread.channel, x, y, collected ? 4 : playback.signals.get(bread.channel)?.stage ?? 0);
  }
  for (const [channel, x, y, stage] of pendingMarkers) {
    breadMarker(channel, x, y, stage, true);
  }
  const [rx, ry] = playback.current;
  ctx.lineWidth = 2;
  circle(rx, ry, 9.3, "#16624c", "#ffffff");
  let direction = Math.atan2(-playback.motion[1], playback.motion[0]);
  if (!playback.motion.some(Boolean)) direction = -Math.PI / 2;
  ctx.save(); ctx.translate(xp(rx), yp(ry)); ctx.rotate(direction);
  ctx.beginPath(); ctx.moveTo(5, 0); ctx.lineTo(-2.7, 4); ctx.lineTo(-2.7, -4); ctx.closePath();
  ctx.fillStyle = "#ffffff"; ctx.fill(); ctx.restore();
}

/* ---------- 地图编辑器 ---------- */
const ARENA_EDGE = 1800;
const EDGE_SLACK = 1;
const EDGE_INSET = 1e-6;
function clamp(value, low, high) { return Math.min(high, Math.max(low, value)); }

function snapArenaPosition(x, y) {
  const distance = Math.hypot(x, y);
  if (!Number.isFinite(distance)) return null;
  const limit = ARENA_EDGE - EDGE_INSET;
  if (distance <= limit && Math.abs(x) <= limit && Math.abs(y) <= limit) return [x, y];
  const scale = limit / Math.max(distance, Math.abs(x), Math.abs(y));
  return [x * scale, y * scale];
}

function validBread(bread) {
  return bread && Number.isInteger(bread.channel) && bread.channel >= 1 && bread.channel <= 20
    && Array.isArray(bread.position) && bread.position.length === 2
    && bread.position.every((value) => Number.isFinite(value))
    && Number.isFinite(bread.reception_radius) && bread.reception_radius >= 1000 && bread.reception_radius <= 1500
    && (bread.direction_deg === null || bread.direction_deg === undefined
        || (Number.isFinite(bread.direction_deg) && bread.direction_deg >= 0 && bread.direction_deg < 360))
    && Math.hypot(...bread.position) <= ARENA_EDGE + EDGE_SLACK
    && bread.position.every((value) => Math.abs(value) <= ARENA_EDGE + EDGE_SLACK);
}

function normalizeBread(bread) {
  if (!bread || typeof bread !== "object") throw new Error("烧饼数据不是对象");
  const channel = Number(bread.channel);
  const position = Array.isArray(bread.position) ? bread.position.map(Number) : null;
  const radius = Number(bread.reception_radius ?? 1250);
  const rawDirection = bread.direction_deg;
  const direction = rawDirection === null || rawDirection === undefined || rawDirection === ""
    ? null : Number(rawDirection);
  const normalized = { channel, position, reception_radius: radius, direction_deg: direction };
  if (!validBread(normalized)) throw new Error("烧饼字段超出范围");
  normalized.position = snapArenaPosition(position[0], position[1]);
  return normalized;
}

function loadEditorMaps() {
  try {
    const saved = JSON.parse(localStorage.getItem(EDITOR_KEY) || "null");
    if (!saved || typeof saved !== "object") return;
    for (const question of [3, 4]) {
      const list = saved[question];
      if (Array.isArray(list)) {
        editorState.maps[question] = list.filter(validBread).slice(0, MAX_BREADS)
          .map((bread) => ({ ...bread, position: snapArenaPosition(bread.position[0], bread.position[1]) }));
      }
    }
  } catch (error) { /* 本地地图损坏时从空地图开始 */ }
}

function saveEditorMaps() {
  try { localStorage.setItem(EDITOR_KEY, JSON.stringify(editorState.maps)); }
  catch (error) { /* 存储不可用时仍允许本次编辑 */ }
  updateEditorPanel();
}

function currentMap() { return editorState.maps[editorState.question]; }

function nextChannel() {
  const used = new Set(currentMap().map((bread) => bread.channel));
  for (let channel = 1; channel <= 20; channel++) if (!used.has(channel)) return channel;
  return null;
}

function updateEditorPanel() {
  const list = currentMap();
  $("editor-count").textContent = `${list.length}/${MAX_BREADS} 枚`;
  $("editor-delete").disabled = editorState.selected === null;
  const bread = list[editorState.selected];
  $("editor-props").hidden = !bread || !editorState.active;
  if (bread) {
    $("edit-channel").value = bread.channel;
    $("edit-radius").value = Math.round(bread.reception_radius);
    $("edit-x").value = Math.round(bread.position[0]);
    $("edit-y").value = Math.round(bread.position[1]);
    $("edit-position").textContent = `x=${bread.position[0].toFixed(1)} m · y=${bread.position[1].toFixed(1)} m`;
    const directional = bread.direction_deg !== null && bread.direction_deg !== undefined;
    $("edit-omni").checked = !directional;
    $("edit-direction").disabled = !directional;
    $("edit-direction").value = directional ? bread.direction_deg.toFixed(1) : "";
    $("edit-direction-row").hidden = editorState.question !== 4;
  }
  $("editor-toggle").textContent = editorState.active ? "退出编辑" : "进入编辑";
  $("edit-badge").hidden = !editorState.active;
  map.classList.toggle("editing", editorState.active);
  for (const id of ["editor-random", "editor-clear", "editor-export"]) $(id).disabled = !editorState.active;
  $("editor-import").disabled = !editorState.active;
  $("editor-status").textContent = editorState.active
    ? `正在编辑第${editorState.question}问地图，改动自动保存在本机。点地图放烧饼，拖动移动，点选改参数。`
    : (list.length ? `第${editorState.question}问已保存 ${list.length} 枚烧饼，点「进入编辑」继续修改。` : "");
}

function drawEditor() {
  const width = map.clientWidth;
  const height = map.clientHeight;
  if (!width || !height) return;
  const dpi = Math.min(2, window.devicePixelRatio || 1);
  const bw = Math.round(width * dpi);
  const bh = Math.round(height * dpi);
  if (map.width !== bw || map.height !== bh) { map.width = bw; map.height = bh; }
  ctx.setTransform(dpi, 0, 0, dpi, 0, 0);
  ctx.clearRect(0, 0, width, height);
  const span = 2040;
  const scale = Math.max(0.015, Math.min(width - 35, height - 42) / (2 * span));
  const ox = width / 2;
  const oy = height / 2;
  editorState.view = { width, height, scale, ox, oy };
  const xp = (x) => ox + x * scale;
  const yp = (y) => oy - y * scale;
  const circle = (x, y, r, fill, stroke) => {
    ctx.beginPath(); ctx.arc(xp(x), yp(y), r, 0, 2 * Math.PI);
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.stroke(); }
  };
  const line = (points, color, widthValue) => {
    if (!points.length) return;
    ctx.beginPath();
    points.forEach(([x, y], i) => { if (i) ctx.lineTo(xp(x), yp(y)); else ctx.moveTo(xp(x), yp(y)); });
    ctx.strokeStyle = color; ctx.lineWidth = widthValue; ctx.stroke();
  };
  ctx.lineWidth = 1.4;
  circle(0, 0, 1800 * scale, "#e6f1e9", "#9cb8a6");
  for (let n = -2000; n <= 2000; n += 500) {
    line([[n, -1950], [n, 1950]], n === 0 ? "#a9c4b2" : "#d6e5da", n === 0 ? 1.2 : 0.65);
    line([[-1950, n], [1950, n]], n === 0 ? "#a9c4b2" : "#d6e5da", n === 0 ? 1.2 : 0.65);
    if (n && n % (width < 650 ? 1000 : 500) === 0) {
      ctx.fillStyle = "#60796b"; ctx.font = "10px system-ui"; ctx.textAlign = "left";
      ctx.fillText(String(n), xp(n) - 12, yp(0) + 13);
      ctx.fillText(String(n), xp(0) + 5, yp(n) + 4);
    }
  }
  ctx.fillStyle = "#4c6c5c"; ctx.font = "700 11px system-ui"; ctx.textAlign = "left";
  ctx.fillText("x (m)", xp(1920) + 3, yp(0) - 7);
  ctx.fillText("y (m)", xp(0) - 34, yp(1920) - 2);

  const list = currentMap();
  for (let index = 0; index < list.length; index++) {
    const bread = list[index];
    const [x, y] = bread.position;
    const radius = bread.reception_radius * scale;
    const directional = bread.direction_deg !== null && bread.direction_deg !== undefined;
    if (directional) {
      const angle = -bread.direction_deg * Math.PI / 180;
      ctx.beginPath(); ctx.moveTo(xp(x), yp(y));
      ctx.arc(xp(x), yp(y), radius, angle - Math.PI / 2, angle + Math.PI / 2);
      ctx.closePath(); ctx.fillStyle = "#bd713915"; ctx.fill(); ctx.strokeStyle = "#a35e3340"; ctx.stroke();
    } else {
      circle(x, y, radius, "#35806310", "#31846830");
    }
    if (directional) {
      const theta = bread.direction_deg * Math.PI / 180;
      line([[x, y], [x + 150 * Math.cos(theta), y + 150 * Math.sin(theta)]], "#9a5835", 1.4);
    }
    const selected = index === editorState.selected;
    ctx.save();
    ctx.lineWidth = selected ? 3 : 1.1;
    ctx.strokeStyle = selected ? "#145f3b" : "#fcfefa";
    ctx.beginPath(); ctx.arc(xp(x), yp(y), selected ? 10.5 : 9, 0, 2 * Math.PI);
    ctx.fillStyle = "#efb55f"; ctx.fill(); ctx.stroke();
    ctx.font = "750 9.5px system-ui"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.fillStyle = "#302615"; ctx.fillText(String(bread.channel), xp(x), yp(y) + 0.25);
    ctx.restore();
    ctx.fillStyle = "#60796b"; ctx.font = "10px system-ui"; ctx.textAlign = "center"; ctx.textBaseline = "alphabetic";
    ctx.fillText(`${Math.round(bread.reception_radius)} m`, xp(x), yp(y) + 24);
  }
  ctx.lineWidth = 2;
  circle(0, 0, 9.3, "#16624c", "#ffffff");
  ctx.fillStyle = "#16624c"; ctx.font = "700 11px system-ui"; ctx.textAlign = "left"; ctx.textBaseline = "alphabetic";
  ctx.fillText("机器狗起点", xp(0) + 14, yp(0) + 4);
  ctx.fillStyle = "#4c6c5c"; ctx.font = "12px system-ui";
  ctx.fillText(`第${editorState.question}问 · 在半径 1800 m 内点击放置烧饼（最多 ${MAX_BREADS} 枚）`, 12, 20);
}

function canvasWorld(event) {
  const rect = map.getBoundingClientRect();
  const px = event.clientX - rect.left;
  const py = event.clientY - rect.top;
  const { scale, ox, oy } = editorState.view;
  return { x: (px - ox) / scale, y: (oy - py) / scale, px, py };
}

function breadAt(px, py) {
  const list = currentMap();
  for (let index = list.length - 1; index >= 0; index--) {
    const [x, y] = list[index].position;
    const sx = editorState.view.ox + x * editorState.view.scale;
    const sy = editorState.view.oy - y * editorState.view.scale;
    if (Math.hypot(px - sx, py - sy) <= 13) return index;
  }
  return -1;
}

function editorPointerDown(event) {
  if (!editorState.active) return;
  const { x, y, px, py } = canvasWorld(event);
  const distance = Math.hypot(x, y);
  if (distance > ARENA_EDGE + EDGE_SLACK
      && (distance - ARENA_EDGE) * editorState.view.scale > 8) return;
  const position = snapArenaPosition(x, y);
  if (!position) return;
  const hit = breadAt(px, py);
  if (hit >= 0) {
    editorState.selected = hit;
    editorState.drag = { index: hit };
    map.setPointerCapture?.(event.pointerId);
    updateEditorPanel(); render();
    return;
  }
  if (currentMap().length >= MAX_BREADS) { tell(`最多 ${MAX_BREADS} 枚烧饼。`); return; }
  const channel = nextChannel();
  if (channel === null) { tell("1–20 频道已用完。"); return; }
  currentMap().push({ channel, position, reception_radius: 1250, direction_deg: null });
  editorState.selected = currentMap().length - 1;
  editorState.drag = { index: editorState.selected };
  map.setPointerCapture?.(event.pointerId);
  saveEditorMaps(); render();
}

function editorPointerMove(event) {
  if (!editorState.active) return;
  const { x, y } = canvasWorld(event);
  const drag = editorState.drag;
  if (!drag) {
    if (editorState.selected === null) $("edit-position").textContent = `光标 x=${x.toFixed(0)} m · y=${y.toFixed(0)} m`;
    return;
  }
  const bread = currentMap()[drag.index];
  if (!bread) return;
  const position = snapArenaPosition(x, y);
  if (!position) return;
  bread.position = position;
  render();
}

function editorPointerUp(event) {
  if (!editorState.drag) return;
  map.releasePointerCapture?.(event.pointerId);
  editorState.drag = null;
  saveEditorMaps(); render();
}

function updateSelected(patch) {
  const bread = currentMap()[editorState.selected];
  if (!bread) return;
  Object.assign(bread, patch);
  saveEditorMaps(); render();
}

function randomEditorMap() {
  const question = editorState.question;
  const total = 10 + Math.floor(Math.random() * 7);
  const channels = Array.from({ length: 20 }, (_, index) => index + 1);
  for (let i = channels.length - 1; i > 0; i--) {
    const j = Math.floor(Math.random() * (i + 1));
    [channels[i], channels[j]] = [channels[j], channels[i]];
  }
  editorState.maps[question] = channels.slice(0, total).map((channel) => {
    const distance = 1800 * Math.sqrt(Math.random());
    const angle = Math.PI * 2 * Math.random();
    return {
      channel,
      position: [distance * Math.cos(angle), distance * Math.sin(angle)],
      reception_radius: Math.round((1000 + Math.random() * 500) / 10) * 10,
      direction_deg: question === 4 && Math.random() < 0.5 ? Math.random() * 360 : null,
    };
  }).sort((a, b) => a.channel - b.channel);
  editorState.selected = null;
  saveEditorMaps(); render();
}

function exportEditorMap() {
  const payload = {
    question: editorState.question,
    seed: Number($("edit-seed").value.trim() || 0),
    flatbreads: currentMap(),
  };
  const link = document.createElement("a");
  link.href = URL.createObjectURL(new Blob([JSON.stringify(payload, null, 2)], { type: "application/json" }));
  link.download = `flatbread-q${editorState.question}-map.json`;
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
}

function importEditorMap(file) {
  const reader = new FileReader();
  reader.onload = () => {
    try {
      const data = JSON.parse(reader.result);
      const question = Number(data.question);
      if (![3, 4].includes(question) || !Array.isArray(data.flatbreads) || !data.flatbreads.length) {
        throw new Error("需要 question（3 或 4）和非空 flatbreads 列表");
      }
      const list = data.flatbreads.map(normalizeBread).slice(0, MAX_BREADS);
      if (new Set(list.map((bread) => bread.channel)).size !== list.length) throw new Error("频道有重复");
      if (question === 3) list.forEach((bread) => { bread.direction_deg = null; });
      editorState.maps[question] = list;
      editorState.question = question;
      editorState.selected = null;
      document.querySelector(`input[name="edit-question"][value="${question}"]`).checked = true;
      if (data.seed !== undefined) $("edit-seed").value = String(data.seed);
      saveEditorMaps(); render();
      tell(`已导入第${question}问地图，共 ${list.length} 枚。`);
    } catch (error) { tell(`导入失败：${error.message}`); }
  };
  reader.readAsText(file);
}

function setEditorActive(active) {
  editorState.active = active;
  if (!active) editorState.selected = null;
  if (active) {
    pause();
    controls.forEach((control) => { control.disabled = true; });
    tell();
  } else if (state.game) {
    controls.forEach((control) => { control.disabled = false; });
  }
  for (const id of ["show-targets", "show-cover", "show-route", "robot-view"]) $(id).disabled = active;
  updateEditorPanel();
  render();
}

async function runCustomMap() {
  if (state.busy) return;
  const list = currentMap();
  if (!list.length) { tell("先在地图上放置烧饼。"); return; }
  if (new Set(list.map((bread) => bread.channel)).size !== list.length) { tell("频道有重复。"); return; }
  const seedText = $("edit-seed").value.trim() || "0";
  const seed = Number(seedText);
  if (!/^-?\d+$/.test(seedText) || !Number.isSafeInteger(seed)) { tell("测向种子请填整数。"); return; }
  const scenario = {
    question: editorState.question,
    seed,
    flatbreads: list.map((bread) => ({
      channel: bread.channel,
      position: [bread.position[0], bread.position[1]],
      reception_radius: bread.reception_radius,
      direction_deg: editorState.question === 4 ? bread.direction_deg : null,
    })),
  };
  tell(); runStarted(editorState.question, seed, true);
  try {
    const game = await request("/api/games", { custom: scenario });
    setEditorActive(false);
    loadGame(game, true); runFinished(game);
    await refreshHistory().catch(e => tell("回放已生成；历史读取失败：" + e.message));
  } catch (error) { tell(error.message); runStatus("error", "运行失败", "未生成新回放"); }
  finally {
    setRunControls(false);
    updateEditorPanel();
  }
}

function describe(action, pending = false) {
  const details = [labels[action.action] || action.action];
  if (action.channel) details.push(`#${action.channel}`);
  if (action.action === "listen" && !pending) {
    details.push(reception[action.result]);
    if (Number.isFinite(action.bearing_deg)) details.push(`${action.bearing_deg.toFixed(2)}°`);
  } else if (action.action === "move") details.push(`${action.distance_m.toFixed(1)} 米`);
  else if (action.action === "identify" && !pending) details.push(action.result ? "已识别" : "未识别到");
  return details.join(" · ");
}

function loadLog() {
  state.logShown = 0;
  state.logActive = -1;
  state.logRows = state.steps.map((step) => {
    const item = document.createElement("li");
    item.hidden = true;
    const button = document.createElement("button");
    button.type = "button";
    button.className = "log-step";
    const stamp = document.createElement("time");
    const tenths = Math.round(step.elapsed_s * 10);
    stamp.textContent = `${formatTime(tenths / 10)}.${tenths % 10}`;
    const description = document.createElement("span");
    description.textContent = describe(step);
    button.append(stamp, description);
    button.addEventListener("click", () => jump(step.elapsed_s));
    item.append(button);
    return item;
  });
  $("log-rows").replaceChildren(...state.logRows);
  $("log-rows").scrollTop = 0;
}

function renderLog(completed) {
  const count = state.robotView ? completed : state.logRows.length;
  for (let i = Math.min(state.logShown, count); i < Math.max(state.logShown, count); i++) {
    state.logRows[i].hidden = i >= count;
  }
  state.logShown = count;
  $("log-count").textContent = state.game ? String(count) : "";
  const active = Math.min(count - 1, state.robotView ? completed - 1 : completed);
  if (active === state.logActive) return;
  state.logRows[state.logActive]?.firstElementChild.removeAttribute("aria-current");
  const row = state.logRows[active];
  row?.firstElementChild.setAttribute("aria-current", "step");
  state.logActive = active;
  revealCurrentLogRow();
}

function revealCurrentLogRow() {
  const row = state.logRows[state.logActive];
  if (!row || !$("action-log").open) return;
  const list = $("log-rows");
  const bottom = row.offsetTop + row.offsetHeight;
  if (row.offsetTop < list.scrollTop) list.scrollTop = row.offsetTop;
  else if (bottom > list.scrollTop + list.clientHeight) list.scrollTop = bottom - list.clientHeight;
}

function showGameDetails() {
  const { game, robotView } = state;
  if (!game) return;
  const directed = game.scenario.flatbreads.filter((bread) => bread.direction_deg !== null).length;
  const orientation = robotView ? "" : ` · 定向 ${directed} 枚`;
  const custom = game.custom ? " · 自定地图" : "";
  const version = game.algorithm_commit ? ` · 算法 ${game.algorithm_commit.slice(0, 8)}${game.algorithm_entrypoint ? " · " + game.algorithm_entrypoint : ""}` : "";
  const detail = $("map-detail");
  detail.textContent = `第 ${game.scenario.question} 问 · 种子 ${game.scenario.seed}${orientation}${custom}${version}`;
  detail.hidden = false;
}

function render() {
  const playback = stateAt(state.time);
  $("empty-map").hidden = !!state.game || editorState.active || state.busy;
  draw(playback);
  renderLog(playback.completed);
  seek.value = state.time;
  $("clock").textContent = `${formatTime(state.time)} / ${formatTime(state.end)}`;
  const result = state.game?.result;
  const showResult = result && (!state.robotView || state.time >= state.end);
  $("eaten").textContent = !result ? "—" : showResult ? `${Number.isInteger(result.eaten) ? result.eaten : "—"}/${Number.isInteger(result.total) ? result.total : "—"}` : String(playback.eaten.size);
  $("stop-duration").textContent = showResult ? metric(result.time_until_strategy_stops_s) : "—";
  $("stop-mean").textContent = showResult ? metric(meanAtStop(result)) : "—";
  const receiptKey = String(Boolean(showResult)) + ":" + String(state.robotView);
  if (render.lastGame !== state.game || render.receiptKey !== receiptKey) {
    showReceipt(state.game, Boolean(showResult)); render.lastGame = state.game; render.receiptKey = receiptKey;
  }
  $("verdict").hidden = !showResult;
  const activity = playback.action ? describe(playback.action, state.robotView) : result ? "回放结束" : "";
  const confirmation = result?.complete && !state.robotView && playback.action
    && state.lastBite !== null && state.time > state.lastBite;
  $("activity").textContent = confirmation ? `${activity} · 覆盖确认` : activity;
}

function tick(now) {
  if (!state.playing) return;
  if (!state.lastFrame) state.lastFrame = now;
  state.time = Math.min(state.end, state.time + Math.min(0.06, (now - state.lastFrame) / 1000) * Number($("rate").value));
  state.lastFrame = now;
  render();
  if (state.time < state.end) state.frame = requestAnimationFrame(tick);
  else pause();
}

function play() {
  if (!state.game || state.playing) return;
  if (state.time >= state.end) state.time = 0;
  state.playing = true;
  state.lastFrame = 0;
  setPlaybackIcon(true);
  state.frame = requestAnimationFrame(tick);
}

function pause() {
  state.playing = false;
  cancelAnimationFrame(state.frame);
  setPlaybackIcon(false);
}

function setPlaybackIcon(playing) {
  $("play-icon").setAttribute("href", playing ? "#i-pause" : "#i-play");
  const label = playing ? "暂停" : "播放";
  $("play").setAttribute("aria-label", label);
  $("play").title = label;
}

function jump(time) { pause(); state.time = time; render(); }

async function refreshHistory() {
  const history = await request("/api/history");
  const rows = $("history");
  $("history-count").textContent = `${history.length} 局`;
  rows.replaceChildren();
  if (!history.length) {
    const empty = document.createElement("p"); empty.className = "history-empty"; empty.textContent = "暂无回放";
    rows.append(empty);
  }
  for (const item of history) {
    const button = document.createElement("button");
    button.type = "button"; button.className = "history-item"; button.dataset.id = item.id;
    button.setAttribute("aria-current", String(item.id === state.game?.id));
    const title = document.createElement("span"); title.className = "history-top";
    const name = document.createElement("span"); name.textContent = `第 ${item.question} 问 · ${item.eaten}/${item.total}`;
    const mean = document.createElement("span"); mean.textContent = `${metric(meanAtStop(item))} 秒/个`;
    title.append(name, mean);
    const detail = document.createElement("span"); detail.className = "history-meta";
    detail.textContent = `${new Date(item.created_at).toLocaleString("zh-CN", { hour12: false })} · 种子 ${item.seed}`;
    button.append(title, detail);
    button.addEventListener("click", async () => {
      if (state.busy) return;
      tell();
      try { loadGame(await request(`/api/games/${item.id}`)); }
      catch (error) { tell(error.message); }
    });
    rows.append(button);
  }
  return history;
}

// A batch is an execution log, not an independent acceptance verdict.
let batch = [];
function paintBatch() {
  const finished = batch.filter(s => s.game), failed = batch.find(s => s.status === "failed");
  const running = batch.find(s => s.status === "running");
  $("series").hidden = false;
  $("series-result").textContent = failed ? "已中断" : finished.length === 10 ? "运行完成" : "运行中";
  $("series-result").classList.toggle("pass", finished.length === 10);
  const counted = finished.filter(s => evidenceOf(s.game).eligible === true).length;
  $("series-summary").textContent = `已完成 ${finished.length}/10 · 有计时资格 ${counted} 局` +
    (running ? ` · 正在运行第 ${running.index + 1} 局` : failed ? ` · 第 ${failed.index + 1} 局出错，未补局` : " · 仅展示本次运行");
  $("series-games").replaceChildren(...batch.map(slot => {
    const li = document.createElement("li"), btn = document.createElement("button");
    btn.type = "button"; btn.className = "batch-step"; btn.dataset.state = slot.status;
    const i = document.createElement("b"), label = document.createElement("span"), detail = document.createElement("small");
    i.textContent = String(slot.index + 1).padStart(2, "0");
    const word = {waiting:"待运行",running:"运行中",done:"已完成",failed:"失败",skipped:"未运行"}[slot.status];
    label.textContent = word + " · 种子 " + slot.seed;
    if (slot.game) {
      const r = slot.game.result, ev = evidenceOf(slot.game);
      detail.textContent = `${r.eaten ?? "—"}/${r.total ?? "—"} · ${metric(meanAtStop(r))} 秒/个 · ${evidenceWords(ev.eligible,"可计时","不计时")}`;
    } else detail.textContent = slot.error || (slot.status === "running" ? "等待模拟器返回" : "—");
    btn.disabled = !slot.game || state.busy;
    if (slot.game) btn.addEventListener("click", () => { if (!state.busy) loadGame(slot.game); });
    btn.append(i,label,detail); li.append(btn); return li;
  }));
}
$("create-game").addEventListener("submit", async (event) => {
  event.preventDefault(); if (state.busy) return; tell();
  const entry = $("seed").value.trim();
  const series = online && event.submitter?.id === "new-series";
  const seed = entry ? Number(entry) : series ? online.randomSeed() : null;
  if (entry && (!/^-?\d+$/.test(entry) || !Number.isSafeInteger(seed) || (series && !Number.isSafeInteger(seed + 9)))) {
    tell("种子请填写有效整数，或留空随机生成。"); runStatus("error", "种子无效", "未开始运行"); $("seed").focus(); return;
  }
  const question = Number(document.querySelector('input[name="question"]:checked').value);
  runStarted(question, seed);
  if (series) {
    batch = Array.from({length:10}, (_,index) => ({index, seed:seed+index, status:"waiting"}));
    paintBatch();
  }
  try {
    if (series) {
      const event = (round, game) => {
        const slot = batch[round-1];
        if (game) {slot.status = "done"; slot.game = game;}
        else {slot.status = "running"; $("loading-copy").textContent = `正在运行第 ${round}/10 局`; runStatus("busy","十局运行中",`Q${question} · 第 ${round}/10 局`);}
        paintBatch();
      };
      const games = await online.runSeries(question, seed, n => event(n), event);
      loadGame(games[0]); runStatus("done","十局运行完成","可点击已完成的局查看回放");
    } else {
      const game = await request("/api/games", {question,seed}); loadGame(game,true); runFinished(game);
    }
    await refreshHistory().catch(e => tell("回放已生成；历史读取失败：" + e.message));
  } catch (error) {
    tell(error.message); runStatus("error","运行失败",series ? "保留已完成的局" : "未生成新回放");
    if (series) {
      const active = batch.find(s => s.status === "running");
      if (active) {active.status = "failed"; active.error = error.message;}
      for (const s of batch) if (s.status === "waiting") s.status = "skipped";
    }
  } finally {
    setRunControls(false);
    if (series) {
      paintBatch();
      if (batch.every(s => s.status === "skipped")) { $("series-result").textContent = "未启动"; $("series-summary").textContent = "已完成 0/10 · 算法包未就绪，没有运行任何局。"; }
    }
    updateEditorPanel();
  }
});
$("play").addEventListener("click", () => state.playing ? pause() : play());
$("restart").addEventListener("click", () => jump(0));
$("finish").addEventListener("click", () => {
  if (state.lastBite !== null) jump(state.lastBite);
});
seek.addEventListener("input", () => jump(Number(seek.value)));
for (const id of ["show-targets", "show-cover", "show-route"]) $(id).addEventListener("change", render);
$("action-log").addEventListener("toggle", revealCurrentLogRow);
$("robot-view").addEventListener("click", () => {
  state.robotView = !state.robotView;
  $("robot-view").setAttribute("aria-pressed", String(state.robotView));
  $("show-cover").disabled = $("show-route").disabled = state.robotView;
  showGameDetails();
  render();
});
$("editor-toggle").addEventListener("click", () => setEditorActive(!editorState.active));
document.querySelectorAll('input[name="edit-question"]').forEach((input) => input.addEventListener("change", () => {
  editorState.question = Number(input.value);
  editorState.selected = null;
  updateEditorPanel();
  render();
}));
$("editor-random").addEventListener("click", () => { randomEditorMap(); tell(); });
$("editor-clear").addEventListener("click", () => {
  editorState.maps[editorState.question] = [];
  editorState.selected = null;
  saveEditorMaps(); render();
});
$("editor-delete").addEventListener("click", () => {
  if (editorState.selected === null) return;
  currentMap().splice(editorState.selected, 1);
  editorState.selected = null;
  saveEditorMaps(); render();
});
$("editor-run").addEventListener("click", runCustomMap);
$("editor-export").addEventListener("click", exportEditorMap);
$("editor-import").addEventListener("change", (event) => {
  const file = event.target.files?.[0];
  if (file) importEditorMap(file);
  event.target.value = "";
});
map.addEventListener("pointerdown", editorPointerDown);
map.addEventListener("pointermove", editorPointerMove);
map.addEventListener("pointerup", editorPointerUp);
map.addEventListener("pointercancel", editorPointerUp);
$("edit-channel").addEventListener("change", () => {
  const value = Number($("edit-channel").value);
  if (!Number.isInteger(value) || value < 1 || value > 20) { tell("频道须为 1–20 的整数。"); updateEditorPanel(); return; }
  if (currentMap().some((bread, index) => index !== editorState.selected && bread.channel === value)) {
    tell("这个频道已经有烧饼了。"); updateEditorPanel(); return;
  }
  updateSelected({ channel: value });
});
$("edit-radius").addEventListener("change", () => {
  const value = clamp(Math.round(Number($("edit-radius").value) || 1250), 1000, 1500);
  updateSelected({ reception_radius: value });
});
function updateSelectedPosition(axis, raw) {
  const bread = currentMap()[editorState.selected];
  if (!bread) return;
  const position = [bread.position[0], bread.position[1]];
  position[axis] = clamp(Number(raw) || 0, -ARENA_EDGE, ARENA_EDGE);
  const snapped = snapArenaPosition(position[0], position[1]);
  if (!snapped) return;
  updateSelected({ position: snapped });
}
$("edit-x").addEventListener("change", () => updateSelectedPosition(0, $("edit-x").value));
$("edit-y").addEventListener("change", () => updateSelectedPosition(1, $("edit-y").value));
$("edit-direction").addEventListener("change", () => {
  const value = clamp(Number($("edit-direction").value) || 0, 0, 359.9);
  updateSelected({ direction_deg: value });
});
$("edit-omni").addEventListener("change", () => {
  updateSelected({ direction_deg: $("edit-omni").checked ? null : 0 });
});
loadEditorMaps();
updateEditorPanel();

$("quit").addEventListener("click", async () => {
  if (state.busy) return;
  pause();
  try {
    await request("/api/quit", {});
    $("new-game").disabled = true; $("quit").disabled = true;
    tell("应用已退出。回放历史已保存，现在可以关闭页面。");
  } catch (error) { tell(error.message); }
});
if (online) {
  $("quit").hidden = true;
  $("new-series").hidden = false;
  online.onRelease = release => {
    $("release-short").textContent = release.commit.slice(0, 8);
    $("release-note").textContent = "算法包校验一致；展开的链接指向该版本源码。";
  };
  online.loadRelease().catch(error => {
    $("release-short").textContent = "未验证"; $("release-note").textContent = error.message;
    if (!state.busy && !state.game) { runStatus("error","版本未验证","可再次开局重试"); tell(error.message); }
  });
} else {
  $("release-short").textContent = "本地服务"; $("release-note").textContent = "本地服务未提供网页算法包校验。";
}
new ResizeObserver(render).observe(map);
render();
refreshHistory().then(async (history) => {
  if (!history.length || state.busy || state.game) return;
  const game = await request(`/api/games/${history[0].id}`);
  if (!state.busy && !state.game) loadGame(game);
}).catch((error) => tell(error.message));
