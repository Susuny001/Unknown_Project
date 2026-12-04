"use strict";

const $ = (id) => document.getElementById(id);
const map = $("map");
const ctx = map.getContext("2d");
const seek = $("seek");
const online = window.replayOnline;
let replayDownload;
const controls = [seek, $("restart"), $("play"), $("finish")];
const state = { game: null, steps: [], route: [], time: 0, end: 0, span: 2140, playing: false, frame: 0, busy: false,
  robotView: false, logRows: [], logShown: 0, logActive: -1 };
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

function loadGame(game, autoplay = false) {
  pause();
  state.game = game;
  let position = [0, 0];
  let elapsed = 0;
  state.route = [position];
  state.steps = game.result.actions.map((action) => {
    const step = { ...action, begin: elapsed, from: position };
    elapsed = action.elapsed_s;
    position = action.position_m;
    if (action.action === "move") state.route.push(position);
    return step;
  });
  state.end = game.result.time_until_strategy_stops_s;
  state.time = 0;
  state.span = Math.max(2000, ...state.route.flat().map(Math.abs)) + 140;
  seek.max = Math.max(0.01, state.end);
  controls.forEach((control) => { control.disabled = false; });
  const verdict = $("verdict");
  verdict.classList.toggle("pass", game.result.passes);
  verdict.textContent = game.result.passes ? `本局达标 ≤${game.result.threshold_seconds}s` : `本局超线 ${game.result.threshold_seconds}s`;
  if (!game.result.complete) verdict.textContent = "本局有漏吃";
  const download = $("download");
  if (online) {
    if (replayDownload) URL.revokeObjectURL(replayDownload);
    replayDownload = URL.createObjectURL(new Blob([JSON.stringify(game)], { type: "application/json" }));
    download.href = replayDownload;
    download.download = `flatbread-q${game.scenario.question}-${game.scenario.seed}.json`;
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
  const markers = [[xp(playback.current[0]), yp(playback.current[1])]];
  const breadMarker = (channel, x, y, kind, bearingOnly = false) => {
    const px = xp(x);
    const py = yp(y);
    const color = breadColors[kind];
    const shifts = [[0, 0], [18, 0], [-18, 0], [0, -18], [0, 18], [14, -14], [-14, 14], [-14, -14], [14, 14]];
    const [dx, dy] = shifts.find(([a, b]) => markers.every(([mx, my]) => Math.hypot(px + a - mx, py + b - my) >= 17)) ?? shifts[0];
    const [cx, cy] = [px + dx, py + dy];
    markers.push([cx, cy]);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.1;
    if (dx || dy) {
      ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(cx, cy); ctx.stroke();
      ctx.beginPath(); ctx.arc(px, py, 1.8, 0, 2 * Math.PI); ctx.fillStyle = color; ctx.fill();
    }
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
  const version = game.algorithm_commit ? ` · 算法 ${game.algorithm_commit.slice(0, 8)}` : "";
  const detail = $("map-detail");
  detail.textContent = `第 ${game.scenario.question} 问 · 种子 ${game.scenario.seed}${orientation}${version}`;
  detail.hidden = false;
}

function render() {
  const playback = stateAt(state.time);
  draw(playback);
  renderLog(playback.completed);
  seek.value = state.time;
  $("clock").textContent = `${formatTime(state.time)} / ${formatTime(state.end)}`;
  const result = state.game?.result;
  const showResult = result && (!state.robotView || state.time >= state.end);
  $("eaten").textContent = !result ? "—" : showResult ? `${playback.eaten.size}/${result.total}` : String(playback.eaten.size);
  $("duration").textContent = showResult ? formatTime(result.collection_time_s) : "—";
  $("mean").textContent = showResult ? result.seconds_per_flatbread.toFixed(1) : "—";
  $("verdict").hidden = !showResult;
  const activity = playback.action ? describe(playback.action, state.robotView) : result ? "回放结束" : "";
  const confirmation = result && !state.robotView && playback.action && state.time > result.collection_time_s && result.complete;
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
    const mean = document.createElement("span"); mean.textContent = `${item.seconds_per_flatbread.toFixed(1)} 秒/个`;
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

function loadSeries(games) {
  const misses = games.filter(({ result }) => !result.complete).length;
  const passes = games.filter(({ result }) => result.passes).length;
  let streak = 0;
  let longest = 0;
  for (const { result } of games) {
    streak = result.passes ? streak + 1 : 0;
    longest = Math.max(longest, streak);
  }
  const verdict = $("series-result");
  verdict.textContent = passes === 10 ? "十局达标" : "未达十连";
  verdict.classList.toggle("pass", passes === 10);
  $("series-summary").textContent = `${passes}/10 局达标 · 最长 ${longest} 连 · ${10 - misses}/10 局全吃完`;
  const rows = $("series-games");
  rows.replaceChildren();
  for (const game of games) {
    const { result } = game;
    const button = document.createElement("button");
    button.type = "button";
    button.className = "history-item";
    button.textContent = `${result.seed} · ${result.eaten}/${result.total} · ${result.seconds_per_flatbread.toFixed(2)} 秒/个 · ${result.passes ? "达标" : "未达标"}`;
    button.addEventListener("click", () => {
      if (!state.busy) loadGame(game);
    });
    rows.append(button);
  }
  $("series").hidden = false;
}

$("create-game").addEventListener("submit", async (event) => {
  event.preventDefault();
  if (state.busy) return;
  tell();
  const entry = $("seed").value.trim();
  const series = online && event.submitter?.id === "new-series";
  const seed = entry ? Number(entry) : series ? online.randomSeed() : null;
  if (entry && (!/^-?\d+$/.test(entry) || !Number.isSafeInteger(seed)
      || (series && !Number.isSafeInteger(seed + 9)))) {
    tell("种子请填写有效整数，或留空随机生成。");
    return;
  }
  state.busy = true;
  pause();
  $("new-game").disabled = $("new-series").disabled = true;
  $("loading").hidden = false;
  const question = Number(document.querySelector('input[name="question"]:checked').value);
  try {
    if (series) {
      $("series").hidden = true;
      const games = await online.runSeries(question, seed, (round) => {
        $("loading-copy").textContent = `正在评测第 ${round}/10 局`;
      });
      loadSeries(games);
      loadGame(games[0]);
    } else {
      $("loading-copy").textContent = "正在生成并模拟新局";
      loadGame(await request("/api/games", { question, seed }), true);
    }
    await refreshHistory();
  } catch (error) { tell(error.message); }
  finally {
    state.busy = false;
    $("new-game").disabled = $("new-series").disabled = false;
    $("loading").hidden = true;
  }
});

$("play").addEventListener("click", () => state.playing ? pause() : play());
$("restart").addEventListener("click", () => jump(0));
$("finish").addEventListener("click", () => jump(state.game.result.collection_time_s));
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
  online.loadRelease().catch(() => {});
}
new ResizeObserver(render).observe(map);
render();
refreshHistory().then(async (history) => {
  if (!history.length || state.busy || state.game) return;
  const game = await request(`/api/games/${history[0].id}`);
  if (!state.busy && !state.game) loadGame(game);
}).catch((error) => tell(error.message));
