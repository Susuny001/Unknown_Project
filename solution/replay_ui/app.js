"use strict";

const $ = (id) => document.getElementById(id);
const map = $("map");
const ctx = map.getContext("2d");
const seek = $("seek");
const online = window.replayOnline;
let replayDownload;
const controls = [seek, $("restart"), $("play"), $("finish")];
const state = { game: null, steps: [], route: [], time: 0, end: 0, span: 2000, playing: false, frame: 0, busy: false };
const labels = { move: "直线行走", switch: "切换频道", listen: "停车测向", identify: "近距识别", eat: "接触取食" };
const reception = { absent: "无信号", strong: "近场过强", bearing: "取得示向度" };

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
  const directed = game.scenario.flatbreads.filter((bread) => bread.direction_deg !== null).length;
  const version = game.algorithm_commit ? ` · 算法 ${game.algorithm_commit.slice(0, 8)}` : "";
  $("map-detail").textContent = `第 ${game.scenario.question} 问 · 种子 ${game.scenario.seed} · 定向 ${directed} 枚${version}`;
  $("duration").textContent = formatTime(game.result.collection_time_s);
  $("mean").textContent = game.result.seconds_per_flatbread.toFixed(1);
  const verdict = $("verdict");
  verdict.hidden = false;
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
  render();
  if (autoplay) play();
}

function stateAt(time) {
  const trace = [[0, 0]];
  const visits = new Map();
  const eaten = new Set();
  let current = [0, 0];
  let motion = [0, 0];
  let action = null;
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
    current = step.position_m;
    if (step.action === "move") {
      trace.push(current);
      motion = [current[0] - step.from[0], current[1] - step.from[1]];
    } else if (step.action === "listen") {
      visits.set(current.join(","), current);
    } else if (step.action === "eat" && step.result) {
      eaten.add(step.channel);
    }
  }
  return { trace, visits, eaten, current, motion, action };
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
  const scale = Math.max(0.015, Math.min(width - 35, height - 60) / (2 * state.span));
  const ox = width / 2;
  const oy = (height - 27) / 2;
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
      ctx.fillStyle = "#60796b"; ctx.font = "10px system-ui";
      ctx.fillText(String(n), xp(n) - 12, yp(0) + 13);
      ctx.fillText(String(n), xp(0) + 5, yp(n) + 4);
    }
  }
  ctx.fillStyle = "#4c6c5c"; ctx.font = "700 11px system-ui";
  ctx.fillText("x (m)", xp(1920) + 3, yp(0) - 7);
  ctx.fillText("y (m)", xp(0) + 5, yp(1920) - 2);

  const showFood = $("show-targets").checked;
  const showCover = $("show-cover").checked && showFood;
  const breads = state.game?.scenario.flatbreads || [];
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
  if ($("show-route").checked) {
    ctx.setLineDash([4, 6]); line(state.route, "#60978391", 1.2); ctx.setLineDash([]);
  }
  ctx.lineJoin = "round";
  ctx.lineCap = "round";
  line(playback.trace, "#227b61", 2.3);
  for (const [x, y] of playback.visits.values()) {
    ctx.lineWidth = 1.1; circle(x, y, 3.4, "#dcf2e5", "#28785b");
  }
  for (const bread of breads) {
    const collected = playback.eaten.has(bread.channel);
    if (!collected && !showFood) continue;
    const [x, y] = bread.position;
    ctx.lineWidth = 1.2;
    circle(x, y, collected ? 4.5 : 5.4, collected ? "#2a8966" : "#efb55f", "#ffffff");
    if (!collected && bread.direction_deg !== null) {
      const theta = bread.direction_deg * Math.PI / 180;
      const tip = [x + 185 * Math.cos(theta), y + 185 * Math.sin(theta)];
      line([[x, y], tip], "#9a5835", 1.6);
      line([[tip[0] - 56 * Math.cos(theta - 0.45), tip[1] - 56 * Math.sin(theta - 0.45)], tip,
        [tip[0] - 56 * Math.cos(theta + 0.45), tip[1] - 56 * Math.sin(theta + 0.45)]], "#9a5835", 1.6);
    }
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

function describe(action, game) {
  if (!game) return "开局后显示当前动作";
  if (!action) return "回放结束，记录已保存";
  const details = [labels[action.action] || action.action];
  if (action.channel) details.push(`频道 ${action.channel}`);
  if (action.action === "listen") {
    details.push(reception[action.result]);
    if (action.bearing_deg !== null) details.push(`${action.bearing_deg.toFixed(2)}°`);
  } else if (action.action === "move") details.push(`${action.distance_m.toFixed(1)} 米`);
  else if (action.action === "identify") details.push(action.result ? "在识别范围内" : "这次未识别到");
  if (state.time > game.result.collection_time_s && game.result.complete) details.push("完成后的覆盖确认");
  return details.join(" · ");
}

function render() {
  const playback = stateAt(state.time);
  draw(playback);
  seek.value = state.time;
  $("clock").textContent = `${formatTime(state.time)} / ${formatTime(state.end)}`;
  $("eaten").textContent = state.game ? `${playback.eaten.size}/${state.game.result.total}` : "—";
  $("activity").textContent = describe(playback.action, state.game);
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
  $("play").textContent = "暂停";
  state.frame = requestAnimationFrame(tick);
}

function pause() {
  state.playing = false;
  cancelAnimationFrame(state.frame);
  $("play").textContent = "播放";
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
