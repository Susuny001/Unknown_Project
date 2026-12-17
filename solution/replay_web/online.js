"use strict";

(() => {
  const pending = new Map();
  const branch = new URLSearchParams(location.search).get("branch") === "W" ? "W" : "main";
  const repo = "Susuny001/Unknown_Project";
  const sha = /^[0-9a-f]{40}$/;
  let pinned;
  let loading;
  document.getElementById("switch-branch").hidden = false;
  document.title = `${branch} · 烧饼搜寻回放`;
  let worker;
  let workerCommit;
  let nextRequest = 0;
  let database;

  function openHistory() {
    database ??= new Promise((resolve, reject) => {
      const open = indexedDB.open(branch === "main" ? "flatbread-replay" : "flatbread-replay-W", 1);
      open.onupgradeneeded = () => open.result.createObjectStore("games", { keyPath: "id" });
      open.onsuccess = () => resolve(open.result);
      open.onerror = () => reject(open.error);
    });
    return database;
  }

  async function historyOperation(mode, operation) {
    const db = await openHistory();
    return new Promise((resolve, reject) => {
      const transaction = db.transaction("games", mode);
      const action = operation(transaction.objectStore("games"));
      transaction.oncomplete = () => resolve(action.result);
      transaction.onerror = () => reject(transaction.error);
      transaction.onabort = () => reject(transaction.error);
    });
  }

  function randomSeed() {
    const words = crypto.getRandomValues(new Uint32Array(2));
    return (words[0] & 0xffff) * 0x100000000 + words[1];
  }

  function startWorker() {
    const active = new Worker("./online-worker.js");
    active.onmessage = ({ data: { id, game, error } }) => {
      const reply = pending.get(id);
      if (!reply) return;
      pending.delete(id);
      if (error) {
        reply.reject(new Error(error));
        active.terminate();
        worker = null;
      } else {
        reply.resolve(game);
      }
    };
    active.onerror = () => {
      for (const reply of pending.values()) reply.reject(new Error("模拟器加载失败，请重试。"));
      pending.clear();
      active.terminate();
      worker = null;
    };
    return active;
  }

  // Pages publishes the main simulator. Only the search policy changes.
  // Pin all requests for one evaluation to the same immutable Git object.
  async function remotePolicy() {
    if (pinned && Date.now() < pinned.expires) return pinned;
    const response = await fetch(`https://api.github.com/repos/${repo}/git/ref/heads/${branch}`, {
      cache: "no-cache", signal: AbortSignal.timeout(12000),
    });
    if (!response.ok) throw new Error(`无法查询 ${branch} 分支（HTTP ${response.status}），请稍后重试。`);
    const ref = await response.json();
    const commit = ref.object?.sha;
    if (!sha.test(commit) || ref.ref !== `refs/heads/${branch}`) throw new Error("分支版本信息无效。");
    if (pinned?.commit === commit) {
      pinned.expires = Date.now() + 60000;
      return pinned;
    }
    for (const prefix of [`https://raw.githubusercontent.com/${repo}/${commit}`,
                          `https://cdn.jsdelivr.net/gh/${repo}@${commit}`]) {
      try {
        const source = await fetch(`${prefix}/solution/flatbread_search.py`, { signal: AbortSignal.timeout(12000) });
        if (!source.ok) continue;
        const policy = await source.text();
        if (!policy.includes("def solve(")) continue;
        pinned = { commit, policy, expires: Date.now() + 60000 };
        return pinned;
      } catch { /* Try the other host with the same commit. */ }
    }
    throw new Error(`无法加载 ${branch} 算法，请重试。`);
  }

  async function resolveRelease() {
    const response = await fetch("./release.json", { cache: "no-cache" });
    if (!response.ok) throw new Error("无法加载当前算法版本。");
    const release = await response.json();
    if (!sha.test(release.commit) || !release.modules) throw new Error("算法版本信息无效。");
    release.simulator = release.commit;
    if ((release.branch || "main") !== branch) {
      const { commit, policy } = await remotePolicy();
      release.modules["flatbread_search.py"] = policy;
      release.commit = commit;
    }
    const version = document.getElementById("build-version");
    version.textContent = `${branch} · ${release.commit.slice(0, 8)}`;
    version.href = `https://github.com/${repo}/commit/${release.commit}`;
    version.hidden = false;
    return release;
  }

  function loadRelease() {
    loading ??= resolveRelease().finally(() => { loading = null; });
    return loading;
  }

  async function createGame(question, seed, release, custom) {
    let modules;
    const bundle = release.simulator + release.commit;
    if (!worker || workerCommit !== bundle) {
      if (worker) worker.terminate();
      worker = startWorker();
      workerCommit = bundle;
      modules = release.modules;
    }
    const game = await new Promise((resolve, reject) => {
      const id = ++nextRequest;
      pending.set(id, { resolve, reject });
      worker.postMessage(custom
        ? { id, custom, modules }
        : { id, question, seed, modules });
    });
    game.algorithm_commit = release.commit;
    game.algorithm_branch = branch;
    game.simulator_commit = release.simulator;
    await historyOperation("readwrite", (store) => store.put(game));
    return game;
  }

  async function runSeries(question, seed, progress) {
    const release = await loadRelease();
    const games = [];
    for (let index = 0; index < 10; index++) {
      progress(index + 1);
      games.push(await createGame(question, seed + index, release));
    }
    return games;
  }

  async function request(path, body) {
    if (path === "/api/games" && body) {
      const release = await loadRelease();
      if (body.custom) {
        return createGame(body.custom.question, body.custom.seed, release, body.custom);
      }
      return createGame(body.question, body.seed ?? randomSeed(), release);
    }
    if (path === "/api/history") {
      const games = await historyOperation("readonly", (store) => store.getAll());
      return games
        .sort((a, b) => b.created_at.localeCompare(a.created_at))
        .map((game) => ({ ...game.result, id: game.id, created_at: game.created_at, actions: undefined }));
    }
    const match = /^\/api\/games\/([0-9a-f]{32})$/.exec(path);
    if (match) {
      const game = await historyOperation("readonly", (store) => store.get(match[1]));
      if (game) return game;
    }
    throw new Error("回放不存在。");
  }

  window.replayOnline = { request, randomSeed, runSeries, loadRelease };
})();
