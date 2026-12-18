"use strict";

(() => {
  const pending = new Map();
  const branch = new URLSearchParams(location.search).get("branch") === "W" ? "W" : "main";
  const repo = "Susuny001/Unknown_Project";
  let loading;
  document.getElementById("switch-branch").hidden = false;
  document.title = `${branch} · 烧饼搜寻回放`;
  let worker;
  let workerCommit;
  let nextRequest = 0;
  let database;
  let temporary = false;
  const recent = new Map();

  async function history(mode, operation, fallback) {
    if (!temporary) {
      try {
        return await historyOperation(mode, operation);
      } catch {
        // Private browsing and storage quotas must not discard a solved game.
        temporary = true;
        const note = document.createElement("p");
        note.textContent = "浏览器存储不可用，新回放仅保留在本页。请在关闭前下载。";
        note.className = "muted";
        document.getElementById("history").before(note);
      }
    }
    return fallback();
  }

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

  function startWorker(release) {
    const active = new Worker(`./online-worker.js?v=${release.simulator}${release.runtime ? "&local" : ""}`);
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

  async function resolveRelease() {
    const release = await window.flatbreadRelease(branch);
    const version = document.getElementById("build-version");
    version.textContent = `${branch} · ${release.commit.slice(0, 8)}`;
    version.href = `https://github.com/${repo}/commit/${release.commit}`;
    version.title = release.fallback ? "无法核对最新提交，使用已加载的分支版本" : "查看算法版本";
    if (release.fallback) version.textContent += " · 本地版本";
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
      worker = startWorker(release);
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
    await history("readwrite", store => store.put(game), () => {
      recent.set(game.id, game);
      if (recent.size > 30) recent.delete(recent.keys().next().value);
    });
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
      const games = await history("readonly", store => store.getAll(), () => [...recent.values()]);
      return games
        .sort((a, b) => b.created_at.localeCompare(a.created_at))
        .map((game) => ({ ...game.result, id: game.id, created_at: game.created_at, actions: undefined }));
    }
    const match = /^\/api\/games\/([0-9a-f]{32})$/.exec(path);
    if (match) {
      const game = await history("readonly", store => store.get(match[1]), () => recent.get(match[1]));
      if (game) return game;
    }
    throw new Error("回放不存在。");
  }

  window.replayOnline = { request, randomSeed, runSeries, loadRelease };
})();
