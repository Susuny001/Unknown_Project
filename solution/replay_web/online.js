"use strict";

(() => {
  const pending = new Map();
  let worker;
  let workerCommit;
  let nextRequest = 0;
  let database;

  function openHistory() {
    database ??= new Promise((resolve, reject) => {
      const open = indexedDB.open("flatbread-replay", 1);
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
    const active = new Worker("./online-worker.__COMMIT__.js");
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

  async function loadRelease() {
    const response = await fetch("./release.__COMMIT__.json", { cache: "no-cache" });
    if (!response.ok) throw new Error("无法加载本页对应的算法包，请刷新页面。");
    const bytes = await response.arrayBuffer();
    const digest = Array.from(new Uint8Array(await crypto.subtle.digest("SHA-256", bytes)),
      x => x.toString(16).padStart(2, "0")).join("");
    if (digest !== "__RELEASE_SHA256__") throw new Error("算法包校验失败，请刷新页面。");
    const release = JSON.parse(new TextDecoder().decode(bytes));
    if (release.commit !== "__COMMIT__") throw new Error("算法包与本页版本不同。");
    const version = document.getElementById("build-version");
    version.textContent = `算法 ${release.commit.slice(0, 8)} · Q3 ${release.targets["3"]} · Q4 ${release.targets["4"]}`;
    version.href = `https://github.com/Susuny001/Unknown_Project/tree/${release.commit}/solution`;
    version.hidden = false;
    window.replayOnline.onRelease?.(release);
    return release;
  }

  async function createGame(question, seed, release, custom) {
    let modules;
    if (!worker || workerCommit !== release.commit) {
      if (worker) worker.terminate();
      worker = startWorker();
      workerCommit = release.commit;
      modules = release.modules;
    }
    const game = await new Promise((resolve, reject) => {
      const id = ++nextRequest;
      pending.set(id, { resolve, reject });
      worker.postMessage(custom
        ? { id, custom, modules }
        : { id, question, seed, modules });
    });
    const expected = release.targets[String(question)];
    if (game.algorithm_commit !== release.commit || game.algorithm_entrypoint !== expected) {
      throw new Error("运行算法与已显示版本不符，回放未保存。");
    }
    await historyOperation("readwrite", (store) => store.put(game));
    return game;
  }

  async function runSeries(question, seed, progress, completed) {
    const release = await loadRelease();
    const games = [];
    for (let index = 0; index < 10; index++) {
      progress(index + 1);
      const game = await createGame(question, seed + index, release);
      games.push(game);
      completed?.(index + 1, game);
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
