"use strict";

const runtimes = [
  "https://fastly.jsdelivr.net/pyodide/v0.27.7/full/",
  "https://cdn.jsdelivr.net/pyodide/v0.27.7/full/",
];
let engine;

async function loadRuntime(modules, runtime) {
  importScripts(`${runtime}pyodide.js`);
  const python = await loadPyodide({ indexURL: runtime });
  await python.loadPackage("numpy");
  for (const [name, source] of Object.entries(modules)) {
    python.FS.writeFile(`/home/pyodide/${name}`, source);
  }
  python.runPython(`
import json
import sys
sys.path.insert(0, "/home/pyodide")
from flatbread_game import play_game, play_custom

def encode_game(question, seed):
    return json.dumps(play_game(int(question), int(seed)))

def encode_custom(payload):
    return json.dumps(play_custom(json.loads(payload)))
`);
  return {
    game: python.globals.get("encode_game"),
    custom: python.globals.get("encode_custom"),
  };
}

async function prepare(modules) {
  let failure;
  for (const runtime of runtimes) {
    try { return await loadRuntime(modules, runtime); }
    catch (error) { failure = error; }
  }
  throw failure || new Error("模拟器加载失败，请重试。");
}

self.onmessage = async ({ data: { id, question, seed, custom, modules } }) => {
  try {
    engine ??= prepare(modules);
    const encode = await engine;
    const game = custom
      ? JSON.parse(encode.custom(JSON.stringify(custom)))
      : JSON.parse(encode.game(question, String(seed)));
    game.algorithm_commit = "__COMMIT__";
    self.postMessage({ id, game });
  } catch (error) {
    engine = null;
    self.postMessage({ id, error: error.message || String(error) });
  }
};
