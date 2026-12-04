"use strict";

const runtime = "https://cdn.jsdelivr.net/pyodide/v0.27.7/full/";
let engine;

async function prepare(modules) {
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
from flatbread_game import play_game

def encode_game(question, seed):
    return json.dumps(play_game(int(question), int(seed)))
`);
  return python.globals.get("encode_game");
}

self.onmessage = async ({ data: { id, question, seed, modules } }) => {
  try {
    engine ??= prepare(modules);
    const encode = await engine;
    const game = JSON.parse(encode(question, String(seed)));
    self.postMessage({ id, game });
  } catch (error) {
    self.postMessage({ id, error: error.message || String(error) });
  }
};
