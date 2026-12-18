"use strict";

importScripts("./runtime.js" + self.location.search);
let engine;

async function prepare(modules) {
  const python = await loadFlatbreadRuntime(modules);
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

self.onmessage = async ({ data: { id, question, seed, custom, modules } }) => {
  try {
    engine ??= prepare(modules);
    const encode = await engine;
    const game = custom
      ? JSON.parse(encode.custom(JSON.stringify(custom)))
      : JSON.parse(encode.game(question, String(seed)));
    self.postMessage({ id, game });
  } catch (error) {
    engine = null;
    self.postMessage({ id, error: error.message || String(error) });
  }
};
