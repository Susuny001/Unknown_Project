"use strict";

// The static candidate contains no Python/Wasm engine. Never fetch an interpreter.
// A trusted preloaded offline host is used by the candidate's contract tests only.
let engine;
async function prepare(modules) {
  if (typeof self.openBundledPython !== "function") {
    throw new Error("候选包未随附离线 Python 运行环境；网页开局暂不可用。");
  }
  const python = await self.openBundledPython();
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
  return {game: python.globals.get("encode_game"), custom: python.globals.get("encode_custom")};
}

self.onmessage = async ({data: {id, question, seed, custom, modules}}) => {
  try {
    engine ??= prepare(modules);
    const encode = await engine;
    const game = custom
      ? JSON.parse(encode.custom(JSON.stringify(custom)))
      : JSON.parse(encode.game(question, String(seed)));
    game.algorithm_commit = "__COMMIT__";
    self.postMessage({id, game});
  } catch (error) {
    engine = null;
    self.postMessage({id, error: error.message || String(error)});
  }
};
