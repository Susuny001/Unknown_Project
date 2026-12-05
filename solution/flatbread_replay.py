"""Local flatbread replay app. Launches the user's browser on a loopback address."""

from __future__ import annotations

import argparse
import json
import os
import re
import secrets
import sys
import threading
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit
from flatbread_game import play_custom, play_game
from flatbread_simulator import TIME_LIMITS

ASSETS = Path(__file__).resolve().parent / "replay_ui"
FILES = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/styles.css": ("styles.css", "text/css; charset=utf-8"),
}
GAME_ROUTE = re.compile(r"/api/games/([0-9a-f]{32})\Z")
MAX_JS_INTEGER = 2**53 - 1


def default_history_dir() -> Path:
    if sys.platform == "win32" and os.environ.get("LOCALAPPDATA"):
        root = Path(os.environ["LOCALAPPDATA"])
    elif sys.platform == "darwin":
        root = Path.home() / "Library" / "Application Support"
    else:
        root = Path(os.environ.get("XDG_DATA_HOME", Path.home() / ".local" / "share"))
    return root / "FlatbreadReplay" / "history"


class ReplayStore:
    def __init__(self, directory: Path) -> None:
        self.directory = directory
        self.directory.mkdir(parents=True, exist_ok=True)

    def save_game(self, question: int, seed: int) -> dict:
        return self._save(play_game(question, seed))

    def save_custom(self, payload: dict) -> dict:
        return self._save(play_custom(payload))

    def _save(self, game: dict) -> dict:
        game_id = game["id"]
        temporary = self.directory / f"{game_id}.tmp"
        destination = self.directory / f"{game_id}.json"
        temporary.write_text(json.dumps(game, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")
        temporary.replace(destination)
        return game

    def load(self, game_id: str) -> dict:
        return json.loads((self.directory / f"{game_id}.json").read_text(encoding="utf-8"))

    def history(self) -> list[dict]:
        games = []
        for path in self.directory.glob("*.json"):
            if not re.fullmatch(r"[0-9a-f]{32}", path.stem):
                continue
            try:
                game = self.load(path.stem)
                result = game["result"]
                summary = {key: result[key] for key in ("question", "seed", "eaten", "total",
                                                        "time_until_strategy_stops_s", "passes")}
                if summary["total"] <= 0:
                    continue
                summary["seconds_per_flatbread"] = summary["time_until_strategy_stops_s"] / summary["total"]
                summary.update(id=game["id"], created_at=game["created_at"])
                games.append(summary)
            except (OSError, ValueError, KeyError, TypeError):
                continue
        return sorted(games, key=lambda game: (game["created_at"], game["id"]), reverse=True)


class ReplayServer(ThreadingHTTPServer):
    def __init__(self, port: int, store: ReplayStore) -> None:
        super().__init__(("127.0.0.1", port), Handler)
        self.store = store
        self.origin = f"http://127.0.0.1:{self.server_port}"


class Handler(BaseHTTPRequestHandler):
    server: ReplayServer

    def log_message(self, *args) -> None:
        pass

    def send_bytes(self, status: int, mime: str, data: bytes, *, download: str | None = None) -> None:
        self.send_response(status)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if download is not None:
            self.send_header("Content-Disposition", f'attachment; filename="{download}"')
        self.end_headers()
        self.wfile.write(data)

    def send_json(self, status: int, value, *, download: str | None = None) -> None:
        self.send_bytes(status, "application/json; charset=utf-8", json.dumps(value, ensure_ascii=False).encode("utf-8"),
                        download=download)

    def do_GET(self) -> None:
        target = urlsplit(self.path)
        asset = FILES.get(target.path)
        if asset is not None:
            filename, mime = asset
            self.send_bytes(HTTPStatus.OK, mime, (ASSETS / filename).read_bytes())
            return
        if target.path == "/api/history":
            self.send_json(HTTPStatus.OK, self.server.store.history())
            return
        match = GAME_ROUTE.fullmatch(target.path)
        if match is not None:
            try:
                game = self.server.store.load(match[1])
            except FileNotFoundError:
                self.send_json(HTTPStatus.NOT_FOUND, {"error": "找不到这局回放"})
                return
            except (OSError, ValueError):
                self.send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": "回放文件无法读取"})
                return
            download = f"flatbread-q{game['scenario']['question']}-{game['scenario']['seed']}.json"
            self.send_json(HTTPStatus.OK, game, download=download if "download" in parse_qs(target.query) else None)
            return
        self.send_json(HTTPStatus.NOT_FOUND, {"error": "路径不存在"})

    def do_POST(self) -> None:
        if (self.headers.get("Origin", self.server.origin) != self.server.origin
                or self.headers.get_content_type() != "application/json"):
            self.send_json(HTTPStatus.FORBIDDEN, {"error": "请在本地回放页面发起操作"})
            return
        if self.path == "/api/quit":
            self.send_json(HTTPStatus.OK, {"stopped": True})
            threading.Thread(target=self.server.shutdown, daemon=True).start()
            return
        if self.path != "/api/games":
            self.send_json(HTTPStatus.NOT_FOUND, {"error": "路径不存在"})
            return
        try:
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 262144:
                raise ValueError
            request = json.loads(self.rfile.read(size))
            if not isinstance(request, dict):
                raise ValueError
        except (ValueError, TypeError, json.JSONDecodeError):
            self.send_json(HTTPStatus.BAD_REQUEST, {"error": "请选择题号，种子可留空或填整数；或提供有效的地图数据"})
            return
        if request.get("custom") is not None:
            try:
                game = self.server.store.save_custom(request["custom"])
            except (ArithmeticError, OSError, ValueError, TypeError) as error:
                self.send_json(HTTPStatus.BAD_REQUEST, {"error": f"地图无效或本局未能生成：{error}"})
                return
            self.send_json(HTTPStatus.CREATED, game)
            return
        try:
            question, seed = request["question"], request.get("seed")
            if type(question) is not int or question not in TIME_LIMITS:
                raise ValueError
            if seed is None:
                seed = secrets.randbits(52)
            if type(seed) is not int or abs(seed) > MAX_JS_INTEGER:
                raise ValueError
        except (KeyError, ValueError, TypeError, AttributeError):
            self.send_json(HTTPStatus.BAD_REQUEST, {"error": "请选择题号，种子可留空或填整数；或提供有效的地图数据"})
            return
        try:
            self.send_json(HTTPStatus.CREATED, self.server.store.save_game(question, seed))
        except (ArithmeticError, OSError, ValueError) as error:
            self.send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": f"本局未能生成：{error}"})


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--history-dir", type=Path, default=default_history_dir())
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    with ReplayServer(args.port, ReplayStore(args.history_dir)) as server:
        if sys.stdout is not None:
            print(server.origin, flush=True)
        if not args.no_browser:
            webbrowser.open(server.origin)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
