"""Build an immutable Pages release from the checked-out candidate; no network."""
import argparse
import ast
import hashlib
import json
import re
import subprocess
from pathlib import Path

from flatbread_active import TARGETS

ROOT = Path(__file__).resolve().parent


def module_sources():
    # Include the recursive local imports of the runner and the declared strategies.
    # Dynamic solver imports are explicit roots in TARGETS; do not hand-maintain a module list.
    pending = ["flatbread_game", *(v.rsplit(".", 1)[0] for v in TARGETS.values())]
    sources = {}
    while pending:
        name = pending.pop()
        if name + ".py" in sources:
            continue
        src = (ROOT / (name + ".py")).read_text(encoding="utf8")
        tree = ast.parse(src, filename=name)
        sources[name + ".py"] = src
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom) and node.module:
                names = [node.module]
            elif isinstance(node, ast.Import):
                names = [item.name for item in node.names]
            else:
                continue
            for dep in names:
                dep = dep.split(".")[0]
                if dep.startswith("flatbread_") or (ROOT / (dep + ".py")).is_file():
                    pending.append(dep)
    for path in TARGETS.values():
        module, entry = path.rsplit(".", 1)
        if not any(isinstance(n, ast.FunctionDef) and n.name == entry
                   for n in ast.parse(sources[module + ".py"]).body):
            raise ValueError(f"Missing callable definition: {path}")
    return dict(sorted(sources.items()))


def build(output: Path, commit=None):
    commit = commit or subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    if not re.fullmatch("[a-f0-9]{40}", commit):
        raise ValueError("Expected a full checkout SHA")
    if output.exists() and any(output.iterdir()):
        raise ValueError("Use an empty output directory; cannot mix releases")
    output.mkdir(parents=True, exist_ok=True)
    release = {"commit": commit, "modules": module_sources(), "targets": TARGETS}
    blob = (json.dumps(release, sort_keys=True, ensure_ascii=False) + "\n").encode("utf8")
    (output / f"release.{commit}.json").write_bytes(blob)
    # Read-only public pointer for external inspection; live games use the immutable filename.
    (output / "release.json").write_bytes(blob)
    digest = hashlib.sha256(blob).hexdigest()
    for src, dest in [(ROOT / "replay_ui/app.js", f"app.{commit}.js"),
                      (ROOT / "replay_ui/styles.css", f"styles.{commit}.css"),
                      (ROOT / "replay_web/online.js", f"online.{commit}.js"),
                      (ROOT / "replay_web/online-worker.js", f"online-worker.{commit}.js")]:
        val = src.read_text(encoding="utf8").replace("__COMMIT__", commit).replace("__RELEASE_SHA256__", digest)
        (output / dest).write_text(val, encoding="utf8")
    html = (ROOT / "replay_ui/index.html").read_text(encoding="utf8")
    policy = "default-src 'self'; script-src 'self'; worker-src 'self'; connect-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data: blob:; object-src 'none'; base-uri 'self'"
    warning = '<p id="offline-runtime-status" role="status">候选预览：未随附浏览器版 Python 运行环境，暂不能在线开局。可查看本版算法和已有回放。</p>'
    pairs = [("<head>", '<head>\n  <meta http-equiv="Content-Security-Policy" content="' + policy + '">'),
             ("</header>", "</header>" + warning),
             *[(f'<button id="{item}"', f'<button disabled id="{item}"')
               for item in ("new-game", "new-series", "editor-run")],
             ('href="styles.css"', f'href="styles.{commit}.css"'),
             ('<script src="app.js" defer></script>',
              f'<script src="online.{commit}.js" defer></script>\n  <script src="app.{commit}.js" defer></script>')]
    for old, new in pairs:
        if html.count(old) != 1:
            raise ValueError(f"Expected exactly one {old!r} in index.html")
        html = html.replace(old, new)
    (output / "index.html").write_text(html, encoding="utf8")
    (output / ".nojekyll").touch()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    build(parser.parse_args().output)
