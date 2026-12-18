"""Build the public static replay site from the current checkout."""

import argparse
import hashlib
import io
import json
import os
import shutil
import subprocess
import tarfile
from pathlib import Path
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parent
MODULES = (
    "flatbread_game.py",
    "flatbread_simulator.py",
    "flatbread_search.py",
    "flatbread_official.py",
)
PYODIDE = "0.27.7"
ARCHIVE_SHA256 = "89d5d952675eb08e11286e52c7238f1248ce71726e896db9703e73bef23dc343"


def git(*args: str) -> str:
    return subprocess.check_output(["git", *args], cwd=ROOT).decode("utf-8")


def published_policy(branch: str) -> dict:
    """Package only the public solver at the requested branch head."""
    commit, ref = git("ls-remote", "--exit-code", "origin", f"refs/heads/{branch}").split()
    if ref != f"refs/heads/{branch}" or len(commit) != 40:
        raise ValueError("Unexpected branch reference")
    path = f"{commit}:solution/flatbread_search.py"
    if subprocess.run(["git", "cat-file", "-e", path], cwd=ROOT, stderr=subprocess.DEVNULL).returncode:
        git("fetch", "--no-tags", "--depth=1", "--no-write-fetch-head", "origin", commit)
    source = git("show", path)
    if "def solve(" not in source:
        raise ValueError(f"{branch} does not have a solver")
    return {"commit": commit, "policy": source}


def install_runtime(output: Path) -> None:
    """Serve Python from the same origin, without installing or executing npm scripts."""
    url = f"https://registry.npmjs.org/pyodide/-/pyodide-{PYODIDE}.tgz"
    with urlopen(url, timeout=60) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != ARCHIVE_SHA256:
        raise ValueError("Unexpected Pyodide distribution checksum")
    dest = output / f"pyodide-{PYODIDE}"
    dest.mkdir(exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(data), mode="r:gz") as archive:
        for name in ("pyodide.js", "pyodide.asm.js", "pyodide.asm.wasm",
                     "python_stdlib.zip", "pyodide-lock.json", "package.json"):
            with archive.extractfile("package/" + name) as source:
                (dest / name).write_bytes(source.read())
    (dest / "NOTICE.txt").write_text(
        f"Pyodide {PYODIDE}, MPL-2.0\n"
        f"Source https://github.com/pyodide/pyodide/tree/{PYODIDE}\n"
        "License https://www.mozilla.org/MPL/2.0/\n"
        "CPython https://docs.python.org/3/license.html\n", encoding="utf-8")


def build(output: Path, branch: str | None = None, *, bundle: bool = False) -> None:
    if branch is None:
        branch = "W" if git("branch", "--show-current").strip() == "W" else "main"
    commit = git("rev-parse", "HEAD").strip()
    output.mkdir(parents=True, exist_ok=True)
    for name in ("app.js", "styles.css"):
        shutil.copyfile(ROOT / "replay_ui" / name, output / name)
    for name in ("online.js", "online-worker.js", "release.js", "runtime.js",
                 "official.js", "official-worker.js"):
        shutil.copyfile(ROOT / "replay_web" / name, output / name)
    html = (ROOT / "replay_ui" / "index.html").read_text(encoding="utf-8")
    html = html.replace('href="styles.css"', f'href="styles.css?v={commit}"', 1)
    html = html.replace(
        '<script src="app.js" defer></script>',
        f'<script src="release.js?v={commit}" defer></script>\n'
        f'  <script src="online.js?v={commit}" defer></script>\n'
        f'  <script src="app.js?v={commit}" defer></script>',
        1,
    )
    shutil.copyfile(ROOT / "replay_web" / "branches.html", output / "index.html")
    (output / "play.html").write_text(html, encoding="utf-8")
    official = (ROOT / "replay_web" / "official.html").read_text(encoding="utf-8")
    (output / "official.html").write_text(official.replace('.js"', f'.js?v={commit}"'), encoding="utf-8")
    (output / ".nojekyll").touch()
    release = {
        "commit": commit,
        "branch": branch,
        "modules": {name: (ROOT / name).read_text(encoding="utf-8") for name in MODULES},
    }
    if bundle:
        other = "W" if branch == "main" else "main"
        release["policies"] = {other: published_policy(other)}
        install_runtime(output)
        release["runtime"] = PYODIDE
    (output / "release.json").write_text(json.dumps(release) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--branch", choices=("main", "W"), help="Branch packaged locally")
    parser.add_argument("--bundle", action="store_true", default=os.environ.get("GITHUB_ACTIONS") == "true",
                        help="Include the other live branch and Pyodide (default on GitHub Actions)")
    args = parser.parse_args()
    build(args.output, args.branch, bundle=args.bundle)


if __name__ == "__main__":
    main()
