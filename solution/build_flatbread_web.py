"""Build the public static replay site from the current checkout."""

import argparse
import json
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent
MODULES = (
    "flatbread_game.py",
    "flatbread_simulator.py",
    "flatbread_search.py",
    "flatbread_official.py",
)


def build(output: Path, branch: str | None = None) -> None:
    if branch is None:
        current = subprocess.check_output(
            ["git", "branch", "--show-current"], cwd=ROOT, text=True
        ).strip()
        branch = "W" if current == "W" else "main"
    commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip()
    output.mkdir(parents=True, exist_ok=True)
    for name in ("app.js", "styles.css"):
        shutil.copyfile(ROOT / "replay_ui" / name, output / name)
    for name in ("online.js", "online-worker.js", "official.html", "official.js", "official-worker.js"):
        shutil.copyfile(ROOT / "replay_web" / name, output / name)
    html = (ROOT / "replay_ui" / "index.html").read_text(encoding="utf-8")
    html = html.replace('href="styles.css"', f'href="styles.css?v={commit}"', 1)
    html = html.replace(
        '<script src="app.js" defer></script>',
        f'<script src="online.js?v={commit}" defer></script>\n'
        f'  <script src="app.js?v={commit}" defer></script>',
        1,
    )
    shutil.copyfile(ROOT / "replay_web" / "branches.html", output / "index.html")
    (output / "play.html").write_text(html, encoding="utf-8")
    (output / ".nojekyll").touch()
    release = {
        "commit": commit,
        "branch": branch,
        "modules": {name: (ROOT / name).read_text(encoding="utf-8") for name in MODULES},
    }
    (output / "release.json").write_text(json.dumps(release) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--branch", choices=("main", "W"), help="Branch packaged locally")
    args = parser.parse_args()
    build(args.output, args.branch)


if __name__ == "__main__":
    main()
