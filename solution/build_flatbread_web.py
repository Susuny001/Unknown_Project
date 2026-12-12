"""Build the public static replay site from the current checkout."""

# The preserved main-branch workflow checks out this publishing branch even on manual dispatch.
# It must not rebuild and overwrite an independently verified candidate artifact.
import os
if os.environ.get("GITHUB_ACTIONS") == "true":
    raise SystemExit("Legacy Pages rebuild retired; use the verified-artifact publishing branch.")
import argparse
import json
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent
MODULES = (
    "flatbread_game.py",
    "flatbread_simulator.py",
    "flatbread_route.py",
    "flatbread_search.py",
    "flatbread_q3.py",
    "flatbread_q3_global.py",
    "flatbread_q4_belief.py",
    "flatbread_q4_contact.py",
    "flatbread_q4_local.py",
    "flatbread_q4_beacon_policy.py",
    "flatbread_q4.py",
    "flatbread_q4_bands.py",
    "flatbread_q4_coverage.py",
    "flatbread_q4_exact.py",
    "flatbread_q4_exact_model.py",
    "flatbread_q4_forecast.py",
    "flatbread_q4_path.py",
    "flatbread_q4_route.py",
    "flatbread_q4_segment.py",
    "flatbread_q4_single.py",
    "flatbread_q4_continuous.py",
    "minimum_disk.py",
    "question2_certify.py",
)


def build(output: Path) -> None:
    commit = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip()
    output.mkdir(parents=True, exist_ok=True)
    for name in ("app.js", "styles.css"):
        shutil.copyfile(ROOT / "replay_ui" / name, output / name)
    for name in ("online.js", "online-worker.js"):
        shutil.copyfile(ROOT / "replay_web" / name, output / name)
    html = (ROOT / "replay_ui" / "index.html").read_text(encoding="utf-8")
    html = html.replace('href="styles.css"', f'href="styles.css?v={commit}"', 1)
    html = html.replace(
        '<script src="app.js" defer></script>',
        f'<script src="online.js?v={commit}" defer></script>\n'
        f'  <script src="app.js?v={commit}" defer></script>',
        1,
    )
    (output / "index.html").write_text(html, encoding="utf-8")
    (output / ".nojekyll").touch()
    release = {
        "commit": commit,
        "modules": {name: (ROOT / name).read_text(encoding="utf-8") for name in MODULES},
    }
    (output / "release.json").write_text(json.dumps(release) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    build(args.output)


if __name__ == "__main__":
    main()
