"""Check every packaged Python module against this checkout. No network or Pyodide."""
import hashlib
import json
import sys
from html.parser import HTMLParser
from pathlib import Path

from build_flatbread_web import ROOT, module_sources
from flatbread_active import TARGETS


class Tags(HTMLParser):
    def __init__(self):
        super().__init__()
        self.scripts, self.labels = [], 0

    def handle_starttag(self, name, attrs):
        attrs = dict(attrs)
        if name == "script" and "src" in attrs:
            self.scripts.append(attrs["src"])
        if name == "a" and attrs.get("id") == "build-version":
            self.labels += 1


def check(site, head):
    immutable = (site / f"release.{head}.json").read_bytes()
    assert (site / "release.json").read_bytes() == immutable, "release pointer changed"
    release = json.loads(immutable)
    assert release["commit"] == head
    assert release["targets"] == {str(q): v for q, v in TARGETS.items()}
    assert release["modules"] == module_sources(), "a packaged module differs or is missing"
    for name, source in release["modules"].items():
        assert (ROOT / name).read_text(encoding="utf8") == source, name
        compile(source, name, "exec")
    assert release["targets"]["3"] == "flatbread_q3_candidate.solve_course_q3", "Q3 candidate not selected"
    tags = Tags()
    html = (site / "index.html").read_text(encoding="utf8")
    assert html.count('id="offline-runtime-status"') == 1 and "暂不能在线开局" in html
    assert 'Content-Security-Policy' in html and "connect-src 'self'" in html
    assert all(f'<button disabled id="{key}"' in html for key in ("new-game", "new-series", "editor-run"))
    worker = (site / f"online-worker.{head}.js").read_text(encoding="utf8")
    assert not any(term in worker for term in ("https://", "http://", "importScripts(", "fetch(", "WebSocket(", "loadPackage(")), "worker must remain offline"
    tags.feed(html)
    assert tags.labels == 1 and tags.scripts == [f"online.{head}.js", f"app.{head}.js"]
    for name in [*tags.scripts, f"styles.{head}.css", f"online-worker.{head}.js"]:
        assert (site / name).is_file(), name
    assert hashlib.sha256(immutable).hexdigest() in (site / tags.scripts[0]).read_text(encoding="utf8")
    assert (site / f"app.{head}.js").read_bytes() == (ROOT / "replay_ui/app.js").read_bytes()
    print("OK: checkout, complete package, interface assets and displayed release")


if __name__ == "__main__":
    check(Path(sys.argv[1]), sys.argv[2])
