"""Cache the six permitted Pyodide 0.27.7/NumPy files. Standard library only."""
import hashlib
import json
import re
import sys
import urllib.error
import urllib.request
from pathlib import Path

ROOTS = ("https://fastly.jsdelivr.net/pyodide/v0.27.7/full/",
         "https://cdn.jsdelivr.net/pyodide/v0.27.7/full/")
PIN_FILE = Path(__file__).with_name("browser_runtime_0277.json")


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args):
        raise ValueError("runtime redirects are not permitted")


def stage(dest, offline=False):
    pins = json.loads(PIN_FILE.read_text())
    assert set(pins) == {"pyodide-lock.json", "pyodide.js", "pyodide.asm.js", "pyodide.asm.wasm",
                         "python_stdlib.zip", "numpy-2.0.2-cp312-cp312-pyodide_2024_0_wasm32.whl"}
    dest.mkdir(parents=True, exist_ok=True)
    opener = urllib.request.build_opener(NoRedirect())
    for name, expected in pins.items():
        assert re.fullmatch("[0-9a-f]{64}", expected)
        path = dest / name
        if path.exists() and hashlib.sha256(path.read_bytes()).hexdigest() == expected:
            continue
        if offline:
            raise ValueError(f"missing or modified cache: {name}")
        last = None
        for prefix in ROOTS:
            url = prefix + name
            try:
                with opener.open(url, timeout=60) as response:
                    if response.geturl() != url: raise ValueError("not the exact permitted URL")
                    raw = response.read(50_000_001)
                if len(raw) > 50_000_000 or hashlib.sha256(raw).hexdigest() != expected:
                    raise ValueError("runtime digest/size does not match: " + name)
                path.write_bytes(raw)
                break
            except (OSError, ValueError) as error:
                last = error
        else:
            raise RuntimeError(f"could not obtain authorized {name}: {last}")
    lock = json.loads((dest / "pyodide-lock.json").read_text())
    np = lock["packages"]["numpy"]
    assert lock["info"]["version"] == "0.27.7" and lock["info"]["arch"] == "wasm32"
    assert np["version"] == "2.0.2" and np["depends"] == [] and pins[np["file_name"]] == np["sha256"]
    print("Verified six permitted runtime assets, including NumPy's complete dependency set.")


if __name__ == "__main__":
    stage(Path(sys.argv[1]), "--offline" in sys.argv[2:])
