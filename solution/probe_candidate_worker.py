"""Harness for the exact Python bootstrap evaluated by the Web Worker; stdin/stdout JSON."""
import json
import os
import sys
import tempfile
import types
from pathlib import Path


def main():
    request = json.load(sys.stdin)
    with tempfile.TemporaryDirectory() as work:
        mods = request["modules"]
        for name, text in mods.items():
            if not name.endswith(".py") or Path(name).name != name:
                raise ValueError(name)
            (Path(work) / name).write_text(text, encoding="utf8")
        sys.path.insert(0, work)
        from flatbread_active import TARGETS
        # An instrumented strategy is only used for the offline dispatch contract.
        # --real executes the shipped implementations, including NumPy, unchanged.
        if "--real" not in sys.argv:
            for target in TARGETS.values():
                module, attr = target.rsplit(".", 1)
                fake = sys.modules.setdefault(module, types.ModuleType(module))
                setattr(fake, attr, lambda robot, tag=target: {"probe": tag})
        engine = {}
        exec(compile(request["bootstrap"], "<worker-python>", "exec"), engine)
        output = json.loads(engine[request["name"]](*request["args"]))
        if "--real" in sys.argv and output["scenario"]["question"] == 3:
            proof = output["result"]["course_strategy"]
            assert proof["id"] == "q3.native-v1-family-splice.v7" and proof["families_compared"] > 0
            assert output["algorithm_entrypoint"] == "flatbread_q3_native_splice.solve_course_q3"
            assert proof["coverage_certificate"] and not proof["count_cap_unruled_out"]
            if output["scenario"]["seed"] == 71:
                assert proof["changed_first"] > 0 and "splice" in proof["change_types"]
        print(json.dumps(output))


if __name__ == "__main__":
    main()
