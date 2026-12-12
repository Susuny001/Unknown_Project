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
            # A no-op routing probe performs no scans. Keep the real Q3 result
            # qualifier; its numerical geometry is unnecessary on this empty set.
            # Never certify an observation or silently handle a nonempty fixture.
            geometry = sys.modules.setdefault("flatbread_q3", types.ModuleType("flatbread_q3"))

            def empty_field_only(stations):
                if stations:
                    raise AssertionError("dispatch-only geometry received actual scan stations")
                return False

            geometry.field_covered = empty_field_only
        engine = {}
        exec(compile(request["bootstrap"], "<worker-python>", "exec"), engine)
        output = json.loads(engine[request["name"]](*request["args"]))
        if "--real" not in sys.argv and output["scenario"]["question"] == 3:
            report = output["result"]["q3_eligibility"]
            assert report["eligible"] is False and report["full_field"] is False
            assert report["all_collected"] is False and report["fully_checked_stations"] == 0
        if "--real" in sys.argv and output["scenario"]["question"] == 3:
            proof = output["result"]["course_strategy"]
            assert proof["id"] == "q3.post-miss-certified-finish.v1" and proof["families_compared"] > 0
            assert output["algorithm_entrypoint"] == "flatbread_q3_missed_contact.solve_course_q3"
            assert proof["coverage_certificate"] and not proof["count_cap_unruled_out"]
            if output["scenario"]["seed"] == 71:
                assert proof["changed_first"] > 0 and "splice" in proof["change_types"]
        print(json.dumps(output))


if __name__ == "__main__":
    main()
