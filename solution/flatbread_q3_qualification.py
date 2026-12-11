"""Evidence from simulator actions, independent of the Q3 candidate's own receipt."""
from flatbread_q3 import field_covered
from flatbread_simulator import CHANNELS


def qualify(result):
    rule = "q3.full-field.v1"
    actions = result.get("actions")
    if not isinstance(actions, list):
        return {"rule": rule, "eligible": False, "all_collected": False, "full_field": False}
    eaten = {a["channel"] for a in actions if a["action"] == "eat" and a["result"] is True}
    pending = set(CHANNELS) - eaten
    # This sufficient witness consists only of actual stations where every uncollected
    # channel was listened to and heard absent. No simulator seed, item position,
    # candidate scouted flag or expected count is used to compute field coverage.
    absent = {ch: set() for ch in pending}
    for a in actions:
        if a["action"] == "listen" and a["channel"] in absent and a["result"] == "absent":
            absent[a["channel"]].add(tuple(a["position_m"]))
    actual_stations = set.intersection(*absent.values()) if absent else set()
    full_field = bool(field_covered(actual_stations))
    complete = (result.get("complete") is True and 0 < len(eaten) == result.get("eaten") == result.get("total"))
    return {"rule": rule, "eligible": complete and full_field, "all_collected": complete,
            "full_field": full_field, "fully_checked_stations": len(actual_stations)}
