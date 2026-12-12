"""Recheck Q4 using only simulator actions; never trust the strategy's own receipt."""
import math
from flatbread_simulator import CHANNELS, MAX_FLATBREADS, SPEED

SERVICE_SECONDS = {"switch": 1., "listen": 5., "identify": 3., "eat": 2.}


def close(a, b):
    return math.isclose(a, b, rel_tol=0., abs_tol=1e-6)


def qualify(result):
    report = {"rule": "q4.directional-clock-field.v1", "eligible": False,
              "all_collected": False, "full_field": False, "clock_valid": False,
              "common_full_scan_stations": 0, "count_cap_reached": False}
    actions = result.get("actions")
    if not isinstance(actions, list) or not actions:
        return report
    eaten, identified = set(), {}
    absent = {ch: set() for ch in CHANNELS}
    now, channel, position = 0., 1, (0., 0.)
    for action in actions:
        kind = action["action"]
        dst = tuple(action["position_m"])
        dt = action["duration_s"]
        if len(dst) != 2 or not all(map(math.isfinite, dst)) or not math.isfinite(dt) or dt < 0:
            return report
        if kind == "move":
            distance = math.dist(position, dst)
            if not close(distance, action["distance_m"]) or not close(dt, distance / SPEED):
                return report
            position = dst
        else:
            ch = action.get("channel")
            if ch not in CHANNELS or dst != position or kind not in SERVICE_SECONDS or not close(dt, SERVICE_SECONDS[kind]):
                return report
            if kind == "switch":
                if ch == channel:
                    return report
                channel = ch
            elif kind == "listen":
                if ch != channel or action["result"] not in ("absent", "strong", "bearing"):
                    return report
                if action["result"] == "absent":
                    absent[ch].add(position)
            elif kind == "identify" and action["result"] is not None:
                identified[ch] = tuple(action["result"])
            elif kind == "eat" and action["result"] is True:
                if ch in eaten or identified.get(ch) != position:
                    return report
                eaten.add(ch)
        now += dt
        if not close(action["elapsed_s"], now):
            return report
    total = result.get("total")
    report["clock_valid"] = (isinstance(total, int) and total > 0 and now > 0 and
                             close(now, result["time_until_strategy_stops_s"]) and
                             close(now / total, result["seconds_per_flatbread"]))
    report["all_collected"] = (result["complete"] is True and
                               0 < len(eaten) == result["eaten"] == total)
    report["count_cap_reached"] = len(eaten) >= MAX_FLATBREADS
    pending = set(CHANNELS) - eaten
    common = set.intersection(*(absent[ch] for ch in pending)) if pending else set()
    report["common_full_scan_stations"] = len(common)
    # Empty dispatch-test logs stay ineligible without importing numeric geometry.
    if len(common) >= 3:
        from flatbread_q4_coverage import certifies_arena_exact
        report["full_field"] = bool(certifies_arena_exact(common))
    report["eligible"] = (report["clock_valid"] and report["all_collected"] and
                          report["full_field"] and not report["count_cap_reached"])
    return report
