"""Create one replay with the shared simulator and search policy."""

from dataclasses import asdict
from datetime import datetime, timezone
from time import perf_counter
from uuid import uuid4

from flatbread_search import solve
from flatbread_simulator import (
    ARENA_RADIUS,
    CHANNELS,
    MAX_FLATBREADS,
    MAX_RECEPTION,
    MIN_RECEPTION,
    TIME_LIMITS,
    Flatbread,
    Scenario,
    Simulator,
    generate,
)


def scenario_from_dict(data: dict) -> Scenario:
    """Rebuild a scenario from the map editor's JSON payload.

    The editor supplies channel, position, reception radius and (for question
    four) an optional beacon direction for every flatbread.  Duplicate
    channels, out-of-arena positions, invalid radii and directional beacons in
    question three are rejected before the game starts.
    """
    if not isinstance(data, dict):
        raise ValueError("地图数据必须是对象")
    try:
        question = int(data["question"])
        seed = int(data.get("seed", 0))
        raw = data["flatbreads"]
    except (KeyError, TypeError, ValueError):
        raise ValueError("地图数据缺少题号、种子或烧饼列表") from None
    if question not in TIME_LIMITS:
        raise ValueError("题号只能是 3 或 4")
    if not isinstance(raw, list) or not raw:
        raise ValueError("地图至少需要一个烧饼")
    if len(raw) > MAX_FLATBREADS:
        raise ValueError(f"烧饼最多 {MAX_FLATBREADS} 枚")
    breads = []
    for item in raw:
        try:
            channel = int(item["channel"])
            x, y = (float(value) for value in item["position"])
            radius = float(item.get("reception_radius", 1250.0))
            direction = item.get("direction_deg")
            direction = None if direction is None else float(direction)
        except (KeyError, TypeError, ValueError):
            raise ValueError("烧饼字段不完整或不是数字") from None
        if channel not in CHANNELS:
            raise ValueError("频道必须是 1–20 的整数")
        if not (-ARENA_RADIUS <= x <= ARENA_RADIUS and -ARENA_RADIUS <= y <= ARENA_RADIUS):
            raise ValueError("烧饼位置超出场地")
        if (x * x + y * y) ** 0.5 > ARENA_RADIUS:
            raise ValueError("烧饼位置超出场地")
        if not MIN_RECEPTION <= radius <= MAX_RECEPTION:
            raise ValueError("接收半径必须在 1000–1500 米")
        if direction is not None and not 0 <= direction < 360:
            raise ValueError("朝向必须在 0–360 度")
        breads.append(Flatbread(channel, (x, y), radius, direction))
    if len({bread.channel for bread in breads}) != len(breads):
        raise ValueError("频道不能重复")
    scenario = Scenario(question, seed, tuple(sorted(breads, key=lambda bread: bread.channel)))
    if question == 3 and any(bread.direction_deg is not None for bread in scenario.flatbreads):
        raise ValueError("第三问没有定向烧饼")
    return scenario


def play_scenario(scenario: Scenario, *, custom: bool = False) -> dict:
    simulation = Simulator(scenario, log=True)
    started = perf_counter()
    solve(simulation.robot, scenario.question)
    elapsed = perf_counter() - started
    result = simulation.result()
    result.update(seed=scenario.seed, program_wall_time_s=elapsed,
                  threshold_seconds=TIME_LIMITS[scenario.question])
    game = {
        "id": uuid4().hex,
        "created_at": datetime.now(timezone.utc).isoformat(timespec="microseconds"),
        "scenario": asdict(scenario),
        "result": result,
    }
    if custom:
        game["custom"] = True
    return game


def play_game(question: int, seed: int) -> dict:
    return play_scenario(generate(question, seed))


def play_custom(data: dict) -> dict:
    """Run one game on a hand-placed map."""
    return play_scenario(scenario_from_dict(data), custom=True)
