"""Create one replay with the shared simulator and search policy."""

from dataclasses import asdict
from datetime import datetime, timezone
from time import perf_counter
from uuid import uuid4

from flatbread_search import solve
from flatbread_simulator import TIME_LIMITS, Simulator, generate


def play_game(question: int, seed: int) -> dict:
    scenario = generate(question, seed)
    simulation = Simulator(scenario, log=True)
    started = perf_counter()
    solve(simulation.robot, question)
    elapsed = perf_counter() - started
    result = simulation.result()
    result.update(seed=seed, program_wall_time_s=elapsed, threshold_seconds=TIME_LIMITS[question])
    return {
        "id": uuid4().hex,
        "created_at": datetime.now(timezone.utc).isoformat(timespec="microseconds"),
        "scenario": asdict(scenario),
        "result": result,
    }
