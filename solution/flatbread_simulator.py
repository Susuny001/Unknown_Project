"""Local simulator for the flatbread adaptation of problem B."""

from __future__ import annotations

import argparse
import json
import math
import struct
from dataclasses import asdict, dataclass
from hashlib import blake2b
from random import Random
from typing import Callable, Literal

Point = tuple[float, float]
ARENA_RADIUS = 1800.0
MIN_RECEPTION = 1000.0
MAX_RECEPTION = 1500.0
IDENTIFY_RADIUS = 20.0
STRONG_RADIUS = 5.0
SPEED = 5.0
CHANNELS = tuple(range(1, 21))
MAX_FLATBREADS = 16
TIME_LIMITS = {3: 150.0, 4: 250.0}


@dataclass(frozen=True)
class Flatbread:
    channel: int
    position: Point
    reception_radius: float
    direction_deg: float | None = None


@dataclass(frozen=True)
class Scenario:
    question: int
    seed: int
    flatbreads: tuple[Flatbread, ...]


def generate(question: int, seed: int) -> Scenario:
    """Draw positions uniformly by area and keep the count and channels private."""
    if question not in TIME_LIMITS:
        raise ValueError("question must be 3 or 4")
    random = Random(seed)
    total = random.randint(10, MAX_FLATBREADS)
    channels = random.sample(CHANNELS, total)
    directional = set()
    if question == 4:
        directional = {channel for channel in channels if random.getrandbits(1)}
    breads = []
    for channel in channels:
        distance = ARENA_RADIUS * math.sqrt(random.random())
        angle = math.tau * random.random()
        position = (distance * math.cos(angle), distance * math.sin(angle))
        radius = random.uniform(MIN_RECEPTION, MAX_RECEPTION)
        direction = random.random() * 360.0 if channel in directional else None
        breads.append(Flatbread(channel, position, radius, direction))
    return Scenario(question, seed, tuple(sorted(breads, key=lambda bread: bread.channel)))


@dataclass(frozen=True)
class Reading:
    kind: Literal["absent", "bearing", "strong"]
    bearing_deg: float | None = None


@dataclass(frozen=True)
class Robot:
    """Actions exposed to a strategy. Positions are in metres and bearings in degrees."""

    position: Callable[[], Point]
    channel: Callable[[], int]
    move: Callable[[Point], None]
    listen: Callable[[int], Reading]
    identify: Callable[[int], Point | None]
    eat: Callable[[int], bool]
    elapsed_seconds: Callable[[], float] | None = None


class Simulator:
    def __init__(self, scenario: Scenario, *, log: bool = False) -> None:
        if scenario.question not in TIME_LIMITS or not scenario.flatbreads:
            raise ValueError("need a nonempty scenario for question 3 or 4")
        self._breads = {bread.channel: bread for bread in scenario.flatbreads}
        if len(self._breads) != len(scenario.flatbreads):
            raise ValueError("flatbread channels must be unique")
        for bread in scenario.flatbreads:
            self._validate_channel(bread.channel)
            if not math.hypot(*bread.position) <= ARENA_RADIUS:
                raise ValueError("flatbread outside the arena")
            if not MIN_RECEPTION <= bread.reception_radius <= MAX_RECEPTION:
                raise ValueError("invalid reception radius")
            if bread.direction_deg is not None and not 0 <= bread.direction_deg < 360:
                raise ValueError("invalid beacon direction")
        self._seed = str(scenario.seed).encode("ascii")
        self._question = scenario.question
        self._position = (0.0, 0.0)
        self._channel = 1
        self._identified: set[int] = set()
        self._eaten: set[int] = set()
        self._seconds = 0.0
        self._last_bite = None
        self._time_at_last_bite = None
        self._times = dict.fromkeys(("move", "switch", "listen", "identify", "eat"), 0.0)
        self._actions: list[dict] | None = [] if log else None
        self.robot = Robot(lambda: self._position, lambda: self._channel,
                           self._move, self._listen, self._identify, self._eat, lambda: self._seconds)

    @staticmethod
    def _validate_channel(channel: int) -> None:
        if type(channel) is not int or channel not in CHANNELS:
            raise ValueError("channel must be an integer between 1 and 20")

    def _record(self, action: str, duration: float, **fields) -> None:
        self._seconds += duration
        self._times[action] += duration
        if self._actions is not None:
            self._actions.append({"action": action, "duration_s": duration, "elapsed_s": self._seconds,
                                  "position_m": self._position, **fields})

    def _move(self, destination: Point) -> None:
        x, y = map(float, destination)
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("destination must have finite coordinates")
        target = (x + 0.0, y + 0.0)
        distance = math.dist(self._position, target)
        if not math.isfinite(distance):
            raise ValueError("movement distance must be finite")
        if distance:
            self._position = target
            self._record("move", distance / SPEED, distance_m=distance)

    def _bearing_error(self, channel: int) -> float:
        # Identical coordinates and channel repeat their reading for this seed.
        encoded = struct.pack("!Bdd", channel, *self._position)
        digest = blake2b(self._seed + encoded, digest_size=8).digest()
        return 2 * (int.from_bytes(digest, "big") / (2**64 - 1)) - 1

    def _listen(self, channel: int) -> Reading:
        self._validate_channel(channel)
        if channel != self._channel:
            self._channel = channel
            self._record("switch", 1.0, channel=channel)
        reading = Reading("absent")
        bread = self._breads.get(channel)
        if bread is not None and channel not in self._eaten:
            dx = self._position[0] - bread.position[0]
            dy = self._position[1] - bread.position[1]
            distance = math.hypot(dx, dy)
            covered = True
            if bread.direction_deg is not None:
                heading = math.radians(bread.direction_deg)
                covered = dx * math.cos(heading) + dy * math.sin(heading) >= -1e-12 * distance
            if covered and distance <= bread.reception_radius:
                if distance <= STRONG_RADIUS:
                    reading = Reading("strong")
                else:
                    true_bearing = math.degrees(math.atan2(-dy, -dx))
                    reading = Reading("bearing", (true_bearing + self._bearing_error(channel)) % 360.0)
        self._record("listen", 5.0, channel=channel, result=reading.kind, bearing_deg=reading.bearing_deg)
        return reading

    def _identify(self, channel: int) -> Point | None:
        self._validate_channel(channel)
        bread = self._breads.get(channel)
        found = bread is not None and channel not in self._eaten and math.dist(self._position, bread.position) <= IDENTIFY_RADIUS
        position = bread.position if found else None
        if found:
            self._identified.add(channel)
        self._record("identify", 3.0, channel=channel, result=position)
        return position

    def _eat(self, channel: int) -> bool:
        self._validate_channel(channel)
        found = (channel in self._identified and channel not in self._eaten
                 and self._position == self._breads[channel].position)
        self._record("eat", 2.0, channel=channel, result=found)
        if found:
            self._eaten.add(channel)
            self._last_bite = self._seconds
            self._time_at_last_bite = self._times.copy()
        return found

    def result(self) -> dict:
        total, eaten = len(self._breads), len(self._eaten)
        complete = eaten == total
        last_bite = self._last_bite
        # 单局平均用时以“策略主动结束测量”的时刻为准，而不是最后一口的时刻。
        # 最后一口之后的覆盖确认仍是完成本局所花的时间，必须计入。
        mean = self._seconds / total
        mean_to_last_bite = last_bite / total if last_bite is not None else None
        report = {
            "question": self._question, "eaten": eaten, "total": total,
            "fraction_eaten": eaten / total, "complete": complete,
            "collection_time_s": last_bite, "time_until_strategy_stops_s": self._seconds,
            "seconds_per_flatbread": mean,
            "seconds_per_flatbread_to_last_bite": mean_to_last_bite,
            "seconds_per_flatbread_until_stop": mean,
            "practice_seconds_per_eaten": self._seconds / eaten if eaten else None,
            "action_seconds": self._time_at_last_bite if complete else self._times.copy(),
            "threshold_seconds": TIME_LIMITS[self._question],
            "threshold_inclusive": False,
            "passes": complete and mean < TIME_LIMITS[self._question],
            "uneaten_channels": sorted(self._breads.keys() - self._eaten),
        }
        if self._actions is not None:
            report["actions"] = self._actions.copy()
        return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--question", type=int, choices=TIME_LIMITS, required=True)
    parser.add_argument("--seed", type=int, required=True)
    args = parser.parse_args()
    print(json.dumps(asdict(generate(args.question, args.seed)), indent=2))


if __name__ == "__main__":
    main()
