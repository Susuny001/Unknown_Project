"""Reproduce the 288 boundary scenarios per question in optimization.md.

Run from solution/: python verify_flatbread_edges.py
These are hand-built cases, not samples for the timed score.
"""
from cmath import rect
from math import degrees, tau

from flatbread_search import solve
from flatbread_simulator import Flatbread, Scenario, Simulator


def boundary(question, index):
    n = 10 + index % 7
    turn = (index // 6) * tau / 48
    shape = index % 6
    breads = []
    for j in range(n):
        angle = turn + tau*j/n
        beacon = angle + ((index//6 + j) % 4) * (tau/4)
        if shape == 0:
            z = rect(1799.999999, angle)
        elif shape == 1:
            z = rect((999.999, 1000., 1000.001)[j % 3], angle)
        elif shape == 2:
            z = rect(1799.999999, turn) + rect(.0000001, angle)
        elif shape == 3:
            z = rect(1799.99999 * (2*j/(n-1) - 1), turn)
        elif shape == 4:
            z = rect((5., 20., .00001)[j % 3], angle)
        else:
            z = rect(1000. + (j % 4)*130., turn + .0001*j)
        direction = degrees(beacon) % 360. if question == 4 else None
        breads.append(Flatbread(j+1, (z.real, z.imag), 1000., direction))
    return Scenario(question, 24501000 + index, tuple(breads))


def verify():
    for question in (3, 4):
        maximum = 0
        for index in range(288):
            case = boundary(question, index)
            sim = Simulator(case)
            solve(sim.robot, question)
            if not sim.result()["complete"]:
                raise AssertionError((question, index))
            maximum += int(len(case.flatbreads) == 16)
        print("Question", question, "288/288 clear, including", maximum, "maximum cases")


if __name__ == "__main__":
    verify()
