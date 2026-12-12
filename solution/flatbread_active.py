"""One release registry, shared by games, the default benchmark and the Pages build."""
from importlib import import_module

# Only change an entry when its implementation is on this branch.
TARGETS = {3: "flatbread_q3_missed_contact.solve_course_q3", 4: "flatbread_q4_final_station.solve_course_q4"}


def run_active(robot, question):
    target = TARGETS[question]
    module, name = target.rsplit(".", 1)
    evidence = getattr(import_module(module), name)(robot)
    return target, evidence
