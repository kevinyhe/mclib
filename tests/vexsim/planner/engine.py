#!/usr/bin/env python3
"""Compile mclib, measure feedforward, plan paths and run routines in vexsim.

server.py starts each job as its own process, so a crash in the C++ never takes
the server down. Every job reports its stages in progress.json: what it is
doing, why, and how long each stage took.

    engine.py prepare --preset six_motor_450 --tracking two --traction none --cache DIR --progress FILE
    engine.py plan --project FILE --cache DIR
    engine.py run --project FILE --output DIR --cache DIR
"""
import argparse
import contextlib
import csv
import ctypes as C
import fcntl
import hashlib
import json
import math
from pathlib import Path
import sys
import time

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
import run as harness  # noqa: E402
from fields import contact_dict, contacts_between, describe_contact, make_world, piece_list  # noqa: E402
from other_robots import describe_end, end_reports  # noqa: E402
from mechanisms import (AUTONOMOUS_S, MECHANISMS, MOVE_RESULTS, CascadeRig, RuleWatch,  # noqa: E402
                        autonomous_summary, claw_events, declare_cascade, describe_match_load, frame_telemetry,
                        load_match, mechanism_reading, score_summary, start_overlap_error, toggle_events,
                        toggle_faces)
from geometry import designed_poses, path_layout, section_values, wrap  # noqa: E402
from project import (LIMITS, MEASURED_ROBOT_KEYS, MECHANISM_STEPS, PRESETS, RAMSETE_STEPS, ROBOT_FRAME,  # noqa: E402
                     STEP_TYPES, STILL_STEPS, TRACKING, TRACTION, ProjectError, carries_speed, frame_options,
                     measured_robot, measurement_name, robot_label, step_name, step_time_limit, strict_json,
                     validate_project)

PATH_BRIDGE = HERE / "path_bridge.cpp"
CASCADE_BRIDGE = HERE / "cascade_bridge.cpp"
EXTRA_SOURCES = [PATH_BRIDGE, CASCADE_BRIDGE, ROOT / "src/mclib/command/subsystem.cpp",
                 ROOT / "src/mclib/mechanism/position_mechanism.cpp"]
STATE_VALUES = 8
MAX_STATES = 40000
MOTION_RESULTS = ("Reached", "TimedOut", "Cancelled", "Disabled", "InvalidValue", "NoDrive")
MOTION_RESULT_INVALID_VALUE = MOTION_RESULTS.index("InvalidValue")
#: The min_speed that makes an mclib motion use its own min_output floor
MCLIB_DEFAULT_MIN_SPEED = -1.0
#: curveCircleReverse() backs the other way round for a same-sign heading change this large or larger:
#: 180 less mclib's kReverseArcHalfCircleSlackDeg
REVERSE_ARC_HALF_CIRCLE_FROM_DEG = 160.0
ACTIONS = dict(turn=0, drive=1, arc=2, reverse_arc=3, swing=4, turn_to_point=5, point=6, boomerang=7,
               wall_reset=8)
#: A step that ends further than this from its target, or further off its
#: heading, gets a hint on why
MISS_HINT_IN = dict(boomerang=1.5, pose=1.5, arc=5.5, reverse_arc=5.5)
DEFAULT_MISS_HINT_IN = 2.5
HEADING_HINT_DEG = 5.0
ODOMETRY_DRIFT_IN = 2.5
HEADING_GOALS = {"turn", "swing", "arc", "reverse_arc"}
RAMSETE_SIDE_TOLERANCE_IN = 3.0
PLANNER_RAMSETE_B = 50
RAMSETE_BACK_OFF_IN = (6.0, 18.0)
#: Rocking up less than this onto the edge of the wheels is not reported
ROCK_REPORT_DEG = 0.5
#: Slower than both of these, the robot is standing still
STILL_IPS = 0.5
STILL_DPS = 2.0


def write_json(path, value):
    """Atomic, so the server never reads half a file."""
    path = Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, allow_nan=False) + "\n")
    temporary.replace(path)


class StageError(Exception):
    """A failure the user can act on, with the stage and step it happened in."""

    def __init__(self, message, step=None):
        super().__init__(message)
        self.step = step


class Progress:
    """The stages of one job, written to progress.json after every change."""

    def __init__(self, path, stages):
        self.path = Path(path) if path else None
        self.stages = [dict(id=key, label=label, status="waiting", detail="", seconds=None)
                       for key, label in stages]
        self.step = None
        self.started = {}
        self.write()

    def _stage(self, key):
        return next(stage for stage in self.stages if stage["id"] == key)

    def active(self):
        return next((stage["id"] for stage in self.stages if stage["status"] == "active"), None)

    def begin(self, key, detail=""):
        self._stage(key).update(status="active", detail=detail, started_at=time.time())
        self.started[key] = time.monotonic()
        self.write()

    def note(self, key, detail):
        self._stage(key)["detail"] = detail
        self.write()

    def finish(self, key, detail, status="done"):
        seconds = time.monotonic() - self.started.get(key, time.monotonic())
        self._stage(key).update(status=status, detail=detail, seconds=round(seconds, 2))
        self.write()

    def skip(self, key, detail):
        self._stage(key).update(status="skipped", detail=detail, seconds=0)
        self.write()

    def write(self):
        if self.path:
            write_json(self.path, dict(stages=self.stages, step=self.step))


def source_fingerprint(vexsim):
    """Changes whenever the compiled library or the physics could change."""
    files = [HERE.parent / "run.py", HERE.parent / "bridge.cpp", PATH_BRIDGE, HERE / "path_helpers.hpp",
             CASCADE_BRIDGE, HERE / "cascade_helpers.hpp"]
    files += sorted((ROOT / "src/mclib").rglob("*.cpp")) + sorted((ROOT / "include/mclib").rglob("*.hpp"))
    simulator = Path(vexsim).resolve() / "vexsim"
    files += sorted(simulator.rglob("*.py"))
    digest = hashlib.sha256()
    for path in files:
        name = path.relative_to(simulator.parent) if simulator in path.parents else path.relative_to(ROOT)
        digest.update(str(name).encode())
        digest.update(path.read_bytes())
    return digest.hexdigest()


def build_dir_for(vexsim, cache):
    fingerprint = source_fingerprint(vexsim)
    return fingerprint, Path(cache) / fingerprint[:24]


def feedforward_path(build_dir, robot, suffix=".json"):
    return Path(build_dir) / f"feedforward-{measurement_name(robot)}{suffix}"


def readiness(vexsim, cache, robot):
    """What is already done for planning, without loading any C++."""
    fingerprint, build_dir = build_dir_for(vexsim, cache)
    compiled = (build_dir / "complete.json").is_file()
    measured = feedforward_path(build_dir, robot)
    return dict(fingerprint=fingerprint, compiled=compiled,
                feedforward=strict_json(measured.read_text()) if compiled and measured.is_file() else None)


def declare_planner(lib):
    doubles = C.POINTER(C.c_double)
    lib.planner_plan.argtypes = [doubles, C.c_int, doubles, C.c_double, C.c_double, doubles, C.c_int]
    lib.planner_plan.restype = C.c_int
    lib.planner_follow.argtypes = [doubles, C.c_int, doubles, doubles, C.c_double, C.c_double, C.c_double,
                                   C.c_double, C.c_int]
    lib.planner_follow.restype = C.c_int
    lib.planner_folded_section.argtypes = [doubles, C.c_int]
    lib.planner_folded_section.restype = C.c_int
    lib.planner_move_to_pose.argtypes = [C.c_double, C.c_double, C.c_int, C.c_double, C.c_double, C.c_double,
                                         doubles, doubles, C.c_double, C.c_double, C.c_int]
    lib.planner_move_to_pose.restype = C.c_int
    declare_cascade(lib)
    return lib


def load_library(vexsim, cache, progress, compile_allowed=True):
    """The simulator library for the current sources. Compiles once per
    source fingerprint; later jobs reuse it."""
    sys.path.insert(0, str(Path(vexsim).resolve()))
    fingerprint, build_dir = build_dir_for(vexsim, cache)
    build_dir.mkdir(parents=True, exist_ok=True)
    library = build_dir / "libmclib_vexsim.so"
    marker = build_dir / "complete.json"
    if marker.is_file():
        progress.skip("compile", "Already compiled for these sources.")
        return declare_planner(harness.load_library(library)), fingerprint, build_dir
    if not compile_allowed:
        raise StageError("mclib is not compiled for the current sources yet")
    progress.begin("compile", "Compiling mclib's motion code with g++. This takes 1 to 2 minutes the first time; "
                              "later runs reuse it until the C++ changes.")
    with (build_dir / "build.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not marker.is_file():
            try:
                harness.build(build_dir, extra_sources=EXTRA_SOURCES)
            except RuntimeError as error:
                errors = [line for line in str(error).splitlines() if "error" in line][:8]
                raise StageError("g++ could not compile mclib. First errors:\n" + "\n".join(errors) +
                                 f"\nFull log: {build_dir / 'build.log'}")
            if source_fingerprint(vexsim) != fingerprint:
                raise StageError("The C++ sources changed while compiling. Run again.")
            write_json(marker, dict(source_fingerprint=fingerprint))
    progress.finish("compile", f"Compiled {library}.")
    return declare_planner(harness.load_library(library)), fingerprint, build_dir


def describe_feedforward(value):
    return (f"kS {value['ks']:.2f} V, kV {value['kv']:.4f} V per in/s, top speed {value['top_ips']:.1f} in/s, "
            f"effective track width {value['track_in']:.1f} in.")


def measure_feedforward(lib, build_dir, robot, progress):
    """measure_feedforward() from run.py, kept next to the library it was
    measured with, so only the first job for a robot waits for it. The drive
    measures the same whichever end the claw is on, so that is not passed."""
    path = feedforward_path(build_dir, robot)
    if path.is_file():
        value = strict_json(path.read_text())
        progress.skip("measure", "Measured earlier: " + describe_feedforward(value))
        return value
    traction = robot["traction"]
    label = robot_label(dict(robot, claw_end="front")) + \
        ("" if traction == "none" else f", traction wheels: {TRACTION[traction]}")
    progress.begin("measure", f"Measuring kS, kV and track width for {label} in the simulator. "
                              "This takes a few seconds, once per robot.")
    with feedforward_path(build_dir, robot, ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not path.is_file():
            with contextlib.redirect_stdout(sys.stderr):
                write_json(path, harness.measure_feedforward(lib, robot["preset"], robot["tracking"], {}, traction,
                                                             frame_options(robot)))
    value = strict_json(path.read_text())
    progress.finish("measure", describe_feedforward(value))
    return value


def doubles(values):
    return (C.c_double * max(1, len(values)))(*values)


def path_inputs(project, step, start, feedforward):
    layout = path_layout(step, start)
    settings = project["path_defaults"]
    values = section_values(layout, settings["speed_percent"], feedforward["top_ips"])
    limits = [settings["accel_ips2"], settings["cornering_ips2"], feedforward["track_in"]]
    return layout, values, limits


def planned_states(lib, project, index, start, feedforward, start_ips, end_ips):
    """mclib's planned states for path step @p index starting at pose
    @p start, entering at up to @p start_ips and leaving at up to @p end_ips."""
    step = project["steps"][index]
    layout, values, limits = path_inputs(project, step, start, feedforward)
    out = (C.c_double * (STATE_VALUES * MAX_STATES))()
    count = lib.planner_plan(doubles(values), len(layout["sections"]), doubles(limits), start_ips, end_ips, out,
                             MAX_STATES)
    where = step_name(index, step)
    if count == -1:
        folded = lib.planner_folded_section(doubles(values), len(layout["sections"]))
        if folded < 0:
            raise StageError(f"{where}: mclib could not plan this path. Check the speed and acceleration "
                             "settings are above zero.", index)
        raise StageError(f"{where}: section {folded + 1} doubles back on itself, so it has no direction "
                         f"to plan along. {fold_hint(layout, folded)}", index)
    if count == -2:
        raise StageError(f"{where}: the plan has more than {MAX_STATES} samples. Split it into shorter paths.", index)
    return layout, [out[STATE_VALUES * i:STATE_VALUES * (i + 1)] for i in range(count)]


def plan_path(lib, project, index, start, feedforward, start_ips=0.0, end_ips=0.0):
    """mclib's plan for path step @p index starting at @p start."""
    layout, states = planned_states(lib, project, index, start, feedforward, start_ips, end_ips)
    curved = [abs(state[7]) for state in states if abs(state[7]) > 1e-6]
    tightest = 1 / max(curved) if curved else None
    top_speed = feedforward["top_ips"]
    sections = []
    for number, section in enumerate(layout["sections"]):
        percent = section["speed_percent"] if section["speed_percent"] is not None else \
            project["path_defaults"]["speed_percent"]
        sections.append(dict(index=number, speed_percent=percent, speed_ips=percent / 100 * top_speed,
                             reverse=section["reverse"], start=section["start"],
                             start_handle=section["start_handle"], end_handle=section["end_handle"],
                             end=section["end"]))
    stops = sum(1 for a, b in zip(layout["sections"], layout["sections"][1:]) if a["reverse"] != b["reverse"])
    return dict(index=index, duration_s=states[-1][1], length_in=states[-1][2],
                top_speed_ips=max(abs(state[6]) for state in states),
                tightest_radius_in=tightest, parts=int(states[-1][0]) + 1, stops=stops,
                requested_start_ips=start_ips, requested_end_ips=end_ips,
                start_speed_ips=abs(states[0][6]), end_speed_ips=abs(states[-1][6]),
                headings=layout["headings"], sections=sections,
                states=[[int(s[0]), round(s[1], 4), round(s[2], 3), round(s[3], 3), round(s[4], 3),
                         round(s[5], 2), round(s[6], 3), round(s[7], 5)] for s in states])


def fold_hint(layout, number):
    section = layout["sections"][number]
    leaving = (section["start_handle"][0] - section["start"][0], section["start_handle"][1] - section["start"][1])
    chord = (section["end"][0] - section["start"][0], section["end"][1] - section["start"][1])
    if leaving[0] * chord[0] + leaving[1] * chord[1] >= 0:
        return "Drag its curve handles so they do not cross, or move one of its points."
    facing = layout["headings"][number]
    if section["reverse"]:
        return (f"The robot faces {facing:.0f}° there, so backing up moves it toward {wrap(facing + 180):.0f}°, "
                "away from the next point. Turn off Reverse for this section, or turn the robot first.")
    return (f"The robot faces {facing:.0f}° there, away from the next point. Turn on Reverse for this section, "
            "or turn the robot first.")


def plan_paths(lib, project, feedforward, poses):
    """One plan per step: None for steps that are not paths or have no points.

    Where a path keeps moving into another path, the first ends at the
    fastest speed the second can start at (last to first), and the second
    starts at the speed the first reached (first to last)."""
    steps = project["steps"]
    end_ips = [0.0] * len(steps)
    for index in reversed(range(len(steps))):
        if carries_speed(project, index):
            following = index + 1
            _, fastest = planned_states(lib, project, following, poses[following][0], feedforward,
                                        feedforward["top_ips"], end_ips[following])
            end_ips[index] = abs(fastest[0][6])
    plans, start_ips = [], 0.0
    for index, step in enumerate(steps):
        plan = plan_path(lib, project, index, poses[index][0], feedforward, start_ips, end_ips[index]) \
            if step["type"] == "path" and step["points"] else None
        plans.append(plan)
        start_ips = plan["end_speed_ips"] if carries_speed(project, index) else 0.0
    return plans


def path_settings(project, feedforward):
    settings = project["path_defaults"]
    return dict(feedforward=feedforward, ramsete_b=settings["ramsete_b"], ramsete_zeta=settings["ramsete_zeta"],
                accel_ips2=settings["accel_ips2"], cornering_ips2=settings["cornering_ips2"],
                track_width_in=feedforward["track_in"], top_speed_ips=feedforward["top_ips"])


def plan(raw, vexsim, cache):
    """Plans every path in the project. Needs a compiled library and a
    measured feedforward; prepare() makes both."""
    project = validate_project(raw)
    poses = designed_poses(project)
    state = readiness(vexsim, cache, project["robot"])
    if not state["compiled"] or state["feedforward"] is None:
        return dict(not_ready=True, error="Speeds are not planned yet: the planner is still compiling mclib "
                                          "or measuring this robot.")
    progress = Progress(None, [("compile", "")])
    lib, _, _ = load_library(vexsim, cache, progress, compile_allowed=False)
    plans = plan_paths(lib, project, state["feedforward"], poses)
    return dict(settings=path_settings(project, state["feedforward"]), plans=plans)


def prepare(measured, vexsim, cache, progress_path):
    """Compiles mclib and measures the robot with the settings @p measured
    (project.MEASURED_ROBOT_KEYS)."""
    robot = measured_robot(measured)
    progress = Progress(progress_path, [("compile", "Compile mclib"), ("measure", "Measure the robot")])
    lib, _, build_dir = load_library(vexsim, cache, progress)
    return measure_feedforward(lib, build_dir, robot, progress)


class Recorder:
    """Keeps every frame of a run and streams them to live.jsonl so the page
    can draw the robot while the simulation is still going."""

    def __init__(self, destination, interval=.1):
        self.trace = []
        self.pending = []
        self.live = (Path(destination) / "live.jsonl").open("w")
        self.interval = interval
        self.last_flush = time.monotonic()
        self.phase, self.step = "motion", 0
        self.reset_frame = False

    def record(self, frame):
        frame = dict(frame, phase=self.phase, step=self.step)
        if self.reset_frame:
            frame.update(odometry_error_in=None, coordinate_reset=True)
        self.trace.append(frame)
        self.pending.append(frame)
        if time.monotonic() - self.last_flush >= self.interval:
            self.flush()

    def flush(self):
        for frame in self.pending:
            self.live.write(json.dumps(frame, allow_nan=False) + "\n")
        self.live.flush()
        self.pending.clear()
        self.last_flush = time.monotonic()

    def close(self):
        self.flush()
        self.live.close()


def motion_target(step, end_pose, entry_pose, commanded_heading):
    """Where the controller is asked to finish, as it would be on the robot:
    relative moves count from where the robot is when the step starts."""
    kind = step["type"]
    if kind in STILL_STEPS:
        return dict(x=None, y=None, heading=None)
    if kind == "drive":
        radians = math.radians(commanded_heading)
        return dict(x=entry_pose[0] + step["distance"] * math.sin(radians),
                    y=entry_pose[1] + step["distance"] * math.cos(radians), heading=commanded_heading)
    if kind in ("point", "wall_reset"):
        return dict(x=step["x"], y=step["y"], heading=step.get("heading"))
    if kind in ("boomerang", "path", "pose"):
        return dict(x=end_pose[0], y=end_pose[1], heading=end_pose[2])
    if kind == "turn_to_point":
        angle = math.degrees(math.atan2(step["x"] - entry_pose[0], step["y"] - entry_pose[1]))
        return dict(x=None, y=None, heading=angle + (180 if step["direction"] == -1 else 0))
    if kind in ("arc", "reverse_arc"):
        initial, final = math.radians(entry_pose[2]), math.radians(step["heading"])
        return dict(x=entry_pose[0] + step["radius"] * (math.cos(initial) - math.cos(final)),
                    y=entry_pose[1] + step["radius"] * (math.sin(final) - math.sin(initial)),
                    heading=step["heading"])
    return dict(x=None, y=None, heading=step["heading"])


def follow_path(lib, bridge, project, step, start, feedforward, timeout_ms, plan):
    layout, values, limits = path_inputs(project, step, start, feedforward)
    ramsete = ramsete_values(project, feedforward)
    result = lib.planner_follow(doubles(values), len(layout["sections"]), doubles(limits), doubles(ramsete),
                                plan["requested_start_ips"], plan["requested_end_ips"], timeout_ms, step["volts"],
                                0 if step["chain"] else 1)
    if bridge.exceptions:
        raise RuntimeError("; ".join(bridge.exceptions))
    if result < 0:
        raise ValueError("mclib could not plan this path")
    return result


def ramsete_values(project, feedforward):
    settings = project["path_defaults"]
    return [feedforward["ks"], feedforward["kv"], settings["ramsete_b"], settings["ramsete_zeta"],
            feedforward["track_in"]]


def pose_speed_ips(project, feedforward):
    return project["path_defaults"]["speed_percent"] / 100 * feedforward["top_ips"]


def move_to_pose(lib, bridge, project, step, feedforward, timeout_ms):
    settings = project["path_defaults"]
    limits = [settings["accel_ips2"], settings["cornering_ips2"], feedforward["track_in"]]
    result = lib.planner_move_to_pose(step["x"], step["y"], step["direction"], step["heading"], step["lead"],
                                      pose_speed_ips(project, feedforward), doubles(limits),
                                      doubles(ramsete_values(project, feedforward)), timeout_ms, step["volts"],
                                      0 if step["chain"] else 1)
    if bridge.exceptions:
        raise RuntimeError("; ".join(bridge.exceptions))
    if result == MOTION_RESULT_INVALID_VALUE:
        raise ValueError("mclib could not plan a curve to this pose: the target is behind the robot or "
                         "arrives against its direction of travel, so the curve folds back on itself. "
                         "Lower the lead, or turn first")
    return result


def invoke(lib, bridge, rig, project, step, start, feedforward, timeout_ms, plan):
    """Runs one step with the real mclib call. Returns followTrajectory()'s
    MotionResult for paths, wallReset()'s result for wall resets, and
    cascade::MoveResult for the lift, the claw and the roller."""
    kind = step["type"]
    if kind in MECHANISMS:
        return rig.move(kind, step[f"{kind}_preset"], timeout_ms)
    if kind == "roller":
        return rig.spin_roller(step, timeout_ms)
    if kind == "path":
        return follow_path(lib, bridge, project, step, start, feedforward, timeout_ms, plan)
    if kind == "pose":
        return move_to_pose(lib, bridge, project, step, feedforward, timeout_ms)
    if kind == "reverse_arc":
        change = math.remainder(step["heading"] - bridge.pose()[2], 360)
        if change * step["radius"] > 1e-8 and abs(change) < REVERSE_ARC_HALF_CIRCLE_FROM_DEG:
            raise ValueError("A reverse arc needs the radius and the heading change to have opposite signs "
                             "from where the robot is now. Flip the radius sign or change the heading")
    if kind == "wall_reset" and project["field"] == "open":
        bridge.sim.dynamics.locked = True
    first = step.get("distance", step.get("x", step.get("heading", 0)))
    second = step.get("y", step.get("radius", 0))
    min_volts = step.get("min_volts")
    return bridge.run(ACTIONS[kind], a=first, b=second, heading=step.get("heading", 0),
                      timeout=timeout_ms, direction=step.get("direction", 1), stop=not step["chain"],
                      volts=step["volts"], min_volts=MCLIB_DEFAULT_MIN_SPEED if min_volts is None else min_volts,
                      current=step.get("current_ma", 1000), lead=step.get("lead", .5))


def path_gap(frames, states):
    """Largest distance between the simulated robot and the nearest planned
    point, and when it happened."""
    worst, when = 0.0, None
    planned = [(state[3], state[4]) for state in states]
    for frame in frames:
        position = (frame["true_x"], frame["true_y"])
        gap = min(math.dist(position, point) for point in planned)
        if gap > worst:
            worst, when = gap, frame["t"]
    return worst, when


def reading(key, label, message, measured=None, unit=""):
    return dict(id=key, label=label, message=message, measured=measured, unit=unit)


def wheel_side(edge, back_is_front=False):
    """Which of the robot's wheels a footprint edge of vexsim's chassis is: front, back, left or right. With
    @p back_is_front the robot's front is the chassis's back, so each edge is the opposite one."""
    toward = -1 if back_is_front else 1
    if abs(edge.nx) >= abs(edge.ny):
        return "front" if toward * edge.nx > 0 else "back"
    return "left" if toward * edge.ny > 0 else "right"


class TipWatch:
    """How far the robot rocks up onto one edge of its wheels in each step,
    and when it falls over."""

    def __init__(self, sim, back_is_front=False):
        self.sim = sim
        self.back_is_front = back_is_front
        self.fell_at = None

    def watch(self):
        if self.fell_at is None and self.sim.dynamics.tilt.fallen:
            self.fell_at = self.sim.t

    def begin_step(self):
        self.sim.dynamics.tilt.clear_most()

    def fall_readings(self, started):
        """How the robot fell over, for the step it fell in, else none."""
        from vexsim.units import INCH
        tilt = self.sim.dynamics.tilt
        if not tilt.fallen or self.fell_at < started:
            return []
        return [reading("fell", "Fell over",
                        f"The robot fell over at {self.fell_at:.2f} s. It tipped toward its "
                        f"{wheel_side(tilt.edge, self.back_is_front)} "
                        f"past {math.degrees(tilt.balance):.0f}°, where its centre of mass, "
                        f"{self.sim.chassis.cg_height / INCH:.1f} in up, was over the lowest edge of the robot on "
                        "that side. It lies there for the rest of the run.")]

    def rock_lines(self):
        """How far the robot rocked onto the edge of its wheels this step,
        when it rocked enough to say and did not fall."""
        tilt = self.sim.dynamics.tilt
        if tilt.fallen or math.degrees(tilt.most) < ROCK_REPORT_DEG:
            return []
        return [f"The robot rocked {math.degrees(tilt.most):.1f}° onto its "
                f"{wheel_side(tilt.most_edge, self.back_is_front)} wheels. "
                f"It falls over at {math.degrees(tilt.most_balance):.0f}°."]


class OdometryAtRest:
    """Odometry trails a moving robot, so a step that ends moving measures
    that trail along with any drift. For such a step this adds the gap the
    next time the robot stands still, if that is before the next step ends
    and no wall reset comes first."""

    def __init__(self, trace):
        self.trace = trace
        self.scanned = 0
        self.waiting = []

    def watch(self, row, speed_ips):
        if row["odometry_error_in"] is not None and speed_ips >= STILL_IPS:
            self.waiting.append((row, speed_ips))

    def report(self):
        for frame in self.trace[self.scanned:]:
            if frame.get("coordinate_reset"):
                self.waiting.clear()
            elif frame["speed_ips"] < STILL_IPS and abs(frame["yaw_rate_dps"]) < STILL_DPS:
                resolved = [entry for entry in self.waiting if entry[0]["return_time_s"] < frame["t"]]
                for row, speed_ips in resolved:
                    self.waiting.remove((row, speed_ips))
                    if frame["step"] > row["index"] + 1:
                        continue
                    after = next(number for number, line in enumerate(row["info"])
                                 if line.startswith("Odometry was")) + 1
                    row["info"].insert(after, f"The step ended with the robot moving at {speed_ips:.1f} in/s, "
                                              "and odometry trails a moving robot. The next time the robot "
                                              f"stood still, at {frame['t']:.2f} s in step {frame['step'] + 1}, "
                                              f"odometry was {frame['odometry_error_in']:.2f} in from the "
                                              "simulated position.")
        self.scanned = len(self.trace)


def mechanism_readings(step, timeout_ms, duration_ms, motion_result, pose_text):
    kind = step["type"]
    preset = MECHANISMS[kind]["presets"][step[f"{kind}_preset"]]
    seconds, limit_s = duration_ms / 1000, timeout_ms / 1000
    if kind == "claw":
        verb = "closed" if step["claw_preset"] == "closed" else "opened"
        return [reading("time", "Time", f"The claw {verb} in {seconds:.2f} s: {pose_text}.",
                        measured=round(seconds, 3), unit="s")]
    if motion_result == MOVE_RESULTS.index("Reached the preset"):
        message = f"The lift reached {preset} in {seconds:.2f} s: {pose_text}."
    else:
        message = f"The lift had not reached {preset} when its {limit_s:.2f} s time limit ran out: {pose_text}."
    return [reading("time", "Time", message, measured=round(seconds, 3), unit="s")]


def roller_readings(step, timeout_ms, duration_ms, motion_result, turned_deg):
    seconds, limit_s = duration_ms / 1000, timeout_ms / 1000
    if motion_result == MOVE_RESULTS.index("Reached the preset"):
        message = f"The roller turned {turned_deg:.0f}° in {seconds:.2f} s."
    else:
        message = (f"The roller had turned {turned_deg:.0f}° of {step['roller_deg']:g}° when its {limit_s:.2f} s "
                   "time limit ran out.")
    return [reading("time", "Time", message, measured=round(seconds, 3), unit="s")]


def match_load_report(step, started_s, error):
    """What the Drive Team loaded, and the rule it broke if it loaded in
    the autonomous period (<SG11a>). The simulator keeps time in 1 ms steps,
    so the start is compared in whole milliseconds, clear of the sum's
    rounding."""
    load = describe_match_load(step)
    loaded = (f"The Drive Team stood {load}, {started_s:.2f} s into the match." if error is None else
              f"The Drive Team could not stand {load}: {error}.")
    breaks = []
    if round(started_s * 1000) < round(AUTONOMOUS_S * 1000):
        breaks.append(f"Match Loads may only be loaded in the Driver Controlled Period (SG11a). This step starts "
                      f"{started_s:.2f} s into the match, inside the {AUTONOMOUS_S:g} s autonomous period.")
    return [reading("loaded", "Loaded", loaded, measured=round(started_s, 2), unit="s")], breaks


def start_rules(report):
    """The first step's lines on the robot's size at the start and its
    motors: (the lines within the rules, the rules broken)."""
    start, motors = report["start_in"], report["motors_w"]
    size = f"{start['length']:.2f} in long, {start['width']:.2f} in wide and {start['height']:.2f} in tall"
    lines = [(f"The robot starts {size}. Each must be at most {start['limit']:g} in (SG1).", start["passed"]),
             (f"The drive motors are rated {motors['drive']:g} W. The limit is {motors['drive_limit']:g} W (R11).",
              motors["passed"])]
    return [line for line, legal in lines if legal], [line for line, legal in lines if not legal]


def step_readings(step, target, timeout_ms, duration_ms, actual, estimate_at_exit, stopped, motion_result,
                  configuration_error):
    """What one step did, each with its number: (readings, how far it
    ended from its target in inches, how far off its heading in degrees)."""
    kind = step["type"]
    chained = step["chain"]
    ended = "Handed off" if chained else "Ended"
    readings = []
    if configuration_error:
        readings.append(reading("setup", "Setup", f"Not run: {configuration_error}."))
    if not chained:
        readings.append(reading("stopped", "Stopped", "The drive was stopped at the end." if stopped else
                                "The drive was still powered when the step ended."))
    if kind == "wall_reset":
        touched = bool(motion_result)
        readings.append(reading("wall", "Wall contact", "Detected the wall (motor stall)." if touched else
                                f"Did not detect the wall: the motor current never stayed above "
                                f"{step['current_ma']:g} mA."))
        miss = max(math.dist(estimate_at_exit[:2], (step["x"], step["y"])),
                   abs(math.remainder(estimate_at_exit[2] - step["heading"], 360)))
        readings.append(reading("reset", "Odometry reset",
                                f"Odometry was set to ({step['x']:g}, {step['y']:g}) facing {step['heading']:g}°."
                                if touched and miss < 1e-6 else "Odometry was not set to the requested pose."))
        return readings, None, None
    seconds, limit_s = duration_ms / 1000, timeout_ms / 1000
    finished = duration_ms < timeout_ms - .5
    readings.append(reading("time", "Time",
                            f"Finished in {seconds:.2f} s of its {limit_s:.2f} s time limit." if finished else
                            f"The {limit_s:.2f} s time limit ended the motion.",
                            measured=round(seconds, 3), unit="s"))
    position_error = heading_error = None
    if target["x"] is not None:
        position_error = math.hypot(actual[0] - target["x"], actual[1] - target["y"])
        readings.append(reading("position", "Position", f"{ended} {position_error:.2f} in from the target.",
                                measured=round(position_error, 3), unit="in"))
    if target["heading"] is not None:
        heading_error = abs(math.remainder(actual[2] - target["heading"], 360))
    if heading_error is not None and (not chained or kind in HEADING_GOALS):
        readings.append(reading("heading", "Heading", f"{ended} {heading_error:.1f}° off the target heading.",
                                measured=round(heading_error, 3), unit="°"))
    return readings, position_error, heading_error


def stopping_readings(hold_frames, last_step):
    """How long and how far the robot slid once a stopping step's motion
    ended, when it was still moving then. The slide ends when the robot is
    still or starts back the other way, as the motors' hold pulls it back."""
    first = hold_frames[0]
    if first["speed_ips"] < STILL_IPS:
        return []
    ended = f"The motion ended with the robot at {first['speed_ips']:.1f} in/s."
    heading_on = math.copysign(1, first["forward_speed_ips"])
    still = next((frame for frame in hold_frames
                  if frame["speed_ips"] < STILL_IPS or frame["forward_speed_ips"] * heading_on <= 0), None)
    if still is None:
        last = hold_frames[-1]
        after = "the run ended" if last_step else "the next step started"
        return [reading("stopping", "Stopping", f"{ended} It was still moving at {last['speed_ips']:.1f} in/s "
                                                f"{last['t'] - first['t']:.2f} s later, when {after}.")]
    slid = math.dist((first["true_x"], first["true_y"]), (still["true_x"], still["true_y"]))
    return [reading("stopping", "Stopping", f"{ended} It braked to a stop {still['t'] - first['t']:.2f} s and "
                                            f"{slid:.1f} in later.", measured=round(slid, 2), unit="in")]


def fell_short(step, position_error, heading_error, finished):
    """Whether the step ended far enough from its target, or late enough,
    to need a hint on why."""
    kind = step["type"]
    missed_position = position_error is not None and position_error > MISS_HINT_IN.get(kind, DEFAULT_MISS_HINT_IN)
    missed_heading = (heading_error is not None and (not step["chain"] or kind in HEADING_GOALS)
                      and heading_error > HEADING_HINT_DEG)
    return not finished or missed_position or missed_heading


def settle_report(plan, frames, started, returned, ramsete_b):
    """What followTrajectory() did after its plan ran out: an info line, and
    a hint when it had to back off and drive back in."""
    plan_end = started + plan["duration_s"]
    after = [frame for frame in frames if frame["t"] >= plan_end]
    if not after:
        return None, None
    frame, end = after[0], plan["states"][-1]
    heading = math.radians(end[5])
    dx, dy = end[3] - frame["estimated_x"], end[4] - frame["estimated_y"]
    side = abs(dx * math.cos(heading) - dy * math.sin(heading))
    miss = math.hypot(dx, dy)
    settle_s = returned - plan_end
    info = (f"When the plan ran out, odometry put the robot {miss:.1f} in from the end point "
            f"({side:.1f} in to the side). The final turn and settle took {settle_s:.2f} s.")
    if side <= RAMSETE_SIDE_TOLERANCE_IN:
        return info, None
    back_off = min(max(4 * side, RAMSETE_BACK_OFF_IN[0]), RAMSETE_BACK_OFF_IN[1])
    hint = (f"The robot finished the plan {side:.1f} in to the side of the end point. followTrajectory() fixes a "
            f"sideways miss over {RAMSETE_SIDE_TOLERANCE_IN:g} in by backing off {back_off:.0f} in and driving back "
            f"in with boomerang(), which took {settle_s:.2f} s here. {staying_on_the_plan(ramsete_b)}")
    return info, hint


def staying_on_the_plan(ramsete_b):
    weak = ramsete_b < PLANNER_RAMSETE_B
    gain = f"raise RAMSETE b (now {ramsete_b:g}; the planner's default is {PLANNER_RAMSETE_B}), " if weak else ""
    return f"To stay on the plan: {gain}lower the speed limit through tight turns, or make the turns wider."


def chained_path_hint(position_error, ramsete_b):
    return (f"A path that keeps moving ends when its plan runs out, with no settle, so the next step starts "
            f"{position_error:.1f} in from where it was planned to. {staying_on_the_plan(ramsete_b)}")


def advice(step, position_error, odometry_error, finished, chained_path, ramsete_b):
    kind = step["type"]
    notes = []
    if odometry_error is not None and odometry_error > ODOMETRY_DRIFT_IN:
        notes.append(f"Odometry and the simulated robot were {odometry_error:.1f} in apart when the step ended. "
                     "Wheel slip fools drive encoders; check the tracking setup before changing gains.")
    if not finished and step.get("min_volts") and not step["chain"]:
        notes.append(f"The {step['min_volts']:g} V Min voltage kept the drive from slowing enough to settle, so "
                     "it rocked across the target until the time limit. Lower it, or leave it on Automatic.")
    elif not finished:
        short = f" {position_error:.1f} in from its target" if position_error is not None else ""
        notes.append(f"The time limit ended the motion{short}. If the step should reach its target, raise the "
                     "time limit, or look at the voltage and heading graphs for oscillation or too little output.")
    missed = position_error is not None and position_error > MISS_HINT_IN.get(kind, DEFAULT_MISS_HINT_IN)
    if missed and chained_path:
        notes.append(chained_path_hint(position_error, ramsete_b))
    elif missed and finished and odometry_error is not None and odometry_error <= ODOMETRY_DRIFT_IN:
        notes.append("Odometry agreed with the real position, so the controller itself stopped short. "
                     "Check its exit conditions and gains.")
    return notes


def stopped_by_hit(contacts, entry, end, target):
    """The one hint for a step that fell short after the robot hit something:
    what stopped it and how much of the move it made."""
    hardest = max(contacts, key=lambda contact: contact.peak_force)
    if target["x"] is not None:
        asked = math.dist(entry[:2], (target["x"], target["y"]))
        made = f"it moved {math.dist(entry[:2], end[:2]):.1f} in of the {asked:.1f} in asked for"
    else:
        asked = abs(math.remainder(target["heading"] - entry[2], 360))
        made = f"it turned {abs(math.remainder(end[2] - entry[2], 360)):.0f}° of the {asked:.0f}° asked for"
    return (f"The robot was stopped by {hardest.element}: {made}. The controller was not at fault. "
            "Move the route clear of it, or end the step before it.")


PLACEMENT_KEYS = ("placement_x_in", "placement_y_in", "placement_heading_deg")
TOUCHING_IN = .1
TOUCHING_DEG = .25


def placement_of(conditions, scale=1):
    return {key: conditions[key] * scale for key in PLACEMENT_KEYS}


def placement_words(placement):
    x, y, heading = (placement[key] for key in PLACEMENT_KEYS)
    return (f"{abs(x):.2f} in {'right' if x >= 0 else 'left'} and {abs(y):.2f} in {'forward' if y >= 0 else 'back'} "
            f"of the start pose, turned {abs(heading):.2f}° {'clockwise' if heading >= 0 else 'anticlockwise'}")


def placement_lines(asked, used, moved_back_from):
    lines = []
    if moved_back_from:
        lines.append(f"Placed {placement_words(asked)}, the robot would start inside {', '.join(moved_back_from)}, "
                     "so it was moved back toward the start pose until it touched.")
    if any(used.values()):
        lines.append(f"The robot stood {placement_words(used)}. Odometry and the heading started at the start pose.")
    return lines


def physics_bridge(lib, project, placement):
    """The simulator with the robot standing at the start pose moved by
    `placement`. Odometry and the inertial sensor are set to the start pose
    itself, the way a robot set down a little off its mark is told it is on it."""
    conditions, start, robot = project["conditions"], project["start"], project["robot"]
    standing = (start["x"] + placement["placement_x_in"], start["y"] + placement["placement_y_in"],
                start["heading"] + placement["placement_heading_deg"])
    bridge = harness.PhysicsBridge(lib, robot["preset"], soc=conditions["battery_percent"] / 100,
                                   friction=conditions["grip_percent"] / 100,
                                   encoder_heading=robot["heading_source"] == "encoders",
                                   seed=conditions["noise_seed"], tracking_mode=robot["tracking"],
                                   traction=robot["traction"],
                                   tuning=project["gains"], start_pose=standing,
                                   sim_time_limit=LIMITS["max_simulated_s"], frame=frame_options(robot),
                                   back_is_front=robot["claw_end"] == "back")
    if any(placement.values()):
        lib.sim_set_pose(start["x"], start["y"], start["heading"])
    bridge.set_slew(project["slew"]["speed_up_v"], project["slew"]["slow_down_v"])
    return bridge


def close_enough_to_touching(asked, fraction):
    return (math.hypot(asked["placement_x_in"], asked["placement_y_in"]) * fraction <= TOUCHING_IN
            and abs(asked["placement_heading_deg"]) * fraction <= TOUCHING_DEG)


def placed_world(lib, project):
    """The simulator and field with the robot where it was placed. A placement
    that puts the robot inside a field element, a piece or another robot is cut
    back toward the start pose, halving the gap each try, until the robot is
    within TOUCHING_IN and TOUCHING_DEG of touching it. Another robot standing
    inside something is an error whatever the placement. Returns the bridge,
    the world, the placement used and what the robot was moved back from."""
    from vexsim.override import StartOverlapError

    def build(scale):
        placement = placement_of(project["conditions"], scale)
        bridge = physics_bridge(lib, project, placement)
        try:
            world = make_world(project["field"], bridge.sim, project["preload"], project["other_robots"])
        except StartOverlapError as error:
            if error.robot != "the robot":
                raise StageError(start_overlap_error(error.overlaps, error.robot)) from error
            raise
        return bridge, world, placement

    asked = placement_of(project["conditions"])
    try:
        return (*build(1), None)
    except StartOverlapError as error:
        if not any(asked.values()):
            raise StageError(start_overlap_error(error.overlaps)) from error
        moved_back_from = sorted({overlap.name for overlap in error.overlaps})
    clear, inside, built = 0, 1, None
    while not close_enough_to_touching(asked, inside - clear):
        middle = (clear + inside) / 2
        try:
            built = build(middle)
            clear = middle
        except StartOverlapError:
            inside, built = middle, None
    if built is None:
        try:
            built = build(clear)
        except StartOverlapError as error:
            raise StageError(start_overlap_error(error.overlaps)) from error
    return (*built, moved_back_from)


def other_robots_at_end(world, project):
    """Each other robot's end report, with the line that says it."""
    drives_a_path = {robot["role"]: bool(robot["path"]) for robot in project["other_robots"]}
    return [dict(report, text=describe_end(report, drives_a_path[report["role"]])) for report in end_reports(world)]


def execute(raw, destination, vexsim, cache):
    """Runs the whole routine in vexsim with mclib's C++ and reports what
    each step did. A step that breaks a rule is the last one run."""
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    progress = Progress(destination / "progress.json",
                        [("check", "Check the routine"), ("compile", "Compile mclib"),
                         ("measure", "Measure the robot"), ("plan", "Plan path speeds"),
                         ("simulate", "Simulate in vexsim"), ("report", "Report each step")])
    try:
        return _execute(raw, destination, vexsim, cache, progress)
    except Exception as error:
        stage = progress.active() or "check"
        if stage:
            progress.finish(stage, str(error), status="failed")
        step = getattr(error, "step", None)
        write_json(destination / "error.json", dict(error=str(error), stage=stage, step=step))
        raise


def _execute(raw, destination, vexsim, cache, progress):
    progress.begin("check", "Checking every step and the points of every path.")
    try:
        project = validate_project(raw)
        poses = designed_poses(project)
    except ProjectError as error:
        raise StageError(str(error), error.step)
    for index, step in enumerate(project["steps"]):
        if step["type"] == "path" and not step["points"]:
            raise StageError(f"{step_name(index, step)} has no points yet. Click on the field to add at least one.",
                             index)
    write_json(destination / "project.json", project)
    paths = [i for i, step in enumerate(project["steps"]) if step["type"] == "path"]
    progress.finish("check", f"{len(project['steps'])} steps, {len(paths)} of them paths.")
    lib, fingerprint, build_dir = load_library(vexsim, cache, progress)
    from vexsim import setup_cache
    setup_cache.use(build_dir / "setup")
    robot = project["robot"]
    feedforward = plans = None
    if any(step["type"] in RAMSETE_STEPS for step in project["steps"]):
        feedforward = measure_feedforward(lib, build_dir, robot, progress)
    else:
        progress.skip("measure", "No path or curve-to-pose steps, so no feedforward is needed.")
    if paths:
        progress.begin("plan", "Planning speeds along every path with mclib's trajectory planner.")
        plans = plan_paths(lib, project, feedforward, poses)
        total = sum(item["duration_s"] for item in plans if item)
        count = len(paths)
        progress.finish("plan", f"Planned {count} path{'s' * (count != 1)}: {total:.2f} s of driving.")
    else:
        progress.skip("plan", "No path steps to plan.")
    time_limits = [step_time_limit(step, plans[index] if plans else None)
                   for index, step in enumerate(project["steps"])]
    stopping = sum(not step["chain"] for step in project["steps"])
    budget_s = (sum(time_limits) + LIMITS["hold_ms"] * stopping) / 1000
    if budget_s > LIMITS["max_simulated_s"]:
        raise StageError(f"The time limits add up to {budget_s:.1f} s with the 0.3 s pause after each step that "
                         "stops. "
                         f"The simulator runs at most {LIMITS['max_simulated_s']} s. Lower some time limits "
                         "or split the routine.")
    bridge, world, placement, moved_back_from = placed_world(lib, project)
    recorder = Recorder(destination)
    rig = CascadeRig(lib, bridge, world) if project["field"] == "override" else None
    rules = RuleWatch(world, PRESETS[robot["preset"]]["drive_watts"]) if rig else None
    rule_breaks = []
    pieces = piece_list(world.pieces) if rig else None
    if world is not None:
        bridge.step_world = rig.step_world if rig else world.step

    autonomous = None
    tips = TipWatch(bridge.sim, bridge.back_is_front)
    odometry_at_rest = OdometryAtRest(recorder.trace)

    def with_world(frame):
        nonlocal autonomous
        tips.watch()
        if world is None:
            return frame
        if rig:
            broken = rules.watch()
            if broken:
                rule_breaks.append((bridge.sim.t, broken))
        if rig and autonomous is None and bridge.sim.t >= AUTONOMOUS_S:
            autonomous = autonomous_summary(world, rules)
        return dict(frame, **(frame_telemetry(world) if rig else world.telemetry()))

    def capture():
        return with_world(bridge.capture())

    bridge.on_capture = lambda frame: recorder.record(with_world(frame))
    write_json(destination / "live.json", dict(steps=[], pieces=pieces))
    progress.begin("simulate", "Running each step with the real mclib motion calls against vexsim physics.")
    rows = []
    halted = None
    total = len(project["steps"])
    wall_start = time.monotonic()
    for index, step in enumerate(project["steps"]):
        label = STEP_TYPES[step["type"]]["label"]
        progress.step = dict(index=index, total=total, label=label)
        progress.note("simulate", f"Step {index + 1} of {total}: {label}.")
        timeout_ms = time_limits[index]
        if halted:
            rows.append(dict(index=index, type=step["type"], executed=False, skipped_because=halted,
                             readings=[], rule_breaks=[], notes=[], target=None, timeout_ms=timeout_ms,
                             start_time_s=bridge.sim.t, end_time_s=bridge.sim.t))
            continue
        designed_start, designed_end = poses[index]
        target = motion_target(step, designed_end, bridge.pose(), bridge.commanded_heading())
        started = bridge.sim.t
        recorder.phase, recorder.step = "motion", index
        recorder.record(capture())
        entry_truth = bridge.truth()
        configuration_error = None
        faces_before = toggle_faces(world) if rig else None
        roller_at_start = world.mechanism.roller.angle if rig else None
        if rig:
            rig.begin_actions(step["actions"])
        tips.begin_step()
        try:
            if step["type"] == "match_load":
                motion_result = load_match(world, step)
            elif step["type"] == "wait":
                bridge.advance_idle(step["wait_ms"])
                motion_result = None
            else:
                motion_result = invoke(lib, bridge, rig, project, step, designed_start, feedforward, timeout_ms,
                                       plans[index] if plans else None)
        except ValueError as error:
            configuration_error = str(error)
            motion_result = None
        late_actions = rig.finish_actions() if rig else 0
        returned = bridge.sim.t
        roller_turned = math.degrees(abs(world.mechanism.roller.angle - roller_at_start)) if rig else None
        mechanism_at_return = mechanism_reading(world, step["type"])[0] if step["type"] in MECHANISMS else None
        truth_at_exit, estimate_at_exit = bridge.truth(), bridge.pose()
        coordinate_reset = step["type"] == "wall_reset" and bool(motion_result)
        recorder.reset_frame = coordinate_reset
        recorder.record(capture())
        handoff_speed_ips = recorder.trace[-1]["speed_ips"]
        if not step["chain"] and step["type"] != "wait":
            recorder.phase = "hold"
            bridge.advance_idle(LIMITS["hold_ms"])
            recorder.record(capture())
        actual = bridge.truth()
        duration_ms = (returned - started) * 1000
        step_breaks = []
        if step["type"] in MECHANISMS:
            readings = mechanism_readings(step, timeout_ms, duration_ms, motion_result, mechanism_at_return)
            position_error = heading_error = None
        elif step["type"] == "roller":
            readings = roller_readings(step, timeout_ms, duration_ms, motion_result, roller_turned)
            position_error = heading_error = None
        elif step["type"] == "match_load":
            readings, step_breaks = match_load_report(step, started, configuration_error)
            position_error = heading_error = None
        elif step["type"] == "wait":
            readings = [reading("time", "Time", f"Waited {duration_ms / 1000:.2f} s, to {returned:.2f} s into "
                                                "the match.", measured=round(duration_ms / 1000, 3), unit="s")]
            position_error = heading_error = None
        else:
            readings, position_error, heading_error = step_readings(
                step, target, timeout_ms, duration_ms, actual, estimate_at_exit, bridge.stopped(), motion_result,
                configuration_error)
            if not step["chain"]:
                hold = [frame for frame in recorder.trace if frame["step"] == index and frame["phase"] == "hold"]
                readings += stopping_readings(hold, index == total - 1)
        info = placement_lines(placement_of(project["conditions"]), placement, moved_back_from) if index == 0 else []
        if rig and index == 0:
            legal_lines, broken_lines = start_rules(rules.report())
            info += legal_lines
            step_breaks = broken_lines + step_breaks
        step_breaks += [message for t, message in rule_breaks if started <= t <= bridge.sim.t]
        readings += tips.fall_readings(started)
        odometry_error = None if coordinate_reset else math.dist(estimate_at_exit[:2], truth_at_exit[:2])
        finished = duration_ms < timeout_ms - .5
        chained_path = step["chain"] and step["type"] == "path"
        contacts = contacts_between(world, started, bridge.sim.t)
        hit_hint = (stopped_by_hit(contacts, entry_truth, actual, target)
                    if contacts and step["type"] not in STILL_STEPS and
                    fell_short(step, position_error, heading_error, finished) else None)
        if step["type"] == "lift":
            notes = [] if finished else ["The lift ran out of time. Check the lift current in the telemetry: high "
                                         "current means it was pushing against something."]
        elif step["type"] in STILL_STEPS:
            notes = []
        elif hit_hint:
            notes = [hit_hint]
        else:
            notes = advice(step, position_error, odometry_error, finished, chained_path,
                           project["path_defaults"]["ramsete_b"])
        info += tips.rock_lines()
        if odometry_error is not None:
            info.append(f"Odometry was {odometry_error:.2f} in from the simulated position when the step ended.")
        if coordinate_reset:
            info.append("The wall reset moved the odometry frame, so odometry is no longer compared with the "
                        "simulated position.")
        if step["chain"]:
            facing = f", {heading_error:.1f}° off this step's target heading" if heading_error is not None else ""
            info.append(f"Kept moving into step {index + 2} at {handoff_speed_ips:.1f} in/s{facing}. "
                        "The next step started at once, with no pause.")
        if step["type"] == "path":
            moving = [f for f in recorder.trace if f["step"] == index and f["phase"] == "motion"
                      and f["t"] <= returned]
            gap, when = path_gap(moving, plans[index]["states"])
            info.append(f"Largest gap from the planned path: {gap:.2f} in" +
                        (f", {when - started:.2f} s into the step." if when is not None else "."))
            if step["chain"]:
                info.append(f"Planned to take {plans[index]['duration_s']:.2f} s; the step took "
                            f"{duration_ms / 1000:.2f} s. It kept moving, so there was no final turn or settle.")
            else:
                info.append(f"Planned to take {plans[index]['duration_s']:.2f} s; the step took "
                            f"{duration_ms / 1000:.2f} s including the final turn and settle.")
                settle_info, settle_hint = settle_report(plans[index], moving, started,
                                                         returned, project["path_defaults"]["ramsete_b"])
                if settle_info:
                    info.append(settle_info)
                if settle_hint and not hit_hint:
                    notes.append(settle_hint)
            if motion_result is not None:
                info.append(f"followTrajectory() returned {MOTION_RESULTS[motion_result]}.")
        if step["type"] == "pose" and motion_result is not None:
            info.append(f"moveToPose() returned {MOTION_RESULTS[motion_result]}.")
        if late_actions:
            info.append(f"{late_actions} mechanism action{'s' * (late_actions != 1)} had not run when the "
                        "motion ended, so " + ("they" if late_actions != 1 else "it") + " ran then.")
        info.extend(describe_contact(contact, started) for contact in contacts)
        if rig:
            info.extend(claw_events(world, started, bridge.sim.t))
            info.extend(toggle_events(world, faces_before))
        rows.append(dict(index=index, type=step["type"], executed=True, configuration_error=configuration_error,
                         contacts=[contact_dict(contact, started) for contact in contacts],
                         readings=readings, rule_breaks=step_breaks, notes=notes, info=info, target=target,
                         timeout_ms=timeout_ms,
                         position_error_in=position_error, heading_error_deg=heading_error,
                         odometry_error_in=odometry_error, duration_s=round(duration_ms / 1000, 3),
                         start_time_s=started, return_time_s=returned, end_time_s=bridge.sim.t,
                         true_pose=actual, estimated_pose_at_exit=estimate_at_exit,
                         coordinate_reset=coordinate_reset,
                         score=score_summary(world) if rig else None,
                         move_result=MOVE_RESULTS[motion_result] if step["type"] in MECHANISM_STEPS and
                         motion_result is not None else None,
                         motion_result=MOTION_RESULTS[motion_result] if step["type"] in RAMSETE_STEPS and
                         motion_result is not None else None))
        odometry_at_rest.watch(rows[-1], handoff_speed_ips)
        odometry_at_rest.report()
        if step_breaks:
            halted = f"Not run: step {index + 1} broke a rule, so the run stopped there."
        write_json(destination / "live.json", dict(steps=rows, pieces=pieces))
    bridge.on_capture = None
    recorder.close()
    if rig and autonomous is None:
        autonomous = autonomous_summary(world, rules)
    progress.step = None
    progress.finish("simulate", f"Simulated {bridge.sim.t:.2f} s of robot time in "
                                f"{time.monotonic() - wall_start:.1f} s.")
    progress.begin("report", "Collecting what every step did.")
    if source_fingerprint(vexsim) != fingerprint:
        raise StageError("The C++ or the simulator changed while this ran. Run again before trusting the result.")
    ran_steps = sum(row["executed"] for row in rows)
    broke_rule = next((row["index"] for row in rows if row["rule_breaks"]), None)
    summary = dict(steps=len(rows), ran_steps=ran_steps, skipped_steps=len(rows) - ran_steps,
                   broke_rule_in_step=broke_rule, simulated_s=round(bridge.sim.t, 3))
    result = dict(legal=broke_rule is None, summary=summary, steps=rows, trace=recorder.trace,
                  plans=plans or [None] * len(rows), settings=path_settings(project, feedforward) if feedforward else None,
                  designed_poses=poses, project=project, source_fingerprint=fingerprint,
                  stages=progress.stages, pieces=pieces, score=score_summary(world) if rig else None,
                  autonomous=autonomous, placement=dict(placement, moved_back_from=moved_back_from),
                  other_robots=other_robots_at_end(world, project) if rig else [])
    write_json(destination / "result.json", result)
    with (destination / "trace.csv").open("w", newline="") as handle:
        fields = list(dict.fromkeys(key for frame in recorder.trace for key in frame
                                    if key not in ("pieces", "others")))
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(recorder.trace)
    progress.finish("report", f"Ran all {len(rows)} steps." if broke_rule is None else
                    f"Ran {ran_steps} of {len(rows)} steps: step {broke_rule + 1} broke a rule.")
    result["stages"] = progress.stages
    write_json(destination / "result.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("command", choices=("prepare", "plan", "run"))
    parser.add_argument("--project", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--preset", choices=sorted(PRESETS))
    parser.add_argument("--tracking", choices=sorted(TRACKING))
    parser.add_argument("--traction", choices=sorted(TRACTION))
    for key, info in ROBOT_FRAME.items():
        parser.add_argument(f"--{key.replace('_', '-')}", type=float, default=info["default"],
                            help=f"{info['label']}, {info['unit']}, for the Override cascade robot's drivetrains")
    parser.add_argument("--progress", type=Path)
    parser.add_argument("--vexsim", type=Path, default=ROOT.parent / "vexsim")
    parser.add_argument("--cache", type=Path, required=True)
    args = parser.parse_args()
    if not (args.vexsim / "vexsim/sim.py").is_file():
        parser.error(f"--vexsim {args.vexsim} is not a vexsim checkout")
    if args.command == "prepare":
        if not args.preset or not args.tracking or not args.traction:
            parser.error("prepare needs --preset, --tracking and --traction")
        try:
            measured = {key: getattr(args, key) for key in MEASURED_ROBOT_KEYS}
            print(json.dumps(prepare(measured, args.vexsim, args.cache, args.progress)))
            return 0
        except Exception as error:
            print(f"Prepare failed: {error}", file=sys.stderr)
            return 2
    if not args.project:
        parser.error(f"{args.command} needs --project")
    if args.command == "plan":
        try:
            with contextlib.redirect_stdout(sys.stderr):
                answer = plan(strict_json(args.project.read_text()), args.vexsim, args.cache)
        except (ValueError, StageError) as error:
            answer = dict(error=str(error), step=getattr(error, "step", None))
        print(json.dumps(answer, allow_nan=False))
        return 0
    if not args.output:
        parser.error("run needs --output")
    try:
        result = execute(strict_json(args.project.read_text()), args.output, args.vexsim, args.cache)
    except Exception as error:
        print(f"Run failed: {error}", file=sys.stderr)
        return 2
    print(json.dumps(result["summary"]))
    return 0 if result["legal"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
