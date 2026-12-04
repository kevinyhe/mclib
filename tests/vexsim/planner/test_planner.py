"""Routine checks, the C++ export, and the engine end to end in vexsim.

The engine tests compile mclib once (1 to 2 minutes). Set
MCLIB_PLANNER_CACHE to a folder to keep that build between test runs, and
VEXSIM_PATH to the vexsim checkout (default: ../vexsim next to mclib).
"""
import concurrent.futures
import copy
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE))
from export_cpp import export, exported_helpers  # noqa: E402
from project import (ACTION_TIMES, CLAW_PRESETS, DEFAULT_PROJECT, FRAME_PRESETS, HEADING_SOURCES,  # noqa: E402
                     LIFT_PRESETS, LIMITS, OTHER_ROBOT_ROLES, PRELOADS, PRESETS, ROBOT_FRAME, STEP_TYPES, TRACKING,
                     TRACTION, ProjectError, carries_speed, config, default_project, frame_options, measurement_name,
                     robot_label, step_time_limit, strict_json, track_width_in, validate_project)

VEXSIM = Path(os.environ.get("VEXSIM_PATH", ROOT.parent / "vexsim")).resolve()


def example(name):
    raw = strict_json((HERE / "examples" / f"{name}.json").read_text())
    raw.pop("description")
    return raw


def turned(side_view, hinge, degrees):
    """Side-view points (forward, up) turned `degrees` about `hinge`, as
    vexsim turns a roller piece: positive takes what is behind it up."""
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    pivot_forward, pivot_up = hinge["forward_in"], hinge["up_in"]
    return [(pivot_forward + (forward - pivot_forward) * c + (up - pivot_up) * s,
             pivot_up - (forward - pivot_forward) * s + (up - pivot_up) * c) for forward, up in side_view]


def path_step(points, reverse=(), speeds=None):
    speeds = speeds or [None] * len(points)
    return dict(type="path", points=[dict(x=x, y=y) for x, y in points],
                sections=[dict(speed_percent=speed, reverse=i in reverse) for i, speed in enumerate(speeds)])


class ProjectTests(unittest.TestCase):
    def test_default_project_is_valid_and_config_is_plain_json(self):
        before = copy.deepcopy(DEFAULT_PROJECT)
        project = validate_project(DEFAULT_PROJECT)
        self.assertEqual(project["steps"][0]["type"], "path")
        self.assertEqual(DEFAULT_PROJECT, before)
        json.dumps(config(), allow_nan=False)

    def test_new_routines_use_override_and_old_files_the_open_floor(self):
        self.assertEqual(validate_project(default_project())["field"], "override")
        self.assertEqual(validate_project({})["field"], "open")
        with self.assertRaisesRegex(ValueError, "Field must be one of"):
            validate_project(dict(field="moon"))

    def test_old_files_get_no_preload_and_no_actions(self):
        project = validate_project({})
        self.assertEqual(project["preload"], "none")
        self.assertEqual(project["steps"][0]["actions"], [])
        self.assertEqual(validate_project(default_project())["preload"], "yellow")

    def test_the_mechanisms_need_the_override_field(self):
        drive_with_action = dict(type="drive", actions=[dict(when="start", mechanism="claw", preset="open")])

        def drive_with(**action):
            return dict(field="override", steps=[dict(type="drive", actions=[action])])

        cases = [
            (dict(field="open", steps=[dict(type="lift")]), "Step 1 .*only the Override robot"),
            (dict(field="open", steps=[dict(type="match_load")]), "Step 1 .*Match Loads are part of the Override"),
            (dict(field="open", steps=[drive_with_action]), "only the Override robot"),
            (dict(field="open", preload="yellow"), "A preload needs the Override field"),
            (dict(field="override", preload="green"), "Preload must be one of"),
            (dict(field="override", steps=[dict(type="lift", lift_preset="sky")]), "Lift position must be one of"),
            (dict(field="override", steps=[dict(type="lift", actions=drive_with_action["actions"])]),
             "actions go on drive steps"),
            (dict(field="override", steps=[dict(type="match_load", actions=drive_with_action["actions"])]),
             "actions go on drive steps"),
            (dict(field="override", steps=[dict(type="claw", chain=True), dict(type="drive")]),
             "drive is not moving during a claw step"),
            (dict(field="override", steps=[dict(type="match_load", chain=True), dict(type="drive")]),
             "drive is not moving during a Match Load"),
            (dict(field="override", steps=[dict(type="claw", timeout_ms=1000)]),
             r"Step 1 \(Open or close the claw\): this step always takes 170 ms, so it has no time limit"),
            (dict(field="override", steps=[dict(type="match_load", loader="blue_left")]), "Loader must be one of"),
            (drive_with(when="time", value=2.5, mechanism="lift", preset="top"), "time must be a whole number"),
            (drive_with(when="soon", mechanism="lift", preset="top"), "when must be one of: start, distance, time, end"),
            (drive_with(when="start", mechanism="claw", preset="half"), "the claw preset must be one of: open, closed"),
            (drive_with(when="start", mechanism="wrist", preset="top"), "mechanism must be one of: lift, claw"),
        ]
        for raw, message in cases:
            with self.subTest(message), self.assertRaisesRegex(ValueError, message):
                validate_project(raw)

    def test_a_file_made_for_the_old_arm_says_what_replaced_it(self):
        replaced = (r"the arm was the Flex robot's inclined lift, which the planner no longer has\. Use the lift "
                    r"instead \(\"lift\", with lift_preset one of: down, off_the_floor, over_neutral_goal, on_neutral_goal")
        for raw in (dict(field="override", steps=[dict(type="arm", arm_preset="down")]),
                    dict(field="override", steps=[dict(type="drive", actions=[dict(when="start", mechanism="arm",
                                                                                    preset="down")])])):
            with self.subTest(raw), self.assertRaisesRegex(ProjectError, replaced):
                validate_project(raw)

    def test_a_file_made_for_the_flange_claw_says_what_replaced_it(self):
        bars = r"no Toggle arm to move any more\. It turns a Toggle with the flap roller on its back"
        rim = r"the lift preset \"pin_in_cup\" held a Pin by its flange, and the claw now holds a Cup by its top rim"
        cases = [
            (dict(field="override", steps=[dict(type="toggle_arm", toggle_arm_preset="stowed")]), bars),
            (dict(field="override", steps=[dict(type="drive", actions=[dict(when="start", mechanism="toggle_arm",
                                                                             preset="stowed")])]), bars),
            (dict(field="override", steps=[dict(type="lift", lift_preset="pin_in_cup")]), rim),
            (dict(field="override", steps=[dict(type="drive", actions=[dict(when="start", mechanism="lift",
                                                                             preset="over_alliance_goal")])]),
             "the lift preset \"over_alliance_goal\" held a Pin"),
            (dict(field="override", preload="behind"),
             r"The preload \"behind\" was a Pin lying on the floor.*Set preload to \"yellow\" or \"red\""),
        ]
        for raw, message in cases:
            with self.subTest(message), self.assertRaisesRegex(ValueError, message):
                validate_project(raw)

    def test_an_end_action_has_no_value(self):
        step = validate_project(dict(field="override", steps=[dict(type="drive", actions=[
            dict(when="end", mechanism="claw", preset="open")])]))["steps"][0]
        self.assertEqual(step["actions"], [dict(when="end", value=0, mechanism="claw", preset="open")])

    def test_every_example_is_valid(self):
        for path in sorted((HERE / "examples").glob("*.json")):
            with self.subTest(path.name):
                validate_project(example(path.stem))

    def test_between_them_the_examples_use_every_step_type_and_every_choice(self):
        projects = [validate_project(example(path.stem)) for path in sorted((HERE / "examples").glob("*.json"))]
        steps = [step for project in projects for step in project["steps"]]
        actions = [action for step in steps for action in step["actions"]]
        sections = [section for step in steps for section in step.get("sections", [])]
        points = [point for step in steps for point in step.get("points", [])]
        defaults = validate_project(dict(steps=[dict(type="turn", heading=90)]))
        choices = {
            "step type": (STEP_TYPES, {step["type"] for step in steps}),
            "drivetrain": (PRESETS, {project["robot"]["preset"] for project in projects}),
            "odometry sensors": (TRACKING, {project["robot"]["tracking"] for project in projects}),
            "heading source": (HEADING_SOURCES, {project["robot"]["heading_source"] for project in projects}),
            "preload": (PRELOADS, {project["preload"] for project in projects}),
            "lift position": (LIFT_PRESETS, {step["lift_preset"] for step in steps if step["type"] == "lift"}
                              | {action["preset"] for action in actions if action["mechanism"] == "lift"}),
            "claw position": (CLAW_PRESETS, {step["claw_preset"] for step in steps if step["type"] == "claw"}
                              | {action["preset"] for action in actions if action["mechanism"] == "claw"}),
            "action time": (ACTION_TIMES, {action["when"] for action in actions}),
            "traction wheels": (TRACTION, {project["robot"]["traction"] for project in projects}
                                | {other["traction"] for project in projects for other in project["other_robots"]}),
            "other robot": (OTHER_ROBOT_ROLES, {other["role"] for project in projects for other in project["other_robots"]}),
        }
        for name, (every, used) in choices.items():
            with self.subTest(name):
                self.assertEqual(set(every) - used, set())
        self.assertEqual({project["field"] for project in projects}, {"override", "open"})
        options = {
            "a step that keeps moving into the next": any(step["chain"] for step in steps),
            "a min voltage": any(step.get("min_volts") is not None for step in steps),
            "a voltage cap": any(step["volts"] < 12 for step in steps),
            "a time limit": any(step["timeout_ms"] not in (None, 4000) for step in steps if step["type"] == "drive"),
            "a backward point": any(step.get("direction") == -1 for step in steps),
            "a reversed path section": any(section["reverse"] for section in sections),
            "a section speed limit": any(section["speed_percent"] is not None for section in sections),
            "a point with its own heading": any(point["heading"] is not None for point in points),
            "a curve handle": any(point["handle_in"] is not None or point["handle_out"] is not None for point in points),
            "a wall reset stall current": any(step.get("current_ma") not in (None, 1000) for step in steps),
            "conditions": any(project["conditions"] != defaults["conditions"] for project in projects),
            "gains": any(project["gains"] != defaults["gains"] for project in projects),
            "speed-up and slow-down limits": any(project["slew"] != defaults["slew"] for project in projects),
            "path settings": any(project["path_defaults"] != defaults["path_defaults"] for project in projects),
            "an other robot holding still": any(not other["path"] for project in projects
                                                for other in project["other_robots"]),
            "an other robot driving a path after a wait": any(other["path"] and other["start_ms"] > 0
                                                              for project in projects
                                                              for other in project["other_robots"]),
        }
        self.assertEqual([name for name, used in options.items() if not used], [])

    def test_traction_wheels_and_other_robots_are_checked(self):
        partner = dict(role="partner", x=60, y=0, heading=-90)
        override = dict(field="override")
        cases = [
            (dict(robot=dict(preset="four_motor_450", traction="middle")),
             "Robot: middle traction wheels need a 6-wheel drive; 4 motors, 450 RPM, 3.25 in wheels has 2 wheels a side"),
            (dict(robot=dict(traction="front")), "Robot traction must be one of: none, middle, all"),
            (dict(other_robots=[partner]), "Other robots need the Override field"),
            (dict(override, other_robots=[partner, partner]), "Other robots: each role once"),
            (dict(override, other_robots=[partner] * 4), "Other robots: up to 3"),
            (dict(override, other_robots=[dict(partner, role="referee")]), "Other robot 1: role must be one of"),
            (dict(override, other_robots=[dict(role="partner", x=60, y=0)]), "Other robot 1 needs heading"),
            (dict(override, other_robots=[dict(partner, speed=3)]), "Other robot 1 has fields the planner does not know: speed"),
            (dict(override, other_robots=[dict(partner, length_in=30)]), "Partner robot: Length must be between 6 and 24 in"),
            (dict(override, other_robots=[dict(partner, drive="override_cascade")]), "Partner robot: drivetrain must be one of"),
            (dict(override, other_robots=[dict(partner, drive="speed_base", traction="middle")]),
             "Partner robot: middle traction wheels need a 6-wheel drive"),
            (dict(override, other_robots=[dict(partner, start_ms=10.5)]), "Partner robot: Starts driving at must be a whole number"),
            (dict(override, other_robots=[dict(partner, path=[dict(x=0)])]), "Partner robot, path point 1: needs X and Y"),
            (dict(override, other_robots=[dict(partner, path=[dict(x=0, y=0)] * (LIMITS["max_points"] + 1))]),
             "Partner robot: a path holds up to"),
        ]
        for raw, message in cases:
            with self.subTest(message), self.assertRaisesRegex(ValueError, re.escape(message)):
                validate_project(raw)
        robot = validate_project(dict(override, other_robots=[partner]))["other_robots"][0]
        self.assertEqual(robot, dict(partner, drive="four_motor_450", traction="none", path=[], length_in=18, width_in=18,
                                     height_in=18, mass_lb=15, volts=6, start_ms=0))

    def test_the_robots_frame_weight_and_claw_end_are_checked(self):
        def cascade(**robot):
            return dict(field="override", robot=dict(preset="override_cascade_55w", **robot))

        cases = [
            (cascade(length_in=11.75), "Robot: Frame length must be between 12 and 18 in, not 11.75"),
            (cascade(width_in=18.25), "Robot: Frame width must be between 11 and 18 in, not 18.25"),
            (cascade(mass_lb=10), "Robot: Weight must be between 11 and 20 lb, not 10"),
            (cascade(mass_lb="heavy"), "Robot: Weight must be a number"),
            (cascade(claw_end="side"), "Robot claw end must be one of: front, back"),
            (cascade(wheel_in=2.75), "Robot has fields the planner does not know: wheel_in"),
            (dict(field="override", robot=dict(preset="six_motor_55w", width_in=14, mass_lb=16)),
             "Robot: only the Override cascade robot takes another frame width or weight. Choose one of its "
             "drivetrains (override_cascade, override_cascade_55w), or leave length_in, width_in, mass_lb out"),
            (dict(robot=dict(claw_end="back")),
             "The claw on the back needs the Override field: only the Override robot has a claw"),
        ]
        for raw, message in cases:
            with self.subTest(message), self.assertRaisesRegex(ValueError, re.escape(message)):
                validate_project(raw)
        for corner in (dict(length_in=12, width_in=11, mass_lb=11), dict(length_in=18, width_in=18, mass_lb=20)):
            self.assertEqual({key: validate_project(cascade(**corner))["robot"][key] for key in corner}, corner)
        self.assertEqual(validate_project(dict(field="override", robot=dict(preset="six_motor_55w", claw_end="back")))
                         ["robot"]["claw_end"], "back")

    def test_a_file_from_before_the_robot_had_a_frame_gets_the_owners_frame_and_the_claw_on_the_front(self):
        robot = validate_project(dict(field="override", robot=dict(preset="override_cascade")))["robot"]
        self.assertEqual({key: robot[key] for key in ("length_in", "width_in", "mass_lb", "claw_end")},
                         dict(length_in=15, width_in=12.5, mass_lb=14, claw_end="front"))

    def test_the_robot_is_named_with_what_was_changed_on_it(self):
        def label(**robot):
            return robot_label(validate_project(dict(field="override", robot=robot))["robot"])

        self.assertEqual(label(preset="override_cascade"),
                         "Override cascade robot: 4 motors, 450 RPM, 2.75 in wheels, 14 lb")
        self.assertEqual(label(preset="override_cascade_55w", length_in=16, width_in=13.5, mass_lb=15.25,
                               claw_end="back"),
                         "Override cascade robot, 55 W: four 11 W and two 5.5 W, 450 RPM, 2.75 in wheels, 15.25 lb, "
                         "16 x 13.5 in frame, claw on the back")
        self.assertEqual(label(preset="six_motor_450"), PRESETS["six_motor_450"]["label"])

    def test_the_track_width_follows_the_cascade_robots_frame(self):
        def track(**robot):
            return track_width_in(validate_project(dict(field="override", robot=robot))["robot"])

        self.assertEqual(track(preset="override_cascade"), PRESETS["override_cascade"]["track_width_in"])
        self.assertEqual(track(preset="override_cascade_55w", width_in=14), 13)
        self.assertEqual(track(preset="six_motor_450"), PRESETS["six_motor_450"]["track_width_in"])

    def test_a_robot_is_measured_again_only_for_what_changes_its_drive(self):
        def name(**robot):
            return measurement_name(validate_project(dict(field="override", robot=robot))["robot"])

        self.assertEqual(name(preset="six_motor_450", tracking="two"), "six_motor_450-none-two")
        self.assertEqual(name(preset="override_cascade", tracking="horizontal"),
                         "override_cascade-none-horizontal-15-12.5-14")
        resized = dict(preset="override_cascade_55w", tracking="drive", length_in=16, width_in=13.5, mass_lb=15.25)
        self.assertEqual(name(**resized), "override_cascade_55w-none-drive-16-13.5-15.25")
        self.assertEqual(name(**resized, claw_end="back", heading_source="encoders"), name(**resized))

    def test_errors_name_the_step_and_the_field(self):
        cases = [
            (dict(type="turn", heading=90, speed=3), "Step 1 (Turn to heading) has fields the planner does not know: speed"),
            (dict(type="turn", heading=True), "Step 1 (Turn to heading): Heading must be a number"),
            (dict(type="drive", distance=900), "Step 1 (Drive straight): Distance must be between -500 and 500 in, not 900"),
            (dict(type="arc", heading=90, radius=0.5), "Step 1 (Arc): Radius must be at least 1 in either way, not 0.5"),
            (dict(type="boomerang", x=0, y=0, heading=0, lead=1), "Step 1 (Drive to a pose): Lead must be between 0 and 0.99, not 1"),
            (dict(type="pose", x=24, y=24, heading=90, lead=0),
             "Step 1 (Drive to a pose on a curve): Lead must be more than 0, or the curve has no straight ends to "
             "leave and arrive along"),
            (path_step([(0, 0)], speeds=[3]), "Step 1 (Path), section 1: Speed limit must be between 5 and 100 %, not 3"),
            (dict(type="path", points=[dict(x=0, y=0)], sections=[]), "Step 1 (Path): needs one section per point (1), found 0"),
        ]
        for step, message in cases:
            with self.subTest(message):
                with self.assertRaises(ProjectError) as caught:
                    validate_project(dict(steps=[step]))
                self.assertEqual(str(caught.exception), message)
                self.assertEqual(caught.exception.step, 0)

    def test_a_wait_takes_exactly_its_time(self):
        step = validate_project(dict(steps=[dict(type="wait", wait_ms=15000)]))["steps"][0]
        self.assertEqual((step["wait_ms"], step["timeout_ms"]), (15000, 15000))
        cases = [
            (dict(type="wait", wait_ms=1500.5), "Step 1 (Wait): Wait must be a whole number"),
            (dict(type="wait", wait_ms=5), "Step 1 (Wait): Wait must be between 10 and 120000 ms, not 5"),
            (dict(type="wait", wait_ms=2000, timeout_ms=4000),
             "Step 1 (Wait): a wait always takes its 2000 ms, so it has no time limit of its own. Remove timeout_ms"),
        ]
        for step, message in cases:
            with self.subTest(message), self.assertRaises(ProjectError) as caught:
                validate_project(dict(steps=[step]))
            self.assertEqual(str(caught.exception), message)

    def test_wall_reset_must_be_last(self):
        with self.assertRaises(ProjectError) as caught:
            validate_project(dict(steps=[dict(type="wall_reset", x=0, y=63, heading=0), dict(type="turn", heading=0)]))
        self.assertIn("a wall reset must be the last step", str(caught.exception))

    def test_keep_moving_is_refused_where_mclib_cannot_chain(self):
        cases = [
            ([dict(type="turn", heading=90, chain=True)],
             "Step 1 (Turn to heading): cannot keep moving into the next step. The last step has to stop: "
             "there is no next step to keep moving into."),
            ([dict(type="turn_to_point", x=0, y=24, chain=True), dict(type="turn", heading=0)],
             "Step 1 (Turn to face a point): cannot keep moving into the next step. turnToPoint() has no exit "
             "option in mclib, so it always stops."),
            ([dict(type="drive", distance=12, chain="yes"), dict(type="turn", heading=0)],
             "Step 1 (Drive straight): Keep moving into the next step must be true or false"),
        ]
        for steps, message in cases:
            with self.subTest(message):
                with self.assertRaises(ProjectError) as caught:
                    validate_project(dict(steps=steps))
                self.assertEqual(str(caught.exception), message)
        project = validate_project(dict(steps=[dict(type="drive", distance=12, chain=True), dict(type="turn", heading=0)]))
        self.assertEqual([step["chain"] for step in project["steps"]], [True, False])

    def test_speed_carries_only_between_chained_paths_in_the_same_direction(self):
        def project(*steps):
            return validate_project(dict(steps=list(steps)))
        chained = dict(path_step([(0, 0)]), chain=True)
        self.assertTrue(carries_speed(project(chained, path_step([(0, 24)])), 0))
        self.assertFalse(carries_speed(project(chained, path_step([(0, -24)], reverse=[0])), 0))
        self.assertFalse(carries_speed(project(chained, dict(type="turn", heading=0)), 0))
        self.assertFalse(carries_speed(project(path_step([(0, 0)]), path_step([(0, 24)])), 0))

    def test_files_with_repeated_keys_or_nan_are_refused(self):
        with self.assertRaisesRegex(ValueError, "repeats the key \"name\""):
            strict_json('{"name": "a", "name": "b"}')
        with self.assertRaisesRegex(ValueError, "NaN, which is not a number"):
            strict_json('{"x": NaN}')
        with self.assertRaisesRegex(ValueError, "not a path planner project"):
            validate_project(dict(format="something-else"))

    def test_min_voltage_is_automatic_unless_set_and_never_above_the_max(self):
        project = validate_project(dict(steps=[dict(type="drive", distance=12), dict(type="turn", heading=90, min_volts=2)]))
        self.assertEqual([step["min_volts"] for step in project["steps"]], [None, 2])
        with self.assertRaisesRegex(ValueError, r"Step 1 \(Drive straight\): Min voltage \(7 V\) must not be more than "
                                                r"Max voltage \(6 V\)"):
            validate_project(dict(steps=[dict(type="drive", distance=12, volts=6, min_volts=7)]))
        with self.assertRaisesRegex(ValueError, "fields the planner does not know: min_volts"):
            validate_project(dict(field="override", steps=[dict(type="lift", lift_preset="top", min_volts=2)]))

    def test_automatic_path_time_limit_is_planned_time_plus_settle(self):
        step = validate_project(dict(steps=[path_step([(0, 0)])]))["steps"][0]
        self.assertIsNone(step["timeout_ms"])
        self.assertEqual(step_time_limit(step, dict(duration_s=2.345)), 6400)
        step["timeout_ms"] = 3000
        self.assertEqual(step_time_limit(step, dict(duration_s=2.345)), 3000)

    def test_automatic_time_limit_of_a_path_that_keeps_moving_has_no_settle(self):
        steps = [dict(path_step([(0, 0)]), chain=True), dict(type="turn", heading=0)]
        step = validate_project(dict(steps=steps))["steps"][0]
        self.assertEqual(step_time_limit(step, dict(duration_s=2.345)), 2900)


class ExportTests(unittest.TestCase):
    SETTINGS = dict(feedforward=dict(ks=.58, kv=.131, top_ips=87, track_in=14.1), ramsete_b=50, ramsete_zeta=.7,
                    accel_ips2=60, cornering_ips2=60, track_width_in=14.1, top_speed_ips=87)

    def every_step(self):
        raw = example("mixed_steps")
        raw["steps"][3:3] = [dict(type="reverse_arc", heading=0, radius=18),
                             dict(type="turn_to_point", x=10, y=10, direction=1),
                             dict(type="point", x=0, y=0, direction=-1),
                             dict(type="swing", heading=45, direction=-1),
                             dict(type="arc", heading=90, radius=-18)]
        return validate_project(raw)

    PLAN = dict(duration_s=2.44, length_in=80.0, top_speed_ips=60.0, requested_start_ips=0.0, requested_end_ips=0.0)
    DRIVE, CASCADE = "include/planner/robot_drive.hpp", "include/planner/robot_cascade.hpp"
    PATH_HELPERS, CASCADE_HELPERS = "include/planner/path_helpers.hpp", "include/planner/cascade_helpers.hpp"

    def code(self, exported):
        return {file["path"]: file["code"] for file in exported["files"]}

    def routine(self, exported):
        return exported["files"][0]["code"]

    def compile(self, *exports):
        """Builds a robot project that holds every export, with a main.cpp
        that puts each routine in the selector, and compiles all of it."""
        with tempfile.TemporaryDirectory() as folder:
            for exported in exports:
                for file in exported["files"]:
                    target = Path(folder) / file["path"]
                    if file["owner"] == "you" and target.exists():
                        continue
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_text(file["code"])
            hookups = [line for exported in exports for line in exported["hookup"].splitlines()
                       if line and not line.startswith("//")]
            declarations = [line for line in hookups if line.startswith("void ")]
            registrations = [line for line in hookups if line.startswith("selector.add(")]
            self.assertEqual((len(declarations), len(registrations)), (len(exports), len(exports)), hookups)
            (Path(folder) / "src/main.cpp").write_text("\n".join([
                '#include "mclib/mclib.hpp"', "mclib::auton::AutonSelector selector;", *declarations,
                "void initialize() {", *registrations, "}", ""]))
            for source in sorted(Path(folder, "src").rglob("*.cpp")):
                done = subprocess.run(["g++", "-std=gnu++20", "-fsyntax-only", "-Wall", "-Wextra", "-DMCLIB_HOST_BUILD",
                                       "-Wno-deprecated-declarations", f"-I{folder}/include", "-Iinclude", str(source)],
                                      cwd=ROOT, capture_output=True, text=True)
                self.assertEqual(done.returncode, 0, done.stderr[-3000:])
                self.assertEqual([line for line in done.stderr.splitlines() if line.startswith(f"{folder}/")], [])

    def test_export_compiles_and_carries_the_simulated_helpers(self):
        project = self.every_step()
        plans = [self.PLAN if step["type"] == "path" else None for step in project["steps"]]
        exported = export(project, self.SETTINGS, plans)
        code = self.code(exported)
        self.assertEqual(list(code), ["src/autons/path_turn_boomerang_and_wall_reset.cpp", self.DRIVE, self.PATH_HELPERS])
        self.assertEqual((exported["function"], exported["drive_numbers"]), ("runPathTurnBoomerangAndWallReset", "measured"))
        self.assertIn(exported_helpers(), code[self.PATH_HELPERS])
        for call in ("void runPathTurnBoomerangAndWallReset() {", '#include "planner/path_helpers.hpp"',
                     '#include "planner/robot_drive.hpp"', "path_planner::planSections",
                     "path_planner::followSections", "turnToAngle(180_deg",
                     "driveTo(-24_in", "curveCircleReverse(0_deg, 18_in", "turnToPoint(10_in, 10_in, 1",
                     "moveToPoint(0_in, 0_in, -1", "swing(45_deg, -1", "curveCircle(90_deg, -18_in",
                     "boomerang(24_in, 24_in, 1, 90_deg, 0.5", "wallReset(24_in, 63_in, 0_deg",
                     "mclib::control::RamseteConfig follow = planner_robot::followConfig();",
                     "follow.gains.b = 50;", "6500_ms"):
            self.assertIn(call, self.routine(exported))
        for text in ("follow.feedforward.kS = 0.58_V;", "follow.feedforward.kV = 0.131_V / mclib::units::inps;",
                     "follow.track_width = 14.1_in;", "were measured on the simulated robot"):
            self.assertIn(text, code[self.DRIVE])
        self.assertNotIn("autonomous()", "".join(code.values()))
        self.compile(exported)

    def test_a_curve_to_a_pose_exports_as_move_to_pose_with_the_paths_follower_and_limits(self):
        project = validate_project(dict(steps=[
            dict(type="pose", x=24, y=24, heading=90, lead=.4),
            dict(type="pose", x=0, y=0, heading=0, direction=-1, lead=.4, chain=True),
            dict(type="turn", heading=90)]))
        exported = export(project, self.SETTINGS, [None] * 3)
        code = self.code(exported)
        self.assertEqual(list(code), ["src/autons/new_routine.cpp", self.DRIVE, self.PATH_HELPERS])
        self.assertEqual(exported["drive_numbers"], "measured")
        for call in ("mclib::control::RamseteConfig follow = planner_robot::followConfig();",
                     "const path_planner::Limits limits{60, 60, follow.track_width.in()};",
                     "moveToPose(24_in, 24_in, 1, 90_deg, 0.4, follow, path_planner::poseLimits(60.9, limits), "
                     "4000_ms, true, 12_V);",
                     "moveToPose(0_in, 0_in, -1, 0_deg, 0.4, follow, path_planner::poseLimits(60.9, limits), "
                     "4000_ms, false, 12_V);"):
            self.assertIn(call, self.routine(exported))
        self.assertIn("inline mclib::path::TrajectoryConstraints poseLimits(", code[self.PATH_HELPERS])
        self.compile(exported)

    def test_each_routine_is_a_function_named_for_it_in_a_file_named_for_it(self):
        for name, function, path in (("Left side", "runLeftSide", "src/autons/left_side.cpp"),
                                     ("5-pin AWP (red)", "run5PinAwpRed", "src/autons/5_pin_awp_red.cpp"),
                                     ("skills", "runSkills", "src/autons/skills.cpp"),
                                     ("!!!", "runRoutine", "src/autons/routine.cpp")):
            with self.subTest(name):
                exported = export(validate_project(dict(name=name, steps=[dict(type="drive", distance=12)])))
                self.assertEqual((exported["function"], [file["path"] for file in exported["files"]]),
                                 (function, [path]))
                self.assertIsNone(exported["drive_numbers"])
                self.assertIn(f"void {function}() {{", self.routine(exported))
                self.assertIn(f"\nvoid {function}();\n", exported["hookup"])
                self.assertIn(f'\nselector.add("{name}", {function});\n', exported["hookup"])

    def test_only_the_robots_own_files_are_the_users_to_edit(self):
        project = validate_project(dict(field="override", steps=[path_step([(0, -24)]), dict(type="lift")]))
        exported = export(project)
        self.assertEqual({file["path"]: file["owner"] for file in exported["files"]},
                         {"src/autons/new_routine.cpp": "planner", self.DRIVE: "you", self.CASCADE: "you",
                          self.PATH_HELPERS: "planner", self.CASCADE_HELPERS: "planner"})
        for file in exported["files"]:
            says_replaced = "The planner replaces this file on every export." in file["code"]
            self.assertEqual(says_replaced, file["owner"] == "planner", file["path"])

    def test_the_header_names_the_traction_wheels_and_the_other_robots(self):
        traction = self.routine(export(validate_project(example("traction_wheels"))))
        self.assertIn("; drive motor encoders only; traction wheels: the middle wheel each side (6-wheel drives).\n",
                      traction)
        others = self.routine(export(validate_project(example("override_other_robots"))))
        self.assertIn("// Simulated with the partner robot driving a 1-point path, the opponent 1 robot holding still, "
                      "the opponent 2 robot holding still. Real ones will be placed and driven differently.\n", others)

    def test_a_name_or_note_cannot_break_out_of_its_comment_or_string(self):
        project = validate_project(dict(name='He said "go" \\', steps=[
            dict(type="drive", distance=5, note="ends in a backslash \\"), dict(type="turn", heading=90)]))
        project["steps"][1]["note"] = "two\nlines"
        exported = export(project)
        for text in ('selector.add("He said \\"go\\" \\\\", runHeSaidGo);',
                     "  // 1. Drive straight: ends in a backslash\n  driveTo(5_in",
                     "  // 2. Turn to heading: two lines\n  turnToAngle(90_deg"):
            self.assertIn(text, self.routine(exported))
        self.compile(exported)

    def test_export_of_chained_steps_passes_exit_false_and_the_join_speeds(self):
        project = validate_project(dict(steps=[
            dict(type="drive", distance=12, chain=True),
            dict(path_step([(0, 36)]), chain=True),
            path_step([(24, 60)]),
            dict(type="turn", heading=0)]))
        plans = [None,
                 dict(duration_s=1.5, length_in=24.0, top_speed_ips=50.0, requested_start_ips=0.0,
                      requested_end_ips=41.25),
                 dict(duration_s=1.2, length_in=34.0, top_speed_ips=50.0, requested_start_ips=38.5,
                      requested_end_ips=0.0),
                 None]
        exported = export(project, self.SETTINGS, plans)
        code = self.routine(exported)
        self.assertIn("driveTo(12_in, 4000_ms, false, 12_V)", code)
        self.assertIn("}, limits, 0, 41.25);", code)
        self.assertIn("}, limits, 38.5, 0);", code)
        self.assertEqual(code.count(", 12_V, false)"), 1)
        self.assertEqual(code.count(", 12_V, true)"), 1)
        self.assertEqual(code.count("Keeps moving into the next step"), 2)
        self.compile(exported)

    def test_export_passes_a_set_min_voltage_and_leaves_automatic_to_mclib(self):
        project = validate_project(dict(steps=[
            dict(type="drive", distance=12), dict(type="drive", distance=6, min_volts=2.5),
            dict(type="point", x=10, y=10, min_volts=3), dict(type="turn_to_point", x=0, y=40, min_volts=4),
            dict(type="boomerang", x=-10, y=20, heading=0, min_volts=1),
            dict(type="swing", heading=45, chain=True, min_volts=2), dict(type="turn", heading=0)]))
        exported = export(project)
        for text in ("driveTo(12_in, 4000_ms, true, 12_V);", "driveTo(6_in, 4000_ms, true, 12_V, 2.5_V);",
                     "moveToPoint(10_in, 10_in, 1, 4000_ms, true, 12_V, true, 3_V);",
                     "turnToPoint(0_in, 40_in, 1, 4000_ms, 4_V);",
                     "boomerang(-10_in, 20_in, 1, 0_deg, 0.5, 4000_ms, true, 12_V, true, 1_V);",
                     "swing(45_deg, 1, 4000_ms, false, 12_V, 2_V);", "turnToAngle(0_deg, 4000_ms, true, 12_V);"):
            self.assertIn(text, self.routine(exported))
        self.compile(exported)

    def test_export_of_the_lift_claw_match_load_and_actions_compiles(self):
        project = validate_project(dict(field="override", preload="yellow", steps=[
            dict(type="drive", distance=12, actions=[dict(when="start", mechanism="lift", preset="over_neutral_goal"),
                                                     dict(when="distance", value=8, mechanism="claw", preset="open")]),
            dict(path_step([(0, -24)]), actions=[dict(when="time", value=250, mechanism="lift", preset="down"),
                                                 dict(when="end", mechanism="claw", preset="closed")]),
            dict(type="lift", lift_preset="on_stack_on_neutral_goal"),
            dict(type="claw", claw_preset="closed"),
            dict(type="wait", wait_ms=15000),
            dict(type="match_load", loader="red_right", match_load_pin="yellow"),
            dict(type="wall_reset", x=0, y=-63, heading=180,
                 actions=[dict(when="start", mechanism="lift", preset="top")])]))
        exported = export(project)
        code = self.code(exported)
        routine = self.routine(exported)
        self.assertIn(exported_helpers("cascade_helpers.hpp"), code[self.CASCADE_HELPERS])
        for text in ("static pros::Task cascade_task",
                     "[](double volts) { roller_motor.setVoltage(volts); },\n"
                     "                                cascade::ClawPreset::Closed);",
                     "mclib::device::MotorGroup lift_motors({7, -8, 9}, mclib::device::Gearset::Green);",
                     "mclib::device::Pneumatic claw_piston('A');",
                     "[](bool closed) { claw_piston.set_value(closed); }",
                     "mclib::device::MotorGroup roller_motor({10}, mclib::device::Gearset::Green);",
                     "[] { return roller_motor.getAveragePositionDeg(); }"):
            self.assertIn(text, code[self.CASCADE])
        for text in ("Preload: Red/yellow Pin held in the closed claw by its flange, yellow half up",
                     "cascade::Rig& cascade_rig = planner_robot::cascade_rig;",
                     "planner_robot::startCascadeTask();",
                     "if (!cascade_rig.clawClosed()) cascade_rig.setClaw(cascade::ClawPreset::Closed);",
                     "cascade_rig.moveLift(cascade::LiftPreset::OnStackOnNeutralGoal, 1500)",
                     "cascade_rig.setClaw(cascade::ClawPreset::Closed);",
                     "// The Drive Team stands a Cup under the red right Loader with a yellow/yellow Pin in it. The robot "
                     "does nothing.",
                     "{cascade::Action::When::AfterDistance, 8, cascade::Mechanism::Claw, "
                     "static_cast<int>(cascade::ClawPreset::Open)}",
                     "{cascade::Action::When::AfterTime, 250, cascade::Mechanism::Lift, "
                     "static_cast<int>(cascade::LiftPreset::Down)}",
                     "{cascade::Action::When::End, 0, cascade::Mechanism::Claw, "
                     "static_cast<int>(cascade::ClawPreset::Closed)}",
                     "  pros::delay(15000);\n",
                     "    wallReset(0_in, -63_in, 180_deg, 3_V, 4000_ms, 1000 * mclib::units::milliampere);\n",
                     "Claw to Open: jaws 4.4 in apart after driving 8 in from the step start."):
            self.assertIn(text, routine)
        for gone in ("claw_motor", "toggle_arm", "ToggleArm", "Reached) return;", "TimedOut) return;", "if (!wallReset(",
                     "lift_motors", "pros::Task"):
            self.assertNotIn(gone, routine)
        self.assertEqual(routine.count("cascade_rig.finishActions();"), 3)
        self.compile(exported)

    def test_a_claw_on_the_back_exports_the_roller_on_the_front_and_names_the_robot(self):
        back = validate_project(example("override_55w_claw_on_back"))
        front = validate_project(dict(example("override_55w_claw_on_back"), robot=dict(back["robot"], claw_end="front")))
        robot = ("Override cascade robot, 55 W: four 11 W and two 5.5 W, 450 RPM, 2.75 in wheels, 15 lb, "
                 "16 x 13.5 in frame")
        exported = export(back, self.SETTINGS)
        self.assertIn("  cascade_rig.spinRoller(*drive, 470, 12, 2, 2000, cascade::RollerEnd::Front);\n",
                      self.routine(exported))
        self.assertIn(f"// Simulated on: {robot}, claw on the back; one sideways tracking wheel, drive encoders "
                      "forward.\n", self.routine(exported))
        self.assertIn("// when the program starts.\n// The claw is on the back of the robot and the roller on its "
                      "front: the drive's\n// forward is toward the roller.\n", self.code(exported)[self.CASCADE])
        self.compile(exported)
        with_a_path = validate_project(dict(back, steps=[*back["steps"], path_step([(0, -40)], reverse=(0,))]))
        self.assertIn(f"// {robot}, claw on the back.\n", self.code(export(with_a_path, self.SETTINGS))[self.DRIVE])
        exported = export(front, self.SETTINGS)
        self.assertIn("  cascade_rig.spinRoller(*drive, 470, 12, 2, 2000);\n", self.routine(exported))
        self.assertIn(f"// Simulated on: {robot}; one sideways", self.routine(exported))
        self.assertNotIn("The claw is on the back", self.code(exported)[self.CASCADE])
        self.compile(exported)

    def test_the_exported_lift_presets_are_the_planner_heights(self):
        from mechanisms import LIFT_HEIGHTS_IN
        helpers = exported_helpers("cascade_helpers.hpp")
        table = dict(re.findall(r"\{LiftPreset::(\w+), ([\w.]+)\}", helpers))
        lowest = re.search(r"kLowestClawIn = ([\d.]+);", helpers).group(1)
        exported = {name: float(lowest if value == "kLowestClawIn" else value) for name, value in table.items()}
        self.assertEqual(exported, {"".join(word.capitalize() for word in name.split("_")): height
                                    for name, height in LIFT_HEIGHTS_IN.items()})

    def test_every_example_compiles_side_by_side_in_one_robot_project(self):
        names = sorted(path.stem for path in (HERE / "examples").glob("*.json"))
        exports = [export(validate_project(example(name))) for name in names]
        self.assertEqual(len({exported["function"] for exported in exports}), len(names))
        self.assertEqual(len({exported["files"][0]["path"] for exported in exports}), len(names))
        starts_open = [exported for exported in exports if "ClawPreset::Open);" in self.code(exported).get(self.CASCADE, "")]
        starts_closed = [exported for exported in exports
                         if "ClawPreset::Closed);" in self.code(exported).get(self.CASCADE, "")]
        self.assertTrue(starts_open and starts_closed)
        self.compile(*exports)

    def test_a_routine_sets_the_claw_it_was_simulated_with_whatever_the_robots_file_says(self):
        steps = [dict(type="lift", lift_preset="top")]
        held = self.routine(export(validate_project(dict(field="override", preload="yellow", steps=steps))))
        empty = self.routine(export(validate_project(dict(field="override", preload="none", steps=steps))))
        self.assertIn("if (!cascade_rig.clawClosed()) cascade_rig.setClaw(cascade::ClawPreset::Closed);", held)
        self.assertIn("if (cascade_rig.clawClosed()) cascade_rig.setClaw(cascade::ClawPreset::Open);", empty)

    def test_export_without_a_plan_marks_the_placeholders(self):
        exported = export(validate_project(example("s_curve")))
        self.assertEqual(exported["drive_numbers"], "placeholders")
        self.assertIn("kS, kV and the track width are placeholders.", self.code(exported)[self.DRIVE])
        self.compile(exported)

    def test_the_routine_file_ends_with_the_settings_line_import_cpp_reads(self):
        project = self.every_step()
        planned = dict(self.PLAN, states=[[0.0] * 9] * 400, sections=[dict(index=0)])
        plans = [planned if step["type"] == "path" else None for step in project["steps"]]
        lines = self.routine(export(project, self.SETTINGS, plans)).split("\n")
        self.assertEqual(lines[-8:-2], [
            "}", "",
            "// The line below is for Import C++ in the mclib path planner. Import C++ reads",
            "// the steps from the code above. From this line it reads what the code does not",
            "// say: the simulated robot, the field, the conditions and which values are",
            "// automatic. Do not edit it by hand."])
        mark = "// mclib-path-planner: "
        held = dict(top_speed_ips=87, project=project,
                    plans=[self.PLAN if step["type"] == "path" else None for step in project["steps"]])
        self.assertEqual(lines[-2:], [mark + json.dumps(held, separators=(",", ":")), ""])
        self.assertEqual(sum(mark in line for line in lines), 1)
        code = self.code(export(project, self.SETTINGS, plans))
        self.assertEqual([path for path, text in code.items() if mark in text],
                         ["src/autons/path_turn_boomerang_and_wall_reset.cpp"])
        unplanned = self.routine(export(project)).split("\n")
        self.assertEqual(strict_json(unplanned[-2][len(mark):]), dict(top_speed_ips=60, project=project, plans=None))


@unittest.skipUnless((VEXSIM / "vexsim/sim.py").is_file(), f"no vexsim checkout at {VEXSIM}")
class FieldDrawingTests(unittest.TestCase):
    def test_override_3d_field_has_the_manual_sizes(self):
        from fields import drawings
        drawing = drawings(VEXSIM)["override"]
        solid = drawing["solid"]
        self.assertEqual((solid["wall_height_in"], solid["wall_thickness_in"]), (11.54, 2.0))
        self.assertEqual({goal["name"]: goal["height_in"] for goal in drawing["goals"]}["center"], 8.77)
        self.assertEqual(sorted({goal["height_in"] for goal in drawing["goals"]}), [3.25, 5.77, 8.77])
        left = next(toggle for toggle in solid["toggles"] if toggle["quadrant"] == "left")
        self.assertEqual((left["axle"], left["inward"], left["faces"]), ([0.0, -71.451], [-0.0, 1.0], ["yellow", "red", "blue"]))
        self.assertEqual(left["axle_height_in"], 13.202)
        kinds = [piece["kind"] for piece in drawing["pieces"]]
        self.assertEqual((kinds.count("pin"), kinds.count("cup")), (37, 36))

    def test_the_3d_views_cad_goals_and_pieces_are_as_tall_as_vexsims(self):
        import numpy as np
        from fields import drawings
        drawing = drawings(VEXSIM)["override"]
        parts = drawing["solid"]["cad"]
        layout = json.loads((VEXSIM / "cad/override/view.json").read_text())
        blob = (VEXSIM / "cad/override/view.bin").read_bytes()

        def part_points(number):
            mesh = layout["meshes"][number]
            return np.frombuffer(blob, np.float32, mesh["vertices"] * 3, mesh["vertex_offset"]).reshape(-1, 3)

        def goal_at(x, y):
            return min(drawing["goals"], key=lambda goal: np.hypot(goal["center"][0] + y, goal["center"][1] - x))["name"]

        tops = {}
        for number in parts["goal_parts"]:
            for instance in layout["instances"][number]:
                points = part_points(number) @ np.array(layout["cad_axes"]).T @ np.array(instance["rotation"]).T
                name = goal_at(*instance["position_in"][:2])
                tops[name] = max(tops.get(name, 0.0), float(points[:, 2].max() + instance["position_in"][2]))
        for goal in drawing["goals"]:
            self.assertAlmostEqual(tops[goal["name"]], goal["height_in"], delta=0.01, msg=goal["name"])
        size = drawing["piece_size"]
        for kind, length in (("pin", size["pin_length_in"]), ("cup", size["cup_length_in"])):
            low, high = (part_points(parts[f"{kind}_half"]) @ np.array(half["rotation"]).T + half["offset_in"]
                         for half in parts["halves"][kind])
            self.assertAlmostEqual(float(low[:, 2].min()), -length / 2.0, delta=0.01, msg=kind)
            self.assertAlmostEqual(float(high[:, 2].max()), length / 2.0, delta=0.01, msg=kind)
            self.assertLess(float(high[:, 2].min()), 0.0, msg=kind)

    def test_the_3d_robot_is_vexsims_cascade_robot(self):
        from fields import drawings
        sys.path.insert(0, str(VEXSIM))
        robot = drawings(VEXSIM)["override"]["robot"]
        self.assertEqual((robot["claw"]["lowest_in"], robot["claw"]["highest_in"]), (6.62, 46.72))
        self.assertEqual((robot["claw"]["open_gap_in"], robot["claw"]["closed_gap_in"]), (4.4, 3.1))
        names = [part["name"] for part in robot["parts"]]
        self.assertEqual({name: names.count(name) for name in set(names)},
                         {"drivetrain": 11, "lift": 10, "carriage": 1, "claw": 13, "roller post": 2,
                          "roller axle": 1, "roller": 2, "roller flap": 4})
        frame = robot["frame"]
        frame_back = min(point[0] for point in frame["outline"])
        turning = [part for part in robot["parts"] if part["hinges"]]
        self.assertEqual({part["name"] for part in turning}, {"roller axle", "roller", "roller flap"})
        self.assertEqual({(hinge["name"], hinge["forward_in"] - frame_back, hinge["up_in"])
                          for part in turning for hinge in part["hinges"][:1]}, {("roller", 1.75, 13.5)})
        flaps = [part for part in turning if part["name"] == "roller flap"]
        self.assertEqual({hinge["forward_in"] - part["back"] for part in flaps for hinge in part["hinges"][:1]
                          if part["back"] < hinge["forward_in"]}, {2.5})
        drivetrain = [part for part in robot["parts"] if part["name"] == "drivetrain"]
        for axis, low, high in ((0, "back", "front"), (1, "right", "left")):
            self.assertEqual(min(point[axis] for point in frame["outline"]), min(part[low] for part in drivetrain))
            self.assertEqual(max(point[axis] for point in frame["outline"]), max(part[high] for part in drivetrain))
        from vexsim.cascade import CascadeRobot
        flange_on_the_bottom_bands = robot["claw"]["lowest_in"] - CascadeRobot().preload_middle_under_claw()
        for upper, axis_up in (("yellow", 1.0), ("red", -1.0)):
            preload = robot["preloads"][upper]
            self.assertEqual((preload["forward_in"], preload["left_in"]), (robot["claw"]["middle_ahead_in"], 0.0))
            self.assertAlmostEqual(preload["up_in"], flange_on_the_bottom_bands, delta=1e-4)
            self.assertEqual(preload["axis"], [0.0, 0.0, axis_up])

    def test_the_3d_robot_follows_its_frame_with_the_claw_at_one_end_and_the_roller_at_the_other(self):
        from fields import cascade_drawing, drawings
        owners = drawings(VEXSIM)["override"]["robot"]
        self.assertEqual(cascade_drawing("override_cascade", length_in=15, width_in=12.5), owners)
        self.assertEqual(cascade_drawing("override_cascade_55w"), owners)
        resized = cascade_drawing("override_cascade_55w", length_in=17, width_in=14)

        def frame_edges(drawing):
            outline = drawing["frame"]["outline"]
            return [edge(point[axis] for point in outline) for axis in (0, 1) for edge in (min, max)]

        def roller_from_the_back(drawing):
            hinge = next(part["hinges"][0] for part in drawing["parts"] if part["hinges"])
            return round(hinge["forward_in"] - frame_edges(drawing)[0], 4)

        def roller_posts(drawing):
            return sorted((part["right"], part["left"]) for part in drawing["parts"] if part["name"] == "roller post")

        self.assertEqual(frame_edges(owners), [-7.5, 7.5, -6.25, 6.25])
        self.assertEqual(frame_edges(resized), [-8.5, 8.5, -7.0, 7.0])
        self.assertEqual((owners["claw"]["middle_ahead_in"], resized["claw"]["middle_ahead_in"]), (5.63, 6.63))
        self.assertEqual(resized["preloads"]["yellow"]["forward_in"], 6.63)
        self.assertEqual((roller_from_the_back(owners), roller_from_the_back(resized)), (1.75, 1.75))
        self.assertEqual(roller_posts(owners), [(-4.75, -4.25), (4.25, 4.75)])
        self.assertEqual(roller_posts(resized), [(-5.5, -5.0), (5.0, 5.5)])
        self.assertEqual(max(part["top"] for part in resized["parts"]), max(part["top"] for part in owners["parts"]))
        self.assertEqual([part["key"] for part in resized["parts"]], [part["key"] for part in owners["parts"]])

    def test_each_3d_piece_moves_onto_vexsims_piece_with_the_lift_down_and_up(self):
        from fields import drawings
        sys.path.insert(0, str(VEXSIM))
        from vexsim.cascade import GEOMETRY, CascadeRobot
        from vexsim.presets import override_cascade
        from vexsim.units import INCH
        robot = drawings(VEXSIM)["override"]["robot"]
        components = CascadeRobot().components(override_cascade())
        self.assertEqual(len(components), len(robot["parts"]))
        hinge_names = {hinge["name"] for part in robot["parts"] for hinge in part["hinges"]}
        for lift_up, claw_closed, roller_deg, flap_deg in ((False, False, 0.0, 0.0), (True, False, 40.0, 15.0),
                                                           (True, True, 200.0, -10.0)):
            rise = GEOMETRY.lift_travel if lift_up else 0.0
            closing = GEOMETRY.jaw_travel if claw_closed else 0.0
            stage_rise = [stage / GEOMETRY.stages * rise for stage in range(GEOMETRY.stages + 1)]
            turns_deg = {name: roller_deg if name == "roller" else flap_deg for name in hinge_names}
            turns = {name: math.radians(degrees) for name, degrees in turns_deg.items()}
            parts = [component.posed(stage_rise[component.stage(GEOMETRY.stages)] * INCH, closing * INCH, 0.0, turns)
                     for component in components]
            for drawn, part in zip(robot["parts"], parts):
                with self.subTest(lift_up=lift_up, claw_closed=claw_closed, roller_deg=roller_deg,
                                  piece=drawn["key"]):
                    up, left = stage_rise[drawn["stage"]], -drawn["jaw_side"] * closing
                    profile = [(forward, height + up) for forward, height in drawn["profile"]]
                    for hinge in reversed(drawn["hinges"]):
                        profile = turned(profile, hinge, turns_deg[hinge["name"]])
                    posed = dict(back=drawn["back"], front=drawn["front"], right=drawn["right"] + left,
                                 left=drawn["left"] + left, bottom=drawn["bottom"] + up, top=drawn["top"] + up)
                    if drawn["hinges"]:
                        posed.update(back=min(f for f, _ in profile), front=max(f for f, _ in profile),
                                     bottom=min(h for _, h in profile), top=max(h for _, h in profile))
                    for side, value in posed.items():
                        self.assertAlmostEqual(value, getattr(part, side) / INCH, delta=1e-3)
                    for (forward, height), (x, z) in zip(profile, part.profile):
                        self.assertAlmostEqual(forward, x / INCH, delta=1e-3)
                        self.assertAlmostEqual(height, z / INCH, delta=1e-3)


@unittest.skipUnless((VEXSIM / "vexsim/sim.py").is_file(), f"no vexsim checkout at {VEXSIM}")
class MatchesVexsimTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(VEXSIM))

    def test_lift_presets_are_the_claw_heights_vexsim_uses(self):
        from mechanisms import LIFT_HEIGHTS_IN
        from vexsim.cascade import LIFT_HEIGHTS
        vexsim_names = dict(down="down", over_neutral_goal="over a neutral goal", on_neutral_goal="on a neutral goal",
                            over_stack_on_neutral_goal="over a stack on a neutral goal",
                            on_stack_on_neutral_goal="on a stack on a neutral goal",
                            over_center_goal="over the center goal", on_center_goal="on the center goal", top="top")
        self.assertEqual(set(vexsim_names.values()), set(LIFT_HEIGHTS))
        planner_only = dict(off_the_floor=LIFT_HEIGHTS["down"] + 0.5)
        self.assertEqual(set(LIFT_HEIGHTS_IN), set(vexsim_names) | set(planner_only))
        for name, height in LIFT_HEIGHTS_IN.items():
            with self.subTest(name):
                expected = planner_only[name] if name in planner_only else LIFT_HEIGHTS[vexsim_names[name]]
                self.assertAlmostEqual(height, expected, places=9)

    def test_a_held_stack_is_named_and_counted_with_the_pin_standing_in_its_cup(self):
        from mechanisms import describe_held, possession
        from vexsim import Simulator, cascade, presets
        from vexsim.override import OverrideWorld
        from vexsim.sim import SimConfig
        from vexsim.units import INCH
        stack_x, stack_y = -23.5 * INCH, -23.5 * INCH
        sim = Simulator(presets.override_cascade(), config=SimConfig(log_every=0))
        chassis_to_claw = sim.chassis.length / 2.0 - cascade.GEOMETRY.bite_seat_back * INCH
        sim.set_pose(stack_x - chassis_to_claw, stack_y, 0.0)
        world = OverrideWorld(sim, robot=cascade.CascadeRobot())
        world.mechanism.claw.command(True)
        for _ in range(200):
            world.step(0.001)
        self.assertEqual(describe_held(world), "a Cup with a yellow Pin")
        self.assertEqual(possession(world), (1, 1))

    def test_a_start_inside_a_piece_or_a_wall_is_refused_and_says_what_it_is_inside(self):
        import math
        from fields import make_world
        from mechanisms import start_overlap_error
        from vexsim import Simulator, presets
        from vexsim.override import StartOverlapError
        from vexsim.sim import SimConfig
        from vexsim.units import INCH

        def error_at(x, y, heading, preload="none"):
            sim = Simulator(presets.override_cascade(), config=SimConfig(log_every=0))
            sim.set_pose(y * INCH, -x * INCH, -math.radians(heading))
            try:
                make_world("override", sim, preload)
            except StartOverlapError as error:
                return start_overlap_error(error.overlaps)
            return None

        self.assertRegex(error_at(0, -65, 0), r"^The robot starts inside the red Alliance Station wall, 2\.\d\d in "
                                              r"deep; the left Toggle, 1\.\d\d in deep\. Move the start pose so the "
                                              r"robot is clear of them")
        self.assertRegex(error_at(40, -65, 0), r"^The robot starts inside the red Alliance Station wall, 2\.\d\d in "
                                               r"deep\. Move the start pose so the robot is clear of it")
        on_stack = error_at(0, -23.5, 0)
        self.assertRegex(on_stack, r"^The robot starts inside a Cup at \(0\.0, -23\.5\), \d\.\d\d in deep; "
                                   r"a blue/red Pin at \(0\.0, -23\.5\), \d\.\d\d in deep\. .* clear of them")
        self.assertIn("the red left Goal", error_at(23.5, -47.1, 0))
        for name in ("override_autonomous", "override_match_load", "override_stack_to_goal", "override_roller"):
            with self.subTest(name):
                project = validate_project(example(name))
                start = project["start"]
                self.assertIsNone(error_at(start["x"], start["y"], start["heading"], project["preload"]))

    def test_exported_motor_degrees_turn_into_vexsims_heights(self):
        from vexsim.cascade import GEOMETRY
        helpers = exported_helpers("cascade_helpers.hpp")
        lowest = float(re.search(r"kLowestClawIn = ([\d.]+);", helpers).group(1))
        drum = float(re.search(r"kDrumDiameterIn = ([\d.]+);", helpers).group(1))
        ratio = float(re.search(r"kMotorTurnsPerDrumTurn = ([\d.]+);", helpers).group(1))
        stages = int(re.search(r"kLiftStages = (\d+);", helpers).group(1))
        self.assertEqual((drum, ratio, stages), (GEOMETRY.drum_diameter, GEOMETRY.lift_gear_ratio, GEOMETRY.stages))
        self.assertAlmostEqual(lowest, GEOMETRY.grip_lowest, places=9)

    def test_a_robot_that_falls_over_says_so_in_that_step_only_and_one_that_rocks_says_how_far(self):
        from engine import TipWatch
        from vexsim import Simulator, presets
        from vexsim.sim import SimConfig
        from vexsim.units import INCH

        def brake_from_full_speed(cg_height_in):
            chassis = presets.four_motor_450()
            chassis.cg_height = cg_height_in * INCH
            sim = Simulator(chassis, config=SimConfig(log_every=0))
            tips = TipWatch(sim)
            for volts, ms in ((12.0, 1500), (-12.0, 600)):
                for motor in sim.motors:
                    motor.set_voltage(volts)
                if volts < 0:
                    tips.begin_step()
                for t in range(ms):
                    sim.step(0.001)
                    if t % 10 == 0:
                        tips.watch()
            return tips

        fell = brake_from_full_speed(15.0)
        [fall] = fell.fall_readings(started=1.5)
        self.assertRegex(fall["message"], r"^The robot fell over at 2\.\d\d s\. It tipped toward its front past "
                                          r"19°, where its centre of mass, 15\.0 in up, was over the lowest edge of "
                                          r"the robot on that side\. It lies there for the rest of the run\.$")
        self.assertEqual(fell.fall_readings(started=fell.fell_at + 0.001), [])
        self.assertEqual(fell.rock_lines(), [])
        rocked = brake_from_full_speed(13.0)
        self.assertEqual(rocked.fall_readings(started=1.5), [])
        self.assertRegex(rocked.rock_lines()[0], r"^The robot rocked 7\.\d° onto its front wheels\. "
                                                 r"It falls over at 22°\.$")
        level = brake_from_full_speed(5.0)
        self.assertEqual((level.fall_readings(started=1.5), level.rock_lines()), ([], []))

    def test_drive_watts_are_the_motors_vexsim_puts_on_each_base(self):
        from project import PRESETS
        from vexsim import presets
        for name, preset in PRESETS.items():
            with self.subTest(name):
                chassis = presets.get(name)
                watts = sum(motor.spec.peak_power_rating for unit in chassis.wheel_units for motor in unit.motors)
                self.assertEqual(preset["drive_watts"], watts)

    def test_the_cascade_presets_are_vexsims_frame_wheels_and_track(self):
        from vexsim import presets
        from vexsim.units import INCH
        for name in FRAME_PRESETS:
            for frame in (frame_options(validate_project(dict(field="override", robot=dict(preset=name)))["robot"]),
                          dict(length_in=17, width_in=14, mass_lb=16.5)):
                with self.subTest(name, frame=frame):
                    chassis = presets.get(name, **frame)
                    robot = validate_project(dict(field="override", robot=dict(preset=name, **frame)))["robot"]
                    self.assertAlmostEqual(chassis.length / INCH, frame["length_in"], places=9)
                    self.assertAlmostEqual(chassis.width / INCH, frame["width_in"], places=9)
                    self.assertAlmostEqual(chassis.mass / 0.45359237, frame["mass_lb"], places=9)
                    self.assertAlmostEqual(chassis.track_width / INCH, track_width_in(robot), places=9)
                    driven = [unit for unit in chassis.wheel_units if unit.motors]
                    self.assertEqual(len(driven), 2 * PRESETS[name]["wheels_per_side"])
                    self.assertEqual({round(unit.wheel.diameter / INCH, 4) for unit in driven}, {2.75})

    def test_every_corner_of_the_frame_and_weight_ranges_builds_in_vexsim(self):
        from fields import make_world
        from vexsim import Simulator, presets
        from vexsim.sim import SimConfig
        from vexsim.units import INCH
        ranges = [(ROBOT_FRAME[key]["low"], ROBOT_FRAME[key]["high"]) for key in ("length_in", "width_in", "mass_lb")]
        for name in FRAME_PRESETS:
            for length_in in ranges[0]:
                for width_in in ranges[1]:
                    for mass_lb in ranges[2]:
                        with self.subTest(name, length_in=length_in, width_in=width_in, mass_lb=mass_lb):
                            chassis = presets.get(name, length_in=length_in, width_in=width_in, mass_lb=mass_lb)
                            sim = Simulator(chassis, config=SimConfig(log_every=0))
                            sim.set_pose(-59.5 * INCH, 0.0, 0.0)
                            world = make_world("override", sim, "yellow")
                            for _ in range(50):
                                world.step(0.001)
                            self.assertLess(abs(sim.state.x / INCH + 59.5), 0.05)


@unittest.skipUnless((VEXSIM / "vexsim/sim.py").is_file(), f"no vexsim checkout at {VEXSIM}")
class EngineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scratch = Path(tempfile.mkdtemp(prefix="planner-test-"))
        cls.cache = Path(os.environ["MCLIB_PLANNER_CACHE"]) if "MCLIB_PLANNER_CACHE" in os.environ else cls.scratch / "cache"

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.scratch)

    def engine(self, command, project, *arguments):
        path = self.scratch / f"{command}-{len(list(self.scratch.iterdir()))}.json"
        path.write_text(json.dumps(project))
        return subprocess.run([sys.executable, "-B", str(HERE / "engine.py"), command, "--project", str(path),
                               *arguments, "--vexsim", str(VEXSIM), "--cache", str(self.cache)],
                              cwd=ROOT, capture_output=True, text=True, timeout=900)

    def run_routine(self, project):
        output = self.scratch / f"run-{len(list(self.scratch.iterdir()))}"
        done = self.engine("run", project, "--output", str(output))
        return done, output

    def test_1_run_plans_simulates_and_reports_every_step(self):
        project = example("speed_zones")
        project["steps"].append(dict(type="turn", heading=90))
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        self.assertTrue(result["legal"])
        self.assertEqual(result["summary"]["ran_steps"], 2)
        stages = {stage["id"]: stage for stage in result["stages"]}
        self.assertEqual([stage["status"] for stage in result["stages"]].count("failed"), 0)
        self.assertIn("Planned 1 path", stages["plan"]["detail"])
        path = result["steps"][0]
        self.assertTrue(any(item["id"] == "position" and re.fullmatch(r"Ended \d+\.\d\d in from the target\.", item["message"])
                            for item in path["readings"]))
        self.assertFalse(any("passed" in item or "limit" in item for item in path["readings"]))
        self.assertTrue(any(line.startswith("Largest gap from the planned path") for line in path["info"]))
        plan = result["plans"][0]
        self.assertEqual(plan["parts"], 3)
        self.assertGreater(len(result["trace"]), 100)
        self.assertTrue((output / "trace.csv").is_file())

    def test_2_plan_matches_the_plan_the_run_used(self):
        project = example("speed_zones")
        done = self.engine("plan", project)
        answer = json.loads(done.stdout)
        self.assertNotIn("error", answer, answer)
        plan = answer["plans"][0]
        self.assertEqual(plan["parts"], 3)
        self.assertAlmostEqual(plan["states"][-1][3], 24, places=6)
        self.assertAlmostEqual(plan["states"][-1][4], 48, places=6)
        self.assertLessEqual(plan["top_speed_ips"], .9 * answer["settings"]["top_speed_ips"] + 1e-6)
        slow = [state for state in plan["states"] if state[0] == 1]
        self.assertLessEqual(max(abs(state[6]) for state in slow), .35 * answer["settings"]["top_speed_ips"] + 1e-6)

    def test_3_a_section_that_doubles_back_names_the_step_and_the_fix(self):
        project = dict(steps=[path_step([(0, -12)]), dict(type="turn", heading=180), path_step([(0, -24)], reverse=[0])])
        answer = json.loads(self.engine("plan", project).stdout)
        self.assertEqual(answer["step"], 2)
        self.assertIn("Step 3 (Path): section 1 doubles back on itself", answer["error"])
        self.assertIn("Turn off Reverse for this section", answer["error"])

    def test_4_a_step_that_falls_short_says_what_it_did_and_the_run_goes_on(self):
        project = dict(steps=[dict(type="drive", distance=30, timeout_ms=300), dict(type="turn", heading=90)],
                       stop_on_failure=True)
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        short, turn = result["steps"]
        messages = [item["message"] for item in short["readings"]]
        self.assertIn("The 0.30 s time limit ended the motion.", messages)
        self.assertTrue(any(re.fullmatch(r"Ended \d+\.\d\d in from the target\.", message) for message in messages))
        slide = next(item for item in short["readings"] if item["id"] == "stopping")
        self.assertRegex(slide["message"], r"^The motion ended with the robot at \d\d\.\d in/s\. It braked to a stop "
                                           r"0\.\d\d s and \d+\.\d in later\.$")
        self.assertGreater(slide["measured"], 2)
        self.assertEqual(len(short["notes"]), 1, short["notes"])
        self.assertRegex(short["notes"][0], r"^The time limit ended the motion \d+\.\d in from its target\. If the step "
                                            r"should reach its target, raise the time limit")
        self.assertTrue(turn["executed"])
        self.assertEqual(result["summary"], dict(steps=2, ran_steps=2, skipped_steps=0, broke_rule_in_step=None,
                                                 simulated_s=result["summary"]["simulated_s"]))
        self.assertNotIn("stop_on_failure", result["project"])

    def test_5_a_chained_drive_hands_off_without_stopping(self):
        project = dict(steps=[dict(type="drive", distance=24, chain=True), dict(type="turn", heading=90)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        drive, turn = strict_json((output / "result.json").read_text())["steps"]
        self.assertNotIn("stopped", [item["id"] for item in drive["readings"]])
        self.assertIn("stopped", [item["id"] for item in turn["readings"]])
        self.assertEqual(drive["rule_breaks"], [])
        self.assertTrue(any(item["message"].startswith("Handed off") for item in drive["readings"]))
        self.assertEqual(drive["end_time_s"], turn["start_time_s"])
        handoff = next(line for line in drive["info"] if line.startswith("Kept moving into step 2 at"))
        self.assertGreater(float(handoff.split(" at ")[1].split(" in/s")[0]), 5)
        at_rest = [re.search(r"stood still, at ([\d.]+) s in step (\d+), odometry was ([\d.]+) in", line)
                   for line in drive["info"]]
        at_rest = [found for found in at_rest if found]
        self.assertEqual(len(at_rest), 1, drive["info"])
        still_s, still_step, still_gap = at_rest[0].groups()
        self.assertGreater(float(still_s), drive["return_time_s"])
        self.assertLessEqual(float(still_s), turn["end_time_s"])
        self.assertEqual(still_step, "2")
        self.assertLess(float(still_gap), drive["odometry_error_in"])

    def test_5b_the_gap_at_rest_is_left_out_when_the_robot_only_stops_two_steps_later(self):
        project = dict(steps=[dict(type="drive", distance=24, chain=True), dict(type="drive", distance=12, chain=True),
                              dict(type="turn", heading=90)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        first, second, turn = strict_json((output / "result.json").read_text())["steps"]
        self.assertFalse(any("stood still" in line for line in first["info"]), first["info"])
        self.assertTrue(any("stood still, at" in line and "in step 3" in line for line in second["info"]),
                        second["info"])

    def test_6_chained_paths_carry_their_speed_across_the_join(self):
        def routine(chain):
            return dict(steps=[dict(path_step([(0, -12)]), chain=chain), path_step([(0, 24)]),
                               dict(type="turn", heading=90)])
        answer = json.loads(self.engine("plan", routine(True)).stdout)
        self.assertNotIn("error", answer, answer)
        first, second = answer["plans"][:2]
        self.assertGreater(first["end_speed_ips"], 10)
        self.assertAlmostEqual(second["start_speed_ips"], first["end_speed_ips"], places=6)
        self.assertLessEqual(first["end_speed_ips"], first["requested_end_ips"] + 1e-9)
        totals = {}
        for chain in (True, False):
            done, output = self.run_routine(routine(chain))
            self.assertEqual(done.returncode, 0, done.stderr[-3000:])
            result = strict_json((output / "result.json").read_text())
            totals[chain] = result["steps"][1]["return_time_s"]
            if chain:
                self.assertIn("no final turn or settle", " ".join(result["steps"][0]["info"]))
        self.assertLess(totals[True], totals[False] - 0.5)


    def test_7_override_reports_where_and_how_hard_the_robot_hit(self):
        project = dict(field="override", robot=dict(preset="override_cascade", tracking="horizontal"), start=dict(x=36, y=-50, heading=180),
                       steps=[dict(type="drive", distance=20, timeout_ms=1500)])
        done, output = self.run_routine(project)
        result = strict_json((output / "result.json").read_text())
        step = result["steps"][0]
        hit = next(line for line in step["info"] if line.startswith("Hit the red Alliance Station wall at"))
        self.assertRegex(hit, r"peak \d+ N")
        self.assertEqual(step["contacts"][0]["element"], "the red Alliance Station wall")
        self.assertGreater(step["contacts"][0]["peak_force_n"], 20)
        self.assertTrue(any(frame.get("contact") == "the red Alliance Station wall" for frame in result["trace"]))

    def test_8_the_claw_carries_a_stack_to_a_neutral_goal(self):
        done, output = self.run_routine(example("override_stack_to_goal"))
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        self.assertTrue(result["legal"])
        self.assertEqual(result["summary"]["skipped_steps"], 0)
        info = [line for row in result["steps"] for line in row["info"]]
        grips = [line for line in info if line.startswith("Gripped")]
        drops = [line for line in info if line.startswith("Dropped")]
        self.assertEqual(len(grips), 1, grips)
        self.assertEqual(len(drops), 1, drops)
        self.assertRegex(grips[0], r"^Gripped a Cup with a yellow Pin at \(2[34], -2[34]\)")
        self.assertRegex(drops[0], r"^Dropped a (Cup with a )?yellow Pin at \(-2[345], -4[678]\).*: the claw opened\.")
        def on_the_goal(pose):
            return math.hypot(pose[0] + 23.55, pose[1] + 47.09) < 0.2
        already_there = {str(piece["id"]) for piece in result["pieces"] if on_the_goal(piece["pose"])}
        last_seen = {}
        for frame in result["trace"]:
            last_seen.update({key: pose for key, pose in frame["pieces"].items() if pose})
        set_down = [pose for key, pose in last_seen.items() if key not in already_there and on_the_goal(pose)]
        self.assertEqual(len(set_down), 2, set_down)
        for pose in set_down:
            self.assertGreater(abs(pose[5]), math.cos(math.radians(2.0)), pose)
        self.assertEqual(len(result["pieces"]), 73)
        first, last = result["trace"][0], result["trace"][-1]
        self.assertIsNone(first["holding"])
        self.assertIsNone(last["holding"])
        self.assertLess(last["lift_height_in"], 6.9)
        self.assertEqual(result["score"]["red"]["total"], 0)
        rules = result["autonomous"]["rules"]
        self.assertEqual(rules["most_held"], dict(pins=1, cups=1, passed=True))
        self.assertLessEqual(max(rules["start_in"][key] for key in ("length", "width", "height")), 18.0)
        self.assertEqual(rules["motors_w"], dict(drive=44, drive_limit=55.0, passed=True))
        self.assertIn("The drive motors are rated 44 W. The limit is 55 W (R11).", result["steps"][0]["info"])

    def test_9_override_autonomous_example_turns_the_left_toggle_and_scores_a_stack(self):
        done, output = self.run_routine(example("override_autonomous"))
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        self.assertTrue(result["legal"])
        self.assertEqual(result["summary"]["skipped_steps"], 0)
        self.assertLessEqual(result["summary"]["simulated_s"], 13.0)
        autonomous = result["autonomous"]
        self.assertEqual((autonomous["red"], autonomous["blue"]), (20, 0))
        self.assertEqual(autonomous["bonus"], dict(red=12, blue=0))
        self.assertEqual(autonomous["toggles"], dict(left="red", bottom="yellow", top="yellow", right="yellow"))
        self.assertFalse(autonomous["win_point"]["earned"])
        self.assertTrue(all(rule["passed"] for rule in autonomous["rules"].values()), autonomous["rules"])
        goal_hits = [contact for row in result["steps"] for contact in row["contacts"]
                     if contact["element"].endswith("Goal")]
        self.assertEqual({contact["element"] for contact in goal_hits}, {"the neutral left Goal"})
        self.assertLess(max(contact["peak_force_n"] for contact in goal_hits), 150)
        info = [line for row in result["steps"] for line in row["info"]]
        turned = [line.split(" now")[0] for line in info if line.startswith("Turned the")]
        self.assertEqual(turned, ["Turned the left Toggle: red"])
        grips = [line for line in info if line.startswith("Gripped")]
        drops = [line for line in info if line.startswith("Dropped")]
        self.assertEqual(len(grips), 1, grips)
        self.assertEqual(len(drops), 1, drops)
        self.assertRegex(drops[0], r"^Dropped a Cup with a yellow Pin at \(-2[34], -4[67]\).*: the claw opened\.")

    def test_10_a_match_load_in_the_autonomous_period_breaks_sg11a(self):
        project = dict(field="override", preload="none", robot=dict(preset="override_cascade", tracking="horizontal"),
                       start=dict(x=0, y=-61.7, heading=0),
                       steps=[dict(type="match_load", loader="red_left", match_load_pin="red_yellow_up")])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 1, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        row = result["steps"][0]
        self.assertFalse(result["legal"])
        self.assertEqual(result["summary"]["broke_rule_in_step"], 0)
        self.assertEqual(len(row["rule_breaks"]), 1, row["rule_breaks"])
        self.assertTrue(row["rule_breaks"][0].startswith(
            "Match Loads may only be loaded in the Driver Controlled Period (SG11a)."))
        self.assertIn("The Drive Team stood a Cup under the red left Loader with a red/yellow Pin in it, yellow half up, "
                      "0.00 s into the match.", [item["message"] for item in row["readings"]])

    def test_10b_a_wait_past_15_s_lets_a_match_load_score_in_driver_control(self):
        done, output = self.run_routine(example("override_match_load"))
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        self.assertTrue(result["legal"])
        self.assertGreater(result["summary"]["simulated_s"], 20.0)
        wait, match_load = result["steps"][:2]
        self.assertIn("Waited 15.00 s, to 15.00 s into the match.", [item["message"] for item in wait["readings"]])
        self.assertAlmostEqual(match_load["start_time_s"], 15.0, places=3)
        self.assertEqual(match_load["rule_breaks"], [])
        self.assertTrue(any(re.fullmatch(r"The Drive Team stood .+, 15\.00 s into the match\.", item["message"])
                            for item in match_load["readings"]), match_load["readings"])
        info = [line for row in result["steps"] for line in row["info"]]
        grips = [line for line in info if line.startswith("Gripped")]
        drops = [line for line in info if line.startswith("Dropped")]
        self.assertEqual(len(grips), 1, grips)
        self.assertEqual(len(drops), 1, drops)
        self.assertRegex(grips[0], r"^Gripped a Cup with a red/yellow Pin at \(59, -6[78]\)")
        self.assertRegex(drops[0], r"^Dropped a Cup with a red/yellow Pin at \(4[67], 2[34]\).*: the claw opened\.")
        self.assertEqual((result["autonomous"]["red"], result["autonomous"]["blue"]), (0, 0))
        self.assertEqual(result["score"]["red"], dict(alliance_pins=1, yellow_pins=0, total=5))
        self.assertEqual(result["score"]["blue"]["total"], 0)

    def test_10c_a_run_that_starts_inside_a_goal_is_refused_before_it_simulates(self):
        project = dict(field="override", preload="none", robot=dict(preset="override_cascade", tracking="horizontal"),
                       start=dict(x=23.5, y=-47.1, heading=0), steps=[dict(type="drive", distance=10)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 2, done.stderr[-3000:])
        error = strict_json((output / "error.json").read_text())
        self.assertRegex(error["error"], r"^The robot starts inside the red left Goal, \d\.\d\d in deep\.")
        self.assertFalse((output / "result.json").exists())

    def test_10d_a_placement_into_a_toggle_is_cut_back_until_the_robot_touches_it(self):
        project = dict(field="override", preload="none", robot=dict(preset="override_cascade", tracking="horizontal"),
                       start=dict(x=0, y=-61.7, heading=0), conditions=dict(placement_y_in=-.8),
                       steps=[dict(type="drive", distance=2)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        placement = result["placement"]
        self.assertEqual(placement["moved_back_from"], ["the left Toggle"])
        self.assertEqual((placement["placement_x_in"], placement["placement_heading_deg"]), (0, 0))
        self.assertGreater(placement["placement_y_in"], -.8)
        self.assertLess(placement["placement_y_in"], 0)
        info = result["steps"][0]["info"]
        self.assertEqual(info[0], "Placed 0.00 in right and 0.80 in back of the start pose, turned 0.00° clockwise, "
                                  "the robot would start inside the left Toggle, so it was moved back toward the "
                                  "start pose until it touched.")
        self.assertRegex(info[1], r"^The robot stood 0\.00 in right and 0\.\d\d in back of the start pose")

    def test_11_a_step_stopped_by_a_goal_names_the_goal_not_the_controller(self):
        project = dict(field="override", preload="none", robot=dict(preset="override_cascade", tracking="horizontal"),
                       start=dict(x=8, y=-47.1, heading=90), steps=[dict(type="drive", distance=30, timeout_ms=2500)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        row = strict_json((output / "result.json").read_text())["steps"][0]
        self.assertEqual(row["rule_breaks"], [])
        self.assertTrue(any(line.startswith("Hit the red left Goal") for line in row["info"]))
        self.assertEqual(len(row["notes"]), 1, row["notes"])
        self.assertRegex(row["notes"][0], r"^The robot was stopped by the red left Goal: it moved \d\.\d in of the "
                                          r"30\.0 in asked for\. The controller was not at fault\.")

    def test_12_each_roller_flap_turns_a_toggle_one_face_top_toward_the_wall_and_it_stays(self):
        def roll(start, roller_deg):
            project = dict(field="override", preload="none",
                           robot=dict(preset="override_cascade", tracking="horizontal"), start=start,
                           steps=[dict(type="roller", roller_deg=roller_deg, roller_volts=12, press_volts=3,
                                       timeout_ms=2000),
                                  dict(type="drive", distance=6)])
            done, output = self.run_routine(project)
            self.assertEqual(done.returncode, 0, done.stderr[-3000:])
            result = strict_json((output / "result.json").read_text())
            turned = [line.split(" now")[0] for row in result["steps"] for line in row["info"]
                      if line.startswith("Turned the")]
            return result, turned

        for toggle, start, roller_deg, faces in (("left", dict(x=0, y=-61.7, heading=0), 300, ["blue"]),
                                                 ("right", dict(x=0, y=61.7, heading=180), 470, ["red", "blue"])):
            with self.subTest(toggle):
                result, turned = roll(start, roller_deg)
                self.assertEqual(turned, [f"Turned the {toggle} Toggle: {faces[-1]}"])
                self.assertEqual(result["autonomous"]["toggles"][toggle], faces[-1])
                self.assertEqual(result["steps"][0]["move_result"], "Reached the preset")
                self.assertRegex(result["steps"][0]["readings"][0]["message"],
                                 rf"^The roller turned {roller_deg // 10}\d° in \d\.\d\d s\.$")

    def test_14_min_voltage_holds_up_a_chained_turn_and_too_much_keeps_a_drive_from_settling(self):
        project = dict(steps=[dict(type="turn", heading=90, chain=True, min_volts=4),
                              dict(type="drive", distance=24, timeout_ms=2000, min_volts=6)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        turn, drive = result["steps"]
        turning = [frame for frame in result["trace"] if frame["step"] == 0 and frame["phase"] == "motion"
                   and frame["t"] - turn["start_time_s"] > 0.25]
        self.assertGreater(len(turning), 5)
        self.assertGreaterEqual(min(abs(frame["left_volts"]) for frame in turning), 4 - 1e-9)
        self.assertIn("The 2.00 s time limit ended the motion.", [item["message"] for item in drive["readings"]])
        self.assertTrue(drive["notes"][0].startswith("The 6 V Min voltage kept the drive from slowing enough to "
                                                     "settle"), drive["notes"])

    def test_15_a_lift_cut_off_by_its_time_limit_reports_the_claw_where_it_was_then(self):
        project = dict(field="override", preload="none", robot=dict(preset="override_cascade", tracking="horizontal"),
                       start=dict(x=0, y=-50, heading=0), steps=[dict(type="lift", lift_preset="top", timeout_ms=200)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        row = result["steps"][0]
        found = re.fullmatch(r"The lift had not reached Top: .* when its 0\.20 s time limit ran out: the claw is "
                             r"(\d+\.\d\d) in up\.", row["readings"][0]["message"])
        self.assertIsNotNone(found, row["readings"])
        at_limit = next(frame for frame in result["trace"] if frame["t"] >= row["return_time_s"])
        self.assertAlmostEqual(float(found.group(1)), at_limit["lift_height_in"], delta=0.05)
        self.assertLess(at_limit["lift_height_in"], result["trace"][-1]["lift_height_in"])

    def test_13_a_drive_over_55_w_breaks_r11_on_the_first_step_and_stops_the_run(self):
        project = dict(field="override", preload="none", robot=dict(preset="six_motor_450"),
                       start=dict(x=0, y=-61.7, heading=0), steps=[dict(type="drive", distance=5),
                                                                  dict(type="drive", distance=-5)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 1, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        first, second = result["steps"]
        self.assertIn("The drive motors are rated 66 W. The limit is 55 W (R11).", first["rule_breaks"])
        self.assertFalse(second["executed"])
        self.assertEqual(second["skipped_because"], "Not run: step 1 broke a rule, so the run stopped there.")
        self.assertEqual(result["summary"]["broke_rule_in_step"], 0)
        self.assertEqual(result["autonomous"]["rules"]["motors_w"]["passed"], False)

    def test_13_a_55_w_drive_is_inside_r11(self):
        project = dict(field="override", preload="none", robot=dict(preset="six_motor_55w"),
                       start=dict(x=0, y=-61.7, heading=0), steps=[dict(type="drive", distance=5)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 0, done.stderr[-3000:])
        result = strict_json((output / "result.json").read_text())
        self.assertIn("The drive motors are rated 55 W. The limit is 55 W (R11).", result["steps"][0]["info"])
        self.assertEqual(result["autonomous"]["rules"]["motors_w"], dict(drive=55, drive_limit=55.0, passed=True))

    def test_19_a_claw_on_the_back_does_what_the_claw_on_the_front_does_driving_the_other_way(self):
        front = example("override_stack_to_goal")
        back = copy.deepcopy(front)
        back["robot"]["claw_end"] = "back"
        back["start"]["heading"] = 180
        for step in back["steps"]:
            if step["type"] == "drive":
                step["distance"] = -step["distance"]
            if step["type"] == "turn_to_point":
                step["direction"] = -1
        results = self.run_together(dict(claw_on_the_front=front, claw_on_the_back=back))
        for name, result in results.items():
            with self.subTest(name):
                self.assertTrue(result["legal"])
                info = [line for row in result["steps"] for line in row["info"]]
                self.assertEqual([line[:31] for line in info if line.startswith("Gripped")],
                                 ["Gripped a Cup with a yellow Pin"])
                self.assertEqual(len([line for line in info if line.startswith("Dropped")]), 1)
        for forward, backward in zip(results["claw_on_the_front"]["steps"], results["claw_on_the_back"]["steps"]):
            with self.subTest(step=forward["index"]):
                self.assertAlmostEqual(forward["end_time_s"], backward["end_time_s"], delta=0.02)
        ahead, behind = results["claw_on_the_front"]["trace"][-1], results["claw_on_the_back"]["trace"][-1]
        self.assertAlmostEqual(ahead["true_x"], behind["true_x"], delta=0.1)
        self.assertAlmostEqual(ahead["true_y"], behind["true_y"], delta=0.1)
        self.assertAlmostEqual((behind["true_heading"] - ahead["true_heading"]) % 360, 180, delta=0.2)
        self.assertEqual(ahead["lift_height_in"], behind["lift_height_in"])

    def test_20_the_55_w_cascade_drive_on_another_frame_turns_a_toggle_with_the_roller_on_its_front(self):
        back = example("override_55w_claw_on_back")
        front = copy.deepcopy(back)
        front["robot"]["claw_end"] = "front"
        results = self.run_together(dict(roller_on_the_front=back, roller_on_the_back=front))
        result = results["roller_on_the_front"]
        self.assertTrue(result["legal"])
        self.assertEqual(result["autonomous"]["toggles"]["left"], "red")
        self.assertEqual(result["score"]["red"]["total"], 10)
        self.assertRegex(result["steps"][0]["readings"][0]["message"], r"^The roller turned 47\d° in 1\.\d\d s\.$")
        self.assertLess(result["steps"][1]["position_error_in"], 0.3)
        rules = result["autonomous"]["rules"]
        self.assertEqual(rules["motors_w"], dict(drive=55, drive_limit=55.0, passed=True))
        self.assertEqual((rules["start_in"]["length"], rules["start_in"]["width"]), (16.75, 13.5))
        self.assertIn("The drive motors are rated 55 W. The limit is 55 W (R11).", result["steps"][0]["info"])
        last = result["trace"][-1]
        self.assertAlmostEqual(last["true_y"], back["start"]["y"] + 8, delta=1.5)
        self.assertAlmostEqual(last["true_heading"] % 360, 180, delta=1.0)
        with self.subTest("the same routine with the claw on the front has its roller facing the field"):
            facing_away = results["roller_on_the_back"]
            self.assertEqual(facing_away["autonomous"]["toggles"]["left"], "yellow")
            self.assertEqual(facing_away["score"]["red"]["total"], 0)

    def run_together(self, projects):
        def run(item):
            name, project = item
            folder = self.scratch / f"together-{name}"
            folder.mkdir()
            (folder / "project.json").write_text(json.dumps(project))
            done = subprocess.run([sys.executable, "-B", str(HERE / "engine.py"), "run", "--project",
                                   str(folder / "project.json"), "--output", str(folder / "run"),
                                   "--vexsim", str(VEXSIM), "--cache", str(self.cache)],
                                  cwd=ROOT, capture_output=True, text=True, timeout=900)
            self.assertEqual(done.returncode, 0, f"{name}: {done.stderr[-3000:]}")
            return name, strict_json((folder / "run" / "result.json").read_text())

        first, *rest = projects.items()
        results = dict([run(first)])
        with concurrent.futures.ThreadPoolExecutor(max_workers=len(rest)) as pool:
            results.update(pool.map(run, rest))
        return results

    def test_16_the_examples_that_show_one_feature_do_what_their_descriptions_say(self):
        names = ("points_arcs_and_swing", "keep_moving", "path_settings_and_gains", "worn_field", "no_inertial_sensor",
                 "override_wall_reset", "override_center_goal", "override_lift_heights")
        facing_the_wall = dict(example("override_wall_reset"), start=dict(x=-37, y=-58, heading=180))
        wall_reset = dict(type="wall_reset", x=-37, y=-62.7, heading=180)
        facing_up_the_open_floor = example("points_arcs_and_swing")
        self.assertEqual(facing_up_the_open_floor["start"]["heading"], 0)
        results = self.run_together(dict(
            {name: example(name) for name in names},
            wall_reset_at_its_defaults=dict(facing_the_wall, steps=[wall_reset]),
            wall_reset_pushed_too_hard=dict(facing_the_wall, steps=[dict(wall_reset, volts=6, current_ma=2500)]),
            reverse_arc_of_half_a_circle=dict(
                facing_up_the_open_floor, steps=[dict(type="reverse_arc", heading=180, radius=18, timeout_ms=8000)]),
            reverse_arc_that_only_goes_forward=dict(facing_up_the_open_floor,
                                                    steps=[dict(type="reverse_arc", heading=90, radius=18)])))

        def messages(step):
            return [item["message"] for item in step["readings"]]

        for name in names:
            with self.subTest(name, check="every step ran"):
                self.assertTrue(results[name]["legal"])
                self.assertEqual(results[name]["summary"]["skipped_steps"], 0)

        with self.subTest("a reverse arc of half a circle runs, though 180 deg from 0 deg has the radius's sign"):
            step = results["reverse_arc_of_half_a_circle"]["steps"][0]
            self.assertTrue(step["executed"], messages(step))
            self.assertLess(step["position_error_in"], 5.0)
            self.assertLess(step["heading_error_deg"], 4.0)
            self.assertLess(step["duration_s"], 6.0)
            lowest_y = min(frame["true_y"] for frame in results["reverse_arc_of_half_a_circle"]["trace"])
            self.assertLess(lowest_y, facing_up_the_open_floor["start"]["y"] - 15)

        with self.subTest("a reverse arc that can only be driven forward is refused with the reason"):
            step = results["reverse_arc_that_only_goes_forward"]["steps"][0]
            self.assertIn("Not run: A reverse arc needs the radius and the heading change to have opposite signs "
                          "from where the robot is now. Flip the radius sign or change the heading.", messages(step))

        with self.subTest("points_arcs_and_swing"):
            steps = results["points_arcs_and_swing"]["steps"]
            self.assertEqual([step["type"] for step in steps],
                             ["point", "turn_to_point", "arc", "swing", "reverse_arc", "point"])
            self.assertLess(max(steps[index]["position_error_in"] for index in (0, 5)), 1.0)
            self.assertLess(max(steps[index]["position_error_in"] for index in (2, 4)), 4.0)
            self.assertLess(max(steps[index]["heading_error_deg"] for index in (1, 2, 3, 4)), 4.0)

        with self.subTest("keep_moving"):
            result = results["keep_moving"]
            for step in result["steps"][:3]:
                self.assertTrue(any(line.startswith("Kept moving into step") for line in step["info"]), step["info"])
            self.assertLess(result["steps"][3]["position_error_in"], 1.0)
            self.assertLess(result["summary"]["simulated_s"], 8.0)

        with self.subTest("path_settings_and_gains"):
            path, turn = results["path_settings_and_gains"]["steps"]
            self.assertEqual(path["motion_result"], "Reached")
            self.assertLess(path["position_error_in"], 0.5)
            self.assertLess(turn["heading_error_deg"], 1.0)

        with self.subTest("worn_field"):
            path = results["worn_field"]["steps"][0]
            self.assertEqual(path["motion_result"], "TimedOut")
            self.assertTrue(any("to the side of the end point" in note for note in path["notes"]), path["notes"])

        with self.subTest("no_inertial_sensor"):
            turns = results["no_inertial_sensor"]["steps"][1::2]
            off = [turn["heading_error_deg"] for turn in turns]
            self.assertEqual(off, sorted(off))
            self.assertGreater(off[0], 15.0)
            self.assertGreater(off[-1], 60.0)
            self.assertLess(abs(math.remainder(turns[0]["estimated_pose_at_exit"][2] - 90, 360)), 3.0)

        with self.subTest("override_wall_reset"):
            steps = results["override_wall_reset"]["steps"]
            self.assertEqual([contact["element"] for step in steps[:4] for contact in step["contacts"]], [])
            self.assertEqual({contact["element"] for contact in steps[4]["contacts"]}, {"the red Alliance Station wall"})
            self.assertIn("Detected the wall (motor stall).", messages(steps[4]))
            self.assertIn("Odometry was set to (-37, -62.7) facing 180°.", messages(steps[4]))
            self.assertLess(math.dist(steps[4]["true_pose"][:2], (-37, -62.7)), 0.5)

        with self.subTest("a wall reset at its defaults, 3 V and 1000 mA"):
            asked = results["wall_reset_at_its_defaults"]["project"]["steps"][0]
            self.assertEqual((asked["volts"], asked["current_ma"]), (3, 1000))
            step = results["wall_reset_at_its_defaults"]["steps"][0]
            self.assertIn("Detected the wall (motor stall).", messages(step))
            self.assertIn("Odometry was set to (-37, -62.7) facing 180°.", messages(step))
            self.assertLess(math.dist(step["true_pose"][:2], (-37, -62.7)), 0.5)

        with self.subTest("the same wall reset at 6 V and 2500 mA"):
            step = results["wall_reset_pushed_too_hard"]["steps"][0]
            self.assertEqual({contact["element"] for contact in step["contacts"]}, {"the red Alliance Station wall"})
            self.assertIn("Did not detect the wall: the motor current never stayed above 2500 mA.", messages(step))
            self.assertIn("Odometry was not set to the requested pose.", messages(step))

        with self.subTest("override_center_goal"):
            result = results["override_center_goal"]
            info = [line for row in result["steps"] for line in row["info"]]
            self.assertEqual(len([line for line in info if line.startswith("Gripped a blue/red Pin")]), 1, info)
            self.assertEqual(len([line for line in info if line.startswith("Dropped")]), 1, info)
            carry = [frame["holding"] for frame in result["trace"] if frame["step"] == 2]
            first_tenth_of_a_second = 10
            self.assertEqual(set(carry[first_tenth_of_a_second:]), {"a Cup with a blue/red Pin"}, carry)

            def on_the_goal(pose):
                return math.hypot(pose[0], pose[1]) < 0.3
            already_there = {str(piece["id"]) for piece in result["pieces"] if on_the_goal(piece["pose"])}
            last_seen = {}
            for frame in result["trace"]:
                last_seen.update({key: pose for key, pose in frame["pieces"].items() if pose})
            set_down = [pose for key, pose in last_seen.items() if key not in already_there and on_the_goal(pose)]
            self.assertEqual(len(set_down), 2, set_down)
            for pose in set_down:
                self.assertGreater(pose[5], math.cos(math.radians(2.0)), pose)
            self.assertIsNone(result["trace"][-1]["holding"])
            self.assertEqual((result["score"]["red"]["total"], result["score"]["blue"]["total"]), (5, 5))

        with self.subTest("override_lift_heights"):
            result = results["override_lift_heights"]
            self.assertEqual([step["move_result"] for step in result["steps"]], ["Reached the preset"] * 9)
            tallest = result["autonomous"]["rules"]["largest_in"]
            self.assertTrue(tallest["passed"])
            self.assertGreater(tallest["height"], 49.0)
            self.assertLessEqual(tallest["height"], 50.0)

    def test_18_a_curve_to_a_pose_runs_mclibs_move_to_pose(self):
        results = self.run_together(dict(
            curve_to_pose=example("curve_to_pose"),
            behind=dict(start=dict(x=0, y=-48, heading=0),
                        steps=[dict(type="pose", x=0, y=-72, heading=0, lead=.4)])))

        with self.subTest("it measures the drive, plans no path, and ends on each pose"):
            result = results["curve_to_pose"]
            stages = {stage["id"]: stage["detail"] for stage in result["stages"]}
            self.assertRegex(stages["measure"], r"kS \d+\.\d\d V, kV ")
            self.assertEqual(stages["plan"], "No path steps to plan.")
            curves = [step for step in result["steps"] if step["type"] == "pose"]
            self.assertEqual(len(curves), 2)
            for step in curves:
                self.assertEqual(step["motion_result"], "Reached")
                self.assertLess(step["position_error_in"], 0.5)
                self.assertLess(step["heading_error_deg"], 1.0)
                self.assertLess(step["duration_s"], 3.0)
                self.assertIn("moveToPose() returned Reached.", step["info"])

        with self.subTest("a target behind the robot is refused with the reason"):
            step = results["behind"]["steps"][0]
            self.assertIn("Not run: mclib could not plan a curve to this pose: the target is behind the robot or "
                          "arrives against its direction of travel, so the curve folds back on itself. Lower the "
                          "lead, or turn first.", [item["message"] for item in step["readings"]])

    def test_17_traction_wheels_and_other_robots(self):
        traction = example("traction_wheels")
        others = example("override_other_robots")
        results = self.run_together(dict(
            traction_wheels=traction,
            on_omnis=dict(traction, robot=dict(traction["robot"], traction="none")),
            override_other_robots=others,
            into_a_parked_partner=dict(others, other_robots=[dict(role="partner", x=0, y=-42, heading=0, length_in=12,
                                                                  width_in=12)],
                                       steps=[dict(type="drive", distance=12)])))

        with self.subTest("middle traction wheels keep drive-encoder odometry on the S-curve; omnis slide"):
            grip, slide = results["traction_wheels"]["steps"][0], results["on_omnis"]["steps"][0]
            self.assertEqual((grip["motion_result"], slide["motion_result"]), ("Reached", "Reached"))
            self.assertLess(grip["odometry_error_in"], 2.0)
            self.assertGreater(slide["odometry_error_in"], 3.0)
            self.assertLess(grip["position_error_in"], slide["position_error_in"] / 2)

        with self.subTest("the other robots example runs beside them without touching them"):
            result = results["override_other_robots"]
            self.assertTrue(result["legal"])
            self.assertEqual(result["summary"]["skipped_steps"], 0)
            touched = {contact["element"] for row in result["steps"] for contact in row["contacts"]}
            self.assertEqual({element for element in touched if element.endswith(" robot")}, set())
            ended = {report["role"]: report for report in result["other_robots"]}
            self.assertEqual(set(ended), {"partner", "opponent 1", "opponent 2"})
            self.assertTrue(ended["partner"]["finished"])
            self.assertLess(ended["partner"]["from_end_in"], 7.0)
            self.assertLess(max(ended[role]["moved_in"] for role in ("opponent 1", "opponent 2")), 0.5)
            self.assertEqual(set(result["trace"][-1]["others"]), {"partner", "opponent 1", "opponent 2"})
            self.assertEqual((result["score"]["red"]["total"], result["score"]["blue"]["total"]), (5, 5))

        with self.subTest("driving into a parked partner reports the hit and pushes it"):
            result = results["into_a_parked_partner"]
            step = result["steps"][0]
            self.assertEqual({contact["element"] for contact in step["contacts"]}, {"the partner robot"})
            self.assertTrue(any(re.fullmatch(r"Hit the partner robot at \(-?\d+, -\d+\) \d\.\d\d s into the step, peak \d+ N, "
                                             r"drive current up to \d\.\d A\.", line) for line in step["info"]), step["info"])
            partner = result["other_robots"][0]
            self.assertGreater(partner["moved_in"], 2.0)
            self.assertRegex(partner["text"], r"^The partner robot was pushed \d+\.\d in from where it started")

    def test_17b_an_other_robot_that_starts_inside_a_stack_is_refused_by_name(self):
        project = dict(field="override", preload="none", robot=dict(preset="override_cascade", tracking="horizontal"),
                       start=dict(x=0, y=-61.7, heading=0), other_robots=[dict(role="partner", x=0, y=-28, heading=0)],
                       steps=[dict(type="drive", distance=12)])
        done, output = self.run_routine(project)
        self.assertEqual(done.returncode, 2, done.stderr[-3000:])
        error = strict_json((output / "error.json").read_text())["error"]
        self.assertRegex(error, r"^The partner robot starts inside a blue/red Pin at \(0\.0, -23\.5\), \d\.\d\d in deep; ")
        self.assertTrue(error.endswith("Move it so the partner robot is clear of them: the simulator would throw the "
                                       "partner robot out."), error)
        self.assertFalse((output / "result.json").exists())


if __name__ == "__main__":
    unittest.main()
