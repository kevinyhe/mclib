"""Import C++: a routine read back from the planner's own export, from an
export changed by hand, and from mclib code with no settings line.

Nothing here compiles mclib or starts vexsim.
"""
from pathlib import Path
import sys
import unittest

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from export_cpp import SETTINGS_MARK, export, routine_lines  # noqa: E402
from import_cpp import import_routine  # noqa: E402
from project import default_project, strict_json, validate_project  # noqa: E402

TOP_IPS = 60
MEASURED = dict(feedforward=dict(ks=.58, kv=.131, top_ips=87, track_in=14.1))
PLAN = dict(duration_s=2.44, length_in=80.0, top_speed_ips=60.0, requested_start_ips=0.0, requested_end_ips=0.0)
EXAMPLES = sorted(path.stem for path in (HERE / "examples").glob("*.json"))
CLAW_MOVED = ("The first roller call in the code spins a roller on the {roller} of the robot, so the planner moved "
              "the claw to the {claw}.")

HAND_WRITTEN = """\
#include "main.h"

// My autonomous for the left side.
void runLeftSide() {
  mclib::control::resetOdometry({-36, -48, 90 * mclib::kPi / 180});
  mclib::control::driveTo(1_tile, 2_s);  // out to the goal
  chassis.turnToAngle(180_deg, 1.5_s, true, 8_V);
  intake.move(127);
  moveToPoint(-12_in, -24_in, -1, 3000_ms, true, 12_V, true, 4_V);
  pros::delay(250);
  turnToPoint(0_in, 0_in);
  mclib::control::swing(90 * mclib::units::degree, -1, 2000 * mclib::units::millisecond);
}
"""


def example(name):
    raw = strict_json((HERE / "examples" / f"{name}.json").read_text())
    raw.pop("description")
    return validate_project(raw)


def routine(*steps, **settings):
    return validate_project(dict(default_project(), steps=list(steps), **settings))


def code_of(project, settings=None, plans=None):
    return export(project, settings, plans)["files"][0]["code"]


def without_settings_line(code):
    return "\n".join(line for line in code.splitlines() if not line.startswith(SETTINGS_MARK))


def changed(code, old, new):
    """@p code with its one @p old made @p new."""
    assert code.count(old) == 1, (code.count(old), old)
    return code.replace(old, new)


def line_of(code, text):
    return next(number for number, line in enumerate(code.splitlines(), 1) if text in line)


def imported(code, base=None, top_speed_ips=TOP_IPS):
    return import_routine(code, base or default_project(), top_speed_ips)


def function_body(project, top_ips=TOP_IPS):
    """The planner's code for @p project from its first step down."""
    lines = routine_lines(project, top_ips, None)
    return lines[next(index for index, line in enumerate(lines) if line.startswith("  // 1. ")):]


class ExportedRoutineTests(unittest.TestCase):
    def test_every_example_comes_back_as_the_routine_that_was_exported(self):
        for name in EXAMPLES:
            with self.subTest(name):
                project = example(name)
                answer = imported(code_of(project), top_speed_ips=None)
                self.assertEqual(answer["project"], project)
                self.assertEqual((answer["unread"], answer["settings_line"]), ([], True))

    def test_every_example_comes_back_when_its_code_was_written_with_measured_speeds_and_plans(self):
        for name in EXAMPLES:
            with self.subTest(name):
                project = example(name)
                plans = [dict(PLAN, duration_s=1.5 + index) if step["type"] == "path" and step["points"] else None
                         for index, step in enumerate(project["steps"])]
                answer = imported(code_of(project, MEASURED, plans), top_speed_ips=None)
                self.assertEqual(answer["project"], project)
                self.assertEqual(answer["unread"], [])

    def test_every_example_read_from_its_code_alone_exports_as_the_same_code(self):
        for name in EXAMPLES:
            with self.subTest(name):
                project = example(name)
                open_in_editor = dict(project, name="Something else", steps=[dict(type="drive", distance=1)])
                answer = imported(without_settings_line(code_of(project)), open_in_editor)
                self.assertEqual(routine_lines(answer["project"], TOP_IPS, None),
                                 routine_lines(project, TOP_IPS, None))
                self.assertEqual((answer["unread"], answer["settings_line"]), ([], False))

    def test_the_routine_is_named_by_the_function_its_code_runs(self):
        answer = imported(code_of(example("out_and_back")))
        self.assertEqual(answer["function"], "runOutAndBack")

    def test_a_path_left_on_automatic_keeps_its_automatic_time_limit_and_the_speeds_at_its_ends(self):
        project = routine(dict(type="drive", distance=24, chain=True),
                          dict(type="path", points=[dict(x=24, y=0)], sections=[dict(speed_percent=None,
                                                                                    reverse=False)]))
        plans = [None, dict(PLAN, duration_s=1.23, requested_start_ips=38.5)]
        code = code_of(project, MEASURED, plans)
        self.assertIn("}, limits, 38.5, 0);", code)
        self.assertIn("followSections(plan, follow, 5300_ms", code)
        answer = imported(code)
        self.assertEqual((answer["project"], answer["unread"]), (project, []))
        self.assertIsNone(answer["project"]["steps"][1]["timeout_ms"])

        by_hand = imported(changed(code, "5300_ms", "2500_ms"))
        self.assertEqual(by_hand["project"]["steps"][1], dict(project["steps"][1], timeout_ms=2500))

        other_join = imported(changed(code, "}, limits, 38.5, 0);", "}, limits, 20, 0);"))
        self.assertEqual(other_join["project"], project)
        self.assertEqual([(entry["text"], entry["why"]) for entry in other_join["unread"]],
                         [("20", "The planner writes `38.5` here.")])


class ChangedCodeTests(unittest.TestCase):
    def setUp(self):
        self.project = example("mixed_steps")
        self.code = code_of(self.project)
        self.steps = self.project["steps"]

    def test_a_number_changed_in_the_code_wins_and_the_rest_stays_as_it_was(self):
        answer = imported(changed(self.code, "driveTo(-24_in, 4000_ms, true, 12_V);",
                                  "driveTo(-30.5_in, 1500_ms, true, 9_V);"))
        expected = dict(self.steps[2], distance=-30.5, timeout_ms=1500, volts=9)
        self.assertEqual(answer["project"], dict(self.project, steps=[*self.steps[:2], expected, *self.steps[3:]]))
        self.assertEqual(answer["unread"], [])
        self.assertIsNone(answer["project"]["steps"][0]["points"][0]["heading"])

    def test_a_call_added_to_the_code_is_a_new_step(self):
        answer = imported(changed(self.code, "  // 3. Drive straight\n",
                                  "  mclib::control::turnToAngle(90_deg, 1500_ms);\n\n  // 3. Drive straight\n"))
        added = dict(type="turn", note="", heading=90, timeout_ms=1500, chain=False, volts=12, min_volts=None,
                     actions=[])
        self.assertEqual(answer["project"]["steps"], [*self.steps[:2], added, *self.steps[2:]])
        self.assertEqual(answer["unread"], [])

    def test_a_call_removed_from_the_code_is_a_step_removed(self):
        answer = imported(changed(self.code, "  // 2. Turn to heading\n  turnToAngle(180_deg, 4000_ms, true, 12_V);\n",
                                  ""))
        self.assertEqual(answer["project"]["steps"], [self.steps[0], *self.steps[2:]])
        self.assertEqual(answer["unread"], [])

    def test_calls_put_in_another_order_are_steps_in_that_order(self):
        turn, drive = "turnToAngle(180_deg, 4000_ms, true, 12_V);", "driveTo(-24_in, 4000_ms, true, 12_V);"
        swapped = changed(changed(changed(self.code, turn, "FIRST"), drive, turn), "FIRST", drive)
        answer = imported(swapped)
        self.assertEqual(answer["project"]["steps"], [self.steps[0], self.steps[2], self.steps[1], *self.steps[3:]])
        self.assertEqual(answer["unread"], [])

    def test_a_note_changed_in_the_comment_above_a_step_is_that_steps_note(self):
        code = changed(self.code, "// 1. Path: to the first goal", "// 1. Path: around the goal post")
        code = changed(code, "// 3. Drive straight\n", "// 3. Drive straight: back off the goal\n")
        steps = imported(code)["project"]["steps"]
        self.assertEqual([step["note"] for step in steps[:3]], ["around the goal post", "", "back off the goal"])
        self.assertEqual(steps[0], dict(self.steps[0], note="around the goal post"))

    def test_the_start_pose_and_the_settings_in_the_code_win(self):
        code = changed(self.code, "resetOdometry({-36, -48, 0 * mclib::kPi / 180})",
                       "resetOdometry({-36, -50.5, 0 * mclib::kPi / 180})")
        code = changed(code, "motion.slew = {1, 1, 1, 1};", "motion.slew = {2, 0.5, 2, 0.5};")
        code = changed(code, "follow.gains.b = 50;", "follow.gains.b = 2;")
        code = changed(code, "const path_planner::Limits limits{60, 60,", "const path_planner::Limits limits{45, 30,")
        project = imported(code)["project"]
        self.assertEqual(project["start"], dict(x=-36, y=-50.5, heading=0))
        self.assertEqual(project["slew"], dict(speed_up_v=2, slow_down_v=.5))
        self.assertEqual(project["path_defaults"], dict(self.project["path_defaults"], ramsete_b=2, accel_ips2=45,
                                                        cornering_ips2=30))
        self.assertEqual((project["robot"], project["gains"]), (self.project["robot"], self.project["gains"]))

    def test_a_line_the_planner_would_write_another_way_is_reported(self):
        code = changed(self.code, "drive->setHeadingDeg(0);", "drive->setHeadingDeg(45);")
        answer = imported(code)
        self.assertEqual(answer["unread"], [dict(line=line_of(code, "setHeadingDeg"),
                                                 text="drive->setHeadingDeg(45)",
                                                 why="The planner writes `drive->setHeadingDeg(0)` here.")])
        self.assertEqual(answer["project"], self.project)

    def test_a_file_with_windows_line_ends_reads_the_same(self):
        answer = imported(self.code.replace("\n", "\r\n"))
        self.assertEqual((answer["project"], answer["unread"]), (self.project, []))

    def test_a_file_that_starts_with_a_byte_order_mark_reads_the_same(self):
        answer = imported("﻿" + self.code)
        self.assertEqual((answer["project"], answer["unread"]), (self.project, []))
        from_code_alone = imported("﻿" + without_settings_line(self.code))
        self.assertEqual((from_code_alone["project"]["name"], from_code_alone["unread"]), (self.project["name"], []))

    def test_a_settings_line_changed_by_hand_is_refused_and_says_what_to_do(self):
        for broken in (changed(self.code, '"plans":null}', '"plans":null'),
                       changed(self.code, '"top_speed_ips":60.0', '"top_speed_ips":-1'),
                       changed(self.code, '"field":"open"', '"field":"moon"'),
                       self.code + self.code.splitlines()[-1] + "\n"):
            with self.subTest(broken[-40:]):
                with self.assertRaisesRegex(ValueError, r"settings line at the end of this code cannot be used\. "
                                                        r"[A-Z][^.]*\. It may have been changed by hand\. Delete "
                                                        r"that whole line .* or export the routine again\.$"):
                    imported(broken)

    def test_a_roller_end_changed_in_an_exported_file_moves_the_claw_and_keeps_the_rest(self):
        claw_on_back = example("override_55w_claw_on_back")
        claw_on_front = dict(claw_on_back, robot=dict(claw_on_back["robot"], claw_end="front"))
        answer = imported(changed(code_of(claw_on_back), ", cascade::RollerEnd::Front", ""))
        self.assertEqual((answer["project"], answer["unread"]), (claw_on_front, []))
        self.assertEqual(answer["notes"], [CLAW_MOVED.format(roller="back", claw="front")])

        answer = imported(changed(code_of(claw_on_front), "12, 2, 2000);", "12, 2, 2000, cascade::RollerEnd::Front);"))
        self.assertEqual((answer["project"], answer["unread"]), (claw_on_back, []))
        self.assertEqual(answer["notes"], [CLAW_MOVED.format(roller="front", claw="back")])
        self.assertEqual(code_of(answer["project"]), code_of(claw_on_back))

    def test_a_roller_end_the_planner_does_not_know_is_reported_and_the_claw_stays(self):
        claw_on_back = example("override_55w_claw_on_back")
        code = changed(code_of(claw_on_back), "cascade::RollerEnd::Front", "kRollerEnd")
        answer = imported(code)
        self.assertEqual((answer["project"]["robot"], answer["notes"]), (claw_on_back["robot"], []))
        self.assertEqual([step["type"] for step in answer["project"]["steps"]],
                         [step["type"] for step in claw_on_back["steps"] if step["type"] != "roller"])
        self.assertEqual([(entry["line"], entry["why"]) for entry in answer["unread"]],
                         [(line_of(code, "spinRoller("), "`kRollerEnd` is not a roller end the planner knows.")])


class ChangedPathTests(unittest.TestCase):
    def setUp(self):
        self.project = example("speed_zones")
        self.code = code_of(self.project)
        self.path = self.project["steps"][0]

    def reexported(self, answer):
        return function_body(answer["project"])

    def test_a_speed_changed_in_the_code_is_that_sections_speed_and_the_points_stay_automatic(self):
        code = changed(self.code, "{24, 12}, 21, false}", "{24, 12}, 15, false}")
        answer = imported(code)
        sections = [dict(speed_percent=percent, reverse=False) for percent in (90, 25, 90)]
        self.assertEqual(answer["project"]["steps"], [dict(self.path, sections=sections)])
        self.assertEqual(answer["unread"], [])

    def test_a_path_changed_in_the_code_is_rebuilt_from_its_control_points(self):
        code = changed(self.code, "{24, 33.6}, {24, 48}, 54, false}", "{20, 36}, {26, 48}, 54, false}")
        answer = imported(code)
        self.assertEqual(answer["unread"], [])
        path = answer["project"]["steps"][0]
        self.assertEqual([(point["x"], point["y"]) for point in path["points"]], [(0, -12), (24, 12), (26, 48)])
        self.assertEqual((path["points"][2]["heading"], path["points"][2]["handle_in"]), (26.565, 13.4164))
        self.assertTrue(all(point["heading"] is not None and point["handle_in"] is not None
                            for point in path["points"]))
        self.assertEqual(path["sections"], self.path["sections"])
        self.assertIsNone(path["timeout_ms"])
        edited = code.splitlines()
        first = line_of(code, "path_planner::planSections")
        self.assertEqual(self.reexported(answer)[2:8], edited[first - 1:first + 5])

    def test_a_path_written_by_hand_faces_along_its_handles_and_backs_along_reverse_sections(self):
        code = """void runBackAndForth() {
          const auto plan = path_planner::planSections({
              {{0, -61.7}, {0, -53.7}, {8, -37.7}, {16, -37.7}, 30, false},
              {{16, -37.7}, {6, -37.7}, {0, -47.7}, {0, -55.7}, 45, true},
          }, limits);
          path_planner::followSections(plan, follow, 6_s, 10_V);
        }"""
        answer = imported(code)
        self.assertEqual(answer["unread"], [])
        self.assertEqual(answer["project"]["steps"], [dict(
            type="path", note="", timeout_ms=6000, volts=10, chain=False, actions=[], start_handle=8,
            points=[dict(x=16, y=-37.7, heading=90, handle_in=8, handle_out=10),
                    dict(x=0, y=-55.7, heading=0, handle_in=8, handle_out=None)],
            sections=[dict(speed_percent=50, reverse=False), dict(speed_percent=75, reverse=True)])])
        self.assertEqual(answer["project"]["name"], "Back and forth")

    def test_a_section_the_planner_cannot_make_is_reported_beside_the_one_it_makes(self):
        code = changed(self.code, "{{24, 12}, {29.348, 25.3701}", "{{24, 12}, {24, 25.3701}")
        answer = imported(code)
        self.assertEqual([entry["line"] for entry in answer["unread"]], [line_of(code, "{{24, 12}, {24, 25.3701}")])
        self.assertEqual(answer["unread"][0]["why"],
                         "The planner makes this section `{{24, 12}, {28.9656, 24.4138}, {24, 33.6}, {24, 48}, 54, "
                         "false}`. A path starts where the step before it ends, facing the way the robot faces, "
                         "and has one heading at each point.")

    def test_a_path_that_does_not_start_where_the_robot_is_is_reported(self):
        code = changed(self.code, "resetOdometry({0, -48, 0 * mclib::kPi / 180})",
                       "resetOdometry({0, -50, 0 * mclib::kPi / 180})")
        answer = imported(code)
        self.assertEqual(answer["project"]["steps"], [self.path])
        first = line_of(code, "{{0, -48}, ")
        self.assertEqual([entry["line"] for entry in answer["unread"]], [first, first + 1])
        self.assertIn("The planner makes this section `{{0, -50}, ", answer["unread"][0]["why"])
        self.assertIn("A path starts where the step before it ends", answer["unread"][0]["why"])

    def test_a_path_or_a_curve_to_a_pose_with_no_top_speed_is_refused(self):
        for name in ("speed_zones", "curve_to_pose"):
            with self.subTest(name):
                with self.assertRaisesRegex(ValueError, "no planner settings line.*has not measured that robot yet.*"
                                                        "import again"):
                    imported(without_settings_line(code_of(example(name))), top_speed_ips=None)


class HandWrittenCodeTests(unittest.TestCase):
    def test_code_with_no_settings_line_is_read_onto_the_routine_that_was_open(self):
        open_in_editor = example("override_roller")
        answer = imported(HAND_WRITTEN, open_in_editor, top_speed_ips=None)
        project = answer["project"]
        self.assertFalse(answer["settings_line"])
        self.assertEqual((answer["function"], project["name"]), ("runLeftSide", "Left side"))
        self.assertEqual(project["start"], dict(x=-36, y=-48, heading=90))
        for kept in ("robot", "field", "preload", "conditions", "gains", "slew", "path_defaults", "other_robots"):
            self.assertEqual(project[kept], open_in_editor[kept], kept)
        moving = dict(note="", chain=False, actions=[])
        self.assertEqual(project["steps"], [
            dict(moving, type="drive", distance=24, timeout_ms=2000, volts=12, min_volts=None),
            dict(moving, type="turn", heading=180, timeout_ms=1500, volts=8, min_volts=None),
            dict(moving, type="point", x=-12, y=-24, direction=-1, timeout_ms=3000, volts=12, min_volts=4),
            dict(moving, type="wait", wait_ms=250, timeout_ms=250, volts=12),
            dict(moving, type="turn_to_point", x=0, y=0, direction=1, timeout_ms=1000, volts=12, min_volts=None),
            dict(moving, type="swing", heading=90, direction=-1, timeout_ms=2000, volts=12, min_volts=None)])
        self.assertEqual(answer["unread"], [dict(line=8, text="intake.move(127)",
                                                 why="The planner has no step for this.")])

    def test_a_line_it_cannot_read_is_reported_with_its_line_number_and_why(self):
        code = """void runLeftSide() {
          const auto kDistance = 24_in;
          driveTo(kDistance, 2000_ms);
          turnToAngle(90_deg);
          if (pros::battery::get_capacity() > 50) {
            driveTo(12_in, 1000_ms);
          }
          cascade_rig.moveLift(cascade::LiftPreset::Ceiling, 1500_ms);
          driveTo(6_in, 1000_ms, true, 12_V, -1_V, 2_in, extra);
          wallReset(0_in, 60_in, 0_deg, 3_V, 2000_ms) ;
        }"""
        answer = imported(code)
        self.assertEqual([step["type"] for step in answer["project"]["steps"]], ["wall_reset"])
        self.assertEqual(answer["unread"], [
            dict(line=2, text="const auto kDistance = 24_in", why="The planner has no step for this."),
            dict(line=3, text="driveTo(kDistance, 2000_ms)", why="`kDistance` is not a plain length such as 24_in."),
            dict(line=4, text="turnToAngle(90_deg)", why="The planner reads 2 to 5 values in turnToAngle(), and "
                                                         "this has 1."),
            dict(line=5, text="if (pros::battery::get_capacity() > 50) { driveTo(12_in, 1000_ms); }",
                 why="The planner reads calls that run once each, in order. It does not read inside an if or a "
                     "loop, so the calls in this one were not imported."),
            dict(line=8, text="cascade_rig.moveLift(cascade::LiftPreset::Ceiling, 1500_ms)",
                 why="`cascade::LiftPreset::Ceiling` is not a lift position the planner knows."),
            dict(line=9, text="driveTo(6_in, 1000_ms, true, 12_V, -1_V, 2_in, extra)",
                 why="The planner reads 2 to 5 values in driveTo(), and this has 7.")])

    def test_what_is_in_a_comment_or_a_string_is_not_code(self):
        code = """void runQuiet() {
          // driveTo(99_in, 1000_ms);
          /* turnToAngle(90_deg, 1000_ms);
             } */
          printf("driveTo(1_in, 1_ms); }");
          driveTo(24_in, 2000_ms);
        }"""
        answer = imported(code)
        self.assertEqual([step["distance"] for step in answer["project"]["steps"]], [24])
        self.assertEqual([(entry["line"], entry["text"]) for entry in answer["unread"]],
                         [(5, 'printf("driveTo(1_in, 1_ms); }")')])

    def test_a_comment_that_never_closes_runs_to_the_end_of_the_code(self):
        after = imported("void runOpen() {\n  driveTo(24_in, 2000_ms);\n}\n/* notes\nvoid runOther() {}\n")
        self.assertEqual([step["distance"] for step in after["project"]["steps"]], [24])
        self.assertEqual((after["function"], after["unread"]), ("runOpen", []))
        with self.assertRaisesRegex(ValueError, r"runOpen\(\) has a \{ with no \} to close it"):
            imported("void runOpen() {\n  driveTo(24_in, 2000_ms);\n  /* notes\n}\n")

    def test_a_value_the_planner_writes_another_way_is_reported_and_the_step_is_still_read(self):
        code = """void runLoose() {
          cascade_rig.spinRoller(*other_drive, 360_deg, 12_V, 3_V, 2500_ms);
          moveToPoint(0_in, 0_in, 1, 2000_ms, true, 12_V, false);
        }"""
        answer = imported(code)
        self.assertEqual([step["type"] for step in answer["project"]["steps"]], ["roller", "point"])
        self.assertEqual(answer["unread"], [
            dict(line=2, text="*other_drive", why="The planner writes `*drive` here."),
            dict(line=3, text="false", why="The planner leaves this value out.")])

    def test_the_end_a_roller_call_presses_with_is_the_end_the_claw_is_not_on(self):
        claw_on_back = example("override_55w_claw_on_back")
        claw_on_front = dict(claw_on_back, robot=dict(claw_on_back["robot"], claw_end="front"))
        code = without_settings_line(code_of(claw_on_back))
        self.assertIn("2000, cascade::RollerEnd::Front);", code)

        answer = imported(code, claw_on_front)
        self.assertEqual((answer["project"], answer["unread"]), (claw_on_back, []))
        self.assertEqual(answer["notes"], [CLAW_MOVED.format(roller="front", claw="back")])
        self.assertEqual(imported(code, claw_on_back)["notes"], [])

        answer = imported(changed(code, ", cascade::RollerEnd::Front", ""), claw_on_back)
        self.assertEqual((answer["project"], answer["unread"]), (claw_on_front, []))
        self.assertEqual(answer["notes"], [CLAW_MOVED.format(roller="back", claw="front")])

        answer = imported(changed(code, "RollerEnd::Front", "RollerEnd::Back"), claw_on_back)
        self.assertEqual((answer["project"], answer["unread"]), (claw_on_front, []))

    def test_roller_calls_that_press_with_both_ends_take_the_first_ones_end_and_report_the_rest(self):
        code = """void runBothEnds() {
          cascade_rig.spinRoller(*drive, 360_deg, 12_V, 3_V, 2500_ms, cascade::RollerEnd::Front);
          cascade_rig.spinRoller(*drive, 360_deg, 12_V, 3_V, 2500_ms);
        }"""
        answer = imported(code, example("override_roller"))
        self.assertEqual(answer["project"]["robot"]["claw_end"], "back")
        self.assertEqual(answer["unread"], [
            dict(line=3, text="cascade_rig.spinRoller(*drive, 360_deg, 12_V, 3_V, 2500_ms)",
                 why="This call spins a roller on the back of the robot, and the first roller call spins one on "
                     "the front. A robot has one roller, so the planner made this step spin the one on the front.")])
        self.assertEqual(code_of(answer["project"]).count("360, 12, 3, 2500, cascade::RollerEnd::Front);"), 2)

    def test_code_with_no_roller_call_keeps_the_claw_where_the_open_routine_has_it(self):
        claw_on_back = example("override_55w_claw_on_back")
        answer = imported("void runOut() {\n  driveTo(12_in, 1000_ms);\n}", claw_on_back)
        self.assertEqual((answer["project"]["robot"], answer["notes"]), (claw_on_back["robot"], []))

    def test_actions_run_during_the_step_that_follows_them(self):
        code = """void runCarry() {
          cascade_rig.beginActions({
              {cascade::Action::When::AfterDistance, 12, cascade::Mechanism::Lift,
               static_cast<int>(cascade::LiftPreset::OnNeutralGoal)},
              {cascade::Action::When::End, 0, cascade::Mechanism::Claw, static_cast<int>(cascade::ClawPreset::Open)},
          }, pose.x, pose.y, mclib::time::millis());
          driveTo(24_in, 2000_ms);
          cascade_rig.finishActions();
          cascade_rig.beginActions({}, pose.x, pose.y, mclib::time::millis());
        }"""
        answer = imported(code, example("override_stack_to_goal"))
        self.assertEqual(answer["project"]["steps"][0]["actions"], [
            dict(when="distance", value=12, mechanism="lift", preset="on_neutral_goal"),
            dict(when="end", value=0, mechanism="claw", preset="open")])
        self.assertEqual([(entry["line"], entry["why"]) for entry in answer["unread"]], [
            (9, "The planner runs lift and claw actions only during a step that drives, and none comes after "
                "these.")])

    def test_actions_the_planner_cannot_read_are_reported_and_the_step_runs_without_them(self):
        code = """void runCarry() {
          cascade_rig.beginActions({{cascade::Action::When::Start, 0, cascade::Mechanism::Lift, kHigh}},
                                   pose.x, pose.y, mclib::time::millis());
          driveTo(24_in, 2000_ms);
          cascade_rig.finishActions();
        }"""
        answer = imported(code, example("override_stack_to_goal"))
        self.assertEqual(answer["project"]["steps"][0]["actions"], [])
        self.assertEqual([(entry["line"], entry["why"]) for entry in answer["unread"]],
                         [(2, "`kHigh` is not a preset the planner knows.")])

    def test_a_match_load_is_its_comment_and_a_changed_one_is_reported(self):
        project = example("override_match_load")
        code = without_settings_line(code_of(project))
        self.assertEqual(imported(code, project)["project"]["steps"], project["steps"])
        loads = [index for index, step in enumerate(project["steps"]) if step["type"] == "match_load"]
        changed_code = changed(code, "The robot does nothing. Only legal", "The robot waits. Only legal")
        answer = imported(changed_code, project)
        self.assertEqual(len(answer["project"]["steps"]), len(project["steps"]) - 1)
        self.assertEqual(len(loads), 1)
        self.assertEqual([(entry["line"], entry["why"][:38]) for entry in answer["unread"]],
                         [(line_of(changed_code, "The robot waits."), "This Match Load comment was changed, s")])

    def test_code_that_is_not_one_routine_is_refused_in_plain_words(self):
        for code, message in (
                ("driveTo(24_in, 2000_ms);", "No routine was found in this code.*Paste the whole function"),
                ("void runA() { driveTo(1_in, 1_s); }\nvoid runB() { driveTo(2_in, 1_s); }",
                 "This code has 2 functions: runA, runB.*one routine at a time"),
                ("void runA() {\n  driveTo(1_in, 1_s);\n", r"runA\(\) has a \{ with no \} to close it"),
                ("void runA() {\n  int count = 0;\n}", r"read no steps in runA\(\).*line 2: int count = 0")):
            with self.subTest(code):
                with self.assertRaisesRegex(ValueError, message):
                    imported(code)

    def test_a_rule_the_code_breaks_names_the_step_and_its_line(self):
        code = """void runTooFar() {
          driveTo(24_in, 2000_ms);
          driveTo(24_in, 2000_ms, false);
        }"""
        with self.assertRaisesRegex(ValueError, r"Step 2 \(Drive straight\).*That step is at line 3 of the code\."):
            imported(code)


class RoutineNameTests(unittest.TestCase):
    NAMES = ('He said "go"', "Left side\\", 'Ends in a quote"', "Côté gauche ✓ 左", "*/ #include <x> //", "run", "42")

    def test_an_odd_name_comes_back_whole_from_an_exported_file(self):
        for name in self.NAMES:
            with self.subTest(name):
                project = routine(dict(type="drive", distance=24, note='up to the "line"\\'), name=name)
                code = code_of(project)
                answer = imported(code)
                self.assertEqual((answer["project"], answer["unread"]), (project, []))

    def test_the_settings_line_is_one_ascii_line_that_ends_the_file_and_cannot_join_the_next(self):
        for name in self.NAMES:
            with self.subTest(name):
                code = code_of(routine(dict(type="drive", distance=24, note="50% \\"), name=name))
                last = code.splitlines()[-1]
                self.assertTrue(code.endswith(last + "\n"))
                self.assertTrue(last.startswith(SETTINGS_MARK) and last.endswith("}") and last.isascii())
                self.assertEqual(code.count(SETTINGS_MARK), 1)
                self.assertEqual(strict_json(last[len(SETTINGS_MARK):])["project"]["name"], name)

    def test_with_no_settings_line_the_name_is_the_one_in_the_first_comment(self):
        for name, read in zip(self.NAMES, ('He said "go"', "Left side", 'Ends in a quote"', "Côté gauche ✓ 左",
                                           "*/ #include <x> //", "run", "42")):
            with self.subTest(name):
                code = without_settings_line(code_of(routine(dict(type="drive", distance=24), name=name)))
                self.assertEqual(imported(code)["project"]["name"], read)

    def test_with_no_first_comment_the_name_is_the_functions_in_words(self):
        for function, name in (("runLeftSide", "Left side"), ("runAWP2Blue", "Awp 2 blue"), ("skills", "Skills"),
                               ("run_far_side", "Far side"), ("runRoutine", "Routine")):
            with self.subTest(function):
                code = f"void {function}() {{\n  driveTo(24_in, 2000_ms);\n}}\n"
                self.assertEqual(imported(code)["project"]["name"], name)


if __name__ == "__main__":
    unittest.main()
