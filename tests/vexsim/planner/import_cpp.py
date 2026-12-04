"""A routine read back from C++: a file export_cpp.py wrote, or mclib code
written by hand.

The calls in the routine's function are its steps, in the order they run.
The settings line that ends an exported file says what the code does not:
the simulated robot, the field, the conditions and which values were left on
automatic. Where the code still says what the settings line's routine
exported, the settings line's value is kept. Where the code was changed, the
code wins.

Nothing is dropped without a word. The imported routine is exported again
and read back, and every line of the code that the planner would not write
that way is reported: a statement it has no step for, and a value it would
write differently."""
import bisect
import copy
import difflib
import itertools
import json
import math
import re
from typing import Callable, NamedTuple, Optional

from export_cpp import (ACTION_WHENS, NO_POINTS, PLAN_NUMBERS, SETTINGS_MARK, comment_text, function_name,
                        match_load_comment, number, routine_lines)
from geometry import along, bearing, step_end_pose, wrap
from mechanisms import (LOADERS, MATCH_LOAD_PINS, MECHANISM_ENUMS, MECHANISMS, cpp_preset,
                        describe_match_load)
from project import STEP_TYPES, STILL_STEPS, ProjectError, strict_json, track_width_in, validate_project

NUMBER = r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?"
#: The last decimal export_cpp.number() writes
LAST_DECIMAL = 1e-4
#: How much of a long statement the report quotes
LONGEST_TEXT_SHOWN = 240
OPENING, CLOSING = "([{", ")]}"
COMMENT_OR_QUOTED = re.compile(r'//[^\n]*|/\*.*?(?:\*/|\Z)|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])+\'', re.S)
FUNCTION = re.compile(r"\bvoid\s+(\w+)\s*\(\s*(?:void\s*)?\)\s*\{")
#: An if, for, while, else, do or try, whose braces hold statements that may not run once each in order
OWN_BLOCK = re.compile(r"(?:\)|\belse|\bdo|\btry)\s*$")
#: A call that is a whole statement, with or without `auto result =` before it and a namespace or object on it
CALL = re.compile(r"(?:(?:const\s+)?[\w:<>]+\s+\w+\s*=\s*)?(?:\w+\s*(?:::|\.|->)\s*)*(\w+)\s*\(")
ROUTINE_NAME = re.compile(r'\ufeff?\s*// "(.*)", exported from the mclib path planner\.[ \t]*(?:\r?\n|$)')
SETTINGS_LINE = re.compile(r"^[ \t]*" + re.escape(SETTINGS_MARK) + r"(.*)$", re.M)
STEP_HEADER = re.compile(r"\d+\. (?:%s)(?:: (?P<note>.*))?" % "|".join(
    re.escape(info["label"]) for info in STEP_TYPES.values()))
#: What one of each mclib unit is in the planner's unit: (literal suffix, name in mclib::units, how many)
UNITS = dict(
    length=(("in", "inch", 1), ("ft", "foot", 12), ("tile", "tile", 24), ("m", "metre", 1 / .0254),
            ("cm", "centimetre", .01 / .0254), ("mm", "millimetre", .001 / .0254)),
    angle=(("deg", "degree", 1), ("rad", "radian", 180 / math.pi), ("rot", "rotation", 360)),
    time=(("ms", "millisecond", 1), ("s", "second", 1000), ("min", "minute", 60000)),
    voltage=(("V", "volt", 1), ("mV", "millivolt", .001)),
    current=(("mA", "milliampere", 1), ("A", "ampere", 1000)),
    number=(),
)
QUANTITY = re.compile(rf"({NUMBER})(?:(_\w+)|\*(?:mclib::)?(?:units::)?(\w+))?")
REQUIRED = object()
NO_STEP = "The planner has no step for this."
INSIDE_A_BLOCK = ("The planner reads calls that run once each, in order. It does not read inside an if or a loop, so "
                  "the calls in this one were not imported.")
NO_TOP_SPEED = ("This code has a path or a moveToPose() step and no planner settings line. To read their speeds the "
                "planner needs the top speed of the robot in the editor, and it has not measured that robot yet. "
                "Wait until the planner has measured the robot, then import again.")


class Unreadable(Exception):
    """Why the planner cannot read a statement or one of its values."""


class Source:
    """C++ text beside a copy with the insides of its comments and quotes
    blanked, so a brace, comma or semicolon there is not taken for code."""

    def __init__(self, code):
        self.code = code
        self.comments = []
        self.blanked = COMMENT_OR_QUOTED.sub(self._blank, code)
        self.line_starts = [match.end() for match in re.finditer("\n", code)]

    def _blank(self, match):
        text = match.group()
        if text.startswith("/"):
            self.comments.append((match.start(), text))
            return re.sub(r"[^\n]", " ", text)
        return text[0] + " " * (len(text) - 2) + text[-1]

    def line(self, offset):
        return bisect.bisect_right(self.line_starts, offset) + 1


class Piece:
    """A stretch of the code: a statement, or one value in a call or a list.
    `compact` is its code with no space C++ does not need, for comparing."""

    def __init__(self, source, start, end):
        untrimmed = source.blanked[start:end]
        self.source = source
        self.start = start + len(untrimmed) - len(untrimmed.lstrip())
        self.end = max(self.start, end - len(untrimmed) + len(untrimmed.rstrip()))
        self.blanked = source.blanked[self.start:self.end]
        self.compact = re.sub(r"(?<!\w) | (?!\w)", "", " ".join(self.blanked.split()))
        self.line = source.line(self.start)
        text = " ".join(source.code[self.start:self.end].split())
        self.text = text if len(text) <= LONGEST_TEXT_SHOWN else text[:LONGEST_TEXT_SHOWN] + " ..."

    def closes_bracket_at(self, opening):
        return self.blanked[opening:opening + 1] in tuple(OPENING) and \
            closing_bracket(self.blanked, opening) == len(self.blanked) - 1

    def listed(self, opening=0):
        """The values between the bracket at @p opening and the bracket that
        ends the piece, split at its commas. A comma after the last value
        adds none."""
        if not self.closes_bracket_at(opening):
            raise Unreadable(f"`{self.text}` is not a list of values in brackets.")
        values, depth, begin = [], 0, opening + 1
        for at in range(begin, len(self.blanked)):
            char = self.blanked[at]
            if at == len(self.blanked) - 1 or (char == "," and depth == 0):
                values.append(Piece(self.source, self.start + begin, self.start + at))
                begin = at + 1
            depth += (char in OPENING) - (char in CLOSING)
        return values if values[-1].compact else values[:-1]


def has_own_block(piece):
    """Whether the statement is an if, a loop or the like with its statements in braces."""
    opening = piece.blanked.find("{")
    return opening > 0 and bool(OWN_BLOCK.search(piece.blanked[:opening])) and piece.closes_bracket_at(opening)


def closing_bracket(text, opening):
    """Where the bracket at @p opening closes, or None when it never does."""
    depth = 0
    for at in range(opening, len(text)):
        depth += (text[at] in OPENING) - (text[at] in CLOSING)
        if depth == 0:
            return at
    return None


def tidy(value):
    """@p value rounded as export_cpp.number() writes it, a whole number as an int."""
    text = number(value)
    return float(text) if "." in text else int(text)


def quantity(kind, example):
    """Reads a number written in any mclib unit of @p kind, or with no unit,
    as the planner's unit for it."""
    worth = {None: 1}
    for suffix, name, scale in UNITS[kind]:
        worth["_" + suffix] = worth[name] = scale

    def read(piece):
        match = QUANTITY.fullmatch(piece.compact)
        unit = match and (match.group(2) or match.group(3))
        value = float(match.group(1)) * worth[unit] if match and unit in worth else math.nan
        if not math.isfinite(value):
            raise Unreadable(f"`{piece.text}` is not a plain {kind} such as {example}.")
        return tidy(value)
    return read


def flag(piece):
    if piece.compact not in ("true", "false"):
        raise Unreadable(f"`{piece.text}` is not true or false.")
    return piece.compact == "true"


def keeps_moving(piece):
    """The step's Keep moving setting from mclib's exit value: exit = false keeps moving."""
    return not flag(piece)


def floor_volts(piece):
    """Min voltage. mclib takes a negative one as its own default, which is the planner's Automatic."""
    volts = VOLTAGE(piece)
    return None if volts < 0 else volts


def one_of(choices, what):
    def read(piece):
        if piece.compact not in choices:
            raise Unreadable(f"`{piece.text}` is not a {what} the planner knows.")
        return choices[piece.compact]
    return read


def each(read_one):
    def read(piece):
        return [read_one(value) for value in piece.listed()]
    return read


def listed_values(piece, count, what):
    values = piece.listed()
    if len(values) != count:
        raise Unreadable(f"`{piece.text}` is not {what}.")
    return values


def read_point(piece):
    return tuple(PLAIN(value) for value in listed_values(piece, 2, "a point such as {12, -24}"))


def read_section(piece):
    values = listed_values(piece, 6, "a path section: four points, a speed and true or false for reverse")
    return dict(piece=piece, points=[read_point(value) for value in values[:4]], speed_ips=PLAIN(values[4]),
                reverse=flag(values[5]))


def read_action(piece):
    values = listed_values(piece, 4, "an action: when, a value, the mechanism and its preset")
    return {key: read(value) for (key, read), value in zip(ACTION_VALUES, values)}


LENGTH, ANGLE, TIME = quantity("length", "24_in"), quantity("angle", "90_deg"), quantity("time", "1500_ms")
VOLTAGE, CURRENT, PLAIN = quantity("voltage", "12_V"), quantity("current", "1000_mA"), quantity("number", "0.5")
PRESETS = {mechanism: {cpp_preset(mechanism, preset): preset for preset in info["presets"]}
           for mechanism, info in MECHANISMS.items()}
ACTION_VALUES = (
    ("when", one_of({f"cascade::Action::When::{name}": when for when, name in ACTION_WHENS.items()}, "time to act")),
    ("value", PLAIN),
    ("mechanism", one_of({enum: mechanism for mechanism, enum in MECHANISM_ENUMS.items()}, "mechanism")),
    ("preset", one_of({f"static_cast<int>({written})": preset for presets in PRESETS.values()
                       for written, preset in presets.items()}, "preset")),
)
MATCH_LOADS = {" ".join(match_load_comment(load).split()[1:]): load
               for load in (dict(loader=loader, match_load_pin=pin) for loader in LOADERS for pin in MATCH_LOAD_PINS)}
#: How a Match Load comment starts, up to what the Drive Team stands under the Loader. It tells a Match Load
#: comment that was changed from any other comment.
MATCH_LOAD_START = next(words.partition(describe_match_load(load))[0] for words, load in MATCH_LOADS.items())


class Value(NamedTuple):
    """One value of a call: the step setting it is and how to read it. A
    value that is no step setting has no `setting`; it is kept as written
    and compared with what the planner writes there. `left_out` is what a
    value that may be left out means then."""
    setting: Optional[str]
    read: Optional[Callable] = None
    left_out: object = REQUIRED


X, Y, HEADING, RADIUS = Value("x", LENGTH), Value("y", LENGTH), Value("heading", ANGLE), Value("radius", LENGTH)
DIRECTION, LEAD, TIME_LIMIT = Value("direction", PLAIN), Value("lead", PLAIN), Value("timeout_ms", TIME)
KEEP_MOVING, MAX_VOLTS = Value("chain", keeps_moving, False), Value("volts", VOLTAGE, 12)
MIN_VOLTS = Value("min_volts", floor_volts, None)
AS_WRITTEN, AS_WRITTEN_OR_LEFT_OUT = Value(None), Value(None, left_out=None)
#: The end of the robot a roller call spins the roller on. It is no step setting: the robot has its roller on one end
#: and its claw on the other, and the first roller call says which. mclib's default is the back.
ROLLER_END = Value("roller_end", one_of({"cascade::RollerEnd::Front": "front", "cascade::RollerEnd::Back": "back"},
                                        "roller end"), "back")
#: Each call the planner reads: the step it makes, then its values in order. The defaults of values left out are
#: mclib's (include/mclib/control/motion.hpp) and the helpers'.
CALLS = {
    "driveTo": ("drive", Value("distance", LENGTH), TIME_LIMIT, KEEP_MOVING, MAX_VOLTS, MIN_VOLTS),
    "turnToAngle": ("turn", HEADING, TIME_LIMIT, KEEP_MOVING, MAX_VOLTS, MIN_VOLTS),
    "moveToPoint": ("point", X, Y, DIRECTION, TIME_LIMIT, KEEP_MOVING, MAX_VOLTS, AS_WRITTEN_OR_LEFT_OUT, MIN_VOLTS),
    "turnToPoint": ("turn_to_point", X, Y, Value("direction", PLAIN, 1), Value("timeout_ms", TIME, 1000), MIN_VOLTS),
    "boomerang": ("boomerang", X, Y, DIRECTION, HEADING, LEAD, TIME_LIMIT, KEEP_MOVING, MAX_VOLTS,
                  AS_WRITTEN_OR_LEFT_OUT, MIN_VOLTS),
    "curveCircle": ("arc", HEADING, RADIUS, TIME_LIMIT, KEEP_MOVING, MAX_VOLTS, MIN_VOLTS),
    "curveCircleReverse": ("reverse_arc", HEADING, RADIUS, TIME_LIMIT, KEEP_MOVING, MAX_VOLTS, MIN_VOLTS),
    "swing": ("swing", HEADING, DIRECTION, TIME_LIMIT, KEEP_MOVING, MAX_VOLTS, MIN_VOLTS),
    "wallReset": ("wall_reset", X, Y, HEADING, Value("volts", VOLTAGE), TIME_LIMIT, Value("current_ma", CURRENT, 1000)),
    "moveToPose": ("pose", X, Y, DIRECTION, HEADING, LEAD, AS_WRITTEN, AS_WRITTEN, TIME_LIMIT, KEEP_MOVING, MAX_VOLTS),
    "delay": ("wait", Value("wait_ms", TIME)),
    "moveLift": ("lift", Value("lift_preset", one_of(PRESETS["lift"], "lift position")), TIME_LIMIT),
    "setClaw": ("claw", Value("claw_preset", one_of(PRESETS["claw"], "claw position"))),
    "spinRoller": ("roller", AS_WRITTEN, Value("roller_deg", ANGLE), Value("roller_volts", VOLTAGE),
                   Value("press_volts", VOLTAGE), TIME_LIMIT, ROLLER_END),
    "followSections": ("path", AS_WRITTEN, AS_WRITTEN, TIME_LIMIT, Value("volts", VOLTAGE), KEEP_MOVING),
    "planSections": (None, Value("sections", each(read_section)), AS_WRITTEN, AS_WRITTEN_OR_LEFT_OUT,
                     AS_WRITTEN_OR_LEFT_OUT),
    "beginActions": (None, Value("actions", each(read_action)), AS_WRITTEN, AS_WRITTEN, AS_WRITTEN),
    "finishActions": (None,),
}
#: The statements that set the start pose and the settings the code holds: where each number goes
SETTINGS = tuple((re.compile(pattern.replace("N", f"({NUMBER})")), numbers) for pattern, numbers in (
    (r"(?:\w+(?:::|\.|->))*resetOdometry\(\{N,N,N\*mclib::kPi/180\}\)",
     (("start", "x"), ("start", "y"), ("start", "heading"))),
    (r"motion\.slew=\{N,N,\1,\2\}", (("slew", "speed_up_v"), ("slew", "slow_down_v"))),
    (r"follow\.gains\.b=N", (("path_defaults", "ramsete_b"),)),
    (r"follow\.gains\.zeta=N", (("path_defaults", "ramsete_zeta"),)),
    (r"const path_planner::Limits limits\{N,N,follow\.track_width\.in\(\)\}",
     (("path_defaults", "accel_ips2"), ("path_defaults", "cornering_ips2"))),
))


def read_values(name, pieces):
    """(the step settings, the other values as written) of a call to @p name
    with the values @p pieces."""
    kind, *values = CALLS[name]
    fewest = sum(value.left_out is REQUIRED for value in values)
    if not fewest <= len(pieces) <= len(values):
        takes = fewest if fewest == len(values) else f"{fewest} to {len(values)}"
        raise Unreadable(f"The planner reads {takes} values in {name}(), and this has {len(pieces)}.")
    settings, as_written = (dict(type=kind) if kind else {}), []
    for value, piece in itertools.zip_longest(values, pieces):
        if value.setting is None:
            as_written.append(piece)
        else:
            settings[value.setting] = value.left_out if piece is None else value.read(piece)
    return settings, as_written


class Reading:
    """What a routine's function says: its steps in order, the start pose
    and settings it sets, and each line that was not read."""

    def __init__(self, source, function):
        self.source = source
        self.function = function
        self.steps, self.settings, self.unread = [], {}, []
        self.header_note = None
        self.plan_to_follow = None
        self.actions_to_run = None

    def not_read(self, piece, why):
        self.unread.append(dict(line=piece.line, text=piece.text, why=why, code=piece.compact))

    def statement(self, piece):
        try:
            if not self.setting(piece):
                self.call(piece)
        except Unreadable as problem:
            self.not_read(piece, str(problem))

    def setting(self, piece):
        for pattern, numbers in SETTINGS:
            match = pattern.fullmatch(piece.compact)
            if match and self.steps:
                raise Unreadable("The planner reads this only above the first step.")
            if match:
                for (group, key), value in zip(numbers, match.groups()):
                    self.settings.setdefault(group, {})[key] = tidy(float(value))
                return True
        return False

    def call(self, piece):
        match = CALL.match(piece.blanked)
        if not match or match.group(1) not in CALLS or not piece.closes_bracket_at(match.end() - 1):
            raise Unreadable(INSIDE_A_BLOCK if has_own_block(piece) else NO_STEP)
        name = match.group(1)
        settings, as_written = read_values(name, piece.listed(match.end() - 1))
        if name == "beginActions":
            self.drop_actions()
            self.actions_to_run = dict(piece=piece, actions=settings["actions"], as_written=as_written)
        elif name == "finishActions":
            self.drop_actions()
        elif name == "planSections":
            self.drop_plan()
            if not settings["sections"]:
                raise Unreadable("This plan has no sections, so there is no path to drive.")
            self.plan_to_follow = dict(piece=piece, sections=settings["sections"], as_written=as_written[:1],
                                       end_speeds=as_written[1:])
        elif name == "followSections":
            self.follow(piece, settings, as_written)
        else:
            self.add_step(piece.line, piece.text, settings, as_written)

    def follow(self, piece, settings, as_written):
        plan, self.plan_to_follow = self.plan_to_follow, None
        if plan is None:
            raise Unreadable("No path_planner::planSections() comes before it, so the planner does not know the "
                             "path.")
        sections = plan["sections"]
        settings.update(
            curve=[dict(points=section["points"], reverse=section["reverse"]) for section in sections],
            speeds=[dict(speed_ips=section["speed_ips"], reverse=section["reverse"]) for section in sections])
        self.add_step(piece.line, piece.text, settings, plan["as_written"] + as_written,
                      sections=sections, end_speeds=plan["end_speeds"])

    def drop_actions(self):
        if self.actions_to_run:
            self.not_read(self.actions_to_run["piece"], "The planner runs lift and claw actions only during a step "
                                                        "that drives, and none comes after these.")
        self.actions_to_run = None

    def drop_plan(self):
        if self.plan_to_follow:
            self.not_read(self.plan_to_follow["piece"], "No path_planner::followSections() follows this plan, so "
                                                        "the robot never drives it.")
        self.plan_to_follow = None

    def add_step(self, line, text, step, as_written=(), sections=None, end_speeds=()):
        during = dict(piece=None, actions=[], as_written=[])
        if step["type"] in STILL_STEPS:
            self.drop_actions()
        else:
            during, self.actions_to_run = self.actions_to_run or during, None
            step["actions"] = during["actions"]
        self.steps.append(dict(step=step, note=self.header_note, line=line, text=text, as_written=as_written,
                               during=during, sections=sections, end_speeds=end_speeds))
        self.header_note = None

    def comment(self, offset, text):
        words = " ".join(text[2:].split())
        header = STEP_HEADER.fullmatch(words)
        line = self.source.line(offset)
        if header:
            self.header_note = header.group("note") or ""
        elif words == NO_POINTS:
            self.add_step(line, words, dict(type="path", points=[], sections=[], start_handle=None))
        elif words in MATCH_LOADS:
            self.add_step(line, words, dict(type="match_load", **MATCH_LOADS[words]))
        elif words.startswith(MATCH_LOAD_START):
            self.unread.append(dict(line=line, text=words, code=None,
                                    why="This Match Load comment was changed, so the planner cannot tell its "
                                        "Loader and Pin. A Match Load is only this comment."))

    def end(self):
        self.drop_actions()
        self.drop_plan()


def routine_function(source):
    """(name, start, end) of the one function in the code. The start and end
    are just inside its braces."""
    found, at = [], 0
    while match := FUNCTION.search(source.blanked, at):
        end = closing_bracket(source.blanked, match.end() - 1)
        if end is None:
            raise ValueError(f"{match.group(1)}() has a {{ with no }} to close it. Paste the whole function, down "
                             "to its last }.")
        found.append((match.group(1), match.end(), end))
        at = end
    if not found:
        raise ValueError("No routine was found in this code. Import C++ reads one function, such as "
                         "void runLeftSide() { ... }. Paste the whole function, from void to its last }.")
    if len(found) > 1:
        raise ValueError(f"This code has {len(found)} functions: {', '.join(name for name, _, _ in found)}. "
                         "Import C++ reads one routine at a time. Paste only the function you want.")
    return found[0]


def statements(source, start, end):
    """The statements from @p start to @p end, in order. The braces of a
    bare block are passed over, so its statements are read like any other.
    An if, for or while with braces of its own is one statement."""
    text = source.blanked
    pieces, begun, depth, at = [], None, 0, start
    while at < end:
        char = text[at]
        ends_here = char in ";}" or (char == "{" and begun is None)
        if depth == 0 and char == "{" and begun is not None and OWN_BLOCK.search(text[begun:at]):
            at = closing_bracket(text, at)
            pieces.append(Piece(source, begun, at + 1))
            begun = None
        elif depth == 0 and ends_here:
            if begun is not None:
                pieces.append(Piece(source, begun, at))
            begun = None
        elif not char.isspace():
            begun = at if begun is None else begun
            depth = max(0, depth + (char in OPENING) - (char in CLOSING))
        at += 1
    return pieces if begun is None else pieces + [Piece(source, begun, end)]


def read_routine(code):
    """The Reading of the one function in @p code."""
    source = Source(code)
    function, start, end = routine_function(source)
    reading = Reading(source, function)
    parts = [(piece.start, piece) for piece in statements(source, start, end)]
    parts += [(offset, text) for offset, text in source.comments if start <= offset < end and text.startswith("//")]
    for offset, part in sorted(parts, key=lambda part: part[0]):
        if isinstance(part, Piece):
            reading.statement(part)
        else:
            reading.comment(offset, part)
    reading.end()
    return reading


def exports_as(point, written):
    return [number(value) for value in point] == [number(value) for value in written]


def handle_end(anchor, direction, length):
    x, y = along(direction, length)
    return anchor[0] + x, anchor[1] + y


def simplest(value, accepts):
    """@p value rounded to the fewest decimals that @p accepts takes: 90 for
    89.99998 when 90 exports as the same code. None when it takes no
    rounding of @p value and not @p value itself."""
    for candidate in (*(round(value, decimals) for decimals in range(13)), value):
        if accepts(candidate):
            return int(candidate) if candidate == int(candidate) else candidate
    return None


def lengths_reaching(anchor, direction, control):
    """The (shortest, longest) handle from @p anchor in @p direction that
    ends within half of the code's last decimal of @p control. None when no
    handle that way does."""
    shortest, longest = 0, math.inf
    for from_here, to_there, per_inch in zip(anchor, control, along(direction, 1)):
        nearest, farthest = to_there - from_here - LAST_DECIMAL / 2, to_there - from_here + LAST_DECIMAL / 2
        if abs(per_inch) > 1e-12:
            ends = sorted((nearest / per_inch, farthest / per_inch))
            shortest, longest = max(shortest, ends[0]), min(longest, ends[1])
        elif not nearest <= 0 <= farthest:
            return None
    return (shortest, longest) if shortest <= longest else None


def handle_length(anchor, direction, control):
    """The simplest length of a handle from @p anchor in @p direction that
    exports as ending at @p control. None when no length does."""
    reach = lengths_reaching(anchor, direction, control)
    return reach and simplest(sum(reach) / 2,
                              lambda length: exports_as(handle_end(anchor, direction, length), control))


def handle_as_written(anchor, direction, control, written_from):
    """The length of the handle the code has from @p written_from to
    @p control. Where the planner's handle from @p anchor in @p direction can
    end at @p control, it is the simplest length that does."""
    length = handle_length(anchor, direction, control)
    return tidy(math.dist(written_from, control)) if length is None else length


def directions_reaching(anchor, control):
    """(The middle, half the width) of the directions from @p anchor in which
    a handle can end within half of the code's last decimal of @p control."""
    middle = bearing(anchor, control)
    corners = itertools.product(*((value - LAST_DECIMAL / 2, value + LAST_DECIMAL / 2) for value in control))
    return middle, max(abs(wrap(bearing(anchor, corner) - middle)) for corner in corners)


def point_heading(point, handles):
    """The heading at @p point of a path. Each of @p handles is (how far the
    handle is turned from the heading, where the code ends it). It is the
    simplest heading that puts every handle where the code does. Handles the
    code does not have in one line have no such heading, and then it is the
    way the handle before the point lies."""
    reaching = [(wrap(middle - turn), width) for turn, control in handles
                for middle, width in [directions_reaching(point, control)]]
    before = reaching[0][0]
    lowest = max(wrap(middle - before) - width for middle, width in reaching)
    highest = min(wrap(middle - before) + width for middle, width in reaching)
    heading = simplest(wrap(before + (lowest + highest) / 2), lambda facing: all(
        handle_length(point, facing + turn, control) is not None for turn, control in handles))
    if heading is not None:
        return heading
    return point_heading(point, handles[:1]) if len(handles) > 1 else tidy(before)


def travel_turn(section):
    """How far the way the robot travels a section is turned from the way it faces."""
    return 180 if section["reverse"] else 0


def speed_percent(speed_ips, default_percent, top_ips):
    """A section's speed as percent of the top speed, the simplest that
    exports as @p speed_ips. None, the path's default, when the default
    exports as that speed."""
    def exports_as_that_speed(percent):
        return number(percent / 100 * top_ips) == number(speed_ips)
    return None if exports_as_that_speed(default_percent) else simplest(speed_ips / top_ips * 100,
                                                                        exports_as_that_speed)


def path_from_code(curve, speeds, start, default_percent, top_ips):
    """The points, start handle and sections of a path step whose code has
    the Bezier sections @p curve at the speeds @p speeds, driven from the
    pose @p start. The heading at a point is the way its handles lie, turned
    around where the robot reverses."""
    points = []
    for section, following in zip(curve, [*curve[1:], None]):
        *_, before, end = section["points"]
        handles = [(travel_turn(section) + 180, before)]
        if following:
            handles.append((travel_turn(following), following["points"][1]))
        heading = point_heading(end, handles)
        handle_in, *handle_out = (handle_as_written(end, heading + turn, control, end) for turn, control in handles)
        points.append(dict(x=end[0], y=end[1], heading=heading, handle_in=handle_in,
                           handle_out=handle_out[0] if handle_out else None))
    written_start, first_control = curve[0]["points"][:2]
    return dict(points=points,
                start_handle=handle_as_written(start[:2], start[2] + travel_turn(curve[0]), first_control,
                                               written_start),
                sections=[dict(reverse=speed["reverse"],
                               speed_percent=speed_percent(speed["speed_ips"], default_percent, top_ips))
                          for speed in speeds])


#: The step settings given by each thing the code says that is no step setting itself. A roller's end gives none.
GIVES = dict(curve=("points", "start_handle"), speeds=("sections",), roller_end=())


def step_from_code(said, start, default_percent, top_ips):
    """The step that code saying @p said gives by itself, driven from the pose @p start."""
    step = {key: value for key, value in said.items() if key not in GIVES}
    if "curve" in said:
        step.update(path_from_code(said["curve"], said["speeds"], start, default_percent, top_ips))
    return step


def paired(steps, exported_steps):
    """For each step of the code, which step of the settings line it came
    from, or None for one the code added. Steps that still say the same pair
    up first; between those, changed steps of one kind pair up in order."""
    def keys(group):
        return [json.dumps(step, sort_keys=True) for step in group]
    pairs = [None] * len(steps)
    matcher = difflib.SequenceMatcher(None, keys(steps), keys(exported_steps), autojunk=False)
    for change, start, end, exported_start, exported_end in matcher.get_opcodes():
        if change in ("equal", "replace"):
            for at, exported_at in zip(range(start, end), range(exported_start, exported_end)):
                if steps[at]["type"] == exported_steps[exported_at]["type"]:
                    pairs[at] = exported_at
    return pairs


def imported_step(said, start, exported, kept, default_percent, top_ips):
    """The step for code that says @p said, driven from the pose @p start.
    @p kept is the settings line's step it came from and @p exported what
    that step's own code says; both are None for a step the code added. With
    nothing changed in the code the step is @p kept whole. Otherwise only
    what the code changed comes from the code, so what was automatic and was
    left alone stays automatic."""
    if kept is not None and said == exported:
        return kept
    from_code = step_from_code(said, start, default_percent, top_ips)
    if kept is None:
        return from_code
    step = dict(kept)
    for key, value in said.items():
        if key not in exported or exported[key] != value:
            step.update((setting, from_code[setting]) for setting in GIVES.get(key, (key,)))
    return step


def imported_steps(project, records, pairs, reference, exported_records, top_ips):
    """The step for each of the code's @p records, in order. Each is worked
    out from where the steps before it leave the robot."""
    track = track_width_in(project["robot"])
    pose = tuple(project["start"][key] for key in ("x", "y", "heading"))
    steps = []
    for record, pair in zip(records, pairs):
        exported, kept = (None, None) if pair is None else (exported_records[pair]["step"], reference["steps"][pair])
        step = imported_step(record["step"], pose, exported, kept, reference["path_defaults"]["speed_percent"],
                             top_ips)
        steps.append(dict(step, note=note_for(record["note"], kept)))
        pose = step_end_pose(step, pose, track)
    return steps


def note_for(header_note, kept):
    """The step's note: the one in its header comment, or with no header the
    settings line's. A header that says what the settings line's note
    exported as keeps that note whole."""
    kept_note = kept["note"] if kept else ""
    return kept_note if header_note in (None, comment_text(kept_note)) else header_note


def name_from(function):
    """runLeftSide as "Left side"."""
    words = re.findall(r"[A-Z]?[a-z]+|[A-Z]+(?![a-z])|\d+", re.sub(r"^run(?=[A-Z0-9_])", "", function))
    return " ".join(words).capitalize() or function


def routine_name(code, function, exported_name):
    """The name on the first line of an exported file, else the function's
    name in words. Where the code still has what the settings line's name
    @p exported_name exported as, it is that name whole."""
    named = ROUTINE_NAME.match(code)
    if named:
        said = named.group(1)
        return exported_name if exported_name is not None and said == comment_text(exported_name) else said
    still_named = exported_name is not None and function == function_name(exported_name)
    return exported_name if still_named else name_from(function)


OTHER_END = dict(front="back", back="front")


def roller_end_said(records):
    """The end of the robot the code's first roller call has the roller on.
    None when the code has no roller call."""
    return next((record["step"]["roller_end"] for record in records if "roller_end" in record["step"]), None)


def claw_moved(roller_end, claw_end_before):
    """What to say when the code's first roller call puts the claw on another
    end of the robot than it was on."""
    if roller_end in (None, OTHER_END[claw_end_before]):
        return []
    return [f"The first roller call in the code spins a roller on the {roller_end} of the robot, so the planner "
            f"moved the claw to the {OTHER_END[roller_end]}."]


def read_back(project, top_ips, plans=None):
    """The Reading of the planner's own export of @p project."""
    reading = read_routine("\n".join(routine_lines(project, top_ips, plans)))
    if len(reading.steps) != len(project["steps"]):
        raise ValueError("The planner could not read back its own export of this routine. That is a mistake in "
                         "the planner, not in your code.")
    return reading


def is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def is_plan(value):
    return isinstance(value, dict) and set(value) == set(PLAN_NUMBERS) and all(map(is_number, value.values()))


def settings_held(lines):
    """(The project, the top speed, the plans) in the code's settings
    @p lines, of which there must be one. Raises ValueError with what is
    wrong with it."""
    if len(lines) > 1:
        raise ValueError(f"The code has {len(lines)} of them")
    try:
        settings = strict_json(lines[0])
    except json.JSONDecodeError as problem:
        raise ValueError("It is cut short, or is not what the planner wrote") from problem
    if not isinstance(settings, dict) or set(settings) != {"top_speed_ips", "project", "plans"}:
        raise ValueError("It does not hold top_speed_ips, project and plans")
    project, top_ips, plans = validate_project(settings["project"]), settings["top_speed_ips"], settings["plans"]
    if not is_number(top_ips) or top_ips <= 0:
        raise ValueError("Its top_speed_ips is not a speed")
    if plans is not None and not (isinstance(plans, list) and len(plans) == len(project["steps"])
                                  and all(plan is None or is_plan(plan) for plan in plans)):
        raise ValueError("Its plans are not one plan or null for each step")
    return project, top_ips, plans


def exported_routine(code):
    """What the settings line of an exported file holds: (the project, the
    top speed its speeds were written with, the Reading of its own export).
    None when the code has no settings line."""
    lines = SETTINGS_LINE.findall(code)
    if not lines:
        return None
    try:
        project, top_ips, plans = settings_held(lines)
        return project, top_ips, read_back(project, top_ips, plans)
    except ValueError as problem:
        raise ValueError("The planner's settings line at the end of this code cannot be used. "
                         f"{str(problem).rstrip('.')}. It may have been changed by hand. Delete that whole line to "
                         "import from the code alone, or export the routine again.") from problem


def written_differently(pieces, planner_pieces, line, text):
    """What to report for each value the code has as written that the
    planner writes another way, or not at all."""
    for piece, planner_piece in itertools.zip_longest(pieces, planner_pieces):
        if piece and planner_piece and piece.compact != planner_piece.compact:
            yield dict(line=piece.line, text=piece.text, why=f"The planner writes `{planner_piece.text}` here.")
        elif piece and not planner_piece:
            yield dict(line=piece.line, text=piece.text, why="The planner leaves this value out.")
        elif planner_piece and not piece:
            yield dict(line=line, text=text, why=f"The planner also writes `{planner_piece.text}` in this step.")


def settings_not_held(record, planner_record, exported_record):
    """What to report for each step setting the code gives that the imported
    step exports as something else. A setting the code still has as the
    settings line's routine exported it is that routine's, automatic if it
    was automatic, and is not reported. A path's sections are reported one
    by one, not here."""
    said, planner_said = record["step"], planner_record["step"]
    exported_said = exported_record["step"] if exported_record else {}
    changed = {key for key, value in said.items()
               if key not in GIVES and value != planner_said.get(key)
               and (key not in exported_said or value != exported_said[key])}
    if "actions" in changed:
        actions, planner_actions = record["during"]["piece"], planner_record["during"]["piece"]
        yield dict(line=actions.line, text=actions.text,
                   why=f"The planner writes these actions as `{planner_actions.text}`." if planner_actions
                   else "The planner writes no actions for this step.")
    if changed - {"actions"}:
        yield dict(line=record["line"], text=record["text"],
                   why=f"The planner writes this step as `{planner_record['text']}`.")


def other_roller_end(record, planner_record):
    """What to report for a roller call that has the roller on the other end
    of the robot than the code's first roller call. The robot follows the
    first."""
    end, first = record["step"].get("roller_end"), planner_record["step"].get("roller_end")
    if end != first:
        yield dict(line=record["line"], text=record["text"],
                   why=f"This call spins a roller on the {end} of the robot, and the first roller call spins one "
                       f"on the {first}. A robot has one roller, so the planner made this step spin the one on the "
                       f"{first}.")


def not_held(record, planner_record, exported_record):
    """What the code says about a step that the imported step cannot hold.
    @p planner_record is the imported step exported again. The speeds at a
    path's ends come from its plan, which only the settings line's own export
    @p exported_record has."""
    line, text = record["line"], record["text"]
    yield from settings_not_held(record, planner_record, exported_record)
    yield from other_roller_end(record, planner_record)
    yield from written_differently(record["during"]["as_written"], planner_record["during"]["as_written"], line, text)
    yield from written_differently(record["as_written"], planner_record["as_written"], line, text)
    yield from written_differently(record["end_speeds"], exported_record["end_speeds"] if exported_record else (),
                                   line, text)
    for section, planner_section in zip(record["sections"] or (), planner_record["sections"] or ()):
        if any(section[key] != planner_section[key] for key in ("points", "speed_ips", "reverse")):
            yield dict(line=section["piece"].line, text=section["piece"].text,
                       why=f"The planner makes this section `{planner_section['piece'].text}`. A path starts "
                           "where the step before it ends, facing the way the robot faces, and has one heading "
                           "at each point.")


def numberless(code):
    return re.sub(NUMBER, "0", code)


def unread_statements(reading, planner_read):
    """The code's statements that were not read and that the planner does not
    write itself. For one the planner writes with other numbers, the reason
    is what the planner writes."""
    own = {entry["code"]: entry["text"] for entry in planner_read.unread}
    with_other_numbers = {numberless(code): text for code, text in own.items()}
    for entry in reading.unread:
        if entry["code"] not in own:
            planner_text = entry["why"] == NO_STEP and with_other_numbers.get(numberless(entry["code"]))
            yield dict(entry, why=f"The planner writes `{planner_text}` here." if planner_text else entry["why"])


def with_line(problem, records):
    """A rule the imported routine breaks, with the line of the code its step is at."""
    if problem.step is None:
        return ValueError(str(problem))
    return ValueError(f"{str(problem).rstrip('.')}. That step is at line {records[problem.step]['line']} of the "
                      "code.")


def import_routine(code, base_project, top_speed_ips=None):
    """The routine the C++ @p code runs, as a checked project.

    With no settings line in the code, the robot, field, conditions and
    gains are @p base_project's, and @p top_speed_ips turns a path's speeds
    into percent. The code's first roller call says which end of the robot
    the claw is on. Returns the project, the lines that were not read (line,
    text and why), notes on what the code changed about the robot, whether
    the code had a settings line, and the function's name. Raises ValueError
    when the code holds no routine or the routine breaks a rule."""
    reading = read_routine(code)
    exported = exported_routine(code)
    reference, top_ips, export_read = exported or (validate_project(base_project), top_speed_ips, None)
    if not reading.steps:
        first = f" The first line it could not read is line {reading.unread[0]['line']}: " \
                f"{reading.unread[0]['text']}" if reading.unread else ""
        raise ValueError(f"The planner read no steps in {reading.function}(). It reads mclib calls such as "
                         f"driveTo(24_in, 2000_ms).{first}")
    if top_ips is None and any(record["sections"] or record["step"]["type"] == "pose" for record in reading.steps):
        raise ValueError(NO_TOP_SPEED)
    exported_records = export_read.steps if exported else []
    pairs = paired([record["step"] for record in reading.steps], [record["step"] for record in exported_records])
    project = copy.deepcopy(reference)
    project["name"] = routine_name(code, reading.function, reference["name"] if exported else None)
    roller_end = roller_end_said(reading.steps)
    if roller_end:
        project["robot"]["claw_end"] = OTHER_END[roller_end]
    for group, values in reading.settings.items():
        was = export_read.settings.get(group, {}) if exported else {}
        project[group].update({key: value for key, value in values.items() if was.get(key) != value})
    project["steps"] = imported_steps(project, reading.steps, pairs, reference, exported_records, top_ips)
    try:
        project = validate_project(project)
        planner_read = read_back(project, top_ips)
    except ProjectError as problem:
        raise with_line(problem, reading.steps) from problem
    unread = list(unread_statements(reading, planner_read))
    for record, planner_record, pair in zip(reading.steps, planner_read.steps, pairs):
        unread += not_held(record, planner_record, None if pair is None else exported_records[pair])
    return dict(project=project, settings_line=exported is not None, function=reading.function,
                notes=claw_moved(roller_end, reference["robot"]["claw_end"]),
                unread=[dict(line=entry["line"], text=entry["text"], why=entry["why"])
                        for entry in sorted(unread, key=lambda entry: entry["line"])])
