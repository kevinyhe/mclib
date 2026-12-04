# Path planner

Plan an autonomous routine on the field, see the speeds mclib plans for it,
run it in the vexsim physics simulator with mclib's real C++ motion code,
and write it into your robot project as C++.

```sh
../vexsim/.venv/bin/python tests/vexsim/planner/server.py --vexsim ../vexsim
```

Open http://127.0.0.1:8765. The server listens on 127.0.0.1 only.

You need `g++`, npm, and [vexsim](https://github.com/kevinyhe/vexsim) next to
mclib, set up once:

```sh
git clone https://github.com/kevinyhe/vexsim ../vexsim
cd ../vexsim
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
npm install --no-save three@0.160.0
```

vexsim comes with the Override field shapes, cut from
[VEX's field CAD](https://content.vexrobotics.com/docs/2026-2027/override/files/v5rc-override-fieldcad.zip).
The server checks all of this at start and prints what is missing and the
command that fixes it.

The first launch compiles mclib in the background. That takes 1 to 2 minutes.
Measuring the simulated robot then takes a few seconds. The status pill at
the top right says what is happening, and **Activity** lists each stage with
its time. Later launches reuse the build until the C++ or vexsim changes.

| Option | Effect |
| --- | --- |
| `--vexsim PATH` | the vexsim checkout (default `../vexsim`) |
| `--port NUMBER` | port on 127.0.0.1 (default 8765) |
| `--output DIR` | where runs and the compiled library are kept (default `bin/path-planner`) |
| `--no-prepare` | do not compile and measure at launch; the first plan or run does it |
| `--parallel-runs N` | runs simulated at once (default: a third of the CPU's threads, 8 on 24). Each run holds about 400 MB. |

## First run

1. Click three places on the field. Each click adds a point to the path.
2. The path turns into colours: that is mclib's planned speed, blue slow and
   red fast. The step shows the planned time and top speed.
3. Press **Run simulation** (or Ctrl+Enter). Every step runs, and each one
   shows how far it ended from its target. The run stops early only when a
   step breaks a game rule.
4. Press play, or drag the time bar, to watch the simulated robot.

No setting has to change before the first run.

You can press **Run simulation** again while runs are going. Each run is its
own process, and up to `--parallel-runs` of them go at once, with 4 more
waiting. The page shows the newest one; pick another under Playback. Cancel
stops the run on screen.

## The page

| Part | What it does |
| --- | --- |
| Top bar | name, New, Open, Save, Examples (a menu with each example's description), Undo, Redo, Mirror (left ↔ right or front ↔ back), Import C++, Export C++, status, ? for help, Run many, Run. Short messages such as "Saved" or "Mirrored" show at the bottom of the field for a few seconds. |
| Routine (left) | the start pose and the steps in order, with each step's label in full, its plan or result, and its lift and claw actions. **Add a step** opens a list of step types with a search box: type part of a name, then Enter adds the first match after the selected step. Drag a step to move it. Its ⋯ button duplicates, moves or deletes it. |
| Activity (left) | each stage of the current job with its time, then a log of what happened. With a robot log open, its name, its start time and how far it got from the run. |
| Field (centre) | the routine on a 144 in field. Drag to edit. Top view, or on the Override field a 3D view. **Robot log…** draws a log from your robot. |
| Playback | play, playback speed, which run to show, which run to compare with. Under them, a timeline with one block per step, from when the step started to when it ended (red underline: it broke a rule), diamonds where lift and claw actions ran, and a dashed red line at 15 s, when autonomous ends. Click or drag on it to move playback; clicking a block also selects that step. Before a run it shows the selected path's plan. When the routine has changed since the run shown, **Open its routine** puts the routine that run used back in the editor; Ctrl+Z goes back to yours. |
| Graph | hidden until you pick a tab: Speed (planned and simulated), Voltage, Heading, Odometry error, or Lift and claw (claw height, the height the lift was sent to and the jaw gap, on the Override robot). Its time axis lines up with the timeline above it. Click it to jump there. Hide closes it again. |
| Step tab (right) | the selected step's settings, its plan, and what it did in the last run. Each setting has its name on the left and its value on the right, with the unit inside the box. **Automatic** (or **Default**) next to a value means the planner works it out; click it to set your own. Lift and claw actions show one line each; click one to edit it. |
| Robot & settings tab | drivetrain, traction wheels, odometry sensors, start pose, the other robots on the Override field, path defaults, simulated battery, grip and how far off the start the robot is placed, PID gains |
| Telemetry tab | every recorded value at the playback time: position, speeds, controller, motors, sensors |
| Run many tab | run the routine many times with the start and conditions changed, and see how the runs spread |

## Paths

A path is a chain of curves from where the robot is to each point in turn.
The part between two points is a section.

- **Heading** at a point is the way the robot faces there. Automatic follows
  the line from the point before to the point after.
- **Curve handles** set the heading and how wide the curve is. Select a point
  to show them, then drag. Double-click a point to put both back on automatic.
- **Speed limit** is per section, as a percentage of the robot's top speed.
  Sections without one use the default under Robot & settings (70%).
- **Reverse** backs up along a section. The robot stops where the direction
  changes, then drives the next section the other way.
- Click the selected path's line to insert a point. Right-click a point, or
  select it and press Delete, to remove it.

mclib's trajectory planner plans each run of sections with the same speed
limit and direction, with 60 in/s² acceleration and 60 in/s² cornering. The
robot follows the plan with RAMSETE (`b` = 50, `zeta` = 0.7), then turns to
the final heading and settles on the last point. A path that doubles back on
itself cannot be planned; the message says which section and what to change.

## Other steps

Drive straight, turn to heading, turn to face a point, drive to a point,
drive to a pose (boomerang), drive to a pose on a curve, arc, reverse arc,
swing turn and wall reset. Each one calls the mclib function named next to
its title. Drag its target or its round heading knob on the field, or type
the values. A wall reset must be the last step. On the open floor there are
no walls, so it locks the motors to make them stall.

Drive to a pose on a curve calls `moveToPose()`. mclib plans a curve that
leaves along the robot's heading and arrives along the target heading, each
end straight for Lead times the distance, and follows it with RAMSETE like a
path, with the Path settings' speed limit, acceleration, cornering, `b` and
`zeta`. The field draws that curve. A target behind the robot, or one the
curve would have to fold back to reach, is refused; turn first or lower the
Lead. Export C++ writes the same call with `path_planner::poseLimits()`.

On a game field the robot pushes on the real wall, and `wallReset()` only
counts a stall when the motors draw the stall current and turn slower than
5 RPM. The step's defaults are 3 V and 1000 mA, which hold the Override
robot still on the wall at 1.36 A a motor. From 4 V up its wheels slip on
the tiles, its motors turn at 98 RPM at 6 V, and the wall is never found.
If a robot's wheels slip, lower the step's Max voltage until they stop, and
set the stall current under what the motors draw then.
[override_wall_reset.json](examples/override_wall_reset.json) pushes at 2 V,
where the motors draw 0.91 A, with the stall current at 800 mA. A
wall fixes the heading and the coordinate across it. It says
nothing about the coordinate along it, so set that one to what odometry
already has.

**Wait** does nothing for its time, 10 ms to 120 s, and exports as
`pros::delay()`. The drive stays as the last step left it. Use it to wait
for the Driver Controlled Period before a Match Load.

## Time limit, Max voltage and Min voltage

Every drive step has these under **Limits**:

- **Time limit** ends the motion when it runs out, even short of the
  target, and the next step starts. The robot is often still moving then:
  a 30 in drive cut off at 0.30 s on the six-motor drive says "The motion
  ended with the robot at 50.3 in/s. It braked to a stop 0.21 s and 5.4 in
  later."
- **Max voltage** caps the drive voltage. 12 V is full power.
- **Min voltage** is the motion's `min_speed`, the least voltage the drive
  gets so it does not stall short of the target. Automatic leaves it to
  mclib, which uses 1.5 V and only while a step keeps moving into the next
  one, except in `turnToPoint()`, which always uses it. A number applies it
  for the whole motion, except in `turnToAngle()` and `swing()`, which only
  use a floor while they keep moving. 0 turns it off. On a step that stops,
  too high a floor keeps the robot from settling: with 6 V a 24 in drive
  rocked about 3 in either way across its target until its time limit.

## Speed-up and slow-down

**Speed-up and slow-down** in the robot settings are mclib's slew limits:
how many volts a drive step may raise or lower the drive voltage each
10 ms. The default, 1 V, takes 0.12 s from 0 to 12 V. On the Override
robot that spins the wheels at launch: the wheels push about 53 N against
about 52 N of grip (2.75 in omnis, 0.84 static and 0.68 sliding, from a
VEX forum pull test). The centre of mass is 0.78 in behind the middle, so
launching forward the front wheels carry only 4.9 N each and slip. A 12 V
start in the middle of the field overcounts on the drive encoders by
4.50 in forward and 2.48 in backward. At 0.3 V per 10 ms, 0.4 s from 0 to
12 V, it overcounts 0.19 in forward and 0.02 in short backward.
The Override examples use 0.3 V. The roller step sets the drive voltage
itself and is not limited. **Export C++** sets the same limits in
`motionConfig().slew`.

## Keep moving into the next step

By default every step stops and settles, then the planner waits 0.3 s
before the next one. Tick **Keep moving into the next step** (under **When
it ends**) to chain a step into the next:

- The step runs with `exit = false`. It ends as soon as the robot reaches or
  passes its target, with the drive still powered, and the next step starts
  at once. There is no 0.3 s pause.
- A path that keeps moving into another path carries its speed across the
  join. The first path ends at the fastest speed the second can start at,
  and the second starts at the speed the first reached. The plan card shows
  both. Where the direction flips at the join, the robot stops there.
- A path that keeps moving has no final turn or settle, so its automatic
  time limit is the planned time plus 0.5 s.
- Any other step after it starts from whatever speed the robot has.

Not allowed on turn to face a point (`turnToPoint()` has no `exit` option),
on a wall reset, or on the last step. A chained step is checked where it
hands off: position against the usual limit, heading only for turns, swings
and arcs, and no Stopped check. Export C++ writes `false` for `exit`, and
the join speeds for chained paths.

## Fields

**Field** on the Robot & settings tab picks what the robot drives on:

| Field | What is there |
| --- | --- |
| Override (2026-27) | walls, Goals, Toggles, Loaders, Pins and Cups. New routines start here. |
| Open floor, no walls | nothing. Files saved before fields existed open with this. |

On a field the robot stops against what it hits, and the drive motors feel
it: current rises and the wheels slow. Each hit is listed under its step,
for example "Hit the red left Goal at (21, -47) 1.07 s into the step, peak
66 N, drive current up to 2.2 A."

The Override field follows the Game Manual version 2.0 (3 September 2026).
Coordinates: red's Alliance Station is at the bottom (-Y). The left Toggle's
axle is at (0, -71.45), 1.25 in behind the inside face of red's wall, as in
VEX's field CAD. New routines start at (0, -61.7) facing
+Y, the robot's back 1 in off that wall, so the roller's flaps are 0.25 in
in front of the left Toggle and do not touch it.

## Traction wheels

**Traction wheels** on the Robot & settings tab picks which driven wheels
are traction wheels. The rest stay omnis.

| Choice | Wheels |
| --- | --- |
| None | omnis on every corner |
| The middle wheel each side | the middle pair on a 6-wheel drive (the 6-motor drivetrains only) |
| Every driven wheel | all of them |

Omnis roll sideways freely. Traction wheels grip sideways as hard as they
grip forward (0.81 static, 0.66 sliding), so the robot slides less in
turns but turns slower: the wheels at the ends have to scrub sideways to
turn it. vexsim measured the 6-motor drive in a 12 V / 7 V curve: it slid
sideways at 30 in/s on omnis, 6 in/s with middle traction wheels and 1 in/s
with all traction, and turned at 155, 94 and 38 °/s. Changing the setting
measures the robot again, once. The exported C++ says which wheels were
traction wheels in its "Simulated on" line.

## Other robots

On the Override field, **Other robots** on the Robot & settings tab puts
the partner's robot and up to two opponents' robots on the field, so you
can check your routine does not hit them. **Add partner** and **Add
opponent** place one opposite your robot; drag it on the field to move it,
and its knob to turn it.

Each is a box the size you give it (6 to 24 in each way, 6 to 50 in tall,
2 to 40 lb) on a drivetrain from the list, with traction wheels if you
pick them. It has no lift or claw, and no bumpers. Your robot, the Pins and
Cups, the walls and the Goals all hit it. It holds still with its motors
braking, as teams set them in autonomous. **Draw path**, then clicks on the
field, give it a path; right-click a point to delete it. With a path, it
waits for **Starts driving at**, then follows the path from where it really
is (pure pursuit, 12 in ahead) at its **Drive voltage**, slows to 3 V over
the last 24 in, and brakes 2 in from the end or once past it.

A braking robot on omnis rolls away sideways when pushed and resists a push
from the front. In vexsim, the Override robot driving at 8 V for 2 s pushed
a 15 lb robot 35 in head-on and 49 in from the side.

When your robot hits one, the step says so as for a wall: "Hit the partner
robot at (6, -48) 0.45 s into the step, peak 72 N, drive current up to
2.3 A." That was the Override robot driving 12 in into a parked 12 in
partner, which it pushed 4.8 in. If a hit stopped your robot short, the
hint names that robot.
The run's summary says where each other robot ended up and whether it
finished its path. A robot that starts inside a Goal, a stack, a wall or
another robot is refused before the run, by name. The exported C++ lists
the other robots in its header; it does not drive them.

## The Override robot: cascade lift, pneumatic claw and Toggle roller

On the Override field the robot is vexsim's cascade robot, built like the
Override robots teams have published:

- a bite: a round notch cut into the front of the frame, between the front
  wheels. A Goal or a stack the robot drives onto slides into it, and its
  round back stops the Goal's middle right under the claw. It replaces the
  sloped standoffs the robot had before;
- a five-stage cascade lift behind the bite, standing on the frame, as on
  [55885X](https://github.com/Jim-Ox/55885X-Inquisitors-2026-2027-VEX-Override-Code),
  [6104M](https://github.com/k1nguy3n/6104M-Monsoon-VEX-Override-2026-2027) and
  [569C](https://github.com/daydayparker/VexOverride569C), with rubber bands
  pulling it up as on
  [1862X](https://github.com/ShadowKingYT444/Goofy_Goobers_code_OVERRIDE).
  Three 11 W green motors turn a 1.0 in drum through 48:72 gears. The drum
  winds string that lifts the first stage, and string between the stages
  makes each one move as far on the one below, so the carriage moves five
  times as far as the first stage. Each stage travels 8.02 in, so the
  robot starts 17.9 in tall, under SG1's 18 in, and reaches 50 in. It goes
  from fully down to fully up in 1.17 s at 12 V; the robot's owner
  measured about 1.2 s. The strings stretch: holding, the claw sits about 0.25 in under
  where the wound string alone would put it;
- a pneumatic claw on the top stage, over the middle of the bite, as on
  1862X and [Cosmic Electrons](https://github.com/CyrusKuhlmann/CE_OVERRIDE).
  Its V-shaped jaws are 4.4 in apart open and 3.1 in closed. Each jaw has a
  bottom band, a recess and a top band. On a stack (a Pin standing in a
  Cup) the bottom band presses on the Cup below its rim and the top band on
  the Pin above its flange, with the ridge where they meet in the recess,
  as on the owner's robot. A lone Cup is held by the bottom bands. A lone
  Pin hangs with its flange on the bottom bands and the top bands squeeze
  it, which is how the preload starts. A Pin standing alone on the floor is
  too thin where the bands reach. A 12 mm piston closes the jaws in 130 ms
  and opens them in 160 ms, 59 N a jaw at 100 psi. It uses no motor. In a
  full-voltage spin a held stack tilts under 2.5°;
- a roller across the back of the robot, its axle 13.5 in up and 1.75 in
  in from the frame's back, with two rubber flaps on each side whose tips
  reach 2.5 in from the axle, 0.75 in behind the frame. One 11 W green
  motor turns it through 12:36 chain, about 67 rpm at 12 V. Each flap that
  sweeps up behind the robot turns a Toggle one face, its top toward the
  wall;
- a drive of four 11 W blue motors on 2.75 in omnis at 450 rpm, 14 lb in
  all with its centre of mass 3.5 in up, as the owner gave them, and one
  sprung 2 in tracking wheel at the centre that measures sideways travel.
  The planner's Override robot uses it with the drive encoders. The drive,
  the frame's size, the weight and the end the claw is on can be changed:
  see [Another drive, frame, weight or claw end](#another-drive-frame-weight-or-claw-end).

The 3D view draws it like an FRC robot: a boxy frame with bumpers around
its outline and into the bite, and the wheels hidden inside. The bumpers
are the outside 1 in of the frame, not extra collision. Every piece in the
3D view is the piece vexsim collides with, the same size and moved the
same way: the fixed stage stands on the frame, each stage on the one
below, the carriage between the top stage's rails, the plate on the
carriage, the jaws on the plate, and the roller and its flaps on two
posts at the back, turned as vexsim turns them.

The robot is 15.75 in long with the flaps, 12.5 in wide and 17.9 in tall at
the start.
vexsim's `vexsim/cascade.py` builds it and lists its sources, its guesses
and the choices the robot's owner made. The lift is an mclib
`PresetPositionMechanism` and the claw a valve, both in
[cascade_helpers.hpp](cascade_helpers.hpp). The simulator runs that file,
and **Export C++** copies it.

### Another drive, frame, weight or claw end

**Robot & settings** changes the cascade robot. The frame, weight and claw
settings show once the Drivetrain is one of the two cascade drives.

| Setting | Choices | What it changes |
| --- | --- | --- |
| Drivetrain | Override cascade robot: 4 motors, 450 RPM, 2.75 in wheels (44 W) | two wheels a side, one 11 W motor each |
| | Override cascade robot, 55 W: four 11 W and two 5.5 W, 450 RPM, 2.75 in wheels | three wheels a side; an 11 W motor on each front and back wheel and a 5.5 W motor on each middle wheel. Both drives top out at 64.4 in/s |
| Frame length | 12 to 18 in, 15 at first | the claw and lift stay at their end of the frame and the roller at the other. The axles stay 2.25 in in from the ends |
| Frame width | 11 to 18 in, 12.5 at first | the wheels stay 0.5 in inside the sides, so the track width is 1 in less than the frame. The roller's posts move out with the sides |
| Weight | 11 to 20 lb, 14 at first | weight over or under 14 lb is frame, 1.8 in up: 20 lb puts the centre of mass 3.0 in up, 11 lb puts it 4.0 in up |
| Claw is on the | Front or Back | which end a positive drive distance moves toward |

The simulator measures kS, kV, top speed and track width again for each
drive, frame and weight, once, and keeps the result. The claw end does not
change them.

With the claw on the back the roller is on the front, and the robot's
heading points the roller: at 0° the roller faces +Y. The robot backs onto a
stack or a Goal, so those drives have negative distances, and **Turn to
face a point** takes Backward to aim the claw. It drives forward onto the
wall to turn a Toggle. The roller step's drive then pushes forward, and
Export C++ writes `cascade::RollerEnd::Front` in the `spinRoller()` call.
The page and the 3D view draw the robot turned around. The stack-to-Goal
example run this way, every drive negated from a start heading of 180°, ends
each step at the same time as with the claw on the front.
[override_55w_claw_on_back.json](examples/override_55w_claw_on_back.json)
turns the left Toggle on the 55 W drive with a 16 x 13.5 in, 15 lb frame and
the claw on the back.

The roller's flaps reach 0.75 in past the frame, so a frame over 17.25 in
starts longer than 18 in and the first step reports SG1. A longer frame at
an old start pose can start inside the wall. The run is refused and names
the wall: move the start pose. The examples start 1 in off the wall: at
y = -61.7 for the 15 in frame and y = -61.2 for a 16 in one.

Only the two cascade drives take a frame size and a weight. On the other
drivetrains the Override robot keeps the size vexsim gives that drive, and a
routine file that sets a frame or weight on one is refused.

| Lift preset | Claw height | Use |
| --- | --- | --- |
| Down | 6.62 in | grip a stack standing on the floor, level with its ridge |
| Off the floor | 7.12 in | lift a stack taken from a Loader 0.5 in before backing out, so the Cup does not drag on the foam and tip; at 0.98 in the claw's top hits a raised Loader's tube |
| Over a Neutral Goal | 15.97 in | carry a stack over a Neutral Goal's Pin |
| On a Neutral Goal | 12.58 in | the held Cup sits on a Neutral Goal's Pin |
| Over a stack on a Neutral Goal | 22.66 in | carry a stack over a stack already on a Neutral Goal |
| On a stack on a Neutral Goal | 19.27 in | the held Cup sits on that stack's Pin |
| Over the Center Goal | 18.97 in | carry a stack over the Center Goal's Pin |
| On the Center Goal | 15.58 in | the held Cup sits on the Center Goal's Pin |
| Top | 46.72 in | highest |

The claw height is the middle of the jaws. A motor turn winds
pi / 1.5 = 2.09 in of string and raises the claw five times that,
10.47 in. The lift reads its height from one motor's encoder and takes off
the 0.185 in the strings stretch once the stages hang on them. The encoder
works as the drive's do: a reading is held for the smart port's 10 ms and
counts the green cartridge's 900 ticks a turn, 0.012 in of claw height.

| Claw preset | Jaws |
| --- | --- |
| Open | 4.4 in apart |
| Closed | on a stack's Cup below its rim and its Pin above its flange, on a lone Cup, or on a hung Pin; 3.1 in apart with nothing between them |

Four ways to use them:

- **Move the lift** waits until the lift gets to the preset or the time
  limit runs out. The drive holds still.
- **Open or close the claw** always takes 170 ms: the 160 ms opening
  stroke and a margin. It has no time limit.
- **Mechanisms during this step**, on any drive step: move the lift or the
  claw when the step starts, after the robot has gone some inches, some
  milliseconds after the step started, or when the motion ends. The step
  does not wait for it. An action that has not run when the motion ends
  runs then, and the step says so. "Some inches" is the straight-line
  distance from where the step started, not the distance along the path.
  Each action is a diamond on the field, where the plan says it will run;
  the selected step's diamonds are labelled. Drag a distance action's
  diamond along the path to change the distance, or, on a path step, a
  time action's to change the time. After a run, a filled diamond on the
  simulated path marks where each action ran; click one to jump playback
  there. A time action on a step that is not a path has no plan to place
  it by, so only its filled diamond shows, after a run. Right-click a
  step's line to add an action at that spot: a distance action, or, on a
  path that comes back towards its start, a time action, so it runs where
  you clicked.
- **Preload**: a red/yellow Pin hanging in the closed claw by its flange,
  as <SG5> asks, with its yellow half up (the default) or its red half up,
  or none. The claw holds it until a step opens the claw.

To score a stack, drive the bite up to it with the lift down, close the
claw, lift, drive the bite onto the Goal, lower the lift onto it and open
the claw. [override_stack_to_goal.json](examples/override_stack_to_goal.json)
does this. Five things make it work:

- Arrive with the stack within 0.1 in of the claw's middle side to side.
  Further off, the front end of a jaw pushes the stack ahead and tips it.
  Turn to face the stack, then drive straight; along a curve the claw can
  end an inch off. The robot's middle slides about 1 in as it turns in
  place, so aim beside the stack: for the one at (23.5, -23.5), seen from
  (0, -58.9), aim at (24.0, -23.83), 0.53 in to its right.
- Drive the bite until the stack is under the claw's middle: from 37.0 to
  37.9 in in the example. Closing centres the stack side to side but not
  front to back, because the rubber pads grip too well for the V to slide
  it back. A stack held 0.4 in or more ahead of the middle lands on the
  side of the Goal's Pin.
- Lift the stack Off the floor before turning with it. At Down its Cup
  stands on the foam, and turning drags it.
- Carry it high, at Over a stack on a Neutral Goal (22.66 in), until the
  bite has taken the Goal. Carried at Over a Neutral Goal, 0.25 in over the
  Pin's tip, the Pin knocks the stack out of the jaws as the robot stops
  on the Goal, even at 10 in/s.
- Give the drive onto the Goal a short time limit. The Goal stops the robot
  about 1.3 s in, and the drive then pushes on it until the limit runs out.

To turn a Toggle, back up to 2 in or less off the wall in the middle of
the Toggle and add a **Turn a Toggle with the roller** step. It turns the
roller as far as you set, read from its motor's encoder, while the drive
pushes the robot back onto the wall, then stops both. The encoder works as
the lift's does: held for 10 ms and 900 ticks a turn. Each flap turns the
Toggle one face, its top toward the wall. On red's wall (the left and
bottom Toggles) the first face from yellow is blue and the second red. On
blue's wall (top and right) the first is red and the second blue. With the
flaps level at the start, a flap reaches the bar at about 177° and seats
the first face by 255°; the second flap seats the next face by 435°, and a
third reaches the bar at 530°. 470° turns two faces.

The drive has to push back. Each flap that turns a Toggle pushes the robot
off the wall. With the drive off, a robot 1 in off the wall stays there and
the flaps miss the bar. From 2 V up both faces seat, and the robot is pushed
at most 0.3 in off the wall. The roller tips the robot onto its front
wheels, so the back wheels slip and odometry ends off by 0.1 in at 2 V,
0.3 in at 3 V and 1.4 in at 4 V. At 4 V the drive also pushes with 97% of
what the wheels can grip. The step's default is 3 V. Run backward, the flaps press the Toggle onto its plates
and it does not move, so the roller only turns a Toggle one way.
[override_roller.json](examples/override_roller.json) turns the left
Toggle to red.

The flaps cannot be over a Toggle at the start without touching it, so a
robot backed onto the wall at a Toggle starts 1 in off the wall.
[override_autonomous.json](examples/override_autonomous.json) starts that
way, at (0, -61.7).

**Match load** is a step for the Drive Team. They lift one of red's
Loaders by its handle and stand a Cup with a Pin in it on the floor under
it, through the Loader's back (<SG11b>). The Loader stays up, and the robot
takes the stack out through the bottom (<SG11d>): with the front of its
frame on the wall the claw is over the Loader's middle. The robot does
nothing during the step, and a robot standing where the Cup would land
stops it. The rules:

- Match Loads go through the alliance's own Loaders, and only in the Driver
  Controlled Period (<SG11a>). A Match Load that starts in the first 15 s
  breaks this rule, and the run stops after it. Put a 15000 ms **Wait**
  before it.
- In a Robot Skills Match they can go in at any time, through red's
  Loaders (<RSC2d>).
- A Drive Team Member may push down on the Loader's handle so the Loader
  holds the Pin and Cup in place for the robot (Q&A 3285).

The step lists what the claw did: "Gripped a Cup with a yellow Pin at
(24, -23), 3.2 in up, 0.01 s into the step." or "Dropped a Cup with a
yellow Pin at (-24, -47), 9.8 in up, 0.00 s into the step: the claw
opened." A held stack is one Pin and one Cup, inside <SG6> (Q&A 3166).

The first step checks the robot against the rules: at most 18 in long, wide
and tall at the start (SG1) and 55 W on the drive (R11). A six-motor drive
of 11 W motors (66 W) breaks R11: "The drive motors are rated 66 W. The
limit is 55 W (R11)." The 55 W drive of four 11 W and two 5.5 W motors is
inside it. The planner does not check the 88 W limit on all the motors
(R10): the cascade robot's 55 W drive, 33 W lift and 11 W roller come to
99 W. New Override routines use the owner's four-motor drive (44 W).
During the run a step breaks a rule if the robot gets wider or
longer than 24 in (SG2), taller than 50 in (SG3), or holds more than one
Pin and one Cup (SG6).

A step that breaks a rule finishes, and then the run stops: later steps are
skipped. These are the only things that stop a run.

## The Override field in 3D

On the Override field, **3D view** shows the tiles and walls, the Goals,
Loaders, Toggles, Pins and Cups as VEX's field CAD has them, and the robot
drawn like an FRC robot, with its bumpers, cascade stages, claw and Toggle
arms. Playback moves
all of it, and a Loader the Drive Team lifted for a Match Load is drawn
raised. Drag to turn the view and scroll to zoom. Click the view, then press 1 to 4 for a camera or
5 to follow the robot. The score panel stays on top.

The meshes are the ones in `cad/override/` of the vexsim checkout, cut from
the CAD by vexsim's `tools/override_cad.py`; the server sends them as
`/cad/view.json` and `/cad/view.bin`.
vexsim collides with the same shapes. A Toggle bar turns on its axle and
rises up its brackets' slots as vexsim's does. The open floor has no 3D
view.

## Override scoring

The score is worked out from where the Pins and Cups are, as the manual's
<SC1> to <SC8> say. A Pin half nested in a Goal or in a Cup's gray half is
not visible and does not score (<SC3>): the bottom half of the Pin in a
Goal never scores, and each Cup hides one half. The score panel on the field shows it at the playback
time. After the run it also shows:

- the score at 15 s, when autonomous ends, and who gets the Autonomous Bonus;
- the Autonomous Win Point: Pin halves owned and Goals with two of them,
  against the 6 halves and 2 Goals needed;
- whether the robot is in the Midfield.

A Toggle turns the way the robot pushes it where they touch. Pushed under
the axle, the bottom goes toward the wall. Pushed over the axle, as the
roller's flaps do, the top goes toward the wall. If it cannot turn that way,
the robot is held back as by a wall.

A Toggle sets the colour of the yellow halves in its Quadrant only while it
sits flat on a face and nothing touches it. A robot that is still pushing it
when autonomous ends gets nothing for it. The step says when a Toggle
turned: "Turned the left Toggle: red now faces into the field (yellow
before)."

## Guessed numbers

The teams the robot follows publish code, not drawings, and VEX publishes
no mass for a Toggle. These numbers are guesses. The Pins and Cups were
weighed. Their shapes, and the Goals', Loaders' and Toggles', come from
VEX's field CAD. Everything else comes from the manual and the Q&A.

vexsim lists its guesses, each with its reason, in `GUESSES` in
`vexsim/cascade.py` (the robot), `vexsim/pieces.py` (friction, bounce and
how stiff contacts are), `vexsim/override.py` (when the claw holds a
piece), `vexsim/toggles.py`, `vexsim/override_field.py`,
`vexsim/mujoco_drive.py`, `vexsim/arena.py` (how hit forces are averaged)
and `vexsim/foam.py`. The planner adds these:

| What | Guess | Why |
| --- | --- | --- |
| Lift presets | the claw heights in the table above | worked out from the Goal and Pin heights: "on" sets the held Cup's rim on the Pin's flange, "over" carries the Cup's bottom 0.25 in over the Pin's tip; vexsim's `LIFT_HEIGHTS` |
| Lift gains | kp 6.0 and kd 40 on inches of claw height, 12 V; `gravity_volts` 0.9 V to hold the stages up with the rubber bands' help; `hold_ki` 0.3 V per inch per 10 ms after arrival, capped at 1 V | tuned in the simulator. A lift step ends up to 0.19 in off the preset. 0.5 s later the claw is 0.01 to 0.05 in over it holding nothing and within 0.03 in holding a stack. Top ends 0.08 in low: the stages are on their stops at 46.63 in. Setting a stack on a Neutral Goal's Pin, the Pin stops the claw 0.15 to 0.19 in over On a Neutral Goal |
| String stretch | 0.185 in | measured in the simulator 0.5 s after a move: 0.15 to 0.18 in holding nothing, 0.18 to 0.23 in holding a stack, less after a move down than after a move up. 0.185 in is the middle |
| Claw step | 170 ms | the 160 ms opening stroke from vexsim's valve and 12 mm piston, guesses in its `GUESSES`, and a margin |
| Motor writes | mclib's 10 ms tick falls 2.5 ms before the brain's next write, so each command waits 2.5 ms | PROS writes to the motors every 5 ms ([`DATA_WRITE_RATE`](https://docs.rs/pros-devices/0.2.0/src/pros_devices/smart/motor.rs.html)) but does not say when against the user's loop; the middle of 0 to 5 ms, vexsim's `sim.GUESSES` |
| Standing still | under 0.5 in/s and 2°/s | when the odometry gap at rest is read; at 0.5 in/s odometry 10 ms late trails by 0.005 in |
| Exported ports | lift on ports 7, -8 and 9 and roller on port 10 with green cartridges, claw valve on ADI port A | placeholders: change them in `include/planner/robot_cascade.hpp`, which the planner never replaces |
| Air leak | the claw's tank, sealed, falls from 100 to 90 psi in an hour | VEX publishes no leak rate; a slow leak at the fittings; vexsim's `GUESSES["Air leak"]` |
| Traction wheel grip | 0.81 static and 0.66 sliding, sideways as forward; grip peaks at 8% slip | the forward numbers are the VEX Forum tilt test; sideways and the slip peak are guesses; vexsim's `foam.GUESSES` |
| Other robots | a box with no bumpers on a planner drivetrain, motors on brake while holding still, pure pursuit 12 in ahead on its true position, 6 V of turn per radian | how much a robot resists a push is set by its wheels and brake mode; a team's own code would follow its path on its odometry, with its own errors; vexsim's `other_robots.GUESSES` |

## What each step reports

Steps are not graded. Each step that stops is measured after a 0.3 s pause:

| Reading | Example |
| --- | --- |
| Position | "Ended 3.10 in from the target." |
| Heading | "Ended 1.2° off the target heading." |
| Time | "Finished in 1.42 s of its 2.50 s time limit." or "The 2.50 s time limit ended the motion." |
| Stopped | "The drive was stopped at the end." |
| Stopping | "The motion ended with the robot at 4.2 in/s. It braked to a stop 0.05 s and 0.1 in later." |

A step that misses by more than 2.5 in (1.5 in for drive to a pose, 5.5 in
for arcs), ends more than 5° off its heading, or runs out of time gets a
hint on why. The next step runs either way, as in the exported C++, which
calls each step in turn.

A robot that falls over lies there for the rest of the run, and the step it
fell in says so. vexsim rocks
the robot up onto one edge of its wheels when it brakes, speeds up or turns
harder than the height of its centre of mass allows. A step where it rocked
0.5° or more says how far, and at what angle it would have fallen. On the
Override robot the centre of mass rises from 5.0 in with the lift down to
7.81 in fully up. Braking from full speed with the lift fully up rocks it
less than 0.1°: the motors cannot brake hard enough to tip it.

A path step also reports the largest gap between the robot and the plan, and
how long it took against the planned time. When it ends, it reports how far
off odometry was where the plan ran out and how long the settle took. If the
robot was more than 3 in to the side, `followTrajectory()` backs off and
drives back in with `boomerang()`, which costs 2 to 5 s; the hint says so
and what to change.

Every step that moves the robot says how far odometry was from the
simulated position when the step ended. Odometry trails a moving robot, so
for a step that ended moving (0.5 in/s or faster) it also gives the gap the
next time the robot stood still (under 0.5 in/s and 2°/s), if that came
before the end of the next step. A drive handed
on at 75.9 in/s ended 0.79 in off and was 0.14 in off once still.

## Run many

One run shows one robot on one field. **Run many…** runs the routine many
times, 20 by default, each with the robot and the field a little different,
and shows how often each step lands and how the score spreads. Each run is a
full simulation, the same as **Run simulation**, and up to
`--parallel-runs` go at once. A single **Run simulation** goes ahead of the
run-many's waiting runs.

Each run changes, at random within the settings in the tab:

| What | Default | How |
| --- | --- | --- |
| Where the robot stands | up to 0.5 in in X and in Y, and 1° | The robot stands off the start pose, but odometry and the inertial sensor start at the start pose, as when a robot placed by hand is a little off. |
| Floor grip | up to 10% either way | the routine's grip times 0.9 to 1.1. Tiles differ from field to field, and vexsim's grip is a guess. |
| Battery | up to 30% below the routine's | from the routine's charge down to 30% less |
| Sensor noise | every run its own seed | |

Each run's changes are kept as its routine's **Simulated conditions**:
**Placed off the start** X, Y and heading, grip, battery and noise seed. Set
them by hand to run one case again.

The tab then lists:

- red's score at the end of the autonomous period, as how many runs got
  each score, and how many earned the Autonomous Win Point and Bonus;
- where the runs ended: within how far of their middle, and the range of
  headings;
- how far the last step with a target ended from it, and how long each run
  took;
- for each step, how many runs **finished** it (a motion ended before its
  time limit, the lift or roller reached its preset, the wall reset found
  the wall), how many ended it **on target** (finished, and within 2 in and
  5° of the target, set in the tab), and its miss, median and worst;
- every run, worst first. Worst is a broken rule, then the lowest red score
  at 15 s, then the lowest final score, then the fewest steps on target,
  then the furthest last miss. **Show** puts a run on the field, with its
  steps and playback; **Open its routine** then puts its routine, with its
  conditions, in the editor.

The field draws every run's path in thin blue and the worst in red.

A placement that would put the robot inside a Toggle, a wall or a piece is
cut back toward the start pose until the robot touches it, within 0.1 in and
0.25°, the way a robot set down against it stands. Each cut is a new try at
building the field, about 10 s, and a run takes up to four. The run's first
step says how far it was placed and what it was moved back from, and its
line in the list shows where it stood. A start pose that is itself inside
something stops with that error, as **Run simulation** does.

## Robot log

**Robot log…** above the field opens a CSV your robot logged with mclib's
telemetry `Logger`, and draws it in green over the plan and the run, with a
robot at the playback time. The log needs `x_in` and `y_in` columns, and
`heading_deg` for the heading gaps; [docs/telemetry.md](../../../docs/telemetry.md#log-a-routine-for-the-path-planner)
has a program that logs them while it runs an exported routine. The page
reads from the line that starts with `t_ms` and skips lines that start with
`#`, so a log saved with `pros terminal > run.csv` opens too.

The log's first row is put at the start of the routine. **Log starts at**
under Activity moves it later or earlier.

The log is what the robot's odometry believed. With a finished run shown,
each step's card says how far the log got from the simulated odometry at the
same time into the step, how far it ended from the simulated odometry and
from the step's target, and for a path, how far it got from the plan.
Activity names the step where the log got furthest from the simulated
odometry. A `step` column, set to the planner's step number from 1 before
each step, splits the log by the robot's own step times; without one the
page uses the simulated run's.

## Saving and exporting

- **Save** downloads the routine as JSON. **Open** loads one; files from the
  old motion builder are converted (follow steps become paths). **Open** also
  takes a `.cpp` file and imports it (see [Import C++](#import-c)).
- The page keeps the routine you are editing in this browser between visits.
- **Mirror** flips the routine for the other side of the field: left ↔ right
  negates x, front ↔ back negates y. Headings flip and arcs bend the other way.

### Export C++

**Export C++** turns the routine into one function named for it. "Left side"
becomes `runLeftSide()` in `src/autons/left_side.cpp`.

1. Type your robot project's folder: the one that holds `project.pros`. The
   page remembers it. Under WSL a Windows path such as `C:\Users\you\robot`
   is read as `/mnt/c/Users/you/robot`.
2. Press **Write files**. The page lists each file as new, replaced,
   unchanged or kept.
3. Add the two lines from the **Add to main.cpp** tab, once for each routine:

```cpp
void runLeftSide();                        // above initialize()
selector.add("Left side", runLeftSide);    // in initialize()
```

`selector` is your `mclib::auton::AutonSelector`
([docs/autonomous.md](../../../docs/autonomous.md)). With no selector, call
`runLeftSide()` from `autonomous()`. Once a file in the project names the
function, the page says there is nothing left to add.

| File | Who changes it | What it holds |
| --- | --- | --- |
| `src/autons/<routine>.cpp` | the planner, on every export | the routine |
| `include/planner/robot_drive.hpp` | you | kS, kV and track width, for path steps |
| `include/planner/robot_cascade.hpp` | you | the lift, claw and roller ports |
| `include/planner/path_helpers.hpp` | the planner, on every export | the path code the simulator ran, from [path_helpers.hpp](path_helpers.hpp) |
| `include/planner/cascade_helpers.hpp` | the planner, on every export | the lift, claw and action code the simulator ran, from [cascade_helpers.hpp](cascade_helpers.hpp) |

A routine gets only the files it uses: one with no path step has no
`robot_drive.hpp`, and one that never uses the lift, claw or roller has no
cascade files.

The two `robot_` files are written once and never replaced, so every routine
shares the numbers you put in them and exporting again cannot undo them.
`robot_drive.hpp` starts with the simulated robot's kS, kV and track width;
measure your own (see [docs/motion.md](../../../docs/motion.md)).
`robot_cascade.hpp` starts with placeholder ports.

The function and file names come from the letters a to z and the digits in
the routine's name. Two routines whose names differ only in case or
punctuation get the same function and file, and the second export replaces
the first. A name with none of those letters or digits becomes `runRoutine()`.

**Write files** is off while the routine's paths are not planned, such as
while the planner is still compiling mclib: the speeds, time limits and drive
numbers would be placeholders. Only a folder that holds `project.pros` is
written to.

Each tab also has **Copy this file** and **Download this file**, for a
project on another computer.

The routine's file ends with one long comment line that starts
`// mclib-path-planner:`. **Import C++** reads it. Leave it as it is.

### Import C++

**Import C++** reads a routine back from C++. Choose a file or paste the code
of one routine, then press **Import**. **Open** does the same with a `.cpp`
file. The routine replaces the one in the editor, and Undo brings that one
back.

The steps come from the calls in the routine's function, in the order they
run. Change a number in the code, add a call, remove one or move one, and the
imported routine follows the code.

| In the code | In the routine |
| --- | --- |
| `driveTo`, `turnToAngle`, `turnToPoint`, `moveToPoint`, `boomerang`, `curveCircle`, `curveCircleReverse`, `swing`, `wallReset`, `moveToPose` | the step that exports as that call |
| `path_planner::planSections({...}, limits)` then `path_planner::followSections(...)` | a Path |
| `pros::delay` | a Wait |
| `cascade_rig.moveLift`, `cascade_rig.setClaw`, `cascade_rig.spinRoller` | the lift, claw and roller steps |
| `cascade_rig.beginActions({...}, ...)` before a call | the lift and claw actions during that step |
| the comment `// The Drive Team stands ...` | a Match load |
| `// 3. Drive straight: grab the goal` above a step | that step's label |
| `resetOdometry({x, y, h * mclib::kPi / 180})` | the start pose |
| `motion.slew`, `follow.gains.b`, `follow.gains.zeta`, `Limits limits{...}` | speed-up and slow-down, and the path settings |

A call may have a namespace or an object in front: `mclib::control::driveTo(...)`
and `chassis.driveTo(...)` read the same. A value is a plain number with or
without a unit, such as `24_in`, `2_s`, `1_tile` or `90 * mclib::units::degree`.
A value left out is mclib's default. The code must hold one function written
as `void name() { ... }`.

**The settings line.** The comment line that ends an exported file holds what
the code does not say: the simulated robot, the field, the preload, the
conditions, the gains, the other robots and which values were automatic. With
it, a file you have not changed comes back as the routine you exported. Where
you changed the code, the code wins. A value you left alone stays as it was,
so a time limit or a heading that was automatic is still automatic. If the
line is damaged the import is refused: delete the whole line to import from
the code alone.

**Code with no settings line**, such as a routine you wrote by hand, keeps
the robot, field and conditions of the routine that is open, and takes its
name from the function: `runLeftSide` becomes "Left side". The code gives
path speeds in in/s. The planner turns them into percent with the measured
top speed of the open routine's robot, so a path or a `moveToPose()` imports
only once the status at the top says Ready.

**A path changed in the code** is rebuilt from its control points. Each point
gets a set heading, which is the direction of its curve handles, and set
handle lengths.

**The claw's end** comes from the first `spinRoller` call in the code. One
that ends in `cascade::RollerEnd::Front` has the roller on the robot's front,
so the claw is on the back. One with no end, or with
`cascade::RollerEnd::Back`, puts the claw on the front. The dialog says when
this moved the claw. A later roller call for the other end is listed. Code
with no roller call keeps the claw where it was.

**Nothing is dropped silently.** After the import the dialog says how many
steps it read and lists every line that is not in the routine as the code has
it, with its line number and why:

- a statement the planner has no step for, such as `intake.move(127)`
- a call with a name or a sum where a number goes, such as
  `driveTo(kDistance, 2000_ms)`
- an `if` or a loop: the calls inside it may not run once each, in order
- a value the planner writes another way; the step is still imported
- a path section the planner cannot make. A path starts where the step
  before it ends, and the two curve handles at a point lie in one line.

Code that breaks a routine rule, such as a time limit over 20 s, is refused
with the step and its line number.

## Keyboard and mouse

| Keys | Action |
| --- | --- |
| Click the field | add a point to the selected path, or place the selected step's target |
| Click the selected path's line | insert a point |
| Hover over a planned path | show the distance and time from the path's start to that point, out of the path's total, and the planned speed there |
| Drag a point, handle or target | move it (Shift: 6 in grid and 15° headings) |
| Drag another robot or its knob | move or turn it |
| Click the field while drawing another robot's path | add a point to that path; right-click one to delete it |
| Click near a Goal, Loader or stack, on a Turn to face a point step | aim at its centre (Shift: the 6 in grid instead) |
| Right-click a step's line (Override) | add a lift or claw action there |
| Drag an action's diamond | change where it runs |
| Drag empty space, scroll | pan, zoom |
| Double-click a point | heading and handles back to automatic |
| Right-click a point | delete it |
| Delete or Backspace | delete the selected point, or the selected step |
| Arrow keys | nudge the selected point 0.5 in (Shift: 6 in) |
| Ctrl+Z, Ctrl+Shift+Z or Ctrl+Y | undo, redo |
| Ctrl+Enter | run the simulation |
| Space | play or pause |
| `,` and `.`, or ← and → on the timeline | step playback 0.1 s back or forward (on the timeline, Shift: 1 s) |
| `[` and `]` | select the previous or next step |
| Drag a step in the list, Alt+↑ and Alt+↓ | move the step earlier or later |
| F | fit the routine in view |
| Esc | deselect the point |
| ? | help and this list |
| 1 to 4 in the 3D view | change the camera |
| 5 in the 3D view | follow the robot |

## Examples

Open one from the Examples menu. Between them they use every step type,
drivetrain, odometry setup, traction wheel choice, other robot, lift height and action time, which
`test_planner.py` checks, and the numbers in their descriptions were
measured in the simulator. The game examples are all on the Override
field.

| File | Shows |
| --- | --- |
| [s_curve.json](examples/s_curve.json) | one path, all automatic |
| [speed_zones.json](examples/speed_zones.json) | slow through the corner, fast on the straights |
| [out_and_back.json](examples/out_and_back.json) | a reverse section after a forward one |
| [mixed_steps.json](examples/mixed_steps.json) | a path, a turn, a backward drive, a boomerang and a wall reset |
| [wheel_slip.json](examples/wheel_slip.json) | a boomerang that misses by about 6 in with drive encoders; switch to tracking wheels and run again to compare |
| [points_arcs_and_swing.json](examples/points_arcs_and_swing.json) | the steps that are not paths: drive to a point, turn to face a point, an arc, a swing turn, a reverse arc and backing up to a point |
| [curve_to_pose.json](examples/curve_to_pose.json) | Drive to a pose on a curve (`moveToPose()`) out and back, then the same move with `boomerang()`: 0.07 in and 0.5° off against 0.14 in and 1.7°, in about the same time |
| [keep_moving.json](examples/keep_moving.json) | Keep moving into the next step on a drive, an arc and a point: 6.85 s against 9.48 s with every step stopping, with a voltage cap and a Min voltage |
| [path_settings_and_gains.json](examples/path_settings_and_gains.json) | the S-curve with a higher speed limit, acceleration and cornering, and changed turn gains, with what each one bought |
| [worn_field.json](examples/worn_field.json) | the S-curve at 60% battery and 70% grip: the robot slides 15.7 in off the path and runs into the time limit |
| [no_inertial_sensor.json](examples/no_inertial_sensor.json) | a square with heading from the drive encoders: every 90° turn really turns about 70°; switch Heading to the inertial sensor and run again to compare |
| [fifty_five_watt_drive.json](examples/fifty_five_watt_drive.json) | a drive, a turn and a boomerang on the 55 W drive (four 11 W and two 5.5 W motors): the boomerang ends 0.10 in off in 3.39 s, against 0.34 in in 3.68 s on the 66 W drive |
| [traction_wheels.json](examples/traction_wheels.json) | the S-curve on drive encoders with traction wheels in the middle pair: it ends 0.86 in off with odometry 1.1 in off, against 5.75 in and 5.2 in on omnis |
| [override_autonomous.json](examples/override_autonomous.json) | red's 15 s Override autonomous: the left Toggle with the roller, then the yellow stack at (23.5, -23.5) on the neutral left Goal: red 20, and 2 of the 6 Pin halves the Autonomous Win Point needs. Turning the bottom Toggle as well only starts at 18 s, past the end of the autonomous |
| [override_five_halves.json](examples/override_five_halves.json) | both Toggles, the red preload and a yellow stack on the red left Goal, and a yellow stack on the neutral bottom Goal, with chained paths and lift and claw actions during them and one turn in place: red 30 at 15 s and 50 (5 Pin halves) at the end, 16.8 s. A start 0.25 in off can lose a stack |
| [override_stack_to_goal.json](examples/override_stack_to_goal.json) | grip the yellow stack at (23.5, -23.5) and set it on the neutral left Goal, with lift actions during the drive to the Goal and the drive away; the Goal stops the robot 1.3 s into the 2 s drive to it. 0 points, because the left Toggle is still yellow |
| [override_roller.json](examples/override_roller.json) | turn the left Toggle two faces with the roller, blue then red, pushing back at 3 V; 10 points, for the top half of the neutral left Goal's yellow Pin, and the Autonomous Bonus |
| [override_55w_claw_on_back.json](examples/override_55w_claw_on_back.json) | the cascade robot on the 55 W drive (four 11 W and two 5.5 W motors, 450 RPM, 2.75 in wheels) with a 16 x 13.5 in, 15 lb frame and the claw on the back: it drives forward onto red's wall and turns the left Toggle blue, then red, pushing at 2 V; red 10 in 3.0 s. At 3 V the wheels slip and the drive away ends 0.74 in off |
| [override_match_load.json](examples/override_match_load.json) | wait 15 s, take a Match Load from the red right Loader, back 60 in along the wall, turn at 6 V and set it on the neutral bottom Goal; the red half up scores 5 points, and the run ends at 26.5 s. At 12 V the turn swings the stack forward in the jaws and it lands on the side of the Pin |
| [override_center_goal.json](examples/override_center_goal.json) | grip the blue/red stack at (0, -23.5) and set it on the Center Goal, lifting during the drive; 5 points each for red and blue |
| [override_other_robots.json](examples/override_other_robots.json) | the Center Goal routine with the partner driving a path after 0.5 s and both opponents holding still, one on traction wheels; nothing touches them, and the routine scores as it does alone |
| [override_lift_heights.json](examples/override_lift_heights.json) | the lift at each of its nine heights, for the time every move takes; 49.92 in tall at Top |
| [override_wall_reset.json](examples/override_wall_reset.json) | a wall reset on red's wall at 2 V with the stall current lowered to 800 mA; at 6 V the wheels slip and the wall is never found |

## Files

| File | Role |
| --- | --- |
| `server.py` | the local web server; starts every job in its own process |
| `engine.py` | compiles mclib, measures the robot, plans paths, runs routines, scores steps |
| `project.py` | the routine format, its limits and its error messages |
| `geometry.py` | where each step leaves the robot and the curve of each path |
| `path_helpers.hpp`, `path_bridge.cpp` | path planning and following in C++, shared with the export |
| `cascade_helpers.hpp`, `cascade_bridge.cpp`, `mechanisms.py` | the Override lift and claw in C++, shared with the export; Match Loads, the score and the robot rules |
| `fields.py` | the fields: building them in vexsim, drawing them, and reporting hits |
| `other_robots.py` | the partner's and opponents' robots: from the routine to vexsim and back |
| `export_cpp.py` | the C++ export |
| `import_cpp.py` | the C++ import: a routine read back from an exported file or from hand-written mclib code |
| `batch.py` | Run many: how each run is changed, and the report |
| `three_files.py` | serves Three.js from the vexsim checkout to the 3D view |
| `static/field3d.html`, `static/field3d.js` | the Override field in 3D |
| `static/` | the page: `index.html`, `planner.js`, `geometry.js`, `robotlog.js` (reads and compares robot logs), `planner.css` |

Each run is kept in its own folder under `--output`: the routine, progress,
`result.json` with every check and the full recording, `trace.csv`, and
`run.log`.

## Tests

```sh
cd tests/vexsim/planner
VEXSIM_PATH=../../../../vexsim python3 -m unittest -v test_planner test_geometry test_server test_three_files \
  test_batch test_robot_log test_import_cpp
```

`test_planner` compiles mclib once. Set `MCLIB_PLANNER_CACHE` to a folder to
keep that build between test runs. The browser test drives the real page in
Chromium against a running server, with a Playwright you already have:

```sh
node tests/vexsim/planner/browser_smoke.mjs --playwright PATH/playwright/index.mjs \
  --browser PATH/chrome --output bin/path-planner-screenshots
```

## Limits

- Nothing starts in the Loaders; a **Match load** step puts a stack there.
- The claw's 200 mL tank starts at 100 psi and loses air on each stroke
  (77 strokes take it to 25 psi). It also leaks, 10 psi an hour, which a
  routine never notices.
- Traction wheels are the only other wheel. No drive has mecanum, X-drive
  or tank treads.
- The other robots are boxes with no lift, claw or intake, and drive their
  paths perfectly on their true position. Nothing checks the rules between
  robots: crossing the Autonomous Line, or contact with an opponent in
  their zone.
- A routine can hold 40 steps and a path 30 points. The time limits must add
  up to at most 120 s.
