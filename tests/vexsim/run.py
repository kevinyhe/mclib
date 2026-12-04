#!/usr/bin/env python3
"""Run compiled mclib motion.cpp against the sibling vexsim physics engine.

No Python motion/PID implementations are used. All controller state, PID updates,
motion exits and odometry integration run in the compiled C++ library.
"""
import argparse
import csv
import ctypes as C
import json
import math
import random
from pathlib import Path
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[2]
DEFAULT_TUNING = dict(drive_kp=.4, drive_ki=0., drive_kd=3.,
                      heading_kp=.3, heading_ki=0., heading_kd=1.5,
                      turn_kp=.3, turn_ki=0., turn_kd=1.5)
CONTROLLER_PHASES = ("idle", "drive", "turn", "arc", "swing", "point", "pursuit",
                     "pivot", "final_align", "decelerate", "wall")
CONTROLLER_FIELDS = ("target_heading_deg", "heading_error_deg", "remaining_in",
                     "carrot_x", "carrot_y", "drive_volts", "yaw_volts",
                     "slew_limited", "voltage_limited")


class Sample(C.Structure):
    _fields_ = [(name, C.c_double) for name in
                ("heading", "left", "right", "current_ma", "left_rpm", "right_rpm")]
    _fields_ += [("millis", C.c_uint32), ("disabled", C.c_int), ("cancel", C.c_int)]
    _fields_ += [("vertical", C.c_double), ("horizontal", C.c_double)]
    _fields_ += [("gps_x", C.c_double), ("gps_y", C.c_double), ("gps_heading", C.c_double),
                 ("gps_valid", C.c_int)]
    _fields_ += [("battery_mv", C.c_double)]
    _fields_ += [("accel_right_ips2", C.c_double), ("accel_forward_ips2", C.c_double)]


ADVANCE = C.CFUNCTYPE(None, C.c_uint32, C.POINTER(Sample))
OUTPUT = C.CFUNCTYPE(None, C.c_int, C.c_int, C.c_double)


def build(destination, extra_sources=()):
    sources = ["control/motion", "control/chassis_io", "control/motion_config", "device/types",
               "control/motion_math", "control/scaling", "control/robot_state",
               "control/odometry", "control/slide_estimator", "chassis/chassis_math", "pid", "math", "utils",
               "control/ramsete", "path/trajectory", "path/path", "path/spline",
               "control/pose_filter", "snapshot/raycast", "snapshot/snapshot_pose",
               "path/arc", "path/pose_path", "control/characterize", "control/async_motion",
               "telemetry/file_sink", "control/profile", "control/feedforward"]
    library = destination / "libmclib_vexsim.so"
    command = ["g++", "-std=gnu++20", "-O1", "-g", "-shared", "-fPIC",
               "-DMCLIB_HOST_BUILD", "-Wno-deprecated-declarations", "-Iinclude",
               "tests/vexsim/bridge.cpp"]
    command += [f"src/mclib/{source}.cpp" for source in sources]
    command += [str(source) for source in extra_sources]
    command += ["-pthread", "-Wl,-z,defs", "-o", str(library)]
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    (destination / "build.log").write_text(result.stdout + result.stderr)
    if result.returncode:
        raise RuntimeError(result.stderr)
    return load_library(library)


def load_library(library):
    """Load a compiled artifact; each concurrent run must use its own process."""
    lib = C.CDLL(str(library))
    lib.sim_init.argtypes = [ADVANCE, OUTPUT, C.c_double, C.c_double, C.c_double, C.c_int]
    lib.sim_init.restype = None
    lib.sim_volts_for_5_5w_motor.argtypes = [C.c_double]
    lib.sim_volts_for_5_5w_motor.restype = C.c_double
    lib.sim_reading_scale_for_5_5w_motor.argtypes = [C.c_int]
    lib.sim_reading_scale_for_5_5w_motor.restype = C.c_double
    lib.sim_run.argtypes = [C.c_int] + [C.c_double] * 4 + [C.c_int] * 2 + [C.c_double] * 2
    lib.sim_run.restype = C.c_int
    lib.sim_pose.argtypes = [C.POINTER(C.c_double)]
    lib.sim_pose.restype = None
    lib.sim_correct.argtypes = [C.c_double, C.c_double]
    lib.sim_correct.restype = None
    lib.sim_last_integrated_pose.argtypes = [C.POINTER(C.c_double)]
    lib.sim_last_integrated_pose.restype = None
    lib.sim_refresh.argtypes = [C.c_uint32]
    lib.sim_refresh.restype = None
    lib.sim_set_pose.argtypes = [C.c_double] * 3
    lib.sim_set_pose.restype = None
    lib.sim_set_trackers.argtypes = [C.c_double] * 4
    lib.sim_set_trackers.restype = None
    lib.sim_set_horizontal_tracker.argtypes = [C.c_double] * 2
    lib.sim_set_horizontal_tracker.restype = None
    lib.sim_set_slew.argtypes = [C.c_double] * 2
    lib.sim_set_slew.restype = None
    lib.sim_set_gains.argtypes = [C.POINTER(C.c_double)]
    lib.sim_set_gains.restype = None
    lib.sim_set_lead.argtypes = [C.c_double]
    lib.sim_set_lead.restype = None
    lib.sim_set_min_volts.argtypes = [C.c_double]
    lib.sim_set_min_volts.restype = None
    lib.sim_last_motion_result.restype = C.c_int
    if hasattr(lib, "sim_set_ramsete"):
        lib.sim_set_ramsete.argtypes = [C.c_double] * 8
        lib.sim_set_ramsete.restype = None
    if hasattr(lib, "sim_gps_enable"):
        lib.sim_gps_enable.argtypes = [C.c_double, C.c_double, C.c_double]
        lib.sim_gps_enable.restype = None
    if hasattr(lib, "sim_set_gps_latency"):
        lib.sim_set_gps_latency.argtypes = [C.c_double]
        lib.sim_set_gps_latency.restype = C.c_int
    if hasattr(lib, "sim_use_accelerometer"):
        lib.sim_use_accelerometer.argtypes = [C.c_double, C.c_double]
        lib.sim_use_accelerometer.restype = C.c_int
    if hasattr(lib, "sim_use_trackers"):
        lib.sim_use_trackers.argtypes = [C.c_int, C.c_int]
        lib.sim_use_trackers.restype = None
    if hasattr(lib, "sim_characterize"):
        lib.sim_characterize.argtypes = [C.c_char_p, C.c_int]
        lib.sim_characterize.restype = C.c_int
    if hasattr(lib, "sim_characterize_grip"):
        lib.sim_characterize_grip.argtypes = [C.c_char_p, C.c_int, C.c_double]
        lib.sim_characterize_grip.restype = C.c_int
    if hasattr(lib, "sim_use_profiled_moves"):
        lib.sim_use_profiled_moves.argtypes = [C.c_double] * 10
        lib.sim_use_profiled_moves.restype = C.c_int
    if hasattr(lib, "sim_arcs_use_ramsete"):
        lib.sim_arcs_use_ramsete.argtypes = [C.c_int]
        lib.sim_arcs_use_ramsete.restype = None
    if hasattr(lib, "sim_filter_enable"):
        lib.sim_filter_enable.argtypes = [C.POINTER(C.c_double), C.c_int,
                                          C.c_double, C.c_double, C.c_double, C.c_double]
        lib.sim_filter_enable.restype = None
        lib.sim_filter_reading.argtypes = [C.c_int, C.c_double]
        lib.sim_filter_reading.restype = None
        lib.sim_filter_state.argtypes = [C.POINTER(C.c_double)]
        lib.sim_filter_state.restype = None
    if hasattr(lib, "sim_set_wall_check"):
        lib.sim_set_wall_check.argtypes = [C.c_double, C.c_double]
        lib.sim_set_wall_check.restype = None
        lib.sim_wall_reading.argtypes = [C.c_double]
        lib.sim_wall_reading.restype = None
    if hasattr(lib, "sim_plan_spline"):
        lib.sim_plan_spline.argtypes = [C.c_double, C.c_double, C.POINTER(C.c_double), C.c_int,
                                        C.c_int, C.POINTER(C.c_double), C.c_int]
        lib.sim_plan_spline.restype = C.c_int
    if hasattr(lib, "sim_follow_spline"):
        lib.sim_follow_spline.argtypes = [C.POINTER(C.c_double), C.c_int, C.c_int,
                                          C.c_double, C.c_double]
        lib.sim_follow_spline.restype = C.c_int
    lib.sim_heading_target.argtypes = []
    lib.sim_heading_target.restype = C.c_double
    if hasattr(lib, "sim_motion_telemetry"):
        lib.sim_motion_telemetry.argtypes = [C.POINTER(C.c_double)]
        lib.sim_motion_telemetry.restype = None
    return lib


# drive: drive encoders only. two: forward and sideways tracking wheels.
# vertical / horizontal: one tracking wheel, drive encoders for the rest.
TRACKING_MODES = ("drive", "two", "vertical", "horizontal")
#: vexsim cartridge names in the order of mclib::device::Gearset
MCLIB_GEARSETS = ("red", "green", "blue")
# PoseFusion's odometry variance per inch, (forward, sideways), for each mode.
# A tracking wheel drifts far less than the drive encoders, but only in the
# direction it rolls: with one wheel, the other direction is as unsure as
# with none. 0.09 is ~3 in per 100 in, 0.0005 ~0.2.
ODOM_VAR = dict(drive=(0.09, 0.09), two=(0.0005, 0.0005),
                vertical=(0.0005, 0.09), horizontal=(0.09, 0.0005))
TRACKERS_READ = dict(drive=set(), two={"track_parallel", "track_perp"}, vertical={"track_parallel"},
                     horizontal={"track_perp"})


# How long a robot with the accelerometer stands still before its motion.
ACCELEROMETER_STILL_MS = 500
# Where the IMU sits on every simulated robot, inches ahead of and right of
# the tracking centre: off the centre, so the accelerometer feels the spin.
IMU_MOUNT_IN = (3.0, -2.0)
# The accelerometer errors vexsim leaves out. vexsim reads the true
# acceleration at the tracking centre plus 0.03 m/s^2 (3 mg) of noise: no
# zero error, no tilt, no shaking. A real V5 IMU has all three. The chip is
# reportedly an ICM-20602 (not confirmed by VEX); its datasheet gives the
# zero, sensitivity and cross-axis numbers. The rest are guesses.
IMU_REALISM = dict(
    zero_sd_g=0.02,          # zero off by up to 40 mg once soldered (datasheet), as 2 sd
    scale_sd=0.01,           # sensitivity within 1% (datasheet)
    cross_axis_sd=0.01,      # 1% of the forward reading leaks in (datasheet)
    floor_tilt_deg=0.2,      # how far the floor tilts, peak, across a 48 in wave (guess)
    floor_wavelength_in=48.0,
    roll_per_accel=0.01,     # the chassis rolls and pitches on the foam: 1% of the push reads as tilt (guess)
    shake_g=0.025,           # the drive shaking the IMU at top speed (guess)
    mount_error_in=0.25,     # how far off the measured IMU position is (guess)
)


class SimulatedAccelerometer:
    """What the accelerometer reads toward the robot's right and front, in/s^2.

    "ideal" is vexsim's reading moved to where the IMU is mounted.
    "realistic" adds IMU_REALISM's errors, drawn from @p seed, each axis its own.
    """

    def __init__(self, kind, seed, top_ips):
        if kind not in ("ideal", "realistic"):
            raise ValueError("accelerometer must be ideal or realistic")
        rng = random.Random(seed + 307)
        self.realistic = kind == "realistic"
        self.top_ips = top_ips
        self.rng = rng
        r = IMU_REALISM
        self.zero_g = rng.gauss(0.0, r["zero_sd_g"]) if self.realistic else 0.0
        self.scale = rng.gauss(0.0, r["scale_sd"]) if self.realistic else 0.0
        self.cross_axis = rng.gauss(0.0, r["cross_axis_sd"]) if self.realistic else 0.0
        self.waves = [(rng.uniform(0, 2 * math.pi), rng.uniform(0, 2 * math.pi)) for _ in range(2)]
        error = IMU_REALISM["mount_error_in"] if self.realistic else 0.0
        angle = rng.uniform(0, 2 * math.pi)
        self.told_mount = (IMU_MOUNT_IN[0] + error * math.cos(angle),
                           IMU_MOUNT_IN[1] + error * math.sin(angle))
        self.forward_zero_g = rng.gauss(0.0, r["zero_sd_g"]) if self.realistic else 0.0
        self.forward_scale = rng.gauss(0.0, r["scale_sd"]) if self.realistic else 0.0
        self.forward_cross_axis = rng.gauss(0.0, r["cross_axis_sd"]) if self.realistic else 0.0

    def floor_tilt(self, x, y):
        """The floor's slope at (x, y), radians, as a field-frame vector."""
        amplitude = math.radians(IMU_REALISM["floor_tilt_deg"])
        k = 2 * math.pi / IMU_REALISM["floor_wavelength_in"]
        slope = [0.0, 0.0]
        for axis, (direction, phase) in enumerate(self.waves):
            along = x * math.cos(direction) + y * math.sin(direction)
            slope[axis] = amplitude * math.sin(k * along + phase)
        return slope

    def read(self, sim, inch, truth):
        """(toward the right, toward the front), in/s^2."""
        st = sim.state
        rate = -st.r
        spin_up = -st.alpha
        forward, right = IMU_MOUNT_IN
        accel_right = -sim.imu.accel_y / inch + spin_up * forward - rate * rate * right
        accel_forward = sim.imu.accel_x / inch - spin_up * right - rate * rate * forward
        if not self.realistic:
            return accel_right, accel_forward
        g = 386.08858
        x, y, heading = truth
        theta = math.radians(heading)
        slope = self.floor_tilt(x, y)
        tilt_right = slope[0] * math.cos(theta) - slope[1] * math.sin(theta)
        tilt_forward = slope[0] * math.sin(theta) + slope[1] * math.cos(theta)
        shake = IMU_REALISM["shake_g"] * g * min(1.0, abs(st.u / inch) / self.top_ips)
        tilt_per_accel = IMU_REALISM["roll_per_accel"]
        right_reading = (accel_right * (1 + self.scale + tilt_per_accel)
                         + self.cross_axis * accel_forward + self.zero_g * g + g * tilt_right
                         + self.rng.gauss(0.0, shake))
        forward_reading = (accel_forward * (1 + self.forward_scale + tilt_per_accel)
                           + self.forward_cross_axis * accel_right + self.forward_zero_g * g
                           + g * tilt_forward + self.rng.gauss(0.0, shake))
        return right_reading, forward_reading
# useProfiledMoves() in the profiled/ scenarios: plan at 80% of the measured
# top speed and 150 in/s^2, 1 V per inch behind the plan and 0.05 V per in/s.
PROFILED_KP, PROFILED_KD, PROFILED_TOP_FRACTION, PROFILED_ACCEL = 2.0, 0.1, 0.8, 150.0
PROFILED_DECEL, PROFILED_JERK = 0.0, 0.0


class PhysicsBridge:
    def __init__(self, lib, preset, soc=1.0, friction=1.0, fault=None, locked=False, constrained=False,
                 encoder_heading=False, seed=1, tracking_mode="drive", tuning=None,
                 start_pose=(0.0, 0.0, 0.0), sim_time_limit=120.0,
                 distance_sensors=None, gps=False, wall_sensor=None, accelerometer=None,
                 gps_latency_ms=0, gps_latency_known=False, traction="none", frame=None, back_is_front=False):
        """@p frame is what vexsim builds @p preset with: length_in, width_in
        and mass_lb for the Override cascade robot's drives. With
        @p back_is_front, mclib's front is the simulated chassis's back end:
        its left side is the chassis's right side turning the other way, and
        its heading is the chassis's plus 180 degrees."""
        from vexsim import Simulator, presets
        from vexsim.chassis import add_tracking_wheels, with_traction_wheels
        from vexsim.motor import BrakeMode, v5_5_5w
        from vexsim.sim import SimConfig
        from vexsim.units import INCH
        self.lib, self.inch = lib, INCH
        if back_is_front and (gps or accelerometer):
            raise ValueError("a robot whose back is its front has no simulated GPS or accelerometer")
        self.back_is_front = back_is_front
        self.forward_sign = -1 if back_is_front else 1
        chassis = presets.get(preset, **(frame or {}))
        if traction != "none":
            with_traction_wheels(chassis, traction)
        if tracking_mode not in TRACKING_MODES:
            raise ValueError("tracking_mode must be one of " + ", ".join(TRACKING_MODES))
        self.tracking_mode = tracking_mode
        self.sim_time_limit = float(sim_time_limit)
        if not math.isfinite(self.sim_time_limit) or not 0 < self.sim_time_limit <= 120:
            raise ValueError("sim_time_limit must be in (0, 120] seconds")
        own_trackers = {u.name for u in chassis.wheel_units if u.name.startswith("track_")}
        if tracking_mode != "drive" and not own_trackers:
            add_tracking_wheels(chassis, forward_offset_in=-3.0)
            own_trackers = {"track_parallel", "track_perp"}
        missing_trackers = TRACKERS_READ[tracking_mode] - own_trackers
        if missing_trackers:
            raise ValueError(f"the {preset} robot has no {' or '.join(sorted(missing_trackers))} wheel for "
                             f"tracking mode {tracking_mode}")
        chassis.surface_mu = friction
        self.sim = Simulator(chassis, config=SimConfig(log_every=10))
        self.sim.battery.reset(soc)
        self.sim.imu.seed = seed
        self.sim.imu._rng.seed(seed)
        self.sim.dynamics.locked = locked
        self.sim.dynamics.constrained = constrained
        self.side_units = ((chassis.right_units(), chassis.left_units()) if back_is_front
                           else (chassis.left_units(), chassis.right_units()))
        self.sides = [[m for unit in units for m in unit.motors] for units in self.side_units]
        # A side with both kinds is a three-list MotorGroup: its 5.5 W motors
        # are read on the 11 W motors' shaft and get less voltage. A side of
        # one kind is a one-list group and reads and drives as it is.
        five_five_watt = v5_5_5w().name
        self.listed_5_5w = []
        self.reading_scales = []
        for side in self.sides:
            mixed = len({motor.spec.name for motor in side}) > 1
            listed = [mixed and motor.spec.name == five_five_watt for motor in side]
            gearset = next(motor.cartridge for motor, flag in zip(side, listed) if not flag)
            scale = lib.sim_reading_scale_for_5_5w_motor(MCLIB_GEARSETS.index(gearset)) if mixed else 1.0
            self.listed_5_5w.append(listed)
            self.reading_scales.append([scale if flag else 1.0 for flag in listed])
        self.modes = [BrakeMode.COAST, BrakeMode.BRAKE, BrakeMode.HOLD]
        self.fault = fault
        self.fault_injected = False
        self.exceptions = []
        self.control_trace = []
        # PoseFilter: sensors as (x_right_in, y_fwd_in, rel_deg), read from the
        # true pose against a 144 in box centred on the start (the snapshot
        # map's perimeter, shifted), 2% noise, 78 in range, every 20 ms.
        self.distance_sensors = list(distance_sensors or [])
        self.gps = gps
        # Each GPS pose reaches the brain gps_latency_ms after it was taken;
        # gps_latency_known tells PoseFusion so.
        self.gps_latency_ms = int(gps_latency_ms)
        self.gps_taken = []
        # wallReset()'s distance check: a sensor (x_right_in, y_fwd_in,
        # rel_deg) reading the true range to the box walls, with no noise.
        self.wall_sensor = wall_sensor
        self.distance_rng = random.Random(seed + 101)
        self.last_distance_ms = -20
        # Observer only: publishing a snapshot must never advance simulation time
        # or substitute simulator truth for the sampled controller inputs.
        self.on_capture = None
        self.step_world = self.sim.step
        self.commands = [(1, 0), (1, 0)]
        self.peak_command = 0
        self.last_heading = self.unwrapped_heading = 0.0
        self.accelerometer = None
        self.step_callback = ADVANCE(self.advance)
        self.output_callback = OUTPUT(self.write)
        listed_names = {motor.name for side, flags in zip(self.sides, self.listed_5_5w)
                        for motor, flag in zip(side, flags) if flag}
        wheel = next(unit for unit in chassis.left_units() if unit.driven and unit.motors[0].name not in listed_names)
        lib.sim_init(self.step_callback, self.output_callback, 2 * wheel.radius / INCH,
                     chassis.track_width / INCH, 1.0 / wheel.gear_ratio, encoder_heading)
        trackers = {u.name: u for u in chassis.wheel_units if u.name.startswith("track_")}
        if tracking_mode != "drive" and "track_parallel" in trackers:
            vertical, horizontal = trackers["track_parallel"], trackers["track_perp"]
            lib.sim_set_trackers(2 * math.pi * vertical.radius / INCH,
                                 -self.forward_sign * (vertical.y - chassis.cg_y) / INCH,
                                 2 * math.pi * horizontal.radius / INCH,
                                 self.forward_sign * (horizontal.x - chassis.cg_x) / INCH)
            # Both wheels are on the robot (and carry its weight) in every
            # tracker mode; odometry reads only the ones the mode names.
            lib.sim_use_trackers(int(tracking_mode in ("two", "vertical")),
                                 int(tracking_mode in ("two", "horizontal")))
        elif tracking_mode == "horizontal":
            sideways = trackers["track_perp"]
            lib.sim_set_horizontal_tracker(2 * math.pi * sideways.radius / INCH,
                                           self.forward_sign * (sideways.x - chassis.cg_x) / INCH)
        if tuning:
            self.set_tuning(tuning)
        if tuple(start_pose) != (0.0, 0.0, 0.0) or back_is_front:
            self.set_pose(*start_pose)
        if distance_sensors:
            flat = (C.c_double * (3 * len(distance_sensors)))(
                *[v for sensor in distance_sensors for v in sensor])
            # Tracking wheels drift far less than drive encoders: trust them
            # more. Variance per inch: 0.09 is ~3 in per 100 in, 0.005 ~0.7.
            along_var, side_var = ODOM_VAR[tracking_mode]
            # Feed back at most 60% of the distance moved each tick, plus
            # 0.002 in: fast enough to follow drive-encoder drift, still
            # enough that a robot settling on a target sees a steady pose.
            lib.sim_filter_enable(flat, len(distance_sensors), along_var, side_var, 0.002, 0.6)
        # The simulated GPS: 0.012 m (0.47 in) noise, 5% stale reads. Assume
        # 1 in per reading, PoseFusion's default.
        if gps:
            lib.sim_gps_enable(*ODOM_VAR[tracking_mode], 1.0)
            if gps_latency_known and not lib.sim_set_gps_latency(self.gps_latency_ms):
                raise ValueError("the filter refused the GPS latency")
        if accelerometer:
            if tracking_mode in ("two", "horizontal"):
                raise ValueError("the accelerometer stands in for a horizontal tracking wheel; "
                                 f"tracking mode {tracking_mode} has one")
            top_ips = chassis.theoretical_free_speed() / INCH
            self.accelerometer = SimulatedAccelerometer(accelerometer, seed, top_ips)
            if not lib.sim_use_accelerometer(*self.accelerometer.told_mount):
                raise ValueError("odometry refused the accelerometer")
            # Standing still before the motion, as a robot does after
            # calibrating its IMU: odometry learns the accelerometer's zero.
            self.advance_idle(ACCELEROMETER_STILL_MS)
        # When the motion starts; elapsed times count from here.
        self.motion_start_t = self.sim.t
        if wall_sensor:
            lib.sim_set_wall_check(wall_sensor["expected_in"], wall_sensor["tolerance_in"])

    def set_slew(self, speed_up, slow_down):
        if not all(isinstance(value, (int, float)) and math.isfinite(value) and 0 < value <= 12
                   for value in (speed_up, slow_down)):
            raise ValueError("speed-up and slow-down limits must be in (0, 12] V per 10 ms")
        self.lib.sim_set_slew(speed_up, slow_down)

    def set_tuning(self, tuning):
        if not isinstance(tuning, dict) or set(tuning) - DEFAULT_TUNING.keys():
            raise ValueError("unknown tuning keys")
        merged = dict(DEFAULT_TUNING, **tuning)
        if any(isinstance(value, bool) or not isinstance(value, (int, float)) or
               not math.isfinite(value) or not 0 <= value <= 100 for value in merged.values()):
            raise ValueError("PID gains must be finite values in [0, 100]")
        self.lib.sim_set_gains((C.c_double * 9)(*merged.values()))

    def set_pose(self, x, y, heading):
        if not all(math.isfinite(v) for v in (x, y, heading)):
            raise ValueError("start pose must be finite")
        theta = -math.radians(heading)
        if self.back_is_front:
            theta += math.pi
        self.sim.set_pose(y * self.inch, -x * self.inch, theta)
        self.last_heading = self.unwrapped_heading = theta
        self.lib.sim_set_pose(x, y, heading)

    def mclib_heading(self, theta):
        """mclib's heading, degrees clockwise, of the robot whose chassis faces @p theta in vexsim."""
        heading = -math.degrees(theta)
        return heading + 180.0 if self.back_is_front else heading

    def capture(self):
        estimate, truth = self.pose(), self.truth()
        frame = dict(t=self.sim.t, estimated_x=estimate[0], estimated_y=estimate[1],
                    estimated_heading=estimate[2], true_x=truth[0], true_y=truth[1],
                    true_heading=truth[2], left_mode=self.commands[0][0],
                    left_volts=self.commands[0][1], right_mode=self.commands[1][0],
                    right_volts=self.commands[1][1], battery_volts=self.sim.battery.voltage,
                    battery_amps=self.sim.battery.current,
                    speed_ips=self.sim.state.speed / self.inch,
                    odometry_error_in=math.dist(estimate[:2], truth[:2]))
        # Body velocities and IMU use mclib's right-positive / clockwise frame.
        # Motor encoder positions are raw (not controller-tared), side RPM is
        # the mean sampled encoder RPM, current is summed winding magnitude,
        # and temperature is the hottest motor on each side.
        frame.update(forward_speed_ips=self.forward_sign * self.sim.state.u / self.inch,
                     lateral_speed_ips=-self.forward_sign * self.sim.state.v / self.inch,
                     yaw_rate_dps=-math.degrees(self.sim.state.r),
                     imu_heading_deg=self.mclib_heading(self.sim.imu.heading),
                     imu_rate_dps=-math.degrees(self.sim.imu.rate),
                     body_length_in=self.sim.chassis.length / self.inch,
                     body_width_in=self.sim.chassis.width / self.inch)
        for label, units in zip(("left", "right"), self.side_units):
            frame[f"{label}_wheel_angle_rad"] = self.forward_sign * sum(u.angle for u in units) / len(units)
        for side, (label, motors) in enumerate(zip(("left", "right"), self.sides)):
            encoder_deg, encoder_rpm = self.side_encoders(side)
            frame.update({f"{label}_encoder_deg": encoder_deg,
                          f"{label}_encoder_rpm": encoder_rpm,
                          f"{label}_current_amps": sum(abs(m.current) for m in motors),
                          f"{label}_temp_c": max(m.temperature for m in motors)})
        for label, name, sign in (("parallel", "track_parallel", 1),
                                  ("perpendicular", "track_perp", -1)):
            unit = next((u for u in self.sim.chassis.wheel_units if u.name == name), None)
            frame[f"{label}_tracker_in"] = (sign * self.forward_sign * self.sim.tracking[name].position
                                            * unit.radius / self.inch
                                            if self.tracking_mode != "drive" and unit is not None else None)
        values = (C.c_double * 10)(*[math.nan] * 10)
        if hasattr(self.lib, "sim_motion_telemetry"):
            self.lib.sim_motion_telemetry(values)
        frame["controller_phase"] = (CONTROLLER_PHASES[int(values[0])]
                                     if math.isfinite(values[0]) and values[0].is_integer()
                                     and 0 <= values[0] < len(CONTROLLER_PHASES) else None)
        for field, value in zip(CONTROLLER_FIELDS, values[1:]):
            frame[f"controller_{field}"] = (None if not math.isfinite(value) else
                                            bool(value) if field.endswith("limited") else value)
        return frame

    def advance_idle(self, millis):
        """Advance powered/braked physics with real sensor-based C++ odometry."""
        if not isinstance(millis, int) or not 0 <= millis <= 120000:
            raise ValueError("idle duration must be 0..120000 integer milliseconds")
        for offset in range(0, millis, 10):
            self.lib.sim_refresh(min(10, millis - offset))
        if self.exceptions:
            raise RuntimeError("; ".join(self.exceptions))

    def side_encoders(self, side):
        """Mean encoder position (deg) and speed (rpm) of one drive side, as
        mclib's MotorGroup reads them."""
        motors, scales = self.sides[side], self.reading_scales[side]
        encoders = [self.sim.encoders[m.name] for m in motors]
        degrees = sum(math.degrees(e.position) * scale for e, scale in zip(encoders, scales)) / len(motors)
        rpm = sum(e.velocity * scale for e, scale in zip(encoders, scales)) * 30 / math.pi / len(motors)
        return self.forward_sign * degrees, self.forward_sign * rpm

    def write(self, side, mode, volts):
        try:
            if not math.isfinite(volts):
                raise ValueError(f"invalid motor voltage {volts}")
            # Match MotorGroup::setVoltage: clamp to the rail, then integer mV.
            clamped = max(-12.0, min(12.0, volts))
            volts = math.trunc(clamped * 1000) / 1000
            self.commands[side] = (mode, volts)
            self.peak_command = max(self.peak_command, abs(volts))
            for motor, listed in zip(self.sides[side], self.listed_5_5w[side]):
                if mode != 0:
                    motor.stop(self.modes[mode - 1])
                elif listed:
                    motor.set_voltage(self.forward_sign
                                      * math.trunc(self.lib.sim_volts_for_5_5w_motor(clamped) * 1000) / 1000)
                else:
                    motor.set_voltage(self.forward_sign * volts)
        except Exception as error:
            self.exceptions.append(str(error))
            self.sim.stop_all(self.modes[1])

    def advance(self, millis, sample):
        try:
            if millis:
                self.control_trace.append(self.capture())
                if self.on_capture is not None:
                    self.on_capture(self.control_trace[-1])
            for _ in range(millis):
                self.step_world(0.001)
            heading = self.sim.imu.heading
            self.unwrapped_heading += math.remainder(heading - self.last_heading, 2 * math.pi)
            self.last_heading = heading
            reading = sample.contents
            reading.millis = round(self.sim.t * 1000)
            reading.heading = self.mclib_heading(self.unwrapped_heading)
            for side, name in enumerate(("left", "right")):
                degrees, rpm = self.side_encoders(side)
                setattr(reading, name, degrees)
                setattr(reading, name + "_rpm", rpm)
            if self.tracking_mode != "drive" and "track_parallel" in self.sim.tracking:
                reading.vertical = self.forward_sign * math.degrees(self.sim.tracking["track_parallel"].position)
            if self.tracking_mode != "drive":
                # The perpendicular wheel rolls left-positive in vexsim;
                # mclib's horizontal tracking measurement is right-positive.
                reading.horizontal = -self.forward_sign * math.degrees(self.sim.tracking["track_perp"].position)
            reading.current_ma = sum(abs(m.current) for m in self.sim.motors) * 1000 / len(self.sim.motors)
            reading.battery_mv = self.sim.battery.voltage * 1000
            reading.accel_right_ips2, reading.accel_forward_ips2 = (
                self.accelerometer.read(self.sim, self.inch, self.truth()) if self.accelerometer
                else (math.nan, math.nan))
            if self.distance_sensors and reading.millis - self.last_distance_ms >= 20:
                self.last_distance_ms = reading.millis
                truth = self.truth()
                for index, sensor in enumerate(self.distance_sensors):
                    value = box_range(truth, sensor)
                    if value is not None:
                        value += self.distance_rng.gauss(0.0, 0.02 * value)
                        self.lib.sim_filter_reading(index, value)
            if self.wall_sensor:
                wall_range = box_range(self.truth(), self.wall_sensor["sensor"])
                self.lib.sim_wall_reading(-1.0 if wall_range is None else wall_range)
            if self.gps:
                gps = self.sim.gps
                # vexsim: x forward from the start, y left, theta CCW.
                self.gps_taken.append((reading.millis, int(gps.valid), -gps.y / self.inch,
                                       gps.x / self.inch, -math.degrees(gps.heading)))
                arrived = [taken for taken in self.gps_taken
                           if taken[0] <= reading.millis - self.gps_latency_ms]
                if arrived:
                    _, reading.gps_valid, reading.gps_x, reading.gps_y, reading.gps_heading = arrived[-1]
                    self.gps_taken = self.gps_taken[len(arrived) - 1:]
                else:
                    reading.gps_valid = 0
            triggered = self.sim.t >= 0.25
            self.fault_injected |= triggered and self.fault is not None
            reading.disabled = triggered and self.fault == "disabled"
            reading.cancel = (triggered and self.fault == "cancel") or bool(self.exceptions)
            if triggered and self.fault == "imu":
                reading.heading = math.nan
            if triggered and self.fault == "encoder":
                reading.left = math.nan
            if self.sim.t > self.sim_time_limit:
                raise RuntimeError("motion exceeded its simulated-time guard")
        except Exception as error:
            self.exceptions.append(str(error))
            sample.contents.cancel = 1
            sample.contents.heading = math.nan

    def run(self, action, a=0, b=0, heading=0, timeout=4000, direction=1,
            stop=True, volts=12, current=1000, lead=0.5, min_volts=-1.0):
        """@p min_volts is the motion's min_speed; negative is mclib's default."""
        if not math.isfinite(lead) or not 0 <= lead < 1:
            raise ValueError("boomerang lead must be in [0, 1)")
        if not math.isfinite(min_volts) or min_volts > volts:
            raise ValueError("min_volts must be finite and at most volts")
        self.lib.sim_set_lead(lead)
        self.lib.sim_set_min_volts(min_volts)
        result = self.lib.sim_run(action, a, b, heading, timeout, direction, stop, volts, current)
        if self.exceptions:
            raise RuntimeError("; ".join(self.exceptions))
        return result

    def set_ramsete(self, feedforward, b=50.0, zeta=0.7, accel=60.0, lateral=60.0):
        """Tune followTrajectory() from a measure_feedforward() result: plan at
        70% of the measured top speed."""
        self.lib.sim_set_ramsete(feedforward["ks"], feedforward["kv"], b, zeta,
                                 0.7 * feedforward["top_ips"], accel, lateral,
                                 feedforward["track_in"])

    def use_profiled_moves(self, feedforward, kp=PROFILED_KP, kd=PROFILED_KD,
                           top_fraction=PROFILED_TOP_FRACTION, accel=PROFILED_ACCEL,
                           decel=PROFILED_DECEL, jerk=PROFILED_JERK):
        """driveTo(), turnToAngle(), swing() and moveToPoint() on a planned
        speed, from a measure_feedforward() result. Call set_ramsete() first:
        the bridge takes the feedforward and track width from it."""
        if self.lib.sim_use_profiled_moves(feedforward["ka"], feedforward["turn_ks"],
                                           feedforward["turn_kv"], feedforward["turn_ka"], kp, kd,
                                           top_fraction * feedforward["top_ips"], accel,
                                           decel, jerk):
            raise ValueError("useProfiledMoves() refused the config")

    def follow(self, points, reversed=False, timeout=4000, volts=12):
        """followTrajectory() along a spline from the current pose through
        @p points, a list of (x, y) in inches. Returns the MotionResult int."""
        flat = (C.c_double * (2 * len(points)))(*[v for point in points for v in point])
        result = self.lib.sim_follow_spline(flat, len(points), int(reversed), timeout, volts)
        if self.exceptions:
            raise RuntimeError("; ".join(self.exceptions))
        if result < 0:
            raise ValueError("The follow points don't make a path: two in a row are the same")
        return result

    def filter_state(self):
        """PoseFilter pose (odometry frame), accepted, rejected, sigma."""
        state = (C.c_double * 6)()
        self.lib.sim_filter_state(state)
        return list(state)

    def plan(self, start, points, reversed=False, max_states=1000):
        """Plan (don't drive) a spline from @p start (x, y) through @p points
        with the set_ramsete() limits: [(t, x, y, speed), ...], or None."""
        flat = (C.c_double * (2 * len(points)))(*[v for point in points for v in point])
        out = (C.c_double * (4 * max_states))()
        count = self.lib.sim_plan_spline(start[0], start[1], flat, len(points), int(reversed),
                                         out, max_states)
        if count < 0:
            return None
        return [tuple(out[4 * i:4 * i + 4]) for i in range(count)]

    def pose(self):
        pose = (C.c_double * 3)()
        self.lib.sim_pose(pose)
        return list(pose)

    def commanded_heading(self):
        """Read the actual C++ heading target, including safety-abort resets."""
        return self.lib.sim_heading_target()

    def last_integrated_pose(self):
        pose = (C.c_double * 3)()
        self.lib.sim_last_integrated_pose(pose)
        return list(pose)

    def truth(self):
        state = self.sim.state
        # vexsim: +X forward, +Y left, CCW. mclib: +Y forward, +X right, CW.
        return [-state.y / self.inch, state.x / self.inch, self.mclib_heading(state.theta)]

    def stopped(self):
        return all(mode != 0 or volts == 0 for mode, volts in self.commands)


# 144 in perimeter around the start, in mclib's frame (+X right, +Y forward).
BOX_HALF_IN = 72.0
# Two on the left, 10 in apart front to back; one right; one back.
SENSOR_LAYOUT = [(-6.0, 5.0, -90.0), (-6.0, -5.0, -90.0), (6.0, 0.0, 90.0), (0.0, -6.0, 180.0)]


def front_wall_sensor(expected_in):
    return {"sensor": (0.0, 6.0, 0.0), "expected_in": expected_in, "tolerance_in": 1.0}


def box_range(truth, sensor, max_range=78.0):
    """True range from a sensor on the robot to the box walls, or None."""
    x, y, heading = truth
    right, forward, rel = sensor
    theta = math.radians(heading)
    ox = x + right * math.cos(theta) + forward * math.sin(theta)
    oy = y - right * math.sin(theta) + forward * math.cos(theta)
    aim = math.radians(heading + rel)
    dx, dy = math.sin(aim), math.cos(aim)
    best = math.inf
    for origin, direction in ((ox, dx), (oy, dy)):
        for wall in (BOX_HALF_IN, -BOX_HALF_IN):
            if abs(direction) > 1e-9:
                t = (wall - origin) / direction
                if t > 0:
                    best = min(best, t)
    return best if best <= max_range else None


def measure_feedforward(lib, preset, tracking_mode, cache, traction="none", frame=None):
    """kS, kV and kA for one side of @p preset with @p traction wheels ("none",
    "middle" or "all") and, under the Override cascade robot, its @p frame
    (length_in, width_in, mass_lb), measured in the simulator.

    Holds 4 V and then 8 V on both sides for 1.5 s each and fits
    V = kS + kV * speed through the two steady speeds - the same measurement
    docs/motion.md asks for on a real robot. kA is the least-squares fit of
    the voltage left over, V - kS - kV * speed, against the acceleration while
    the 4 V hold speeds up: from 8 V the drive speeds up at its grip or
    current limit, about 210 in/s^2 on six_motor_450, not at what the
    voltage asks for. Then spins in place at 6 V per side for the effective
    track width, 2 * (V - kS) / kV / turn rate, and at 4 V and 8 V for the
    turning kS, kV and kA (from 4 V), with the wheel speed taken as the turn
    rate times half the effective track width.
    """
    key = (preset, tracking_mode, traction, tuple(sorted((frame or {}).items())))
    if key not in cache:
        speeds, traces = [], []
        for volts in (4.0, 8.0):
            bridge = PhysicsBridge(lib, preset, tracking_mode=tracking_mode, traction=traction, frame=frame)
            bridge.run(11, timeout=1500, volts=volts)
            speeds.append(bridge.sim.state.speed / bridge.inch)
            traces.append(bridge.control_trace)
        kv = 4.0 / (speeds[1] - speeds[0])
        ks = 4.0 - kv * speeds[0]
        top = (12.0 - ks) / kv
        ka = fit_acceleration_gain(traces[0], ks, kv)
        bridge = PhysicsBridge(lib, preset, tracking_mode=tracking_mode, traction=traction, frame=frame)
        bridge.run(12, timeout=1500, volts=6.0)
        turn_rate = abs(bridge.sim.state.r)
        track = 2 * (6.0 - ks) / kv / turn_rate
        spin_speeds, spin_traces = [], []
        for volts in (4.0, 8.0):
            bridge = PhysicsBridge(lib, preset, tracking_mode=tracking_mode, traction=traction, frame=frame)
            bridge.run(12, timeout=1500, volts=volts)
            spin_speeds.append(abs(bridge.sim.state.r) * track / 2)
            spin_traces.append([dict(t=frame["t"], left_volts=abs(frame["left_volts"]),
                                     forward_speed_ips=math.radians(abs(frame["yaw_rate_dps"])) * track / 2)
                                for frame in bridge.control_trace])
        turn_kv = 4.0 / (spin_speeds[1] - spin_speeds[0])
        turn_ks = 4.0 - turn_kv * spin_speeds[0]
        turn_ka = fit_acceleration_gain(spin_traces[0], turn_ks, turn_kv)
        cache[key] = dict(ks=ks, kv=kv, ka=ka, top_ips=top, track_in=track,
                          turn_ks=turn_ks, turn_kv=turn_kv, turn_ka=turn_ka)
        print(f"{preset}{'' if traction == 'none' else f', {traction} traction'}: kS={ks:.3f} V, kV={kv:.4f} V/(in/s), kA={ka:.4f} V/(in/s^2), "
              f"top={top:.1f} in/s, effective track={track:.2f} in; turning kS={turn_ks:.3f} V, "
              f"kV={turn_kv:.4f} V/(in/s), kA={turn_ka:.4f} V/(in/s^2)", flush=True)
    return cache[key]


def fit_acceleration_gain(trace, ks, kv, min_speed_ips=2.0, min_accel_ips2=20.0):
    """kA from a constant-voltage run's control trace, with central-difference
    accelerations, over the ticks where the robot is moving and speeding up."""
    leftover_times_accel = accel_squared = 0.0
    for before, frame, after in zip(trace, trace[1:], trace[2:]):
        accel = ((after["forward_speed_ips"] - before["forward_speed_ips"]) /
                 (after["t"] - before["t"]))
        if frame["forward_speed_ips"] < min_speed_ips or accel < min_accel_ips2:
            continue
        leftover = frame["left_volts"] - ks - kv * frame["forward_speed_ips"]
        leftover_times_accel += leftover * accel
        accel_squared += accel * accel
    if not accel_squared:
        raise RuntimeError("the hold never sped up fast enough to fit kA")
    return leftover_times_accel / accel_squared


# The robot's owner's Override cascade drive has one sideways tracking wheel
# and no forward one, so it runs with drive encoders alone or with that wheel.
CASCADE_TRACKING_MODES = ("drive", "horizontal")


MOVES = (
    ("drive_forward", 1, {"a": 24}, (0, 24), 0),
    ("drive_reverse", 1, {"a": -24}, (0, -24), 0),
    ("turn_right", 0, {"a": 90}, None, 90),
    ("turn_left", 0, {"a": -90}, None, -90),
    ("turn_to_point", 5, {"a": 24, "b": 24}, None, 45),
    ("point_forward", 6, {"b": 24}, (0, 24), 0),
    ("point_diagonal", 6, {"a": 24, "b": 24}, (24, 24), None),
    ("boomerang", 7, {"a": 24, "b": 24, "heading": 90}, (24, 24), 90),
    # moveToPose(): the boomerang's target on a planned curve (RAMSETE).
    ("pose", 14, {"a": 24, "b": 24, "heading": 90, "lead": 0.4}, (24, 24), 90),
    ("pose_reverse", 14, {"a": 24, "b": -24, "heading": -90, "direction": -1,
                          "lead": 0.4}, (24, -24), -90),
    ("arc", 2, {"a": 90, "b": 24}, (24, 24), 90),
    ("reverse_arc", 3, {"a": -90, "b": 24}, (24, -24), -90),
    # curveCircle() / curveCircleReverse() after useRamseteForArcs().
    ("arc_ramsete_config", 2, {"a": 90, "b": 24}, (24, 24), 90),
    ("reverse_arc_ramsete_config", 3, {"a": -90, "b": 24}, (24, -24), -90),
    # The same two arcs through followTrajectory() (RAMSETE).
    ("ramsete_arc", 9, {"a": 90, "b": 24}, (24, 24), 90),
    ("ramsete_reverse_arc", 10, {"a": -90, "b": 24}, (24, -24), -90),
    ("ramsete_s_curve", 13, {"b": 24}, (48, 48), 0),
    ("swing", 4, {"a": 90}, None, 90),
)


def move_tolerance(name, action):
    return (1.5 if action in (7, 14) else
            2.5 if name.endswith("_ramsete_config") else
            5.5 if action in (2, 3) else 2.5)


#: The drives the basic moves run on: (name prefix, vexsim preset, traction wheels)
MOVE_DRIVES = (("four_motor_200", "four_motor_200", "none"), ("six_motor_450", "six_motor_450", "none"),
               ("speed_base", "speed_base", "none"), ("override_cascade", "override_cascade", "none"),
               ("six_motor_450_middle_traction", "six_motor_450", "middle"), ("six_motor_55w", "six_motor_55w", "none"))


def scenarios():
    for label, preset, traction in MOVE_DRIVES:
        for name, action, args, target, angle in MOVES:
            yield dict(name=f"{label}/{name}", preset=preset, action=action,
                       args=dict(args), target=target, angle=angle,
                       options={} if traction == "none" else {"traction": traction},
                       tracking_modes=(CASCADE_TRACKING_MODES if preset == "override_cascade"
                                       else TRACKING_MODES),
                       position_tolerance=move_tolerance(name, action))
    # The stopping moves on a planned speed (useProfiledMoves()), on every
    # drive, against the same targets and tolerances.
    for preset in ("four_motor_200", "six_motor_450", "speed_base", "override_cascade"):
        for name, action, args, target, angle in (
            ("drive_forward", 1, {"a": 24}, (0, 24), 0),
            ("drive_reverse", 1, {"a": -24}, (0, -24), 0),
            ("turn_right", 0, {"a": 90}, None, 90),
            ("turn_left", 0, {"a": -90}, None, -90),
            ("point_forward", 6, {"b": 24}, (0, 24), 0),
            ("point_diagonal", 6, {"a": 24, "b": 24}, (24, 24), None),
            ("swing", 4, {"a": 90}, None, 90),
        ):
            yield dict(name=f"profiled/{preset}/{name}", preset=preset, action=action,
                       args=dict(args), target=target, angle=angle, profiled=True,
                       tracking_modes=(CASCADE_TRACKING_MODES if preset == "override_cascade"
                                       else TRACKING_MODES),
                       position_tolerance=2.5)
    # The same moves with a PoseFilter correcting odometry from four wall
    # distance sensors. Mostly matters with drive encoders only, whose
    # odometry drifts 4-10 in on these moves.
    for preset in ("four_motor_200", "six_motor_450", "speed_base"):
        for name, action, args, target, angle in (
            ("point_diagonal", 6, {"a": 24, "b": 24}, (24, 24), None),
            ("boomerang", 7, {"a": 24, "b": 24, "heading": 90}, (24, 24), 90),
            ("arc", 2, {"a": 90, "b": 24}, (24, 24), 90),
            ("reverse_arc", 3, {"a": -90, "b": 24}, (24, -24), -90),
            ("ramsete_arc", 9, {"a": 90, "b": 24}, (24, 24), 90),
        ):
            yield dict(name=f"fusion/{preset}/{name}", preset=preset, action=action,
                       args=dict(args), target=target, angle=angle,
                       options={"distance_sensors": SENSOR_LAYOUT},
                       position_tolerance=(1.5 if action == 7 else
                                           5.5 if action in (2, 3) else 2.5))
    # The same moves with the GPS instead of distance sensors.
    for preset in ("four_motor_200", "six_motor_450", "speed_base"):
        for name, action, args, target, angle in (
            ("point_diagonal", 6, {"a": 24, "b": 24}, (24, 24), None),
            ("boomerang", 7, {"a": 24, "b": 24, "heading": 90}, (24, 24), 90),
            ("arc", 2, {"a": 90, "b": 24}, (24, 24), 90),
            ("ramsete_arc", 9, {"a": 90, "b": 24}, (24, 24), 90),
        ):
            yield dict(name=f"gps/{preset}/{name}", preset=preset, action=action,
                       args=dict(args), target=target, angle=angle, options={"gps": True},
                       position_tolerance=(1.5 if action == 7 else
                                           5.5 if action in (2, 3) else 2.5))
    # Every move again with no sideways wheel: odometry adds the slide the
    # accelerometer works out, through the accelerometer errors in
    # IMU_REALISM.
    for preset in ("four_motor_200", "six_motor_450", "speed_base", "override_cascade"):
        for name, action, args, target, angle in MOVES:
            yield dict(name=f"imu/{preset}/{name}", preset=preset, action=action,
                       args=dict(args), target=target, angle=angle,
                       options={"accelerometer": "realistic"},
                       tracking_modes=(("drive",) if preset == "override_cascade" else ("drive", "vertical")),
                       position_tolerance=move_tolerance(name, action))
    # The GPS readings arriving 50 ms after they were taken, and PoseFusion
    # told so. How late the real GPS is, VEX doesn't say; 50 ms is a guess.
    for preset in ("four_motor_200", "six_motor_450", "speed_base"):
        for name, action, args, target, angle in (
            ("point_diagonal", 6, {"a": 24, "b": 24}, (24, 24), None),
            ("arc", 2, {"a": 90, "b": 24}, (24, 24), 90),
            ("ramsete_arc", 9, {"a": 90, "b": 24}, (24, 24), 90),
        ):
            yield dict(name=f"gps_late/{preset}/{name}", preset=preset, action=action,
                       args=dict(args), target=target, angle=angle,
                       options={"gps": True, "gps_latency_ms": 50, "gps_latency_known": True},
                       position_tolerance=(5.5 if action in (2, 3) else 2.5))
    for name, options in (("low_battery", {"soc": 0.08}),
                          ("low_grip", {"friction": 0.65}),
                          ("encoder_heading", {"encoder_heading": True})):
        yield dict(name=f"stress/{name}", preset="six_motor_450", action=0,
                   args={"a": 90}, angle=90, options=options)
    # RAMSETE under the same stresses, with feedforward measured on a healthy
    # robot, and starting 3.6 in and 8 deg off the planned path.
    for name, options in (("ramsete_low_battery", {"soc": 0.08}),
                          ("ramsete_low_grip", {"friction": 0.65}),
                          ("ramsete_off_path_start", {"start_pose": (3.0, -2.0, 8.0)})):
        yield dict(name=f"stress/{name}", preset="six_motor_450", action=9,
                   args={"a": 90, "b": 24}, target=(24, 24), angle=90,
                   options=options, position_tolerance=2.5)
    # curveCircleReverse() only backs round a centre on the right to a lower
    # heading. To a higher one it returns InvalidValue without moving.
    reverse_arc = 3

    def safety_args(action, **extra):
        return {"a": -60 if action == reverse_arc else 60, "b": 24, "stop": False, **extra}

    for fault in ("cancel", "disabled", "imu", "encoder"):
        for action in (0, 1, 2, 3, 4, 5, 6, 7, 9):
            yield dict(name=f"safety/{fault}/{action}", preset="six_motor_450",
                       action=action, args=safety_args(action),
                       options={"fault": fault}, safety=True)
    for action in (0, 1, 2, 3, 4, 5, 6, 7, 9):
        yield dict(name=f"safety/timeout/{action}", preset="six_motor_450",
                   action=action, args=safety_args(action, timeout=200),
                   timeout_safety=True)
    for name, options, threshold, expected in (
        ("no_contact", {}, 2500, False),
        ("locked_default_threshold", {"locked": True}, 1000, True),
        ("locked_2000mA_threshold", {"locked": True}, 2000, True),
        ("body_pinned_wheels_free", {"constrained": True}, 2000, False),
        # Held still where a front sensor reads the 66 in it expects at the
        # wall, and held still where it expects 2 in: something other than
        # the wall stopped the robot, so the pose stays.
        ("locked_sensor_agrees", {"locked": True, "wall_sensor": front_wall_sensor(66.0)}, 1000, True),
        ("locked_sensor_disagrees", {"locked": True, "wall_sensor": front_wall_sensor(2.0)}, 1000, False),
    ):
        yield dict(name=f"wall/{name}", preset="six_motor_450", action=8,
                   args={"a": 50, "b": 60, "heading": 0, "timeout": 800,
                         "volts": 6, "current": threshold}, options=options,
                   wall_expected=expected)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vexsim", type=Path, default=ROOT.parent / "vexsim")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--filter", default="", help="Run names containing this substring")
    parser.add_argument("--tracking-mode", choices=TRACKING_MODES, default="drive",
                        help="Drive encoders (baseline) or two modeled passive tracking wheels")
    parser.add_argument("--motion-timeout-ms", type=int, default=4000,
                        help="Deadline for nominal motion cases (default: 4000)")
    parser.add_argument("--ramsete-b", type=float, default=50.0,
                        help="RAMSETE b for the ramsete_* scenarios, SI units (default: 50)")
    parser.add_argument("--ramsete-zeta", type=float, default=0.7,
                        help="RAMSETE zeta for the ramsete_* scenarios (default: 0.7)")
    parser.add_argument("--ramsete-accel", type=float, default=60.0,
                        help="Planned acceleration for the ramsete_* scenarios, in/s^2 (default: 60)")
    parser.add_argument("--accelerometer", choices=("ideal", "realistic"),
                        help="Give every scenario's odometry the accelerometer: vexsim's reading, "
                             "or with IMU_REALISM's errors. Not with a horizontal tracking wheel.")
    args = parser.parse_args()
    if args.accelerometer and args.tracking_mode in ("two", "horizontal"):
        parser.error("--accelerometer stands in for a horizontal tracking wheel; "
                     f"tracking mode {args.tracking_mode} has one")
    cases = [case for case in scenarios() if args.filter in case["name"] and
             args.tracking_mode in case.get("tracking_modes", TRACKING_MODES)]
    if not cases:
        parser.error("no scenarios matched --filter")
    if args.accelerometer:
        for case in cases:
            if not (case.get("safety") or case.get("timeout_safety") or "wall_expected" in case):
                case["options"] = dict(case.get("options", {}), accelerometer=args.accelerometer)
    if not 0 < args.motion_timeout_ms <= 20000:
        parser.error("--motion-timeout-ms must be between 1 and 20000")
    for case in cases:
        if not case.get("safety") and not case.get("timeout_safety") and "wall_expected" not in case:
            case["args"]["timeout"] = args.motion_timeout_ms
            # followTrajectory() settles after the plan: a turn, then either a
            # straight correction or a back-off and re-approach. Give it twice
            # the single-motion limit.
            if case["action"] in (9, 10, 13, 14) or case["name"].endswith("_ramsete_config"):
                case["args"]["timeout"] = 2 * args.motion_timeout_ms
    sys.path.insert(0, str(args.vexsim.resolve()))
    destination = (args.output or Path(tempfile.mkdtemp(prefix="mclib-vexsim-"))).resolve()
    destination.mkdir(parents=True, exist_ok=True)
    print(f"Artifacts: {destination}", flush=True)
    lib = build(destination)
    rows = []
    feedforward_cache = {}
    for case in cases:
        feedforward = None
        if (case["action"] in (9, 10, 13, 14) or case["name"].endswith("_ramsete_config")
                or case.get("profiled")):
            feedforward = measure_feedforward(lib, case["preset"], args.tracking_mode,
                                              feedforward_cache, case.get("options", {}).get("traction", "none"))
        bridge = PhysicsBridge(lib, case["preset"], tracking_mode=args.tracking_mode,
                               **case.get("options", {}))
        if feedforward is not None:
            bridge.set_ramsete(feedforward, b=args.ramsete_b, zeta=args.ramsete_zeta,
                               accel=args.ramsete_accel)
            if case["name"].endswith("_ramsete_config"):
                lib.sim_arcs_use_ramsete(1)
            if case.get("profiled"):
                bridge.use_profiled_moves(feedforward)
        error = None
        try:
            wall_result = bridge.run(case["action"], **case["args"])
        except RuntimeError as failure:
            error = str(failure)
            wall_result = 0
        elapsed = bridge.sim.t - bridge.motion_start_t
        estimated_at_exit = bridge.pose()
        truth_at_exit = bridge.truth()
        # Include actual coast/hold drift after the control routine returns.
        for _ in range(300):
            bridge.sim.step(0.001)
        truth = bridge.truth()
        position_error = (math.hypot(truth[0] - case["target"][0], truth[1] - case["target"][1])
                          if case.get("target") else None)
        heading_error = (abs(math.remainder(truth[2] - case["angle"], 360))
                         if case.get("angle") is not None else None)
        met_deadline = elapsed < case["args"].get("timeout", 4000) / 1000 - 0.0005
        passed = bridge.stopped() and error is None
        if not case.get("safety") and not case.get("timeout_safety") and "wall_expected" not in case:
            passed &= met_deadline
        if position_error is not None:
            passed &= position_error <= case.get("position_tolerance", 2.5)
        if heading_error is not None:
            passed &= heading_error <= 5
        if case.get("safety"):
            passed &= bridge.fault_injected and 0.25 <= elapsed <= 0.27 and bridge.peak_command > 0
        if case.get("timeout_safety"):
            passed &= 0.20 <= elapsed <= 0.22 and bridge.peak_command > 0
        if "wall_expected" in case:
            passed &= bool(wall_result) == case["wall_expected"]
            if not wall_result:
                passed &= all(abs(a - b) < 1e-9 for a, b in
                              zip(estimated_at_exit, bridge.last_integrated_pose()))
            else:
                passed &= all(abs(a - b) < 1e-9 for a, b in
                              zip(estimated_at_exit, (50, 60, 0)))
        if bridge.distance_sensors or bridge.gps:
            fused = bridge.filter_state()
            filter_info = dict(filter_error_at_exit_in=math.dist(fused[:2], truth_at_exit[:2]),
                               filter_accepted=int(fused[3]), filter_rejected=int(fused[4]),
                               filter_sigma_in=fused[5])
        else:
            filter_info = {}
        row = dict(name=case["name"], passed=bool(passed), elapsed=round(elapsed, 3),
                   tracking_mode=args.tracking_mode,
                   true_pose=truth, estimated_pose_at_exit=estimated_at_exit,
                   true_pose_at_exit=truth_at_exit,
                   odometry_error_at_exit_in=math.dist(estimated_at_exit[:2], truth_at_exit[:2]),
                   position_error_in=position_error, heading_error_deg=heading_error,
                   stopped=bridge.stopped(), peak_command_V=bridge.peak_command,
                   met_deadline=met_deadline, error=error,
                   wall_success=bool(wall_result) if case["action"] == 8 else None,
                   **filter_info)
        rows.append(row)
        stem = case["name"].replace("/", "_")
        bridge.sim.log.to_csv(str(destination / (stem + ".csv")))
        if bridge.control_trace:
            with (destination / (stem + "_control.csv")).open("w", newline="") as file:
                writer = csv.DictWriter(file, fieldnames=list(bridge.control_trace[0]))
                writer.writeheader()
                writer.writerows(bridge.control_trace)
        print(f"{'PASS' if passed else 'FAIL'} {case['name']}: "
              f"{elapsed:.2f}s position_error={position_error} heading_error={heading_error}", flush=True)
    (destination / "results.json").write_text(json.dumps(rows, indent=2, allow_nan=False) + "\n")
    failed = sum(not row["passed"] for row in rows)
    print(f"{len(rows) - failed}/{len(rows)} scenarios passed. Results: {destination / 'results.json'}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
