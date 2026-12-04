#!/usr/bin/env python3
"""The mclib path planner: plan autonomous paths on a field and test them in
vexsim with mclib's real C++. Listens on localhost. Run it with a Python that
has mujoco and numpy (tests/vexsim/requirements.txt), such as vexsim's venv:

    ../vexsim/.venv/bin/python tests/vexsim/planner/server.py
"""
import argparse
from collections import OrderedDict
import copy
import importlib.util
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import queue
import random
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from urllib.parse import parse_qs, urlsplit
import uuid

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from batch import badness, batch_report, repeat_settings, run_outcome, variations, varied_project  # noqa: E402
from engine import ROOT, readiness, write_json  # noqa: E402
from export_cpp import YOU, export  # noqa: E402
from fields import cascade_drawing, drawings, use_vexsim  # noqa: E402
from geometry import designed_poses  # noqa: E402
from import_cpp import import_routine  # noqa: E402
from project import (FRAME_PRESETS, LIMITS, MEASURED_ROBOT_KEYS, ROBOT_FRAME, ProjectError, config,  # noqa: E402
                     measured_robot, measurement_name, step_name, strict_json, validate_project)
from three_files import ThreeMissing, asset as three_asset  # noqa: E402

FINISHED = {"finished", "broke_rule", "cancelled", "error"}
COMPLETED = {"finished", "broke_rule"}
STOPPED_EARLY = "The server stopped before this run finished."
#: A run keeps about 1.5 cores busy and holds about 400 MB.  On 24 threads, 8 at once finish one every
#: 13.6 s, against one every 61.5 s one at a time, though each takes 108 s instead of 61.5 s.
PARALLEL_RUNS = max(1, os.cpu_count() // 3)
STATIC = HERE / "static"
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".css": "text/css; charset=utf-8",
                 ".js": "text/javascript; charset=utf-8", ".svg": "image/svg+xml"}
EXAMPLES = HERE / "examples"
#: The Override field's meshes for the 3D view, which come with vexsim
CAD_FILES = {"/cad/view.json": ("view.json", "application/json; charset=utf-8"),
             "/cad/view.bin": ("view.bin", "application/octet-stream")}
PAGE_POLICY = ("default-src 'self'; style-src 'self'; script-src 'self'; img-src 'self' data: blob:; "
               "connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
FRAMED_PAGES = {"/field3d.html"}
FRAMED_POLICY = PAGE_POLICY.replace("frame-ancestors 'none'", "frame-ancestors 'self'")


class BusyError(Exception):
    pass


def engine_command(*arguments, vexsim, cache):
    return [sys.executable, "-B", str(HERE / "engine.py"), *map(str, arguments),
            "--vexsim", str(vexsim), "--cache", str(cache)]


def check_runnable(project):
    """The checks a run would fail in its first stage, so the page hears at once."""
    designed_poses(project)
    for index, step in enumerate(project["steps"]):
        if step["type"] == "path" and not step["points"]:
            raise ProjectError(f"{step_name(index, step)} has no points yet. Click on the field to add at least one.",
                               index)


SOURCE_SUFFIXES = {".c", ".cpp", ".h", ".hpp"}


def local_path(text):
    """@p text as a path on this computer. Under WSL a Windows path such as
    C:\\Users\\you\\robot is the same folder at /mnt/c/Users/you/robot."""
    drive = re.fullmatch(r"([A-Za-z]):[\\/]+(.*)", text)
    if drive and os.name == "posix":
        return Path("/mnt", drive.group(1).lower(), *re.split(r"[\\/]+", drive.group(2)))
    try:
        return Path(text).expanduser()
    except RuntimeError as error:
        raise ValueError(f"Nothing was written. {text} names a home folder this computer does not have.") from error


def robot_project(text):
    """The PROS project folder typed as @p text."""
    if not isinstance(text, str) or not text.strip():
        raise ValueError("Nothing was written. Type the folder of your robot project: the one that holds "
                         "project.pros.")
    folder = local_path(text.strip())
    if not folder.is_absolute():
        raise ValueError("Nothing was written. Give the robot project folder as a full path, such as "
                         f"/home/you/robot. Got {text.strip()}.")
    if not folder.is_dir():
        raise ValueError(f"Nothing was written. {folder} is not a folder on this computer.")
    if not (folder / "project.pros").is_file():
        raise ValueError(f"Nothing was written. {folder} has no project.pros, so it is not a PROS project.")
    return folder


def write_files(folder, files):
    """Write an export's files under @p folder and say what happened to each.
    A file that is the user's to edit is kept once it exists."""
    report = []
    for file in files:
        target = folder / file["path"]
        code = file["code"].encode()
        try:
            if target.exists() and file["owner"] == YOU:
                status = "kept"
            elif target.exists() and target.read_bytes() == code:
                status = "unchanged"
            else:
                status = "replaced" if target.exists() else "written"
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(code)
        except OSError as error:
            changed = [entry["path"] for entry in report if entry["status"] in ("written", "replaced")]
            before = f" Written before that: {', '.join(changed)}." if changed else " Nothing was written."
            raise ValueError(f"Could not write {target}: {error}.{before}") from error
        report.append(dict(path=file["path"], status=status))
    return report


def mentioned_in(folder, function, routine_path):
    """The first source file under @p folder, other than the routine's own,
    that names @p function: where it is already declared or run."""
    name = re.compile(rb"\b" + function.encode() + rb"\b")
    for top in ("src", "include"):
        for file in sorted((folder / top).rglob("*")):
            relative = file.relative_to(folder).as_posix()
            if file.suffix not in SOURCE_SUFFIXES or relative == routine_path or not file.is_file():
                continue
            try:
                found = name.search(file.read_bytes())
            except OSError as error:
                raise ValueError(f"Could not read {file}: {error}. Nothing was written.") from error
            if found:
                return relative
    return None


def measured_from_query(query):
    """The robot settings in a URL's query (MEASURED_ROBOT_KEYS), the frame's as numbers."""
    values = {key: query[key][0] for key in MEASURED_ROBOT_KEYS if key in query}
    for key in ROBOT_FRAME:
        if key in values:
            try:
                values[key] = float(values[key])
            except ValueError:
                raise ValueError(f"Robot: {ROBOT_FRAME[key]['label']} must be a number") from None
    return values


class Planner:
    """Starts every job in its own process, up to `parallel_runs` runs at
    once; this server never loads C++."""

    def __init__(self, output, vexsim, wall_timeout=900, parallel_runs=PARALLEL_RUNS):
        self.output, self.vexsim = Path(output).resolve(), Path(vexsim).resolve()
        self.cache = self.output / "cache"
        self._field_drawings = None
        self._robot_drawings = {}
        self.output.mkdir(parents=True, exist_ok=True)
        self.wall_timeout = wall_timeout
        self.jobs = OrderedDict()
        self.lock = threading.RLock()
        self.pending = queue.Queue(maxsize=LIMITS["queue_size"])
        self.preparing = {}
        self.shutdown_event = threading.Event()
        self.processes = {}
        self.next_number = 1
        self.batches = OrderedDict()
        self.children = {}
        self.batch_pending = queue.Queue()
        self.next_batch_number = 1
        self._restore()
        self._restore_batches()
        self.workers = [threading.Thread(target=self._worker, name=f"run-worker-{n}", daemon=True)
                        for n in range(parallel_runs)]
        for worker in self.workers:
            worker.start()

    @property
    def field_drawings(self):
        if self._field_drawings is None:
            self._field_drawings = drawings(self.vexsim)
        return self._field_drawings

    def _restore(self):
        paths = sorted(self.output.glob("[0-9a-f]" * 32 + "/job.json"),
                       key=lambda path: path.stat().st_mtime)[-LIMITS["history_size"]:]
        for path in paths:
            try:
                job = strict_json(path.read_text())
            except (OSError, ValueError):
                continue
            if not isinstance(job, dict) or job.get("id") != path.parent.name:
                continue
            job["artifact_dir"] = str(path.parent)
            if job.get("status") not in FINISHED:
                job.update(status="error", error=STOPPED_EARLY)
                write_json(path, job)
            self.jobs[job["id"]] = job
            self.next_number = max(self.next_number, job.get("number", 0) + 1)

    def _restore_batches(self):
        paths = sorted(self.output.glob("[0-9a-f]" * 32 + "/batch.json"),
                       key=lambda path: path.stat().st_mtime)[-LIMITS["batch_history_size"]:]
        for path in paths:
            try:
                batch = strict_json(path.read_text())
            except (OSError, ValueError):
                continue
            if not isinstance(batch, dict) or batch.get("id") != path.parent.name:
                continue
            batch["folder"] = str(path.parent)
            for child in batch["runs"]:
                child["artifact_dir"] = str(path.parent / child["id"])
                if child["status"] not in FINISHED:
                    child.update(status="error", error=STOPPED_EARLY)
                self.children[child["id"]] = child
            self._save_batch(batch)
            self.batches[batch["id"]] = batch
            self.next_batch_number = max(self.next_batch_number, batch["number"] + 1)

    def engine_state(self, robot):
        """Whether mclib is compiled and @p robot, a checked project robot, is
        measured."""
        state = readiness(self.vexsim, self.cache, robot)
        with self.lock:
            task = copy.deepcopy(self.preparing.get(measurement_name(robot)))
        if task and task["status"] == "running":
            task["progress"] = self._read(Path(task["directory"]), "progress.json", task.get("progress"))
        return dict({key: robot[key] for key in MEASURED_ROBOT_KEYS}, compiled=state["compiled"],
                    feedforward=state["feedforward"], ready=state["feedforward"] is not None, task=task)

    def prepare(self, robot):
        """Compile mclib and measure @p robot in the background, once."""
        name = measurement_name(robot)
        with self.lock:
            task = self.preparing.get(name)
            if task and task["status"] == "running":
                return self.engine_state(robot)
            if readiness(self.vexsim, self.cache, robot)["feedforward"] is not None:
                return self.engine_state(robot)
            directory = Path(tempfile.mkdtemp(prefix="prepare-", dir=self.output))
            task = dict(status="running", started_at=time.time(), directory=str(directory), error=None)
            self.preparing[name] = task
        thread = threading.Thread(target=self._prepare, args=(robot, task, directory), daemon=True)
        thread.start()
        return self.engine_state(robot)

    def robot_drawing(self, robot):
        """The cascade robot's drawing on @p robot's frame. The other
        drivetrains carry the cascade robot at the owner's frame size."""
        if robot["preset"] not in FRAME_PRESETS:
            return self.field_drawings["override"]["robot"]
        size = (robot["preset"], robot["length_in"], robot["width_in"])
        with self.lock:
            if size not in self._robot_drawings:
                use_vexsim(self.vexsim)
                self._robot_drawings[size] = cascade_drawing(robot["preset"], length_in=robot["length_in"],
                                                             width_in=robot["width_in"])
            return self._robot_drawings[size]

    def _prepare(self, robot, task, directory):
        settings = [argument for key in MEASURED_ROBOT_KEYS
                    for argument in (f"--{key.replace('_', '-')}", str(robot[key]))]
        command = engine_command("prepare", *settings, "--progress", directory / "progress.json",
                                 vexsim=self.vexsim, cache=self.cache)
        try:
            done = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=self.wall_timeout)
            failed = done.returncode != 0
            error = (done.stderr.strip().splitlines() or ["no output"])[-1] if failed else None
        except subprocess.TimeoutExpired:
            failed, error = True, f"Preparing took longer than {self.wall_timeout} s and was stopped."
        with self.lock:
            task.update(status="error" if failed else "done", error=error, finished_at=time.time(),
                        progress=self._read(directory, "progress.json"))
        shutil.rmtree(directory, ignore_errors=True)

    def plan(self, raw):
        project = validate_project(raw)
        designed_poses(project)
        with tempfile.TemporaryDirectory(prefix="plan-", dir=self.output) as scratch:
            path = Path(scratch) / "project.json"
            write_json(path, project)
            command = engine_command("plan", "--project", path, vexsim=self.vexsim, cache=self.cache)
            try:
                done = subprocess.run(command, cwd=ROOT, capture_output=True, text=True, timeout=120)
            except subprocess.TimeoutExpired:
                return dict(error="Planning took longer than 120 s and was stopped.")
        try:
            return json.loads(done.stdout)
        except ValueError:
            return dict(error="The planner crashed: " + (done.stderr.strip().splitlines() or ["no output"])[-1])

    def export(self, raw):
        project = validate_project(raw)
        designed_poses(project)
        answer = self.plan(project) if any(s["type"] == "path" and s["points"] for s in project["steps"]) else {}
        return dict(export(project, answer.get("settings"), answer.get("plans")),
                    plan_error=None if "settings" in answer else answer.get("error"))

    def write_export(self, body):
        if not isinstance(body, dict) or set(body) != {"project", "folder"}:
            raise ValueError("Send the project and the robot project folder.")
        folder = robot_project(body["folder"])
        exported = self.export(body["project"])
        if exported["drive_numbers"] == "placeholders":
            raise ValueError("Nothing was written. Until the paths are planned, their speeds, time limits and "
                             f"the drive numbers would be placeholders. The planner said: {exported['plan_error']}")
        named_in = mentioned_in(folder, exported["function"], exported["files"][0]["path"])
        return dict(folder=str(folder), function=exported["function"], mentioned_in=named_in,
                    files=write_files(folder, exported["files"]))

    def measured_top_speed(self, robot):
        """The top speed of @p robot, a checked project robot, in in/s. None
        until the planner has measured that robot."""
        feedforward = readiness(self.vexsim, self.cache, robot)["feedforward"]
        return feedforward and feedforward["top_ips"]

    def import_cpp(self, body):
        """The routine that C++ code runs. Code with no settings line takes
        its robot, field and conditions from the routine open in the editor."""
        if not isinstance(body, dict) or set(body) != {"code", "project"} or not isinstance(body["code"], str):
            raise ValueError("Send the C++ code as text and the routine that is open.")
        open_routine = validate_project(body["project"])
        return import_routine(body["code"], open_routine, self.measured_top_speed(open_routine["robot"]))

    def submit(self, raw):
        project = validate_project(raw)
        check_runnable(project)
        with self.lock:
            if self.shutdown_event.is_set() or self.pending.full():
                raise BusyError(f"{LIMITS['queue_size']} runs are already waiting. Wait for one to finish or cancel one.")
            identity = uuid.uuid4().hex
            destination = self.output / identity
            destination.mkdir()
            job = dict(id=identity, number=self.next_number, name=project["name"], status="queued",
                       created_at=time.time(), summary=None, error=None, error_stage=None, error_step=None,
                       artifact_dir=str(destination))
            self.next_number += 1
            write_json(destination / "project.json", project)
            write_json(destination / "job.json", job)
            self.jobs[identity] = job
            self.pending.put_nowait(identity)
            self._trim()
            return copy.deepcopy(job)

    def submit_batch(self, body):
        """Queue the routine @p body["project"] many times, each run with the
        robot placed a little off the start and the conditions changed."""
        if not isinstance(body, dict) or set(body) != {"project", "settings"}:
            raise ValueError("Send the routine and the run-many settings.")
        project = validate_project(body["project"])
        check_runnable(project)
        settings = repeat_settings(body["settings"])
        with self.lock:
            if self.shutdown_event.is_set():
                raise BusyError("The planner is stopping.")
            if any(self._batch_status(batch) in ("queued", "running") for batch in self.batches.values()):
                raise BusyError("A run-many is still going. Wait for it to finish or cancel it.")
            identity = uuid.uuid4().hex
            folder = self.output / identity
            folder.mkdir()
            seed = random.SystemRandom().randrange(1, 2 ** 31)
            batch = dict(id=identity, number=self.next_batch_number, name=project["name"], created_at=time.time(),
                         settings=settings, seed=seed, cancelled=False, folder=str(folder), runs=[])
            self.next_batch_number += 1
            write_json(folder / "project.json", project)
            for number, conditions in enumerate(variations(project, settings, seed), start=1):
                child_id = uuid.uuid4().hex
                destination = folder / child_id
                destination.mkdir()
                write_json(destination / "project.json", varied_project(project, conditions))
                child = dict(id=child_id, number=number, batch=dict(id=identity, number=batch["number"]),
                             name=project["name"], status="queued", created_at=time.time(), summary=None, error=None,
                             error_stage=None, error_step=None, artifact_dir=str(destination), conditions=conditions,
                             outcome=None)
                batch["runs"].append(child)
                self.children[child_id] = child
            self.batches[identity] = batch
            self._save_batch(batch)
            for child in batch["runs"]:
                self.batch_pending.put_nowait(child["id"])
            while len(self.batches) > LIMITS["batch_history_size"]:
                oldest = next(iter(self.batches.values()))
                for child in oldest["runs"]:
                    self.children.pop(child["id"], None)
                del self.batches[oldest["id"]]
            return self.get_batch(identity)

    @staticmethod
    def _batch_status(batch):
        statuses = [child["status"] for child in batch["runs"]]
        if all(status in FINISHED for status in statuses):
            return "cancelled" if batch["cancelled"] else "finished"
        return "running" if "running" in statuses or any(status in FINISHED for status in statuses) else "queued"

    def _save_batch(self, batch):
        write_json(Path(batch["folder"]) / "batch.json", {key: value for key, value in batch.items() if key != "folder"})

    def get_batch(self, identity):
        """The run-many @p identity: every run's start and outcome, and how the
        finished runs spread."""
        with self.lock:
            batch = self.batches.get(identity)
            if batch is None:
                return None
            batch = copy.deepcopy(batch)
        runs = [{key: value for key, value in child.items() if key != "artifact_dir"} for child in batch["runs"]]
        done = [child for child in runs if child["outcome"] is not None]
        worst_first = [child["number"] for child in sorted(done, key=lambda child: badness(child["outcome"]))]
        project = self._read(batch["folder"], "project.json")
        started = [child["started_at"] for child in runs if "started_at" in child]
        finished = [child["finished_at"] for child in runs if child["status"] in FINISHED and "finished_at" in child]
        return dict({key: value for key, value in batch.items() if key not in ("folder", "runs")},
                    status=self._batch_status(batch), runs=runs, project=project,
                    started_at=min(started) if started else None,
                    finished_at=max(finished) if finished and len(finished) == len(runs) else None,
                    report=batch_report([child["outcome"] for child in done], len(project["steps"]), worst_first))

    def list_batches(self):
        with self.lock:
            identities = list(reversed(self.batches))
        return [{key: value for key, value in self.get_batch(identity).items() if key in
                 ("id", "number", "name", "status", "created_at", "settings")} for identity in identities]

    def cancel_batch(self, identity):
        with self.lock:
            batch = self.batches.get(identity)
            if batch is None:
                return None
            batch["cancelled"] = True
            for child in batch["runs"]:
                if child["status"] not in FINISHED:
                    self.cancel(child["id"])
            self._save_batch(batch)
        return self.get_batch(identity)

    def _job(self, identity):
        return self.jobs.get(identity) or self.children.get(identity)

    def _trim(self):
        while len(self.jobs) > LIMITS["history_size"]:
            oldest = next((key for key, job in self.jobs.items() if job["status"] in FINISHED), None)
            if oldest is None:
                break
            del self.jobs[oldest]

    @staticmethod
    def _read(directory, name, fallback=None):
        try:
            return strict_json((Path(directory) / name).read_text())
        except (OSError, ValueError):
            return fallback

    @staticmethod
    def _frames(directory, start):
        try:
            text = (Path(directory) / "live.jsonl").read_text()
        except OSError:
            return []
        complete = text[:text.rfind("\n") + 1].splitlines()
        return [json.loads(line) for line in complete[start:]]

    def get(self, identity, frames_from=0):
        with self.lock:
            job = self._job(identity)
            if job is None:
                return None
            value = copy.deepcopy(job)
        directory = value["artifact_dir"]
        value["progress"] = self._read(directory, "progress.json")
        value["project"] = self._read(directory, "project.json")
        if value["status"] in FINISHED:
            value["result"] = self._read(directory, "result.json")
        if value.get("result") is None:
            live = self._read(directory, "live.json") or {}
            value["live"] = dict(steps=live.get("steps", []), pieces=live.get("pieces"),
                                 frames_from=frames_from, frames=self._frames(directory, frames_from))
        return value

    def list(self):
        with self.lock:
            return [{key: value for key, value in job.items() if key != "artifact_dir"}
                    for job in reversed(self.jobs.values())]

    def _stop_process(self, identity):
        process = self.processes.get(identity)
        if process is not None and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass

    def cancel(self, identity):
        with self.lock:
            job = self._job(identity)
            if job is None:
                return None
            if job["status"] not in FINISHED:
                job.update(status="cancelled", finished_at=time.time())
                write_json(Path(job["artifact_dir"]) / "job.json", job)
                self._stop_process(identity)
        return self.get(identity)

    def _next_run(self):
        """A single run first, then the next run of a run-many."""
        try:
            return self.pending, self.pending.get(timeout=.2)
        except queue.Empty:
            pass
        try:
            return self.batch_pending, self.batch_pending.get_nowait()
        except queue.Empty:
            return None, None

    def _worker(self):
        while not self.shutdown_event.is_set():
            source, identity = self._next_run()
            if source is None:
                continue
            try:
                self._execute(identity)
            finally:
                source.task_done()

    def _execute(self, identity):
        with self.lock:
            job = self._job(identity)
            if job is None or job["status"] == "cancelled":
                return
            destination = Path(job["artifact_dir"])
            job.update(status="running", started_at=time.time())
            write_json(destination / "job.json", job)
        command = engine_command("run", "--project", destination / "project.json", "--output", destination,
                                 vexsim=self.vexsim, cache=self.cache)
        try:
            with (destination / "run.log").open("wb") as log:
                with self.lock:
                    if job["status"] == "cancelled" or self.shutdown_event.is_set():
                        return
                    process = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                               start_new_session=True,
                                               env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"})
                    self.processes[identity] = process
                self._wait(job, process)
                with self.lock:
                    if job["status"] != "cancelled":
                        result = self._read(destination, "result.json")
                        failure = self._read(destination, "error.json", {})
                        if process.returncode in (0, 1) and isinstance(result, dict) and not job["error"]:
                            job.update(status="finished" if result["legal"] else "broke_rule", summary=result["summary"],
                                       finished_at=time.time())
                            if "batch" in job:
                                self._record_outcome(job, result)
                        else:
                            job.update(status="error", finished_at=time.time(),
                                       error=job["error"] or failure.get("error") or
                                       f"The run stopped with exit code {process.returncode}. See {destination / 'run.log'}.",
                                       error_stage=failure.get("stage"), error_step=failure.get("step"))
        except OSError as error:
            with self.lock:
                if job["status"] != "cancelled":
                    job.update(status="error", error=str(error), finished_at=time.time())
        finally:
            with self.lock:
                job.setdefault("finished_at", time.time())
                write_json(destination / "job.json", job)
                self.processes.pop(identity, None)
                self._trim()
                if "batch" in job and job["batch"]["id"] in self.batches:
                    self._save_batch(self.batches[job["batch"]["id"]])

    def _record_outcome(self, job, result):
        settings = self.batches[job["batch"]["id"]]["settings"]
        try:
            job["outcome"] = run_outcome(result, settings)
        except (KeyError, IndexError, TypeError) as error:
            job.update(status="error", error=f"The run finished but its result could not be read: {error!r}. "
                                             f"See {Path(job['artifact_dir']) / 'result.json'}.")

    def _wait(self, job, process):
        deadline = time.monotonic() + self.wall_timeout
        kill_at = None
        while process.poll() is None:
            with self.lock:
                cancelled = job["status"] == "cancelled" or self.shutdown_event.is_set()
                expired = time.monotonic() > deadline
                if cancelled or expired:
                    if kill_at is None:
                        self._stop_process(job["id"])
                        kill_at = time.monotonic() + 2
                        if expired and not cancelled:
                            job["error"] = f"The run took longer than {self.wall_timeout} s of real time and was stopped."
                    elif time.monotonic() > kill_at:
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
            time.sleep(.05)

    def close(self):
        self.shutdown_event.set()
        with self.lock:
            for identity, job in [*self.jobs.items(), *self.children.items()]:
                if job["status"] not in FINISHED:
                    self.cancel(identity)
        deadline = time.monotonic() + 5
        for worker in self.workers:
            worker.join(timeout=max(0.0, deadline - time.monotonic()))


def examples():
    items = []
    for path in sorted(EXAMPLES.glob("*.json")):
        project = strict_json(path.read_text())
        items.append(dict(id=path.stem, name=project["name"], description=project.get("description", "")))
    return items


def example(name):
    path = EXAMPLES / f"{name}.json"
    if not re.fullmatch(r"[a-z0-9_]+", name) or not path.is_file():
        return None
    project = strict_json(path.read_text())
    project.pop("description", None)
    return validate_project(project)


class LocalServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, port, planner):
        self.planner = planner
        self.static = {"/" + path.name: path for path in STATIC.iterdir() if path.suffix in CONTENT_TYPES}
        self.static["/"] = STATIC / "index.html"
        super().__init__(("127.0.0.1", port), Handler)

    def server_close(self):
        super().server_close()
        self.planner.close()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def setup(self):
        super().setup()
        self.connection.settimeout(10)

    def log_message(self, format, *args):
        pass

    def send(self, status, payload, content_type="application/json; charset=utf-8", policy=None):
        data = payload if isinstance(payload, bytes) else json.dumps(payload, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", policy or PAGE_POLICY)
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True
        self.wfile.write(data)

    def local_request(self):
        port = self.server.server_port
        hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}
        given = self.headers.get_all("Host", [])
        if len(given) != 1 or given[0].lower() not in hosts:
            self.send(403, dict(error="Only requests to the local planner are accepted."))
            return False
        origins = self.headers.get_all("Origin", [])
        if len(origins) > 1 or (origins and origins[0] not in {"http://" + host for host in hosts}):
            self.send(403, dict(error="Requests from other sites are not accepted."))
            return False
        parsed = urlsplit(self.path)
        if parsed.scheme or parsed.netloc:
            self.send(400, dict(error="Absolute request targets are not supported."))
            return False
        return True

    def do_GET(self):
        if not self.local_request():
            return
        parsed = urlsplit(self.path)
        path, query = parsed.path, parse_qs(parsed.query)
        planner = self.server.planner
        if path == "/api/config":
            self.send(200, dict(config(), examples=examples(), vexsim=str(planner.vexsim),
                                output=str(planner.output), field_drawings=planner.field_drawings))
        elif path in ("/api/engine", "/api/robot-drawing"):
            answer = planner.engine_state if path == "/api/engine" else planner.robot_drawing
            try:
                self.send(200, answer(measured_robot(measured_from_query(query))))
            except ValueError as error:
                self.send(400, dict(error=str(error)))
        elif re.fullmatch(r"/api/examples/[a-z0-9_]+", path):
            project = example(path.rsplit("/", 1)[1])
            self.send(200 if project else 404, project or dict(error="No such example."))
        elif path == "/api/runs":
            self.send(200, dict(runs=planner.list()))
        elif path == "/api/batches":
            self.send(200, dict(batches=planner.list_batches()))
        elif re.fullmatch(r"/api/batches/[0-9a-f]{32}", path):
            batch = planner.get_batch(path.rsplit("/", 1)[1])
            self.send(200 if batch else 404, batch or dict(error="No such run-many."))
        elif re.fullmatch(r"/api/runs/[0-9a-f]{32}", path):
            start = query.get("frames_from", ["0"])[0]
            job = planner.get(path.rsplit("/", 1)[1], int(start) if start.isdigit() else 0)
            self.send(200 if job else 404, job or dict(error="No such run."))
        elif path.startswith("/three/"):
            try:
                found = three_asset(path, planner.vexsim)
            except ThreeMissing as error:
                self.send(503, dict(error=str(error)))
                return
            if found is None:
                self.send(404, dict(error="No such 3D view file."))
            else:
                self.send(200, *found)
        elif path in CAD_FILES:
            name, content_type = CAD_FILES[path]
            file = planner.vexsim / "cad" / "override" / name
            if file.is_file():
                self.send(200, file.read_bytes(), content_type)
            else:
                self.send(503, dict(error=f"{file} is missing. The Override field shapes come with vexsim; "
                                          f"update it: git -C {planner.vexsim} pull"))
        elif path in self.server.static:
            file = self.server.static[path]
            self.send(200, file.read_bytes(), CONTENT_TYPES[file.suffix], FRAMED_POLICY if path in FRAMED_PAGES else None)
        else:
            self.send(404, dict(error="Not found."))

    def read_body(self):
        if self.headers.get("Transfer-Encoding"):
            raise ValueError("Transfer-Encoding is not supported.")
        lengths = self.headers.get_all("Content-Length", [])
        if len(lengths) != 1 or not re.fullmatch(r"[0-9]{1,7}", lengths[0]):
            raise LengthError("Send a single Content-Length.")
        size = int(lengths[0])
        if size > LIMITS["max_body_bytes"]:
            raise LengthError(f"The request is larger than {LIMITS['max_body_bytes'] // 1024} KiB.")
        if self.headers.get("Content-Type", "").split(";", 1)[0].strip() != "application/json":
            raise ValueError("Content-Type must be application/json.")
        data = self.rfile.read(size)
        if len(data) != size:
            raise ValueError("The request body was cut short.")
        return strict_json(data.decode("utf-8"))

    def do_POST(self):
        if not self.local_request():
            return
        planner = self.server.planner
        path = urlsplit(self.path).path
        try:
            body = self.read_body()
            if path == "/api/runs":
                self.send(202, planner.submit(body))
            elif path == "/api/batches":
                self.send(202, planner.submit_batch(body))
            elif re.fullmatch(r"/api/batches/[0-9a-f]{32}/cancel", path):
                if body != {}:
                    raise ValueError("Send an empty object to cancel a run-many.")
                batch = planner.cancel_batch(path.split("/")[3])
                self.send(200 if batch else 404, batch or dict(error="No such run-many."))
            elif path == "/api/plan":
                answer = planner.plan(body)
                self.send(409 if answer.get("not_ready") else 400 if "error" in answer else 200, answer)
            elif path == "/api/export":
                self.send(200, planner.export(body))
            elif path == "/api/export/write":
                self.send(200, planner.write_export(body))
            elif path == "/api/import":
                self.send(200, planner.import_cpp(body))
            elif path == "/api/validate":
                project = validate_project(body)
                designed_poses(project)
                self.send(200, project)
            elif path == "/api/prepare":
                self.send(202, planner.prepare(measured_robot(body)))
            elif re.fullmatch(r"/api/runs/[0-9a-f]{32}/cancel", path):
                if body != {}:
                    raise ValueError("Send an empty object to cancel a run.")
                job = planner.cancel(path.split("/")[3])
                self.send(200 if job else 404, job or dict(error="No such run."))
            else:
                self.send(404, dict(error="Not found."))
        except BusyError as error:
            self.send(429, dict(error=str(error)))
        except LengthError as error:
            self.send(413 if "larger" in str(error) else 411, dict(error=str(error)))
        except ProjectError as error:
            self.send(400, dict(error=str(error), step=error.step))
        except (ValueError, UnicodeError, RecursionError) as error:
            self.send(400, dict(error=str(error)))
        except TimeoutError:
            self.send(408, dict(error="The request body took too long to arrive."))


class LengthError(Exception):
    pass


def vexsim_problems(vexsim):
    """Why the planner cannot run on @p vexsim with this Python, one line each."""
    if not (vexsim / "vexsim/sim.py").is_file():
        return [f"--vexsim {vexsim} is not a vexsim checkout (no vexsim/sim.py)."]
    problems = []
    if not (vexsim / "vexsim/override.py").is_file():
        problems.append(f"{vexsim} has no Override field (vexsim/override.py). Pull its main branch.")
    missing = [name for name in ("mujoco", "numpy") if importlib.util.find_spec(name) is None]
    if missing:
        problems.append(f"This Python ({sys.executable}) cannot import {' or '.join(missing)}. Install the "
                        f"simulator's packages: {sys.executable} -m pip install -r {ROOT / 'tests/vexsim/requirements.txt'}")
    shapes = vexsim / "cad" / "override"
    if not all((shapes / name).is_file() for name in ("shapes.json", "field.json")):
        problems.append(f"{shapes} is missing the Override field shapes, which come with vexsim. "
                        f"Update it: git -C {vexsim} pull")
    try:
        three_asset("/three/three.module.js", vexsim)
    except ThreeMissing as error:
        problems.append(str(error))
    return problems


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=8765, help="port on 127.0.0.1 (default 8765)")
    parser.add_argument("--output", type=Path, default=ROOT / "bin" / "path-planner",
                        help="where runs and the compiled library are kept (default: bin/path-planner)")
    parser.add_argument("--vexsim", type=Path, default=ROOT.parent / "vexsim", help="the vexsim checkout")
    parser.add_argument("--no-prepare", action="store_true",
                        help="do not start compiling mclib and measuring the default robot at launch")
    parser.add_argument("--parallel-runs", type=int, default=PARALLEL_RUNS,
                        help=f"runs simulated at once (default {PARALLEL_RUNS}, a third of this machine's CPU threads)")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.parallel_runs < 1:
        parser.error("--parallel-runs must be at least 1")
    problems = vexsim_problems(args.vexsim)
    if problems:
        parser.error("\n".join(problems))
    planner = Planner(args.output, args.vexsim, parallel_runs=args.parallel_runs)
    planner.field_drawings  # built before serving, so a vexsim that cannot draw the fields stops here
    try:
        server = LocalServer(args.port, planner)
    except OSError:
        planner.close()
        raise
    print(f"mclib path planner: http://127.0.0.1:{args.port}\nRuns and the compiled library: {planner.output}",
          flush=True)
    if not args.no_prepare:
        robot = config()["default_project"]["robot"]
        planner.prepare(robot)
        print("Compiling mclib and measuring the default robot in the background "
              "(1 to 2 minutes the first time).", flush=True)
    try:
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
