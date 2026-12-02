#!/usr/bin/env python3
"""Does /joy drive the robot in flying_trot -- smoothly, and how fast?

Why: in flying_trot the bridge drives over gRPC, and every key change cancels
the held velocity sequence and opens a new one. The robot drops to
balance_stand in between and restarts the gait, so each turn key hitches
(rover-jetson, 2026-11-24). Walk has no hitch because it drives on /joy, where
a key change is only a new stick value. The handheld remote drives trot the
same way (LT+RT "run", then the sticks), so trot should move to /joy too. Two
things block that, and this probe measures both:

  1. Does /joy keep the robot in flying_trot, including through stick changes
     and rest frames? (Steps A and C.) If the state ever drops to
     balance_stand or walk, /joy is not the answer for trot.
  2. How fast does it trot per stick? joy_mapping's curves are walk's, and a
     trot on walk curves could be much faster than asked (final review C1).
     (Steps B, D, E.)

Steps (`--steps`, default A,B,C; D and E translate the robot and are opt-in):

  A  rest frames, 3 s                        -- does rest keep it trotting?
  B  turn sweep 0.3..0.8, alternating sides  -- in place; turn curve
  C  turn changes with no rest between       -- the hitch test
  D  forward pulses 0.3, 0.4, 0.5 (1 s each) -- up to ~1 m; forward curve
  E  strafe pulses 0.7, 0.9, alternating     -- up to ~0.5 m; strafe curve

`--gait walk` runs the same steps in walk, as the baseline to compare with.

HOW IT DRIVES
-------------
Frames go through the bridge's own /joy child, joy_publisher_process.py,
spawned exactly as the bridge spawns it. So the probe inherits its rules: every
frame is checked by `is_safe_frame` (triggers +1.0, buttons 0 -- the remote's
combos, LB+B E-Stop among them, are read off this topic), it reports another
writer as {"foreign": true}, and closing its stdin publishes rest. State and
speed come from gRPC `get_state` at 20 Hz on its own thread, so a slow robot
never stalls the frames.

The run stops itself -- rest frames, then the child's own rest on exit -- when:
  * a measured speed passes --max-speed / --max-turn,
  * the robot leaves the gait for longer than --gait-lost-s during a step,
  * the state reading is older than STATE_STALE_S (it cannot watch the speed),
  * another writer appears on /joy (the remote, or a bridge),
  * the child dies, or Ctrl-C.

RUN IT ON THE JETSON, under the bridge's venv, with the bridge STOPPED:

    sudo systemctl stop roverhub-bridge          # the robot lies down
    cd ~/roverhub/roverhub-edge/robot_bridge
    .venv/bin/python ../scripts/probe_joy_gait.py                 # dry run: plan only
    .venv/bin/python ../scripts/probe_joy_gait.py --yes-it-is-clear
    sudo systemctl start roverhub-bridge

⚠️ THIS COMMANDS A REAL ROBOT. Before --yes-it-is-clear:
  - the handheld remote is OFF (it publishes /joy at 22 Hz and wins)
  - the bridge is stopped (the probe refuses while it is active)
  - the robot is lying down (`ready`) or standing, never `passive`
  - tether slack, a person watching, and for D/E the run in front clear

Without --yes-it-is-clear it prints the plan and touches nothing.

Output: <out>/samples.csv (every state reading, with the stick in force) and
<out>/summary.json, plus a table on stdout. `--out` defaults to
~/joy_gait_probe/<timestamp>.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import Callable, Optional

BRIDGE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "robot_bridge")
sys.path.insert(0, BRIDGE_DIR)

from joy_mapping import JOY_HZ, is_safe_frame, joy_frame  # noqa: E402

SAMPLE_HZ = 20.0
STATE_STALE_S = 0.5
READY_WAIT_S = 6.0
LISTEN_S = 1.0           # quiet listening for another /joy writer before anything moves
REST_TAIL_S = 1.0        # rest frames we send ourselves before closing the child
CHILD_EXIT_S = 3.0
STATE_SETTLE_S = 4.0     # how long a gait switch may take to read the target state
GAITS = ("flying_trot", "walk")
ALL_STEPS = "ABCDE"
DEFAULT_STEPS = "ABC"
LYING = ("ready", "stand_down")


@dataclass(frozen=True)
class Step:
    """One stretch of constant sticks. `axis` names the speed it measures."""
    phase: str              # A..E
    name: str
    turn: float = 0.0
    forward: float = 0.0
    strafe: float = 0.0
    seconds: float = 1.0

    @property
    def axis(self) -> Optional[str]:
        if self.turn:
            return "wz"
        if self.forward:
            return "vx"
        if self.strafe:
            return "vy"
        return None

    @property
    def stick(self) -> float:
        return self.turn or self.forward or self.strafe


def _rest(phase: str, seconds: float) -> Step:
    return Step(phase, "rest", seconds=seconds)


def build_plan(steps: str) -> list[Step]:
    """The steps in the order asked, each a list of constant-stick stretches."""
    plan: list[Step] = []
    for phase in steps:
        if phase == "A":
            plan.append(_rest("A", 3.0))
        elif phase == "B":
            for i, stick in enumerate((0.3, 0.4, 0.5, 0.6, 0.8)):
                sign = 1.0 if i % 2 == 0 else -1.0  # alternate so the tether does not wind
                plan.append(Step("B", f"turn {sign * stick:+.1f}", turn=sign * stick, seconds=1.5))
                plan.append(_rest("B", 2.0))
        elif phase == "C":
            for stick in (0.4, 0.8, 0.5, -0.5, -0.8):
                plan.append(Step("C", f"turn {stick:+.1f}", turn=stick, seconds=1.0))
            plan.append(_rest("C", 2.0))
        elif phase == "D":
            for stick in (0.3, 0.4, 0.5):
                plan.append(Step("D", f"forward {stick:+.1f}", forward=stick, seconds=1.0))
                plan.append(_rest("D", 2.5))
        elif phase == "E":
            for stick in (0.7, -0.7, 0.9, -0.9):
                plan.append(Step("E", f"strafe {stick:+.1f}", strafe=stick, seconds=1.0))
                plan.append(_rest("E", 2.5))
        else:
            raise ValueError(f"unknown step {phase!r} (known: {ALL_STEPS})")
    return plan


def frame_line(step: Step) -> str:
    """The JSON line the /joy child reads for this step. Refuses anything
    `is_safe_frame` would refuse, before it can reach the child."""
    axes, buttons = joy_frame(step.turn, step.forward, step.strafe)
    if not is_safe_frame(axes, buttons):
        raise AssertionError(f"refusing an unsafe /joy frame: {axes} {buttons}")
    return json.dumps({"axes": axes, "buttons": buttons}) + "\n"


REST_LINE = frame_line(Step("-", "rest"))


@dataclass
class Sample:
    t: float
    phase: str
    step: str
    turn: float
    forward: float
    strafe: float
    sdk_state: str
    vx: float
    vy: float
    wz: float
    speed_ratio: Optional[int] = None


@dataclass
class Limits:
    max_speed: float = 0.8      # m/s, forward or sideways
    max_turn: float = 2.0       # rad/s
    gait_lost_s: float = 0.5


@dataclass
class Watch:
    """Abort rules over the samples of one run. `left_gait_at` is when the
    state first stopped reading the gait during a moving step."""
    gait: str
    limits: Limits
    left_gait_at: Optional[float] = None
    reasons: list = field(default_factory=list)

    def check(self, sample: Sample, moving: bool) -> Optional[str]:
        if abs(sample.vx) > self.limits.max_speed or abs(sample.vy) > self.limits.max_speed:
            return (f"speed {math.hypot(sample.vx, sample.vy):.2f} m/s over "
                    f"--max-speed {self.limits.max_speed}")
        if abs(sample.wz) > self.limits.max_turn:
            return f"turn {sample.wz:.2f} rad/s over --max-turn {self.limits.max_turn}"
        if sample.sdk_state == self.gait or not moving:
            self.left_gait_at = None
            return None
        if self.left_gait_at is None:
            self.left_gait_at = sample.t
        if sample.t - self.left_gait_at > self.limits.gait_lost_s:
            return (f"robot left {self.gait} for {sample.t - self.left_gait_at:.2f} s "
                    f"(reads {sample.sdk_state})")
        return None


def _mean(xs):
    return sum(xs) / len(xs) if xs else None


def summarise(samples: list[Sample], plan: list[Step], gait: str) -> list[dict]:
    """Per stretch: the speed it measures (peak, the mean and minimum of its
    second half), the states seen, and how many readings were not the gait."""
    rows = []
    for index, step in enumerate(plan):
        mine = [s for s in samples if s.step == f"{index}:{step.name}"]
        row = {"phase": step.phase, "step": step.name, "stick": step.stick,
               "axis": step.axis, "readings": len(mine),
               "states": sorted({s.sdk_state for s in mine}),
               "not_in_gait": sum(1 for s in mine if s.sdk_state != gait)}
        if step.axis and mine:
            t0, t1 = mine[0].t, mine[-1].t
            values = [getattr(s, step.axis) for s in mine]
            half = [getattr(s, step.axis) for s in mine if s.t >= t0 + (t1 - t0) / 2]
            sign = 1.0 if step.stick > 0 else -1.0
            row.update({
                "peak": round(max(values, key=abs), 3),
                "steady": None if not half else round(_mean(half), 3),
                "floor": None if not half else round(min(v * sign for v in half) * sign, 3),
            })
        rows.append(row)
    return rows


def parse_args(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--steps", default=DEFAULT_STEPS,
                   help=f"which steps, in order (default {DEFAULT_STEPS}; D and E move the robot)")
    p.add_argument("--gait", default="flying_trot", choices=GAITS,
                   help="the gait to drive in; walk is the baseline")
    p.add_argument("--robot", default=None, help="gRPC address (default ROBOT_IP, then .env, then 192.168.5.2:50051)")
    p.add_argument("--max-speed", type=float, default=0.8, help="m/s, forward or sideways, before it stops")
    p.add_argument("--max-turn", type=float, default=2.0, help="rad/s before it stops")
    p.add_argument("--gait-lost-s", type=float, default=0.5,
                   help="seconds out of the gait during a moving step before it stops")
    p.add_argument("--end", default="ready", choices=("ready", "stay"),
                   help="after the run: lie down (ready, as the bridge stop left it) or stay in the gait")
    p.add_argument("--out", default=None, help="output directory (default ~/joy_gait_probe/<timestamp>)")
    p.add_argument("--yes-it-is-clear", action="store_true",
                   help="required to move the robot: confirms the preconditions in this file")
    args = p.parse_args(argv)
    args.steps = args.steps.replace(",", "").upper()
    try:
        build_plan(args.steps)
    except ValueError as exc:
        p.error(str(exc))
    if not args.steps:
        p.error("--steps is empty")
    if args.max_speed <= 0 or args.max_turn <= 0 or args.gait_lost_s <= 0:
        p.error("--max-speed, --max-turn and --gait-lost-s must be positive")
    return args


def robot_address(cli: Optional[str], env: dict, env_file: str) -> str:
    if cli:
        return cli
    if env.get("ROBOT_IP"):
        return env["ROBOT_IP"]
    try:
        with open(env_file, encoding="utf-8") as fh:
            for line in fh:
                key, _, value = line.strip().partition("=")
                if key == "ROBOT_IP" and value:
                    return value.strip().strip('"').strip("'")
    except OSError:
        pass
    return "192.168.5.2:50051"


def print_plan(plan: list[Step], gait: str) -> None:
    total = sum(s.seconds for s in plan)
    print(f"plan: {len(plan)} stretches, {total:.1f} s, gait {gait}")
    for step in plan:
        print(f"  {step.phase}  {step.name:<14} {step.seconds:4.1f} s")


def print_summary(rows: list[dict]) -> None:
    print(f"\n{'step':<4}{'stick':<16}{'axis':<5}{'peak':>8}{'steady':>8}{'floor':>8}  states")
    for r in rows:
        flag = "" if r["not_in_gait"] == 0 else f"   <-- {r['not_in_gait']} readings out of gait"
        fmt = lambda v: "" if v is None else f"{v:+.3f}"  # noqa: E731
        print(f"{r['phase']:<4}{r['step']:<16}{r['axis'] or '':<5}{fmt(r.get('peak')):>8}"
              f"{fmt(r.get('steady')):>8}{fmt(r.get('floor')):>8}  {','.join(r['states'])}{flag}")


# --- the device half: needs the robot, dobot_quad and the /joy child --------


class JoyChild:
    """joy_publisher_process.py, spawned the way joy_link.spawn_joy_publisher
    spawns it, driven synchronously."""

    def __init__(self, python: str, cyclonedds_home: str, domain: int):
        env = dict(os.environ)
        env["CYCLONEDDS_HOME"] = cyclonedds_home
        lib = os.path.join(cyclonedds_home, "lib")
        env["LD_LIBRARY_PATH"] = f"{lib}:{env['LD_LIBRARY_PATH']}" if env.get("LD_LIBRARY_PATH") else lib
        self.proc = subprocess.Popen(
            [python, os.path.join(BRIDGE_DIR, "joy_publisher_process.py"), "--domain", str(domain)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env, cwd=BRIDGE_DIR,
        )
        self.ready = False
        self.readers = 0
        self.foreign_at: Optional[float] = None
        self.problems: list[str] = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for line in self.proc.stdout:
            try:
                msg = json.loads(line)
            except ValueError:
                continue
            if msg.get("ready"):
                self.ready = True
            if "readers" in msg:
                self.readers = int(msg["readers"])
            if msg.get("foreign"):
                self.foreign_at = time.monotonic()
            if "rejected" in msg:
                self.problems.append(f"child rejected a frame: {msg['rejected']}")
            if "watchdog" in msg:
                self.problems.append(f"child watchdog: {msg['watchdog']}")

    def wait_ready(self, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                return False
            if self.ready and self.readers >= 1:
                return True
            time.sleep(0.05)
        return False

    def alive(self) -> bool:
        return self.proc.poll() is None

    def send(self, line: str) -> None:
        self.proc.stdin.write(line)
        self.proc.stdin.flush()

    def close(self) -> None:
        """End of input: the child publishes its own rest frames and exits."""
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=CHILD_EXIT_S)
        except subprocess.TimeoutExpired:
            self.proc.kill()


class StateReader:
    """gRPC get_state at SAMPLE_HZ on its own thread; `latest` is the newest."""

    def __init__(self, client, clock: Callable[[], float] = time.monotonic):
        self._client = client
        self._clock = clock
        self.latest: Optional[tuple[float, str, float, float, float, int]] = None
        self.error: Optional[str] = None
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _run(self) -> None:
        period = 1.0 / SAMPLE_HZ
        while not self._stop.is_set():
            try:
                res = self._client.get_state()
                rs = res.robot_state
                self.latest = (self._clock(), res.current_state.lower(),
                               float(rs.vel_body[0]), float(rs.vel_body[1]),
                               float(rs.omega_body[2]), int(res.current_speed_ratio))
            except Exception as exc:  # a robot that stops answering shows as stale
                self.error = repr(exc)
            self._stop.wait(period)

    def state(self) -> Optional[str]:
        return None if self.latest is None else self.latest[1]


def bridge_active() -> bool:
    try:
        return subprocess.run(["systemctl", "is-active", "--quiet", "roverhub-bridge"],
                              timeout=5).returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def wait_state(reader: StateReader, target: str, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if reader.state() == target:
            return True
        time.sleep(0.05)
    return False


def enter_gait(client, reader: StateReader, gait: str) -> Optional[str]:
    """From lying or standing into `gait`, over gRPC as SET_GAIT does. Returns
    why it could not, or None."""
    state = reader.state()
    if state == "passive":
        return "robot is in passive (the latched E-Stop): release it from the console first"
    chain = []
    if state in LYING:
        chain.append("balance_stand")
    if state != gait:
        chain += ["walk"] if gait == "walk" else ["walk", "flying_trot"]
    for target in chain:
        if reader.state() == target:
            continue
        print(f"state: {reader.state()} -> {target}", flush=True)
        getattr(client, target)(show_progress=False)
        if not wait_state(reader, target, STATE_SETTLE_S):
            return f"asked for {target}, robot reads {reader.state()}"
    return None


def run(args: argparse.Namespace) -> int:
    plan = build_plan(args.steps)
    print_plan(plan, args.gait)
    if not args.yes_it_is_clear:
        print("\ndry run: nothing connected, nothing published. Add --yes-it-is-clear to drive.")
        return 0

    if bridge_active():
        print("refusing: roverhub-bridge is running. sudo systemctl stop roverhub-bridge first.")
        return 3
    dds = os.path.expanduser("~/.config/roverhub/cyclonedds.xml")
    if not os.environ.get("CYCLONEDDS_URI") and os.path.exists(dds):
        os.environ["CYCLONEDDS_URI"] = f"file://{dds}"  # as start_bridge.sh does

    from dobot_quad import RobotClient

    address = robot_address(args.robot, dict(os.environ), os.path.join(BRIDGE_DIR, ".env"))
    out = args.out or os.path.expanduser(time.strftime("~/joy_gait_probe/%Y%m%d-%H%M%S"))
    os.makedirs(out, exist_ok=True)
    print(f"robot {address}, output {out}", flush=True)

    client = RobotClient(address)
    reader = StateReader(client)
    reader.start()
    deadline = time.monotonic() + 2.0
    while reader.latest is None and time.monotonic() < deadline:
        time.sleep(0.05)
    if reader.latest is None:
        print(f"refusing: no state from the robot ({reader.error})")
        return 2

    child = JoyChild(sys.executable, os.environ.get("JOY_CYCLONEDDS_HOME", "/dobot_algs/middleware"),
                     int(os.environ.get("DDS_DOMAIN_ID", "0")))
    samples: list[Sample] = []
    watch = Watch(args.gait, Limits(args.max_speed, args.max_turn, args.gait_lost_s))
    stopped: Optional[str] = None
    entered = False
    t_start = time.monotonic()
    try:
        if not child.wait_ready(READY_WAIT_S):
            print("refusing: the /joy child never matched the robot's reader")
            return 2
        time.sleep(LISTEN_S)
        if child.foreign_at is not None:
            print("refusing: something else is publishing /joy (the remote is on?)")
            return 3

        why = enter_gait(client, reader, args.gait)
        if why:
            print(f"refusing: {why}")
            return 2
        entered = True
        print(f"in {args.gait}, speed ratio {reader.latest[5]}; driving", flush=True)

        period = 1.0 / JOY_HZ
        last_seen = None
        for index, step in enumerate(plan):
            print(f"{time.monotonic() - t_start:6.1f}s  {step.phase}  {step.name}", flush=True)
            line = frame_line(step)
            end = time.monotonic() + step.seconds
            next_frame = time.monotonic()
            while time.monotonic() < end and stopped is None:
                now = time.monotonic()
                if now >= next_frame:
                    child.send(line)
                    next_frame += period
                latest = reader.latest
                if latest is None or now - latest[0] > STATE_STALE_S:
                    stopped = f"state reading stale ({reader.error})"
                elif latest is not last_seen:
                    last_seen = latest
                    t, state, vx, vy, wz, ratio = latest
                    sample = Sample(round(t - t_start, 3), step.phase, f"{index}:{step.name}",
                                    step.turn, step.forward, step.strafe, state, vx, vy, wz, ratio)
                    samples.append(sample)
                    stopped = watch.check(sample, moving=step.axis is not None)
                if stopped is None and child.foreign_at is not None:
                    stopped = "another /joy writer appeared (the remote?)"
                if stopped is None and not child.alive():
                    stopped = "the /joy child exited"
                time.sleep(0.005)
            if stopped:
                break
    except KeyboardInterrupt:
        stopped = "Ctrl-C"
    finally:
        # Rest first, ourselves, then the child's own rest on end of input.
        try:
            deadline = time.monotonic() + REST_TAIL_S
            while time.monotonic() < deadline and child.alive():
                child.send(REST_LINE)
                time.sleep(1.0 / JOY_HZ)
        except OSError:
            pass
        child.close()
        if entered and args.end == "ready":
            try:
                print("state: -> ready (lying down)", flush=True)
                client.ready(show_progress=False)
            except Exception as exc:
                print(f"could not lie it down: {exc!r} -- use the console once the bridge is back")
        reader.stop()

    rows = summarise(samples, plan, args.gait)
    with open(os.path.join(out, "samples.csv"), "w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(Sample.__dataclass_fields__))
        writer.writeheader()
        writer.writerows(asdict(s) for s in samples)
    with open(os.path.join(out, "summary.json"), "w", encoding="utf-8") as fh:
        json.dump({"gait": args.gait, "steps": args.steps, "robot": address, "stopped": stopped,
                   "child_problems": child.problems, "rows": rows}, fh, indent=2)
    print_summary(rows)
    print(f"\n{'STOPPED: ' + stopped if stopped else 'completed'}; written to {out}")
    for problem in child.problems:
        print(f"  {problem}")
    return 1 if stopped and stopped != "Ctrl-C" else 0


def main(argv: list[str]) -> int:
    return run(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
