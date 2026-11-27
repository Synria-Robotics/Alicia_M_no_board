#!/usr/bin/env python3
"""Record manually held baseline poses for later gravity/impedance tests.

Run with the float MIT config (kp=0), for example::

    python examples/14_gravity_point_recorder.py --robot arx --float \
        --port /dev/ttyACM1 --sample-sec 3 \
        --output /tmp/arx_gravity_points.json

At every prompt, move the arm by hand to a safe pose, support it lightly, and
press Enter. Press ``q`` at any time to finish. This tool records only the
supported baseline (q, motor torque, and model gravity); it does not fit or
write gravity scales. Release/disturbance testing is performed separately.
"""

from __future__ import annotations

import argparse
import json
import os
import select
import signal
import statistics
import sys
import termios
import time
import tty
from pathlib import Path

import numpy as np

from common import add_robot_arguments, make_robot, resolve_robot_setup
from api.kinematics import load_robot_model


def model_gravity(gravity_fn, model, q: list[float]) -> np.ndarray:
    """Support both RoboCore gravity(q) and gravity(q, backend=...) APIs."""
    try:
        values = gravity_fn(model, q, backend="cpp")
    except TypeError as exc:
        if "backend" not in str(exc):
            raise
        values = gravity_fn(model, q)
    return np.asarray(values, dtype=float).ravel()[:6]


class KeyReader:
    """Read Enter/q without requiring Enter after q on a Unix terminal."""

    def __init__(self) -> None:
        self.enabled = sys.stdin.isatty() and os.name == "posix"
        self._old = None

    def __enter__(self) -> "KeyReader":
        if self.enabled:
            self._old = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, _type, _value, _traceback) -> None:
        if self._old is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._old)

    def _read_key(self) -> str:
        return os.read(sys.stdin.fileno(), 1).decode(errors="ignore")

    def wait_for_enter_or_q(self, prompt: str) -> bool:
        """Return False on q, True on Enter."""
        if not self.enabled:
            return input(prompt).strip().lower() != "q"
        print(prompt, end="", flush=True)
        while True:
            key = self._read_key()
            if key.lower() == "q":
                print("q")
                return False
            if key in ("\r", "\n"):
                print()
                return True

    def q_pressed(self) -> bool:
        if not self.enabled:
            return False
        ready, _, _ = select.select([sys.stdin.fileno()], [], [], 0.0)
        if not ready:
            return False
        return self._read_key().lower() == "q"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    add_robot_arguments(parser, prefer_float=True)
    parser.add_argument("--sample-sec", type=float, default=3.0)
    parser.add_argument("--sample-hz", type=float, default=50.0)
    parser.add_argument("--settle-sec", type=float, default=1.0)
    parser.add_argument("--output", type=Path, default=Path("gravity_points.json"))
    args = parser.parse_args()
    if not args.use_float_config:
        raise SystemExit("Refusing non-float config: pass --float (kp=0) for manual recording")
    setup = resolve_robot_setup(args, prefer_float=True)
    model = load_robot_model(setup.urdf_path, end_link=setup.end_link)
    from robocore.dynamics.api import gravity

    stop = False

    def _sigint(_signum, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _sigint)
    robot = make_robot(args, prefer_float=True, control_hz=500.0)
    records: list[dict[str, object]] = []
    try:
        with KeyReader() as keys:
            print("Gravity point recorder: keep clear of the arm; Ctrl+C aborts.")
            print("Press Enter to record a baseline point; press q at any time to finish.")
            print("Use several poses with different signs/angles, especially for J2-J6.")
            point = 0
            while not stop:
                point += 1
                if not keys.wait_for_enter_or_q(
                    f"\nPoint {point}: place/support arm, Enter=record, q=finish: "
                ):
                    break
                print(f"  sampling supported baseline for {args.sample_sec:.1f}s...", flush=True)
                time.sleep(max(args.settle_sec, 0.0))
                qs: list[list[float]] = []
                taus: list[list[float]] = []
                deadline = time.time() + max(args.sample_sec, 0.1)
                while time.time() < deadline and not stop:
                    if keys.q_pressed():
                        stop = True
                        break
                    state = robot.get_arm_state(True)
                    qs.append(list(state["arm"]["positions"][:6]))
                    taus.append(list(state["arm"]["torques"][:6]))
                    time.sleep(1.0 / max(args.sample_hz, 1.0))
                if not qs:
                    continue
                q = [statistics.median(col) for col in zip(*qs)]
                tau = [statistics.median(col) for col in zip(*taus)]
                g = model_gravity(gravity, model, q)
                records.append({"point": point, "q": q, "tau": tau, "g_model": g.tolist()})
                print("  q   =", [f"{v:+.4f}" for v in q])
                print("  tau =", [f"{v:+.3f}" for v in tau])
                print("  g   =", [f"{v:+.3f}" for v in g])
    finally:
        robot.disable()
        robot.disconnect()

    if not records:
        print("No points recorded.")
        return 1

    old = np.asarray(setup.scales, dtype=float)
    payload = {
        "robot": setup.robot,
        "scales_before": old.tolist(),
        "purpose": "supported_baseline_only",
        "warning": "Baseline was recorded while manually supported; do not use it alone to fit gravity scales.",
        "records": records,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"\nWrote {args.output} ({len(records)} baseline points)")
    print("No gravity scales were fitted or changed.")
    print("Next: use these points for a separate, safety-controlled release/impedance test.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
