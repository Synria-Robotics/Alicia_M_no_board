#!/usr/bin/env python3
"""Safety-controlled production gravity-FF hold test for recorded ARX points."""
from __future__ import annotations

import argparse, json, math, signal, sys, time
from pathlib import Path

from common import DEFAULT_GRAVITY_POINTS, add_robot_arguments, make_robot, fmt_joints


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--points", type=Path, default=DEFAULT_GRAVITY_POINTS)
    p.add_argument("--speed", type=float, default=20.0)
    p.add_argument("--settle-sec", type=float, default=2.0)
    p.add_argument("--sample-sec", type=float, default=3.0)
    p.add_argument("--sample-hz", type=float, default=10.0)
    p.add_argument("--motion-tolerance", type=float, default=0.03)
    p.add_argument("--max-temp", type=float, default=65.0)
    p.add_argument("--report", type=Path, default=Path("/tmp/arx_cam_gravity_hold_report.json"))
    add_robot_arguments(p)
    a = p.parse_args()
    stop = False
    def sig(_s, _f):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGINT, sig)

    data = json.loads(a.points.read_text())
    records = data["records"]
    robot = make_robot(a, wait_tolerance_rad=a.motion_tolerance, wait_timeout_sec=20.0)
    report = {"points_file": str(a.points), "robot": a.robot, "speed": a.speed,
              "settle_sec": a.settle_sec, "sample_sec": a.sample_sec, "results": []}
    try:
        diag = robot.get_motor_diagnostics(True)[:6]
        bad = [(i + 1, d.get("status_name"), d.get("status_code"))
               for i, d in enumerate(diag) if d.get("status_name") != "ENABLED"]
        if bad:
            raise RuntimeError(f"arm status not ENABLED: {bad}")
        print("Preflight OK; production MIT + gravity FF; speed=", a.speed)
        print("Ctrl+C aborts and disconnects.")
        for rec in records:
            if stop:
                break
            qd = [float(x) for x in rec["q"]]
            print(f"point {rec['point']:2d}: moving to {fmt_joints(qd)}", flush=True)
            t0 = time.monotonic()
            converged = robot.set_robot_state(target_joints=qd, speed=a.speed,
                                              wait_for_completion=True, stream=False,
                                              joint_tolerance=a.motion_tolerance,
                                              converge_timeout=20.0)
            move_time = time.monotonic() - t0
            if stop:
                break
            time.sleep(a.settle_sec)
            samples = []
            deadline = time.monotonic() + a.sample_sec
            while time.monotonic() < deadline and not stop:
                ds = robot.get_motor_diagnostics(True)[:6]
                q = [float(d["position"]) for d in ds]
                tau = [float(d["torque"]) for d in ds]
                vel = [float(d["velocity"]) for d in ds]
                temp = [max(float(d["mos_temperature_c"]), float(d["rotor_temperature_c"])) for d in ds]
                err = [q[i] - qd[i] for i in range(6)]
                samples.append({"q": q, "tau": tau, "velocity": vel, "err": err, "temp_c": temp})
                time.sleep(1.0 / max(a.sample_hz, 1.0))
            if not samples:
                break
            rms = [math.sqrt(sum(s["err"][j] ** 2 for s in samples) / len(samples)) for j in range(6)]
            mx = [max(abs(s["err"][j]) for s in samples) for j in range(6)]
            tau_avg = [sum(s["tau"][j] for s in samples) / len(samples) for j in range(6)]
            max_vel = [max(abs(s["velocity"][j]) for s in samples) for j in range(6)]
            max_temp = max(max(s["temp_c"]) for s in samples)
            result = {"point": rec["point"], "converged": bool(converged), "move_sec": move_time,
                      "rmse_rad": rms, "max_abs_err_rad": mx, "avg_tau_nm": tau_avg,
                      "max_abs_velocity_rad_s": max_vel, "max_temp_c": max_temp,
                      "samples": len(samples)}
            report["results"].append(result)
            print("  converged=%s rms=%s maxerr=%s avg_tau=%s maxT=%.1fC" %
                  (converged, [f"{x:.4f}" for x in rms], [f"{x:.4f}" for x in mx],
                   [f"{x:+.3f}" for x in tau_avg], max_temp), flush=True)
            if max_temp >= a.max_temp:
                print("THERMAL LIMIT; aborting", flush=True)
                break
    except KeyboardInterrupt:
        stop = True
    finally:
        report["aborted"] = bool(stop)
        a.report.write_text(json.dumps(report, indent=2), encoding="utf-8")
        robot.disconnect()
        print("Report:", a.report)
    return 130 if stop else 0


if __name__ == "__main__":
    sys.exit(main())
