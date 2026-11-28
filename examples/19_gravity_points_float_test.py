#!/usr/bin/env python3
"""Move with production gains, then test each ARX point with kp=0 gravity FF."""
from __future__ import annotations

import argparse, json, math, signal, sys, time
from pathlib import Path
from argparse import Namespace

from common import DEFAULT_GRAVITY_POINTS, add_robot_arguments, make_robot, fmt_joints


def with_float(args: Namespace, enabled: bool) -> Namespace:
    d = vars(args).copy()
    d["use_float_config"] = enabled
    return Namespace(**d)


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("--points", type=Path, default=DEFAULT_GRAVITY_POINTS)
    p.add_argument("--speed", type=float, default=20.0)
    p.add_argument("--sample-sec", type=float, default=3.0)
    p.add_argument("--sample-hz", type=float, default=10.0)
    p.add_argument("--motion-tolerance", type=float, default=0.03)
    p.add_argument("--max-drift", type=float, default=0.20)
    p.add_argument("--max-temp", type=float, default=65.0)
    p.add_argument("--limit-points", type=int, default=0)
    p.add_argument("--report", type=Path, default=Path("/tmp/arx_cam_gravity_float_report.json"))
    add_robot_arguments(p)
    a = p.parse_args()
    stop = False
    def sig(_s, _f):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGINT, sig)
    records = json.loads(a.points.read_text())["records"]
    report = {"points_file": str(a.points), "kp": 0.0, "kd": 1.0,
              "results": [], "aborted": False}
    production = None
    try:
        # Production controller is used only for the approach to each point.
        production = make_robot(with_float(a, False), wait_tolerance_rad=a.motion_tolerance,
                                wait_timeout_sec=20.0)
        kp, kd = production.get_arm_mit_gains()
        print("Approach gains Kp=", [round(x, 1) for x in kp[:6]], flush=True)
        for rec in records[:a.limit_points or None]:
            if stop: break
            qd = [float(x) for x in rec["q"]]
            print(f"point {rec['point']:2d}: production approach", flush=True)
            ok = production.set_robot_state(target_joints=qd, speed=a.speed,
                                            wait_for_completion=True, stream=False,
                                            joint_tolerance=a.motion_tolerance,
                                            converge_timeout=20.0)
            if not ok:
                raise RuntimeError(f"production approach failed at point {rec['point']}")
            time.sleep(1.0)
            anchor = production.get_joint_positions()[:6]
            production.disconnect(); production = None

            # Reconnect using kp=0/kd=1. Native startup adopts measured q and sends
            # gravity FF immediately, so the float test has no position feedback.
            flt = make_robot(with_float(a, True), wait_tolerance_rad=a.motion_tolerance,
                             wait_timeout_sec=20.0)
            fkp, fkd = flt.get_arm_mit_gains()
            if any(abs(x) > 1e-9 for x in fkp[:6]):
                raise RuntimeError(f"float config did not set kp=0: {fkp[:6]}")
            samples = []
            deadline = time.monotonic() + a.sample_sec
            while time.monotonic() < deadline and not stop:
                ds = flt.get_motor_diagnostics(True)[:6]
                q = [float(d["position"]) for d in ds]
                tau = [float(d["torque"]) for d in ds]
                temp = [max(float(d["mos_temperature_c"]), float(d["rotor_temperature_c"])) for d in ds]
                drift = [q[i] - anchor[i] for i in range(6)]
                samples.append({"q": q, "drift": drift, "tau": tau, "temp_c": temp})
                time.sleep(1.0 / max(a.sample_hz, 1.0))
            flt.disconnect()
            if not samples: break
            rms = [math.sqrt(sum(s["drift"][j] ** 2 for s in samples) / len(samples)) for j in range(6)]
            mx = [max(abs(s["drift"][j]) for s in samples) for j in range(6)]
            mean_drift = [sum(s["drift"][j] for s in samples) / len(samples) for j in range(6)]
            final_drift = samples[-1]["drift"]
            tau_avg = [sum(s["tau"][j] for s in samples) / len(samples) for j in range(6)]
            max_temp = max(max(s["temp_c"]) for s in samples)
            result = {"point": rec["point"], "anchor_q": anchor, "rms_drift_rad": rms,
                      "max_abs_drift_rad": mx, "avg_tau_nm": tau_avg,
                      "mean_drift_rad": mean_drift, "final_drift_rad": final_drift,
                      "max_temp_c": max_temp, "samples": len(samples)}
            report["results"].append(result)
            print("  kp=0 rms=%s maxdrift=%s final=%s avg_tau=%s maxT=%.1fC" %
                  ([f"{x:.4f}" for x in rms], [f"{x:.4f}" for x in mx],
                   [f"{x:+.4f}" for x in final_drift],
                   [f"{x:+.3f}" for x in tau_avg], max_temp), flush=True)
            if max_temp >= a.max_temp or max(mx) >= a.max_drift:
                print("SAFETY LIMIT; aborting", flush=True)
                break
            production = make_robot(with_float(a, False), wait_tolerance_rad=a.motion_tolerance,
                                    wait_timeout_sec=20.0)
    except KeyboardInterrupt:
        stop = True
    finally:
        report["aborted"] = bool(stop)
        a.report.write_text(json.dumps(report, indent=2), encoding="utf-8")
        if production is not None:
            production.disconnect()
        print("Report:", a.report)
    return 130 if stop else 0


if __name__ == "__main__":
    sys.exit(main())
