"""Thin Python composition layer for the Alicia-M robot."""

from __future__ import annotations

import math
import threading
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any, Sequence

try:
    import _native
except ImportError as exc:
    raise ImportError(
        "alicia_m_can native extension not found. "
        "Build and install with: maturin develop (from the alicia_m_rs repo root)"
    ) from exc

from . import kinematics as _kinematics
from .profiles import DEFAULT_PROFILE, get_profile, load_gravity_scales

NUM_ARM_JOINTS = 6
DEFAULT_PORT = _native.DEFAULT_PORT
DEFAULT_BAUD = _native.DEFAULT_BAUD
DEFAULT_JOINT_SPEED = 400.0
DEFAULT_GRIPPER_SPEED = 100.0
DEFAULT_MAX_JOINT_ACCEL_RAD_S2 = getattr(_native, "DEFAULT_MAX_JOINT_ACCEL_RAD_S2", 8.0)
DEFAULT_MAX_JOINT_JERK_RAD_S3 = getattr(_native, "DEFAULT_MAX_JOINT_JERK_RAD_S3", 50.0)
DEFAULT_ARM_CONTROL_MODE = getattr(_native, "DEFAULT_ARM_CONTROL_MODE", "mit")
DEFAULT_WAIT_TOLERANCE_RAD = getattr(_native, "DEFAULT_WAIT_TOLERANCE_RAD", 0.02)
DEFAULT_WAIT_TIMEOUT_SEC = 7.5
HOME_JOINTS = (0.0,) * NUM_ARM_JOINTS
DEFAULT_URDF = _kinematics.DEFAULT_URDF
DEFAULT_BASE_LINK = _kinematics.DEFAULT_BASE_LINK
DEFAULT_END_LINK = _kinematics.DEFAULT_END_LINK


def _to_rad(values: Sequence[float], joint_format: str) -> list[float]:
    if joint_format == "deg":
        return [float(math.radians(v)) for v in values[:NUM_ARM_JOINTS]]
    return [float(v) for v in values[:NUM_ARM_JOINTS]]


_GRIPPER_CLOSED_MOTOR_RAD = 0.0
_GRIPPER_OPEN_MOTOR_RAD = 3.0


def _as_user_gripper(value: Any) -> float | None:
    if value is None:
        return None
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(parsed):
        return None
    return max(0.0, min(1000.0, parsed))


def _motor_rad_to_user_gripper(position: Any) -> float | None:
    try:
        motor = float(position)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(motor):
        return None
    span = _GRIPPER_OPEN_MOTOR_RAD - _GRIPPER_CLOSED_MOTOR_RAD
    if abs(span) < 1e-12:
        return 0.0
    return _as_user_gripper((motor - _GRIPPER_CLOSED_MOTOR_RAD) / span * 1000.0)


class Robot:
    """Unified user API for ARX-M-CAN (Damiao motors over USB2CAN)."""

    def __init__(
        self,
        *,
        port: str = DEFAULT_PORT,
        baud: int = DEFAULT_BAUD,
        control_hz: float = 400.0,
        auto_enable: bool = True,
        arm_control_mode: str = DEFAULT_ARM_CONTROL_MODE,
        wait_tolerance_rad: float = DEFAULT_WAIT_TOLERANCE_RAD,
        wait_timeout_sec: float = DEFAULT_WAIT_TIMEOUT_SEC,
        use_gravity_ff: bool = True,
        gravity_joint_scales: Sequence[float] | None = None,
        gravity_model_path: str | Path | None = None,
        config_path: str | Path | None = None,
        urdf_path: str | Path = DEFAULT_URDF,
        base_link: str = DEFAULT_BASE_LINK,
        end_link: str = DEFAULT_END_LINK,
    ) -> None:
        self._urdf_path = Path(urdf_path)
        self._base_link = str(base_link)
        self._end_link = str(end_link)
        self._robot_model = None
        scales = list(gravity_joint_scales) if gravity_joint_scales is not None else None
        if use_gravity_ff and scales is None:
            scales = load_gravity_scales()
        kwargs: dict[str, Any] = {
            "port": port,
            "baud": int(baud),
            "control_hz": float(control_hz),
            "auto_enable": auto_enable,
            "arm_control_mode": str(arm_control_mode),
            "wait_tolerance_rad": float(wait_tolerance_rad),
            "wait_timeout_sec": float(wait_timeout_sec),
            "use_gravity_ff": use_gravity_ff,
            "gravity_joint_scales": scales,
        }
        if gravity_model_path is not None:
            kwargs["gravity_model_path"] = str(gravity_model_path)
        if config_path is not None:
            kwargs["config_path"] = str(config_path)
        self._wait_tolerance_rad = float(wait_tolerance_rad)
        self._wait_timeout_sec = float(wait_timeout_sec)
        self._robot = _native.Robot(**kwargs)
        from .gripper import Gripper
        from .diagnostics import Diagnostics
        self.gripper = Gripper(self._robot)
        self.diagnostics = Diagnostics(self._robot)
        self.arm = self

    @property
    def arm_control_mode(self) -> str:
        return str(self._robot.arm_control_mode())

    @property
    def enabled(self) -> bool:
        return bool(self._robot.enabled())

    def enable(self) -> None:
        self._robot.enable()

    def disable(self) -> None:
        self._robot.disable()

    def go_home(self, speed: float = 40.0) -> None:
        self._robot.go_home(float(speed))

    def get_control_loop_stats(self) -> dict[str, Any]:
        return dict(self._robot.get_control_loop_stats())

    def get_arm_mit_gains(self) -> tuple[list[float], list[float]]:
        kp, kd = self._robot.get_arm_mit_gains()
        return list(kp), list(kd)

    def set_arm_mit_gains(
        self, kp: Sequence[float] | None = None, kd: Sequence[float] | None = None
    ) -> None:
        self._robot.set_arm_mit_gains(
            None if kp is None else [float(v) for v in kp],
            None if kd is None else [float(v) for v in kd],
        )

    def get_arm_state(self, request_feedback: bool = True) -> Any:
        return self._robot.get_arm_state(bool(request_feedback))

    def get_commanded_joints(self) -> list[float]:
        return list(self._robot.get_commanded_joints())

    def get_robot_state(self, info_type: str = "joint") -> Any:
        joints = self._robot.get_joint_positions()
        if info_type == "joint":
            return joints
        if info_type == "joint_gripper":
            return {"angles": joints, "gripper": self.get_gripper_value()}
        raise NotImplementedError(f"info_type={info_type!r} not supported")

    def get_joint_positions(self) -> list[float]:
        return list(self._robot.get_joint_positions())

    def get_gripper_value(self, request_feedback: bool = True) -> float | None:
        """Measured gripper in user units (0=closed, 1000=open)."""
        native = getattr(self._robot, "get_gripper_value", None)
        if callable(native):
            try:
                value = native(request_feedback)
            except TypeError:
                value = native()
            parsed = _as_user_gripper(value)
            if parsed is not None:
                return parsed
        state = self._robot.get_arm_state(request_feedback)
        gripper = state.get("gripper") if isinstance(state, dict) else None
        if not isinstance(gripper, dict) or gripper.get("position") is None:
            return None
        return _motor_rad_to_user_gripper(gripper["position"])

    def get_motor_diagnostics(self, request_feedback: bool = True) -> list[dict[str, Any]]:
        return [dict(item) for item in self._robot.get_motor_diagnostics(bool(request_feedback))]


    def grasp_lift_test(
        self, *, height: float = 0.1, hold_time: float = 600.0,
        contact_torque_nm: float = 0.25, max_temperature_c: float = 50.0,
        close_step: float = 20.0, close_speed: float = 20.0,
        gripper_torque_ratio: float = 0.15,
        gripper_control_mode: str = "mit",
        gripper_kp_close: float = 2.0,
        gripper_kd_close: float = 0.1,
        gripper_kp_hold: float = 2.0,
        gripper_kd_hold: float = 0.1,
        gripper_hold_margin: float = 60.0,
        gripper_hold_torque_nm: float = 0.8,
    ) -> dict[str, Any]:
        """Test-only workflow; grasp policy lives in the Rust gripper controller."""
        lift_height_m, hold_duration_sec = float(height), float(hold_time)
        if lift_height_m <= 0 or hold_duration_sec < 0:
            raise ValueError("height must be positive and hold_time non-negative")
        base = self.get_pose()
        q = [float(v) for v in base["quaternion_xyzw"]]
        p = [float(v) for v in base["position"]]
        contact = self.gripper.close(close_speed)
        if not contact["success"]:
            return {"ok": False, "stage": "grasp", "reason": contact["reason"], "contact": contact}
        target = [p[0], p[1], p[2] + lift_height_m, *q]
        motion = self.set_pose(target, speed=10.0, wait_for_completion=True,
                               pos_tol=0.005, ori_tol=0.08, max_iters=400)
        motion_warning = None if motion.get("motion_converged") else "motion did not converge"
        deadline = time.monotonic() + hold_duration_sec
        samples = []
        torque_loss_samples = 0
        try:
            while time.monotonic() < deadline:
                try:
                    self.gripper.hold()
                except RuntimeError as exc:
                    return {
                        "ok": False,
                        "stage": "hold",
                        "reason": str(exc),
                        "motion_warning": motion_warning,
                        "samples": samples,
                    }
                motors = self.diagnostics.read()
                g = next((m for m in motors if m.get("motor_id") == 7), None)
                thermal = self.diagnostics.thermal(
                    max_temperature_c=max_temperature_c, motor_id=7
                )
                torque = abs(float(g.get("torque", 0.0))) if g else 0.0
                samples.append({"elapsed": hold_duration_sec - max(0, deadline - time.monotonic()),
                                "torque_nm": torque, "temperature_c": thermal.get("hottest", {}).get("mos_temperature_c")})
                torque_loss_samples = torque_loss_samples + 1 if torque < contact_torque_nm * 0.5 else 0
                if not thermal["ok"] or torque_loss_samples >= 3:
                    self.set_pose([*p, *q], speed=10.0, wait_for_completion=True,
                                  pos_tol=0.005, ori_tol=0.08, max_iters=400)
                    return {"ok": False, "stage": "hold", "reason": "thermal limit" if not thermal["ok"] else "torque lost", "motion_warning": motion_warning, "thermal_trip": thermal, "samples": samples}
                time.sleep(0.5)
        finally:
            self.set_pose([*p, *q], speed=10.0, wait_for_completion=True,
                          pos_tol=0.005, ori_tol=0.08, max_iters=400)
            self.gripper.release()
        return {"ok": True, "stage": "hold", "contact": contact, "motion_warning": motion_warning, "samples": samples}

    def get_ik_seed_joints(self) -> list[float]:
        """MIT commanded joints (reference, not lagging encoder feedback)."""
        return list(self._robot.get_commanded_joints()[:NUM_ARM_JOINTS])

    def move_joints(self, joints: Sequence[float], **kwargs: Any) -> bool:
        return self.set_robot_state(joints, **kwargs)

    def move_pose(self, pose: Sequence[float], **kwargs: Any) -> dict[str, Any]:
        return self.set_pose(pose, **kwargs)

    def set_robot_state(
        self,
        target_joints: Sequence[float] | None = None,
        *,
        gripper_value: float | None = None,
        joint_format: str = "rad",
        speed: float = DEFAULT_JOINT_SPEED,
        gripper_speed: float = DEFAULT_GRIPPER_SPEED,
        wait_for_completion: bool = False,
        max_joint_accel_rad_s2: float | None = None,
        max_joint_jerk_rad_s3: float | None = None,
        joint_tolerance: float | None = None,
        converge_timeout: float | None = None,
        stream: bool = False,
        gripper_tolerance: float | None = None,
        gripper_timeout_sec: float | None = None,
        **_: Any,
    ) -> bool:
        """Command joints. ``stream=False`` + wait is Ruckig Phase P2P; ``stream=True`` is the 500 Hz walker."""
        joints = None if target_joints is None else _to_rad(target_joints, joint_format)
        return bool(
            self._robot.set_robot_state(
                joints,
                gripper_value,
                float(speed),
                float(gripper_speed),
                bool(wait_for_completion),
                max_joint_accel_rad_s2,
                max_joint_jerk_rad_s3,
                joint_tolerance,
                converge_timeout,
                bool(stream),
                gripper_tolerance,
                gripper_timeout_sec,
            )
        )

    def hold_arm_joints(
        self,
        target_joints: Sequence[float],
        *,
        speed: float = DEFAULT_JOINT_SPEED,
        joint_format: str = "rad",
    ) -> bool:
        """MIT freeze at ``target_joints`` (no walker). Sit-still / enable."""
        joints = _to_rad(target_joints, joint_format)
        native = getattr(self._robot, "hold_arm_joints", None)
        if callable(native):
            native(joints, float(speed))
            return True
        return bool(
            self.set_robot_state(
                joints,
                speed=speed,
                wait_for_completion=False,
                stream=True,
            )
        )

    def set_zero(self) -> None:
        self._robot.set_zero()

    def disconnect(self) -> None:
        self._robot.disconnect()

    def set_home(self, *, speed: float = 40.0) -> None:
        self._robot.go_home(float(speed))

    @property
    def robot_model(self) -> Any:
        if self._robot_model is None:
            self._robot_model = _kinematics.load_robot_model(
                self._urdf_path,
                base_link=self._base_link,
                end_link=self._end_link,
            )
        return self._robot_model

    def forward_kinematics(self, q: Sequence[float] | None = None) -> Any:
        joints = list(q) if q is not None else self.get_robot_state("joint")[:NUM_ARM_JOINTS]
        return _kinematics.forward_kinematics(self.robot_model, joints)

    def get_pose(self, q: Sequence[float] | None = None) -> dict[str, Any]:
        return _kinematics.pose_dict_from_transform(self.forward_kinematics(q))

    def set_pose(
        self,
        target_pose: Sequence[float],
        *,
        method: str = "dls",
        pos_tol: float = 1e-3,
        ori_tol: float = 1e-3,
        max_iters: int = 500,
        num_initial_guesses: int = 10,
        initial_guess_strategy: str = "current",
        initial_guess_scale: float = 1.0,
        random_seed: int | None = None,
        speed: float = DEFAULT_JOINT_SPEED,
        execute: bool = True,
        force_execute: bool = False,
        wait_for_completion: bool = True,
        joint_tolerance: float | None = None,
        converge_timeout: float | None = None,
        max_joint_accel_rad_s2: float | None = None,
        max_joint_jerk_rad_s3: float | None = None,
        **ik_kwargs: Any,
    ) -> dict[str, Any]:
        """Solve IK (RoboCore) and optionally move the arm (MIT trajectory)."""
        strategy = initial_guess_strategy
        q0 = None
        if strategy == "current":
            q0 = self.get_ik_seed_joints()
            strategy = "random"

        result = _kinematics.inverse_kinematics(
            self.robot_model,
            target_pose,
            q0=q0,
            method=method,
            max_iters=max_iters,
            pos_tol=pos_tol,
            ori_tol=ori_tol,
            num_initial_guesses=num_initial_guesses,
            initial_guess_strategy=strategy,
            initial_guess_scale=initial_guess_scale,
            random_seed=random_seed,
            **ik_kwargs,
        )
        q = result.get("q")
        if q is not None:
            # Latch even on near-miss so the next seed is not frozen (fail cascade).
            self._ik_q_prev = list(q)[:NUM_ARM_JOINTS]
        executed = q is not None and execute and (result.get("success") or force_execute)
        converged = False
        if executed:
            converged = self.set_robot_state(
                q,
                speed=speed,
                wait_for_completion=wait_for_completion,
                stream=not wait_for_completion,
                joint_tolerance=joint_tolerance,
                converge_timeout=converge_timeout,
                max_joint_accel_rad_s2=max_joint_accel_rad_s2,
                max_joint_jerk_rad_s3=max_joint_jerk_rad_s3,
            )
        result["motion_executed"] = bool(executed)
        result["motion_converged"] = bool(converged)
        return result

def scan_ids(
    *,
    port: str = DEFAULT_PORT,
    baud: int = DEFAULT_BAUD,
    start_id: int = 1,
    end_id: int = 16,
    model: str = "4340P",
    timeout_ms: int = 30,
    feedback_base: str = "0x10",
) -> list[int]:
    """Scan Damiao motor IDs on a USB2CAN port without enabling the arm."""
    return list(
        _native.scan_ids(
            port=port,
            baud=int(baud),
            start_id=start_id,
            end_id=end_id,
            model=model,
            timeout_ms=timeout_ms,
            feedback_base=feedback_base,
        )
    )


def map_alicia_d_joints(joints: Sequence[float]) -> list[float]:
    """Copy six Alicia-D joint angles (rad). Joints 3, 4, and 6 are sign-flipped, then clipped to the Alicia-M limits."""
    return [float(v) for v in _native.map_alicia_d_joints(list(joints)[:6])]


class Teleoperation:
    """Alicia-D leader → follower. The 500 Hz segment runs in Rust.

    The first move onto the leader pose follows ``follower_speed``. After that,
    each fresh leader frame is reconstructed over its measured sample interval.
    ``on_state`` receives
    ``(joints, gripper, loop_count, run_status_text, run_status_raw)``.
    """

    def __init__(
        self,
        follower: Any,
        *,
        frequency_hz: float = 100.0,
        follower_speed: float = 80.0,
        gripper_speed: float = 200.0,
        gripper_scale: float = 1.0,
        use_joint_mapping: bool = True,
        shape_min_s: float = 0.006,
        shape_max_s: float = 0.015,
        stale_hold_s: float = 0.050,
        on_state: Callable[..., None] | None = None,
        **kwargs: Any,
    ) -> None:
        frequency_hz = float(frequency_hz)
        shape_min_s = float(shape_min_s)
        shape_max_s = float(shape_max_s)
        stale_hold_s = float(stale_hold_s)
        if not math.isfinite(frequency_hz) or frequency_hz <= 0.0:
            raise ValueError("frequency_hz must be positive and finite")
        if not 0.0 < shape_min_s <= shape_max_s:
            raise ValueError("shape_min_s must be > 0 and <= shape_max_s")
        if stale_hold_s <= shape_max_s:
            raise ValueError("stale_hold_s must be greater than shape_max_s")
        native = follower._robot if isinstance(follower, Robot) else follower
        self._on_state = on_state
        self._teleop_frequency_hz = frequency_hz
        self._leader: Any = None
        self._loop_count = 0
        self._running = threading.Event()
        self._owns_leader_stream = False
        self._teleop = _native.Teleoperation(
            native,
            frequency_hz=self._teleop_frequency_hz,
            follower_speed=float(follower_speed),
            gripper_speed=float(gripper_speed),
            gripper_scale=float(gripper_scale),
            use_joint_mapping=use_joint_mapping,
            shape_min_s=shape_min_s,
            shape_max_s=shape_max_s,
            stale_hold_s=stale_hold_s,
            **kwargs,
        )

    def start(self, leader: Any | None = None) -> None:
        arm = leader if leader is not None else self._leader
        if arm is None:
            raise RuntimeError("leader arm is required to start teleoperation")
        self._leader = arm

        start_stream = getattr(arm, "start_state_stream", None)
        is_streaming = getattr(arm, "is_state_stream_running", None)
        already_streaming = bool(is_streaming()) if callable(is_streaming) else False
        if callable(start_stream):
            start_stream(self._teleop_frequency_hz)
            self._owns_leader_stream = not already_streaming

        def _on_sample(joints: Any, gripper: float) -> None:
            parser = getattr(getattr(arm, "servo_driver", None), "data_parser", None)
            text = getattr(parser, "_run_status_text", None) if parser is not None else None
            raw = getattr(parser, "_run_status", None) if parser is not None else None
            self._loop_count += 1
            if self._on_state is not None:
                self._on_state(
                    joints,
                    float(gripper),
                    self._loop_count,
                    text if isinstance(text, str) else "idle",
                    raw,
                )

        try:
            self._teleop.start(arm, on_state=_on_sample)
        except Exception:
            if self._owns_leader_stream:
                stop_stream = getattr(arm, "stop_state_stream", None)
                if callable(stop_stream):
                    stop_stream()
            self._owns_leader_stream = False
            raise
        self._running.set()

    def stop(self) -> None:
        self._running.clear()
        self._teleop.stop()
        if self._owns_leader_stream and self._leader is not None:
            stop_stream = getattr(self._leader, "stop_state_stream", None)
            if callable(stop_stream):
                stop_stream()
        self._owns_leader_stream = False

    def get_stats(self) -> dict[str, Any]:
        """Return native teleop timing plus Alicia-D stream diagnostics."""
        stats = dict(self._teleop.get_stats())
        if self._leader is not None:
            get_stream_stats = getattr(self._leader, "get_state_stream_stats", None)
            if callable(get_stream_stats):
                stats["leader_stream"] = dict(get_stream_stats())
        return stats

    def disconnect_follower(self) -> None:
        self.stop()
        self._teleop.disconnect_follower()

class SparkVisBridge:
    """Bridge SparkVis joint_update WebSocket stream to an ARX-M-CAN robot."""

    def __init__(self, **kwargs: Any) -> None:
        self._bridge = _native.SparkVisBridge(**kwargs)

    def connect_robot(self, robot: Robot) -> None:
        self._bridge.connect_robot(robot._robot)

def create_robot(
    port: str = DEFAULT_PORT,
    *,
    robot: str | None = None,
    baud: int = DEFAULT_BAUD,
    control_hz: float = 400.0,
    auto_enable: bool = True,
    arm_control_mode: str = DEFAULT_ARM_CONTROL_MODE,
    wait_tolerance_rad: float = DEFAULT_WAIT_TOLERANCE_RAD,
    wait_timeout_sec: float = DEFAULT_WAIT_TIMEOUT_SEC,
    use_gravity_ff: bool = True,
    gravity_joint_scales: Sequence[float] | None = None,
    gravity_model_path: str | Path | None = None,
    config_path: str | Path | None = None,
    urdf_path: str | Path | None = None,
    base_link: str | None = None,
    end_link: str | None = None,
) -> Robot:
    """Factory — ``robot`` selects ``px6d`` / ``arx`` / ``follower`` (default ``px6d``)."""
    profile = get_profile(robot or DEFAULT_PROFILE)
    return Robot(
        port=port or DEFAULT_PORT,
        baud=baud,
        control_hz=control_hz,
        auto_enable=auto_enable,
        arm_control_mode=arm_control_mode,
        wait_tolerance_rad=wait_tolerance_rad,
        wait_timeout_sec=wait_timeout_sec,
        use_gravity_ff=use_gravity_ff,
        gravity_joint_scales=gravity_joint_scales
        if gravity_joint_scales is not None
        else (load_gravity_scales(profile.scales_yaml) if use_gravity_ff else None),
        gravity_model_path=gravity_model_path or profile.dynamics_json,
        config_path=config_path or profile.dm_yaml,
        urdf_path=urdf_path or profile.urdf,
        base_link=base_link or profile.base_link,
        end_link=end_link or profile.end_link,
    )
