"""Position-based gripper API; position completion does not assert contact."""

from __future__ import annotations

from typing import Any


class Gripper:
    def __init__(self, native: Any) -> None:
        self._native = native

    def set_target(self, target: float, *, speed: float = 100.0,
                   wait_for_completion: bool = False,
                   tolerance: float | None = None, timeout_sec: float | None = None) -> bool:
        """Set position; asynchronous success means accepted, never contact."""
        return bool(self._native.set_gripper_target(
            float(target), float(speed), bool(wait_for_completion), tolerance, timeout_sec))

    def close(self, speed: float = 100.0) -> bool:
        return self.set_target(0.0, speed=speed)

    def open(self, target: float = 1000.0) -> bool:
        return self.set_target(target)

    def release(self) -> bool:
        return self.set_target(1000.0)

    def cancel(self) -> None:
        self._native.cancel_gripper_motion()

    @property
    def value(self) -> float | None:
        return self._native.get_gripper_value(True)
