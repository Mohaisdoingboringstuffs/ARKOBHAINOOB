"""Manipulator interface: the thing that picks the ball up in Task 3.

HONEST STATUS: no gripper is built yet. SimManipulator exists so the task 3
state machine (grasp -> hold) is testable end to end in the simulator;
NotImplementedManipulator documents the interface for the real hardware.
See docs/INTERFACES.md.
"""
from __future__ import annotations

import random
from abc import ABC, abstractmethod


class BaseManipulator(ABC):
    @abstractmethod
    def close(self) -> bool:
        """Close the gripper around the ball. Returns True only when the grip
        is confirmed (limit switch, current signature, camera check) - the
        same 'command sent != action happened' rule as the dropper."""

    @abstractmethod
    def hold(self) -> None:
        """Keep the grip (latch / keep servo torque) until the attempt ends."""

    @abstractmethod
    def release(self) -> None:
        """Let go (safety: used when a run aborts while gripping)."""


class SimManipulator(BaseManipulator):
    """Simulated gripper for tests: closes when asked, optional failure rate."""

    def __init__(self, fail_prob: float = 0.0, seed: int = 1):
        self.fail_prob = fail_prob
        self.rng = random.Random(seed)
        self.closed = False

    def close(self) -> bool:
        self.closed = self.rng.random() >= self.fail_prob
        return self.closed

    def hold(self) -> None:
        pass

    def release(self) -> None:
        self.closed = False


class NotImplementedManipulator(BaseManipulator):
    """Placeholder for the real gripper. Every call explains what is missing."""

    def close(self) -> bool:
        raise NotImplementedError("no manipulator on this vehicle yet; see docs/INTERFACES.md")

    def hold(self) -> None:
        raise NotImplementedError("no manipulator on this vehicle yet; see docs/INTERFACES.md")

    def release(self) -> None:
        raise NotImplementedError("no manipulator on this vehicle yet; see docs/INTERFACES.md")
