"""Hardware Abstraction Layer (HAL) adapters for Unitree Go2 EDU."""
from .base import (
    CapturedFrame,
    NavigationResult,
    RobotHAL,
    RobotPose,
    RobotTelemetry,
)

__all__ = [
    "CapturedFrame",
    "NavigationResult",
    "RobotHAL",
    "RobotPose",
    "RobotTelemetry",
]
