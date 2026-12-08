"""Pixel-only gauge & station inspection CV. No Isaac/sim/truth imports in this package."""

from .pipeline import analyze_station_frame, evaluate_threshold

__all__ = ["analyze_station_frame", "evaluate_threshold"]
