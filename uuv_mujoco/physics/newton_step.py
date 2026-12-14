"""Compatibility import for the original Newton semi-implicit solver."""

from .legacy.semi_implicit import NewtonStep

__all__ = ["NewtonStep"]
