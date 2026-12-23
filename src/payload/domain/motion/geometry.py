from __future__ import annotations

import math
from dataclasses import dataclass


def require_finite(**values: float) -> None:
    for name, value in values.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{name} must be a finite number")


def wrap_angle(angle_rad: float) -> float:
    """Return the angle wrapped to [-pi, pi)."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True, slots=True)
class Vec2:
    """
    A point or a vector in the plane-local frame, in meters.
    """

    x: float
    y: float

    def __post_init__(self) -> None:
        require_finite(x=self.x, y=self.y)

    def __add__(self, other: Vec2) -> Vec2:
        return Vec2(self.x + other.x, self.y + other.y)

    def __sub__(self, other: Vec2) -> Vec2:
        return Vec2(self.x - other.x, self.y - other.y)

    def __mul__(self, factor: float) -> Vec2:
        return Vec2(self.x * factor, self.y * factor)

    __rmul__ = __mul__

    def __neg__(self) -> Vec2:
        return Vec2(-self.x, -self.y)

    def dot(self, other: Vec2) -> float:
        return self.x * other.x + self.y * other.y

    def cross(self, other: Vec2) -> float:
        return self.x * other.y - self.y * other.x

    def norm(self) -> float:
        return math.hypot(self.x, self.y)

    def distance_to(self, other: Vec2) -> float:
        return (self - other).norm()

    def normalized(self) -> Vec2:
        length = self.norm()
        if length == 0.0:
            raise ValueError("cannot normalize a zero vector")
        return Vec2(self.x / length, self.y / length)

    def rotated(self, angle_rad: float) -> Vec2:
        cosine, sine = math.cos(angle_rad), math.sin(angle_rad)
        return Vec2(cosine * self.x - sine * self.y, sine * self.x + cosine * self.y)

    def left_normal(self) -> Vec2:
        return Vec2(-self.y, self.x)
