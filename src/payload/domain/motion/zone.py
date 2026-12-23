from __future__ import annotations

from dataclasses import dataclass

from payload.domain.motion.geometry import Vec2, require_finite


@dataclass(frozen=True, slots=True)
class HalfPlane:
    """
    The points p with normal . p <= offset_m, for a unit normal.
    """

    normal: Vec2
    offset_m: float

    def __post_init__(self) -> None:
        require_finite(offset_m=self.offset_m)
        if abs(self.normal.norm() - 1.0) > 1e-9:
            raise ValueError("half-plane normal must be a unit vector")

    def clearance_m(self, point: Vec2) -> float:
        return self.offset_m - self.normal.dot(point)


@dataclass(frozen=True, slots=True)
class SafeZone:
    """
    The area where the payload centre may be, as the intersection of half-planes in the plane frame.
    """

    half_planes: tuple[HalfPlane, ...]

    def clearance_m(self, point: Vec2) -> float:
        """Distance to the nearest edge, negative outside."""
        return min(half_plane.clearance_m(point) for half_plane in self.half_planes)

    @classmethod
    def square_from_plane_pose(
        cls, plane_x: float, plane_y: float, plane_yaw_rad: float, half_side_m: float
    ) -> SafeZone:
        """
        The square of half side `half_side_m` centred on the DLZ origin, seen from the plane.

        The pose is that of the plane in the DLZ frame. The edges of a DLZ fixed in the DLZ frame
        become four half-planes in the plane frame, so the plan can follow the plane frame while
        the DLZ edge stays where it is.
        """
        require_finite(plane_x=plane_x, plane_y=plane_y, plane_yaw_rad=plane_yaw_rad, half_side_m=half_side_m)
        origin = Vec2(plane_x, plane_y)
        planes = []
        for dlz_normal in (Vec2(1.0, 0.0), Vec2(-1.0, 0.0), Vec2(0.0, 1.0), Vec2(0.0, -1.0)):
            planes.append(HalfPlane(dlz_normal.rotated(-plane_yaw_rad), half_side_m - dlz_normal.dot(origin)))
        return cls(tuple(planes))
