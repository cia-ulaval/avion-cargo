from dataclasses import dataclass, replace
from math import inf, nan

import pytest

from payload.application.motion_estimate import MotionEstimateReader
from payload.domain.motion.follower import FollowerConfig
from shared.contracts.payload_planar_state import PayloadPlanarStateEstimate


def _covariance(*changes):
    matrix = [[0.0] * 6 for _ in range(6)]
    matrix[4][4] = 0.01
    for i, j, value in changes:
        matrix[i][j] = value
    return tuple(tuple(row) for row in matrix)


STATE = PayloadPlanarStateEstimate(
    sequence=10,
    published_at_monotonic_ns=1_000_000_000,
    frame_id="vtol_gravity_aligned_frame",
    reference_point="payload_chassis_origin",
    x_m=0.2,
    y_m=0.1,
    vx_m_s=0.0,
    vy_m_s=0.0,
    yaw_rad=-0.4,
    yaw_rate_rad_s=0.0,
    covariance=_covariance(),
    position_bias_bound_m=(0.0, 0.0),
    yaw_bias_bound_rad=0.02,
    quality="good",
)


@dataclass
class Source:
    state: PayloadPlanarStateEstimate | None = STATE

    def latest_state(self):
        return self.state


@pytest.mark.parametrize("quality", ["good", "degraded"])
def test_reader_preserves_quality_and_bounds_yaw_with_bias_and_configured_sigma(quality):
    source = Source(replace(STATE, quality=quality))
    reader = MotionEstimateReader(source, FollowerConfig(sigma_factor=2), max_yaw_error_rad=0.25)
    result = reader.read(1.0)
    assert result.quality == quality
    assert result.yaw_rad == -0.4
    assert result.yaw_error_rad == pytest.approx(0.22)
    assert MotionEstimateReader(source, FollowerConfig(), max_yaw_error_rad=0.31).read(1.0) is None


@pytest.mark.parametrize(
    "changes",
    [
        {"quality": "poor"},
        {"quality": "unknown"},
        {"quality": "unrecognized"},
        {"frame_id": "world"},
        {"reference_point": "antenna"},
        {"sequence": -1},
        {"sequence": True},
        {"published_at_monotonic_ns": 1.0e9},
        {"published_at_monotonic_ns": 1_030_000_000},
        {"x_m": nan},
        {"vy_m_s": -inf},
        {"yaw_rad": inf},
        {"yaw_rate_rad_s": False},
        {"covariance": _covariance()[:-1]},
        {"covariance": ((),) * 6},
        {"covariance": _covariance((3, 3, nan))},
        {"covariance": _covariance((4, 4, -0.001))},
        {"covariance": _covariance((2, 5, 0.01))},
        {"covariance": _covariance((2, 5, 0.01), (5, 2, 0.01))},
    ],
)
def test_bad_publication_is_unavailable(changes):
    reader = MotionEstimateReader(Source(replace(STATE, **changes)), FollowerConfig())
    assert reader.read(1.0) is None


def test_missing_repeated_and_stale_publications():
    source = Source(None)
    reader = MotionEstimateReader(source, FollowerConfig(fix_timeout_s=0.1))
    assert reader.read(1.0) is None
    source.state = STATE
    assert reader.read(1.0).fix.timestamp_s == 1.0
    source.state = replace(STATE)
    assert reader.read(1.05).fix.timestamp_s == 1.0
    assert reader.read(1.1).fix.timestamp_s == 1.0
    assert reader.read(1.11) is None


def test_recent_low_quality_state_blocks_replaying_an_older_good_state():
    source = Source(replace(STATE, quality="poor"))
    reader = MotionEstimateReader(source, FollowerConfig())
    assert reader.read(1.0) is None
    source.state = replace(STATE, sequence=9, published_at_monotonic_ns=990_000_000)
    assert reader.read(1.01) is None


def test_accept_roundoff_on_a_singular_covariance():
    covariance = _covariance((2, 5, 1e-15), (5, 2, 1e-15))
    reader = MotionEstimateReader(Source(replace(STATE, covariance=covariance)), FollowerConfig())
    assert reader.read(1.0) is not None


@pytest.mark.parametrize(
    ("sequence", "published_ns"),
    [(9, 1_010_000_000), (10, 1_010_000_000), (10, 1_000_000_000), (11, 999_999_999), (11, 1_000_000_000)],
)
def test_changed_state_must_advance_both_clocks(sequence, published_ns):
    source = Source()
    reader = MotionEstimateReader(source, FollowerConfig())
    assert reader.read(1.0) is not None
    source.state = replace(STATE, x_m=0.3, sequence=sequence, published_at_monotonic_ns=published_ns)
    assert reader.read(1.01) is None
    source.state = replace(STATE, sequence=11, published_at_monotonic_ns=1_010_000_000)
    assert reader.read(1.01) is not None


def test_sensor_service_failure_propagates_to_controller():
    class FailingSource:
        def latest_state(self):
            raise RuntimeError("source offline")

    with pytest.raises(RuntimeError, match="source offline"):
        MotionEstimateReader(FailingSource(), FollowerConfig()).read(1.0)
