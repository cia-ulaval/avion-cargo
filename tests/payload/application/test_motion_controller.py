import asyncio
import math

import pytest

from payload.application.motion_controller import MotionController
from payload.domain.body_velocity import BodyVelocity
from payload.domain.motion.follower import FollowerConfig
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.planner import DockingGeometry
from payload.domain.motion.zone import SafeZone
from shared.contracts.payload_planar_state import PayloadPlanarStateEstimate

G = DockingGeometry()
ZONE = SafeZone.square_from_plane_pose(0, 0, 0, 0.8153)
ZERO = BodyVelocity(0, 0, 0)
WAITING = Vec2(-0.70, 0.30)
TARGET = Vec2(-0.70, -0.25)
COVARIANCE = tuple(tuple(1e-6 if i == j else 0.0 for j in range(6)) for i in range(6))
pytestmark = pytest.mark.asyncio


class Chassis:
    """Published estimates and drive on a common, deterministic control clock."""

    def __init__(self, position=WAITING, yaw=0.0):
        self.now = 1.0
        self.position = position
        self.yaw = yaw
        self.quality = "good"
        self.visible = True
        self.command = ZERO
        self.commands = []
        self.stops = 0
        self.latched = False
        self.fail = None

    def controller(self, **options):
        return MotionController(
            self, self, ZONE, contact=lambda: self.latched, clock=lambda: self.now, sleep=self.advance, **options
        )

    def latest_state(self):
        if self.fail == "source":
            raise RuntimeError("offline")
        if not self.visible:
            return None
        return PayloadPlanarStateEstimate(
            sequence=round(self.now * 1000),
            published_at_monotonic_ns=round(self.now * 1e9),
            frame_id="vtol_gravity_aligned_frame",
            reference_point="payload_chassis_origin",
            x_m=self.position.x,
            y_m=self.position.y,
            vx_m_s=0.0,
            vy_m_s=0.0,
            yaw_rad=self.yaw,
            yaw_rate_rad_s=0.0,
            covariance=COVARIANCE,
            position_bias_bound_m=(0, 0),
            yaw_bias_bound_rad=0,
            quality=self.quality,
        )

    async def advance(self, dt):
        v = self.command
        self.position += Vec2(v.vx_m_s, v.vy_m_s).rotated(self.yaw) * dt
        self.yaw += v.yaw_rate_rad_s * dt
        self.now += dt
        await asyncio.sleep(0)

    async def set_body_velocity(self, velocity):
        if self.fail == "drive":
            raise OSError("wheel failure")
        if self.fail == "hung":
            await asyncio.Future()
        self.command = velocity
        self.commands.append(velocity)
        return ()

    async def stop(self):
        if self.fail == "stop":
            raise OSError("stop failed")
        self.stops += 1
        self.command = ZERO


async def test_gate_is_a_full_stop_and_only_latch_contact_completes_entry():
    rig = Chassis(yaw=0.75)
    controller = rig.controller()
    assert (await controller.enter_plane()).failure.code == "gate_required"
    assert not rig.commands
    result = await controller.approach_gate()
    assert result.success and result.position.distance_to(G.gate) < 0.03
    assert rig.command == ZERO and abs(rig.yaw) < 0.1

    task = asyncio.create_task(controller.enter_plane())
    while not task.done() and rig.position.x < G.pickup.x:
        await asyncio.sleep(0)
    assert not task.done()
    rig.latched = True
    assert (await task).success
    assert rig.command == ZERO
    rig.latched = False
    assert (await controller.enter_plane()).failure.code == "gate_required"

    result = await controller.park(TARGET)
    assert result.success and result.position.distance_to(TARGET) < 0.03
    assert rig.command == ZERO


async def test_approval_cannot_be_reused_or_applied_to_a_changed_pose():
    rig = Chassis()
    controller = rig.controller()
    assert (await controller.approach_gate()).success
    rig.yaw = math.pi
    rig.now += 0.1
    assert (await controller.enter_plane()).failure.code == "not_aligned"
    assert (await controller.enter_plane()).failure.code == "gate_required"
    assert rig.command == ZERO


async def test_no_latch_contact_is_a_failure_even_after_reaching_the_pickup():
    rig = Chassis()
    controller = rig.controller()
    assert (await controller.approach_gate()).success
    result = await controller.enter_plane()
    assert result.failure.code == "contact_not_detected"
    assert rig.command == ZERO


async def test_degraded_quality_limits_translation():
    rig = Chassis()
    rig.quality = "degraded"
    result = await rig.controller().move_to(TARGET)
    assert result.success and result.position.distance_to(TARGET) < 0.03
    assert max(math.hypot(v.vx_m_s, v.vy_m_s) for v in rig.commands) == pytest.approx(0.05)
    assert rig.command == ZERO


async def test_planning_failure_latch_and_wrong_release_position_never_start_motion():
    rig = Chassis()
    controller = rig.controller()
    assert (await controller.move_to(Vec2(0.0, 0.0))).failure.code == "goal_inside_keep_out"
    assert (await controller.park(TARGET)).failure.code == "not_aligned"
    rig.latched = True
    assert (await controller.move_to(TARGET)).failure.code == "unexpected_contact"
    assert not rig.commands and rig.stops == 3


async def test_loss_of_estimate_stops_and_recovery_resumes_before_terminal_loss():
    rig = Chassis()
    controller = rig.controller()
    task = asyncio.create_task(controller.move_to(TARGET))
    await asyncio.sleep(0)
    assert rig.command != ZERO
    rig.visible = False
    await asyncio.sleep(0)
    assert rig.command == ZERO
    rig.visible = True
    await asyncio.sleep(0)
    assert rig.command != ZERO
    rig.visible = False
    assert (await task).failure.code == "position_lost"
    assert rig.command == ZERO


async def test_missing_pose_at_start_and_overall_timeout():
    rig = Chassis()
    rig.visible = False
    assert (await rig.controller().move_to(TARGET)).failure.code == "position_lost"
    assert not rig.commands
    rig.visible = True
    assert (await rig.controller(timeout_s=0.1).move_to(TARGET)).failure.code == "motion_timeout"
    assert rig.command == ZERO


async def test_busy_stop_and_cancellation_are_distinct():
    rig = Chassis()
    controller = rig.controller()
    task = asyncio.create_task(controller.move_to(TARGET))
    await asyncio.sleep(0)
    assert (await controller.park(TARGET)).failure.code == "busy"
    assert rig.command != ZERO
    await controller.stop()
    assert rig.command == ZERO
    assert (await task).failure.code == "stopped"
    task = asyncio.create_task(controller.move_to(TARGET))
    await asyncio.sleep(0)
    assert rig.command != ZERO
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert rig.command == ZERO


@pytest.mark.parametrize("failure", ["source", "drive", "hung", "stop"])
async def test_control_fault_never_reports_success(failure):
    rig = Chassis()
    rig.fail = failure
    result = await rig.controller(config=FollowerConfig(control_period_s=0.01)).move_to(TARGET)
    if failure == "stop":
        assert result.failure.code == "stop_failed"
    else:
        assert result.failure.code == "control_failed" and rig.stops > 0


async def test_cancelling_the_final_stop_still_waits_for_the_wheels():
    started, resume = asyncio.Event(), asyncio.Event()

    class SlowBrake(Chassis):
        async def stop(self):
            started.set()
            await resume.wait()
            await super().stop()

    rig = SlowBrake()
    controller = rig.controller(timeout_s=0.08)
    task = asyncio.create_task(controller.move_to(TARGET))
    await started.wait()
    task.cancel()
    await asyncio.sleep(0)
    task.cancel()
    await asyncio.sleep(0)
    assert (await controller.move_to(TARGET)).failure.code == "busy"
    resume.set()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert rig.stops == 1 and rig.command == ZERO


async def test_stop_serializes_with_a_wheel_write_already_in_flight():
    writing, resume = asyncio.Event(), asyncio.Event()

    class SlowDrive(Chassis):
        async def set_body_velocity(self, velocity):
            writing.set()
            await resume.wait()
            return await super().set_body_velocity(velocity)

    rig = SlowDrive()
    controller = rig.controller()
    task = asyncio.create_task(controller.move_to(TARGET))
    await writing.wait()
    stop = asyncio.create_task(controller.stop())
    await asyncio.sleep(0)
    resume.set()
    await stop
    assert rig.command == ZERO
    assert (await task).failure.code == "stopped"
    assert rig.position == WAITING


async def test_a_pose_that_expires_while_being_read_cannot_drive_the_wheels():
    class SlowSource(Chassis):
        def latest_state(self):
            self.now -= 0.29
            estimate = super().latest_state()
            self.now += 0.31
            return estimate

    rig = SlowSource()
    result = await rig.controller().move_to(TARGET)
    assert result.failure.code == "position_lost"
    assert not rig.commands


async def test_reapproach_after_interruption_revalidates_the_gate_but_cannot_start_inside_the_plane():
    rig = Chassis()
    controller = rig.controller()
    assert (await controller.approach_gate()).success
    await controller.stop()
    assert (await controller.enter_plane()).failure.code == "gate_required"
    t = rig.now
    assert (await controller.approach_gate()).success
    assert rig.now - t >= 1.0
    rig.position = G.pickup
    rig.now += 0.1
    assert (await controller.approach_gate()).failure.code == "start_inside_keep_out"
    assert rig.command == ZERO
