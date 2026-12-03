import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from position_controller import MetricPose, MetricTracking, PositionController
from xbox_mavlink import Controls, fly


class PositionControllerTests(unittest.TestCase):
    def test_metric_tracking_requires_recent_consistent_samples(self):
        tracking = MetricTracking()
        tracking.observe((0., 0., 0.), 0., 10., 0., 100.)
        self.assertIsNone(tracking.pose_at(100.))
        tracking.observe((0.05, 0., 0.), 0., 10.1, 0.02, 100.1)
        self.assertAlmostEqual(tracking.pose_at(100.1).velocity[0], 0.5)
        tracking.observe((0.1, 0., 0.), 0., 10.2, 0.35, 100.2)
        self.assertIsNone(tracking.pose_at(100.34))
        tracking.observe((10., 0., 0.), 0., 10.3, 0., 100.3)
        self.assertIsNone(tracking.pose_at(100.3))

    def test_engage_captures_position_and_uses_flight_controller_yaw(self):
        controller = PositionController(0.45, 0.65)
        pose = MetricPose((1., 2., 3.), math.pi / 2, (0., 0., 0.), 100., 1.)
        controller.enable(pose)
        self.assertEqual(controller.command(pose, 0.2, 0., 0., 0., 0., 0.02),
                         (-0., -0., 0.2, 0.45))

        roll, pitch, yaw, throttle = controller.command(pose, 0.2, 0., -1., 0.5, 1., 0.02)
        self.assertAlmostEqual(controller.target[0], 1.)
        self.assertGreater(controller.target[1], 2.)
        self.assertGreater(controller.target[2], 3.)
        self.assertLess(pitch, 0.)
        self.assertGreater(yaw, 0.2)
        self.assertGreater(throttle, 0.45)
        self.assertLessEqual(throttle, 0.65)


    def test_disturbance_does_not_move_the_captured_target(self):
        controller = PositionController(0.45, 0.65)
        initial = MetricPose((0., 0., 0.), 0., (0., 0., 0.), 100., 1.)
        displaced = MetricPose((2., 0., -1.), 0., (0., 0., 0.), 101., 2.)
        controller.enable(initial)
        _, pitch, _, throttle = controller.command(displaced, 0., 0., 0., 0., 0., 0.02)
        self.assertEqual(controller.target, initial.position)
        self.assertGreater(pitch, 0.)
        self.assertLessEqual(pitch, math.radians(15))
        self.assertGreater(throttle, 0.45)


def message(kind, **fields):
    return SimpleNamespace(get_type=lambda: kind, **fields)


class SimulatedLink:
    protocol = SimpleNamespace(MAV_MODE_FLAG_SAFETY_ARMED=128, MAV_CMD_COMPONENT_ARM_DISARM=400,
                               MAV_CMD_PREFLIGHT_CALIBRATION=241, MAV_RESULT_ACCEPTED=0)

    def __init__(self, clock):
        self.clock = clock
        self.armed = False
        self.arm_ack = False
        self.commands = []

    def messages(self):
        if self.arm_ack:
            self.arm_ack = False
            yield message("COMMAND_ACK", command=400, result=0)
        yield message("HEARTBEAT", base_mode=128 if self.armed else 0)
        yield message("ATTITUDE_QUATERNION", q1=1., q2=0., q3=0., q4=0.)

    def arm(self, enabled):
        self.armed = enabled
        self.arm_ack = enabled

    def ack_for(self, msg, command):
        return msg.get_type() == "COMMAND_ACK" and msg.command == command

    def attitude(self, roll, pitch, yaw, throttle):
        self.commands.append((self.clock.monotonic(), throttle))


class BridgeModeTests(unittest.TestCase):
    def test_hold_needs_fresh_metric_pose_and_a_new_press(self):
        clock = SimpleNamespace(now=0.)
        clock.monotonic = lambda: clock.now

        def sleep(seconds):
            clock.now += seconds

        clock.sleep = sleep
        position = PositionController(0.45, 1.0)
        link = SimulatedLink(clock)
        pose = MetricPose((0., 0., 0.), 0., (0., 0., 0.), 0., 1.)

        def controls():
            now = clock.now
            if now >= 0.35:
                raise KeyboardInterrupt
            return Controls(
                arm=0.01 <= now < 0.02,
                position_hold=0.04 <= now < 0.14 or 0.18 <= now < 0.21,
                throttle=0.50 if now >= 0.30 else 0.0,
            )

        def read_pose(now):
            return pose if 0.10 <= now < 0.25 else None

        with patch("xbox_mavlink.time", clock), patch("builtins.print"):
            with self.assertRaises(KeyboardInterrupt):
                fly(link, controls, 1.0, position, read_pose)

        self.assertFalse(position.active)
        self.assertFalse(link.armed)
        self.assertTrue(all(throttle == 0.0 for time, throttle in link.commands if time < 0.18))
        self.assertTrue(any(0.18 <= time < 0.25 and throttle == 0.45 for time, throttle in link.commands))
        self.assertTrue(any(0.25 <= time < 0.30 and throttle == 0.45 for time, throttle in link.commands))
        self.assertTrue(any(time >= 0.30 and throttle == 0.50 for time, throttle in link.commands))


if __name__ == "__main__":
    unittest.main()
