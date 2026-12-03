#!/usr/bin/env python3
"""Bridge ROS 2 controller input and IMU telemetry over the flight controller UART."""

import argparse
from dataclasses import dataclass
import math
import signal
import sys
import time

from position_controller import ATTITUDE_TIMEOUT, MetricTracking, PositionController, yaw_from_quaternion


TARGET_SYSTEM = 1
TARGET_COMPONENT = 1
SOURCE_SYSTEM = 255
SOURCE_COMPONENT = 190
DEFAULT_BAUD_RATE = 2_000_000
UPDATE_PERIOD = 1.0 / 50.0
POLL_PERIOD = 1.0 / 200.0
CONTROLLER_TIMEOUT = 0.15
CONTROLLER_TOPIC = "/flight_controller/joy"
IMU_TOPIC = "/flight_controller/imu/data_raw"
METRIC_POSE_TOPIC = "/schlam/metric_pose"
IMU_FIELDS = 0x3F  # HIGHRES_IMU accelerometer and gyroscope fields
HEARTBEAT_TIMEOUT = 2.5
COMMAND_TIMEOUT = 1.0
CALIBRATION_TIMEOUT = 8.0
MAX_TILT = math.radians(25)
MAX_YAW_RATE = math.radians(90)


@dataclass(frozen=True)
class Controls:
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    throttle: float = 0.0
    arm: bool = False
    disarm: bool = False
    calibrate: bool = False
    climb: float = 0.0
    position_hold: bool = False


def attitude_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


class RosTopics:
    """Translate between the ROS controller topic and MAVLink telemetry."""

    def __init__(self, node, executor, observe_position=False):
        from geometry_msgs.msg import PoseStamped
        from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from sensor_msgs.msg import Imu, Joy

        self.node = node
        self.executor = executor
        self.imu_type = Imu
        self.latest = None
        self.received_at = -math.inf
        self.metric = MetricTracking()
        self.imu_publisher = node.create_publisher(Imu, IMU_TOPIC, qos_profile_sensor_data)
        node.create_subscription(
            Joy, CONTROLLER_TOPIC, self.receive_controls,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        if observe_position:
            node.create_subscription(PoseStamped, METRIC_POSE_TOPIC, self.receive_pose,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def receive_controls(self, message):
        if (len(message.axes), len(message.buttons)) not in ((4, 3), (5, 4)):
            self.latest = None
            return
        roll, pitch, yaw, throttle = message.axes[:4]
        climb = message.axes[4] if len(message.axes) == 5 else 0.0
        if not (all(-1.0 <= axis <= 1.0 for axis in (roll, pitch, yaw, climb))
                and 0.0 <= throttle <= 1.0
                and all(button in (0, 1) for button in message.buttons)):
            self.latest = None
            return
        arm, disarm, calibrate = map(bool, message.buttons[:3])
        hold = len(message.buttons) == 4 and bool(message.buttons[3])
        self.latest = Controls(roll, pitch, yaw, throttle, arm, disarm, calibrate, climb, hold)
        self.received_at = time.monotonic()

    def receive_pose(self, message):
        if message.header.frame_id != "world":
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        age = self.node.get_clock().now().nanoseconds * 1e-9 - stamp
        point, q = message.pose.position, message.pose.orientation
        self.metric.observe((point.x, point.y, point.z), yaw_from_quaternion(q.w, q.x, q.y, q.z),
                            stamp, age, time.monotonic())

    def read_controls(self):
        self.executor.spin_once(timeout_sec=0.0)
        if time.monotonic() - self.received_at < CONTROLLER_TIMEOUT:
            return self.latest
        return None

    def publish_imu(self, sample):
        if (sample.fields_updated & IMU_FIELDS) != IMU_FIELDS:
            return

        message = self.imu_type()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id = "flight_controller_imu"
        # MAVLink body forward/right/down to ROS body forward/left/up.
        message.linear_acceleration.x = sample.xacc
        message.linear_acceleration.y = -sample.yacc
        message.linear_acceleration.z = -sample.zacc
        message.angular_velocity.x = sample.xgyro
        message.angular_velocity.y = -sample.ygyro
        message.angular_velocity.z = -sample.zgyro
        message.orientation_covariance[0] = -1.0
        self.imu_publisher.publish(message)


class MavlinkConsole:
    def __init__(self, port, protocol, publish_imu=None):
        self.port = port
        self.protocol = protocol
        self.publish_imu = publish_imu
        self.mav = protocol.MAVLink(port, srcSystem=SOURCE_SYSTEM, srcComponent=SOURCE_COMPONENT)
        self.mav.robust_parsing = True
        self.start = time.monotonic()

    def messages(self):
        for msg in self.mav.parse_buffer(self.port.read(4096)) or ():
            if msg.get_srcSystem() != TARGET_SYSTEM or msg.get_srcComponent() != TARGET_COMPONENT:
                continue
            if msg.get_type() == "HIGHRES_IMU":
                if self.publish_imu is not None:
                    self.publish_imu(msg)
            else:
                yield msg

    def attitude(self, roll, pitch, yaw, throttle):
        elapsed_ms = int((time.monotonic() - self.start) * 1000) & 0xFFFFFFFF
        self.mav.set_attitude_target_send(
            elapsed_ms, TARGET_SYSTEM, TARGET_COMPONENT, 7,
            attitude_quaternion(roll, pitch, yaw), 0.0, 0.0, 0.0, throttle,
        )

    def arm(self, enabled):
        self.command(self.protocol.MAV_CMD_COMPONENT_ARM_DISARM, param1=float(enabled))

    def calibrate(self):
        self.command(self.protocol.MAV_CMD_PREFLIGHT_CALIBRATION, param5=2.0)

    def command(self, command, param1=0.0, param5=0.0):
        self.mav.command_long_send(
            TARGET_SYSTEM, TARGET_COMPONENT, command, 0, param1, 0.0, 0.0, 0.0, param5, 0.0, 0.0,
        )

    def ack_for(self, msg, command):
        return (
            msg.get_type() == "COMMAND_ACK"
            and msg.command == command
            and msg.target_system in (0, SOURCE_SYSTEM)
            and msg.target_component in (0, SOURCE_COMPONENT)
        )

    def result_name(self, result):
        entry = self.protocol.enums["MAV_RESULT"].get(result)
        return entry.name if entry else str(result)


def calibration_message(link, result):
    if result == link.protocol.MAV_RESULT_ACCEPTED:
        return "IMU calibration complete"
    return f"IMU calibration failed ({link.result_name(result)})"


def calibrate_once(link):
    protocol = link.protocol
    deadline = time.monotonic() + 6.0
    print("Waiting for flight controller heartbeat", flush=True)
    while time.monotonic() < deadline:
        heartbeat = next((msg for msg in link.messages() if msg.get_type() == "HEARTBEAT"), None)
        if heartbeat:
            break
        time.sleep(UPDATE_PERIOD)
    else:
        raise RuntimeError("No heartbeat from flight controller 1/1")

    if heartbeat.base_mode & protocol.MAV_MODE_FLAG_SAFETY_ARMED:
        raise RuntimeError("Disarm before calibrating")
    print("Calibrating IMU. Keep the vehicle stationary and level", flush=True)
    link.calibrate()
    deadline = time.monotonic() + CALIBRATION_TIMEOUT
    while time.monotonic() < deadline:
        for msg in link.messages():
            if link.ack_for(msg, protocol.MAV_CMD_PREFLIGHT_CALIBRATION) and msg.result != protocol.MAV_RESULT_IN_PROGRESS:
                status = calibration_message(link, msg.result)
                if msg.result != protocol.MAV_RESULT_ACCEPTED:
                    raise RuntimeError(status)
                print(status, flush=True)
                return
        time.sleep(UPDATE_PERIOD)
    raise RuntimeError("Timed out waiting for the IMU calibration result")


def fly(link, read_controls, max_throttle, position=None, read_pose=None):
    protocol = link.protocol
    old = None
    next_setpoint = last_setpoint = time.monotonic()
    last_heartbeat = -math.inf
    remote_armed = False
    armed = False
    arm_deadline = None
    arm_acknowledged = False
    calibration_deadline = None
    yaw = 0.0
    flight_yaw = None
    flight_yaw_at = -math.inf
    applied_throttle = 0.0
    pickup_throttle = None
    print("A arms with throttle released, B disarms, Y calibrates, X toggles position hold", flush=True)

    try:
        while True:
            now = time.monotonic()
            controls = read_controls()
            if controls is None:
                old = None
                if armed or arm_deadline is not None:
                    link.arm(False)
                    armed, arm_deadline = False, None
                    print("Controller input timed out. Disarm requested", flush=True)

            for msg in link.messages():
                if msg.get_type() == "ATTITUDE_QUATERNION":
                    flight_yaw = yaw_from_quaternion(msg.q1, msg.q2, msg.q3, msg.q4)
                    flight_yaw_at = now
                elif msg.get_type() == "HEARTBEAT":
                    if last_heartbeat == -math.inf:
                        print("Flight controller connected", flush=True)
                    last_heartbeat = now
                    remote_armed = bool(msg.base_mode & protocol.MAV_MODE_FLAG_SAFETY_ARMED)
                    if armed and not remote_armed:
                        armed = False
                        print("Flight controller disarmed", flush=True)
                    if arm_deadline is not None and arm_acknowledged and remote_armed and controls.throttle == 0:
                        armed = True
                        arm_deadline = None
                        print("Armed", flush=True)
                elif arm_deadline is not None and link.ack_for(msg, protocol.MAV_CMD_COMPONENT_ARM_DISARM):
                    if msg.result == protocol.MAV_RESULT_ACCEPTED and controls.throttle == 0:
                        arm_acknowledged = True
                        arm_deadline = now + HEARTBEAT_TIMEOUT
                    elif msg.result == protocol.MAV_RESULT_ACCEPTED:
                        link.arm(False)
                        arm_deadline = None
                        print("Arming canceled because the trigger moved", flush=True)
                    else:
                        arm_deadline = None
                        print(f"Arm rejected ({link.result_name(msg.result)})", flush=True)
                elif calibration_deadline is not None and link.ack_for(msg, protocol.MAV_CMD_PREFLIGHT_CALIBRATION):
                    if msg.result != protocol.MAV_RESULT_IN_PROGRESS:
                        calibration_deadline = None
                        if msg.result in (protocol.MAV_RESULT_ACCEPTED, protocol.MAV_RESULT_FAILED):
                            yaw = 0.0
                        print(calibration_message(link, msg.result), flush=True)

            connected = now - last_heartbeat < HEARTBEAT_TIMEOUT
            if controls is not None and controls.disarm and (old is None or not old.disarm):
                if connected or armed or arm_deadline is not None:
                    link.arm(False)
                    print("Disarm requested", flush=True)
                armed, arm_deadline = False, None
            elif (armed or arm_deadline is not None) and not connected:
                link.arm(False)
                armed, arm_deadline = False, None
                print("Flight controller heartbeat timed out", flush=True)
            elif arm_deadline is not None and (now >= arm_deadline or controls.throttle > 0):
                link.arm(False)
                arm_deadline = None
                print("Arming canceled. Release the trigger and press A to retry", flush=True)
            elif old is not None and controls.calibrate and not old.calibrate and calibration_deadline is None:
                if armed or remote_armed or arm_deadline is not None:
                    print("Disarm before calibrating", flush=True)
                elif connected:
                    link.calibrate()
                    calibration_deadline = now + CALIBRATION_TIMEOUT
                    print("Calibrating IMU. Keep the vehicle stationary and level", flush=True)
                else:
                    print("Waiting for flight controller heartbeat", flush=True)
            elif (old is not None and controls.arm and not old.arm and not armed
                  and arm_deadline is None and calibration_deadline is None):
                if not connected:
                    print("Waiting for flight controller heartbeat", flush=True)
                elif remote_armed:
                    print("Flight controller is already armed. Press B to disarm", flush=True)
                elif controls.throttle > 0:
                    print("Release the trigger before arming", flush=True)
                else:
                    link.attitude(0.0, 0.0, yaw, 0.0)
                    link.arm(True)
                    arm_acknowledged = False
                    arm_deadline = now + COMMAND_TIMEOUT

            if calibration_deadline is not None and now >= calibration_deadline:
                calibration_deadline = None
                print("Timed out waiting for the IMU calibration result", flush=True)
            toggle_hold = (old is not None and controls.position_hold and not old.position_hold
                           and not controls.disarm)
            pose = read_pose(now) if position is not None else None
            position_ready = pose is not None and flight_yaw is not None and now - flight_yaw_at < ATTITUDE_TIMEOUT
            if not armed:
                pickup_throttle = None
            if position is not None and position.active:
                if not armed or not position_ready or toggle_hold:
                    position.disable()
                    if armed:
                        pickup_throttle = applied_throttle
                        print(f"Position hold ended. Move the trigger through "
                              f"{pickup_throttle / max_throttle:.0%} to take over", flush=True)
            elif toggle_hold:
                if position is None:
                    print("Set --hover-throttle to use position hold", flush=True)
                elif not armed:
                    print("Arm before enabling position hold", flush=True)
                elif not position_ready:
                    print("Position hold requires fresh Schlam metric tracking and flight attitude", flush=True)
                else:
                    position.enable(pose)
                    pickup_throttle = None
                    print("Position hold enabled", flush=True)

            if armed and pickup_throttle is not None:
                manual_throttle = controls.throttle * max_throttle
                previous_throttle = (old or controls).throttle * max_throttle
                if (abs(manual_throttle - pickup_throttle) <= 0.03
                        or (manual_throttle - pickup_throttle) * (previous_throttle - pickup_throttle) <= 0.0):
                    pickup_throttle = None
                    print("Manual throttle active", flush=True)

            if controls is not None and connected and calibration_deadline is None and now >= next_setpoint:
                dt = min(now - last_setpoint, 2 * UPDATE_PERIOD)
                last_setpoint = now
                next_setpoint += (math.floor((now - next_setpoint) / UPDATE_PERIOD) + 1) * UPDATE_PERIOD
                if position is not None and position.active:
                    roll, pitch, yaw, applied_throttle = position.command(
                        pose, flight_yaw, controls.roll, controls.pitch, controls.yaw, controls.climb, dt,
                    )
                else:
                    roll, pitch = controls.roll * MAX_TILT, controls.pitch * MAX_TILT
                    applied_throttle = 0.0
                    if armed:
                        yaw = math.remainder(yaw + controls.yaw * MAX_YAW_RATE * dt, math.tau)
                        applied_throttle = (pickup_throttle if pickup_throttle is not None
                                            else controls.throttle * max_throttle)
                link.attitude(roll, pitch, yaw, applied_throttle)
            old = controls
            time.sleep(max(0.0, POLL_PERIOD - (time.monotonic() - now)))
    finally:
        if armed or arm_deadline is not None:
            link.arm(False)


def run_ros_bridge(port, protocol, max_throttle, hover_throttle, ros_args):
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node

    context = Context()
    context.init(args=ros_args)
    try:
        node = Node("flight_controller_bridge", context=context)
        try:
            with SingleThreadedExecutor(context=context) as executor:
                executor.add_node(node)
                position = PositionController(hover_throttle, max_throttle) if hover_throttle is not None else None
                topics = RosTopics(node, executor, observe_position=position is not None)
                link = MavlinkConsole(port, protocol, topics.publish_imu)
                print(f"Waiting for controller input on {CONTROLLER_TOPIC}", flush=True)
                fly(link, topics.read_controls, max_throttle, position, topics.metric.pose_at)
        finally:
            node.destroy_node()
    finally:
        context.try_shutdown()


def main():
    arguments = sys.argv[1:]
    ros_args = []
    if "--ros-args" in arguments:
        index = arguments.index("--ros-args")
        arguments, ros_args = arguments[:index], arguments[index:]

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyS0", help="MAVLink UART device (default /dev/ttyS0)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD_RATE,
                        help=f"MAVLink UART baud rate (default {DEFAULT_BAUD_RATE})")
    parser.add_argument("--max-throttle", type=float, default=1.0, help="scale full trigger travel to this value")
    parser.add_argument("--hover-throttle", type=float, help="measured hover throttle for Xbox position hold")
    parser.add_argument("--calibrate", action="store_true", help="calibrate IMU directly over UART and exit")
    args = parser.parse_args(arguments)
    if args.baud <= 0:
        parser.error("--baud must be positive")
    if not 0 < args.max_throttle <= 1:
        parser.error("--max-throttle must be in (0, 1]")
    if args.hover_throttle is not None and not 0 < args.hover_throttle < args.max_throttle:
        parser.error("--hover-throttle must be between zero and --max-throttle")
    if args.calibrate and ros_args:
        parser.error("--ros-args requires bridge mode")

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        import serial
        from pymavlink.dialects.v20 import common

        with serial.Serial(args.port, args.baud, timeout=0, write_timeout=0.1, exclusive=True) as port:
            if args.calibrate:
                calibrate_once(MavlinkConsole(port, common))
            else:
                run_ros_bridge(port, common, args.max_throttle, args.hover_throttle, ros_args)
    except KeyboardInterrupt:
        return 0
    except ImportError as error:
        print(
            f"{error}. Install requirements-xbox.txt and source your ROS 2 environment for bridge mode.",
            file=sys.stderr,
        )
        return 1
    except (OSError, RuntimeError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
