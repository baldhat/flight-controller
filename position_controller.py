"""Companion-side position hold in Schlam's gravity-aligned metric frame."""

from dataclasses import dataclass
import math


POSE_TIMEOUT = 0.25
ATTITUDE_TIMEOUT = 0.18
GRAVITY = 9.80665
MAX_TILT = math.radians(15)
MAX_HORIZONTAL_SPEED = 0.6
MAX_CLIMB_SPEED = 0.4
MAX_YAW_RATE = math.radians(45)


def clamp(value, lower, upper):
    return min(max(value, lower), upper)


def wrap_angle(angle):
    return math.remainder(angle, math.tau)


def yaw_from_quaternion(w, x, y, z):
    length = math.hypot(w, x, y, z)
    if not math.isfinite(length) or length < 1e-6:
        return None
    w, x, y, z = (value / length for value in (w, x, y, z))
    forward_x = 1 - 2 * (y * y + z * z)
    forward_y = 2 * (w * z + x * y)
    if math.hypot(forward_x, forward_y) < 0.1:
        return None
    return math.atan2(forward_y, forward_x)


@dataclass(frozen=True)
class MetricPose:
    position: tuple[float, float, float]
    heading: float
    velocity: tuple[float, float, float] | None
    stamp: float
    expires_at: float


class MetricTracking:
    def __init__(self):
        self.latest = None

    def observe(self, position, heading, stamp, age, now):
        if heading is None or not all(math.isfinite(value) for value in position):
            return
        if not -0.05 <= age < POSE_TIMEOUT:
            return

        previous = self.latest
        velocity = None
        if previous is not None:
            dt = stamp - previous.stamp
            if dt <= 0.0:
                return
            if dt < POSE_TIMEOUT and now < previous.expires_at:
                measured = tuple((value - old) / dt for value, old in zip(position, previous.position))
                if math.hypot(*measured) <= 5.0:
                    if previous.velocity is None:
                        velocity = measured
                    else:
                        weight = -math.expm1(-dt / 0.15)
                        velocity = tuple(old + weight * (value - old)
                                         for old, value in zip(previous.velocity, measured))
        self.latest = MetricPose(position, heading, velocity, stamp, now + POSE_TIMEOUT - max(age, 0.0))

    def pose_at(self, now):
        pose = self.latest
        if pose is not None and pose.velocity is not None and now < pose.expires_at:
            return pose
        return None


class PositionController:
    def __init__(self, hover_throttle, max_throttle):
        self.hover_throttle = hover_throttle
        self.max_throttle = max_throttle
        self.target = None
        self.heading = 0.0

    @property
    def active(self):
        return self.target is not None

    def enable(self, pose):
        self.target = pose.position
        self.heading = pose.heading

    def disable(self):
        self.target = None

    def command(self, pose, flight_yaw, roll_stick, pitch_stick, yaw_stick, climb_stick, dt):
        # The sticks are body-relative. Schlam uses forward/left/up and positive CCW yaw.
        forward, left = -pitch_stick, -roll_stick
        speed_scale = MAX_HORIZONTAL_SPEED / max(1.0, math.hypot(forward, left))
        c, s = math.cos(pose.heading), math.sin(pose.heading)
        vx = speed_scale * (c * forward - s * left)
        vy = speed_scale * (s * forward + c * left)
        vz = climb_stick * MAX_CLIMB_SPEED

        x, y, z = pose.position
        target_x, target_y, target_z = self.target
        dx, dy, dz = target_x - x, target_y - y, target_z - z
        # Limit target motion from the sticks without moving a stationary target after a disturbance.
        if vx or vy:
            horizontal_lead = max(1.0, math.hypot(dx, dy))
            dx, dy = dx + vx * dt, dy + vy * dt
            scale = horizontal_lead / max(horizontal_lead, math.hypot(dx, dy))
            dx, dy = dx * scale, dy * scale
            target_x, target_y = x + dx, y + dy
        if vz:
            vertical_lead = max(0.6, abs(dz))
            dz = clamp(dz + vz * dt, -vertical_lead, vertical_lead)
            target_z = z + dz
        self.target = (target_x, target_y, target_z)
        self.heading = wrap_angle(self.heading - yaw_stick * MAX_YAW_RATE * dt)

        measured_x, measured_y, measured_z = pose.velocity
        ax = 1.2 * dx + 1.3 * (vx - measured_x)
        ay = 1.2 * dy + 1.3 * (vy - measured_y)
        up = GRAVITY + clamp(2.0 * dz + 1.2 * (vz - measured_z), -3.0, 3.0)
        lateral_limit = up * math.tan(MAX_TILT)
        scale = lateral_limit / max(lateral_limit, math.hypot(ax, ay))
        ax, ay = ax * scale, ay * scale

        # Rotate into the desired heading, then express the attitude in MAVLink FRD/NED.
        c, s = math.cos(self.heading), math.sin(self.heading)
        forward, left = c * ax + s * ay, -s * ax + c * ay
        thrust = math.hypot(forward, left, up)
        roll = -math.asin(left / thrust)
        pitch = -math.atan2(forward, up)
        yaw = wrap_angle(flight_yaw - wrap_angle(self.heading - pose.heading))
        throttle = min(self.max_throttle, self.hover_throttle * thrust / GRAVITY)
        return roll, pitch, yaw, throttle
