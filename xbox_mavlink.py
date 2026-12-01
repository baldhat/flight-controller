#!/usr/bin/env python3
"""Send gamepad attitude targets and preflight commands to the flight controller."""

import argparse
from dataclasses import dataclass
import math
import os
import signal
import sys
import time


TARGET_SYSTEM = 1
TARGET_COMPONENT = 1
SOURCE_SYSTEM = 255
SOURCE_COMPONENT = 190
DEFAULT_BAUD_RATE = 921600
UPDATE_PERIOD = 1.0 / 50.0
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


def axis(raw, deadzone):
    value = min(abs(raw) / 32767, 1.0)
    return math.copysign(max(0.0, value - deadzone) / (1.0 - deadzone), raw)


def trigger_axis(pygame, trigger):
    if trigger == "left":
        return pygame.CONTROLLER_AXIS_TRIGGERLEFT
    return pygame.CONTROLLER_AXIS_TRIGGERRIGHT


def throttle_from_trigger(raw):
    return max(0.0, axis(raw, 0.03))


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


class XboxController:
    def __init__(self, pygame, sdl, index, throttle_trigger="left"):
        self.pygame = pygame
        self.throttle_axis = trigger_axis(pygame, throttle_trigger)
        devices = {
            i: pygame.joystick.Joystick(i).get_name() or "Unnamed controller"
            for i in range(sdl.get_count())
            if sdl.is_controller(i)
        }
        if index is None:
            index = next(
                (i for i, name in devices.items() if "xbox" in name.lower().replace("-", "")),
                next(iter(devices), None),
            )
        if index not in devices:
            if index is not None and 0 <= index < sdl.get_count():
                raise RuntimeError(
                    f"Controller {index} has no SDL mapping. "
                    f"Use --inspect-controller {index} to identify its controls, then pass --mapping."
                )
            raise RuntimeError("No matching SDL gamepad. Run with --list-controllers to see available devices.")
        self.device = sdl.Controller(index)
        print(f"Using {devices[index]} (controller {index}) with the {throttle_trigger} trigger for throttle",
              flush=True)

    def read(self):
        pygame = self.pygame
        pygame.event.get()
        if not self.device.attached():
            raise RuntimeError("Gamepad disconnected")
        return Controls(
            roll=axis(self.device.get_axis(pygame.CONTROLLER_AXIS_RIGHTX), 0.08),
            pitch=axis(self.device.get_axis(pygame.CONTROLLER_AXIS_RIGHTY), 0.08),
            yaw=axis(self.device.get_axis(pygame.CONTROLLER_AXIS_LEFTX), 0.08),
            throttle=throttle_from_trigger(self.device.get_axis(self.throttle_axis)),
            arm=self.device.get_button(pygame.CONTROLLER_BUTTON_A),
            disarm=self.device.get_button(pygame.CONTROLLER_BUTTON_B),
            calibrate=self.device.get_button(pygame.CONTROLLER_BUTTON_Y),
        )


def list_controllers(pygame, sdl):
    count = pygame.joystick.get_count()
    if count == 0:
        print("SDL sees no joysticks. Check USB pairing and access to /dev/input/event*.")
    for index in range(count):
        try:
            device = pygame.joystick.Joystick(index)
        except pygame.error as error:
            print(f"{index}  Unable to open joystick ({error})")
            continue
        mapping = "mapped gamepad" if sdl.is_controller(index) else "raw joystick"
        print(f"{index}  {device.get_name()} ({mapping})  GUID {device.get_guid()}  "
              f"{device.get_numaxes()} axes, {device.get_numbuttons()} buttons")


def inspect_controller(pygame, sdl, index, throttle_trigger, max_throttle):
    if not 0 <= index < pygame.joystick.get_count():
        raise RuntimeError(f"Controller {index} is unavailable. Run with --list-controllers.")

    device = pygame.joystick.Joystick(index)
    mapped = sdl.Controller(index) if sdl.is_controller(index) else None
    throttle_axis = trigger_axis(pygame, throttle_trigger)
    instance_id = device.get_instance_id()
    axis_count = device.get_numaxes()
    button_count = device.get_numbuttons()
    print(f"{device.get_name()} (GUID {device.get_guid()})", flush=True)
    print("Move one control at a time. Press Ctrl+C to exit.", flush=True)
    previous_axes = None
    previous_buttons = None
    previous_throttle = None
    while True:
        for event in pygame.event.get():
            if event.type == pygame.JOYDEVICEREMOVED and event.instance_id == instance_id:
                raise RuntimeError("Gamepad disconnected")
        axes = tuple(device.get_axis(i) for i in range(axis_count))
        buttons = tuple(f"b{i}" for i in range(button_count) if device.get_button(i))
        raw_trigger = mapped.get_axis(throttle_axis) if mapped is not None else None
        throttle = (
            round(throttle_from_trigger(raw_trigger) * max_throttle, 3)
            if raw_trigger is not None else None
        )
        if (previous_axes is None or buttons != previous_buttons or throttle != previous_throttle
                or any(abs(value - last) >= 0.05 for value, last in zip(axes, previous_axes))):
            axis_text = " ".join(f"a{i}={value:+.2f}" for i, value in enumerate(axes))
            line = f"Axes {axis_text or '(none)'}  |  Pressed {' '.join(buttons) or '(none)'}"
            if throttle is not None:
                line += f"  |  {throttle_trigger.title()} trigger {raw_trigger}  |  Throttle if armed {throttle:.1%}"
            print(line, flush=True)
            previous_axes, previous_buttons = axes, buttons
            previous_throttle = throttle
        time.sleep(0.05)


class MavlinkConsole:
    def __init__(self, port, protocol):
        self.port = port
        self.protocol = protocol
        self.mav = protocol.MAVLink(port, srcSystem=SOURCE_SYSTEM, srcComponent=SOURCE_COMPONENT)
        self.mav.robust_parsing = True
        self.start = time.monotonic()

    def messages(self):
        messages = self.mav.parse_buffer(self.port.read(4096)) or ()
        return (
            msg for msg in messages
            if msg.get_srcSystem() == TARGET_SYSTEM and msg.get_srcComponent() == TARGET_COMPONENT
        )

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


def fly(link, gamepad, max_throttle):
    protocol = link.protocol
    old = gamepad.read()
    last_tick = time.monotonic()
    last_heartbeat = -math.inf
    remote_armed = False
    armed = False
    arm_deadline = None
    arm_acknowledged = False
    calibration_deadline = None
    yaw = 0.0
    print("A arms with throttle released, B disarms, Y calibrates while disarmed", flush=True)

    try:
        while True:
            now = time.monotonic()
            dt = min(now - last_tick, 2 * UPDATE_PERIOD)
            last_tick = now
            controls = gamepad.read()

            for msg in link.messages():
                if msg.get_type() == "HEARTBEAT":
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
            if controls.disarm and not old.disarm:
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
            elif controls.calibrate and not old.calibrate and calibration_deadline is None:
                if armed or remote_armed or arm_deadline is not None:
                    print("Disarm before calibrating", flush=True)
                elif connected:
                    link.calibrate()
                    calibration_deadline = now + CALIBRATION_TIMEOUT
                    print("Calibrating IMU. Keep the vehicle stationary and level", flush=True)
                else:
                    print("Waiting for flight controller heartbeat", flush=True)
            elif controls.arm and not old.arm and not armed and arm_deadline is None and calibration_deadline is None:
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
            if connected and calibration_deadline is None:
                if armed:
                    yaw = math.remainder(yaw + controls.yaw * MAX_YAW_RATE * dt, math.tau)
                link.attitude(
                    controls.roll * MAX_TILT, controls.pitch * MAX_TILT, yaw,
                    controls.throttle * max_throttle if armed else 0.0,
                )
            old = controls
            time.sleep(max(0.0, UPDATE_PERIOD - (time.monotonic() - now)))
    finally:
        if armed or arm_deadline is not None:
            link.arm(False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyS0", help="MAVLink UART device (default /dev/ttyS0)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD_RATE,
                        help=f"MAVLink UART baud rate (default {DEFAULT_BAUD_RATE})")
    parser.add_argument("--controller", type=int, help="SDL device index (default prefers a mapped Xbox gamepad)")
    parser.add_argument("--mapping", metavar="SDL_MAPPING", help="SDL mapping line in GUID,name,bindings format")
    parser.add_argument("--throttle-trigger", choices=("left", "right"), default="left",
                        help="trigger used for throttle (default left)")
    parser.add_argument("--max-throttle", type=float, default=1.0, help="scale full trigger travel to this value")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--calibrate", action="store_true", help="calibrate IMU and exit without opening a gamepad")
    modes.add_argument("--list-controllers", action="store_true", help="list mapped and raw joysticks without opening UART")
    modes.add_argument("--inspect-controller", type=int, metavar="INDEX",
                       help="show raw controls and mapped throttle without opening UART")
    args = parser.parse_args()
    if args.baud <= 0:
        parser.error("--baud must be positive")
    if not 0 < args.max_throttle <= 1:
        parser.error("--max-throttle must be in (0, 1]")

    input_only = args.list_controllers or args.inspect_controller is not None
    try:
        if not input_only:
            import serial
            from pymavlink.dialects.v20 import common
        if not args.calibrate:
            os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
            os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
            os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
            if args.mapping:
                os.environ["SDL_GAMECONTROLLERCONFIG"] = args.mapping
            import pygame
            from pygame._sdl2 import controller as sdl
    except ImportError as error:
        parser.exit(
            1,
            f"{error}. From the repository directory, run "
            "python3 -m pip install --only-binary=:all: -r requirements-xbox.txt\n",
        )

    def stop(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        if not args.calibrate:
            pygame.display.init()
            pygame.joystick.init()
            sdl.init()
            if args.list_controllers:
                list_controllers(pygame, sdl)
                return 0
            if args.inspect_controller is not None:
                inspect_controller(pygame, sdl, args.inspect_controller, args.throttle_trigger, args.max_throttle)
                return 0
            gamepad = XboxController(pygame, sdl, args.controller, args.throttle_trigger)
        with serial.Serial(args.port, args.baud, timeout=0, write_timeout=0.1, exclusive=True) as port:
            link = MavlinkConsole(port, common)
            if args.calibrate:
                calibrate_once(link)
            else:
                fly(link, gamepad, args.max_throttle)
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError, ValueError) as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        if not args.calibrate:
            sdl.quit()
            pygame.quit()
    return 0


if __name__ == "__main__":
    sys.exit(main())
