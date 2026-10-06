#!/usr/bin/env python
"""
| File: nonlinear_controller.py
| Author: Marcelo Jacinto and Joao Pinto (marcelo.jacinto@tecnico.ulisboa.pt, joao.s.pinto@tecnico.ulisboa.pt)
| License: BSD-3-Clause. Copyright (c) 2023, Marcelo Jacinto. All rights reserved.
| Description: This files serves as an example on how to use the control backends API to create a custom controller
for the vehicle from scratch and use it to perform a simulation, without using PX4 nor ROS. In this controller, we
provide a quick way of following a given trajectory specified in csv files or track an hard-coded trajectory based
on exponentials! NOTE: This is just an example, to demonstrate the potential of the API. A much more flexible solution
can be achieved
"""

# Imports to be able to log to the terminal with fancy colors
import carb

# Imports from the Pegasus library
from pegasus.simulator.logic.state import State
from pegasus.simulator.logic.backends import Backend

# Auxiliary scipy and numpy modules
import numpy as np
import sys
import time


sys.path.append("/home/baldhat/dev/drone/controller/sitl/cmake-build-isaac")
import sitl_controller


from utils import pwmToAngular
from input_handler import InputState, XboxController

class Controller(Backend):

    def __init__(self, input_source: XboxController = None):
        self.input_ref = [0.0, 0.0, 0.0, 0.0]
        self.gyro = [0.0, 0.0, 0.0]
        #self.controller = sitl_controller.Controller(0.15, 0.20, 0.003, 0.2, 0.1, 0.00001)
        self.controller = sitl_controller.Controller(1500.0, 0, 0, 2000.0, 0, 0.0000)
        self.input_source = input_source
        self.setpoint = sitl_controller.Input(0, 1230, 0, 0)

    def start(self):
        pass

    def stop(self):
        pass

    def update_sensor(self, sensor_type: str, data):
        if 'angular_velocity' in data:
            self.gyro = data['angular_velocity']

    def update_state(self, state: State):
        pass

    def input_reference(self):
        return self.input_ref

    def update(self, dt: float):
        if self.input_source is not None:
            inputState = self.input_source.read()
            yaw = inputState.yaw
            throttle = inputState.throttle
            pitch = inputState.pitch
            roll = inputState.roll
            self.setpoint = sitl_controller.Input(0.0, float(throttle), 0.0, pitch)

        state = sitl_controller.State()
        state.omega_x = self.gyro[0]
        state.omega_y = self.gyro[1]
        state.omega_z = self.gyro[2]
        print(state.omega_x, state.omega_y, state.omega_z)
        command = self.controller.update(state, self.setpoint, dt)
        self.input_ref = pwmToAngular(np.array([command.motor1_pwm, command.motor2_pwm, command.motor3_pwm, command.motor4_pwm]))

    def reset(self):
        """
        Method that when implemented, should handle the reset of the vehicle simulation to its original state
        """
        pass

    def update_graphical_sensor(self, sensor_type: str, data):
        """
        For this demo we do not care about graphical sensors such as camera, therefore we can ignore this callback
        """
        pass