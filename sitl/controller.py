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

def map_range(x, in_min, in_max, out_min, out_max):
    return (x - in_min) * (out_max - out_min) // (in_max - in_min) + out_min

def pwmToAngular(command):
    return map_range(command, 1000, 2000, 200, 3700)

class Controller(Backend):

    def __init__(self):
        self.input_ref = [0.0, 0.0, 0.0, 0.0]
        self.gyro = [0.0, 0.0, 0.0]
        self.controller = sitl_controller.Controller(0.15, 0.20, 0.003, 0.2, 0.1, 0.00001)


    def start(self):
        pass

    def stop(self):
        pass

    def update_sensor(self, sensor_type: str, data):
        if 'angular_velocity' in data:
            self.gyro = data['angular_velocity']
            print(self.gyro)

    def update_state(self, state: State):
        pass

    def input_reference(self):
        return self.input_ref

    def update(self, dt: float):
        state = sitl_controller.State()
        state.omega_x = self.gyro[0]
        state.omega_y = self.gyro[1]
        state.omega_z = self.gyro[2]
        command = self.controller.update(state, dt)
        self.input_ref = pwmToAngular(np.array([command.motor1_pwm, command.motor2_pwm, command.motor3_pwm, command.motor4_pwm]))
        print(self.input_ref)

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