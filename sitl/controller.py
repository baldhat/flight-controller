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

sys.path.append("/home/baldhat/dev/drone/controller/sitl/cmake-build-isaac")
import sitl_controller

def toAngular(command):
    return command

class Controller(Backend):

    def __init__(self):
        self.input_ref = [0.0, 0.0, 0.0, 0.0]
        self.controller = sitl_controller.Controller()
        pass


    def start(self):
        pass

    def stop(self):
        pass

    def update_sensor(self, sensor_type: str, data):
        pass

    def update_state(self, state: State):
        pass

    def input_reference(self):
        return self.input_ref

    def update(self, dt: float):
        state = sitl_controller.State()
        state.x = 0
        state.y = 0
        state.z = 0
        command = self.controller.update(state, 0.1)
        self.input_ref = toAngular(np.array([command.motor1, command.motor2, command.motor3, command.motor4]))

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