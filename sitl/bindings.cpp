
#include <pybind11/pybind11.h>

#include "../src/Controller.hpp"
#include "../src/Input.hpp"

namespace py = pybind11;

PYBIND11_MODULE(sitl_controller, m)

{
    py::class_<State>(m, "State")
        .def(py::init<>())
        .def_readwrite("omega_x", &State::omega_x)
        .def_readwrite("omega_y", &State::omega_y)
        .def_readwrite("omega_z", &State::omega_z);

    py::class_<Command>(m, "Command")
        .def_readonly("motor1_pwm", &Command::motor1_pwm)
        .def_readonly("motor2_pwm", &Command::motor2_pwm)
        .def_readonly("motor3_pwm", &Command::motor3_pwm)
        .def_readonly("motor4_pwm", &Command::motor4_pwm);

    py::class_<Input>(m, "Input")
        .def(py::init<float, float, float, float>())
        .def_readonly("yaw", &Input::yaw)
        .def_readonly("throttle", &Input::throttle)
        .def_readonly("pitch", &Input::pitch)
        .def_readonly("roll", &Input::roll);

    py::class_<Controller>(m, "Controller")
        .def(py::init<float, float, float, float, float, float>())
        .def("reset", &Controller::reset)
        .def("update", &Controller::update);
}