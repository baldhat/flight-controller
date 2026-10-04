
#include <pybind11/pybind11.h>

#include "../src/Controller.hpp"

namespace py = pybind11;

PYBIND11_MODULE(sitl_controller, m)
{
    py::class_<State>(m, "State")
        .def(py::init<>())
        .def_readwrite("x", &State::x)
        .def_readwrite("y", &State::y)
        .def_readwrite("z", &State::z);

    py::class_<Command>(m, "Command")
        .def_readonly("motor1", &Command::motor1)
        .def_readonly("motor2", &Command::motor2)
        .def_readonly("motor3", &Command::motor3)
        .def_readonly("motor4", &Command::motor4);

    py::class_<Controller>(m, "Controller")
        .def(py::init<>())
        .def("reset", &Controller::reset)
        .def("update", &Controller::update);
}