#include <mujoco/mujoco.h>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "ocs2_industrial_arm_controller/Plant.h"

namespace py = pybind11;
using namespace industrial_arm;

PYBIND11_MODULE(industrial_arm_native, m) {
    m.attr("PERIOD") = kPeriod;
    m.attr("SAMPLES") = kSamples;
    m.attr("MUJOCO") = mj_versionString();
    py::class_<Pose>(m, "Pose").def_readonly("p", &Pose::position).def_readonly("r", &Pose::rotation);
    py::class_<Dynamics>(m, "Dynamics").def_readonly("mass", &Dynamics::inertia).def_readonly("bias", &Dynamics::bias);
    py::class_<Model>(m, "Model")
        .def(py::init<const std::string&>())
        .def_property_readonly("names", &Model::names)
        .def_property_readonly("lower", &Model::lower)
        .def_property_readonly("upper", &Model::upper)
        .def_property_readonly("velocity", &Model::velocity)
        .def_property_readonly("speed", &Model::speed)
        .def("fk", [](const Model& model, const Joint& q) { return model.forward(q); })
        .def("jacobian",
             [](const Model& model, const Joint& q) {
                 Matrix j;
                 model.forward(q, &j);
                 return j;
             })
        .def("dynamics", &Model::dynamics);
    py::class_<Mpc>(m, "Mpc").def(py::init<const Model&>()).def("solve", &Mpc::solve).def("reset", &Mpc::reset);
    py::class_<Measurement>(m, "Measurement")
        .def_readonly("time", &Measurement::time)
        .def_readonly("q", &Measurement::q)
        .def_readonly("v", &Measurement::v)
        .def_readonly("tau", &Measurement::tau)
        .def_readonly("tcp", &Measurement::tcp)
        .def_readonly("contacts", &Measurement::contacts);
    py::class_<Step>(m, "Step")
        .def_readonly("state", &Step::state)
        .def_readonly("velocity", &Step::peakVelocity)
        .def_readonly("torque", &Step::peakTorque)
        .def_readonly("margin", &Step::margin)
        .def_readonly("contacts", &Step::contacts)
        .def_readonly("clipped", &Step::clipped);
    py::class_<Plant>(m, "Plant")
        .def(py::init<const std::string&, const Model&, const Joint&>())
        .def("read", &Plant::read)
        .def("probe", &Plant::probe)
        .def("dynamics", &Plant::dynamics)
        .def("step", &Plant::step, py::arg("rate"), py::arg("disturbance") = Joint::Zero().eval())
        .def("brake", &Plant::brake)
        .def_property_readonly("effort", &Plant::effort);
}
