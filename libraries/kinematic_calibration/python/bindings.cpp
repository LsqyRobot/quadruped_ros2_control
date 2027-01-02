#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "kinematic_calibration/solver.hpp"

namespace py = pybind11;
using namespace pybind11::literals;
using namespace kinematic_calibration;
using Mat4 = Eigen::Matrix4d;

namespace {

Pose asPose(const Mat4& t) {
    Pose p;
    p.matrix() = t;
    checkPose(p);
    return p;
}

}  // namespace

PYBIND11_MODULE(_kinematic_calibration, m) {
    py::enum_<Kind>(m, "Kind").value("FIXED", Kind::Fixed).value("REVOLUTE", Kind::Revolute).value("PRISMATIC", Kind::Prismatic);
    py::enum_<Frame>(m, "Frame").value("FLANGE", Frame::Flange).value("TCP", Frame::Tcp);
    py::enum_<Convention>(m, "Convention").value("DH", Convention::StandardDH).value("MDH", Convention::CraigMDH).value("POE", Convention::UrdfPoe);
    py::class_<Joint>(m, "Joint")
        .def(py::init([](std::string name, Kind kind, double sign, double lower, double upper) {
                 return Joint{std::move(name), kind, sign, lower, upper};
             }),
             "name"_a, "kind"_a = Kind::Revolute, "sign"_a = 1., "lower"_a = Joint{}.lower, "upper"_a = Joint{}.upper)
        .def_readonly("name", &Joint::name)
        .def_readonly("kind", &Joint::kind)
        .def_readonly("sign", &Joint::sign)
        .def_readonly("lower", &Joint::lower)
        .def_readonly("upper", &Joint::upper);
    py::class_<DhRow>(m, "DhRow")
        .def(py::init([](const Joint& joint, double a, double alpha, double d, double theta) {
                 return DhRow{joint, a, alpha, d, theta};
             }),
             "joint"_a, "a"_a, "alpha"_a, "d"_a, "theta"_a)
        .def_readonly("joint", &DhRow::joint)
        .def_readonly("a", &DhRow::a)
        .def_readonly("alpha", &DhRow::alpha)
        .def_readonly("d", &DhRow::d)
        .def_readonly("theta", &DhRow::theta);
    py::class_<Tool>(m, "Tool")
        .def(py::init([](const Vec3& xyz, const Vec3& rpy) {
                 return Tool{xyz, rpy};
             }),
             "xyz"_a = Vec3::Zero().eval(), "rpy"_a = Vec3::Zero().eval())
        .def_readonly("xyz", &Tool::xyz)
        .def_readonly("rpy", &Tool::rpy);
    py::class_<Parameter>(m, "Parameter")
        .def_readonly("name", &Parameter::name)
        .def_readonly("group", &Parameter::group)
        .def_readonly("unit", &Parameter::unit)
        .def_readonly("nominal", &Parameter::nominal)
        .def_readonly("scale", &Parameter::scale)
        .def_readonly("bound", &Parameter::bound);
    py::class_<Model>(m, "Model")
        .def_static("urdf", &Model::urdf, "xml"_a, "base"_a, "tip"_a, "tool"_a = Tool{})
        .def_static(
            "dh",
            [](Convention convention, const std::vector<DhRow>& rows, const Tool& tool, const Mat4& base, const Mat4& flange) {
                return Model::dh(convention, rows, tool, asPose(base), asPose(flange));
            },
            "convention"_a, "rows"_a, "tool"_a = Tool{}, "base"_a = Mat4::Identity().eval(), "flange"_a = Mat4::Identity().eval())
        .def_property_readonly("convention", &Model::convention)
        .def_property_readonly("joints", &Model::joints)
        .def_property_readonly("parameters", &Model::parameters)
        .def("parameter", &Model::parameter, py::return_value_policy::copy)
        .def("check_sample", &Model::checkSample)
        .def("compile", &Model::compile, "corrections"_a = Corrections{});
    py::class_<Kinematics>(m, "Kinematics")
        .def(
            "fk", [](const Kinematics& k, const Vector& q, Frame frame) -> Mat4 { return k.fk(q, frame).matrix(); }, "q"_a, "frame"_a = Frame::Tcp)
        .def("jacobian", &Kinematics::jacobian, "q"_a, "names"_a, "frame"_a = Frame::Tcp)
        .def_property_readonly("home", [](const Kinematics& k) { return k.home().matrix(); })
        .def_property_readonly("tool", [](const Kinematics& k) { return k.tool().matrix(); })
        .def_property_readonly("origins",
                               [](const Kinematics& k) {
                                   std::map<std::string, Mat4> result;
                                   for (const auto& entry : k.origins()) result[entry.first] = entry.second.matrix();
                                   return result;
                               })
        .def_property_readonly("screws", [](const Kinematics& k) {
            const auto axes = k.screws();
            Matrix s(6, axes.size());
            for (std::size_t i = 0; i < axes.size(); ++i) s.col(i) << axes[i].omega, axes[i].v;
            return s;
        });
    py::class_<Sample>(m, "Sample")
        .def(py::init([](const Vector& q, const Vec3& p, const std::optional<Rot>& r, Frame frame, double weight) {
                 return Sample{q, p, r, frame, weight};
             }),
             "q"_a, "position"_a, "rotation"_a = py::none(), "frame"_a = Frame::Tcp, "weight"_a = 1.)
        .def_readonly("q", &Sample::q)
        .def_readonly("position", &Sample::position)
        .def_readonly("rotation", &Sample::rotation)
        .def_readonly("frame", &Sample::frame)
        .def_readonly("weight", &Sample::weight);
    py::class_<Options>(m, "Options")
        .def(py::init<>())
        .def_readwrite("sigma_position", &Options::sigmaPosition)
        .def_readwrite("sigma_rotation", &Options::sigmaRotation)
        .def_readwrite("huber", &Options::huber)
        .def_readwrite("rank_tolerance", &Options::rankTolerance)
        .def_readwrite("max_condition", &Options::maxCondition)
        .def_readwrite("max_iterations", &Options::maxIterations);
    py::class_<Diagnostics>(m, "Diagnostics")
        .def_readonly("rank", &Diagnostics::rank)
        .def_readonly("singular_values", &Diagnostics::singularValues)
        .def_readonly("condition", &Diagnostics::condition)
        .def_readonly("weakest", &Diagnostics::weakest)
        .def_readonly("nullspace", &Diagnostics::nullspace)
        .def_readonly("standard_errors", &Diagnostics::standardErrors)
        .def_readonly("downweighted", &Diagnostics::downweighted);
    py::class_<Result>(m, "Result")
        .def_readonly("accepted", &Result::accepted)
        .def_readonly("status", &Result::status)
        .def_readonly("iterations", &Result::iterations)
        .def_readonly("initial_cost", &Result::initialCost)
        .def_readonly("final_cost", &Result::finalCost)
        .def_readonly("step_infinity", &Result::stepInfinity)
        .def_readonly("predicted_decrease", &Result::predictedDecrease)
        .def_readonly("diagnostics", &Result::diagnostics)
        .def_readonly("corrections", &Result::corrections);
    py::class_<PivotResult>(m, "PivotResult")
        .def_readonly("translation", &PivotResult::translation)
        .def_readonly("center", &PivotResult::center)
        .def_readonly("rms", &PivotResult::rms)
        .def_readonly("diagnostics", &PivotResult::diagnostics);
    m.def("identify", &identify, "model"_a, "samples"_a, "names"_a, "options"_a = Options{}, py::call_guard<py::gil_scoped_release>());
    m.def(
        "calibrate_pivot",
        [](const std::vector<Mat4>& transforms, const Options& options) {
            std::vector<Pose> poses;
            for (const auto& t : transforms) poses.push_back(asPose(t));
            return calibratePivot(poses, options);
        },
        "flanges"_a, "options"_a = Options{});
    m.def("tool_from_points", [](const Vec3& p, const Vec3& x, const Vec3& xy) -> Mat4 { return toolFromPoints(p, x, xy).matrix(); });
}
