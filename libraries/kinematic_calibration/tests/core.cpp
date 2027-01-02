#include <cmath>
#include <iostream>
#include <stdexcept>

#include "kinematic_calibration/solver.hpp"

using namespace kinematic_calibration;

namespace {

void expect(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

template <class Function>
void mustReject(Function f) {
    try {
        f();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("invalid input was accepted");
}

constexpr auto kArm = R"(
<robot name="test">
<link name="b"/><link name="a"/><link name="c"/><link name="d"/><link name="end"/><link name="finger"/>
<joint name="spin" type="continuous"><parent link="b"/><child link="a"/>
  <origin xyz=".2 .3 .4" rpy="-.3 .4 .8"/><axis xyz="0 2 -1"/></joint>
<joint name="adapter" type="fixed"><parent link="a"/><child link="c"/><origin xyz=".2 .1 -.1" rpy=".1 -.2 .6"/></joint>
<joint name="rail" type="prismatic"><parent link="c"/><child link="d"/>
  <origin xyz=".23 -.12 .1" rpy=".1 .2 .4"/><axis xyz="1 -2 2"/><limit lower="-.2" upper=".2"/></joint>
<joint name="tip" type="fixed"><parent link="d"/><child link="end"/><origin xyz="0 0 .12" rpy=".5 -.1 .2"/></joint>
<joint name="branch" type="revolute"><parent link="a"/><child link="finger"/><mimic joint="spin"/></joint>
</robot>)";

const Tool kTool{{0.03, 0.01, 0.1}, {-0.1, 0.2, 0.3}};

void compareDerivatives(const Model& model, const Vector& q) {
    Corrections values;
    std::vector<std::string> names;
    for (const auto& p : model.parameters()) {
        names.push_back(p.name);
        values[p.name] = 0.004 * std::sin(names.size());
    }
    const auto k = model.compile(values);
    constexpr double h = 2e-6;
    double worst = 0;
    for (const auto frame : {Frame::Flange, Frame::Tcp}) {
        const Matrix j = k.jacobian(q, names, frame);
        for (std::size_t i = 0; i < names.size(); ++i) {
            auto plus = values, minus = values;
            plus[names[i]] += h;
            minus[names[i]] -= h;
            const Pose a = model.compile(plus).fk(q, frame);
            const Pose b = model.compile(minus).fk(q, frame);
            Eigen::Matrix<double, 6, 1> fd;
            fd << a.translation() - b.translation(), rotationLog(a.linear() * b.linear().transpose());
            const double error = (j.col(i) - fd / (2 * h)).norm();
            expect(error < 2e-8, "wrong Jacobian column " + names[i] + " error " + std::to_string(error));
            worst = std::max(worst, error);
        }
    }
    std::cout << "Jacobian " << names.size() << " columns x 2 frames, max error " << worst << '\n';
}

void testModels() {
    const auto arm = Model::urdf(kArm, "b", "end", kTool);
    Vector q(2);
    q << 0.74, 0.08;
    const auto k = arm.compile();
    const auto s = k.screws();
    expect(s.size() == 2 && s[1].omega.isZero(), "wrong moving chain");
    Pose expected = pose({.2, .3, .4}, {-.3, .4, .8});
    expected.rotate(Eigen::AngleAxisd(q[0], Vec3(0, 2, -1).normalized()));
    expected = expected * pose({.2, .1, -.1}, {.1, -.2, .6}) * pose({.23, -.12, .1}, {.1, .2, .4});
    expected.translate(Vec3(1, -2, 2).normalized() * q[1]);
    expected = expected * pose({0, 0, .12}, {.5, -.1, .2});
    expect(expected.isApprox(k.fk(q, Frame::Flange), 1e-12), "POE disagrees with direct URDF product");
    compareDerivatives(arm, q);
    const std::vector<DhRow> rows = {{{"base", Kind::Fixed}, .01, -.3, .01, .1},
                                     {{"spin", Kind::Revolute, -1}, .1, -.2, .2, .31},
                                     {{"adapter", Kind::Fixed}, .2, .1, .3, .12},
                                     {{"rail", Kind::Prismatic, -1}, .3, .25, .1, -.12},
                                     {{"end", Kind::Fixed}, .2, .55, .01, .03}};
    for (const auto convention : {Convention::StandardDH, Convention::CraigMDH}) {
        const Pose base = pose({.1, .1, .21}, {.2, -.3, .1}), tip = pose({.13, .2, .02}, {-.1, .1, .3});
        const auto dh = Model::dh(convention, rows, kTool, base, tip);
        Pose truth = base;
        for (const auto& row : rows) {
            const auto z = pose({0, 0, row.d - (row.joint.kind == Kind::Prismatic ? q[1] : 0)}, {0, 0, row.theta - (row.joint.kind == Kind::Revolute ? q[0] : 0)});
            const auto x = pose({row.a, 0, 0}, {row.alpha, 0, 0});
            truth = truth * (convention == Convention::StandardDH ? z * x : x * z);
        }
        expect((truth * tip).isApprox(dh.compile().fk(q, Frame::Flange), 1e-12), "DH order, fixed factors or sign");
        compareDerivatives(dh, q);
    }
    mustReject([&] { Model::urdf(kArm, "b", "finger"); });
    mustReject([&] { Model::urdf(kArm, "a", "b"); });
    mustReject([&] { Model::urdf(kArm, "missing", "end"); });
    mustReject([&] { arm.checkSample(Vector::Ones(2)); });
    mustReject([&] { k.fk(Vector::Zero(7)); });
    mustReject([&] { arm.compile({{"typo", 1}}); });
    mustReject([&] { arm.compile({{"spin.zero", NAN}}); });
}

void testIdentification() {
    const auto model = Model::urdf(kArm, "b", "end", kTool);
    const Corrections truth = {{"spin.zero", -.004}, {"rail.zero", .003}, {"adapter.origin_length", .0017}, {"tool.x", .008}, {"tool.y", .001}, {"tool.z", -.002}, {"tool.roll", .03},
                               {"tool.pitch", -.02}, {"tool.yaw", .006}};
    const auto k = model.compile(truth);
    std::vector<std::string> names;
    for (const auto& entry : truth) names.push_back(entry.first);
    std::vector<Sample> samples;
    for (int i = 0; i < 32; ++i) {
        Vector q(2);
        q << std::sin(.6 * i), .15 * std::cos(1.1 * i);
        const Frame frame = i % 2 ? Frame::Tcp : Frame::Flange;
        const auto t = k.fk(q, frame);
        samples.push_back({q, t.translation(), t.linear(), frame});
    }
    const auto result = identify(model, samples, names);
    expect(result.accepted && result.diagnostics.rank == 9, "mixed-frame identification failed: " + result.status);
    for (const auto& entry : truth) expect(std::abs(result.corrections.at(entry.first) - entry.second) < 1e-8, "failed to recover " + entry.first);
    auto mixed = samples;
    for (auto& sample : mixed) sample.rotation.reset();
    const auto rotation = identify(model, mixed, {"tool.roll"});
    expect(!rotation.accepted && rotation.status == "rank_deficient" && rotation.corrections.empty(), "position cannot recover tool rotation");
    std::vector<Sample> tipOnly;
    for (const auto& s : samples)
        if (s.frame == Frame::Tcp) tipOnly.push_back(s);
    const auto gauge = identify(model, tipOnly, names);
    // 末端滑轨不改变朝向。滑轨零偏、滑轨前固定接头的长度都能被工具平移吸收。
    expect(!gauge.accepted && gauge.diagnostics.rank == 7 && gauge.diagnostics.standardErrors.size() == 0, "rail and adapter translation gauges");
    const auto railOnly = identify(model, tipOnly, {"rail.zero", "tool.x", "tool.y", "tool.z"});
    expect(!railOnly.accepted && railOnly.diagnostics.rank == 3, "rail and tool translation gauge");
    expect(!identify(model, {samples.front()}, names).accepted, "few rows, wide Jacobian");
    Options options;
    options.maxIterations = 1;
    expect(identify(model, samples, names, options).status == "iteration_limit", "iteration bound");
    mustReject([&] { identify(model, samples, {"spin.zero", "spin.zero"}); });
    mustReject([&] { identify(model, samples, {"wrong"}); });
    options.sigmaPosition = 0;
    mustReject([&] { identify(model, samples, names, options); });
    samples.back().weight = 0;
    mustReject([&] { identify(model, samples, names); });
    for (auto& sample : tipOnly) {
        const auto t = model.compile({{"tool.z", 0.65}}).fk(sample.q);
        sample.position = t.translation();
        sample.rotation.reset();
    }
    expect(identify(model, tipOnly, {"tool.z"}).status == "bound_reached", "cannot accept a clipped tool");
    std::cout << "mixed revolute/prismatic identification and observability passed\n";
}

void testPivot() {
    const Vec3 t(.03, -.01, .12), c(.1, -.4, .2);
    std::vector<Pose> poses;
    for (const auto& angles : std::vector<Vec3>{{0, 0, .2}, {.3, -.8, 0}, {-.4, .1, -.5}, {.7, -.9, .6}}) {
        Pose flange = pose(Vec3::Zero(), angles);
        flange.translation() = c - flange.linear() * t;
        poses.push_back(flange);
    }
    auto fit = calibratePivot(poses);
    expect(fit.rms < 1e-12 && (t - fit.translation).norm() < 1e-12 && (c - fit.center).norm() < 1e-12, "pivot");
    mustReject([&] { calibratePivot(std::vector<Pose>(4, poses[0])); });
    const auto tool = toolFromPoints(t, t + Vec3::UnitY(), t + Vec3(0, .2, 1));
    expect(tool.linear().col(2).isApprox(Vec3::UnitX()), "tool axes");
    mustReject([&] { toolFromPoints(t, t + Vec3::UnitX(), t - Vec3::UnitX()); });
    std::cout << "four-point pivot and reference axes passed\n";
}

}  // namespace

int main() {
    try {
        testModels();
        testIdentification();
        testPivot();
        std::cout << "PASS\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
