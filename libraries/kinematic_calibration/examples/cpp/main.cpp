#include <cmath>
#include <iostream>
#include <kinematic_calibration/solver.hpp>

using namespace kinematic_calibration;

// 只测平面二连杆的末端位置。用几何公式产生外部读数，替换这一函数即可接入实测数据。
Sample measure(double q1, double q2) {
    const double u = q1 + .003, v = u + q2 - .004;
    Sample sample;
    sample.q = Eigen::Vector2d(q1, q2);
    sample.position = {.302 * std::cos(u) + .248 * std::cos(v), .302 * std::sin(u) + .248 * std::sin(v), 0};
    return sample;
}

int main() {
    const auto arm = Model::dh(Convention::StandardDH, {{{"shoulder"}, .30}, {{"elbow"}, .25}});
    std::vector<Sample> data;
    for (int i = 0; i < 32; ++i) data.push_back(measure(std::sin(.3 * i), 1.4 * std::cos(.7 * i)));
    auto fit = identify(arm, data, {"shoulder.zero", "elbow.zero", "shoulder.a", "elbow.a"});
    if (!fit.accepted) {
        std::cerr << fit.status << " rank " << fit.diagnostics.rank << '\n';
        return 1;
    }
    for (const auto& [name, value] : fit.corrections) std::cout << name << " " << value << " " << arm.parameter(name).unit << '\n';
    const auto test = measure(.21, -.48);
    const auto calibrated = arm.compile(fit.corrections);
    const auto error = (calibrated.fk(test.q).translation() - test.position).norm();
    std::cout << "held-out error " << error << " m\n";
    return error < 1e-8 ? 0 : 1;
}
