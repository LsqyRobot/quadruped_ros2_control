#include "kinematic_calibration/model.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>
#include <utility>

namespace kinematic_calibration {
namespace {

Pose transform(const Vec3& p, const Rot& r) {
    Pose t = Pose::Identity();
    t.linear() = r;
    t.translation() = p;
    return t;
}

Pose along(const Vec3& axis, double distance, double angle) { return transform(distance * axis, Eigen::AngleAxisd(angle, axis).toRotationMatrix()); }

Screw slide(const Vec3& direction) { return {Vec3::Zero(), direction}; }

Screw pivot(const Vec3& axis, const Vec3& point) { return {axis, point.cross(axis)}; }

const char* const kXYZ[] = {"x", "y", "z"};
const char* const kRPY[] = {"roll", "pitch", "yaw"};

// 法兰系中的旋转向量增量 L=Exp(phi)。左雅可比满足 dL L^T = [J_l(phi) dphi]×。
Rot rotationIncrement(const Vec3& phi, Rot& left) {
    const double t = phi.norm();
    Rot k;
    k << 0, -phi.z(), phi.y(), phi.z(), 0, -phi.x(), -phi.y(), phi.x(), 0;
    const double b = t < 1e-4 ? 0.5 - t * t / 24.0 : (1 - std::cos(t)) / (t * t);
    const double c = t < 1e-4 ? 1.0 / 6 - t * t / 120.0 : (t - std::sin(t)) / (t * t * t);
    left = Rot::Identity() + b * k + c * k * k;
    if (t == 0) return Rot::Identity();
    return Eigen::AngleAxisd(t, phi / t).toRotationMatrix();
}

}  // namespace

Pose pose(const Vec3& xyz, const Vec3& rpy) {
    if (!xyz.allFinite() || !rpy.allFinite()) throw std::invalid_argument("non-finite pose");
    return transform(xyz, (Eigen::AngleAxisd(rpy.z(), Vec3::UnitZ()) * Eigen::AngleAxisd(rpy.y(), Vec3::UnitY()) * Eigen::AngleAxisd(rpy.x(), Vec3::UnitX())).toRotationMatrix());
}

void checkPose(const Pose& t) {
    if (!t.matrix().allFinite() || !(t.linear().transpose() * t.linear()).isIdentity(1e-8) || std::abs(t.linear().determinant() - 1) > 1e-8 ||
        !t.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), 1e-10))
        throw std::invalid_argument("expected an SE(3) transform");
}

Vec3 rotationLog(const Rot& rotation) {
    const Eigen::AngleAxisd aa(rotation);
    return aa.angle() * aa.axis();
}

Pose Screw::exp(double q) const {
    if (omega.isZero()) return transform(q * v, Rot::Identity());
    // 转动关节是零螺距单位旋量。(I - R)(omega × v) 保持轴线上各点不动。
    const Rot r = Eigen::AngleAxisd(q, omega).toRotationMatrix();
    return transform((Rot::Identity() - r) * omega.cross(v), r);
}

Model Model::dh(Convention convention, const std::vector<DhRow>& rows, const Tool& tool, const Pose& base, const Pose& flange) {
    if (convention != Convention::StandardDH && convention != Convention::CraigMDH) throw std::invalid_argument("expected DH or MDH");
    std::vector<Segment> chain;
    for (const auto& row : rows) chain.push_back({row});
    return Model(convention, std::move(chain), tool, base, flange);
}

Model::Model(Convention convention, std::vector<Segment> segments, const Tool& tool, const Pose& base, const Pose& flange)
    : convention_(convention), segments_(std::move(segments)), tool_(tool), base_(base), flange_(flange) {
    checkPose(base);
    checkPose(flange);
    checkPose(pose(tool.xyz, tool.rpy));
    std::set<std::string> names;
    for (const auto& segment : segments_) {
        const auto& row = segment.row;
        const auto& joint = row.joint;
        const auto& name = joint.name;
        if (name.empty() || !names.insert(name).second) throw std::invalid_argument("empty or duplicate joint: " + name);
        if (std::abs(joint.sign) != 1 || !(joint.lower < joint.upper) || !Eigen::Vector4d(row.a, row.alpha, row.d, row.theta).allFinite()) throw std::invalid_argument("invalid joint data: " + name);
        if (joint.kind != Kind::Fixed) {
            joints_.push_back(joint);
            if (joint.kind == Kind::Prismatic)
                parameters_.push_back({name + ".zero", "zero", "m", 0, 0.002, 0.05});
            else
                parameters_.push_back({name + ".zero", "zero", "rad", 0, 0.005, 0.2});
        }

        if (convention_ == Convention::UrdfPoe) {
            const auto p = segment.origin.translation();
            if (p.norm() > 1e-12) parameters_.push_back({name + ".origin_length", "length", "m", p.norm(), 0.005, 0.05});
            for (int i = 0; i < 3; ++i) parameters_.push_back({name + ".origin_" + kXYZ[i], "origin", "m", p[i], 0.005, 0.05});
        } else {
            // 保留零值尺寸供点名选择。自动长度分组只包含非零的几何尺寸。
            parameters_.push_back({name + ".a", std::abs(row.a) > 1e-12 ? "length" : "offset", "m", row.a, 0.005, 0.05});
            parameters_.push_back({name + ".d", std::abs(row.d) > 1e-12 && joint.kind != Kind::Prismatic ? "length" : "offset", "m", row.d, 0.005, 0.05});
            parameters_.push_back({name + ".alpha", "twist", "rad", row.alpha, 0.005, 0.2});
        }
    }
    if (joints_.empty()) throw std::invalid_argument("chain has no moving joint");
    for (int i = 0; i < 3; ++i) parameters_.push_back({std::string("tool.") + kXYZ[i], "tool-translation", "m", tool.xyz[i], 0.005, 0.5});
    for (int i = 0; i < 3; ++i) parameters_.push_back({std::string("tool.") + kRPY[i], "tool-rotation", "rad", tool.rpy[i], 0.005, 0.5});
    for (int i = 0; i < 3; ++i) parameters_.push_back({std::string("tool.r") + kXYZ[i], "tool-rotvec", "rad", 0, 0.005, 0.5});
}

const Parameter& Model::parameter(const std::string& name) const {
    const auto found = std::find_if(parameters_.begin(), parameters_.end(), [&](const Parameter& p) { return p.name == name; });
    if (found == parameters_.end()) throw std::invalid_argument("unknown parameter: " + name);
    return *found;
}

void Model::checkSample(const Vector& q) const {
    if (q.size() != static_cast<Eigen::Index>(joints_.size()) || !q.allFinite()) throw std::invalid_argument("bad sample joint vector");
    for (std::size_t i = 0; i < joints_.size(); ++i)
        if (q[i] < joints_[i].lower - 1e-10 || q[i] > joints_[i].upper + 1e-10) throw std::invalid_argument("sample outside joint limits: " + joints_[i].name);
}

Kinematics Model::compile(const Corrections& corrections) const {
    for (const auto& entry : corrections) {
        parameter(entry.first);
        if (!std::isfinite(entry.second)) throw std::invalid_argument("non-finite correction: " + entry.first);
    }
    auto delta = [&](const std::string& key) {
        const auto it = corrections.find(key);
        return it == corrections.end() ? 0.0 : it->second;
    };

    Kinematics k;
    k.convention_ = convention_;
    k.base_ = base_;
    Pose m = base_;                   // 已处理段在几何零位的末端变换
    Pose pending = Pose::Identity();  // 上一主动关节之后的固定段
    auto tangent = [&](const std::string& name, const Screw& axis, bool tool = false) { k.tangents_.emplace(name, Kinematics::Tangent{k.steps_.size(), axis, tool}); };

    for (const auto& segment : segments_) {
        const auto& row = segment.row;
        const auto& joint = row.joint;
        const std::string& name = joint.name;
        const double zero = delta(name + ".zero");
        const bool urdf = convention_ == Convention::UrdfPoe;
        const Vec3 axis = urdf ? segment.axis : Vec3::UnitZ();
        Pose before = Pose::Identity(), after = Pose::Identity();
        auto xFactor = [&](const Pose& parent) {
            tangent(name + ".a", slide(parent.linear().col(0)));
            tangent(name + ".alpha", pivot(parent.linear().col(0), parent.translation()));
            return along(Vec3::UnitX(), row.a + delta(name + ".a"), row.alpha + delta(name + ".alpha"));
        };
        if (urdf) {
            before = segment.origin;
            // origin 的 xyz 在父连杆中表达。方向固定的标量杆长和独立分量按需选用。
            const Vec3 xyz = before.translation();
            if (xyz.norm() > 1e-12) {
                tangent(name + ".origin_length", slide(m.linear() * xyz.normalized()));
                before.translation() += xyz.normalized() * delta(name + ".origin_length");
            }
            for (int i = 0; i < 3; ++i) {
                tangent(name + ".origin_" + kXYZ[i], slide(m.linear().col(i)));
                before.translation()[i] += delta(name + ".origin_" + kXYZ[i]);
            }
            k.origins_[name] = before * along(axis, joint.kind == Kind::Prismatic ? zero : 0, joint.kind == Kind::Revolute ? zero : 0);
        } else {
            if (convention_ == Convention::CraigMDH) before = xFactor(m);
            tangent(name + ".d", slide(m.linear() * before.linear().col(2)));
            before = before * along(Vec3::UnitZ(), row.d + delta(name + ".d"), row.theta);
        }
        m = m * before;
        if (joint.kind != Kind::Fixed) {
            const Vec3 w = m.linear() * axis;
            const Screw screw = joint.kind == Kind::Revolute ? pivot(w, m.translation()) : slide(w);
            tangent(name + ".zero", screw);
            k.steps_.push_back({joint.kind, joint.sign, zero, screw, pending * before, Pose::Identity(), Pose::Identity()});
            pending.setIdentity();
        } else {
            pending = pending * before;
        }
        if (convention_ == Convention::StandardDH) after = xFactor(m);
        m = m * after;
        if (joint.kind != Kind::Fixed) {
            k.steps_.back().after = after;
            k.steps_.back().homeInverse = m.inverse();
        } else {
            pending = pending * after;
        }
    }
    k.tail_ = pending * flange_;
    k.home_ = m * flange_;
    Tool tool = tool_;
    for (int i = 0; i < 3; ++i) {
        tool.xyz[i] += delta(std::string("tool.") + kXYZ[i]);
        tool.rpy[i] += delta(std::string("tool.") + kRPY[i]);
        tangent(std::string("tool.") + kXYZ[i], slide(k.home_.linear().col(i)), true);
    }
    k.tool_ = pose(tool.xyz, tool.rpy);
    const Vec3 tcp = k.home_ * tool.xyz;
    Rot left;
    const Rot increment = rotationIncrement({delta("tool.rx"), delta("tool.ry"), delta("tool.rz")}, left);
    k.tool_.linear() = increment * k.tool_.linear();
    for (int i = 0; i < 3; ++i) tangent(std::string("tool.r") + kXYZ[i], pivot(k.home_.linear() * left.col(i), tcp), true);
    Rot axes = k.home_.linear() * increment;
    for (int i = 2; i >= 0; --i) {
        tangent(std::string("tool.") + kRPY[i], pivot(axes.col(i), tcp), true);
        axes = axes * Eigen::AngleAxisd(tool.rpy[i], Vec3::Unit(i));
    }
    return k;
}

std::vector<Screw> Kinematics::screws() const {
    std::vector<Screw> result;
    for (const auto& step : steps_) result.push_back(step.axis);
    return result;
}

Pose Kinematics::evaluate(const Vector& q, Frame frame, std::vector<Pose>* prefixes) const {
    if (q.size() != static_cast<Eigen::Index>(steps_.size()) || !q.allFinite()) throw std::invalid_argument("bad joint vector");
    const bool poe = convention_ == Convention::UrdfPoe;
    Pose product = poe ? Pose::Identity() : base_;
    if (prefixes) prefixes->push_back(Pose::Identity());
    for (std::size_t i = 0; i < steps_.size(); ++i) {
        const auto& s = steps_[i];
        const double u = s.sign * q[i] + s.zero;
        if (poe) {
            product = product * s.axis.exp(u);
        } else {
            const Pose motion = along(Vec3::UnitZ(), s.kind == Kind::Prismatic ? u : 0, s.kind == Kind::Revolute ? u : 0);
            product = product * s.before * motion * s.after;
        }
        if (prefixes) prefixes->push_back(poe ? product : product * s.homeInverse);
    }
    const Pose flange = product * (poe ? home_ : tail_);
    return frame == Frame::Tcp ? flange * tool_ : flange;
}

Pose Kinematics::fk(const Vector& q, Frame frame) const { return evaluate(q, frame, nullptr); }

Pose Kinematics::linearize(const Vector& q, Frame frame, const std::vector<std::string>& names, Matrix& j) const {
    std::vector<Pose> prefixes;
    prefixes.reserve(steps_.size() + 1);
    const Pose prediction = evaluate(q, frame, &prefixes);
    j.resize(6, names.size());
    for (std::size_t col = 0; col < names.size(); ++col) {
        const auto it = tangents_.find(names[col]);
        if (it == tangents_.end()) throw std::invalid_argument("unknown parameter: " + names[col]);
        const auto& t = it->second;
        if (frame == Frame::Flange && t.tool) {
            j.col(col).setZero();
            continue;
        }
        // Ad(G_prefix) 把几何零位参数旋量搬到当前构型。点速度 v + omega × p。
        const Pose& g = prefixes[t.prefix];
        const Vec3 w = g.linear() * t.axis.omega;
        j.col(col).head<3>() = g.linear() * t.axis.v + w.cross(prediction.translation() - g.translation());
        // 工具 RPY 围绕 TCP 自身旋转，对 TCP 点位的导数精确为零。
        if (t.tool && !t.axis.omega.isZero()) j.col(col).head<3>().setZero();
        j.col(col).tail<3>() = w;
    }
    return prediction;
}

Matrix Kinematics::jacobian(const Vector& q, const std::vector<std::string>& names, Frame frame) const {
    Matrix j;
    linearize(q, frame, names, j);
    return j;
}

}  // namespace kinematic_calibration
