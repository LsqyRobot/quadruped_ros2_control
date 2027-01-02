#pragma once

#include <Eigen/Geometry>
#include <limits>
#include <map>
#include <string>
#include <vector>

namespace kinematic_calibration {

using Pose = Eigen::Isometry3d;
using Vector = Eigen::VectorXd;
using Matrix = Eigen::MatrixXd;
using Vec3 = Eigen::Vector3d;
using Rot = Eigen::Matrix3d;
using Corrections = std::map<std::string, double>;

enum class Kind {
    Fixed,
    Revolute,
    Prismatic
};
enum class Convention {
    StandardDH,
    CraigMDH,
    UrdfPoe
};
enum class Frame {
    Flange,
    Tcp
};

struct Joint {
    std::string name;
    Kind kind = Kind::Revolute;
    double sign = 1;  // q_model = sign * q_encoder + zero
    double lower = -std::numeric_limits<double>::infinity();
    double upper = std::numeric_limits<double>::infinity();
};

struct DhRow {
    Joint joint;
    double a = 0, alpha = 0, d = 0, theta = 0;
};

struct Tool {
    Vec3 xyz = Vec3::Zero();
    Vec3 rpy = Vec3::Zero();  // Rz(yaw) Ry(pitch) Rx(roll)
};

struct Parameter {
    std::string name, group, unit;
    double nominal, scale, bound;  // SI, 对称增量边界
};

struct Screw {
    Vec3 omega, v;  // 空间旋量，转轴过 p 时 v = -omega × p
    Pose exp(double q) const;
};

Pose pose(const Vec3& xyz, const Vec3& rpy);
Vec3 rotationLog(const Rot& rotation);
void checkPose(const Pose& transform);

// 同一轮迭代的所有样本共用静态几何与各参数在几何零位的旋量。
class Kinematics {
   public:
    Pose fk(const Vector& q, Frame frame = Frame::Tcp) const;

    // 上三行是 dp，下面是空间角速度 dR R^T 的向量。列序由调用者指定。
    Matrix jacobian(const Vector& q, const std::vector<std::string>& names, Frame frame = Frame::Tcp) const;
    Pose linearize(const Vector& q, Frame frame, const std::vector<std::string>& names, Matrix& jacobian) const;

    const Pose& home() const { return home_; }  // 几何零位 M，不含编码器零偏和工具
    const Pose& tool() const { return tool_; }
    std::vector<Screw> screws() const;
    const std::map<std::string, Pose>& origins() const { return origins_; }  // URDF 已合并零偏

   private:
    friend class Model;
    Kinematics() = default;

    struct Step {
        Kind kind;
        double sign, zero;
        Screw axis;
        Pose before, after, homeInverse;  // 直接 DH 乘积用
    };
    struct Tangent {
        std::size_t prefix;
        Screw axis;
        bool tool;
    };

    Pose evaluate(const Vector& q, Frame frame, std::vector<Pose>* prefixes) const;
    std::vector<Step> steps_;
    std::map<std::string, Tangent> tangents_;
    std::map<std::string, Pose> origins_;
    Convention convention_;
    Pose base_, tail_, home_, tool_;
};

class Model {
   public:
    static Model dh(Convention convention, const std::vector<DhRow>& rows, const Tool& tool = {}, const Pose& base = Pose::Identity(), const Pose& flange = Pose::Identity());
    static Model urdf(const std::string& xml, const std::string& base, const std::string& tip, const Tool& tool = {});

    Convention convention() const { return convention_; }
    const std::vector<Joint>& joints() const { return joints_; }
    const std::vector<Parameter>& parameters() const { return parameters_; }
    const Parameter& parameter(const std::string& name) const;
    Kinematics compile(const Corrections& corrections = {}) const;
    void checkSample(const Vector& q) const;

   private:
    struct Segment {
        DhRow row;
        Pose origin = Pose::Identity();
        Vec3 axis = Vec3::UnitX();
    };
    Model(Convention convention, std::vector<Segment> segments, const Tool& tool, const Pose& base, const Pose& flange);

    Convention convention_;
    std::vector<Segment> segments_;
    Tool tool_;
    Pose base_, flange_;
    std::vector<Joint> joints_;
    std::vector<Parameter> parameters_;
};

}  // namespace kinematic_calibration
