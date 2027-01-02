#pragma once

#include <optional>

#include "kinematic_calibration/model.hpp"

namespace kinematic_calibration {

struct Sample {
    Vector q;
    Vec3 position = Vec3::Constant(std::numeric_limits<double>::quiet_NaN());
    std::optional<Rot> rotation;  // 空表示仅有位置
    Frame frame = Frame::Tcp;
    double weight = 1;
};

struct Options {
    double sigmaPosition = 0.00010;  // m，每坐标分量
    double sigmaRotation = 0.00030;  // rad
    double huber = 3.5;              // 白化后整条测量的范数，0 表示普通最小二乘
    double rankTolerance = 1e-7;     // 相对于最大奇异值
    double maxCondition = 1e6;
    int maxIterations = 60;
};

struct Diagnostics {
    int rank = 0;
    Vector singularValues;
    double condition = std::numeric_limits<double>::infinity();
    Vector weakest;         // 尺度化参数空间中最弱的右奇异向量
    Matrix nullspace;       // 每列是一个不可辨识方向，行序与待估参数相同
    Vector standardErrors;  // SI 局部线性近似，欠秩或自由度不足时为空
    int downweighted = 0;
};

struct Result {
    bool accepted = false;
    std::string status;
    int iterations = 0;
    double initialCost = 0, finalCost = 0;
    std::optional<double> stepInfinity, predictedDecrease;  // 无阻尼、按尺度归一化的 Gauss-Newton 诊断
    Diagnostics diagnostics;
    Corrections corrections;  // 只在满秩、收敛且无边界冲突时可用
};

// 参数选择由调用者负责。未选参数保留名义值。只传训练集。
Result identify(const Model& model, const std::vector<Sample>& samples, const std::vector<std::string>& names, const Options& options = {});

struct PivotResult {
    Vec3 translation;  // 法兰系的工具尖端
    Vec3 center;       // 基座系的公共触点
    double rms;
    Diagnostics diagnostics;
};

// 多姿态触碰同一未知固定点，求 R_i t + p_i = c。
PivotResult calibratePivot(const std::vector<Pose>& flanges, const Options& options = {});

// 三个点都在法兰系。提供 TCP、正 X 方向一点、XY 平面正 Y 半侧一点。
Pose toolFromPoints(const Vec3& tcp, const Vec3& xPoint, const Vec3& xyPoint);

}  // namespace kinematic_calibration
