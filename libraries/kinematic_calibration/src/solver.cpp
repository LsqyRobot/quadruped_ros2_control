#include "kinematic_calibration/solver.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace kinematic_calibration {
namespace {

using Svd = Eigen::JacobiSVD<Matrix>;

void checkOptions(const Options& o) {
    for (double x : {o.sigmaPosition, o.sigmaRotation, o.huber, o.rankTolerance, o.maxCondition})
        if (!std::isfinite(x)) throw std::invalid_argument("non-finite solver option");
    if (o.sigmaPosition <= 0 || o.sigmaRotation <= 0 || o.huber < 0 || o.rankTolerance <= 0 || o.rankTolerance >= 1 || o.maxCondition < 1 || o.maxIterations < 1)
        throw std::invalid_argument("invalid solver options");
}

// d Log(Exp(dw) Exp(r)) / d(dw)，小角度时避免相近数相减。
Rot leftJacobianInverse(const Vec3& r) {
    Rot skew;
    skew << 0, -r.z(), r.y(), r.z(), 0, -r.x(), -r.y(), r.x(), 0;
    const double t = r.norm();
    const double a = t < 1e-4 ? 1.0 / 12 + t * t / 720 : (1 - 0.5 * t / std::tan(0.5 * t)) / (t * t);
    return Rot::Identity() - 0.5 * skew + a * skew * skew;
}

struct System {
    Matrix j;
    Vector r;
    double cost = 0;
    int downweighted = 0;

    System(int rows, int cols) : j(rows, cols), r(rows) {}

    // 对整条白化残差用一个 Huber 权重，试步比较未线性化的真实损失。
    void weight(int start, int count, double huber, double confidence) {
        auto block = r.segment(start, count);
        const double norm = block.norm();
        const bool outlier = huber > 0 && norm > huber;
        if (outlier) ++downweighted;
        cost += confidence * (outlier ? huber * (norm - 0.5 * huber) : 0.5 * norm * norm);
        const double factor = std::sqrt(confidence * (outlier ? huber / norm : 1));
        block *= factor;
        j.middleRows(start, count) *= factor;
    }
};

Diagnostics diagnose(const System& sys, const Svd& svd, const Vector& scale, const Options& options) {
    Diagnostics d;
    d.singularValues = svd.singularValues();
    d.downweighted = sys.downweighted;
    // 当所有候选列都理论为零时，单用相对阈值会把舍入误差误判为满秩。
    const double noiseFloor = std::sqrt(std::numeric_limits<double>::epsilon());
    const double cutoff = std::max(noiseFloor, options.rankTolerance * d.singularValues[0]);
    d.rank = static_cast<int>((d.singularValues.array() > cutoff).count());
    d.weakest = svd.matrixV().col(sys.j.cols() - 1);
    d.nullspace = svd.matrixV().rightCols(sys.j.cols() - d.rank);
    if (d.rank == sys.j.cols()) {
        d.condition = d.singularValues[0] / d.singularValues.tail(1)[0];
        const auto dof = sys.j.rows() - sys.j.cols();
        if (dof > 0) {
            // diag(S V Sigma^-2 V^T S)，Huber 情形只作末次加权局部近似。
            const Matrix factors = scale.asDiagonal() * svd.matrixV() * d.singularValues.cwiseInverse().asDiagonal();
            d.standardErrors = factors.rowwise().norm() * (sys.r.norm() / std::sqrt(static_cast<double>(dof)));
        }
    }
    return d;
}

std::string issue(const Diagnostics& d, const Options& o) {
    if (d.rank < d.weakest.size()) return "rank_deficient";
    if (d.condition > o.maxCondition) return "ill_conditioned";
    return {};
}

Svd decompose(const System& sys) {
    if (!sys.j.allFinite() || !sys.r.allFinite() || !std::isfinite(sys.cost)) throw std::invalid_argument("non-finite weighted residual or derivative");
    return Svd(sys.j, Eigen::ComputeThinU | Eigen::ComputeFullV);
}

struct Problem {
    const Model& model;
    const std::vector<Sample>& samples;
    const std::vector<std::string>& names;
    const Options& options;
    int rows = 0;
    Vector scale, lower, upper;

    Problem(const Model& model, const std::vector<Sample>& samples, const std::vector<std::string>& names, const Options& options)
        : model(model), samples(samples), names(names), options(options), scale(names.size()), lower(names.size()), upper(names.size()) {
        checkOptions(options);
        if (samples.empty() || names.empty()) throw std::invalid_argument("empty dataset or parameter list");
        std::set<std::string> unique;
        for (std::size_t i = 0; i < names.size(); ++i) {
            const auto& p = model.parameter(names[i]);
            if (!unique.insert(p.name).second) throw std::invalid_argument("duplicate parameter: " + p.name);
            scale[i] = p.scale;
            upper[i] = p.bound / p.scale;
            lower[i] = -upper[i];
            if (model.convention() == Convention::UrdfPoe && p.group == "length") lower[i] = -std::min(p.nominal, p.bound) / p.scale;
        }
        for (const Sample& sample : samples) {
            model.checkSample(sample.q);
            if (!sample.position.allFinite() || !std::isfinite(sample.weight) || sample.weight <= 0) throw std::invalid_argument("invalid position or sample weight");
            if (sample.rotation) {
                Pose t = Pose::Identity();
                t.linear() = *sample.rotation;
                checkPose(t);
            }
            rows += sample.rotation ? 6 : 3;
        }
    }

    Corrections corrections(const Vector& x) const {
        Corrections result;
        for (std::size_t i = 0; i < names.size(); ++i) result[names[i]] = x[i] * scale[i];
        return result;
    }

    System evaluate(const Vector& x) const {
        const auto k = model.compile(corrections(x));
        System sys(rows, names.size());
        Matrix jac;
        int row = 0;
        for (const auto& sample : samples) {
            const Pose prediction = k.linearize(sample.q, sample.frame, names, jac);
            sys.r.segment<3>(row) = (prediction.translation() - sample.position) / options.sigmaPosition;
            sys.j.middleRows<3>(row) = jac.topRows<3>() / options.sigmaPosition;
            const int count = sample.rotation ? 6 : 3;
            if (sample.rotation) {
                // 用空间坐标表达旋转误差，与几何雅可比的空间角速度一致。
                const Vec3 r = rotationLog(prediction.linear() * sample.rotation->transpose());
                sys.r.segment<3>(row + 3) = r / options.sigmaRotation;
                sys.j.middleRows<3>(row + 3) = leftJacobianInverse(r) * jac.bottomRows<3>() / options.sigmaRotation;
            }
            sys.weight(row, count, options.huber, sample.weight);
            row += count;
        }
        sys.j *= scale.asDiagonal();
        return sys;
    }
};

}  // namespace

Result identify(const Model& model, const std::vector<Sample>& samples, const std::vector<std::string>& names, const Options& options) {
    const Problem p(model, samples, names, options);
    Vector x = Vector::Zero(names.size());
    auto sys = p.evaluate(x);
    Result result;
    result.initialCost = sys.cost;
    double damping = 0;
    for (int iteration = 0;; ++iteration) {
        result.iterations = iteration;
        result.finalCost = sys.cost;
        // 只分解白化、按参数尺度缩放的测量雅可比。阻尼不会增加可观测秩。
        const Svd svd = decompose(sys);
        result.diagnostics = diagnose(sys, svd, p.scale, options);
        result.stepInfinity.reset();
        result.predictedDecrease.reset();
        result.status = issue(result.diagnostics, options);
        if (!result.status.empty()) return result;
        const auto& s = svd.singularValues();
        const Vector projected = svd.matrixU().transpose() * sys.r;
        const Vector gn = -svd.matrixV() * projected.cwiseQuotient(s);
        result.stepInfinity = gn.lpNorm<Eigen::Infinity>();
        result.predictedDecrease = 0.5 * projected.squaredNorm();
        const Vector clipped = (x + gn).cwiseMax(p.lower).cwiseMin(p.upper);
        auto finish = [&](const char* reason) {
            if ((x - p.lower).minCoeff() < 1e-8 || (p.upper - x).minCoeff() < 1e-8) {
                result.status = "bound_reached";
                return;
            }
            result.status = reason;
            result.accepted = true;
            result.corrections = p.corrections(x);
        };
        if ((clipped - x).lpNorm<Eigen::Infinity>() < 1e-8 || sys.cost < 1e-20) {
            finish("converged");
            return result;
        }
        if (iteration >= options.maxIterations) {
            result.status = "iteration_limit";
            return result;
        }
        if (iteration == 0) damping = 1e-4 * s[0] * s[0];
        bool improved = false;
        for (int attempt = 0; attempt < 16; ++attempt) {
            const Vector filter = s.array() / (s.array().square() + damping);
            const Vector step = -svd.matrixV() * filter.cwiseProduct(projected);
            const Vector trial = (x + step).cwiseMax(p.lower).cwiseMin(p.upper);
            auto candidate = p.evaluate(trial);
            if (candidate.cost < sys.cost) {
                x = trial;
                sys = std::move(candidate);
                damping *= 0.25;
                improved = true;
                break;
            }
            damping *= 10;
        }
        if (!improved) {
            // 大样本代价求和可能已分不出末位下降。用无阻尼步而非试步，
            // 避免大阻尼人为制造小步。步长和预计收益两项必须同时满足。
            constexpr double eps = std::numeric_limits<double>::epsilon();
            const bool tinyStep = *result.stepInfinity <= std::sqrt(eps) * (1.0 + x.lpNorm<Eigen::Infinity>());
            const bool tinyGain = *result.predictedDecrease <= eps * sys.r.size() * sys.cost;
            if (tinyStep && tinyGain)
                finish("converged_roundoff");
            else
                result.status = "no_progress";
            return result;
        }
    }
}

PivotResult calibratePivot(const std::vector<Pose>& flanges, const Options& options) {
    checkOptions(options);
    if (flanges.size() < 3) throw std::invalid_argument("pivot requires at least three distinct flange orientations");
    const int rows = static_cast<int>(3 * flanges.size());
    Matrix a(rows, 6);
    Vector b(rows);
    for (std::size_t i = 0; i < flanges.size(); ++i) {
        checkPose(flanges[i]);
        a.block<3, 3>(3 * i, 0) = flanges[i].linear();
        a.block<3, 3>(3 * i, 3) = -Rot::Identity();
        b.segment<3>(3 * i) = -flanges[i].translation();
    }
    Vector x = Vector::Zero(6);
    for (int iter = 0; iter <= options.maxIterations; ++iter) {
        System sys(rows, 6);
        sys.j = a / options.sigmaPosition;
        sys.r = (a * x - b) / options.sigmaPosition;
        for (int row = 0; row < rows; row += 3) sys.weight(row, 3, iter == 0 ? 0 : options.huber, 1);
        const auto svd = decompose(sys);
        auto diagnostics = diagnose(sys, svd, Vector::Ones(6), options);
        const auto error = issue(diagnostics, options);
        if (!error.empty()) throw std::invalid_argument("pivot: " + error + ", vary rotation about at least two axes");
        const Vector step = svd.solve(-sys.r);
        if (iter > 0 && step.norm() < 1e-11) return {x.head<3>(), x.tail<3>(), (a * x - b).norm() / std::sqrt(static_cast<double>(flanges.size())), diagnostics};
        x += step;
    }
    throw std::runtime_error("pivot: iteration_limit");
}

Pose toolFromPoints(const Vec3& tcp, const Vec3& xPoint, const Vec3& xyPoint) {
    const Vec3 x = xPoint - tcp, y = xyPoint - tcp;
    if (!tcp.allFinite() || !x.allFinite() || !y.allFinite() || x.norm() < 1e-9 || y.norm() < 1e-9 || x.normalized().cross(y.normalized()).norm() < 1e-4)
        throw std::invalid_argument("tool reference points must be finite and non-collinear");
    Pose tool = Pose::Identity();
    tool.translation() = tcp;
    tool.linear().col(0) = x.normalized();
    tool.linear().col(2) = x.cross(y).normalized();
    tool.linear().col(1) = tool.linear().col(2).cross(tool.linear().col(0));
    checkPose(tool);
    return tool;
}

}  // namespace kinematic_calibration
