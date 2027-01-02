#include "ocs2_industrial_arm_controller/Plant.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace industrial_arm {
namespace {
constexpr int steps = 10;
using StateMap = Eigen::Map<Joint>;
using ConstMap = Eigen::Map<const Joint>;
}  // namespace

struct Plant::Impl {
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData}, scratch{nullptr, mj_deleteData};
    Model robot;
    int tcp;
    Joint demand, effort;

    Impl(const std::string& file, const Model& arm, const Joint& home) : robot(arm), demand(home) {
        char error[2048]{};
        model.reset(mj_loadXML(file.c_str(), nullptr, error, sizeof(error)));
        if (!model) throw std::runtime_error(error);
        const auto* m = model.get();
        tcp = mj_name2id(m, mjOBJ_SITE, "tcp");
        if (m->nq != kAxes || m->nv != kAxes || m->nu != kAxes || tcp < 0 || std::abs(m->opt.timestep * steps - kPeriod) > 1.e-10) throw std::invalid_argument("Invalid MuJoCo arm scene");
        for (int i = 0; i < kAxes; ++i) {
            effort[i] = m->actuator_ctrlrange[2 * i + 1];
            const char* name = robot.names()[i].c_str();
            if (mj_name2id(m, mjOBJ_JOINT, name) != i || mj_name2id(m, mjOBJ_ACTUATOR, name) != i || m->actuator_trnid[2 * i] != i || m->jnt_type[i] != mjJNT_HINGE ||
                std::abs(m->jnt_range[2 * i] - robot.lower()[i]) > 1.e-8 || std::abs(m->jnt_range[2 * i + 1] - robot.upper()[i]) > 1.e-8 || !(effort[i] > 0.) ||
                m->actuator_ctrlrange[2 * i] != -effort[i])
                throw std::invalid_argument("URDF/MJCF joint or motor mismatch");
        }
        data.reset(mj_makeData(m));
        scratch.reset(mj_makeData(m));
        if (!data || !scratch) throw std::runtime_error("MuJoCo initialization failed");
        initialize(data.get(), home);
        if (data->ncon) throw std::invalid_argument("Initial pose in contact");
    }

    void initialize(mjData* d, const Joint& q) const {
        if (!q.allFinite() || (q - robot.lower()).minCoeff() < 0 || (robot.upper() - q).minCoeff() < 0) throw std::invalid_argument("Invalid seed joints");
        mj_resetData(model.get(), d);
        StateMap(d->qpos) = q;
        mj_forward(model.get(), d);
    }

    Measurement read(const mjData* d) const {
        using RowRotation = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
        const Pose pose{Eigen::Map<const Vec3>(d->site_xpos + 3 * tcp), Eigen::Map<const RowRotation>(d->site_xmat + 9 * tcp)};
        return {d->time, ConstMap(d->qpos), ConstMap(d->qvel), ConstMap(d->actuator_force), pose, static_cast<int>(d->ncon)};
    }
};

Plant::Plant(const std::string& scene, const Model& robot, const Joint& home) : impl_(std::make_unique<Impl>(scene, robot, home)) {}
Plant::~Plant() = default;
Measurement Plant::read() const { return impl_->read(impl_->data.get()); }
Measurement Plant::probe(const Joint& q) const {
    impl_->initialize(impl_->scratch.get(), q);
    return impl_->read(impl_->scratch.get());
}
Dynamics Plant::dynamics() const {
    Dynamics dyn;
    mj_fullM(impl_->model.get(), impl_->data.get(), dyn.inertia.data());
    dyn.bias = ConstMap(impl_->data->qfrc_bias);
    return dyn;
}
void Plant::brake() { impl_->demand = ConstMap(impl_->data->qpos); }
Joint Plant::effort() const { return impl_->effort; }

Step Plant::step(const Joint& rate, const Joint& disturbance) {
    const auto& robot = impl_->robot;
    if (!rate.allFinite() || (rate.cwiseAbs() - robot.speed()).maxCoeff() > 1.e-8 || !disturbance.allFinite() || (disturbance.cwiseAbs() - impl_->effort).maxCoeff() > 0)
        throw std::invalid_argument("Invalid servo command");
    auto* m = impl_->model.get();
    auto* d = impl_->data.get();
    const ConstMap q(d->qpos), v(d->qvel);
    Step result;
    StateMap(d->qfrc_applied) = disturbance;
    for (int i = 0; i < steps; ++i) {
        // 500 Hz computed torque servo. The only control input to MuJoCo is motor torque.
        const Joint acceleration = 2500. * (impl_->demand - q) + 100. * (rate - v);
        Joint torque;
        mj_mulM(m, d, torque.data(), acceleration.data());
        torque += ConstMap(d->qfrc_bias);
        if (!torque.allFinite()) throw std::runtime_error("Non-finite servo torque");
        if ((torque.cwiseAbs() - impl_->effort).maxCoeff() > 0) ++result.clipped;
        StateMap(d->ctrl) = torque.cwiseMax(-impl_->effort).cwiseMin(impl_->effort);
        impl_->demand += m->opt.timestep * rate;
        impl_->demand = impl_->demand.cwiseMax(robot.lower()).cwiseMin(robot.upper());
        const double before = d->time;
        mj_step(m, d);
        // mj_step leaves kinematics at the preceding instant.
        mj_forward(m, d);
        if (!(d->time > before) || !q.allFinite() || !v.allFinite()) throw std::runtime_error("MuJoCo integration failed");
        result.contacts = std::max(result.contacts, static_cast<int>(d->ncon));
        result.peakVelocity = result.peakVelocity.cwiseMax(v.cwiseAbs());
        result.peakTorque = result.peakTorque.cwiseMax(ConstMap(d->actuator_force).cwiseAbs());
        result.margin = std::min({result.margin, (q - robot.lower()).minCoeff(), (robot.upper() - q).minCoeff()});
        if (result.contacts || result.margin < 0 || (result.peakVelocity - robot.velocity()).maxCoeff() > 0) {
            brake();
            break;
        }
    }
    StateMap(d->qfrc_applied).setZero();
    result.state = read();
    return result;
}
}  // namespace industrial_arm
