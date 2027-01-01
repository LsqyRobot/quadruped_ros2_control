#include "ocs2_wheel_arm_controller/Simulation.h"

#include <algorithm>
#include <stdexcept>

namespace wheel_arm {
int Simulation::id(mjtObj type, const std::string& name) const {
    const int result = mj_name2id(model_.get(), type, name.c_str());
    if (result < 0) throw std::invalid_argument("scene is missing " + name);
    return result;
}

int Simulation::motor(const std::string& name) const {
    const int index = id(mjOBJ_ACTUATOR, name);
    if (model_->actuator_trntype[index] != mjTRN_JOINT || model_->actuator_trnid[2 * index] != id(mjOBJ_JOINT, name)) throw std::invalid_argument("bad transmission: " + name);
    return index;
}

Simulation::Simulation(const std::string& scene) {
    char error[1024] = {};
    model_.reset(mj_loadXML(scene.c_str(), nullptr, error, sizeof(error)));
    if (!model_) throw std::invalid_argument(error);
    const auto& m = *model_;
    base_ = id(mjOBJ_BODY, "base_link");
    door_ = id(mjOBJ_BODY, "door");
    handle_ = id(mjOBJ_BODY, "handle");
    hinge_ = m.jnt_qposadr[id(mjOBJ_JOINT, "hinge")];
    lever_ = m.jnt_qposadr[id(mjOBJ_JOINT, "lever")];
    finger_ = id(mjOBJ_GEOM, "finger");
    palm_ = id(mjOBJ_GEOM, "palm");
    tool_ = id(mjOBJ_SITE, "tool");
    keeper_ = id(mjOBJ_GEOM, "keeper");
    bolt_ = id(mjOBJ_GEOM, "bolt");
    grip_ = mj_name2id(&m, mjOBJ_GEOM, "grip");  // absent in the missing-handle fault test
    floor_ = id(mjOBJ_GEOM, "floor");
    for (size_t i = 0; i < tires_.size(); ++i) tires_[i] = id(mjOBJ_GEOM, wheelNames[i]);
    for (const auto& joint : stanceNames) stance_.push_back(motor(joint));
    for (size_t i = 0; i < wheels_.size(); ++i) wheels_[i] = motor(wheelNames[i]);
    for (size_t i = 0; i < arm_.size(); ++i) arm_[i] = motor(armNames[i]);
    if (m.jnt_type[0] != mjJNT_FREE || m.jnt_bodyid[0] != base_ || m.neq != 0 || std::abs(m.opt.timestep - .002) > 1e-10) throw std::invalid_argument("unexpected scene structure or clock");
    if (static_cast<size_t>(m.nu) != wheels_.size() + stance_.size() + arm_.size()) throw std::invalid_argument("wrong motor count");
    for (int i = 0; i < m.nu; ++i) {
        const int joint = m.actuator_trnid[2 * i];
        if (m.actuator_trntype[i] != mjTRN_JOINT || m.body_rootid[m.jnt_bodyid[joint]] != base_ || !m.actuator_forcelimited[i]) throw std::invalid_argument("only torque-limited robot motors allowed");
    }
    data_.reset(mj_makeData(&m));
    if (!data_) throw std::runtime_error("mj_makeData failed");
    mj_resetDataKeyframe(&m, data_.get(), id(mjOBJ_KEY, "home"));
    mj_forward(&m, data_.get());
}

double Simulation::position(int motorId) const { return data_->qpos[model_->jnt_qposadr[model_->actuator_trnid[2 * motorId]]]; }

void Simulation::read(Observation& o) const {
    const auto& m = *model_;
    const auto& d = *data_;
    const auto* q = d.qpos;
    const auto R = Eigen::Quaterniond(q[3], q[4], q[5], q[6]).toRotationMatrix();
    o.time = d.time;
    o.state.head<3>() << q[0], q[1], std::atan2(R(1, 0), R(0, 0));
    o.z = q[2];
    o.pitch = std::asin(std::clamp(-R(2, 0), -1., 1.));
    o.roll = std::atan2(R(2, 1), R(2, 2));
    o.speed = std::hypot(d.qvel[0], d.qvel[1]);
    for (size_t i = 0; i < wheels_.size(); ++i) o.wheel[i] = position(wheels_[i]);
    for (size_t i = 0; i < arm_.size(); ++i) o.state[3 + i] = position(arm_[i]);
    for (size_t i = 0; i < stance_.size(); ++i) o.stance[i] = position(stance_[i]);
    o.hingeX = m.body_pos[3 * door_];
    o.hingeY = m.body_pos[3 * door_ + 1];
    o.handleZ = m.body_pos[3 * handle_ + 2];
    o.door = q[hinge_];
    o.lever = q[lever_];
    o.force = force_;
    o.collision = collision_;
}

Vec3 Simulation::tool() const { return Eigen::Map<const Vec3>(data_->site_xpos + 3 * tool_); }

double Simulation::maxEffortRatio() const {
    double ratio = 0;
    for (int i = 0; i < model_->nu; ++i) ratio = std::max(ratio, std::abs(data_->actuator_force[i]) / model_->actuator_forcerange[2 * i + 1]);
    return ratio;
}

void Simulation::contacts() {
    const auto& m = *model_;
    const auto& d = *data_;
    force_ = collision_ = reaction_ = penetration_ = 0;
    for (int i = 0; i < d.ncon; ++i) {
        int a = d.contact[i].geom[0], b = d.contact[i].geom[1];
        mjtNum force[6];
        mj_contactForce(&m, &d, i, force);
        if ((a == keeper_ && b == bolt_) || (b == keeper_ && a == bolt_)) reaction_ += force[0];
        if (m.body_rootid[m.geom_bodyid[b]] == base_) std::swap(a, b);
        if (m.body_rootid[m.geom_bodyid[a]] != base_) continue;
        if (b == floor_ && std::find(tires_.begin(), tires_.end(), a) != tires_.end()) continue;
        penetration_ = std::max(penetration_, -d.contact[i].dist);
        if ((a == finger_ || a == palm_) && b == grip_)
            force_ += force[0];
        else
            collision_ += force[0];
    }
}

void Simulation::step(const Command& command) {
    auto& d = *data_;
    const auto& m = *model_;
    if (!command.arm.allFinite() || !command.wheels.allFinite()) throw std::invalid_argument("nonfinite motor command");
    for (size_t i = 0; i < wheels_.size(); ++i) d.ctrl[wheels_[i]] = std::clamp(command.wheels[i], -7., 7.);
    for (size_t i = 0; i < arm_.size(); ++i) {
        const int a = arm_[i];
        const int dof = m.jnt_dofadr[m.actuator_trnid[2 * a]];
        // Bias feed-forward is part of the same torque-limited PD actuator.
        const double gravity = d.qfrc_bias[dof] / m.actuator_gainprm[a * mjNGAIN];
        d.ctrl[a] = std::clamp(command.arm[i] + gravity, lower[i], upper[i]);
    }
    mj_step(&m, &d);
    for (const auto& warning : d.warning)
        if (warning.number) throw std::runtime_error("MuJoCo physics warning");
    contacts();
}
}  // namespace wheel_arm
