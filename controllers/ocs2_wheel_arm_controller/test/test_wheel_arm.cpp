#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <set>

#include "ocs2_wheel_arm_controller/DoorTask.h"
#include "ocs2_wheel_arm_controller/Interfaces.h"
#include "ocs2_wheel_arm_controller/ManualDrive.h"
#include "ocs2_wheel_arm_controller/Simulation.h"

namespace wheel_arm {
namespace {
Observation initial() { return Simulation(DOOR_SCENE).read(); }

TEST(Model, DifferentialDrive) {
    EXPECT_TRUE(differential(.172, 0.).isApprox(Wheels::Constant(2.)));
    const auto turn = differential(0., .4);
    EXPECT_LT(turn[0], 0.);
    EXPECT_DOUBLE_EQ(turn[0], -turn[1]);
    EXPECT_DOUBLE_EQ(turn[0], turn[2]);
    EXPECT_DOUBLE_EQ(turn[1], turn[3]);
    EXPECT_LT(differential(speedLimit[0], speedLimit[1]).maxCoeff(), 7.);
}

double turn(const std::string& scene, double v, double w, bool compensate) {
    Simulation sim(scene);
    ManualDrive drive;
    Command command{Wheels::Zero(), sim.read().state.tail<6>()};
    for (int i = 0; i < 300; ++i) sim.step(command);
    const auto initial = sim.read();
    double maxWheel = 0., maxEffort = 0., maxCollision = 0., maxStop = 0.;
    for (int i = 0; i < 750; ++i) {
        const auto o = sim.read();
        const double speed = i < 500 ? v : 0., yaw = i < 500 ? w : 0.;
        command.wheels = compensate ? drive.wheels(o.state, speed, yaw, .002) : differential(speed, yaw);
        maxWheel = std::max(maxWheel, command.wheels.cwiseAbs().maxCoeff());
        if (i >= 500) maxStop = std::max(maxStop, command.wheels.cwiseAbs().maxCoeff());
        sim.step(command);
        maxEffort = std::max(maxEffort, sim.maxEffortRatio());
        maxCollision = std::max(maxCollision, o.collision);
    }
    const auto stopped = sim.read();
    const double angle = stopped.state[2] - initial.state[2];
    EXPECT_LE(maxWheel, 7.);
    EXPECT_LE(maxEffort, 1.);
    EXPECT_EQ(maxCollision, 0.);
    EXPECT_EQ(maxStop, 0.);
    EXPECT_LT(stopped.speed, .03);
    if (compensate) {
        EXPECT_GE(angle / w, .70);
        EXPECT_LE(angle / w, 1.25);
        EXPECT_NEAR((stopped.state - initial.state).head<2>().norm(), v, .06);
    }
    return std::abs(angle - w);
}

TEST(ManualDrive, MeasuredTurnAndStop) {
    std::vector<double> gains;
    for (int grip = 75; grip <= 110; ++grip) {
        const auto scene = std::string(TURN_SCENES) + "/" + std::to_string(grip) + ".xml";
        for (const double sign : {-1., 1.}) {
            SCOPED_TRACE(::testing::Message() << "grip=" << grip / 100. << ", sign=" << sign);
            const bool first = grip % 2 == 0;
            const double a = turn(scene, 0., .40 * sign, first);
            const double b = turn(scene, 0., .40 * sign, !first);
            gains.push_back(first ? b - a : a - b);
            turn(scene, .16, .40 * sign, true);
            turn(scene, 0., .10 * sign, true);
            turn(scene, 0., .02 * sign, true);
        }
    }
    std::sort(gains.begin(), gains.end());
    const auto middle = gains.size() / 2;
    EXPECT_GT((gains[middle - 1] + gains[middle]) / 2., .20);
}

TEST(ManualDrive, HeadingWrapResetAndLimits) {
    ManualDrive drive, reference;
    State x = State::Zero();
    x[2] = M_PI - .0002;
    drive.wheels(x, 0., .4, .002);
    x[2] = -M_PI + .0002;
    const Wheels afterWrap = drive.wheels(x, 0., .4, .002);
    x[2] = 0.;
    reference.wheels(x, 0., .4, .002);
    x[2] = .0004;
    EXPECT_TRUE(afterWrap.isApprox(reference.wheels(x, 0., .4, .002), 1e-10));
    EXPECT_TRUE(drive.wheels(x, .16, 0., .002).isApprox(differential(.16, 0.)));
    EXPECT_TRUE(drive.wheels(x, 0., 0., .002).isZero());
    EXPECT_TRUE(drive.wheels(x, 1., 1., .0).isZero());
    EXPECT_TRUE(drive.wheels(x, 1., NAN, .002).isZero());
}

TEST(Model, ToolJacobian) {
    State x;
    x << .3, -.2, .4, .25, 1.4, -1.7, .9, -.2, .82;
    const auto tool = forward(x);
    const double h = 1e-6;
    for (int i = 0; i < x.size(); ++i) {
        const auto a = forward(x + h * State::Unit(i));
        const auto b = forward(x - h * State::Unit(i));
        EXPECT_LT(((a.p - b.p) / (2 * h) - tool.jacobian.col(i).head<3>()).norm(), 1e-8);
        const Rot omega = (a.rotation - b.rotation) / (2 * h) * tool.rotation.transpose();
        EXPECT_LT((Vec3(omega(2, 1), omega(0, 2), omega(1, 0)) - tool.jacobian.col(i).tail<3>()).norm(), 1e-8);
    }
}

TEST(Model, ReachableDoorArc) {
    auto o = initial();
    for (double angle : {0., .45, .90, 1.16}) {
        auto x = handlePose(o, angle, .01, -.031);
        auto goal = forward(x);
        Vec3 expected = Vec3(o.hingeX, o.hingeY, o.handleZ - .031 - o.z) + yawRotation(angle) * Vec3(-.092, -.68, 0.);
        EXPECT_TRUE(goal.p.isApprox(expected, 1e-8));
        EXPECT_TRUE(goal.rotation.isApprox(yawRotation(angle), 1e-8));
        EXPECT_TRUE((x.tail<6>().array() >= lower.array()).all());
        EXPECT_TRUE((x.tail<6>().array() <= upper.array()).all());
    }
    o.handleZ = 4.;
    EXPECT_THROW(handlePose(o, 0., 0., 0.), std::domain_error);
}

TEST(Model, MujocoTreeAndInterfaceAddresses) {
    Simulation sim(DOOR_SCENE);
    auto o = sim.read();
    Command command{Wheels::Zero(), o.state.tail<6>()};
    const auto channels = states(o);
    std::set<std::string> names;
    for (auto& channel : channels) EXPECT_TRUE(names.insert(channel.name()).second);
    EXPECT_EQ(commands(command).size(), armNames.size() + wheelNames.size());
    EXPECT_TRUE((forward(o.state).p + o.z * Vec3::UnitZ()).isApprox(sim.tool(), 1e-8));
    for (int i = 0; i < 220; ++i) {
        sim.step(command);
        sim.read(o);
    }
    const auto after = states(o);
    ASSERT_EQ(channels.size(), after.size());
    for (size_t i = 0; i < after.size(); ++i) EXPECT_EQ(channels[i].value, after[i].value);
    EXPECT_NEAR(o.time, .440, 1e-9);
    EXPECT_TRUE(valid(o));
    EXPECT_NEAR(o.door, 0., 1e-4);
    EXPECT_EQ(o.force, 0.);
    EXPECT_EQ(o.collision, 0.);
}

TEST(MobileMpc, TracksBaseAndToolAndResets) {
    const State x = initial().state;
    MobileMpc mpc;
    for (double direction : {1., -1.}) {
        mpc.reset();
        auto ref = [&](double) {
            State goal = x;
            goal[0] += direction * .08;
            goal[8] += direction * .12;
            return goal;
        };
        const auto u = mpc.solve(0., x, ref);
        EXPECT_GT(direction * u[0], 0.);
        EXPECT_GT(direction * u[7], 0.);
        EXPECT_TRUE((u.array().abs() <= speedLimit.array()).all());
        EXPECT_TRUE(mpc.solve(kPeriod, x, ref).allFinite());
    }
    EXPECT_THROW(mpc.solve(1., x, [](double) { return State::Constant(NAN); }), std::runtime_error);
}

TEST(Commands, BoundsAndBlockedJoint) {
    auto o = initial();
    Command cmd{Wheels::Zero(), o.state.tail<6>()};
    const auto start = cmd.arm;
    Input u = Input::Constant(1e4);
    cmd = integrate(o, cmd, u, kPeriod);
    EXPECT_TRUE(cmd.wheels.isApprox(differential(speedLimit[0], speedLimit[1])));
    EXPECT_TRUE((cmd.arm - start).isApprox(kPeriod * speedLimit.tail<6>()));
    for (int i = 0; i < 200; ++i) cmd = integrate(o, cmd, u, kPeriod);
    EXPECT_LE((cmd.arm - start).maxCoeff(), .0350001);
    cmd.arm = upper;
    o.state.tail<6>() = upper;
    EXPECT_TRUE(integrate(o, cmd, u, kPeriod).arm.isApprox(upper));
    cmd.arm = lower;
    o.state.tail<6>() = lower;
    EXPECT_TRUE(integrate(o, cmd, -u, kPeriod).arm.isApprox(lower));
    EXPECT_THROW(integrate(o, cmd, u, .1), std::domain_error);
    u[0] = NAN;
    EXPECT_THROW(integrate(o, cmd, u, kPeriod), std::domain_error);
}

TEST(DoorTask, RejectsBadStartAndDuplicate) {
    auto o = initial();
    DoorTask task;
    for (auto v : {&o.time, &o.z, &o.hingeX, &o.force, &o.lever, &o.wheel[0], &o.state[4], &o.stance[0]}) {
        auto saved = *v;
        *v = NAN;
        EXPECT_FALSE(task.start(o));
        *v = saved;
    }
    o.speed = .2;
    EXPECT_FALSE(task.start(o));
    o.speed = 0.;
    o.door = 70 * kDegree;
    EXPECT_FALSE(task.start(o));
    o.door = 0.;
    o.state[0] = 1.;
    EXPECT_FALSE(task.start(o));
    o.state[0] = 0.;
    ASSERT_TRUE(task.start(o));
    EXPECT_FALSE(task.start(o));
    task.cancel(o);
    EXPECT_EQ(task.phase(), Phase::Canceled);
    EXPECT_TRUE(task.command().wheels.isZero());
    EXPECT_TRUE(task.start(o));
}

TEST(DoorTask, FailsClosedOnMissingClockTiltCollisionAndEarlyDoorMotion) {
    auto test = [](const auto& corrupt) {
        DoorTask task;
        auto o = initial();
        ASSERT_TRUE(task.start(o));
        task.update(o);
        ASSERT_EQ(task.plans(), 1u);
        o.time += .002;
        corrupt(o);
        auto result = task.update(o);
        EXPECT_EQ(task.phase(), Phase::Failed);
        EXPECT_FALSE(task.running());
        EXPECT_TRUE(result.arm.allFinite());
        EXPECT_TRUE(result.wheels.isZero());
    };
    test([](auto& o) { o.time = 0.; });
    test([](auto& o) { o.time += .1; });
    test([](auto& o) { o.roll = 11 * kDegree; });
    test([](auto& o) { o.state[3] = NAN; });
    test([](auto& o) { o.collision = .2; });
    test([](auto& o) { o.force = 40.; });
    test([](auto& o) { o.door = 4 * kDegree; });
}

TEST(DoorTask, NoMotionCannotAdvance) {
    DoorTask task;
    auto o = initial();
    ASSERT_TRUE(task.start(o));
    for (int step = 0; step <= 310 && task.running(); ++step) {
        o.time = step * kPeriod;
        task.update(o);
    }
    EXPECT_EQ(task.phase(), Phase::Failed);
    EXPECT_EQ(task.reason(), "approach timeout");
    EXPECT_TRUE(task.command().wheels.isZero());
}
}  // namespace
}  // namespace wheel_arm
