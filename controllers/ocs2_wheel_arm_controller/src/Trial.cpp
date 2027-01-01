#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "ocs2_wheel_arm_controller/Experiment.h"
#include "ocs2_wheel_arm_controller/Simulation.h"

using namespace wheel_arm;
namespace {
using Clock = std::chrono::steady_clock;

void record(std::ostream& log, const Simulation& sim, const Observation& o, const Command& cmd, const std::string& phase, double wall, double solve) {
    const auto& d = sim.data();
    const Vec3 tool = sim.tool();
    log << o.time << ',' << wall << ',' << solve << ',' << phase << ',' << o.speed << ',' << o.pitch << ',' << o.roll << ',' << o.door << ',' << o.lever << ',' << o.force << ',' << o.collision << ','
        << sim.reaction() << ',' << sim.maxEffortRatio() << ',' << sim.maxPenetration();
    for (double x : tool) log << ',' << x;
    for (double x : cmd.wheels) log << ',' << x;
    for (double x : cmd.arm) log << ',' << x;
    for (int i = 0; i < sim.model().nq; ++i) log << ',' << d.qpos[i];
    log << '\n';
}
}  // namespace

int main(int argc, char** argv) try {
    if (argc != 4) throw std::invalid_argument("usage: door_trial scene.xml trace.csv open|idle|push_only|cancel_PHASE");
    Simulation sim(argv[1]);
    Experiment trial(argv[3], sim.read());
    std::ofstream log(argv[2]);
    log.exceptions(std::ios::badbit | std::ios::failbit);
    log << std::setprecision(11) << "sim_s,wall_s,solve_ms,phase,speed,pitch,roll,door,lever,force,collision,keeper,effort_ratio,penetration,tool_x,tool_y,tool_z";
    for (const auto& joint : wheelNames) log << ",cmd_" << joint;
    for (const auto& joint : armNames) log << ",cmd_" << joint;
    for (int i = 0; i < sim.model().nq; ++i) log << ",q" << i;
    log << '\n';
    const auto clock = Clock::now();
    std::string last;
    while (!trial.finished(sim.data().time)) {
        const auto o = sim.read();
        trial.update(o);
        if (trial.phase != last) {
            std::cout << std::fixed << std::setprecision(3) << o.time << ' ' << trial.phase << " door=" << o.door / kDegree << " lever=" << o.lever / kDegree << " force=" << o.force
                      << " base=" << o.state.head<3>().transpose() << " tool=" << sim.tool().transpose() << ' ' << trial.reason() << '\n';
            last = trial.phase;
        }
        record(log, sim, o, trial.command, trial.phase, std::chrono::duration<double>(Clock::now() - clock).count(), trial.solveMs);
        sim.step(trial.command);
    }
    log.close();
    return trial.result();
} catch (const std::exception& e) {
    std::cerr << "invalid trial: " << e.what() << std::endl;
    return 2;
}
