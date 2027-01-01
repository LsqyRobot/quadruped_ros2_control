// Offline export of the same joint tree, inertias and dedicated collision hulls.
// Webots advances its own ODE world. MuJoCo is not linked to the Webots controller.
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "ocs2_wheel_arm_controller/Simulation.h"

namespace wheel_arm {
namespace {
using Map = Eigen::Map<const Vec3>;
using Matrix = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;

std::string vector(const Vec3& v) {
    std::ostringstream out;
    out << std::setprecision(11) << v.x() << ' ' << v.y() << ' ' << v.z();
    return out.str();
}

Rot rotation(const double* q) { return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).toRotationMatrix(); }

std::string axisAngle(const Rot& R) {
    Eigen::AngleAxisd a(R);
    std::ostringstream out;
    out << vector(a.axis()) << ' ' << std::setprecision(11) << a.angle();
    return out.str();
}

class World {
   public:
    World(const Simulation& sim, std::ostream& out) : m(sim.model()), d(sim.data()), w(out) {}

    void write() {
        w << std::setprecision(11) << R"(#VRML_SIM R2025a utf8
WorldInfo {
  basicTimeStep 2
  randomSeed 271828
  physicsDisableTime 30
  contactProperties [
)";
        const int wheel = mj_name2id(&m, mjOBJ_GEOM, wheelNames.front().c_str());
        for (const std::string material : {"tire", "default"}) {
            const double friction = material == "tire" ? m.geom_friction[3 * wheel] : .65;
            w << "ContactProperties { material1 \"" << material << "\" material2 \"default\" coulombFriction [" << friction
              << "] bounce 0 softERP 0.22 softCFM 0.0008 bumpSound \"\" rollSound \"\" slideSound \"\" }\n";
        }
        w << R"( ] }
Viewpoint { position -2 -3 2.5 orientation 0.38 -0.22 0.90 1.09 }
Background { skyColor [0.8 0.84 0.87] }
DirectionalLight { direction 0.3 0.6 -1 }
DEF FLOOR Solid {
 name "floor"
 translation 0 0 -0.05
 children [ DEF PLANE Shape { geometry Box { size 14 12 0.1 } } ]
 boundingObject USE PLANE
}
)";
        for (int g = 0; g < m.ngeom; ++g) {
            if (m.geom_bodyid[g] || !m.geom_contype[g] || m.geom_type[g] == mjGEOM_PLANE) continue;
            const auto name = mj_id2name(&m, mjOBJ_GEOM, g);
            w << "DEF " << name << " Solid { name \"" << name << "\" children [ DEF part" << g << ' ';
            geometry(g);
            w << "] boundingObject USE part" << g << " }\n";
        }
        body(id("base_link"));
        w << "DEF FRAME Solid { name \"frame\" children [\n";
        body(id("door"));
        w << "] }\n";
    }

   private:
    int id(const char* name) const { return mj_name2id(&m, mjOBJ_BODY, name); }
    Rot orientation(int b) const { return Eigen::Map<const Matrix>(d.xmat + 9 * b); }
    void geometry(int g) {
        const auto size = Map(m.geom_size + 3 * g);
        const auto* rgb = m.geom_rgba + 4 * g;
        w << "Pose { translation " << vector(Map(m.geom_pos + 3 * g)) << " rotation " << axisAngle(rotation(m.geom_quat + 4 * g)) << " children [ Shape { appearance PBRAppearance { baseColor "
          << rgb[0] << ' ' << rgb[1] << ' ' << rgb[2] << " metalness 0 } geometry ";
        switch (m.geom_type[g]) {
            case mjGEOM_BOX:
                w << "Box { size " << vector(2 * size) << " }";
                break;
            case mjGEOM_SPHERE:
                w << "Sphere { radius " << size[0] << " }";
                break;
            case mjGEOM_CAPSULE:
            case mjGEOM_CYLINDER:
                w << (m.geom_type[g] == mjGEOM_CYLINDER ? "Cylinder" : "Capsule") << " { radius " << size[0] << " height " << 2 * size[1] << " }";
                break;
            default:
                throw std::invalid_argument("unsupported hull");
        }
        w << " } ] }\n";
    }

    void shapes(int b, bool pad) {
        for (int g = m.body_geomadr[b]; g < m.body_geomadr[b] + m.body_geomnum[b]; ++g) {
            if (!m.geom_contype[g]) continue;
            const std::string name = mj_id2name(&m, mjOBJ_GEOM, g);
            if ((name == "finger" || name == "palm") == pad) geometry(g);
        }
    }

    void joint(int j, const Vec3& anchor) {
        const int dof = m.jnt_dofadr[j];
        const auto name = mj_id2name(&m, mjOBJ_JOINT, j);
        w << "HingeJoint { jointParameters HingeJointParameters { anchor " << vector(anchor) << " axis " << vector(Map(m.jnt_axis + 3 * j)) << " position " << d.qpos[m.jnt_qposadr[j]]
          << " springConstant " << m.jnt_stiffness[j] << " dampingConstant " << m.dof_damping[dof] << " staticFriction " << m.dof_frictionloss[dof];
        if (m.jnt_limited[j]) w << " minStop " << m.jnt_range[2 * j] << " maxStop " << std::min(3.14, m.jnt_range[2 * j + 1]);
        w << " }\n";
        const int motor = mj_name2id(&m, mjOBJ_ACTUATOR, name);
        if (motor >= 0) {
            w << "device [ RotationalMotor { name \"" << name << "\" maxVelocity 10 maxTorque " << m.actuator_forcerange[2 * motor + 1] << " controlPID 70 0 0 sound \"\" } PositionSensor { name \"q_"
              << name << "\" } ]\n";
        }
        w << "endPoint ";
    }

    void physics(int b, int j, bool wrist) {
        const Rot R = rotation(m.body_iquat + 4 * b);
        Rot inertia = R * Map(m.body_inertia + 3 * b).asDiagonal() * R.transpose();
        // ODE has no armature field. Add a small isotropic rotor inertia so
        // the moment about the driven axis includes the reflected inertia.
        if (j >= 0) inertia.diagonal().array() += m.dof_armature[m.jnt_dofadr[j]];
        w << "physics Physics { density -1 mass " << m.body_mass[b] - (wrist ? .005 : 0.) << " centerOfMass [" << vector(Map(m.body_ipos + 3 * b)) << "] inertiaMatrix [" << vector(inertia.diagonal())
          << ", " << inertia(0, 1) << ' ' << inertia(0, 2) << ' ' << inertia(1, 2) << "] }\n";
    }

    void body(int b) {
        const auto name = std::string(mj_id2name(&m, mjOBJ_BODY, b));
        const int parent = m.body_parentid[b];
        const bool robot = b == id("base_link"), wrist = name == "wrist_roll";
        const Vec3 pos = orientation(parent).transpose() * (Map(d.xpos + 3 * b) - Map(d.xpos + 3 * parent));
        const int j = robot ? -1 : m.body_jntadr[b];
        if (j >= 0) joint(j, pos);
        w << "DEF " << name << (robot ? " Robot { name \"wheel_arm\" supervisor TRUE controller \"<extern>\"" : " Solid { name \"" + name + "\"") << " translation " << vector(pos) << " rotation "
          << axisAngle(orientation(parent).transpose() * orientation(b)) << '\n';
        if (std::find(wheelNames.begin(), wheelNames.end(), name) != wheelNames.end()) w << "contactMaterial \"tire\"\n";
        w << "children [ DEF shape" << b << " Group { children [\n";
        shapes(b, false);
        w << "] }\n";
        if (wrist) {
            w << "DEF TIP TouchSensor { name \"pad\" type \"force-3d\" lookupTable [] children [ DEF padShape Group { children [\n";
            shapes(b, true);
            w << "] } ] boundingObject USE padShape physics Physics { density -1 mass 0.005 } }\n";
        }
        for (int child = b + 1; child < m.nbody; ++child)
            if (m.body_parentid[child] == b) body(child);
        w << "] boundingObject USE shape" << b << '\n';
        physics(b, j, wrist);
        w << "}\n";
        if (j >= 0) w << "}\n";
    }

    const mjModel& m;
    const mjData& d;
    std::ostream& w;
};
}  // namespace
}  // namespace wheel_arm

int main(int argc, char** argv) try {
    if (argc != 3) throw std::invalid_argument("usage: door_world scene.xml door.wbt");
    wheel_arm::Simulation sim(argv[1]);
    std::ofstream out(argv[2]);
    out.exceptions(std::ios::badbit | std::ios::failbit);
    wheel_arm::World(sim, out).write();
    out.close();
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 2;
}
