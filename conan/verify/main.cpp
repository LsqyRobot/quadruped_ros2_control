// Minimal consumer used by scripts/conan_verify.sh. It exercises both Conan
// packages, prints which shared libraries the loader actually resolved, and
// exits non-zero when the expected MuJoCo version is not present.
#include <dds/dds.h>
#include <dds/version.h>
#include <dlfcn.h>
#include <mujoco/mujoco.h>
#include <unitree/robot/channel/channel_factory.hpp>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>

namespace {

void print_origin(const char* label, const void* symbol) {
  Dl_info info{};
  if (dladdr(symbol, &info) != 0 && info.dli_fname != nullptr) {
    std::printf("%s -> %s\n", label, info.dli_fname);
  } else {
    std::printf("%s -> <dladdr failed>\n", label);
  }
}

}  // namespace

int main() {
  const char* version = mj_versionString();
  std::printf("mujoco runtime version: %s\n", version ? version : "<null>");
  if (version == nullptr || std::strcmp(version, "4.2.0") != 0) {
    std::fprintf(stderr, "expected MuJoCo 4.2.0, got %s\n", version ? version : "<null>");
    return 1;
  }
  print_origin("mujoco library resolved", reinterpret_cast<const void*>(&mj_versionString));

  std::printf("ddsc header version: %s\n", DDS_VERSION);
  print_origin("ddsc library resolved", reinterpret_cast<const void*>(&dds_create_domain));

  const std::string model_path = "conan_verify_model.xml";
  {
    std::ofstream out(model_path);
    out << "<mujoco model=\"conan_verify\">"
           "<option timestep=\"0.002\"/>"
           "<worldbody><body name=\"link\"><joint type=\"hinge\" damping=\"0.1\"/>"
           "<geom type=\"capsule\" size=\"0.05 0.1\"/></body></worldbody>"
           "</mujoco>\n";
  }

  char error[1024] = {0};
  mjModel* model = mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error));
  if (model == nullptr) {
    std::fprintf(stderr, "mj_loadXML failed: %s\n", error);
    return 2;
  }
  mjData* data = mj_makeData(model);
  for (int i = 0; i < 10; ++i) {
    mj_step(model, data);
  }
  std::printf("mujoco model compiled and stepped: nq=%d nbody=%d qpos[0]=%.6f\n",
              static_cast<int>(model->nq), static_cast<int>(model->nbody),
              data->qpos[0]);
  mj_deleteData(data);
  mj_deleteModel(model);
  std::remove(model_path.c_str());

  // Init on loopback creates a CycloneDDS participant via the bundled
  // libddsc/libddscxx, so the binary really exercises the SDK, not just headers.
  auto* factory = unitree::robot::ChannelFactory::Instance();
  factory->Init(0, "lo");
  factory->Release();
  std::printf("unitree_sdk2 ChannelFactory Init/Release on lo OK\n");
  return 0;
}
