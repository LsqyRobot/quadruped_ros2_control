#include <mujoco/mujoco.h>

#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>

int main() {
  const char* version = mj_versionString();
  std::printf("mujoco runtime version: %s\n", version ? version : "<null>");
  if (!version || std::strcmp(version, "4.2.0") != 0) {
    return 1;
  }

  const std::string model_path = "conan_mujoco_test_model.xml";
  {
    std::ofstream out(model_path);
    out << "<mujoco model=\"conan_test\">"
           "<worldbody><body name=\"link\"><joint type=\"hinge\"/>"
           "<geom type=\"capsule\" size=\"0.05 0.1\"/></body></worldbody>"
           "</mujoco>\n";
  }

  char error[1024] = {0};
  mjModel* model = mj_loadXML(model_path.c_str(), nullptr, error, sizeof(error));
  if (!model) {
    std::fprintf(stderr, "mj_loadXML failed: %s\n", error);
    return 2;
  }
  mjData* data = mj_makeData(model);
  mj_forward(model, data);
  std::printf("model nq=%d nbody=%d\n", static_cast<int>(model->nq),
              static_cast<int>(model->nbody));
  mj_deleteData(data);
  mj_deleteModel(model);
  std::remove(model_path.c_str());
  return 0;
}
