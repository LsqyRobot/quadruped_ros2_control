# rl_inference

Backend-agnostic float32 tensor inference interface for the quadruped RL controller.

`rl_inference` defines a small pure-virtual `InferenceBackend` plus three optional
implementations:

| Backend name | Runtime | Model files | Status |
|---|---|---|---|
| `torch` | libtorch / TorchScript | `.pt` (TorchScript archive, e.g. `himloco.pt`) | optional, enabled when libtorch is found |
| `onnx` | ONNX Runtime C++ (CPU) | `.onnx` | optional, enabled when onnxruntime is found |
| `mnn` | MNN C++ (CPU) | `.mnn` | optional, enabled when MNN is found |

All three runtimes are optional: if one is missing (or disabled with a CMake
option), the package still builds and that backend is simply not listed by
`availableInferenceBackends()`; `createInferenceBackend()` then throws a clear
`std::runtime_error` naming the available backends.

The library itself has no ROS dependency; only `ament_cmake` is used for
packaging. It is linked as a shared library, with Torch/ONNX Runtime/MNN linked
**PRIVATE** and runtime RPATHs pointing at the dependency library directories.

## Public API

Header: `include/rl_inference/inference_backend.hpp` (re-exports `Tensor` from
`types.hpp`; `rl_inference/rl_inference.hpp` is an umbrella header).

```cpp
#include "rl_inference/inference_backend.hpp"

namespace rl_inference
{
struct Tensor
{
  std::string name;                 // optional tensor name
  std::vector<int64_t> shape;       // row-major dimensions; empty => flat 1-D
  std::vector<float> data;          // float32, row-major

  std::size_t size() const noexcept;
  bool empty() const noexcept;
  int64_t numel() const noexcept;
};
struct InferenceRequest  { std::vector<Tensor> inputs; };
struct InferenceResult   { std::vector<Tensor> outputs; };

class InferenceBackend
{
public:
  virtual ~InferenceBackend() = default;
  virtual std::string name() const = 0;
  virtual std::vector<std::string> inputNames() const = 0;
  virtual std::vector<std::string> outputNames() const = 0;
  virtual void load(const std::string& model_path) = 0;
  virtual InferenceResult infer(const InferenceRequest& request) = 0;
};

std::unique_ptr<InferenceBackend> createInferenceBackend(const std::string& backend_name);
std::vector<std::string> availableInferenceBackends();
}  // namespace rl_inference
```

### Semantics

* **Tensors are float32 and row-major (C order).** If `shape` is empty it is
  treated as a flat 1-D tensor with `data.size()` elements. Otherwise the product
  of `shape` must equal `data.size()`; a mismatch throws `std::invalid_argument`.
* **Input order is significant.** Request inputs are matched positionally.
  For ONNX and MNN, if *every* request input is named and all names are model
  input names, inputs are matched by name instead (so the order may differ).
  Otherwise names are ignored and positional order is used, which means a caller
  may label a single-input model's tensor with any name, e.g. `"observations"`.
* **Outputs** are float32 row-major tensors in the same order as `outputNames()`.
  TorchScript outputs that are tuple/list/tensor-list are flattened in order.
* **`inputNames()` / `outputNames()`** are empty before `load()` and populated by
  `load()`. TorchScript has no tensor names, so they are derived from the
  `forward` schema (`input_0`… / `output_0`… fallbacks). ONNX and MNN use the
  model's own names. TorchScript lists (dynamic element count) are kept in sync
  after the first inference.
* **Errors:** `load()` throws `std::runtime_error` containing the backend name
  and model path. `infer()` throws `std::invalid_argument` for malformed
  requests (wrong input count, shape/data mismatch, incompatible input shape)
  and `std::runtime_error` for execution failures. `infer()` before `load()`
  throws `std::runtime_error` mentioning `load()`.
* **Thread safety:** create → `load()` → `infer()`. An instance is meant for one
  inference worker thread: do not call `load()` concurrently with `infer()`, and
  do not call `infer()` concurrently from several threads. The factory never
  shares a backend instance between callers. `name()`/`inputNames()`/
  `outputNames()` may be read from other threads while no load is in progress.

### Usage

```cpp
#include <memory>
#include <vector>

#include "rl_inference/inference_backend.hpp"

std::unique_ptr<rl_inference::InferenceBackend> backend =
  rl_inference::createInferenceBackend("torch");   // or "onnx" / "mnn"
backend->load("/path/to/config/himloco/himloco.pt");

rl_inference::Tensor obs;
obs.name = "obs_history";
obs.shape = {1, 270};
obs.data.assign(270, 0.0f);                        // filled with observations

rl_inference::InferenceRequest request;
request.inputs.push_back(std::move(obs));

const rl_inference::InferenceResult result = backend->infer(request);
const rl_inference::Tensor& actions = result.outputs.at(0);  // himloco: [1, 12]
// actions.data[i] is the i-th action (float)
```

`availableInferenceBackends()` returns the enabled names in the order
`torch`, `onnx`, `mnn` (only those compiled in).

## CMake integration (`rl_quadruped_controller`)

The package exports the imported target **`rl_inference::rl_inference`** and
exports the compile definitions `RL_INFERENCE_WITH_TORCH=1`,
`RL_INFERENCE_WITH_ONNX=1`, `RL_INFERENCE_WITH_MNN=1` for enabled backends plus
`-D_GLIBCXX_USE_CXX11_ABI=1` (required by the bundled libtorch).

In `controllers/rl_quadruped_controller/package.xml`:

```xml
<depend>rl_inference</depend>
```

In `controllers/rl_quadruped_controller/CMakeLists.txt`:

```cmake
find_package(rl_inference REQUIRED)
# either:
target_link_libraries(${PROJECT_NAME} PUBLIC rl_inference::rl_inference)
# or, with the existing ament_target_dependencies style:
# ament_target_dependencies(${PROJECT_NAME} PUBLIC rl_inference)
# ament_export_dependencies(${dependencies} rl_inference)
```

Then `#include <rl_inference/inference_backend.hpp>` (or
`"rl_inference/inference_backend.hpp"`). The exported public include directory is
`<prefix>/include`; headers install to `<prefix>/include/rl_inference/`.

Notes for linking:

* Torch/ONNX Runtime/MNN are linked `PRIVATE`; consumers do not have to link them
  just to use the backend-agnostic API. A target that still includes Torch
  headers directly (e.g. for observation building) keeps its own
  `find_package(Torch)` / Torch link as before.
* The built `librl_inference.so` has `RUNPATH` entries for
  `/home/lsqy_robot/quadruped_deps/{libtorch,onnxruntime,mnn}/lib` and `$ORIGIN`,
  so installed consumers on this machine run without `LD_LIBRARY_PATH`. If the
  dependency directories are moved, add their `lib` directories to
  `LD_LIBRARY_PATH` (or re-run CMake with the new roots and rebuild).
* `ament_target_dependencies(${PROJECT_NAME} PUBLIC rl_inference)` also works:
  after `find_package(rl_inference)` the variable `rl_inference_TARGETS` contains
  the imported target, so ament links it (verified with a consumer test).

## Dependency discovery

Searched paths are best-effort; no download happens at configure time.

| Variable | Purpose |
|---|---|
| `-DQUADRUPED_DEPS_ROOT=...` or `$QUADRUPED_DEPS_ROOT` | root containing `libtorch/`, `onnxruntime/`, `mnn/` |
| `Torch_DIR` (`-DTorch_DIR=...`), `CMAKE_PREFIX_PATH` | libtorch CMake config directory, e.g. `.../libtorch/share/cmake/Torch` or `.../libtorch` |
| `ONNXRUNTIME_ROOT` (`-DONNXRUNTIME_ROOT=...` or env) | ONNX Runtime root containing `include/onnxruntime_cxx_api.h` and `lib/libonnxruntime.so` |
| `MNN_ROOT` (`-DMNN_ROOT=...` or env) | MNN root containing `include/MNN/Interpreter.hpp` and `lib/libMNN.so` |

If `QUADRUPED_DEPS_ROOT` is not set, CMake tries
`<repo>/../quadruped_deps` (= `/home/lsqy_robot/quadruped_deps` for this repo)
and then `$HOME/quadruped_deps`. `Torch_DIR`/`CMAKE_PREFIX_PATH` win for libtorch;
`ONNXRUNTIME_ROOT`/`MNN_ROOT` win for the other two.

Per-backend CMake options (default `ON`):

```
-DRL_INFERENCE_ENABLE_TORCH=ON|OFF
-DRL_INFERENCE_ENABLE_ONNX=ON|OFF
-DRL_INFERENCE_ENABLE_MNN=ON|OFF
```

Configure prints what was found, e.g.:

```
-- rl_inference: [ENABLED ] torch backend (Torch_DIR=/home/lsqy_robot/quadruped_deps/libtorch/share/cmake/Torch)
-- rl_inference: [ENABLED ] onnx backend (include=/home/lsqy_robot/quadruped_deps/onnxruntime/include, lib=/home/lsqy_robot/quadruped_deps/onnxruntime/lib/libonnxruntime.so)
-- rl_inference: [ENABLED ] mnn backend (include=/home/lsqy_robot/quadruped_deps/mnn/include, lib=/home/lsqy_robot/quadruped_deps/mnn/lib/libMNN.so)
-- rl_inference: available backends: torch;onnx;mnn
```

A missing dependency produces a `[disabled]` line with the paths searched and
the build continues. `availableInferenceBackends()` then omits that backend and
`createInferenceBackend("<name>")` throws e.g.
`rl_inference: backend 'mnn' is not available in this build ... Available backends: torch, onnx.`

### Backend notes / model types

* **TorchScript (`torch`, `.pt`/`.pth`)** — `torch::jit::load(model_path)`,
  `module.eval()`, `module.forward({inputs...})` under `torch::NoGradGuard`.
  Inputs become contiguous CPU float32 tensors of the requested shape. Single
  tensor, tuple, list and tensor-list outputs are supported. The existing
  `descriptions/unitree/go2_description/config/himloco/himloco.pt` is a
  TorchScript archive; it expects one `obs_history` tensor of shape `[1, 270]`
  and returns one tensor of shape `[1, 12]` (tested). libtorch is 2.5.0+cpu,
  CXX11 ABI 1; `TORCH_CXX_FLAGS` (`-D_GLIBCXX_USE_CXX11_ABI=1`) is propagated
  by the target.
* **ONNX Runtime (`onnx`, `.onnx`)** — `Ort::Env` / `Ort::Session` / `Ort::Value`,
  CPU execution provider, one intra-op and one inter-op thread. Only **float32
  inputs and outputs** are accepted (non-float32 models fail at `load()` with a
  clear message). Input shapes are validated against the model; dimensions that
  are dynamic (`-1`) in the model accept any request extent. Multiple inputs and
  outputs are supported; output order follows `outputNames()`.
* **MNN (`mnn`, `.mnn`)** — `MNN::Interpreter::createFromFile` with a CPU,
  single-thread `ScheduleConfig` (`MNN_FORWARD_CPU`, precision normal). Only
  **float32 inputs/outputs** are supported. Request input shapes must equal the
  model's fixed input shape; this backend does not resize session tensors.
  Outputs are returned in `outputNames()` (session map) order.

Only float32 tensors are representable by `Tensor`. Torch output dtypes other
than float32 are converted to float32; ONNX/MNN reject non-float32 models.

## Build and test

This repo uses ROS 2 Humble; source `/opt/ros/humble/setup.bash` so
`ament_cmake` and `ament_cmake_gtest` are found.

### Standalone (private build dir, does not touch the repo build tree)

```bash
source /opt/ros/humble/setup.bash
cmake -S libraries/rl_inference -B /tmp/rl_inference_build \
      -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build /tmp/rl_inference_build -j 4
cd /tmp/rl_inference_build && ctest --output-on-failure
```

All three dependencies are auto-discovered from the sibling
`/home/lsqy_robot/quadruped_deps` on this machine; explicit flags are also fine:

```bash
cmake -S libraries/rl_inference -B /tmp/rl_inference_build \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DTorch_DIR=/home/lsqy_robot/quadruped_deps/libtorch/share/cmake/Torch \
  -DONNXRUNTIME_ROOT=/home/lsqy_robot/quadruped_deps/onnxruntime \
  -DMNN_ROOT=/home/lsqy_robot/quadruped_deps/mnn
```

### colcon (isolated workspace)

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths libraries/rl_inference --packages-select rl_inference \
  --build-base /tmp/rl_inference_colcon/build --install-base /tmp/rl_inference_colcon/install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
colcon test --base-paths libraries/rl_inference --packages-select rl_inference \
  --build-base /tmp/rl_inference_colcon/build --install-base /tmp/rl_inference_colcon/install
```

In the repository workspace, a normal `colcon build` picks the package up
automatically (package.xml at `libraries/rl_inference/package.xml`); it has no
ROS package dependencies besides `ament_cmake`, so it builds before
`rl_quadruped_controller`.

### Tests

`test/` contains gtest targets registered with `ament_add_gtest`:

| Test target | Built when | Covers |
|---|---|---|
| `test_rl_inference_factory` | always | tensor helpers, available list matches compile definitions, factory creates each enabled backend unloaded, unknown backend error names available backends, disabled backend error lists available backends, missing model load errors include backend + path |
| `test_rl_inference_torch` | libtorch found | loads the repo's `himloco.pt`, zero `[1, 270]` observation → one `[1, 12]` output, compares numerically against direct TorchScript forward (also with a non-zero observation), finite outputs, deterministic repeat, malformed requests, reload, and multi-output tuple/list modules generated at test time via `torch::jit::Module::define` (`x + 1`, `x * 2`) |
| `test_rl_inference_onnx` | onnxruntime found | tiny generated `test/models/add_bias.onnx` (1 input → 2 outputs: `y = x + bias`, `z = x * scale`), shape/name validation, positional vs named order on `sub.onnx` (2 inputs), malformed requests, errors |
| `test_rl_inference_mnn` | MNN found | tiny generated `test/models/add_bias.mnn` (`y = x + bias`), shape/name validation, malformed requests, errors |

The Torch smoke test skips (gtest `GTEST_SKIP`) if `himloco.pt` is absent; no
test downloads anything. `test/models/*.onnx` and `*.mnn` are tiny checked-in
artifacts generated by `test/tools/generate_onnx_model.py` (pure Python, raw
protobuf wire format, no `onnx` package needed) and
`test/tools/generate_mnn_model.cpp` (uses MNN Express; build command in its
header). The ONNX test also uses `sub.onnx` (`y = x - w`, two inputs).

### Build without any runtime dependency

```bash
source /opt/ros/humble/setup.bash
cmake -S libraries/rl_inference -B /tmp/rl_inference_build_nodeps \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DQUADRUPED_DEPS_ROOT=/tmp/rl_inference_no_such_deps \
  -DONNXRUNTIME_ROOT= -DMNN_ROOT=
cmake --build /tmp/rl_inference_build_nodeps -j 4
cd /tmp/rl_inference_build_nodeps && ctest --output-on-failure
```

Configure reports `[disabled]` for all three backends and
`available backends: <none>`; the library still builds; the factory test passes
with the backend-dependent cases skipped. You can also force a backend off with
`-DRL_INFERENCE_ENABLE_TORCH=OFF` etc.

## Verified on this machine (2026-12-26)

* Dependencies: libtorch 2.5.0+cpu (CXX11 ABI 1, `/home/lsqy_robot/quadruped_deps/libtorch`),
  ONNX Runtime 1.18.1, MNN 3.0.0 (all under `/home/lsqy_robot/quadruped_deps`).
* Standalone configure/build: all three backends enabled; 0 compiler warnings;
  `ctest` 4/4 passed (factory 6 cases, torch 5, onnx 5, mnn 4 = 20 cases).
* No-deps build: all backends disabled, library built, factory test passed (1/1).
* colcon isolated build: 1 package finished; `colcon test` 4/4 suites passed,
  0 errors/failures.
* `himloco.pt` zero `[1, 270]` observation: `[1, 12]` output, first four values
  `-0.397401 -0.037739 0.294190 0.087640`, matching direct TorchScript forward
  (tolerance 1e-6); deterministic across calls.
* TorchScript multi-output: tuple and list modules (`x + 1`, `x * 2`) both
  return two `[1, 3]` outputs in order.
* ONNX add model: `y = {1.5, 1.0, 5.0}`, `z = {2.0, 6.0, 12.0}`; MNN add model:
  `y = {1.5, 1.0, 5.0}`. An installed-prefix consumer using
  `find_package(rl_inference REQUIRED)` + `rl_inference::rl_inference` ran all
  three backends with `LD_LIBRARY_PATH` unset; `ament_target_dependencies(... rl_inference)`
  was also verified.
