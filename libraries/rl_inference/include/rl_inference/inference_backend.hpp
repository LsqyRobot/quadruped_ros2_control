// Copyright 2026 quadruped_ros2_control contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef RL_INFERENCE__INFERENCE_BACKEND_HPP_
#define RL_INFERENCE__INFERENCE_BACKEND_HPP_

#include <memory>
#include <string>
#include <vector>

#include "rl_inference/types.hpp"

namespace rl_inference
{

/// Abstract interface of a float32 neural-network inference backend.
///
/// Lifecycle and thread-safety
/// ---------------------------
/// * Create a backend with `createInferenceBackend()`, call `load()` once and
///   then call `infer()` repeatedly.  `load()` must have completed before
///   `infer()` is called; calling `infer()` on an unloaded backend throws
///   `std::runtime_error`.
/// * An instance is intended to be owned by one inference worker thread.
///   `load()` must not run concurrently with `infer()`, and `infer()` must not
///   be called concurrently from several threads.  The factory never shares a
///   backend instance between callers; use one instance per thread.
/// * `name()`, `inputNames()` and `outputNames()` are read-only after `load()`
///   and may be queried from other threads while no load is in progress.
///
/// Error handling
/// --------------
/// * `load()` throws `std::runtime_error` with the backend name and model path
///   in the message when the model can not be loaded.
/// * `infer()` throws `std::invalid_argument` for malformed requests (wrong
///   number of inputs, shape/data mismatch, incompatible input shape) and
///   `std::runtime_error` for failures while executing the model.
/// * `inputNames()` / `outputNames()` are empty before `load()`; afterwards
///   they describe the tensors expected/returned by `infer()` in positional
///   order.  Backends without intrinsic tensor names (TorchScript) synthesize
///   stable positional names such as `input_0` / `output_0`.
class InferenceBackend
{
public:
  virtual ~InferenceBackend() = default;

  /// Lowercase backend identifier, e.g. "torch", "onnx" or "mnn".
  virtual std::string name() const = 0;

  /// Load (or reload) a model from `model_path`.
  ///
  /// On failure the previous state is discarded and `std::runtime_error` is
  /// thrown with the backend name and `model_path` in the message.
  virtual void load(const std::string& model_path) = 0;

  /// Run one inference call.  `load()` must have been called successfully.
  ///
  /// The returned outputs are float32 and row-major.  Their order matches
  /// `outputNames()`.
  virtual InferenceResult infer(const InferenceRequest& request) = 0;

  /// Names of the inputs expected by `infer()`, in positional order.  Empty
  /// before `load()` (or if the model does not expose input names).
  virtual std::vector<std::string> inputNames() const = 0;

  /// Names of the outputs returned by `infer()`, in positional order.  Empty
  /// before `load()`.
  virtual std::vector<std::string> outputNames() const = 0;
};

/// Create a backend by its lowercase name ("torch", "onnx" or "mnn").
///
/// The backend is returned unloaded.  Throws `std::runtime_error` if the name
/// is unknown or if the backend was not compiled into this build (its
/// dependency was missing at configure time or it was disabled).  The
/// exception message lists the backends that are available.
std::unique_ptr<InferenceBackend> createInferenceBackend(const std::string& backend_name);

/// Names of the backends compiled into this build, in display order
/// ("torch", "onnx", "mnn").  May be empty if no backend dependency was found.
std::vector<std::string> availableInferenceBackends();

}  // namespace rl_inference

#endif  // RL_INFERENCE__INFERENCE_BACKEND_HPP_
