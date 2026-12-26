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

#include "rl_inference/inference_backend.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include "backend_internal.hpp"

namespace rl_inference
{
namespace
{

std::vector<std::string> enabledBackends()
{
  std::vector<std::string> names;
#ifdef RL_INFERENCE_WITH_TORCH
  names.emplace_back("torch");
#endif
#ifdef RL_INFERENCE_WITH_ONNX
  names.emplace_back("onnx");
#endif
#ifdef RL_INFERENCE_WITH_MNN
  names.emplace_back("mnn");
#endif
  return names;
}

std::string availableBackendsText(const std::vector<std::string>& names)
{
  if (names.empty())
  {
    return "<none>";
  }
  std::string text;
  for (std::size_t i = 0; i < names.size(); ++i)
  {
    if (i > 0)
    {
      text += ", ";
    }
    text += names[i];
  }
  return text;
}

[[maybe_unused]] std::string unavailableMessage(const std::string& backend_name,
                               const std::vector<std::string>& available)
{
  return "rl_inference: backend '" + backend_name +
         "' is not available in this build (its dependency was missing at configure time or the "
         "backend was disabled). Available backends: " +
         availableBackendsText(available) + ".";
}

}  // namespace

std::vector<std::string> availableInferenceBackends()
{
  return enabledBackends();
}

std::unique_ptr<InferenceBackend> createInferenceBackend(const std::string& backend_name)
{
  const std::vector<std::string> available = enabledBackends();

  if (backend_name == "torch")
  {
#ifdef RL_INFERENCE_WITH_TORCH
    return detail::makeTorchBackend();
#else
    throw std::runtime_error(unavailableMessage(backend_name, available));
#endif
  }
  if (backend_name == "onnx")
  {
#ifdef RL_INFERENCE_WITH_ONNX
    return detail::makeOnnxBackend();
#else
    throw std::runtime_error(unavailableMessage(backend_name, available));
#endif
  }
  if (backend_name == "mnn")
  {
#ifdef RL_INFERENCE_WITH_MNN
    return detail::makeMnnBackend();
#else
    throw std::runtime_error(unavailableMessage(backend_name, available));
#endif
  }

  throw std::runtime_error("rl_inference: unknown inference backend '" + backend_name +
                           "'. Backend names are lowercase; see availableInferenceBackends(). "
                           "Available backends: " +
                           availableBackendsText(available) + ".");
}

}  // namespace rl_inference
