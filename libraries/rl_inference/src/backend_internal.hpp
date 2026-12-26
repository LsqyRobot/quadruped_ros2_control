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

#ifndef RL_INFERENCE__BACKEND_INTERNAL_HPP_
#define RL_INFERENCE__BACKEND_INTERNAL_HPP_

#include <memory>

#include "rl_inference/inference_backend.hpp"

namespace rl_inference
{
namespace detail
{

// Backend constructors are declared only when the corresponding backend was
// enabled at configure time, so the factory has no link-time dependency on a
// missing runtime.
#ifdef RL_INFERENCE_WITH_TORCH
std::unique_ptr<InferenceBackend> makeTorchBackend();
#endif

#ifdef RL_INFERENCE_WITH_ONNX
std::unique_ptr<InferenceBackend> makeOnnxBackend();
#endif

#ifdef RL_INFERENCE_WITH_MNN
std::unique_ptr<InferenceBackend> makeMnnBackend();
#endif

}  // namespace detail
}  // namespace rl_inference

#endif  // RL_INFERENCE__BACKEND_INTERNAL_HPP_
