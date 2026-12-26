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

#ifndef RL_INFERENCE__TYPES_HPP_
#define RL_INFERENCE__TYPES_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rl_inference
{

/// A float32 tensor stored in row-major (C) order.
///
/// `shape` holds the dimensions in row-major order.  If `shape` is empty the
/// tensor is treated as a flat 1-D tensor with `data.size()` elements.
/// Otherwise the product of `shape` must equal `data.size()`; backends reject
/// requests that violate this invariant with `std::invalid_argument`.
///
/// `name` is optional.  Backends that expose named model inputs (ONNX, MNN)
/// match inputs by name when every request input is named and all names are
/// model inputs; otherwise the request inputs are matched by position.
struct Tensor
{
  std::string name;
  std::vector<int64_t> shape;
  std::vector<float> data;

  /// Number of elements currently stored in `data`.
  std::size_t size() const noexcept { return data.size(); }

  /// True if no element is stored.
  bool empty() const noexcept { return data.empty(); }

  /// Number of elements implied by `shape`, or `data.size()` when `shape` is empty.
  int64_t numel() const noexcept
  {
    if (shape.empty())
    {
      return static_cast<int64_t>(data.size());
    }
    int64_t count = 1;
    for (const int64_t dim : shape)
    {
      count *= dim;
    }
    return count;
  }
};

/// Inputs of a single inference call.  Input order is significant for
/// positional backends (TorchScript, and ONNX/MNN when inputs are unnamed).
struct InferenceRequest
{
  std::vector<Tensor> inputs;
};

/// Outputs of a single inference call.  The order matches
/// `InferenceBackend::outputNames()`.
struct InferenceResult
{
  std::vector<Tensor> outputs;
};

}  // namespace rl_inference

#endif  // RL_INFERENCE__TYPES_HPP_
