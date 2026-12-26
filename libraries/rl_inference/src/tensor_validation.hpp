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

#ifndef RL_INFERENCE__TENSOR_VALIDATION_HPP_
#define RL_INFERENCE__TENSOR_VALIDATION_HPP_

#include <cstddef>
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rl_inference/types.hpp"

namespace rl_inference
{
namespace detail
{

inline std::string shapeToString(const std::vector<int64_t>& shape)
{
  std::ostringstream stream;
  stream << '[';
  for (std::size_t i = 0; i < shape.size(); ++i)
  {
    if (i > 0)
    {
      stream << ", ";
    }
    stream << shape[i];
  }
  stream << ']';
  return stream.str();
}

inline std::string joinStrings(const std::vector<std::string>& values)
{
  if (values.empty())
  {
    return "<none>";
  }
  std::ostringstream stream;
  for (std::size_t i = 0; i < values.size(); ++i)
  {
    if (i > 0)
    {
      stream << ", ";
    }
    stream << values[i];
  }
  return stream.str();
}

inline std::string tensorLabel(const std::string& backend,
                               const std::string& role,
                               const std::size_t index,
                               const std::string& name)
{
  std::string label = "rl_inference[" + backend + "]: " + role + " " + std::to_string(index);
  if (!name.empty())
  {
    label += " ('" + name + "')";
  }
  return label;
}

/// Validate data/shape consistency of a request tensor and return its effective
/// row-major shape.  An empty shape is interpreted as a flat 1-D tensor.
inline std::vector<int64_t> normalizedShape(const Tensor& tensor, const std::string& label)
{
  if (tensor.shape.empty())
  {
    return {static_cast<int64_t>(tensor.data.size())};
  }
  int64_t expected = 1;
  for (std::size_t i = 0; i < tensor.shape.size(); ++i)
  {
    if (tensor.shape[i] < 0)
    {
      throw std::invalid_argument(label + ": shape " + shapeToString(tensor.shape) +
                                  " contains a negative dimension at index " + std::to_string(i));
    }
    expected *= tensor.shape[i];
  }
  if (expected != static_cast<int64_t>(tensor.data.size()))
  {
    throw std::invalid_argument(label + ": shape " + shapeToString(tensor.shape) + " needs " +
                                std::to_string(expected) + " float value(s) but data has " +
                                std::to_string(tensor.data.size()));
  }
  return tensor.shape;
}

}  // namespace detail
}  // namespace rl_inference

#endif  // RL_INFERENCE__TENSOR_VALIDATION_HPP_
