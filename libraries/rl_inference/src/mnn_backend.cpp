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

#include <MNN/Interpreter.hpp>
#include <MNN/Tensor.hpp>

#include <algorithm>
#include <cstring>
#include <exception>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "backend_internal.hpp"
#include "tensor_validation.hpp"

namespace rl_inference
{
namespace
{

constexpr const char* kBackendName = "mnn";

std::vector<int64_t> shapeAsInt64(const MNN::Tensor& tensor)
{
  const std::vector<int> shape = tensor.shape();
  return std::vector<int64_t>(shape.begin(), shape.end());
}

/// Resolve which request tensor feeds each session input.
///
/// Positional matching is the primary contract.  When every request input is
/// named and all names match the model input names, the inputs are matched by
/// name instead (which allows a different order).  Any other naming falls back
/// to positional order, so callers may attach arbitrary labels (for example a
/// generic "observations") to a single-input model.
std::vector<std::size_t> resolveInputOrder(const std::vector<std::string>& model_names,
                                           const std::vector<Tensor>& request_inputs)
{
  const std::size_t count = model_names.size();
  if (request_inputs.size() != count)
  {
    throw std::invalid_argument("rl_inference[" + std::string(kBackendName) + "]: model expects " +
                                std::to_string(count) + " input(s) (" + detail::joinStrings(model_names) +
                                ") but request has " + std::to_string(request_inputs.size()));
  }

  std::vector<std::size_t> positional(count);
  for (std::size_t i = 0; i < count; ++i)
  {
    positional[i] = i;
  }

  bool all_named = true;
  for (const auto& input : request_inputs)
  {
    all_named = all_named && !input.name.empty();
  }
  if (!all_named)
  {
    return positional;
  }

  std::vector<std::size_t> named(count, 0);
  std::vector<bool> used(count, false);
  for (std::size_t i = 0; i < count; ++i)
  {
    const std::string& requested_name = request_inputs[i].name;
    const auto found = std::find(model_names.begin(), model_names.end(), requested_name);
    if (found == model_names.end())
    {
      return positional;
    }
    const std::size_t model_index = static_cast<std::size_t>(found - model_names.begin());
    if (used[model_index])
    {
      return positional;
    }
    used[model_index] = true;
    named[model_index] = i;
  }
  return named;
}

class MnnBackend final : public InferenceBackend
{
public:
  MnnBackend() = default;
  ~MnnBackend() override { reset(); }

  std::string name() const override { return kBackendName; }

  std::vector<std::string> inputNames() const override { return input_names_; }

  std::vector<std::string> outputNames() const override { return output_names_; }

  void load(const std::string& model_path) override
  {
    reset();
    if (model_path.empty())
    {
      throw std::runtime_error("rl_inference[mnn]: load() called with an empty model path");
    }

    MNN::Interpreter* interpreter = nullptr;
    try
    {
      interpreter = MNN::Interpreter::createFromFile(model_path.c_str());
    }
    catch (const std::exception& error)
    {
      throw std::runtime_error("rl_inference[mnn]: failed to load MNN model '" + model_path +
                               "': " + error.what());
    }
    if (interpreter == nullptr)
    {
      throw std::runtime_error(
        "rl_inference[mnn]: failed to load MNN model '" + model_path +
        "': MNN::Interpreter::createFromFile returned null (file missing, unreadable or not a "
        "valid .mnn model)");
    }
    interpreter_.reset(interpreter);

    MNN::ScheduleConfig schedule;
    schedule.type = MNN_FORWARD_CPU;
    schedule.numThread = 1;
    schedule.backupType = MNN_FORWARD_CPU;
    MNN::BackendConfig backend_config;
    backend_config.memory = MNN::BackendConfig::Memory_Normal;
    backend_config.power = MNN::BackendConfig::Power_Normal;
    backend_config.precision = MNN::BackendConfig::Precision_Normal;
    schedule.backendConfig = &backend_config;

    MNN::Session* session = nullptr;
    try
    {
      session = interpreter_->createSession(schedule);
    }
    catch (const std::exception& error)
    {
      reset();
      throw std::runtime_error("rl_inference[mnn]: failed to create an MNN session for model '" +
                               model_path + "': " + error.what());
    }
    if (session == nullptr)
    {
      reset();
      throw std::runtime_error(
        "rl_inference[mnn]: failed to create an MNN session for model '" + model_path + "'");
    }
    session_ = session;

    try
    {
      inputs_ = interpreter_->getSessionInputAll(session_);
      outputs_ = interpreter_->getSessionOutputAll(session_);
      if (inputs_.empty())
      {
        throw std::runtime_error("model has no inputs");
      }
      if (outputs_.empty())
      {
        throw std::runtime_error("model has no outputs");
      }
      for (const auto& entry : inputs_)
      {
        if (entry.second == nullptr)
        {
          throw std::runtime_error("input '" + entry.first + "' is null");
        }
        const halide_type_t type = entry.second->getType();
        if (type.code != halide_type_float || type.bits != 32)
        {
          throw std::runtime_error("input '" + entry.first +
                                   "' is not float32; only float32 MNN models are supported");
        }
        input_names_.push_back(entry.first);
      }
      for (const auto& entry : outputs_)
      {
        if (entry.second == nullptr)
        {
          throw std::runtime_error("output '" + entry.first + "' is null");
        }
        const halide_type_t type = entry.second->getType();
        if (type.code != halide_type_float || type.bits != 32)
        {
          throw std::runtime_error("output '" + entry.first +
                                   "' is not float32; only float32 MNN models are supported");
        }
        output_names_.push_back(entry.first);
      }
    }
    catch (const std::exception& error)
    {
      reset();
      throw std::runtime_error("rl_inference[mnn]: failed to load MNN model '" + model_path +
                               "': " + error.what());
    }

    model_path_ = model_path;
    loaded_ = true;
  }

  InferenceResult infer(const InferenceRequest& request) override
  {
    if (!loaded_ || session_ == nullptr || !interpreter_)
    {
      throw std::runtime_error(
        "rl_inference[mnn]: infer() called before load(); call load() first");
    }

    const std::size_t input_count = input_names_.size();
    const std::vector<std::size_t> request_index =
      resolveInputOrder(input_names_, request.inputs);

    // Validate every input's shape against the fixed MNN session tensor shape
    // before touching any tensor memory.
    std::vector<std::vector<int64_t>> request_shapes(input_count);
    for (std::size_t i = 0; i < input_count; ++i)
    {
      const Tensor& input = request.inputs[request_index[i]];
      request_shapes[i] = detail::normalizedShape(
        input, detail::tensorLabel(kBackendName, "input", i, input_names_[i]));

      const MNN::Tensor* tensor = inputs_.at(input_names_[i]);
      const std::vector<int64_t> model_shape = shapeAsInt64(*tensor);
      if (model_shape != request_shapes[i])
      {
        throw std::invalid_argument(
          "rl_inference[mnn]: input '" + input_names_[i] + "' expects shape " +
          detail::shapeToString(model_shape) + " but request tensor '" + input.name +
          "' has shape " + detail::shapeToString(request_shapes[i]) +
          ". The MNN backend requires request shapes to match the model's fixed input shape.");
      }
      int64_t expected_count = 1;
      for (const int64_t dim : model_shape)
      {
        expected_count *= dim;
      }
      if (static_cast<std::size_t>(expected_count) != input.data.size())
      {
        throw std::invalid_argument("rl_inference[mnn]: input '" + input_names_[i] +
                                    "' shape " + detail::shapeToString(model_shape) + " needs " +
                                    std::to_string(expected_count) + " float value(s) but request data has " +
                                    std::to_string(input.data.size()));
      }
    }

    // Feed the session input tensors.  CPU session tensors are host tensors, so
    // the common path is a direct memcpy into host<float>().  For device
    // tensors fall back to a host staging tensor + copyFromHostTensor().
    for (std::size_t i = 0; i < input_count; ++i)
    {
      MNN::Tensor* tensor = inputs_.at(input_names_[i]);
      if (tensor == nullptr)
      {
        throw std::runtime_error("rl_inference[mnn]: input '" + input_names_[i] +
                                 "' tensor disappeared from the session");
      }
      const Tensor& input = request.inputs[request_index[i]];
      if (input.data.empty())
      {
        continue;
      }
      float* destination = tensor->host<float>();
      if (destination != nullptr)
      {
        std::memcpy(destination, input.data.data(), input.data.size() * sizeof(float));
      }
      else
      {
        MNN::Tensor host_input(tensor, tensor->getDimensionType());
        if (host_input.host<float>() == nullptr)
        {
          throw std::runtime_error("rl_inference[mnn]: unable to access host memory of input '" +
                                   input_names_[i] + "'");
        }
        std::memcpy(host_input.host<float>(), input.data.data(),
                    input.data.size() * sizeof(float));
        if (!tensor->copyFromHostTensor(&host_input))
        {
          throw std::runtime_error("rl_inference[mnn]: failed to copy input '" + input_names_[i] +
                                   "' into the session tensor");
        }
      }
    }

    MNN::ErrorCode error_code = MNN::NO_ERROR;
    try
    {
      error_code = interpreter_->runSession(session_);
    }
    catch (const std::exception& error)
    {
      throw std::runtime_error("rl_inference[mnn]: inference failed for model '" + model_path_ +
                               "': " + error.what());
    }
    if (error_code != MNN::NO_ERROR)
    {
      throw std::runtime_error("rl_inference[mnn]: inference failed for model '" + model_path_ +
                               "' (MNN error code " +
                               std::to_string(static_cast<int>(error_code)) + ")");
    }

    // Output tensors are fixed as well; refresh the map so we read the buffers
    // that the session actually produced.
    outputs_ = interpreter_->getSessionOutputAll(session_);

    InferenceResult result;
    result.outputs.reserve(output_names_.size());
    for (const std::string& output_name : output_names_)
    {
      const auto found = outputs_.find(output_name);
      if (found == outputs_.end() || found->second == nullptr)
      {
        throw std::runtime_error("rl_inference[mnn]: output '" + output_name +
                                 "' is missing from the session after runSession()");
      }
      const MNN::Tensor* tensor = found->second;
      const std::vector<int64_t> output_shape = shapeAsInt64(*tensor);
      int64_t count = output_shape.empty() ? 1 : output_shape[0];
      for (std::size_t d = 1; d < output_shape.size(); ++d)
      {
        count *= output_shape[d];
      }

      MNN::Tensor host_output(tensor, tensor->getDimensionType());
      const bool copied =
        tensor->copyToHostTensor(&host_output) && host_output.host<float>() != nullptr;
      const float* source = copied ? host_output.host<float>() : tensor->host<float>();
      const int64_t buffer_elements =
        static_cast<int64_t>(copied ? host_output.elementSize() : tensor->elementSize());
      if (source == nullptr)
      {
        throw std::runtime_error("rl_inference[mnn]: unable to access host memory of output '" +
                                 output_name + "'");
      }
      if (buffer_elements != count)
      {
        throw std::runtime_error("rl_inference[mnn]: output '" + output_name + "' shape " +
                                 detail::shapeToString(output_shape) +
                                 " does not match its host buffer size (" +
                                 std::to_string(buffer_elements) +
                                 " elements); the MNN output layout is not supported");
      }

      Tensor output;
      output.name = output_name;
      output.shape = output_shape;
      output.data.resize(static_cast<std::size_t>(count));
      if (count > 0)
      {
        std::memcpy(output.data.data(), source, static_cast<std::size_t>(count) * sizeof(float));
      }
      result.outputs.push_back(std::move(output));
    }
    return result;
  }

private:
  void reset()
  {
    loaded_ = false;
    if (interpreter_ && session_ != nullptr)
    {
      try
      {
        interpreter_->releaseSession(session_);
      }
      catch (...)
      {
      }
    }
    session_ = nullptr;
    interpreter_.reset();
    inputs_.clear();
    outputs_.clear();
    input_names_.clear();
    output_names_.clear();
    model_path_.clear();
  }

  std::unique_ptr<MNN::Interpreter, decltype(&MNN::Interpreter::destroy)> interpreter_{
    nullptr, &MNN::Interpreter::destroy};
  MNN::Session* session_ = nullptr;
  std::vector<std::string> input_names_;
  std::vector<std::string> output_names_;
  std::map<std::string, MNN::Tensor*> inputs_;
  std::map<std::string, MNN::Tensor*> outputs_;
  std::string model_path_;
  bool loaded_ = false;
};

}  // namespace

namespace detail
{
std::unique_ptr<InferenceBackend> makeMnnBackend()
{
  return std::make_unique<MnnBackend>();
}
}  // namespace detail

}  // namespace rl_inference
