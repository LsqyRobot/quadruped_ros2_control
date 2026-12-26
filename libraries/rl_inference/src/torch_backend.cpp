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

#include <torch/script.h>
#include <torch/torch.h>

#include <algorithm>
#include <cstring>
#include <exception>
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

constexpr const char* kBackendName = "torch";

void appendTensorOutput(const torch::Tensor& value,
                        std::vector<Tensor>& outputs,
                        std::size_t& output_index)
{
  // Inference outputs are exposed as float32 row-major CPU tensors regardless
  // of the dtype/device of the TorchScript return value.
  torch::Tensor tensor = value.to(torch::kFloat32).to(torch::kCPU).contiguous();

  Tensor output;
  output.name = "output_" + std::to_string(output_index);
  output.shape.assign(tensor.sizes().begin(), tensor.sizes().end());
  const auto count = static_cast<std::size_t>(tensor.numel());
  output.data.resize(count);
  if (count > 0)
  {
    std::memcpy(output.data.data(), tensor.data_ptr<float>(), count * sizeof(float));
  }
  outputs.push_back(std::move(output));
  ++output_index;
}

void appendIValueOutput(const torch::jit::IValue& value,
                        std::vector<Tensor>& outputs,
                        std::size_t& output_index)
{
  if (value.isTensor())
  {
    appendTensorOutput(value.toTensor(), outputs, output_index);
    return;
  }
  if (value.isTuple())
  {
    for (const auto& element : value.toTuple()->elements())
    {
      appendIValueOutput(element, outputs, output_index);
    }
    return;
  }
  if (value.isTensorList())
  {
    for (const auto& tensor : value.toTensorList())
    {
      appendTensorOutput(tensor, outputs, output_index);
    }
    return;
  }
  if (value.isList())
  {
    for (const auto& element : value.toList())
    {
      appendIValueOutput(element, outputs, output_index);
    }
    return;
  }

  throw std::runtime_error("rl_inference[torch]: unsupported TorchScript output type '" +
                           value.tagKind() +
                           "' (expected a Tensor, Tensor[], or a tuple/list of Tensors)");
}

class TorchBackend final : public InferenceBackend
{
public:
  std::string name() const override { return kBackendName; }

  std::vector<std::string> inputNames() const override { return input_names_; }

  std::vector<std::string> outputNames() const override { return output_names_; }

  void load(const std::string& model_path) override
  {
    reset();
    if (model_path.empty())
    {
      throw std::runtime_error("rl_inference[torch]: load() called with an empty model path");
    }

    try
    {
      auto module = torch::jit::load(model_path);
      module.eval();
      // Fail early with clear context if the loaded archive is not callable as
      // a plain TorchScript module.
      (void)module.get_method("forward");
      module_ = std::make_unique<torch::jit::Module>(std::move(module));
    }
    catch (const std::exception& error)
    {
      reset();
      throw std::runtime_error("rl_inference[torch]: failed to load TorchScript model '" +
                               model_path + "': " + error.what());
    }
    catch (...)
    {
      reset();
      throw std::runtime_error("rl_inference[torch]: failed to load TorchScript model '" +
                               model_path + "': unknown exception");
    }

    model_path_ = model_path;
    loaded_ = true;
    refreshIoInfo();
  }

  InferenceResult infer(const InferenceRequest& request) override
  {
    if (!loaded_ || !module_)
    {
      throw std::runtime_error(
        "rl_inference[torch]: infer() called before load(); call load() first");
    }
    if (request.inputs.empty())
    {
      throw std::invalid_argument("rl_inference[torch]: inference request contains no inputs");
    }

    // Inference must never build an autograd graph.
    torch::NoGradGuard no_grad;

    std::vector<torch::jit::IValue> inputs;
    inputs.reserve(request.inputs.size());
    for (std::size_t i = 0; i < request.inputs.size(); ++i)
    {
      const Tensor& input = request.inputs[i];
      const std::vector<int64_t> shape =
        detail::normalizedShape(input, detail::tensorLabel(kBackendName, "input", i, input.name));

      torch::Tensor tensor =
        torch::empty(shape, torch::TensorOptions().dtype(torch::kFloat32).device(torch::kCPU));
      if (!input.data.empty())
      {
        std::memcpy(tensor.data_ptr<float>(), input.data.data(), input.data.size() * sizeof(float));
      }
      inputs.emplace_back(std::move(tensor));
    }

    torch::jit::IValue output;
    try
    {
      output = module_->forward(std::move(inputs));
    }
    catch (const std::exception& error)
    {
      throw std::runtime_error("rl_inference[torch]: forward() failed for model '" + model_path_ +
                               "': " + error.what());
    }
    catch (...)
    {
      throw std::runtime_error("rl_inference[torch]: forward() failed for model '" + model_path_ +
                               "': unknown exception");
    }

    InferenceResult result;
    std::size_t output_index = 0;
    try
    {
      appendIValueOutput(output, result.outputs, output_index);
    }
    catch (const std::exception& error)
    {
      throw std::runtime_error("rl_inference[torch]: failed to convert the output of model '" +
                               model_path_ + "': " + error.what());
    }

    // A Tensor[] return can have a dynamic element count; keep outputNames()
    // in sync with the tensors actually returned.
    while (output_names_.size() < result.outputs.size())
    {
      output_names_.push_back("output_" + std::to_string(output_names_.size()));
    }
    for (std::size_t i = 0; i < result.outputs.size(); ++i)
    {
      result.outputs[i].name = output_names_[i];
    }
    return result;
  }

private:
  void reset()
  {
    loaded_ = false;
    module_.reset();
    input_names_.clear();
    output_names_.clear();
    model_path_.clear();
  }

  void refreshIoInfo()
  {
    input_names_.clear();
    output_names_.clear();
    try
    {
      const auto& schema = module_->get_method("forward").function().getSchema();

      // TorchScript does not name tensors, but the forward() schema names the
      // positional arguments.  The implicit "self" argument is not an input.
      for (const auto& argument : schema.arguments())
      {
        if (argument.name() == "self")
        {
          continue;
        }
        input_names_.push_back(argument.name());
      }
      if (input_names_.empty())
      {
        input_names_.push_back("input_0");
      }

      std::size_t output_count = std::max<std::size_t>(schema.returns().size(), 1);
      if (schema.returns().size() == 1 &&
          schema.returns().front().type()->kind() == c10::TypeKind::TupleType)
      {
        output_count =
          schema.returns().front().type()->cast<c10::TupleType>()->containedTypes().size();
      }
      for (std::size_t i = 0; i < output_count; ++i)
      {
        output_names_.push_back("output_" + std::to_string(i));
      }
      if (output_names_.empty())
      {
        output_names_.push_back("output_0");
      }
    }
    catch (const std::exception&)
    {
      // The model is still usable through the positional request API even if
      // its schema can not be introspected.
      if (input_names_.empty())
      {
        input_names_.push_back("input_0");
      }
      if (output_names_.empty())
      {
        output_names_.push_back("output_0");
      }
    }
  }

  std::unique_ptr<torch::jit::Module> module_;
  std::vector<std::string> input_names_;
  std::vector<std::string> output_names_;
  std::string model_path_;
  bool loaded_ = false;
};

}  // namespace

namespace detail
{
std::unique_ptr<InferenceBackend> makeTorchBackend()
{
  return std::make_unique<TorchBackend>();
}
}  // namespace detail

}  // namespace rl_inference
