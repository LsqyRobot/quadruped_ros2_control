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

#include <onnxruntime_cxx_api.h>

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

constexpr const char* kBackendName = "onnx";

const char* onnxElementTypeName(ONNXTensorElementDataType type)
{
  switch (type)
  {
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT:
      return "float32";
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_DOUBLE:
      return "float64";
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16:
      return "float16";
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_INT64:
      return "int64";
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_INT32:
      return "int32";
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_INT8:
      return "int8";
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_UINT8:
      return "uint8";
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_BOOL:
      return "bool";
    default:
      return "non-float32";
  }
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

class OnnxBackend final : public InferenceBackend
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
      throw std::runtime_error("rl_inference[onnx]: load() called with an empty model path");
    }

    try
    {
      auto env = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "rl_inference");
      Ort::SessionOptions session_options;
      // One worker thread owns this backend, so keep the intra-op pool small
      // and deterministic instead of oversubscribing the controller process.
      session_options.SetIntraOpNumThreads(1);
      session_options.SetInterOpNumThreads(1);
      session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
      auto session = std::make_unique<Ort::Session>(*env, model_path.c_str(), session_options);

      Ort::AllocatorWithDefaultOptions allocator;
      std::vector<std::string> input_names;
      std::vector<std::string> output_names;
      std::vector<std::vector<int64_t>> input_shapes;

      const std::size_t input_count = session->GetInputCount();
      for (std::size_t i = 0; i < input_count; ++i)
      {
        auto allocated_name = session->GetInputNameAllocated(i, allocator);
        input_names.emplace_back(allocated_name.get());
        // TypeInfo owns the type metadata; the shape view is only valid while
        // the TypeInfo object stays alive.
        const Ort::TypeInfo ort_type_info = session->GetInputTypeInfo(i);
        const auto type_info = ort_type_info.GetTensorTypeAndShapeInfo();
        if (type_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        {
          throw std::runtime_error("input '" + input_names.back() + "' has element type " +
                                   onnxElementTypeName(type_info.GetElementType()) +
                                   "; only float32 ONNX models are supported");
        }
        input_shapes.push_back(type_info.GetShape());
      }

      const std::size_t output_count = session->GetOutputCount();
      for (std::size_t i = 0; i < output_count; ++i)
      {
        auto allocated_name = session->GetOutputNameAllocated(i, allocator);
        output_names.emplace_back(allocated_name.get());
        const Ort::TypeInfo ort_type_info = session->GetOutputTypeInfo(i);
        const auto type_info = ort_type_info.GetTensorTypeAndShapeInfo();
        if (type_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        {
          throw std::runtime_error("output '" + output_names.back() + "' has element type " +
                                   onnxElementTypeName(type_info.GetElementType()) +
                                   "; only float32 ONNX models are supported");
        }
      }
      if (output_names.empty())
      {
        throw std::runtime_error("model has no outputs");
      }

      env_ = std::move(env);
      session_ = std::move(session);
      input_names_ = std::move(input_names);
      output_names_ = std::move(output_names);
      input_shapes_ = std::move(input_shapes);
      model_path_ = model_path;
      loaded_ = true;
    }
    catch (const Ort::Exception& error)
    {
      reset();
      throw std::runtime_error("rl_inference[onnx]: failed to load ONNX model '" + model_path +
                               "': " + error.what());
    }
    catch (const std::exception& error)
    {
      reset();
      throw std::runtime_error("rl_inference[onnx]: failed to load ONNX model '" + model_path +
                               "': " + error.what());
    }
    catch (...)
    {
      reset();
      throw std::runtime_error("rl_inference[onnx]: failed to load ONNX model '" + model_path +
                               "': unknown exception");
    }
  }

  InferenceResult infer(const InferenceRequest& request) override
  {
    if (!loaded_ || !session_)
    {
      throw std::runtime_error(
        "rl_inference[onnx]: infer() called before load(); call load() first");
    }

    const std::size_t input_count = input_names_.size();
    const std::vector<std::size_t> request_index =
      resolveInputOrder(input_names_, request.inputs);

    // Validate all inputs before creating any ORT value so a malformed request
    // fails with one clear message.
    std::vector<std::vector<int64_t>> request_shapes(input_count);
    for (std::size_t i = 0; i < input_count; ++i)
    {
      const Tensor& input = request.inputs[request_index[i]];
      request_shapes[i] = detail::normalizedShape(
        input, detail::tensorLabel(kBackendName, "input", i, input_names_[i]));

      const std::vector<int64_t>& model_shape = input_shapes_[i];
      bool compatible = request_shapes[i].size() == model_shape.size();
      if (compatible)
      {
        for (std::size_t d = 0; d < model_shape.size(); ++d)
        {
          // A negative dimension in an ONNX input shape is dynamic (for
          // example a runtime batch size) and accepts any request extent.
          if (model_shape[d] >= 0 && model_shape[d] != request_shapes[i][d])
          {
            compatible = false;
            break;
          }
        }
      }
      if (!compatible)
      {
        throw std::invalid_argument(
          "rl_inference[onnx]: input '" + input_names_[i] + "' expects shape " +
          detail::shapeToString(model_shape) + " but request tensor '" + input.name +
          "' has shape " + detail::shapeToString(request_shapes[i]));
      }
    }

    Ort::MemoryInfo memory_info =
      Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::vector<Ort::Value> input_values;
    input_values.reserve(input_count);
    for (std::size_t i = 0; i < input_count; ++i)
    {
      const Tensor& input = request.inputs[request_index[i]];
      // ORT does not write to inputs; the const_cast only adapts the C++ API
      // (CreateTensor takes T*).
      float* data = const_cast<float*>(input.data.data());
      input_values.emplace_back(Ort::Value::CreateTensor<float>(
        memory_info, data, input.data.size(), request_shapes[i].data(),
        request_shapes[i].size()));
    }

    std::vector<const char*> input_name_ptrs(input_count);
    for (std::size_t i = 0; i < input_count; ++i)
    {
      input_name_ptrs[i] = input_names_[i].c_str();
    }
    std::vector<const char*> output_name_ptrs(output_names_.size());
    for (std::size_t i = 0; i < output_names_.size(); ++i)
    {
      output_name_ptrs[i] = output_names_[i].c_str();
    }

    std::vector<Ort::Value> output_values;
    try
    {
      Ort::RunOptions run_options;
      output_values = session_->Run(
        run_options, input_name_ptrs.data(), input_values.data(), input_values.size(),
        output_name_ptrs.data(), output_names_.size());
    }
    catch (const Ort::Exception& error)
    {
      throw std::runtime_error("rl_inference[onnx]: inference failed for model '" + model_path_ +
                               "': " + error.what());
    }
    catch (const std::exception& error)
    {
      throw std::runtime_error("rl_inference[onnx]: inference failed for model '" + model_path_ +
                               "': " + error.what());
    }

    if (output_values.size() != output_names_.size())
    {
      throw std::runtime_error("rl_inference[onnx]: inference for model '" + model_path_ +
                               "' returned " + std::to_string(output_values.size()) +
                               " output(s) but " + std::to_string(output_names_.size()) +
                               " were requested");
    }

    InferenceResult result;
    result.outputs.reserve(output_values.size());
    for (std::size_t i = 0; i < output_values.size(); ++i)
    {
      auto type_info = output_values[i].GetTensorTypeAndShapeInfo();
      if (type_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
      {
        throw std::runtime_error("rl_inference[onnx]: output '" + output_names_[i] +
                                 "' has element type " +
                                 onnxElementTypeName(type_info.GetElementType()) +
                                 "; only float32 ONNX models are supported");
      }

      Tensor output;
      output.name = output_names_[i];
      output.shape = type_info.GetShape();
      const std::size_t count = type_info.GetElementCount();
      output.data.resize(count);
      if (count > 0)
      {
        const float* source = output_values[i].GetTensorData<float>();
        if (source == nullptr)
        {
          throw std::runtime_error("rl_inference[onnx]: output '" + output_names_[i] +
                                   "' has a null data pointer");
        }
        std::memcpy(output.data.data(), source, count * sizeof(float));
      }
      result.outputs.push_back(std::move(output));
    }
    return result;
  }

private:
  void reset()
  {
    loaded_ = false;
    session_.reset();
    env_.reset();
    input_names_.clear();
    output_names_.clear();
    input_shapes_.clear();
    model_path_.clear();
  }

  std::unique_ptr<Ort::Env> env_;
  std::unique_ptr<Ort::Session> session_;
  std::vector<std::string> input_names_;
  std::vector<std::string> output_names_;
  std::vector<std::vector<int64_t>> input_shapes_;
  std::string model_path_;
  bool loaded_ = false;
};

}  // namespace

namespace detail
{
std::unique_ptr<InferenceBackend> makeOnnxBackend()
{
  return std::make_unique<OnnxBackend>();
}
}  // namespace detail

}  // namespace rl_inference
