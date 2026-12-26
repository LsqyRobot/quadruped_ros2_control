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

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rl_inference/inference_backend.hpp"

namespace
{

// add_bias.onnx: x[1,3] -> y = x + [0.5,-1,2], z = x * [2,3,4].
const std::string kModelPath = std::string(RL_INFERENCE_TEST_MODELS_DIR) + "/add_bias.onnx";

rl_inference::InferenceRequest makeRequest(const std::vector<int64_t>& shape,
                                           const std::vector<float>& data,
                                           const std::string& name = "")
{
  rl_inference::Tensor tensor;
  tensor.name = name;
  tensor.shape = shape;
  tensor.data = data;
  rl_inference::InferenceRequest request;
  request.inputs.push_back(std::move(tensor));
  return request;
}

std::unique_ptr<rl_inference::InferenceBackend> loadedOnnxBackend()
{
  auto backend = rl_inference::createInferenceBackend("onnx");
  backend->load(kModelPath);
  return backend;
}

template <typename Function>
std::string invalidArgumentMessage(Function&& function)
{
  try
  {
    function();
  }
  catch (const std::invalid_argument& error)
  {
    return error.what();
  }
  catch (const std::exception& error)
  {
    ADD_FAILURE() << "unexpected exception type: " << error.what();
    return {};
  }
  ADD_FAILURE() << "expected std::invalid_argument but no exception was thrown";
  return {};
}

TEST(OnnxBackendTest, SmokeTestAddBiasWithTwoOutputs)
{
  auto backend = rl_inference::createInferenceBackend("onnx");
  ASSERT_EQ(backend->name(), "onnx");
  ASSERT_NO_THROW(backend->load(kModelPath));

  EXPECT_EQ(backend->inputNames(), (std::vector<std::string>{"x"}));
  EXPECT_EQ(backend->outputNames(), (std::vector<std::string>{"y", "z"}));

  const rl_inference::InferenceResult result =
    backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f}));
  ASSERT_EQ(result.outputs.size(), 2u);

  const rl_inference::Tensor& add_output = result.outputs[0];
  EXPECT_EQ(add_output.name, "y");
  EXPECT_EQ(add_output.shape, (std::vector<int64_t>{1, 3}));
  ASSERT_EQ(add_output.data.size(), 3u);
  EXPECT_NEAR(add_output.data[0], 1.5f, 1e-7f);
  EXPECT_NEAR(add_output.data[1], 1.0f, 1e-7f);
  EXPECT_NEAR(add_output.data[2], 5.0f, 1e-7f);

  const rl_inference::Tensor& mul_output = result.outputs[1];
  EXPECT_EQ(mul_output.name, "z");
  EXPECT_EQ(mul_output.shape, (std::vector<int64_t>{1, 3}));
  ASSERT_EQ(mul_output.data.size(), 3u);
  EXPECT_NEAR(mul_output.data[0], 2.0f, 1e-7f);
  EXPECT_NEAR(mul_output.data[1], 6.0f, 1e-7f);
  EXPECT_NEAR(mul_output.data[2], 12.0f, 1e-7f);

  // Repeating the call must give identical results.
  const rl_inference::InferenceResult again =
    backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f}));
  ASSERT_EQ(again.outputs.size(), 2u);
  for (std::size_t o = 0; o < again.outputs.size(); ++o)
  {
    ASSERT_EQ(again.outputs[o].data.size(), result.outputs[o].data.size());
    for (std::size_t i = 0; i < again.outputs[o].data.size(); ++i)
    {
      EXPECT_EQ(again.outputs[o].data[i], result.outputs[o].data[i]);
    }
  }
}

TEST(OnnxBackendTest, NamedInputsAndPositionalFallback)
{
  auto backend = loadedOnnxBackend();
  const rl_inference::InferenceResult by_name =
    backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f}, "x"));
  ASSERT_EQ(by_name.outputs.size(), 2u);
  EXPECT_NEAR(by_name.outputs[0].data[0], 1.5f, 1e-7f);
  EXPECT_NEAR(by_name.outputs[0].data[2], 5.0f, 1e-7f);

  // A caller may attach an arbitrary label (e.g. "observations"): when the
  // names do not describe the model inputs, matching falls back to position.
  const rl_inference::InferenceResult labelled =
    backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f}, "observations"));
  ASSERT_EQ(labelled.outputs.size(), 2u);
  EXPECT_NEAR(labelled.outputs[0].data[0], 1.5f, 1e-7f);
  EXPECT_NEAR(labelled.outputs[0].data[2], 5.0f, 1e-7f);
}

TEST(OnnxBackendTest, MultiInputNameMatchingAndPositionalOrder)
{
  auto backend = rl_inference::createInferenceBackend("onnx");
  ASSERT_NO_THROW(backend->load(std::string(RL_INFERENCE_TEST_MODELS_DIR) + "/sub.onnx"));
  EXPECT_EQ(backend->inputNames(), (std::vector<std::string>{"x", "w"}));
  EXPECT_EQ(backend->outputNames(), (std::vector<std::string>{"y"}));

  rl_inference::Tensor x;
  x.shape = {1, 3};
  x.data = {10.0f, 20.0f, 30.0f};
  rl_inference::Tensor w;
  w.shape = {1, 3};
  w.data = {1.0f, 2.0f, 3.0f};

  // Positional: request[0] -> x, request[1] -> w, so y = x - w.
  rl_inference::InferenceRequest positional;
  positional.inputs = {x, w};
  const rl_inference::InferenceResult positional_result = backend->infer(positional);
  ASSERT_EQ(positional_result.outputs.size(), 1u);
  ASSERT_EQ(positional_result.outputs[0].data.size(), 3u);
  EXPECT_NEAR(positional_result.outputs[0].data[0], 9.0f, 1e-7f);
  EXPECT_NEAR(positional_result.outputs[0].data[1], 18.0f, 1e-7f);
  EXPECT_NEAR(positional_result.outputs[0].data[2], 27.0f, 1e-7f);

  // Named, different order: request[0] is "w" and request[1] is "x".  The
  // backend must route by name, so y is still x - w = {9, 18, 27} rather than
  // the positional w - x.
  rl_inference::Tensor w_named = w;
  w_named.name = "w";
  rl_inference::Tensor x_named = x;
  x_named.name = "x";
  rl_inference::InferenceRequest named;
  named.inputs = {w_named, x_named};
  const rl_inference::InferenceResult named_result = backend->infer(named);
  ASSERT_EQ(named_result.outputs.size(), 1u);
  ASSERT_EQ(named_result.outputs[0].data.size(), 3u);
  EXPECT_NEAR(named_result.outputs[0].data[0], 9.0f, 1e-7f);
  EXPECT_NEAR(named_result.outputs[0].data[1], 18.0f, 1e-7f);
  EXPECT_NEAR(named_result.outputs[0].data[2], 27.0f, 1e-7f);
}

TEST(OnnxBackendTest, RejectsIncompatibleInputShapes)
{
  auto backend = loadedOnnxBackend();

  for (const std::vector<int64_t>& bad_shape : {std::vector<int64_t>{2, 3},
                                                std::vector<int64_t>{1, 4},
                                                std::vector<int64_t>{3},
                                                std::vector<int64_t>{1, 3, 1}})
  {
    const std::size_t count = bad_shape.empty()
                                ? 1
                                : static_cast<std::size_t>(
                                    bad_shape[0] *
                                    (bad_shape.size() > 1 ? bad_shape[1] : 1));
    std::vector<float> data(count, 0.0f);
    SCOPED_TRACE(::testing::Message() << "shape size " << bad_shape.size());
    const std::string message =
      invalidArgumentMessage([&]() { (void)backend->infer(makeRequest(bad_shape, data)); });
    EXPECT_NE(message.find("expects shape"), std::string::npos) << message;
    EXPECT_NE(message.find("[1, 3]"), std::string::npos) << message;
  }

  // Data/shape mismatch is caught before ORT is called.
  const std::string mismatch =
    invalidArgumentMessage([&]() { (void)backend->infer(makeRequest({1, 3}, {1.0f, 2.0f})); });
  EXPECT_NE(mismatch.find("needs 3"), std::string::npos) << mismatch;

  // Wrong number of inputs.
  rl_inference::InferenceRequest two_inputs = makeRequest({1, 3}, {1.0f, 2.0f, 3.0f});
  two_inputs.inputs.push_back(two_inputs.inputs[0]);
  const std::string count_message =
    invalidArgumentMessage([&]() { (void)backend->infer(two_inputs); });
  EXPECT_NE(count_message.find("expects 1 input"), std::string::npos) << count_message;

  // Empty request.
  rl_inference::InferenceRequest empty_request;
  EXPECT_THROW((void)backend->infer(empty_request), std::invalid_argument);
}

TEST(OnnxBackendTest, InferBeforeLoadThrowsAndMissingModelHasContext)
{
  auto backend = rl_inference::createInferenceBackend("onnx");
  EXPECT_THROW((void)backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f})),
               std::runtime_error);

  const std::string missing_path = "/tmp/rl_inference_missing_model.onnx";
  try
  {
    backend->load(missing_path);
    FAIL() << "expected std::runtime_error";
  }
  catch (const std::runtime_error& error)
  {
    const std::string message = error.what();
    EXPECT_NE(message.find("onnx"), std::string::npos) << message;
    EXPECT_NE(message.find(missing_path), std::string::npos) << message;
  }
}

}  // namespace
