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

// add_bias.mnn: x[1,3] -> y = x + [0.5,-1,2].
const std::string kModelPath = std::string(RL_INFERENCE_TEST_MODELS_DIR) + "/add_bias.mnn";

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

std::unique_ptr<rl_inference::InferenceBackend> loadedMnnBackend()
{
  auto backend = rl_inference::createInferenceBackend("mnn");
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

TEST(MnnBackendTest, SmokeTestAddBias)
{
  auto backend = rl_inference::createInferenceBackend("mnn");
  ASSERT_EQ(backend->name(), "mnn");
  ASSERT_NO_THROW(backend->load(kModelPath));

  EXPECT_EQ(backend->inputNames(), (std::vector<std::string>{"x"}));
  EXPECT_EQ(backend->outputNames(), (std::vector<std::string>{"y"}));

  const rl_inference::InferenceResult result =
    backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f}));
  ASSERT_EQ(result.outputs.size(), 1u);
  const rl_inference::Tensor& output = result.outputs[0];
  EXPECT_EQ(output.name, "y");
  EXPECT_EQ(output.shape, (std::vector<int64_t>{1, 3}));
  ASSERT_EQ(output.data.size(), 3u);
  EXPECT_NEAR(output.data[0], 1.5f, 1e-6f);
  EXPECT_NEAR(output.data[1], 1.0f, 1e-6f);
  EXPECT_NEAR(output.data[2], 5.0f, 1e-6f);

  // Repeating the call must give identical results.
  const rl_inference::InferenceResult again =
    backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f}));
  ASSERT_EQ(again.outputs.size(), 1u);
  ASSERT_EQ(again.outputs[0].data.size(), output.data.size());
  for (std::size_t i = 0; i < output.data.size(); ++i)
  {
    EXPECT_EQ(again.outputs[0].data[i], output.data[i]);
  }
}

TEST(MnnBackendTest, NamedInputsAndPositionalFallback)
{
  auto backend = loadedMnnBackend();
  const rl_inference::InferenceResult by_name =
    backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f}, "x"));
  ASSERT_EQ(by_name.outputs.size(), 1u);
  EXPECT_NEAR(by_name.outputs[0].data[0], 1.5f, 1e-6f);

  // A caller may attach an arbitrary label (e.g. "observations"): when the
  // names do not describe the model inputs, matching falls back to position.
  const rl_inference::InferenceResult labelled =
    backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f}, "observations"));
  ASSERT_EQ(labelled.outputs.size(), 1u);
  EXPECT_NEAR(labelled.outputs[0].data[0], 1.5f, 1e-6f);
}

TEST(MnnBackendTest, RejectsIncompatibleInputShapes)
{
  auto backend = loadedMnnBackend();

  const std::string wrong_shape =
    invalidArgumentMessage([&]() {
      (void)backend->infer(makeRequest({2, 3}, {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f}));
    });
  EXPECT_NE(wrong_shape.find("expects shape [1, 3]"), std::string::npos) << wrong_shape;

  const std::string wrong_rank =
    invalidArgumentMessage([&]() { (void)backend->infer(makeRequest({3}, {1.0f, 2.0f, 3.0f})); });
  EXPECT_NE(wrong_rank.find("expects shape [1, 3]"), std::string::npos) << wrong_rank;

  const std::string mismatch =
    invalidArgumentMessage([&]() { (void)backend->infer(makeRequest({1, 3}, {1.0f, 2.0f})); });
  EXPECT_NE(mismatch.find("needs 3"), std::string::npos) << mismatch;

  rl_inference::InferenceRequest two_inputs = makeRequest({1, 3}, {1.0f, 2.0f, 3.0f});
  two_inputs.inputs.push_back(two_inputs.inputs[0]);
  const std::string count_message =
    invalidArgumentMessage([&]() { (void)backend->infer(two_inputs); });
  EXPECT_NE(count_message.find("expects 1 input"), std::string::npos) << count_message;

  rl_inference::InferenceRequest empty_request;
  EXPECT_THROW((void)backend->infer(empty_request), std::invalid_argument);
}

TEST(MnnBackendTest, InferBeforeLoadThrowsAndMissingModelHasContext)
{
  auto backend = rl_inference::createInferenceBackend("mnn");
  EXPECT_THROW((void)backend->infer(makeRequest({1, 3}, {1.0f, 2.0f, 3.0f})),
               std::runtime_error);

  const std::string missing_path = "/tmp/rl_inference_missing_model.mnn";
  try
  {
    backend->load(missing_path);
    FAIL() << "expected std::runtime_error";
  }
  catch (const std::runtime_error& error)
  {
    const std::string message = error.what();
    EXPECT_NE(message.find("mnn"), std::string::npos) << message;
    EXPECT_NE(message.find(missing_path), std::string::npos) << message;
  }
}

}  // namespace
