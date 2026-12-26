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

#include <torch/script.h>
#include <torch/torch.h>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rl_inference/inference_backend.hpp"

namespace
{

const std::string kHimlocoModel = RL_INFERENCE_TEST_HIMLOCO_MODEL;

bool himlocoModelExists()
{
  std::ifstream stream(kHimlocoModel);
  return stream.good();
}

rl_inference::InferenceRequest makeRequest(const std::vector<float>& data)
{
  rl_inference::Tensor tensor;
  tensor.name = "obs_history";
  tensor.shape = {1, static_cast<int64_t>(data.size())};
  tensor.data = data;
  rl_inference::InferenceRequest request;
  request.inputs.push_back(std::move(tensor));
  return request;
}

std::vector<float> zeroObservation()
{
  return std::vector<float>(270, 0.0f);
}

std::vector<float> varyingObservation()
{
  std::vector<float> data(270);
  for (std::size_t i = 0; i < data.size(); ++i)
  {
    data[i] = 0.01f * static_cast<float>(static_cast<int>(i % 17) - 8);
  }
  return data;
}

std::vector<float> directTorchForward(const std::vector<float>& data)
{
  torch::NoGradGuard no_grad;
  auto module = torch::jit::load(kHimlocoModel);
  module.eval();
  torch::Tensor input = torch::from_blob(const_cast<float*>(data.data()),
                                         {1, static_cast<int64_t>(data.size())},
                                         torch::TensorOptions().dtype(torch::kFloat32))
                            .clone();
  std::vector<torch::jit::IValue> inputs;
  inputs.emplace_back(std::move(input));
  torch::Tensor output = module.forward(std::move(inputs)).toTensor().to(torch::kCPU).contiguous();
  const float* values = output.data_ptr<float>();
  return std::vector<float>(values, values + output.numel());
}

std::unique_ptr<rl_inference::InferenceBackend> loadedTorchBackend()
{
  auto backend = rl_inference::createInferenceBackend("torch");
  backend->load(kHimlocoModel);
  return backend;
}

constexpr float kTolerance = 1e-6f;

TEST(TorchBackendTest, LoadsHimlocoAndMatchesDirectTorchScript)
{
  if (!himlocoModelExists())
  {
    GTEST_SKIP() << "himloco.pt not found at " << kHimlocoModel;
  }

  auto backend = rl_inference::createInferenceBackend("torch");
  ASSERT_EQ(backend->name(), "torch");
  ASSERT_NO_THROW(backend->load(kHimlocoModel));

  const auto input_names = backend->inputNames();
  ASSERT_EQ(input_names.size(), 1u);
  EXPECT_EQ(input_names[0], "obs_history");
  const auto output_names = backend->outputNames();
  ASSERT_EQ(output_names.size(), 1u);
  EXPECT_EQ(output_names[0], "output_0");

  for (const std::vector<float>& observation : {zeroObservation(), varyingObservation()})
  {
    const rl_inference::InferenceResult result = backend->infer(makeRequest(observation));
    ASSERT_EQ(result.outputs.size(), 1u);
    const rl_inference::Tensor& output = result.outputs[0];
    EXPECT_EQ(output.name, "output_0");
    EXPECT_EQ(output.shape, (std::vector<int64_t>{1, 12}));
    ASSERT_EQ(output.data.size(), 12u);
    for (const float value : output.data)
    {
      EXPECT_TRUE(std::isfinite(value)) << value;
    }

    const std::vector<float> reference = directTorchForward(observation);
    ASSERT_EQ(reference.size(), output.data.size());
    for (std::size_t i = 0; i < output.data.size(); ++i)
    {
      EXPECT_NEAR(output.data[i], reference[i], kTolerance) << "output index " << i;
    }
  }
}

TEST(TorchBackendTest, RepeatedInferenceIsDeterministic)
{
  if (!himlocoModelExists())
  {
    GTEST_SKIP() << "himloco.pt not found at " << kHimlocoModel;
  }
  auto backend = loadedTorchBackend();
  const rl_inference::InferenceRequest request = makeRequest(varyingObservation());
  const auto first = backend->infer(request);
  const auto second = backend->infer(request);
  ASSERT_EQ(first.outputs.size(), 1u);
  ASSERT_EQ(second.outputs.size(), 1u);
  EXPECT_EQ(first.outputs[0].shape, second.outputs[0].shape);
  ASSERT_EQ(first.outputs[0].data.size(), second.outputs[0].data.size());
  for (std::size_t i = 0; i < first.outputs[0].data.size(); ++i)
  {
    EXPECT_EQ(first.outputs[0].data[i], second.outputs[0].data[i]) << "output index " << i;
  }
}

TEST(TorchBackendTest, MalformedRequestsAreRejected)
{
  if (!himlocoModelExists())
  {
    GTEST_SKIP() << "himloco.pt not found at " << kHimlocoModel;
  }
  auto backend = loadedTorchBackend();

  // Shape/data mismatch (shape says 270 values, data has 269).
  rl_inference::InferenceRequest bad_data;
  rl_inference::Tensor tensor;
  tensor.name = "obs_history";
  tensor.shape = {1, 270};
  tensor.data.assign(269, 0.0f);
  bad_data.inputs.push_back(tensor);
  try
  {
    (void)backend->infer(bad_data);
    FAIL() << "expected std::invalid_argument";
  }
  catch (const std::invalid_argument& error)
  {
    EXPECT_NE(std::string(error.what()).find("270"), std::string::npos) << error.what();
    EXPECT_NE(std::string(error.what()).find("269"), std::string::npos) << error.what();
  }

  // Negative dimensions are rejected.
  rl_inference::InferenceRequest negative_shape = makeRequest(zeroObservation());
  negative_shape.inputs[0].shape = {1, -270};
  EXPECT_THROW((void)backend->infer(negative_shape), std::invalid_argument);

  // No inputs at all.
  rl_inference::InferenceRequest empty_request;
  EXPECT_THROW((void)backend->infer(empty_request), std::invalid_argument);
}

TEST(TorchBackendTest, ReloadingReplacesTheModel)
{
  if (!himlocoModelExists())
  {
    GTEST_SKIP() << "himloco.pt not found at " << kHimlocoModel;
  }
  auto backend = rl_inference::createInferenceBackend("torch");
  ASSERT_NO_THROW(backend->load(kHimlocoModel));
  ASSERT_NO_THROW(backend->load(kHimlocoModel));
  EXPECT_EQ(backend->inputNames(), (std::vector<std::string>{"obs_history"}));
  const auto result = backend->infer(makeRequest(zeroObservation()));
  ASSERT_EQ(result.outputs.size(), 1u);
  EXPECT_EQ(result.outputs[0].shape, (std::vector<int64_t>{1, 12}));
}

TEST(TorchBackendTest, MultiOutputTupleAndListModelsAreSupported)
{
  const std::string tuple_path = ::testing::TempDir() + "rl_inference_multi_tuple.pt";
  const std::string list_path = ::testing::TempDir() + "rl_inference_multi_list.pt";

  // Build tiny multi-output TorchScript modules at test time so no extra
  // binary asset is needed:
  //   tuple: return x + 1.0, x * 2.0
  //   list : return [x + 1.0, x * 2.0]
  {
    torch::jit::Module module("RlInferenceMultiTuple");
    module.define(R"JIT(
      def forward(self, x):
        return x + 1.0, x * 2.0
    )JIT");
    module.save(tuple_path);
  }
  {
    torch::jit::Module module("RlInferenceMultiList");
    module.define(R"JIT(
      def forward(self, x):
        return [x + 1.0, x * 2.0]
    )JIT");
    module.save(list_path);
  }

  rl_inference::InferenceRequest request;
  rl_inference::Tensor input;
  input.shape = {1, 3};
  input.data = {1.0f, 2.0f, 3.0f};
  request.inputs.push_back(input);

  const std::vector<float> expected_first{2.0f, 3.0f, 4.0f};
  const std::vector<float> expected_second{2.0f, 4.0f, 6.0f};

  auto tuple_backend = rl_inference::createInferenceBackend("torch");
  ASSERT_NO_THROW(tuple_backend->load(tuple_path));
  EXPECT_EQ(tuple_backend->outputNames(),
            (std::vector<std::string>{"output_0", "output_1"}));
  const rl_inference::InferenceResult tuple_result = tuple_backend->infer(request);
  ASSERT_EQ(tuple_result.outputs.size(), 2u);
  EXPECT_EQ(tuple_result.outputs[0].shape, (std::vector<int64_t>{1, 3}));
  EXPECT_EQ(tuple_result.outputs[1].shape, (std::vector<int64_t>{1, 3}));
  for (std::size_t i = 0; i < 3; ++i)
  {
    EXPECT_NEAR(tuple_result.outputs[0].data[i], expected_first[i], 1e-6f);
    EXPECT_NEAR(tuple_result.outputs[1].data[i], expected_second[i], 1e-6f);
  }

  // Tensor[] has a dynamic element count, so outputNames() starts with one
  // placeholder from the return type and grows to match the first inference.
  auto list_backend = rl_inference::createInferenceBackend("torch");
  ASSERT_NO_THROW(list_backend->load(list_path));
  EXPECT_EQ(list_backend->outputNames(), (std::vector<std::string>{"output_0"}));
  const rl_inference::InferenceResult list_result = list_backend->infer(request);
  ASSERT_EQ(list_result.outputs.size(), 2u);
  EXPECT_EQ(list_backend->outputNames(),
            (std::vector<std::string>{"output_0", "output_1"}));
  EXPECT_EQ(list_result.outputs[0].name, "output_0");
  EXPECT_EQ(list_result.outputs[1].name, "output_1");
  for (std::size_t i = 0; i < 3; ++i)
  {
    EXPECT_NEAR(list_result.outputs[0].data[i], expected_first[i], 1e-6f);
    EXPECT_NEAR(list_result.outputs[1].data[i], expected_second[i], 1e-6f);
  }
}

}  // namespace
