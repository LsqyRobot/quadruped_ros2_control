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

#include <algorithm>
#include <cstdint>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "rl_inference/inference_backend.hpp"

namespace
{

std::vector<std::string> expectedBackends()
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

std::string expectedAvailableText()
{
  const auto names = expectedBackends();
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

bool contains(const std::vector<std::string>& values, const std::string& value)
{
  return std::find(values.begin(), values.end(), value) != values.end();
}

// Returns the exception message, or an empty string when no exception of type E
// was thrown (and records a test failure).
template <typename E, typename Function>
std::string exceptionMessage(Function&& function)
{
  try
  {
    function();
  }
  catch (const E& error)
  {
    return error.what();
  }
  catch (const std::exception& error)
  {
    ADD_FAILURE() << "unexpected exception type: " << error.what();
    return {};
  }
  ADD_FAILURE() << "expected an exception but none was thrown";
  return {};
}

rl_inference::InferenceRequest oneInputRequest()
{
  rl_inference::Tensor tensor;
  tensor.shape = {1, 1};
  tensor.data = {0.0f};
  rl_inference::InferenceRequest request;
  request.inputs.push_back(tensor);
  return request;
}

TEST(TensorTest, ShapeAndDataHelpers)
{
  rl_inference::Tensor tensor;
  EXPECT_TRUE(tensor.empty());
  EXPECT_EQ(tensor.size(), 0u);
  EXPECT_EQ(tensor.numel(), 0);

  tensor.shape = {1, 2, 3};
  tensor.data.assign(6, 1.0f);
  EXPECT_FALSE(tensor.empty());
  EXPECT_EQ(tensor.size(), 6u);
  EXPECT_EQ(tensor.numel(), 6);

  // An empty shape denotes a flat 1-D tensor with data.size() elements.
  rl_inference::Tensor flat;
  flat.data = {1.0f, 2.0f, 3.0f};
  EXPECT_EQ(flat.numel(), 3);
}

TEST(FactoryTest, AvailableBackendsMatchBuildConfiguration)
{
  const auto available = rl_inference::availableInferenceBackends();
  const auto expected = expectedBackends();
  EXPECT_EQ(available, expected);

  std::vector<std::string> sorted = available;
  std::sort(sorted.begin(), sorted.end());
  EXPECT_EQ(std::unique(sorted.begin(), sorted.end()), sorted.end()) << "duplicate backend name";

  for (const auto& name : available)
  {
    ASSERT_FALSE(name.empty());
  }
  for (const auto& name : available)
  {
    EXPECT_TRUE(name == "torch" || name == "onnx" || name == "mnn") << "unexpected name: " << name;
  }
}

TEST(FactoryTest, CreatesEveryAvailableBackendUnloaded)
{
  const auto available = rl_inference::availableInferenceBackends();
  if (available.empty())
  {
    GTEST_SKIP() << "no inference backend was compiled into this build";
  }

  for (const auto& backend_name : available)
  {
    SCOPED_TRACE(backend_name);
    std::unique_ptr<rl_inference::InferenceBackend> backend;
    ASSERT_NO_THROW(backend = rl_inference::createInferenceBackend(backend_name));
    ASSERT_NE(backend, nullptr);
    EXPECT_EQ(backend->name(), backend_name);
    EXPECT_TRUE(backend->inputNames().empty());
    EXPECT_TRUE(backend->outputNames().empty());

    // A fresh instance is returned for every call.
    std::unique_ptr<rl_inference::InferenceBackend> other;
    ASSERT_NO_THROW(other = rl_inference::createInferenceBackend(backend_name));
    ASSERT_NE(other, nullptr);
    EXPECT_NE(backend.get(), other.get());

    // Calling infer() before load() is a clear runtime error.
    const std::string message = exceptionMessage<std::runtime_error>(
      [&]() { (void)backend->infer(oneInputRequest()); });
    EXPECT_NE(message.find("load()"), std::string::npos) << message;
    EXPECT_NE(message.find(backend_name), std::string::npos) << message;
  }
}

TEST(FactoryTest, UnknownBackendErrorNamesAvailableBackends)
{
  const std::string message = exceptionMessage<std::runtime_error>(
    []() { (void)rl_inference::createInferenceBackend("bogus_backend"); });
  EXPECT_NE(message.find("bogus_backend"), std::string::npos) << message;
  EXPECT_NE(message.find("unknown"), std::string::npos) << message;
  EXPECT_NE(message.find("Available backends: " + expectedAvailableText()), std::string::npos)
    << message;

  // Names are strictly lowercase.
  const std::string upper_message = exceptionMessage<std::runtime_error>(
    []() { (void)rl_inference::createInferenceBackend("TORCH"); });
  EXPECT_NE(upper_message.find("unknown"), std::string::npos) << upper_message;
  EXPECT_NE(upper_message.find("Available backends"), std::string::npos) << upper_message;
}

TEST(FactoryTest, DisabledBackendErrorNamesAvailableBackends)
{
  const auto available = rl_inference::availableInferenceBackends();
  bool checked_any = false;
  for (const std::string backend_name : {"torch", "onnx", "mnn"})
  {
    if (contains(available, backend_name))
    {
      continue;
    }
    checked_any = true;
    SCOPED_TRACE(backend_name);
    const std::string message = exceptionMessage<std::runtime_error>(
      [&]() { (void)rl_inference::createInferenceBackend(backend_name); });
    EXPECT_NE(message.find("'" + backend_name + "'"), std::string::npos) << message;
    EXPECT_NE(message.find("not available in this build"), std::string::npos) << message;
    EXPECT_NE(message.find("Available backends: " + expectedAvailableText()), std::string::npos)
      << message;
  }
  if (!checked_any)
  {
    GTEST_SKIP() << "all three backends are enabled; no disabled backend to exercise";
  }
}

TEST(FactoryTest, LoadMissingModelFailsWithBackendAndPathContext)
{
  const auto available = rl_inference::availableInferenceBackends();
  if (available.empty())
  {
    GTEST_SKIP() << "no inference backend was compiled into this build";
  }
  const std::string missing_path = "/tmp/rl_inference_test_does_not_exist/model.bin";

  for (const auto& backend_name : available)
  {
    SCOPED_TRACE(backend_name);
    std::unique_ptr<rl_inference::InferenceBackend> backend;
    ASSERT_NO_THROW(backend = rl_inference::createInferenceBackend(backend_name));

    const std::string message = exceptionMessage<std::runtime_error>(
      [&]() { backend->load(missing_path); });
    EXPECT_NE(message.find(backend_name), std::string::npos) << message;
    EXPECT_NE(message.find(missing_path), std::string::npos) << message;
    EXPECT_NE(message.find("failed to load"), std::string::npos) << message;

    // A failed load leaves the backend unloaded.
    EXPECT_TRUE(backend->inputNames().empty());
    EXPECT_TRUE(backend->outputNames().empty());
    const std::string infer_message = exceptionMessage<std::runtime_error>(
      [&]() { (void)backend->infer(oneInputRequest()); });
    EXPECT_NE(infer_message.find("load()"), std::string::npos) << infer_message;
  }
}

}  // namespace
