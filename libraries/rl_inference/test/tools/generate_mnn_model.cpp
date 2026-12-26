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

// Generate the tiny MNN model used by the rl_inference MNN smoke test:
//
//   input  x : float32[1, 3]
//   output y = x + [0.5, -1.0, 2.0] : float32[1, 3]
//
// Build (MNN_ROOT=/home/lsqy_robot/quadruped_deps/mnn):
//   g++ -std=c++17 -I$MNN_ROOT/include generate_mnn_model.cpp \
//       -L$MNN_ROOT/lib -lMNN -pthread -ldl -Wl,-rpath,$MNN_ROOT/lib \
//       -o /tmp/generate_mnn_model
//   /tmp/generate_mnn_model ../models/add_bias.mnn

#include <MNN/expr/Expr.hpp>
#include <MNN/expr/ExprCreator.hpp>
#include <MNN/expr/MathOp.hpp>
#include <MNN/expr/NeuralNetWorkOp.hpp>

#include <iostream>
#include <vector>

int main(int argc, char** argv)
{
  if (argc != 2)
  {
    std::cerr << "usage: " << argv[0] << " <output.mnn>" << std::endl;
    return 1;
  }

  using namespace MNN::Express;

  auto input = _Input({1, 3}, NCHW, halide_type_of<float>());
  input->setName("x");

  const std::vector<float> bias_values{0.5f, -1.0f, 2.0f};
  auto bias = _Const(bias_values.data(), {1, 3}, NCHW, halide_type_of<float>());
  auto output = _Add(input, bias);
  output->setName("y");

  Variable::save({output}, argv[1]);
  std::cout << "wrote " << argv[1] << std::endl;
  return 0;
}
