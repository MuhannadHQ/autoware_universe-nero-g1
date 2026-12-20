// Copyright 2022 TIER IV, Inc.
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

#ifndef AUTOWARE__LIDAR_CENTERPOINT__UTILS_HPP_
#define AUTOWARE__LIDAR_CENTERPOINT__UTILS_HPP_

#include <cstddef>
#include <stdexcept>

namespace autoware::lidar_centerpoint
{
struct Box3D
{
  // initializer not allowed for __shared__ variable
  int label;
  float score;
  float x;
  float y;
  float z;
  float length;
  float width;
  float height;
  float yaw;
  float vel_x;
  float vel_y;

  // variance
  float x_variance;
  float y_variance;
  float z_variance;
  float length_variance;
  float width_variance;
  float height_variance;
  float yaw_variance;
  float vel_x_variance;
  float vel_y_variance;
};

// cspell: ignore divup
// Inline (nerostation/repair 2026-12-20): the CUDA kernels in ${PROJECT_NAME}_cuda_lib call divup, which was defined only in
// ${PROJECT_NAME}_lib (utils.cpp); the CUDA library then carried an undefined symbol that only the sibling library resolved at
// load time, and the car's deploy check (every built library must resolve all its symbols) refused it. Same body as before.
inline std::size_t divup(const std::size_t a, const std::size_t b)
{
  if (a == 0) {
    throw std::runtime_error("A dividend of divup isn't positive.");
  }
  if (b == 0) {
    throw std::runtime_error("A divisor of divup isn't positive.");
  }

  return (a + b - 1) / b;
}

}  // namespace autoware::lidar_centerpoint

#endif  // AUTOWARE__LIDAR_CENTERPOINT__UTILS_HPP_
