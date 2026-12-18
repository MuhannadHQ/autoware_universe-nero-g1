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

#ifndef AUTOWARE__LIDAR_CENTERPOINT__POSTPROCESS__POSTPROCESS_KERNEL_HPP_
#define AUTOWARE__LIDAR_CENTERPOINT__POSTPROCESS__POSTPROCESS_KERNEL_HPP_

#include "autoware/lidar_centerpoint/centerpoint_config.hpp"
#include "autoware/lidar_centerpoint/cuda_utils.hpp"
#include "autoware/lidar_centerpoint/utils.hpp"
#include "cuda.h"
#include "cuda_runtime_api.h"

#include <vector>

namespace autoware::lidar_centerpoint
{
class PostProcessCUDA
{
public:
  explicit PostProcessCUDA(const CenterPointConfig & config);

  cudaError_t generateDetectedBoxes3D_launch(
    const float * out_heatmap, const float * out_offset, const float * out_z, const float * out_dim,
    const float * out_rot, const float * out_vel, std::vector<Box3D> & det_boxes3d,
    cudaStream_t stream);

private:
  CenterPointConfig config_;

  // [nero 2026-12-18 cpuopt] NERO_CP_POSTPROC_PERSIST: 0 stock; 1 the per-cell box grid (down_grid_y x down_grid_x boxes,
  // 18 MB for the car's 480 x 480 grid) and the yaw thresholds live in buffers allocated once instead of a
  // thrust::device_vector allocated, zero-filled and freed every frame (cudaMalloc + cudaFree: nvmap page zeroing and a
  // device-wide wait); 2 ("verify") run both, return the stock boxes, count frames whose boxes differ byte for byte.
  int nero_persist_{0};
  cuda::unique_ptr<Box3D[]> nero_boxes3d_d_{nullptr};
  cuda::unique_ptr<float[]> nero_yaw_norm_thresholds_d_{nullptr};
  std::size_t nero_frames_{0};
  std::size_t nero_mismatch_{0};
  cudaError_t generate_stock(
    const float * out_heatmap, const float * out_offset, const float * out_z, const float * out_dim,
    const float * out_rot, const float * out_vel, std::vector<Box3D> & det_boxes3d,
    cudaStream_t stream);
  cudaError_t generate_persist(
    const float * out_heatmap, const float * out_offset, const float * out_z, const float * out_dim,
    const float * out_rot, const float * out_vel, std::vector<Box3D> & det_boxes3d,
    cudaStream_t stream);
};

}  // namespace autoware::lidar_centerpoint

#endif  // AUTOWARE__LIDAR_CENTERPOINT__POSTPROCESS__POSTPROCESS_KERNEL_HPP_
