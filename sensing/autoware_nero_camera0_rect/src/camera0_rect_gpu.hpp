// [nero cpu1130] camera0 rectification on the Orin GPU, bit-identical to the CPU path
//   cv::cvtColor(uyvy, bgr, cv::COLOR_YUV2BGR_UYVY);
//   cv::remap(bgr, out, map1 (CV_16SC2), map2 (CV_16UC1), cv::INTER_LINEAR, cv::BORDER_CONSTANT /* 0 */);
// of OpenCV 4.5.4 (Ubuntu libopencv-imgproc4.5d): both steps are integer fixed point for 8-bit images, and one CUDA kernel does them
// fused, per output pixel, with the same integer arithmetic (ITUR_BT_601 coefficients >> 20, the 32x32 bilinear weight table of
// initInterTab2D with its rounding fix-up, (sum + 2^14) >> 15, out-of-image neighbours = 0). Only the 4 source pixels each output
// pixel reads are converted: the full-frame BGR image is never made. No CUDA type in this header (the node stays plain C++).
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace autoware::nero_camera0_rect
{
class Camera0RectGpu
{
public:
  // map1: ow*oh (x, y) int16 pairs (CV_16SC2, rows contiguous); map2: ow*oh uint16 (CV_16UC1) = the convertMaps() output.
  // Returns nullptr (and err) when there is no usable CUDA device.
  static std::unique_ptr<Camera0RectGpu> create(
    const int16_t * map1, const uint16_t * map2, int ow, int oh, int in_w, int in_h, std::string & err);
  ~Camera0RectGpu();

  // UYVY ("yuv422") frame -> bgr8 ow x oh into dst (dst_step bytes per row). gpu_ms (optional) = kernel time.
  // false (and err) on a CUDA error or a frame size other than the one given to create(): the caller uses the CPU path.
  bool rect_uyvy(
    const uint8_t * src, size_t src_step, int w, int h, uint8_t * dst, size_t dst_step, float * gpu_ms, std::string & err);

  struct Impl;

private:
  explicit Camera0RectGpu(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

// the bilinear weight table exactly as OpenCV 4.5.4 initInterTab2D(INTER_LINEAR, fixpt = true) builds it: 1024 entries x 4 shorts
void build_opencv_bilinear_tab(int16_t out[1024 * 4]);
}  // namespace autoware::nero_camera0_rect
