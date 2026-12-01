// [nero cpu1130] camera0 rectification on the Orin GPU, bit-identical to cvtColor(COLOR_YUV2BGR_UYVY) + remap(CV_16SC2, INTER_LINEAR,
// BORDER_CONSTANT 0) of OpenCV 4.5.4. See camera0_rect_gpu.hpp. The formulas below are copied from the OpenCV 4.5.4 sources:
//   modules/imgproc/src/color_yuv.simd.hpp  uvToRGBuv / yRGBuvToRGBA (scalar and SIMD paths give the same integers)
//   modules/imgproc/src/imgwarp.cpp         initInterTab2D, remapBilinear<FixedPtCast<int, uchar, 15>, RemapVec_8u, short>
#include "camera0_rect_gpu.hpp"

#include <cuda_runtime.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace autoware::nero_camera0_rect
{
namespace
{
constexpr int kTabSize = 32;            // INTER_TAB_SIZE
constexpr int kTabSize2 = kTabSize * kTabSize;
constexpr int kCoefBits = 15;           // INTER_REMAP_COEF_BITS
constexpr int kCoefScale = 1 << kCoefBits;

// ITUR_BT_601 (color_yuv.simd.hpp)
constexpr int kCY = 1220542, kCUB = 2116026, kCUG = -409993, kCVG = -852492, kCVR = 1673527, kShift = 20;

__device__ __forceinline__ int clamp_u8(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }

// one UYVY pixel -> b, g, r exactly as cvtYuv42xxp2RGB8 (uvToRGBuv + yRGBuvToRGBA)
__device__ __forceinline__ void yuv_to_bgr(int u, int yv, int v, int & b, int & g, int & r)
{
  const int uu = u - 128, vv = v - 128;
  const int ruv = (1 << (kShift - 1)) + kCVR * vv;
  const int guv = (1 << (kShift - 1)) + kCVG * vv + kCUG * uu;
  const int buv = (1 << (kShift - 1)) + kCUB * uu;
  const int y = max(0, yv - 16) * kCY;
  r = clamp_u8((y + ruv) >> kShift);
  g = clamp_u8((y + guv) >> kShift);
  b = clamp_u8((y + buv) >> kShift);
}

template <bool kAligned>
__device__ __forceinline__ void fetch_bgr(const uint8_t * __restrict__ src, int sstep, int px, int py, int & b, int & g, int & r)
{
  const uint8_t * q = src + static_cast<size_t>(py) * sstep + (px >> 1) * 4;   // macro pixel U Y0 V Y1
  if (kAligned) {
    const uchar4 m = __ldg(reinterpret_cast<const uchar4 *>(q));
    yuv_to_bgr(m.x, (px & 1) ? m.w : m.y, m.z, b, g, r);
  } else {
    yuv_to_bgr(q[0], q[1 + (px & 1) * 2], q[2], b, g, r);
  }
}

// remapBilinear: D = saturate((sum_k S_k * w_k + 2^14) >> 15); a neighbour outside the image reads cval = 0 (BORDER_CONSTANT,
// borderInterpolate -> -1); a pixel with all four outside is cval = 0, which the same sum gives too.
template <bool kAligned>
__global__ void rect_uyvy_kernel(
  const uint8_t * __restrict__ src, int sstep, int sw, int sh, const short2 * __restrict__ map1, const uint16_t * __restrict__ map2,
  const short4 * __restrict__ wtab, uint8_t * __restrict__ dst, int dstep, int ow, int oh)
{
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= ow || y >= oh) return;
  const int i = y * ow + x;
  const short2 p = map1[i];
  const short4 w = __ldg(&wtab[map2[i] & (kTabSize2 - 1)]);
  const int sx = p.x, sy = p.y;
  int ab = 1 << (kCoefBits - 1), ag = ab, ar = ab;   // FixedPtCast DELTA
  int b, g, r;
  const bool x0 = static_cast<unsigned>(sx) < static_cast<unsigned>(sw), x1 = static_cast<unsigned>(sx + 1) < static_cast<unsigned>(sw);
  const bool y0 = static_cast<unsigned>(sy) < static_cast<unsigned>(sh), y1 = static_cast<unsigned>(sy + 1) < static_cast<unsigned>(sh);
  if (x0 && y0) { fetch_bgr<kAligned>(src, sstep, sx, sy, b, g, r);         ab += b * w.x; ag += g * w.x; ar += r * w.x; }
  if (x1 && y0) { fetch_bgr<kAligned>(src, sstep, sx + 1, sy, b, g, r);     ab += b * w.y; ag += g * w.y; ar += r * w.y; }
  if (x0 && y1) { fetch_bgr<kAligned>(src, sstep, sx, sy + 1, b, g, r);     ab += b * w.z; ag += g * w.z; ar += r * w.z; }
  if (x1 && y1) { fetch_bgr<kAligned>(src, sstep, sx + 1, sy + 1, b, g, r); ab += b * w.w; ag += g * w.w; ar += r * w.w; }
  uint8_t * d = dst + static_cast<size_t>(y) * dstep + x * 3;
  d[0] = static_cast<uint8_t>(clamp_u8(ab >> kCoefBits));
  d[1] = static_cast<uint8_t>(clamp_u8(ag >> kCoefBits));
  d[2] = static_cast<uint8_t>(clamp_u8(ar >> kCoefBits));
}

short saturate_short(float v)
{
  const int iv = static_cast<int>(std::lrint(v));   // cvRound (round half to even)
  return static_cast<short>(iv < -32768 ? -32768 : (iv > 32767 ? 32767 : iv));
}
}  // namespace

void build_opencv_bilinear_tab(int16_t out[1024 * 4])
{
  // initInterTab2D(INTER_LINEAR, true), line by line; its min/max search after a rounding miss reads up to 3 shorts past the entry
  // (the next entry, still 0 while the table is built in order), hence the zero padding
  std::vector<short> buf((kTabSize2 + 2) * 4, 0);
  float tab1d[2 * kTabSize];
  const float scale = 1.f / kTabSize;
  for (int i = 0; i < kTabSize; i++) {
    tab1d[2 * i] = 1.f - i * scale;
    tab1d[2 * i + 1] = i * scale;
  }
  const int ksize = 2;
  short * itab = buf.data();
  for (int i = 0; i < kTabSize; i++) {
    for (int j = 0; j < kTabSize; j++, itab += ksize * ksize) {
      int isum = 0;
      for (int k1 = 0; k1 < ksize; k1++) {
        const float vy = tab1d[i * ksize + k1];
        for (int k2 = 0; k2 < ksize; k2++) {
          const float v = vy * tab1d[j * ksize + k2];
          isum += itab[k1 * ksize + k2] = saturate_short(v * kCoefScale);
        }
      }
      if (isum != kCoefScale) {
        const int diff = isum - kCoefScale;
        const int ksize2 = ksize / 2;
        int Mk1 = ksize2, Mk2 = ksize2, mk1 = ksize2, mk2 = ksize2;
        for (int k1 = ksize2; k1 < ksize2 + 2; k1++) {
          for (int k2 = ksize2; k2 < ksize2 + 2; k2++) {
            if (itab[k1 * ksize + k2] < itab[mk1 * ksize + mk2]) {
              mk1 = k1, mk2 = k2;
            } else if (itab[k1 * ksize + k2] > itab[Mk1 * ksize + Mk2]) {
              Mk1 = k1, Mk2 = k2;
            }
          }
        }
        if (diff < 0) {
          itab[Mk1 * ksize + Mk2] = static_cast<short>(itab[Mk1 * ksize + Mk2] - diff);
        } else {
          itab[mk1 * ksize + mk2] = static_cast<short>(itab[mk1 * ksize + mk2] - diff);
        }
      }
    }
  }
  std::memcpy(out, buf.data(), kTabSize2 * 4 * sizeof(short));
}

struct Camera0RectGpu::Impl
{
  int ow{0}, oh{0}, in_w{0}, in_h{0};
  short2 * d_map1{nullptr};
  uint16_t * d_map2{nullptr};
  short4 * d_wtab{nullptr};
  // the message buffers are pageable and the Orin GPU cannot read pageable memory (cudaDevAttrPageableMemoryAccess 0): the frame is
  // copied into a pinned buffer that the kernel reads in place (one DRAM, I/O coherent: no device copy), and the kernel writes a pinned
  // output that is copied into the message. Measured on the car (11-30) against pinned + device copies, cudaMemcpy from/to the
  // pageable buffers and cudaHostRegister of the message buffer: this is the lowest CPU (1.2 vs 1.4 / 1.5 / 1.9 ms per frame).
  uint8_t * h_in{nullptr};
  uint8_t * d_in_view{nullptr};
  uint8_t * h_out{nullptr};
  uint8_t * d_out_view{nullptr};
  cudaStream_t stream{nullptr};
  cudaEvent_t ev0{nullptr}, ev1{nullptr}, ev_done{nullptr};

  ~Impl()
  {
    if (ev0) cudaEventDestroy(ev0);
    if (ev1) cudaEventDestroy(ev1);
    if (ev_done) cudaEventDestroy(ev_done);
    if (stream) cudaStreamDestroy(stream);
    cudaFree(d_map1);
    cudaFree(d_map2);
    cudaFree(d_wtab);
    if (h_in) cudaFreeHost(h_in);
    if (h_out) cudaFreeHost(h_out);
  }
};

Camera0RectGpu::Camera0RectGpu(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
Camera0RectGpu::~Camera0RectGpu() = default;

#define NERO_CUDA_TRY(x)                                                   \
  do {                                                                     \
    const cudaError_t e_ = (x);                                            \
    if (e_ != cudaSuccess) {                                               \
      err = std::string(#x) + ": " + cudaGetErrorString(e_);               \
      return {};                                                           \
    }                                                                      \
  } while (0)

std::unique_ptr<Camera0RectGpu> Camera0RectGpu::create(
  const int16_t * map1, const uint16_t * map2, int ow, int oh, int in_w, int in_h, std::string & err)
{
  int n = 0;
  NERO_CUDA_TRY(cudaGetDeviceCount(&n));
  if (n < 1) {
    err = "no CUDA device";
    return {};
  }
  auto im = std::make_unique<Impl>();
  im->ow = ow, im->oh = oh, im->in_w = in_w, im->in_h = in_h;
  NERO_CUDA_TRY(cudaStreamCreateWithFlags(&im->stream, cudaStreamNonBlocking));
  NERO_CUDA_TRY(cudaEventCreate(&im->ev0));
  NERO_CUDA_TRY(cudaEventCreate(&im->ev1));
  // blocking sync: the waiting thread sleeps instead of spinning on a core
  NERO_CUDA_TRY(cudaEventCreateWithFlags(&im->ev_done, cudaEventBlockingSync | cudaEventDisableTiming));
  const size_t npx = static_cast<size_t>(ow) * oh;
  NERO_CUDA_TRY(cudaMalloc(&im->d_map1, npx * sizeof(short2)));
  NERO_CUDA_TRY(cudaMalloc(&im->d_map2, npx * sizeof(uint16_t)));
  NERO_CUDA_TRY(cudaMalloc(&im->d_wtab, kTabSize2 * sizeof(short4)));
  NERO_CUDA_TRY(cudaMemcpy(im->d_map1, map1, npx * sizeof(short2), cudaMemcpyHostToDevice));
  NERO_CUDA_TRY(cudaMemcpy(im->d_map2, map2, npx * sizeof(uint16_t), cudaMemcpyHostToDevice));
  std::vector<int16_t> tab(kTabSize2 * 4);
  build_opencv_bilinear_tab(tab.data());
  NERO_CUDA_TRY(cudaMemcpy(im->d_wtab, tab.data(), tab.size() * sizeof(int16_t), cudaMemcpyHostToDevice));
  const size_t in_bytes = static_cast<size_t>(in_w) * in_h * 2, out_bytes = npx * 3;
  NERO_CUDA_TRY(cudaHostAlloc(&im->h_in, in_bytes, cudaHostAllocMapped));
  NERO_CUDA_TRY(cudaHostGetDevicePointer(reinterpret_cast<void **>(&im->d_in_view), im->h_in, 0));
  NERO_CUDA_TRY(cudaHostAlloc(&im->h_out, out_bytes, cudaHostAllocMapped));
  NERO_CUDA_TRY(cudaHostGetDevicePointer(reinterpret_cast<void **>(&im->d_out_view), im->h_out, 0));
  return std::unique_ptr<Camera0RectGpu>(new Camera0RectGpu(std::move(im)));
}

#undef NERO_CUDA_TRY
#define NERO_CUDA_TRY(x)                                                   \
  do {                                                                     \
    const cudaError_t e_ = (x);                                            \
    if (e_ != cudaSuccess) {                                               \
      err = std::string(#x) + ": " + cudaGetErrorString(e_);               \
      return false;                                                        \
    }                                                                      \
  } while (0)

bool Camera0RectGpu::rect_uyvy(
  const uint8_t * src, size_t src_step, int w, int h, uint8_t * dst, size_t dst_step, float * gpu_ms, std::string & err)
{
  Impl & im = *impl_;
  if (w != im.in_w || h != im.in_h) {
    err = "frame size differs from the configured fisheye size";
    return false;
  }
  const size_t row = static_cast<size_t>(w) * 2, out_row = static_cast<size_t>(im.ow) * 3;
  // 1) the frame into the pinned buffer (one memcpy when the rows are contiguous)
  if (src_step == row) {
    std::memcpy(im.h_in, src, row * h);
  } else {
    for (int y = 0; y < h; ++y) std::memcpy(im.h_in + y * row, src + y * src_step, row);
  }
  // 2) one kernel: 4 source pixels converted + blended per output pixel
  NERO_CUDA_TRY(cudaEventRecord(im.ev0, im.stream));
  const dim3 blk(32, 8), grd((im.ow + 31) / 32, (im.oh + 7) / 8);
  rect_uyvy_kernel<true><<<grd, blk, 0, im.stream>>>(
    im.d_in_view, static_cast<int>(row), w, h, im.d_map1, im.d_map2, im.d_wtab, im.d_out_view, static_cast<int>(out_row), im.ow, im.oh);
  NERO_CUDA_TRY(cudaGetLastError());
  NERO_CUDA_TRY(cudaEventRecord(im.ev1, im.stream));
  NERO_CUDA_TRY(cudaEventRecord(im.ev_done, im.stream));
  NERO_CUDA_TRY(cudaEventSynchronize(im.ev_done));   // sleeps (cudaEventBlockingSync), no spinning core
  if (gpu_ms) {
    float ms = 0.f;
    NERO_CUDA_TRY(cudaEventElapsedTime(&ms, im.ev0, im.ev1));
    *gpu_ms = ms;
  }
  // 3) the pinned result into the message buffer
  if (dst_step == out_row) {
    std::memcpy(dst, im.h_out, out_row * im.oh);
  } else {
    for (int y = 0; y < im.oh; ++y) std::memcpy(dst + y * dst_step, im.h_out + y * out_row, out_row);
  }
  return true;
}
}  // namespace autoware::nero_camera0_rect
