#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "../../modules/video/image_convert.h"

using rc::video_stream::PixelLayout;
using rc::video_stream::RgbScaler;

namespace {

int channels(PixelLayout l)
{
  switch (l) {
    case PixelLayout::MONO: return 1;
    case PixelLayout::MONO16: return 2;
    case PixelLayout::RGBA:
    case PixelLayout::BGRA: return 4;
    default: return 3;
  }
}

// 8-bit weights: up to 2 levels of difference on noise; the former per-pixel double implementation of VideoSourceRelay.
void reference(const std::vector<uint8_t> &src, int sw, int sh, size_t step, PixelLayout l,
  std::vector<uint8_t> &dst, int dw, int dh)
{
  const int stride = channels(l);
  dst.assign(static_cast<size_t>(dw) * dh * 3, 0);
  const double sx = (dw > 1 && sw > 1) ? static_cast<double>(sw - 1) / (dw - 1) : 0.0;
  const double sy = (dh > 1 && sh > 1) ? static_cast<double>(sh - 1) / (dh - 1) : 0.0;
  auto px = [&](int x, int y, uint8_t *rgb) {
      const uint8_t *p = src.data() + static_cast<size_t>(y) * step + static_cast<size_t>(x) * stride;
      switch (l) {
        case PixelLayout::MONO: rgb[0] = rgb[1] = rgb[2] = p[0]; break;
        case PixelLayout::MONO16: rgb[0] = rgb[1] = rgb[2] = p[1]; break;
        case PixelLayout::BGR:
        case PixelLayout::BGRA: rgb[0] = p[2]; rgb[1] = p[1]; rgb[2] = p[0]; break;
        default: rgb[0] = p[0]; rgb[1] = p[1]; rgb[2] = p[2];
      }
    };
  for (int y = 0; y < dh; ++y) {
    const double fy = sy * y;
    const int y0 = static_cast<int>(fy), y1 = std::min(y0 + 1, sh - 1);
    const double wy = fy - y0;
    for (int x = 0; x < dw; ++x) {
      const double fx = sx * x;
      const int x0 = static_cast<int>(fx), x1 = std::min(x0 + 1, sw - 1);
      const double wx = fx - x0;
      uint8_t a[3], b[3], c[3], d[3];
      px(x0, y0, a); px(x1, y0, b); px(x0, y1, c); px(x1, y1, d);
      for (int k = 0; k < 3; ++k) {
        const double top = (1 - wx) * a[k] + wx * b[k], bot = (1 - wx) * c[k] + wx * d[k];
        dst[(static_cast<size_t>(y) * dw + x) * 3 + k] =
          static_cast<uint8_t>(std::clamp((1 - wy) * top + wy * bot, 0.0, 255.0));
      }
    }
  }
}

}  // namespace

TEST(ImageConvert, MatchesReferenceWithinTwoLevels)
{
  std::mt19937 rng(7);
  const struct {int sw, sh, dw, dh;} sizes[] = {
    {640, 360, 640, 480}, {1920, 1080, 640, 480}, {320, 180, 640, 480}, {640, 480, 640, 480},
    {1280, 720, 640, 480}, {7, 5, 13, 11}, {2, 2, 4, 4}};
  const PixelLayout layouts[] = {PixelLayout::RGB, PixelLayout::BGR, PixelLayout::MONO,
    PixelLayout::RGBA, PixelLayout::BGRA, PixelLayout::MONO16};
  RgbScaler scaler;
  for (const auto & s : sizes) {
    for (const auto l : layouts) {
      const size_t step = static_cast<size_t>(s.sw) * channels(l) + 5;  // padded rows
      std::vector<uint8_t> src(step * s.sh);
      for (auto & v : src) {v = static_cast<uint8_t>(rng());}
      std::vector<uint8_t> ref, out(static_cast<size_t>(s.dw) * s.dh * 3);
      reference(src, s.sw, s.sh, step, l, ref, s.dw, s.dh);
      scaler.convert(src.data(), s.sw, s.sh, step, l, out.data(), s.dw, s.dh);
      int worst = 0;
      for (size_t i = 0; i < ref.size(); ++i) {
        worst = std::max(worst, std::abs(static_cast<int>(ref[i]) - static_cast<int>(out[i])));
      }
      EXPECT_LE(worst, 2) << s.sw << "x" << s.sh << " -> " << s.dw << "x" << s.dh
                          << " layout " << static_cast<int>(l);
    }
  }
}
