#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

namespace rc::video_stream {

// Source pixel layouts that VideoSourceRelay converts to rgb8.
enum class PixelLayout { RGB, BGR, MONO, RGBA, BGRA, MONO16 };

// Bilinear resize + conversion to rgb8 on the sampling grid (src-1)/(dst-1) of the former
// per-pixel implementation, in fixed point. The column tables are cached between frames of
// the same size: the old code recomputed everything with doubles and a lambda per sample
// and took ~40 ms per 640x480 frame (44% of a core at 18 fps on the robot).
class RgbScaler
{
public:
  // step: bytes per source row. dst must hold dw * dh * 3 bytes.
  void convert(
    const uint8_t *src, int sw, int sh, size_t step, PixelLayout layout,
    uint8_t *dst, int dw, int dh)
  {
    int stride = 3, r = 0, g = 1, b = 2;
    switch (layout) {
      case PixelLayout::RGB: break;
      case PixelLayout::BGR: r = 2; g = 1; b = 0; break;
      case PixelLayout::MONO: stride = 1; r = g = b = 0; break;
      case PixelLayout::RGBA: stride = 4; break;
      case PixelLayout::BGRA: stride = 4; r = 2; g = 1; b = 0; break;
      case PixelLayout::MONO16: stride = 2; r = g = b = 1; break;  // high byte
    }
    if (sw == dw && sh == dh && layout == PixelLayout::RGB) {
      for (int y = 0; y < dh; ++y) {
        std::memcpy(dst + static_cast<size_t>(y) * dw * 3, src + y * step, static_cast<size_t>(dw) * 3);
      }
      return;
    }
    prepare(sw, dw);
    const bool gray = (r == g && g == b);
    const double scale_y = (dh > 1 && sh > 1) ? static_cast<double>(sh - 1) / (dh - 1) : 0.0;
    for (int y = 0; y < dh; ++y) {
      const double fy = scale_y * y;
      const int y0 = static_cast<int>(fy);
      const int y1 = std::min(y0 + 1, sh - 1);
      const int wy = static_cast<int>((fy - y0) * 256.0 + 0.5);
      const uint8_t *r0 = src + static_cast<size_t>(y0) * step;
      const uint8_t *r1 = src + static_cast<size_t>(y1) * step;
      uint8_t *out = dst + static_cast<size_t>(y) * dw * 3;
      for (int x = 0; x < dw; ++x, out += 3) {
        const int a = xi0_[x] * stride, c = xi1_[x] * stride, wx = xw_[x];
        if (gray) {
          const uint8_t v = blend(r0[a + r], r0[c + r], r1[a + r], r1[c + r], wx, wy);
          out[0] = out[1] = out[2] = v;
        } else {
          out[0] = blend(r0[a + r], r0[c + r], r1[a + r], r1[c + r], wx, wy);
          out[1] = blend(r0[a + g], r0[c + g], r1[a + g], r1[c + g], wx, wy);
          out[2] = blend(r0[a + b], r0[c + b], r1[a + b], r1[c + b], wx, wy);
        }
      }
    }
  }

private:
  static uint8_t blend(int p00, int p01, int p10, int p11, int wx, int wy)
  {
    const int top = p00 * (256 - wx) + p01 * wx;
    const int bot = p10 * (256 - wx) + p11 * wx;
    return static_cast<uint8_t>((top * (256 - wy) + bot * wy + 0x8000) >> 16);
  }

  void prepare(int sw, int dw)
  {
    if (sw == tab_sw_ && dw == tab_dw_) {return;}
    tab_sw_ = sw;
    tab_dw_ = dw;
    xi0_.resize(dw);
    xi1_.resize(dw);
    xw_.resize(dw);
    const double scale_x = (dw > 1 && sw > 1) ? static_cast<double>(sw - 1) / (dw - 1) : 0.0;
    for (int x = 0; x < dw; ++x) {
      const double fx = scale_x * x;
      const int x0 = static_cast<int>(fx);
      xi0_[x] = x0;
      xi1_[x] = std::min(x0 + 1, sw - 1);
      xw_[x] = static_cast<int>((fx - x0) * 256.0 + 0.5);
    }
  }

  int tab_sw_ = 0, tab_dw_ = 0;
  std::vector<int> xi0_, xi1_, xw_;
};

}  // namespace rc::video_stream
