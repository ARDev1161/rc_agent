#pragma once

#include <algorithm>
#include <chrono>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "modules/video/image_convert.h"

namespace rc::video_stream {

class VideoSourceRelay : public rclcpp::Node {
public:
  explicit VideoSourceRelay(const std::string &output_topic)
  : Node("video_source_relay"),
    output_topic_(output_topic.empty() ? "/rc_agent/video_source" : output_topic)
  {
    publisher_ = create_publisher<sensor_msgs::msg::Image>(
      output_topic_, rclcpp::SensorDataQoS());
  }

  /** Stop relaying (the selected camera sends its own encoded stream). */
  void stopSource()
  {
    subscription_.reset();
    std::lock_guard<std::mutex> lock(warn_mutex_);
    source_topic_.clear();
  }

  void updateSource(const std::string &topic)
  {
    {
      std::lock_guard<std::mutex> lock(warn_mutex_);
      if (topic.empty() || topic == source_topic_) {
        return;
      }
    }
    if (topic == output_topic_) {
      RCLCPP_WARN(get_logger(), "Ignoring relay source %s (matches output topic)",
                  topic.c_str());
      return;
    }
    {
      // warnConversion() reads both from the subscription callback thread.
      std::lock_guard<std::mutex> lock(warn_mutex_);
      source_topic_ = topic;
      warned_for_source_ = false;
    }
    {
      std::lock_guard<std::mutex> lock(format_mutex_);
      have_last_frame_ = false;
    }
    subscription_.reset();
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      topic,
      rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::Image::SharedPtr msg) {
        // Drop frames the encoder would drop anyway before the rgb8
        // conversion and the DDS hop to the sender (30 fps camera, 15 fps stream).
        if (!acceptFrame(std::chrono::steady_clock::now())) {
          return;
        }
        auto out = normalizeImage(*msg);
        // rosimagesrc derives buffer PTS from header.stamp against the clock of its own
        // internal node, which always runs on system time (separate ROS context, no
        // use_sim_time). A sim-time stamp (Gazebo, use_sim_time:=true) makes the PTS
        // garbage, and the sender's videorate then repeats one frame forever. This topic
        // only feeds the video sender, so stamp it with system time.
        out.header.stamp = system_clock_.now();
        publisher_->publish(out);
      });
    RCLCPP_INFO(get_logger(), "Relaying video source %s -> %s",
                topic.c_str(), output_topic_.c_str());
  }

  void updateTargetFormat(int width, int height, const std::string &encoding)
  {
    std::lock_guard<std::mutex> lock(format_mutex_);
    target_width_ = width;
    target_height_ = height;
    target_encoding_ = encoding;
  }

  /**
   * @brief Limit the relayed frame rate to the encoder frame rate.
   * @param fps Maximum frames per second; 0 or less relays every frame.
   */
  void setMaxFps(double fps)
  {
    std::lock_guard<std::mutex> lock(format_mutex_);
    min_interval_ = fps > 0.0 ? std::chrono::duration<double>(1.0 / fps)
                              : std::chrono::duration<double>::zero();
  }

  const std::string &outputTopic() const
  {
    return output_topic_;
  }

private:
  bool acceptFrame(std::chrono::steady_clock::time_point now)
  {
    std::lock_guard<std::mutex> lock(format_mutex_);
    if (min_interval_.count() <= 0.0) {
      return true;
    }
    // 10 % slack: a 30 fps source limited to 15 fps keeps every second frame
    // even when its arrival jitters by a few milliseconds.
    if (have_last_frame_ && now - last_frame_ < min_interval_ * 0.9) {
      return false;
    }
    have_last_frame_ = true;
    last_frame_ = now;
    return true;
  }

  static size_t bytesPerPixel(const std::string &encoding)
  {
    if (encoding == sensor_msgs::image_encodings::RGB8 ||
        encoding == sensor_msgs::image_encodings::BGR8) {
      return 3;
    }
    if (encoding == sensor_msgs::image_encodings::RGBA8 ||
        encoding == sensor_msgs::image_encodings::BGRA8) {
      return 4;
    }
    if (encoding == sensor_msgs::image_encodings::MONO8 ||
        encoding == sensor_msgs::image_encodings::TYPE_8UC1) {
      return 1;
    }
    if (encoding == sensor_msgs::image_encodings::MONO16 ||
        encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
      return 2;
    }
    if (encoding == sensor_msgs::image_encodings::YUV422 ||
        encoding == sensor_msgs::image_encodings::YUV422_YUY2) {
      return 2;
    }
    if (encoding == "uyvy" || encoding == "yuy2") {
      return 2;
    }
    return 0;
  }

  static bool isSupportedEncoding(const std::string &encoding)
  {
    return encoding == sensor_msgs::image_encodings::RGB8 ||
           encoding == sensor_msgs::image_encodings::BGR8 ||
           encoding == sensor_msgs::image_encodings::MONO8 ||
           encoding == sensor_msgs::image_encodings::RGBA8 ||
           encoding == sensor_msgs::image_encodings::BGRA8 ||
           encoding == sensor_msgs::image_encodings::MONO16 ||
           encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
           encoding == sensor_msgs::image_encodings::YUV422 ||
           encoding == sensor_msgs::image_encodings::YUV422_YUY2 ||
           encoding == "uyvy" || encoding == "yuy2";
  }

  sensor_msgs::msg::Image normalizeImage(const sensor_msgs::msg::Image &msg)
  {
    size_t bpp = bytesPerPixel(msg.encoding);
    if (bpp == 0 || msg.width == 0 || msg.height == 0) {
      return msg;
    }

    if (!isSupportedEncoding(msg.encoding)) {
      warnConversion(msg.encoding, "unsupported");
      return msg;
    }

    if (!isGscamNative(msg.encoding)) {
      warnConversion(msg.encoding, "converting to rgb8");
    }

    return convertAndScale(msg);
  }

  static bool isGscamNative(const std::string &encoding)
  {
    return encoding == sensor_msgs::image_encodings::RGB8 ||
           encoding == sensor_msgs::image_encodings::MONO8 ||
           encoding == sensor_msgs::image_encodings::YUV422_YUY2;
  }

  void warnConversion(const std::string &encoding, const char *reason)
  {
    std::lock_guard<std::mutex> lock(warn_mutex_);
    if (warned_for_source_) {
      return;
    }
    warned_for_source_ = true;
    RCLCPP_WARN(get_logger(),
                "Video source '%s' encoding '%s' (%s); converting to rgb8",
                source_topic_.c_str(),
                encoding.c_str(),
                reason);
  }

  sensor_msgs::msg::Image convertAndScale(const sensor_msgs::msg::Image &msg)
  {
    const bool is_bgr = msg.encoding == sensor_msgs::image_encodings::BGR8;
    const bool is_rgba = msg.encoding == sensor_msgs::image_encodings::RGBA8;
    const bool is_bgra = msg.encoding == sensor_msgs::image_encodings::BGRA8;
    const bool is_mono = msg.encoding == sensor_msgs::image_encodings::MONO8;
    const bool is_mono16 = msg.encoding == sensor_msgs::image_encodings::MONO16 ||
                           msg.encoding == sensor_msgs::image_encodings::TYPE_16UC1;
    const bool is_yuy2 = msg.encoding == sensor_msgs::image_encodings::YUV422_YUY2 ||
                         msg.encoding == "yuy2";
    const bool is_uyvy = msg.encoding == sensor_msgs::image_encodings::YUV422 ||
                         msg.encoding == "uyvy";
    const size_t src_bpp = is_mono ? 1 : 3;
    const size_t src_stride = (is_rgba || is_bgra) ? 4 : (is_mono || is_mono16 ? 1 : 3);
    const size_t src_expected_step = msg.width * src_bpp;
    if (msg.step < src_expected_step) {
      return msg;
    }

    int dst_width = static_cast<int>(msg.width);
    int dst_height = static_cast<int>(msg.height);
    {
      std::lock_guard<std::mutex> lock(format_mutex_);
      if (target_width_ > 0) {
        dst_width = target_width_;
      }
      if (target_height_ > 0) {
        dst_height = target_height_;
      }
    }
    if (dst_width <= 0 || dst_height <= 0) {
      return msg;
    }

    sensor_msgs::msg::Image out;  // not a copy of msg: its data would be copied for nothing
    out.header = msg.header;
    out.is_bigendian = msg.is_bigendian;
    out.encoding = sensor_msgs::image_encodings::RGB8;
    out.width = static_cast<uint32_t>(dst_width);
    out.height = static_cast<uint32_t>(dst_height);
    out.step = static_cast<sensor_msgs::msg::Image::_step_type>(dst_width * 3);
    out.data.resize(out.step * dst_height);

    if (!is_yuy2 && !is_uyvy) {
      using rc::video_stream::PixelLayout;
      const PixelLayout layout = is_mono ? PixelLayout::MONO :
        (is_mono16 ? PixelLayout::MONO16 :
        (is_rgba ? PixelLayout::RGBA : (is_bgra ? PixelLayout::BGRA :
        (is_bgr ? PixelLayout::BGR : PixelLayout::RGB))));
      scaler_.convert(msg.data.data(), static_cast<int>(msg.width), static_cast<int>(msg.height),
        msg.step, layout, out.data.data(), dst_width, dst_height);
      return out;
    }

    const int src_width = static_cast<int>(msg.width);
    const int src_height = static_cast<int>(msg.height);
    const double scale_x = (dst_width > 1 && src_width > 1)
                             ? static_cast<double>(src_width - 1) / (dst_width - 1)
                             : 0.0;
    const double scale_y = (dst_height > 1 && src_height > 1)
                             ? static_cast<double>(src_height - 1) / (dst_height - 1)
                             : 0.0;

    auto sample_rgb = [&](int sx, int sy, uint8_t *rgb) {
      const uint8_t *row = msg.data.data() + static_cast<size_t>(sy) * msg.step;
      const uint8_t *px = row + static_cast<size_t>(sx) * src_stride;
      if (is_mono) {
        rgb[0] = px[0];
        rgb[1] = px[0];
        rgb[2] = px[0];
      } else if (is_mono16) {
        const uint8_t hi = px[1];
        rgb[0] = hi;
        rgb[1] = hi;
        rgb[2] = hi;
      } else if (is_rgba) {
        rgb[0] = px[0];
        rgb[1] = px[1];
        rgb[2] = px[2];
      } else if (is_bgra) {
        rgb[0] = px[2];
        rgb[1] = px[1];
        rgb[2] = px[0];
      } else if (is_bgr) {
        rgb[0] = px[2];
        rgb[1] = px[1];
        rgb[2] = px[0];
      } else if (is_yuy2 || is_uyvy) {
        const int pair = (sx / 2) * 4;
        const uint8_t *p = row + pair;
        uint8_t y = 0;
        uint8_t u = 0;
        uint8_t v = 0;
        if (is_yuy2) {
          y = (sx % 2 == 0) ? p[0] : p[2];
          u = p[1];
          v = p[3];
        } else {
          y = (sx % 2 == 0) ? p[1] : p[3];
          u = p[0];
          v = p[2];
        }
        const double yf = static_cast<double>(y);
        const double uf = static_cast<double>(u) - 128.0;
        const double vf = static_cast<double>(v) - 128.0;
        double r = yf + 1.402 * vf;
        double g = yf - 0.344136 * uf - 0.714136 * vf;
        double b = yf + 1.772 * uf;
        rgb[0] = static_cast<uint8_t>(std::clamp(r, 0.0, 255.0));
        rgb[1] = static_cast<uint8_t>(std::clamp(g, 0.0, 255.0));
        rgb[2] = static_cast<uint8_t>(std::clamp(b, 0.0, 255.0));
      } else {
        rgb[0] = px[0];
        rgb[1] = px[1];
        rgb[2] = px[2];
      }
    };

    for (int y = 0; y < dst_height; ++y) {
      double fy = scale_y * y;
      int y0 = static_cast<int>(fy);
      int y1 = std::min(y0 + 1, src_height - 1);
      double wy = fy - y0;
      uint8_t *dst_row = out.data.data() + static_cast<size_t>(y) * out.step;
      for (int x = 0; x < dst_width; ++x) {
        double fx = scale_x * x;
        int x0 = static_cast<int>(fx);
        int x1 = std::min(x0 + 1, src_width - 1);
        double wx = fx - x0;
        uint8_t c00[3], c01[3], c10[3], c11[3];
        sample_rgb(x0, y0, c00);
        sample_rgb(x1, y0, c01);
        sample_rgb(x0, y1, c10);
        sample_rgb(x1, y1, c11);
        uint8_t *dst_px = dst_row + static_cast<size_t>(x) * 3;
        for (int c = 0; c < 3; ++c) {
          double top = (1.0 - wx) * c00[c] + wx * c01[c];
          double bot = (1.0 - wx) * c10[c] + wx * c11[c];
          double val = (1.0 - wy) * top + wy * bot;
          dst_px[c] = static_cast<uint8_t>(std::clamp(val, 0.0, 255.0));
        }
      }
    }

    return out;
  }

  std::string output_topic_;
  std::string source_topic_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rc::video_stream::RgbScaler scaler_;  ///< cached tables of the fast rgb8 conversion
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};  ///< Stamps relayed frames for rosimagesrc.
  std::mutex format_mutex_;
  int target_width_{0};
  int target_height_{0};
  std::string target_encoding_;
  std::chrono::duration<double> min_interval_{0.0};  ///< 0: relay every frame
  std::chrono::steady_clock::time_point last_frame_;
  bool have_last_frame_{false};
  std::mutex warn_mutex_;
  bool warned_for_source_{false};
};

} // namespace rc::video_stream
