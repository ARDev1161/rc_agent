#pragma once

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>

#include "network/networkcontroller.h"
#include "video_source_relay.h"
#include "video_streaming_config.h"

namespace rc::video_stream {

class VideoControlNode : public rclcpp::Node {
public:
  VideoControlNode(std::shared_ptr<Robot::Controls> controls,
                   std::shared_ptr<Robot::Sensors> sensors,
                   std::shared_ptr<NetworkController> network,
                   std::shared_ptr<VideoSourceRelay> relay)
  : Node("video_control"),
    controls_(std::move(controls)),
    sensors_(std::move(sensors)),
    network_(std::move(network)),
    relay_(std::move(relay))
  {
    stream_host_ = declare_parameter<std::string>("stream_host", "127.0.0.1");
    stream_port_ = declare_parameter<int>("stream_port", 5600);
    default_width_ = declare_parameter<int>("default_width", 640);
    default_height_ = declare_parameter<int>("default_height", 480);
    default_fps_ = declare_parameter<double>("default_fps", 30.0);
    default_bitrate_kbps_ = declare_parameter<int>("default_bitrate_kbps", 800);
    gscam_node_name_ = declare_parameter<std::string>("gscam_node_name", "gscam_publisher");
    relay_topic_ = declare_parameter<std::string>("relay_topic", "/rc_agent/video_source");

    update_timer_ = create_wall_timer(std::chrono::seconds(1), std::bind(&VideoControlNode::onTimer, this));
  }

  void initParamsClient()
  {
    if (!gscam_params_) {
      gscam_params_ = std::make_shared<rclcpp::AsyncParametersClient>(shared_from_this(), gscam_node_name_);
    }
  }

private:
  static bool sameSource(const video::VideoSource &a, const video::VideoSource &b)
  {
    return a.type() == b.type() && a.name() == b.name();
  }

  std::vector<video::VideoSource> collectSources()
  {
    std::vector<video::VideoSource> sources;
    auto topics = this->get_topic_names_and_types();
    for (const auto &entry : topics) {
      const auto &name = entry.first;
      if (!relay_topic_.empty() && name == relay_topic_) {
        continue;
      }
      const auto &types = entry.second;
      for (const auto &type : types) {
        if (type.find("sensor_msgs/msg/Image") != std::string::npos) {
          video::VideoSource src;
          src.set_type(video::ROS_IMAGE_TOPIC);
          src.set_name(name);
          sources.push_back(src);
          break;
        }
      }
    }

    try {
      for (const auto &entry : std::filesystem::directory_iterator("/dev")) {
        const auto filename = entry.path().filename().string();
        if (filename.rfind("video", 0) == 0 && filename.size() > 5 &&
            filename.find_first_not_of("0123456789", 5) == std::string::npos) {
          video::VideoSource src;
          src.set_type(video::V4L2_DEVICE);
          src.set_name(entry.path().string());
          sources.push_back(src);
        }
      }
    } catch (const std::filesystem::filesystem_error &e) {
      RCLCPP_WARN(get_logger(), "Failed to enumerate /dev: %s", e.what());
    }

    return sources;
  }

  video::VideoSource pickDefaultSource(const std::vector<video::VideoSource> &sources) const
  {
    if (!sources.empty()) {
      return sources.front();
    }
    video::VideoSource empty;
    empty.set_type(video::SOURCE_UNKNOWN);
    empty.set_name("");
    return empty;
  }

  std::string buildPipeline(const video::VideoSource &source, const video::VideoFormat &format) const
  {
    std::string host = stream_host_;
    if ((host.empty() || host == "127.0.0.1") && network_) {
      const auto last_ip = network_->getLastConnectedIP();
      if (!last_ip.empty()) host = last_ip;
    }
    if (host.empty() || host.find_first_not_of(
        "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.:-") != std::string::npos) {
      host = "127.0.0.1";
    }
    const auto src = source.type() == video::V4L2_DEVICE
      ? "v4l2src device=" + source.name() : "rosimagesrc ros-topic=" + source.name();
    return rc::video_stream::h264Pipeline(src, format, host, stream_port_);
  }

  void updateStatus(const std::vector<video::VideoSource> &sources,
                    const video::VideoSource &active,
                    const video::VideoFormat &format,
                    std::shared_ptr<grpcClient> client)
  {
    if (!sensors_) {
      return;
    }

    std::unique_lock<std::mutex> lock;
    if (client) {
      lock = std::unique_lock<std::mutex>(*client->getMutex());
    }
    auto status = sensors_->mutable_video_stream()->mutable_status();
    status->clear_sources();
    for (const auto &src : sources) {
      auto out = status->add_sources();
      out->set_type(src.type());
      out->set_name(src.name());
    }
    if (active.name().empty()) {
      status->clear_active_source();
      status->clear_format();
    } else {
      *status->mutable_active_source() = active;
      *status->mutable_format() = format;
    }
  }

  void setRelaySource(const video::VideoSource &source, double fps)
  {
    if (relay_ && source.type() == video::ROS_IMAGE_TOPIC) {
      // RGB relay stays at its local format. The encoded stream changes
      // resolution/FPS/bitrate independently in the GStreamer sender.
      relay_->updateTargetFormat(default_width_, default_height_, "rgb8");
      relay_->setMaxFps(fps);
      relay_->updateSource(source.name());
    }
  }

  void applyConfig(const std::vector<video::VideoSource> &sources,
                   std::shared_ptr<grpcClient> client)
  {
    if (!controls_ || !sensors_) return;

    video::VideoConfig requested;
    {
      std::unique_lock<std::mutex> lock;
      if (client) lock = std::unique_lock<std::mutex>(*client->getMutex());
      if (controls_->has_video_config()) requested = controls_->video_config();
    }
    // Accept camera selections from the local inventory, not text supplied
    // for insertion into a GStreamer pipeline. Raw overrides are not used.
    const bool local_request = requested.pipeline_override().empty();
    auto desired = requested.requested_source();
    if (desired.name().empty() || desired.name() == relay_topic_) desired = pickDefaultSource(sources);
    const bool source_available = local_request && !desired.name().empty() &&
        std::any_of(sources.begin(), sources.end(), [&](const auto &source) {
          return sameSource(desired, source);
        });
    if (!gscam_params_ || !gscam_params_->service_is_ready()) {
      // The launch file can use a fixed gst_pipeline fallback without
      // a GSCam service. Keep feeding its relay, but do not claim a resize.
      if (source_available) setRelaySource(desired, default_fps_);
      pending_.reset();
      last_source_.Clear();
      last_format_.Clear();
      last_pipeline_.clear();
      updateStatus(sources, last_source_, last_format_, client);
      return;
    }
    if (pending_) {
      if (pending_->result.wait_for(std::chrono::seconds::zero()) == std::future_status::ready) {
        try {
          const auto result = pending_->result.get();
          if (result.size() == 1 && result.front().successful) {
            setRelaySource(pending_->source, pending_->format.fps());
            last_source_ = pending_->source;
            last_format_ = pending_->format;
            last_pipeline_ = pending_->pipeline;
          } else {
            RCLCPP_WARN(get_logger(), "GStreamer sender rejected stream configuration");
          }
        } catch (const std::exception &e) {
          RCLCPP_WARN(get_logger(), "GStreamer sender configuration failed: %s", e.what());
        }
        pending_.reset();
      } else if (std::chrono::steady_clock::now() < pending_->deadline) {
        updateStatus(sources, last_source_, last_format_, client);
        return;
      } else {
        RCLCPP_WARN(get_logger(), "Timed out waiting for GStreamer sender configuration");
        pending_.reset();
      }
    }
    updateStatus(sources, last_source_, last_format_, client);

    if (!source_available) return;
    const auto format = rc::video_stream::encoderFormat(
        requested.format(), default_width_, default_height_, default_fps_, default_bitrate_kbps_);
    const auto actual_source = desired.type() == video::ROS_IMAGE_TOPIC && relay_ ? relaySource() : desired;
    const auto pipeline = buildPipeline(actual_source, format);
    if (pipeline == last_pipeline_) {
      if (!sameSource(desired, last_source_)) {
        // Switching between ROS cameras uses the same sender pipeline.
        setRelaySource(desired, format.fps());
        last_source_ = desired;
        updateStatus(sources, last_source_, last_format_, client);
      }
      return;
    }
    try {
      if (last_pipeline_.empty()) setRelaySource(desired, format.fps());
      pending_ = PendingConfig{
          desired, format, pipeline, std::chrono::steady_clock::now() + std::chrono::seconds(5),
          gscam_params_->set_parameters({rclcpp::Parameter("gscam_config", pipeline)})};
    } catch (const std::exception &e) {
      RCLCPP_WARN(get_logger(), "Could not request GStreamer sender configuration: %s", e.what());
    }
  }

  void onTimer()
  {
    initParamsClient();
    auto sources = collectSources();
    std::shared_ptr<grpcClient> client;
    if (network_) {
      client = network_->getClientInstance();
    }
    applyConfig(sources, client);
  }

  std::shared_ptr<Robot::Controls> controls_;
  std::shared_ptr<Robot::Sensors> sensors_;
  std::shared_ptr<NetworkController> network_;
  std::shared_ptr<VideoSourceRelay> relay_;
  std::shared_ptr<rclcpp::AsyncParametersClient> gscam_params_;
  rclcpp::TimerBase::SharedPtr update_timer_;
  std::string stream_host_;
  int stream_port_{5600};
  int default_width_{640};
  int default_height_{480};
  double default_fps_{30.0};
  int default_bitrate_kbps_{800};
  std::string gscam_node_name_;
  std::string relay_topic_;
  video::VideoSource last_source_;
  video::VideoFormat last_format_;
  std::string last_pipeline_;
  struct PendingConfig {
    video::VideoSource source;
    video::VideoFormat format;
    std::string pipeline;
    std::chrono::steady_clock::time_point deadline;
    std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> result;
  };
  std::optional<PendingConfig> pending_;

  video::VideoSource relaySource() const
  {
    video::VideoSource relay_src;
    relay_src.set_type(video::ROS_IMAGE_TOPIC);
    relay_src.set_name(relay_topic_);
    return relay_src;
  }
};

} // namespace rc::video_stream
