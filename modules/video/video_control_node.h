#pragma once

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>
#include <std_msgs/msg/string.hpp>

#include "network/networkcontroller.h"
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "video_source_config.h"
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
    // Own port for self-encoding cameras: AmurCore's capture of the x264 stream on
    // stream_port can still hang in open() (no data yet) when the operator switches,
    // and two udpsrc on one port (SO_REUSEPORT) split the packets between them.
    encoded_stream_port_ = declare_parameter<int>("encoded_stream_port", 5604);
    default_width_ = declare_parameter<int>("default_width", 640);
    default_height_ = declare_parameter<int>("default_height", 480);
    default_fps_ = declare_parameter<double>("default_fps", 30.0);
    default_bitrate_kbps_ = declare_parameter<int>("default_bitrate_kbps", 800);
    gscam_node_name_ = declare_parameter<std::string>("gscam_node_name", "gscam_publisher");
    relay_topic_ = declare_parameter<std::string>("relay_topic", "/rc_agent/video_source");
    for (const auto &spec : declare_parameter<std::vector<std::string>>(
             "encoded_sources", std::vector<std::string>{})) {
      auto source = parseEncodedSource(spec);
      if (!source) {
        RCLCPP_WARN(get_logger(), "Ignoring encoded_sources entry '%s' (want topic|control|h264|h265)",
                    spec.c_str());
        continue;
      }
      encoded_controls_[source->topic] = create_publisher<std_msgs::msg::String>(
          source->control_topic, rclcpp::QoS(1).reliable().transient_local());
      encoded_sources_.push_back(*source);
      RCLCPP_INFO(get_logger(), "Camera %s encodes itself (%s via %s)", source->topic.c_str(),
                  source->codec.c_str(), source->control_topic.c_str());
    }

    update_timer_ = create_wall_timer(std::chrono::seconds(1), std::bind(&VideoControlNode::onTimer, this));
  }

  /** robot.cfg Amur.API.video: auto/manual source list, labels, self-encoding cameras. */
  void setSourceConfig(const VideoSourceConfig &config)
  {
    source_config_ = config;
    for (const auto &entry : config.list) {
      if (entry.codec.empty() || encoded_controls_.count(entry.name)) continue;
      encoded_controls_[entry.name] = create_publisher<std_msgs::msg::String>(
          entry.control, rclcpp::QoS(1).reliable().transient_local());
      encoded_sources_.push_back(EncodedSource{entry.name, entry.control, entry.codec});
      RCLCPP_INFO(get_logger(), "Camera %s encodes itself (%s via %s)", entry.name.c_str(),
                  entry.codec.c_str(), entry.control.c_str());
    }
    RCLCPP_INFO(get_logger(), "Video sources: %s, %zu listed, %zu excluded",
                config.manual ? "manual" : "auto", config.list.size(), config.exclude.size());
  }

  /** A V4L2 node that captures video (not a codec / memory-to-memory device). */
  static bool isCaptureDevice(const std::string &path)
  {
    const int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd < 0) return false;
    v4l2_capability cap{};
    const bool ok = ::ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0;
    ::close(fd);
    if (!ok) return false;
    const auto caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    const bool capture = caps & (V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_VIDEO_CAPTURE_MPLANE);
    const bool m2m = caps & (V4L2_CAP_VIDEO_M2M | V4L2_CAP_VIDEO_M2M_MPLANE);
    return capture && !m2m;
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
    const auto found = discoverSources();
    const auto listed = [&](const video::VideoSource &s) -> const VideoSourceEntry * {
      for (const auto &e : source_config_.list) {
        if (e.type == s.type() && e.name == s.name()) return &e;
      }
      return nullptr;
    };
    std::vector<video::VideoSource> out;
    if (source_config_.manual) {
      // The list's order; an entry is offered while its topic/device exists.
      for (const auto &e : source_config_.list) {
        for (const auto &s : found) {
          if (s.type() == e.type && s.name() == e.name) {
            out.push_back(s);
            if (!e.label.empty()) out.back().set_label(e.label);
            break;
          }
        }
      }
      return out;
    }
    for (const auto &s : found) {
      if (std::find(source_config_.exclude.begin(), source_config_.exclude.end(), s.name()) !=
          source_config_.exclude.end()) continue;
      out.push_back(s);
      if (const auto *e = listed(s); e && !e->label.empty()) out.back().set_label(e->label);
    }
    return out;
  }

  std::vector<video::VideoSource> discoverSources()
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
            filename.find_first_not_of("0123456789", 5) == std::string::npos &&
            isCaptureDevice(entry.path().string())) {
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

  std::string operatorHost() const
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
    return host;
  }

  std::string buildPipeline(const video::VideoSource &source, const video::VideoFormat &format) const
  {
    const auto host = operatorHost();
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
      *status->add_sources() = src;  // type, name and label
    }
    if (active.name().empty()) {
      status->clear_active_source();
      status->clear_format();
    } else {
      *status->mutable_active_source() = active;
      for (const auto &src : sources) {
        if (sameSource(src, active)) *status->mutable_active_source() = src;  // with its label
      }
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
    const auto *encoded = encodedFor(desired);
    if (source_available && encoded) {
      useEncoded(*encoded, desired, sources, client);
      return;
    }
    stopEncoded(client);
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

  const EncodedSource *encodedFor(const video::VideoSource &source) const
  {
    if (source.type() != video::ROS_IMAGE_TOPIC) return nullptr;
    for (const auto &e : encoded_sources_) {
      if (e.topic == source.name()) return &e;
    }
    return nullptr;
  }

  void publishControl(const std::string &topic, const std::string &target)
  {
    auto it = encoded_controls_.find(topic);
    if (it == encoded_controls_.end()) return;
    std_msgs::msg::String msg;
    msg.data = target;
    it->second->publish(msg);
  }

  void setReceivePipeline(const std::string &pipeline, std::shared_ptr<grpcClient> client)
  {
    std::unique_lock<std::mutex> lock;
    if (client) lock = std::unique_lock<std::mutex>(*client->getMutex());
    sensors_->mutable_video_stream()->set_pipeline(pipeline);
  }

  // The selected camera sends its own RTP stream: no relay (the x264 sender idles),
  // the camera gets the operator address, AmurCore gets the matching receiver.
  void useEncoded(const EncodedSource &encoded, const video::VideoSource &desired,
                  const std::vector<video::VideoSource> &sources, std::shared_ptr<grpcClient> client)
  {
    const auto target = operatorHost() + ":" + std::to_string(encoded_stream_port_);
    if (active_encoded_ != encoded.topic || active_target_ != target) {
      if (!active_encoded_.empty() && active_encoded_ != encoded.topic) publishControl(active_encoded_, "");
      if (active_encoded_.empty()) {
        std::unique_lock<std::mutex> lock;
        if (client) lock = std::unique_lock<std::mutex>(*client->getMutex());
        saved_receive_pipeline_ = sensors_->video_stream().pipeline();
      }
      if (relay_) relay_->stopSource();
      publishControl(encoded.topic, target);
      setReceivePipeline(receivePipeline(encoded.codec, encoded_stream_port_), client);
      RCLCPP_INFO(get_logger(), "Video: %s sends %s itself to %s", encoded.topic.c_str(),
                  encoded.codec.c_str(), target.c_str());
      active_encoded_ = encoded.topic;
      active_target_ = target;
    } else {
      // Repeat the target every tick (1 s); the camera ignores a target it already
      // streams to. Transient local alone is not enough: Cyclone DDS with iceoryx
      // shared memory on both sides never hands the latched sample to a late
      // subscriber, i.e. to a camera started on demand by this very target.
      publishControl(encoded.topic, target);
    }
    video::VideoFormat format;
    format.set_encoding(encoded.codec);
    last_source_ = desired;
    last_format_ = format;
    updateStatus(sources, last_source_, last_format_, client);
  }

  void stopEncoded(std::shared_ptr<grpcClient> client)
  {
    if (active_encoded_.empty()) return;
    publishControl(active_encoded_, "");
    RCLCPP_INFO(get_logger(), "Video: %s stops its own stream", active_encoded_.c_str());
    active_encoded_.clear();
    active_target_.clear();
    setReceivePipeline(saved_receive_pipeline_, client);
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
    // Every self-encoding camera that is not selected is told to stop, every tick:
    // after an rc_agent restart (or a lost message) a camera may still stream to
    // the operator port and mix its packets into the selected camera's stream.
    for (const auto &entry : encoded_controls_) {
      if (entry.first != active_encoded_) publishControl(entry.first, "");
    }
  }

  std::shared_ptr<Robot::Controls> controls_;
  std::shared_ptr<Robot::Sensors> sensors_;
  std::shared_ptr<NetworkController> network_;
  std::shared_ptr<VideoSourceRelay> relay_;
  std::shared_ptr<rclcpp::AsyncParametersClient> gscam_params_;
  rclcpp::TimerBase::SharedPtr update_timer_;
  std::string stream_host_;
  int stream_port_{5600};
  int encoded_stream_port_{5604};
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
  std::vector<EncodedSource> encoded_sources_;
  VideoSourceConfig source_config_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::String>::SharedPtr> encoded_controls_;
  std::string active_encoded_;   ///< image topic of the camera now sending itself
  std::string active_target_;    ///< "host:port" it was given
  std::string saved_receive_pipeline_;  ///< operator receiver of the x264 sender

  video::VideoSource relaySource() const
  {
    video::VideoSource relay_src;
    relay_src.set_type(video::ROS_IMAGE_TOPIC);
    relay_src.set_name(relay_topic_);
    return relay_src;
  }
};

} // namespace rc::video_stream
