#include "audio_stream_node.h"

#include <utility>

namespace rc::audio {

namespace {
const char *codecName(rc::api::v2::AudioCodec codec)
{
  switch (codec) {
    case rc::api::v2::AUDIO_CODEC_PCMU: return "PCMU";
    case rc::api::v2::AUDIO_CODEC_OPUS: return "Opus";
    default: return "L16";
  }
}
}  // namespace

AudioStreamNode::AudioStreamNode(std::shared_ptr<Robot::Controls> controls,
                                 std::shared_ptr<Robot::Sensors> sensors,
                                 std::shared_ptr<std::mutex> mutex,
                                 AudioConfig config,
                                 HostProvider operator_host,
                                 std::chrono::milliseconds retry_period)
: Node("audio_stream"),
  controls_(std::move(controls)),
  sensors_(std::move(sensors)),
  mutex_(std::move(mutex)),
  config_(config),
  operator_host_(std::move(operator_host)),
  retry_period_(retry_period),
  sender_(std::move(config))
{
  RCLCPP_INFO(get_logger(), "Robot microphone: device \"%s\", %s %d Hz x%d, UDP port %d",
              config_.device.c_str(), codecName(config_.codec), config_.sample_rate,
              config_.channels, config_.port);
  publishStatus();
  timer_ = create_wall_timer(std::chrono::milliseconds(250), [this]() { step(); });
}

AudioStreamNode::~AudioStreamNode()
{
  sender_.stop();
}

void AudioStreamNode::step()
{
  bool requested = false;
  if (controls_ && mutex_) {
    std::lock_guard<std::mutex> lock(*mutex_);
    requested = controls_->has_audio() && controls_->audio().enabled();
  }
  std::string host = config_.host;
  if (host.empty() && operator_host_) host = operator_host_();

  if (requested != requested_) {
    requested_ = requested;
    retry_after_ = {};  // a new request retries at once
    if (!requested) error_.clear();
  }
  if (sender_.running() && !sender_.poll()) {
    error_ = sender_.error();
    retry_after_ = std::chrono::steady_clock::now() + retry_period_;
    RCLCPP_WARN(get_logger(), "Robot microphone stopped: %s", error_.c_str());
  }

  if (!requested || host.empty()) {
    if (sender_.running()) {
      sender_.stop();
      RCLCPP_INFO(get_logger(), "Robot microphone off");
    }
  } else if (!sender_.running() || sender_.host() != host) {
    if (std::chrono::steady_clock::now() >= retry_after_) {
      if (sender_.start(host)) {
        error_.clear();
        RCLCPP_INFO(get_logger(), "Robot microphone on -> %s:%d", host.c_str(), config_.port);
      } else {
        error_ = sender_.error();
        retry_after_ = std::chrono::steady_clock::now() + retry_period_;
        RCLCPP_WARN(get_logger(), "Robot microphone failed: %s", error_.c_str());
      }
    }
  }
  publishStatus();
}

void AudioStreamNode::publishStatus()
{
  if (!sensors_ || !mutex_) return;
  std::lock_guard<std::mutex> lock(*mutex_);
  auto *status = sensors_->mutable_audio();
  status->set_streaming(sender_.running());
  status->set_codec(config_.codec);
  status->set_sample_rate(static_cast<uint32_t>(config_.sample_rate));
  status->set_channels(static_cast<uint32_t>(config_.channels));
  status->set_port(static_cast<uint32_t>(config_.port));
  status->set_payload_type(static_cast<uint32_t>(config_.payloadType()));
  status->set_error(error_);
}

}  // namespace rc::audio
