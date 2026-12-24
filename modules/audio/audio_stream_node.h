#ifndef RC_AGENT_AUDIO_STREAM_NODE_H_
#define RC_AGENT_AUDIO_STREAM_NODE_H_

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "audio_config.h"
#include "audio_sender.h"
#include "robot.grpc.pb.h"

namespace rc::audio {

/**
 * @brief Streams the robot microphone to the operator while it asks for it.
 *
 * Polls Controls.audio (level-triggered: the gRPC client clears Controls when the
 * operator stream ends, so a lost operator stops the microphone too) and keeps
 * Sensors.audio up to date with the configured format and the sender state.
 * A failed sender is retried every retry_period while still requested.
 */
class AudioStreamNode : public rclcpp::Node
{
public:
  using HostProvider = std::function<std::string()>;

  /**
   * @param controls/sensors Shared gRPC snapshots.
   * @param mutex The gRPC client mutex that guards both snapshots.
   * @param config Robot microphone settings (Amur.API.audio).
   * @param operator_host Current operator IP (NetworkController::getLastConnectedIP);
   *        config.host, when set, wins.
   */
  AudioStreamNode(std::shared_ptr<Robot::Controls> controls,
                  std::shared_ptr<Robot::Sensors> sensors,
                  std::shared_ptr<std::mutex> mutex,
                  AudioConfig config,
                  HostProvider operator_host,
                  std::chrono::milliseconds retry_period = std::chrono::seconds(5));
  ~AudioStreamNode() override;

  /// One control step (also run by the 4 Hz timer); public for tests.
  void step();
  bool streaming() const { return sender_.running(); }

private:
  void publishStatus();

  std::shared_ptr<Robot::Controls> controls_;
  std::shared_ptr<Robot::Sensors> sensors_;
  std::shared_ptr<std::mutex> mutex_;
  AudioConfig config_;
  HostProvider operator_host_;
  std::chrono::milliseconds retry_period_;
  AudioSender sender_;
  std::chrono::steady_clock::time_point retry_after_{};
  std::string error_;
  bool requested_ = false;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rc::audio

#endif  // RC_AGENT_AUDIO_STREAM_NODE_H_
