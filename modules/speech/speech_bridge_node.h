#ifndef SPEECH_BRIDGE_NODE_H_
#define SPEECH_BRIDGE_NODE_H_

#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include "robot.grpc.pb.h"

/**
 * @brief Turns the level-triggered Controls.speech snapshot into one action per request.
 *
 * The operator keeps the last SpeechRequest in its Controls snapshot, so the same
 * request arrives on every exchange. A request acts once, on its first appearance;
 * a request id seen recently is ignored (an operator resend after a reconnect).
 */
class SpeechRequestFilter
{
public:
  struct Action
  {
    bool stop = false;   ///< Stop speaking and drop queued phrases.
    std::string text;    ///< Phrase to speak when stop is false.
  };

  /// @return the action for a new request id, std::nullopt for an empty/known one.
  std::optional<Action> update(const rc::api::v2::SpeechRequest &request);

private:
  std::deque<std::string> recent_ids_;
  static constexpr std::size_t kRecentIds = 64;
};

/**
 * @brief Gateway from the operator SpeechRequest to the robot TTS topics.
 *
 * Publishes std_msgs/String phrases on say_topic and std_msgs/Empty on stop_topic.
 * The TTS itself (piper) runs in a separate node; this one only forwards.
 */
class SpeechBridgeNode : public rclcpp::Node
{
public:
  /**
   * @param controls Shared incoming gRPC Controls snapshot.
   * @param controls_mutex Mutex shared with the gRPC transport.
   * @param say_topic ROS2 topic for phrases (std_msgs/String).
   * @param stop_topic ROS2 topic for stop (std_msgs/Empty).
   * @param max_chars Phrases are cut to this many bytes (UTF-8 safe).
   */
  SpeechBridgeNode(std::shared_ptr<Robot::Controls> controls,
                   std::shared_ptr<std::mutex> controls_mutex,
                   const std::string &say_topic, const std::string &stop_topic,
                   std::size_t max_chars = 500);

private:
  void poll();

  std::shared_ptr<Robot::Controls> controls_;
  std::shared_ptr<std::mutex> controls_mutex_;
  std::size_t max_chars_;
  SpeechRequestFilter filter_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr say_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr stop_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

/// Cut a UTF-8 string to at most max_bytes without splitting a character.
std::string truncateUtf8(const std::string &text, std::size_t max_bytes);

#endif  // SPEECH_BRIDGE_NODE_H_
