#ifndef CHAT_BRIDGE_NODE_H_
#define CHAT_BRIDGE_NODE_H_

#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "robot.grpc.pb.h"

/**
 * @brief Picks the operator chat messages not seen yet from the Controls.chat history.
 *
 * The operator keeps its last few messages in every Controls snapshot, so each one
 * arrives many times. A message acts once, on its first appearance; ids seen
 * recently are ignored (the same snapshot again, or a resend after a reconnect).
 */
class ChatInbox
{
public:
  /// @return texts of operator messages with new ids, oldest first.
  std::vector<std::string> update(const google::protobuf::RepeatedPtrField<rc::api::v2::ChatMessage> &chat);

private:
  bool seen(const std::string &id) const;

  std::deque<std::string> recent_ids_;
  static constexpr std::size_t kRecentIds = 256;
};

/**
 * @brief Robot messages for Sensors.chat: a short history with unique ids.
 *
 * Ids are "<prefix>-<n>" with a prefix unique per agent start, so an operator
 * that deduplicates by id never mistakes a new message for an old one.
 */
class ChatOutbox
{
public:
  explicit ChatOutbox(std::string id_prefix, std::size_t history = 16);

  void add(const std::string &text, bool detail);
  /// Replace the robot chat history in a Sensors snapshot.
  void writeTo(Robot::Sensors &sensors) const;

private:
  std::string prefix_;
  std::size_t history_;
  std::uint64_t next_ = 1;
  std::deque<rc::api::v2::ChatMessage> messages_;
};

/**
 * @brief Gateway between the operator chat (capability "chat.text") and robot topics.
 *
 * Operator texts go to command_topic (std_msgs/String), e.g. robot_planner nl_goal.
 * Texts on reply_topic come back as robot messages; texts on the optional
 * detail_topic (e.g. the planner goal) come back as robot detail lines.
 * The dialogue logic (LLM, planner) runs elsewhere; this node only forwards.
 */
class ChatBridgeNode : public rclcpp::Node
{
public:
  /**
   * @param controls Shared incoming gRPC Controls snapshot.
   * @param sensors Shared outgoing gRPC Sensors snapshot.
   * @param grpc_mutex Mutex shared with the gRPC transport (guards both).
   * @param command_topic ROS2 topic for operator texts (std_msgs/String).
   * @param reply_topic ROS2 topic with robot replies (std_msgs/String).
   * @param detail_topic Optional ROS2 topic with robot details; empty = none.
   * @param max_chars Texts are cut to this many bytes (UTF-8 safe).
   */
  ChatBridgeNode(std::shared_ptr<Robot::Controls> controls,
                 std::shared_ptr<Robot::Sensors> sensors,
                 std::shared_ptr<std::mutex> grpc_mutex,
                 const std::string &command_topic, const std::string &reply_topic,
                 const std::string &detail_topic, std::size_t max_chars = 2000);

private:
  void poll();
  void robotSays(const std::string &text, bool detail);

  std::shared_ptr<Robot::Controls> controls_;
  std::shared_ptr<Robot::Sensors> sensors_;
  std::shared_ptr<std::mutex> grpc_mutex_;
  std::size_t max_chars_;
  ChatInbox inbox_;
  ChatOutbox outbox_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr command_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr reply_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr detail_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif  // CHAT_BRIDGE_NODE_H_
