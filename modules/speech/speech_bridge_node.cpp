#include "speech_bridge_node.h"

#include <algorithm>
#include <chrono>

std::string truncateUtf8(const std::string &text, std::size_t max_bytes)
{
  if (text.size() <= max_bytes) {
    return text;
  }
  std::size_t end = max_bytes;
  // Step back over UTF-8 continuation bytes (10xxxxxx).
  while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0) == 0x80) {
    --end;
  }
  return text.substr(0, end);
}

std::optional<SpeechRequestFilter::Action>
SpeechRequestFilter::update(const rc::api::v2::SpeechRequest &request)
{
  const auto &id = request.request_id();
  if (id.empty() ||
      std::find(recent_ids_.begin(), recent_ids_.end(), id) != recent_ids_.end()) {
    return std::nullopt;
  }
  recent_ids_.push_back(id);
  if (recent_ids_.size() > kRecentIds) {
    recent_ids_.pop_front();
  }
  if (request.stop()) {
    return Action{true, {}};
  }
  if (request.text().find_first_not_of(" \t\r\n") == std::string::npos) {
    return std::nullopt;
  }
  return Action{false, request.text()};
}

SpeechBridgeNode::SpeechBridgeNode(std::shared_ptr<Robot::Controls> controls,
                                   std::shared_ptr<std::mutex> controls_mutex,
                                   const std::string &say_topic, const std::string &stop_topic,
                                   std::size_t max_chars)
: Node("speech_bridge"),
  controls_(std::move(controls)),
  controls_mutex_(std::move(controls_mutex)),
  max_chars_(max_chars)
{
  say_pub_ = create_publisher<std_msgs::msg::String>(say_topic, 10);
  stop_pub_ = create_publisher<std_msgs::msg::Empty>(stop_topic, 10);
  timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { poll(); });
  RCLCPP_INFO(get_logger(), "Operator speech: say %s, stop %s",
              say_topic.c_str(), stop_topic.c_str());
}

void SpeechBridgeNode::poll()
{
  if (!controls_ || !controls_mutex_) {
    return;
  }
  rc::api::v2::SpeechRequest request;
  {
    std::lock_guard<std::mutex> lock(*controls_mutex_);
    if (!controls_->has_speech()) {
      return;
    }
    request = controls_->speech();
  }
  const auto action = filter_.update(request);
  if (!action) {
    return;
  }
  if (action->stop) {
    RCLCPP_INFO(get_logger(), "Operator speech: stop");
    stop_pub_->publish(std_msgs::msg::Empty());
    return;
  }
  std_msgs::msg::String msg;
  msg.data = truncateUtf8(action->text, max_chars_);
  RCLCPP_INFO(get_logger(), "Operator speech: %s", msg.data.c_str());
  say_pub_->publish(msg);
}
