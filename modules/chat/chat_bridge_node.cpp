#include "chat_bridge_node.h"

#include <algorithm>
#include <chrono>
#include <random>
#include <sstream>

#include "modules/speech/speech_bridge_node.h"  // truncateUtf8

namespace {
std::string startPrefix()
{
  std::random_device rd;
  std::ostringstream out;
  out << "r" << std::hex << rd() << rd();
  return out.str();
}

bool blank(const std::string &text)
{
  return text.find_first_not_of(" \t\r\n") == std::string::npos;
}
}  // namespace

bool ChatInbox::seen(const std::string &id) const
{
  return std::find(recent_ids_.begin(), recent_ids_.end(), id) != recent_ids_.end();
}

std::vector<std::string>
ChatInbox::update(const google::protobuf::RepeatedPtrField<rc::api::v2::ChatMessage> &chat)
{
  std::vector<std::string> texts;
  for (const auto &message : chat) {
    const auto &id = message.message_id();
    if (id.empty() || seen(id)) {
      continue;
    }
    recent_ids_.push_back(id);
    if (recent_ids_.size() > kRecentIds) {
      recent_ids_.pop_front();
    }
    if (message.sender() != "operator" ||
        message.content_case() != rc::api::v2::ChatMessage::kText || blank(message.text())) {
      continue;
    }
    texts.push_back(message.text());
  }
  return texts;
}

ChatOutbox::ChatOutbox(std::string id_prefix, std::size_t history)
: prefix_(std::move(id_prefix)), history_(std::max<std::size_t>(history, 1))
{
}

void ChatOutbox::add(const std::string &text, bool detail)
{
  rc::api::v2::ChatMessage message;
  message.set_message_id(prefix_ + "-" + std::to_string(next_++));
  message.set_sender("robot");
  message.set_text(text);
  message.set_detail(detail);
  messages_.push_back(std::move(message));
  while (messages_.size() > history_) {
    messages_.pop_front();
  }
}

void ChatOutbox::writeTo(Robot::Sensors &sensors) const
{
  sensors.clear_chat();
  for (const auto &message : messages_) {
    *sensors.add_chat() = message;
  }
}

ChatBridgeNode::ChatBridgeNode(std::shared_ptr<Robot::Controls> controls,
                               std::shared_ptr<Robot::Sensors> sensors,
                               std::shared_ptr<std::mutex> grpc_mutex,
                               const std::string &command_topic, const std::string &reply_topic,
                               const std::string &detail_topic, std::size_t max_chars)
: Node("chat_bridge"),
  controls_(std::move(controls)),
  sensors_(std::move(sensors)),
  grpc_mutex_(std::move(grpc_mutex)),
  max_chars_(max_chars),
  outbox_(startPrefix())
{
  command_pub_ = create_publisher<std_msgs::msg::String>(command_topic, 10);
  reply_sub_ = create_subscription<std_msgs::msg::String>(
    reply_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr msg) { robotSays(msg->data, false); });
  if (!detail_topic.empty()) {
    detail_sub_ = create_subscription<std_msgs::msg::String>(
      detail_topic, 10, [this](std_msgs::msg::String::ConstSharedPtr msg) { robotSays(msg->data, true); });
  }
  timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() { poll(); });
  RCLCPP_INFO(get_logger(), "Operator chat: command %s, reply %s, detail %s",
              command_topic.c_str(), reply_topic.c_str(),
              detail_topic.empty() ? "-" : detail_topic.c_str());
}

void ChatBridgeNode::poll()
{
  if (!controls_ || !grpc_mutex_) {
    return;
  }
  google::protobuf::RepeatedPtrField<rc::api::v2::ChatMessage> chat;
  {
    std::lock_guard<std::mutex> lock(*grpc_mutex_);
    if (controls_->chat_size() == 0) {
      return;
    }
    chat = controls_->chat();
  }
  for (const auto &text : inbox_.update(chat)) {
    std_msgs::msg::String msg;
    msg.data = truncateUtf8(text, max_chars_);
    RCLCPP_INFO(get_logger(), "Operator chat: %s", msg.data.c_str());
    command_pub_->publish(msg);
  }
}

void ChatBridgeNode::robotSays(const std::string &text, bool detail)
{
  if (blank(text) || !sensors_ || !grpc_mutex_) {
    return;
  }
  std::lock_guard<std::mutex> lock(*grpc_mutex_);
  outbox_.add(truncateUtf8(text, max_chars_), detail);
  outbox_.writeTo(*sensors_);
}
