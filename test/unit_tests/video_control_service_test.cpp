// Isolated DDS with the production video node and a fake GSCam parameter server.
// This proves acknowledgement behavior, not the running camera pipeline.
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "modules/video/video_control_node.h"

using namespace std::chrono_literals;

TEST(VideoControlService, PublishesOnlyAcceptedSenderFormat)
{
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct ShutdownGuard {
    ~ShutdownGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } shutdown_guard;

  constexpr char camera_topic[] = "/rc_v2_ci/video/camera";
  auto controls = std::make_shared<Robot::Controls>();
  auto sensors = std::make_shared<Robot::Sensors>();
  auto camera = std::make_shared<rclcpp::Node>("synthetic_camera_inventory");
  const auto publisher = camera->create_publisher<sensor_msgs::msg::Image>(
      camera_topic, rclcpp::SensorDataQoS());

  auto *request = controls->mutable_video_config();
  request->mutable_requested_source()->set_type(video::ROS_IMAGE_TOPIC);
  request->mutable_requested_source()->set_name(camera_topic);
  const auto status = [&]() -> const video::VideoStatus & {
    return sensors->video_stream().status();
  };

  auto relay = std::make_shared<rc::video_stream::VideoSourceRelay>("/rc_agent/video_source");
  auto driver = std::make_shared<rc::video_stream::VideoControlNode>(
      controls, sensors, nullptr, relay);
  rclcpp::executors::SingleThreadedExecutor agent_exec;
  agent_exec.add_node(camera);
  agent_exec.add_node(driver);
  agent_exec.add_node(relay);

  auto wait = [&](auto ready, auto timeout, rclcpp::Executor *sender = nullptr) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
      if (sender) sender->spin_some();
      agent_exec.spin_some();
      if (ready()) return true;
      std::this_thread::sleep_for(10ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  };

  // Inventory is present even when no GSCam service exists.
  ASSERT_TRUE(wait([&] {
    for (const auto &source : status().sources()) {
      if (source.name() == camera_topic) return true;
    }
    return false;
  }, 5s));
  EXPECT_FALSE(status().has_format());

  auto sender = std::make_shared<rclcpp::Node>("gscam_publisher");
  sender->declare_parameter<std::string>("gscam_config", "");
  bool accept_resize = false;
  std::vector<std::string> writes;
  const auto callback = sender->add_on_set_parameters_callback(
      [&](const std::vector<rclcpp::Parameter> &parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        for (const auto &parameter : parameters) {
          if (parameter.get_name() != "gscam_config") continue;
          writes.push_back(parameter.as_string());
          result.successful = accept_resize || writes.back().find("width=640,") != std::string::npos;
          if (!result.successful) result.reason = "CI deliberately rejected resize";
        }
        return result;
      });
  rclcpp::executors::SingleThreadedExecutor sender_exec;
  sender_exec.add_node(sender);

  ASSERT_TRUE(wait([&] { return status().has_format(); }, 6s, &sender_exec));
  ASSERT_EQ(writes.size(), 1U);
  EXPECT_NE(writes.front().find("rosimagesrc ros-topic=/rc_agent/video_source"), std::string::npos);
  EXPECT_NE(writes.front().find("width=640,height=480,framerate=30/1"), std::string::npos);
  EXPECT_NE(writes.front().find("bitrate=800"), std::string::npos);
  EXPECT_EQ(status().active_source().name(), camera_topic);
  EXPECT_EQ(status().format().height(), 480U);

  auto *format = request->mutable_format();
  format->set_width(321);
  format->set_height(241);
  format->set_fps(15);
  format->set_bitrate_kbps(350);

  // Keep the service discoverable, but don't dispatch the request yet.
  EXPECT_FALSE(wait([&] { return status().format().width() != 640U; }, 1300ms));
  EXPECT_EQ(writes.size(), 1U);
  ASSERT_TRUE(wait([&] { return writes.size() >= 2; }, 3s, &sender_exec));
  EXPECT_NE(writes.back().find("width=320,height=240,framerate=15/1"), std::string::npos);
  EXPECT_NE(writes.back().find("bitrate=350"), std::string::npos);
  // Let the agent observe the explicit rejection before allowing a retry.
  EXPECT_FALSE(wait([&] { return status().format().width() != 640U; }, 1300ms, &sender_exec));
  EXPECT_EQ(sender->get_parameter("gscam_config").as_string(), writes.front());

  accept_resize = true;
  ASSERT_TRUE(wait([&] { return status().format().width() == 320U; }, 5s, &sender_exec));
  EXPECT_EQ(status().format().height(), 240U);
  EXPECT_FLOAT_EQ(status().format().fps(), 15.0f);
  EXPECT_EQ(status().format().bitrate_kbps(), 350U);
  EXPECT_EQ(sender->get_parameter("gscam_config").as_string(), writes.back());
}
