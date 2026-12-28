// Isolated DDS with the production video node and a fake GSCam parameter server.
// This proves acknowledgement behavior, not the running camera pipeline.
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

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

TEST(VideoControlService, SelfEncodingCameraSendsItsOwnStream)
{
  // encoded_sources: a camera with its own encoder (OAK-D H.265) gets the operator
  // address on its control topic instead of being relayed to the x264 sender.
  const char *argv[] = {"rc_agent", "--ros-args", "-p",
    "encoded_sources:=['/rc_v2_ci/enc/oak|/rc_v2_ci/enc/oak_target|h265']"};
  rclcpp::init(4, argv);
  struct ShutdownGuard {
    ~ShutdownGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } shutdown_guard;

  constexpr char raw_topic[] = "/rc_v2_ci/enc/raw";
  constexpr char oak_topic[] = "/rc_v2_ci/enc/oak";
  auto controls = std::make_shared<Robot::Controls>();
  auto sensors = std::make_shared<Robot::Sensors>();
  sensors->mutable_video_stream()->set_pipeline("x264 receiver");
  auto cameras = std::make_shared<rclcpp::Node>("synthetic_encoded_cameras");
  const auto raw_pub = cameras->create_publisher<sensor_msgs::msg::Image>(raw_topic, rclcpp::SensorDataQoS());
  const auto oak_pub = cameras->create_publisher<sensor_msgs::msg::Image>(oak_topic, rclcpp::SensorDataQoS());
  std::vector<std::string> targets;
  const auto target_sub = cameras->create_subscription<std_msgs::msg::String>(
      "/rc_v2_ci/enc/oak_target", rclcpp::QoS(1).reliable().transient_local(),
      [&](const std_msgs::msg::String::SharedPtr msg) { targets.push_back(msg->data); });

  auto *request = controls->mutable_video_config();
  request->mutable_requested_source()->set_type(video::ROS_IMAGE_TOPIC);
  request->mutable_requested_source()->set_name(oak_topic);

  auto relay = std::make_shared<rc::video_stream::VideoSourceRelay>("/rc_v2_ci/enc/relay");
  auto driver = std::make_shared<rc::video_stream::VideoControlNode>(controls, sensors, nullptr, relay);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(cameras);
  exec.add_node(driver);
  exec.add_node(relay);
  auto wait = [&](auto ready, auto timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    do {
      exec.spin_some();
      if (ready()) return true;
      std::this_thread::sleep_for(10ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  };

  ASSERT_TRUE(wait([&] { return !targets.empty(); }, 6s));
  EXPECT_EQ(targets.back(), "127.0.0.1:5600");
  const auto &stream = sensors->video_stream();
  EXPECT_NE(stream.pipeline().find("rtph265depay ! h265parse ! avdec_h265"), std::string::npos);
  EXPECT_NE(stream.pipeline().find("udpsrc port=5600"), std::string::npos);
  EXPECT_EQ(stream.status().active_source().name(), oak_topic);
  EXPECT_EQ(stream.status().format().encoding(), "h265");

  // Back to a plain camera: the self-encoding one stops, the x264 receiver returns.
  request->mutable_requested_source()->set_name(raw_topic);
  ASSERT_TRUE(wait([&] { return targets.back().empty(); }, 6s));
  EXPECT_EQ(sensors->video_stream().pipeline(), "x264 receiver");
}
