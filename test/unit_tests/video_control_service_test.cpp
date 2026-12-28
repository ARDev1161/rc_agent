// Isolated DDS with the production video node and a fake GSCam parameter server.
// This proves acknowledgement behavior, not the running camera pipeline.
#include <chrono>
#include <fstream>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "config/configprocessor.h"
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
  EXPECT_EQ(targets.back(), "127.0.0.1:5604");
  // Repeated while selected: a camera started on demand may miss the latched one.
  ASSERT_TRUE(wait([&] { return targets.size() >= 2; }, 3s));
  EXPECT_EQ(targets.back(), "127.0.0.1:5604");
  const auto &stream = sensors->video_stream();
  EXPECT_NE(stream.pipeline().find("rtph265depay ! h265parse ! avdec_h265"), std::string::npos);
  EXPECT_NE(stream.pipeline().find("udpsrc port=5604"), std::string::npos);
  EXPECT_EQ(stream.status().active_source().name(), oak_topic);
  EXPECT_EQ(stream.status().format().encoding(), "h265");

  // Back to a plain camera: the self-encoding one stops, the x264 receiver returns.
  request->mutable_requested_source()->set_name(raw_topic);
  ASSERT_TRUE(wait([&] { return targets.back().empty(); }, 6s));
  EXPECT_EQ(sensors->video_stream().pipeline(), "x264 receiver");
  // The stop is repeated too: a camera that missed it must not keep streaming.
  const auto stops = targets.size();
  ASSERT_TRUE(wait([&] { return targets.size() > stops; }, 3s));
  EXPECT_TRUE(targets.back().empty());
}

TEST(VideoSourceConfig, ReadsModeExcludeAndList)
{
  const auto path = std::filesystem::temp_directory_path() / "rc_agent_video_sources_test.cfg";
  {
    std::ofstream out(path);
    out << "Amur: { API: { video: { sources = \"manual\"; exclude = (\"/video/gst/image_raw\");\n"
           "  list = ( { label = \"Rear\"; topic = \"/cam/rear\"; },\n"
           "           { label = \"OAK-D\"; topic = \"/cam/oak\"; codec = \"h265\"; control = \"/cam/oak_target\"; },\n"
           "           { device = \"/dev/video9\"; } ); }; }; };\n";
  }
  ConfigProcessor config(path.string());
  const auto cfg = rc::video_stream::loadVideoSourceConfig(config);
  std::filesystem::remove(path);
  EXPECT_TRUE(cfg.manual);
  EXPECT_EQ(cfg.exclude, std::vector<std::string>{"/video/gst/image_raw"});
  ASSERT_EQ(cfg.list.size(), 3U);
  EXPECT_EQ(cfg.list[0].label, "Rear");
  EXPECT_EQ(cfg.list[1].codec, "h265");
  EXPECT_EQ(cfg.list[1].control, "/cam/oak_target");
  EXPECT_EQ(cfg.list[2].type, video::V4L2_DEVICE);
  EXPECT_TRUE(cfg.list[2].label.empty());
}

TEST(VideoControlService, ManualListLabelsAndOrder)
{
  int argc = 0;
  rclcpp::init(argc, nullptr);
  struct ShutdownGuard {
    ~ShutdownGuard() { if (rclcpp::ok()) rclcpp::shutdown(); }
  } shutdown_guard;

  auto controls = std::make_shared<Robot::Controls>();
  auto sensors = std::make_shared<Robot::Sensors>();
  auto cameras = std::make_shared<rclcpp::Node>("synthetic_listed_cameras");
  const auto a = cameras->create_publisher<sensor_msgs::msg::Image>("/rc_v2_ci/list/a", rclcpp::SensorDataQoS());
  const auto b = cameras->create_publisher<sensor_msgs::msg::Image>("/rc_v2_ci/list/b", rclcpp::SensorDataQoS());
  const auto c = cameras->create_publisher<sensor_msgs::msg::Image>("/rc_v2_ci/list/hidden", rclcpp::SensorDataQoS());
  auto relay = std::make_shared<rc::video_stream::VideoSourceRelay>("/rc_v2_ci/list/relay");
  auto driver = std::make_shared<rc::video_stream::VideoControlNode>(controls, sensors, nullptr, relay);

  rc::video_stream::VideoSourceConfig cfg;
  cfg.manual = true;
  cfg.list = {{"Second", video::ROS_IMAGE_TOPIC, "/rc_v2_ci/list/b", "", ""},
              {"First", video::ROS_IMAGE_TOPIC, "/rc_v2_ci/list/a", "", ""},
              {"Missing", video::ROS_IMAGE_TOPIC, "/rc_v2_ci/list/none", "", ""}};
  driver->setSourceConfig(cfg);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(cameras);
  exec.add_node(driver);
  // Not a reference taken up front: until the first write video_stream() is the
  // shared default instance.
  const auto status_now = [&]() -> const video::VideoStatus & { return sensors->video_stream().status(); };
  const auto deadline = std::chrono::steady_clock::now() + 6s;
  while (status_now().sources_size() < 2 && std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  const auto &status = status_now();
  ASSERT_EQ(status.sources_size(), 2);  // the hidden topic and the missing entry are not offered
  EXPECT_EQ(status.sources(0).name(), "/rc_v2_ci/list/b");
  EXPECT_EQ(status.sources(0).label(), "Second");
  EXPECT_EQ(status.sources(1).label(), "First");
}
