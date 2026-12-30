#include <algorithm>
#include "network/tls_credentials.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <mutex>

#include <cstdlib>
#include <fstream>
#include <cstring>
#include <unordered_set>
#include <stdexcept>
#include <optional>
#include <array>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <semaphore.h>
#include <thread>

#include "config/configprocessor.h"
#include "config/endpoint_bindings.h"
#include "network/networkcontroller.h"
#include "modules/battery/battery_state_node.h"
#include "modules/speech/speech_bridge_node.h"
#include "modules/audio/audio_stream_node.h"
#include "modules/chat/chat_bridge_node.h"
#include "modules/video/stream_pipeline_receiver.h"
#include "modules/video/video_control_node.h"
#include "modules/map/map_node.h"
#include "modules/basecontrol/basecontrol.h"
#include "modules/nav2/robot_navigator.h"

using namespace Robot;
using namespace std::chrono_literals;

namespace {

std::string loadVideoPipelineFromConfig(const std::string &config_path)
{
  std::ifstream file(config_path);
  if (!file.good()) {
    return "";
  }
  file.close();

  ConfigProcessor config(config_path);
  std::string src;
  std::string coding;
  std::string sink;

  if (config.searchString("Amur.gstreamer.src", src) != EXIT_SUCCESS) {
    return "";
  }
  if (config.searchString("Amur.gstreamer.coding", coding) != EXIT_SUCCESS) {
    return "";
  }
  if (config.searchString("Amur.gstreamer.sink", sink) != EXIT_SUCCESS) {
    return "";
  }

  return src + coding + sink;
}

std::string resolveVideoPipeline()
{
  const char *env_pipeline = std::getenv("RC_AGENT_GSTREAMER_PIPELINE");
  if (env_pipeline && *env_pipeline != '\0') {
    return std::string(env_pipeline);
  }

  return loadVideoPipelineFromConfig("robot.cfg");
}

// Advertise only semantic capabilities. ROS2/gRPC endpoints remain trusted local config.
std::optional<rc::api::v2::BaseInfo> configureRobotInfo(
    Sensors &sensors, ConfigProcessor &config,
    const BaseControlEndpointProfile &endpoints)
{
  std::string robot_id;
  if (config.searchString("Amur.API.robot_id", robot_id) != EXIT_SUCCESS ||
      robot_id.empty()) {
    throw std::invalid_argument("Amur.API.robot_id is required for RC API v2");
  }

  std::vector<std::string> capabilities;
  if (config.searchStringList("Amur.API.capabilities", capabilities) != EXIT_SUCCESS ||
      capabilities.empty()) {
    throw std::invalid_argument("Robot " + robot_id + ": Amur.API.capabilities must be a nonempty string list");
  }

  std::unordered_set<std::string> seen;
  bool manual_velocity = false;
  for (const auto &id : capabilities) {
    if (id.empty() || !seen.insert(id).second) {
      throw std::invalid_argument("Robot " + robot_id + ": empty/duplicate capability identifier");
    }
    manual_velocity |= (id == "manual.velocity");
  }

  std::vector<std::string> axes;
  if (manual_velocity) {
    if (config.searchStringList("Amur.API.velocity_axes", axes) != EXIT_SUCCESS ||
        axes.empty()) {
      throw std::invalid_argument("Robot " + robot_id + ": manual.velocity requires supported axes");
    }
    const std::unordered_set<std::string> allowed = {
      "linear.x", "linear.y", "linear.z", "angular.x", "angular.y", "angular.z"
    };
    std::unordered_set<std::string> axis_seen;
    for (const auto &axis : axes) {
      if (!allowed.count(axis) || !axis_seen.insert(axis).second) {
        throw std::invalid_argument("Robot " + robot_id + ": invalid or duplicate axis '" + axis + "'");
      }
    }
  }

  std::string name;
  if (config.searchString("Amur.API.display_name", name) != EXIT_SUCCESS ||
      name.empty()) {
    name = robot_id;
  }

  auto *info = sensors.mutable_robot_info();
  info->set_robot_id(robot_id);
  info->set_display_name(name);
  info->set_api_major(2);
  info->set_api_minor(1);
  for (const auto &id : capabilities) {
    auto *capability = info->add_capabilities();
    capability->set_id(id);
    if (id == "manual.velocity") {
      for (const auto &axis : axes) {
        capability->add_velocity_axes(axis);
      }
    }
  }
  std::optional<rc::api::v2::BaseInfo> base;
  if (manual_velocity) {
    using namespace rc::api::v2;
    const std::array<VelocityAxis, 6> ids{
      LINEAR_X, LINEAR_Y, LINEAR_Z, ANGULAR_X, ANGULAR_Y, ANGULAR_Z};
    const std::array<std::string, 6> names{
      "linear.x", "linear.y", "linear.z", "angular.x", "angular.y", "angular.z"};
    base.emplace();
    base->set_command_frame_id(endpoints.cmd_vel_frame);
    for (const auto &axis : axes) {
      const auto i = std::distance(names.begin(), std::find(names.begin(), names.end(), axis));
      std::string key = "Amur.API.base_limits." + axis;
      std::replace(key.begin() + std::string("Amur.API.base_limits.").size(), key.end(), '.', '_');
      float minimum = 0.0f, maximum = 0.0f;
      if (config.searchFloat(key + ".min", minimum) != EXIT_SUCCESS ||
          config.searchFloat(key + ".max", maximum) != EXIT_SUCCESS ||
          !std::isfinite(minimum) || !std::isfinite(maximum) ||
          minimum > 0.0f || maximum < 0.0f || minimum >= maximum) {
        throw std::invalid_argument("Invalid or missing signed SI bounds: " + key);
      }
      auto *limit = base->add_axis_limits();
      limit->set_axis(ids.at(i));
      limit->set_min_velocity(minimum);
      limit->set_max_velocity(maximum);
    }
    *info->mutable_base() = *base;
  }
  RCLCPP_INFO(rclcpp::get_logger("rc_agent"),
              "Announcing robot %s (%zu capabilities), RC API 2.1",
              robot_id.c_str(), capabilities.size());
  return base;
}

}  // namespace

/**
 * @brief Node that publishes the last connected IP address.
 *
 * The AddressSender node publishes a string message containing the last connected IP address
 * retrieved from the NetworkController at a rate of one message per second.
 */
class AddressSender : public rclcpp::Node {
public:
  /**
   * @brief Constructs a new AddressSender node.
   *
   * @param network Shared pointer to a NetworkController instance used to obtain the IP address.
   */
  AddressSender(std::shared_ptr<NetworkController> network) :
  network_(network),
  Node("address_sender")
  {
    publisher_ = this->create_publisher<std_msgs::msg::String>("remote_control_station/address", 10);

    // Start a timer to publish a message every second
    publish_timer_ = this->create_wall_timer(1s, std::bind(&AddressSender::publish_callback, this));
  }

private:
  /**
   * @brief Timer callback to publish the last connected IP address.
   *
   * This function retrieves the last connected IP from the NetworkController and publishes
   * it as a std_msgs::msg::String message.
   */
  void publish_callback() {
    message_.data = network_->getLastConnectedIP();
    publisher_->publish(message_);
    RCLCPP_DEBUG(this->get_logger(), "Publishing message: %s", message_.data.c_str());
  }

  std::shared_ptr<NetworkController> network_;                        ///< Shared pointer to the NetworkController.
  std_msgs::msg::String message_;                                     ///< Message object used for publishing the IP address.
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;     ///< Publisher for the IP address message.
  rclcpp::TimerBase::SharedPtr publish_timer_;                        ///< Timer for periodic publishing.
};


/**
 * @brief Main function that initializes ROS 2 nodes and runs the executor.
 *
 * The main function initializes the ROS 2 environment, creates several nodes (including the network controller,
 * map node, and navigator node), waits for a connection to the server, and then spins a multi-threaded executor.
 *
 * @param argc Argument count.
 * @param argv Argument vector.
 * @return int Exit status.
 */
namespace {
// SIGINT/SIGTERM are handled here instead of by rclcpp: rclcpp invalidates the
// context in its handler, after which the zero velocity published when the
// operator stream is revoked is silently dropped. Here the executor is
// cancelled first, the network is stopped (lease revoked, zero published
// while ROS still works), and only then is rclcpp shut down.
std::atomic<bool> g_stop_requested{false};
sem_t g_stop_semaphore;

void onStopSignal(int)
{
  g_stop_requested = true;
  sem_post(&g_stop_semaphore);  // async-signal-safe
}

void installStopHandlers()
{
  sem_init(&g_stop_semaphore, 0, 0);
  struct sigaction action {};
  action.sa_handler = onStopSignal;
  sigemptyset(&action.sa_mask);
  sigaction(SIGINT, &action, nullptr);
  sigaction(SIGTERM, &action, nullptr);
}
} // namespace

namespace {
int runAgent(int argc, char **argv, std::shared_ptr<NetworkController> &network_out);
} // namespace

/**
 * @brief Runs the agent; a fatal exception still stops the network threads.
 */
int main(int argc, char **argv)
{
  std::shared_ptr<NetworkController> network;
  try {
    return runAgent(argc, argv, network);
  } catch (const std::exception &error) {
    std::cerr << "rc_agent: fatal: " << error.what() << std::endl;
  } catch (...) {
    std::cerr << "rc_agent: fatal: unknown exception" << std::endl;
  }
  // Revoke the operator stream and join the gRPC/discovery threads instead of
  // std::terminate leaving them running.
  if (network) network->shutdown();
  if (rclcpp::ok()) rclcpp::shutdown();
  return EXIT_FAILURE;
}

namespace {
int runAgent(int argc, char **argv, std::shared_ptr<NetworkController> &network_out)
{
  // Initialize ROS 2 without its signal handlers (see onStopSignal).
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  installStopHandlers();
  if (!rclcpp::ok()) {
    std::cerr << "ROS2 initialization failed!" << std::endl;
    return 1;
  }

  auto paramNode = std::make_shared<rclcpp::Node>("rc_agent");
  const std::string param_pipeline =
    paramNode->declare_parameter<std::string>("video_pipeline", "");

  // Create shared pointers for Controls, Sensors, and Map data
  auto controlsPtr = std::make_shared<Controls>();
  auto sensorsPtr = std::make_shared<Sensors>();
  const std::string robot_config_path =
    paramNode->declare_parameter<std::string>("robot_config_path", "robot.cfg");
  ConfigProcessor endpoint_config(robot_config_path);
  const auto base_profile = loadBaseControlEndpointProfile(endpoint_config);
  const auto base_info = configureRobotInfo(*sensorsPtr, endpoint_config, base_profile);
  auto mapPtr = std::make_shared<GetMapResponse>();
  std::string video_pipeline = param_pipeline;
  if (video_pipeline.empty()) {
    video_pipeline = resolveVideoPipeline();
  }
  if (!video_pipeline.empty()) {
    sensorsPtr->mutable_video_stream()->set_pipeline(video_pipeline);
  }

  // Network ports from parameters
  int bcastPort = paramNode->declare_parameter<int>("network.bcast_port", 11111);
  int arpingPort = paramNode->declare_parameter<int>("network.arping_port", 11112);
  const int announcePeriodMs = paramNode->declare_parameter<int>("network.announce_period_ms", 3000);

  // Configured TLS is never downgraded to plaintext on failure.
  std::shared_ptr<grpc::ChannelCredentials> credentials;
  std::string configured_operator;
  bool tls_configured = false;
  try {
    const auto tls = rc::transport::loadTlsMaterial(endpoint_config);
    tls_configured = tls.has_value();
    if (tls) {
      credentials = rc::transport::makeTlsChannelCredentials(*tls);
      if (endpoint_config.searchString("Amur.Network.address", configured_operator) != EXIT_SUCCESS ||
          configured_operator.empty())
        throw std::runtime_error("TLS requires explicit Amur.Network.address (certificate hostname or IP:port)");
    } else {
      credentials = grpc::InsecureChannelCredentials();
      // Plaintext: an explicit operator (host:port) is optional; without it the
      // operator is taken from the first discovery reply.
      endpoint_config.searchString("Amur.Network.address", configured_operator);
    }
    if (!credentials) throw std::runtime_error("Cannot create configured gRPC credentials");
  } catch (const std::exception &error) {
    RCLCPP_ERROR(paramNode->get_logger(), "Network configuration rejected: %s", error.what());
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }
  auto network = std::make_shared<NetworkController>(controlsPtr, sensorsPtr, mapPtr, credentials);
  network_out = network;
  if (!tls_configured) {
    // No robot certificates: the robot is configured for plaintext. The
    // operator may still drive and navigate it, but the robot is announced
    // and shown as insecure. With TLS only authenticated peers may.
    network->setInsecureControl(true);
    RCLCPP_WARN(paramNode->get_logger(),
                "INSECURE: no TLS configured (Amur.Network.tls); the plaintext operator "
                "may drive and navigate this robot");
  }
  // Plaintext robots always announce themselves (operator "Available robots"):
  // broadcast on every interface plus Amur.Network.discovery_hosts and the
  // configured operator host, which reach operators behind a VPN. mTLS keeps
  // the explicit-address-only behaviour.
  const bool announce = !tls_configured;
  if (announce) {
    std::vector<std::string> discovery_hosts;
    endpoint_config.searchStringList("Amur.Network.discovery_hosts", discovery_hosts);
    if (!configured_operator.empty()) {
      const auto host = configured_operator.substr(0, configured_operator.rfind(':'));
      if (std::find(discovery_hosts.begin(), discovery_hosts.end(), host) == discovery_hosts.end())
        discovery_hosts.push_back(host);
    }
    network->startArpingService(bcastPort, arpingPort, std::move(discovery_hosts));
  }

  // Create an AddressSender node that publishes the last connected IP address
  auto addressSenderNode = std::make_shared<AddressSender>(network);
  auto relayNode = std::make_shared<rc::video_stream::VideoSourceRelay>("/rc_agent/video_source");
  auto videoControlNode = std::make_shared<rc::video_stream::VideoControlNode>(
    controlsPtr, sensorsPtr, network, relayNode);
  videoControlNode->initParamsClient();

  // Wait until the client successfully connects to the server
  while(true){
    if (!rclcpp::ok() || g_stop_requested) {
      network->shutdown();
      rclcpp::shutdown();
      return 0;
    }

    const int result = configured_operator.empty() ? network->runClient() : network->runClient(configured_operator);
    if(result == 0){
      std::cout << "Connection workers started" << std::endl;
      // Keep announcing (slower) so a restarted operator lists the robot again.
      if (announce) network->keepAnnouncing(std::chrono::milliseconds(std::max(announcePeriodMs, 500)));
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10)); // Wait 10 milliseconds
  }

  // ROS video telemetry and gRPC snapshots must use one shared Sensors mutex.
  auto pipelineReceiverNode = std::make_shared<StreamPipelineReceiver>(
    sensorsPtr, network->getClientInstance()->getMutex());

  // Battery telemetry is optional. A missing/empty libconfig topic means no
  // subscriber and no fabricated battery snapshot in the legacy Sensors wire.
  std::shared_ptr<BatteryStateNode> batteryStateNode;
  std::string battery_topic;
  ConfigProcessor battery_config(robot_config_path);
  // Camera list for the operator: auto-discovered or set by hand, with labels.
  try {
    videoControlNode->setSourceConfig(rc::video_stream::loadVideoSourceConfig(battery_config));
  } catch (const std::exception &error) {
    RCLCPP_ERROR(paramNode->get_logger(), "Amur.API.video ignored: %s", error.what());
  }
  if (battery_config.searchString("Amur.API.battery_topic", battery_topic) == EXIT_SUCCESS &&
      !battery_topic.empty()) {
    batteryStateNode = std::make_shared<BatteryStateNode>(
      sensorsPtr, network->getClientInstance()->getMutex(), battery_topic);
  }
  // Operator speech (capability "speech.tts") is optional too: both topics set
  // in libconfig enable the gateway to the robot TTS node.
  std::shared_ptr<SpeechBridgeNode> speechBridgeNode;
  std::string speech_say_topic, speech_stop_topic;
  if (battery_config.searchString("Amur.API.speech_say_topic", speech_say_topic) == EXIT_SUCCESS &&
      battery_config.searchString("Amur.API.speech_stop_topic", speech_stop_topic) == EXIT_SUCCESS &&
      !speech_say_topic.empty() && !speech_stop_topic.empty()) {
    speechBridgeNode = std::make_shared<SpeechBridgeNode>(
      controlsPtr, network->getClientInstance()->getMutex(), speech_say_topic, speech_stop_topic);
  }
  // Robot microphone (capability "audio.microphone"): group Amur.API.audio sets the
  // device and format; the operator only switches it on and off (Controls.audio).
  std::shared_ptr<rc::audio::AudioStreamNode> audioStreamNode;
  try {
    if (auto audio = rc::audio::loadAudioConfig(battery_config)) {
      std::weak_ptr<NetworkController> weak_network = network;
      audioStreamNode = std::make_shared<rc::audio::AudioStreamNode>(
        controlsPtr, sensorsPtr, network->getClientInstance()->getMutex(), *audio,
        [weak_network]() {
          auto net = weak_network.lock();
          return net ? net->getLastConnectedIP() : std::string();
        });
      std::vector<std::string> advertised;
      battery_config.searchStringList("Amur.API.capabilities", advertised);
      if (std::find(advertised.begin(), advertised.end(), rc::audio::kCapability) == advertised.end())
        RCLCPP_WARN(paramNode->get_logger(), "Amur.API.audio is set but \"%s\" is not in "
                    "Amur.API.capabilities: AmurCore will not offer the microphone",
                    rc::audio::kCapability);
    }
  } catch (const std::exception &error) {
    RCLCPP_ERROR(paramNode->get_logger(), "Robot microphone disabled: %s", error.what());
  }
  // Operator chat (capability "chat.text") is optional: command and reply topics
  // set in libconfig enable the gateway to a dialogue node (e.g. robot_planner nl_goal).
  std::shared_ptr<ChatBridgeNode> chatBridgeNode;
  std::string chat_command_topic, chat_reply_topic, chat_detail_topic;
  if (battery_config.searchString("Amur.API.chat_command_topic", chat_command_topic) == EXIT_SUCCESS &&
      battery_config.searchString("Amur.API.chat_reply_topic", chat_reply_topic) == EXIT_SUCCESS &&
      !chat_command_topic.empty() && !chat_reply_topic.empty()) {
    if (battery_config.searchString("Amur.API.chat_detail_topic", chat_detail_topic) != EXIT_SUCCESS) {
      chat_detail_topic.clear();
    }
    chatBridgeNode = std::make_shared<ChatBridgeNode>(
      controlsPtr, sensorsPtr, network->getClientInstance()->getMutex(),
      chat_command_topic, chat_reply_topic, chat_detail_topic);
  }
  // Robot-specific ROS2 bindings live in libconfig; ROS2 parameters remain
  // independently usable for runtime tuning. The defaults preserve dev wiring.
  const auto map_profile = loadMapEndpointProfile(endpoint_config);
  // Resolve all basecontrol endpoints from the same trusted libconfig
  // profile, including the two legacy auxiliary outputs.
  rclcpp::NodeOptions base_options;
  base_options.parameter_overrides({
    rclcpp::Parameter("basecontrol.odom_topic", base_profile.odom_topic),
    rclcpp::Parameter("basecontrol.cmd_vel_topic", base_profile.cmd_vel_topic),
    rclcpp::Parameter("basecontrol.cmd_vel_msg_type", base_profile.cmd_vel_type),
    rclcpp::Parameter("basecontrol.cmd_vel_frame_id", base_profile.cmd_vel_frame),
    rclcpp::Parameter("basecontrol.velocity_axes", [&]() {
      std::vector<std::string> axes;
      if (base_info) {
        const std::array<const char*, 6> names{
          "linear.x", "linear.y", "linear.z", "angular.x", "angular.y", "angular.z"};
        for (const auto &limit : base_info->axis_limits()) {
          axes.emplace_back(names.at(static_cast<std::size_t>(limit.axis()) - 1));
        }
      }
      return axes;
    }()),
    rclcpp::Parameter("basecontrol.cmd_vel_smoothed_topic", base_profile.cmd_vel_smoothed_topic),
    rclcpp::Parameter("basecontrol.cmd_vel_nav_topic", base_profile.cmd_vel_nav_topic)
  });
  rclcpp::NodeOptions map_options;
  map_options.parameter_overrides({
    rclcpp::Parameter("map.tf_map_frame", map_profile.tf_map_frame),
    rclcpp::Parameter("map.tf_robot_frame", map_profile.tf_robot_frame)
  });
  auto mapNode = std::make_shared<MapNode>(mapPtr, map_profile.map_topic,
                                           map_profile.zones_topic,
                                           network->getClientInstance()->getMapMutex(), map_options);
  mapNode->enableZoneRename(controlsPtr, network->getClientInstance()->getMutex(), map_profile.zones_topic);
  {
    // Goal status of the trusted Nav2 actions decides when the path is cleared.
    const auto nav_profile = loadNav2EndpointProfile(endpoint_config);
    mapNode->enablePlans(map_profile.plan_topic, map_profile.local_plan_topic,
                         {nav_profile.navigate_to_pose_action + "/_action/status",
                          nav_profile.navigate_through_poses_action + "/_action/status"});
  }
  std::shared_ptr<BaseControlNode> baseControlNode;
  if (base_info) {
    baseControlNode = std::make_shared<BaseControlNode>(
      nullptr, *network->getClientInstance()->getMutex(), base_options, &*base_info, sensorsPtr);
    std::weak_ptr<BaseControlNode> weak_base = baseControlNode;
    network->getClientInstance()->setVelocityCallbacks(
      [weak_base](const std::string &session, const std::string &lease, std::chrono::milliseconds duration) {
        auto base = weak_base.lock();
        return base && base->grantVelocityLease(session, lease, duration);
      },
      [weak_base](const rc::api::v2::VelocityCommand &cmd) {
        auto base = weak_base.lock();
        return base && base->applyVelocityCommand(cmd);
      },
      [weak_base]() {
        if (auto base = weak_base.lock()) base->revokeVelocityLease();
      });
    network->getClientInstance()->setVelocityLeaseRenewal(
      [weak_base](const std::string &session, const std::string &lease, std::chrono::milliseconds duration) {
        auto base = weak_base.lock();
        return base && base->renewVelocityLease(session, lease, duration);
      });
  }
  // Read the same trusted Nav2 profile used by the libconfig GTests.
  // These are gateway-local bindings, not remote-selected action names.
  const auto nav_profile = loadNav2EndpointProfile(endpoint_config);
  rclcpp::NodeOptions nav_options;
  nav_options.parameter_overrides({
    rclcpp::Parameter("nav2.navigate_to_pose_action", nav_profile.navigate_to_pose_action),
    rclcpp::Parameter("nav2.navigate_through_poses_action", nav_profile.navigate_through_poses_action),
    rclcpp::Parameter("nav2.follow_waypoints_action", nav_profile.follow_waypoints_action),
    rclcpp::Parameter("nav2.spin_action", nav_profile.spin_action),
    rclcpp::Parameter("nav2.initial_pose_topic", nav_profile.initial_pose_topic)
  });
  auto navigatorNode = std::make_shared<RobotNavigator>(
    "basic_navigator_node",
    controlsPtr, sensorsPtr,
    *network->getClientInstance()->getMutex(), nav_options
  );

  // Create a MultiThreadedExecutor
  rclcpp::executors::MultiThreadedExecutor executor;

  // Add the nodes to the executor
  executor.add_node(addressSenderNode);
  executor.add_node(pipelineReceiverNode);
  executor.add_node(relayNode);
  executor.add_node(videoControlNode);
  if (batteryStateNode) {
    executor.add_node(batteryStateNode);
  }
  if (speechBridgeNode) {
    executor.add_node(speechBridgeNode);
  }
  if (audioStreamNode) {
    executor.add_node(audioStreamNode);
  }
  if (chatBridgeNode) {
    executor.add_node(chatBridgeNode);
  }
  executor.add_node(mapNode);
  if (baseControlNode) {
    executor.add_node(baseControlNode);
  }
  executor.add_node(navigatorNode);

  // A stop signal cancels the executor; the thread is also released below
  // when spin() returns for another reason.
  // cancel() before spin() has started is lost, so repeat it until spin()
  // has returned.
  std::atomic<bool> spin_done{false};
  std::thread stop_watcher([&executor, &spin_done] {
    while (sem_wait(&g_stop_semaphore) != 0 && errno == EINTR) {}
    while (!spin_done) {
      executor.cancel();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  });

  auto release_watcher = [&] {
    spin_done = true;
    if (!g_stop_requested) sem_post(&g_stop_semaphore);
    stop_watcher.join();
  };
  // Spin the executor to keep the nodes running
  try {
    executor.spin();
  } catch (...) {
    release_watcher();  // a joinable std::thread would terminate on unwind
    throw;
  }
  release_watcher();

  // Stop the gRPC streams and discovery while ROS still works: revoking the
  // operator lease publishes a zero velocity. Then join their threads, so none
  // touches the nodes or protobufs destroyed when main returns.
  network->shutdown();

  // Shutdown the ROS 2 environment
  rclcpp::shutdown();

  return 0;
}
} // namespace
