// Dry-run integration: real gRPC peers and real ROS publishers on isolated topics.
// No robot driver, Nav2 action server, or joystick device is started.
#include "modules/basecontrol/basecontrol.h"
#include "network/client.h"
#include "amurcore_peer_server.h"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
namespace v2 = rc::api::v2;
namespace {
enum class Case { Release, Expiry, Disconnect, NoBase };

void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
std::string pem(const std::string& directory, const char* file) {
    std::ifstream in(directory + '/' + file);
    require(in.good(), "Cannot open temporary test credentials");
    return {std::istreambuf_iterator<char>(in), {}};
}

bool isZero(const geometry_msgs::msg::Twist& v) {
    return v.linear.x == 0 && v.linear.y == 0 && v.linear.z == 0 &&
           v.angular.x == 0 && v.angular.y == 0 && v.angular.z == 0;
}

void exercise(const std::string& directory, Case scenario, const std::string& name) {
    const bool has_base = scenario != Case::NoBase;
    const bool omni = scenario == Case::Expiry;
    const double want_y = omni ? 0.05 : 0.0;
    const std::string root = "/rc_v2_ci/" + name;
    grpc::SslServerCredentialsOptions server_tls;
    server_tls.pem_root_certs = pem(directory, "ca.pem");
    server_tls.pem_key_cert_pairs.push_back(
        {pem(directory, "operator.key"), pem(directory, "operator.pem")});
    server_tls.client_certificate_request = GRPC_SSL_REQUEST_AND_REQUIRE_CLIENT_CERTIFICATE_AND_VERIFY;
    grpc::SslCredentialsOptions client_tls{
        server_tls.pem_root_certs, pem(directory, "robot.key"), pem(directory, "robot.pem")};

    auto operator_commands = std::make_shared<Robot::Controls>();
    auto operator_sensors = std::make_shared<Robot::Sensors>();
    auto agent_sensors = std::make_shared<Robot::Sensors>();
    auto agent_commands = std::make_shared<Robot::Controls>();
    auto* info = agent_sensors->mutable_robot_info();
    info->set_robot_id("robot-001"); // matches the temporary robot certificate SAN
    info->set_api_major(2);
    info->set_api_minor(1);
    if (has_base) {
        auto* profile = info->mutable_base();
        profile->set_command_frame_id("base_link");
        for (const auto axis : std::vector<v2::VelocityAxis>{v2::LINEAR_X, v2::LINEAR_Y, v2::ANGULAR_Z}) {
            if (!omni && axis == v2::LINEAR_Y) continue;
            auto* limit = profile->add_axis_limits();
            limit->set_axis(axis);
            limit->set_min_velocity(-0.2);
            limit->set_max_velocity(0.2);
        }
    }

    grpcServer svc;
    svc.setProtosPointers(operator_commands, operator_sensors,
                          std::make_shared<map_service::GetMapResponse>());
    std::atomic<unsigned> ticks{0}, granted{0}, applied{0};
    std::atomic<bool> holding_reply{false}, stalled_once{false};
    svc.setSensorsUpdatedCallback([&] {
        // Called outside the operator mutex, after copying the current reply.
        // Withhold a network response without taking a robot or UI lock.
        if (scenario == Case::Expiry && applied.load() && !stalled_once.exchange(true)) {
            holding_reply = true;
            std::this_thread::sleep_for(650ms);
            holding_reply = false;
        }
        std::lock_guard<std::mutex> lock(svc.getMutex());
        const auto tick = ++ticks;
        const bool pressed = tick > 1 && (!applied.load() || scenario == Case::Disconnect);
        auto& intent = svc.getTeleopIntent();
        intent.sample_time = TeleopIntent::Clock::now();
        intent.deadman_released = !pressed;
        operator_commands->set_request_velocity_lease(pressed);
        operator_commands->clear_velocity_command();
        if (!pressed || !operator_sensors->has_velocity_lease()) return;
        const auto& grant = operator_sensors->velocity_lease();
        auto* cmd = operator_commands->mutable_velocity_command();
        cmd->set_robot_id(grant.robot_id());
        cmd->set_session_id(grant.session_id());
        cmd->set_lease_id(grant.lease_id());
        cmd->set_deadman(true);
        cmd->mutable_velocity()->set_frame_id("base_link");
        cmd->mutable_velocity()->mutable_linear()->set_x(0.12);
        cmd->mutable_velocity()->mutable_linear()->set_y(want_y);
        cmd->mutable_velocity()->mutable_angular()->set_z(-0.09);
    });

    int port = 0;
    grpc::ServerBuilder builder;
    builder.AddListeningPort("127.0.0.1:0", grpc::SslServerCredentials(server_tls), &port);
    builder.RegisterService(&svc);
    auto server = builder.BuildAndStart();
    require(server && port > 0, "Cannot start isolated mTLS server");
    auto channel = grpc::CreateChannel("localhost:" + std::to_string(port),
                                       grpc::SslCredentials(client_tls));
    require(channel->WaitForConnected(std::chrono::system_clock::now() + 3s), "mTLS handshake failed");
    grpcClient agent(channel, agent_commands, agent_sensors,
                     std::make_shared<map_service::GetMapResponse>(), false);
    Base::BaseControl legacy_state;
    std::shared_ptr<BaseControlNode> base;
    rclcpp::executors::SingleThreadedExecutor executor;
    if (has_base) {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            rclcpp::Parameter("basecontrol.odom_topic", root + "/odom"),
            rclcpp::Parameter("basecontrol.cmd_vel_topic", root + "/velocity"),
            rclcpp::Parameter("basecontrol.cmd_vel_smoothed_topic", root + "/smoothed"),
            rclcpp::Parameter("basecontrol.cmd_vel_nav_topic", root + "/nav"),
            rclcpp::Parameter("basecontrol.velocity_axes", omni
                ? std::vector<std::string>{"linear.x", "linear.y", "angular.z"}
                : std::vector<std::string>{"linear.x", "angular.z"})});
        base = std::make_shared<BaseControlNode>(&legacy_state, *agent.getMutex(), options, &info->base());
        executor.add_node(base);
    }
    agent.setVelocityCallbacks(
        [&](const std::string& session, const std::string& lease, std::chrono::milliseconds duration) {
            ++granted;
            return base && base->grantVelocityLease(session, lease, duration);
        },
        [&](const v2::VelocityCommand& cmd) {
            if (!base || !base->applyVelocityCommand(cmd)) return false;
            ++applied;
            return true;
        },
        [&] { if (base) base->revokeVelocityLease(); });

    auto observer = std::make_shared<rclcpp::Node>("rc_v2_ci_" + name);
    std::vector<geometry_msgs::msg::Twist> commands;
    bool stop_while_reply_held = false;
    auto sub = observer->create_subscription<geometry_msgs::msg::Twist>(
        root + "/velocity", 10, [&](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
            commands.push_back(*msg);
            if (isZero(*msg) && holding_reply.load()) stop_while_reply_held = true;
        });
    executor.add_node(observer);
    const auto until = [&](auto done, std::chrono::milliseconds limit) {
        const auto end = std::chrono::steady_clock::now() + limit;
        while (!done() && std::chrono::steady_clock::now() < end) {
            executor.spin_some();
            std::this_thread::sleep_for(2ms);
        }
        return done();
    };
    if (has_base)
        require(until([&] { return base->count_subscribers(root + "/velocity") > 0; }, 3s),
                "DDS observer could not match the test publisher");

    std::thread exchange([&] { agent.DataStreamExchange(); });
    bool observed = until([&] { return has_base ? !commands.empty() : ticks.load() >= 8; }, 3s);
    if (scenario == Case::Disconnect) server->Shutdown(std::chrono::system_clock::now());
    const bool zero = has_base && until([&] {
        return commands.size() > 1 && isZero(commands.back());
    }, 2s);
    agent.stopStream();
    exchange.join();
    if (scenario != Case::Disconnect) server->Shutdown();
    require(observed, "No DDS command or no-base telemetry exchange");
    if (!has_base) {
        require(granted.load() == 0 && commands.empty(), "Robot without base acquired velocity authority");
        return;
    }
    require(applied.load() > 0 && zero, "Did not see network command followed by DDS stop");
    require(commands.front().linear.x == 0.12 && commands.front().linear.y == want_y &&
            commands.front().angular.z == -0.09, "SI axes at the DDS output do not match the profile");
    require(scenario != Case::Expiry || stop_while_reply_held, "TTL stop was not emitted during network stall");
}
} // namespace

int main(int argc, char** argv) {
    try {
        const char* local = std::getenv("ROS_LOCALHOST_ONLY");
        require(argc == 2 && local && std::string(local) == "1",
                "Run only on localhost with temporary credentials");
        rclcpp::init(0, nullptr);
        exercise(argv[1], Case::Release, "diff_release");
        exercise(argv[1], Case::Expiry, "omni_expiry");
        exercise(argv[1], Case::Disconnect, "diff_disconnect");
        exercise(argv[1], Case::NoBase, "no_base");
        rclcpp::shutdown();
        std::cout << "mTLS to isolated ROS DDS: release, TTL, disconnect, no base PASS\n";
    } catch (const std::exception& e) {
        if (rclcpp::ok()) rclcpp::shutdown();
        std::cerr << e.what() << '\n';
        return 1;
    }
}
