// Dry-run integration: real gRPC peers and real ROS publishers on isolated topics.
// Only a synthetic Nav2 action server is used; no driver or joystick is started.
#include "modules/basecontrol/basecontrol.h"
#include "modules/nav2/robot_navigator.h"
#include <rclcpp_action/create_server.hpp>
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
void exerciseNavigation(const std::string& directory) {
    using Action = nav2_msgs::action::FollowWaypoints;
    using Goal = rclcpp_action::ServerGoalHandle<Action>;
    using PosesAction = nav2_msgs::action::NavigateThroughPoses;
    using PosesGoal = rclcpp_action::ServerGoalHandle<PosesAction>;
    const std::string endpoint = "/rc_v2_ci/navigation/follow_waypoints";
    const std::string poses_endpoint = "/rc_v2_ci/navigation/navigate_through_poses";

    grpc::SslServerCredentialsOptions tls;
    tls.pem_root_certs = pem(directory, "ca.pem");
    tls.pem_key_cert_pairs.push_back({pem(directory, "operator.key"), pem(directory, "operator.pem")});
    tls.client_certificate_request = GRPC_SSL_REQUEST_AND_REQUIRE_CLIENT_CERTIFICATE_AND_VERIFY;
    grpc::SslCredentialsOptions agent_tls{tls.pem_root_certs, pem(directory, "robot.key"), pem(directory, "robot.pem")};
    auto operator_commands = std::make_shared<Robot::Controls>();
    auto operator_sensors = std::make_shared<Robot::Sensors>();
    auto agent_commands = std::make_shared<Robot::Controls>();
    auto agent_sensors = std::make_shared<Robot::Sensors>();
    agent_sensors->mutable_robot_info()->set_robot_id("robot-001");
    agent_sensors->mutable_robot_info()->set_api_major(2);
    agent_sensors->mutable_robot_info()->set_api_minor(1);
    grpcServer svc;
    svc.setProtosPointers(operator_commands, operator_sensors, std::make_shared<map_service::GetMapResponse>());
    int port = 0;
    grpc::ServerBuilder builder;
    builder.AddListeningPort("127.0.0.1:0", grpc::SslServerCredentials(tls), &port);
    builder.RegisterService(&svc);
    auto server = builder.BuildAndStart();
    require(server && port > 0, "Cannot start navigation mTLS server");
    auto channel = grpc::CreateChannel("localhost:" + std::to_string(port), grpc::SslCredentials(agent_tls));
    require(channel->WaitForConnected(std::chrono::system_clock::now() + 3s), "Navigation mTLS handshake failed");
    grpcClient agent(channel, agent_commands, agent_sensors, std::make_shared<map_service::GetMapResponse>(), false);

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("nav2.follow_waypoints_action", endpoint),
        rclcpp::Parameter("nav2.navigate_through_poses_action", poses_endpoint)});
    auto navigator = std::make_shared<RobotNavigator>("rc_v2_navigation", agent_commands, agent_sensors,
                                                     *agent.getMutex(), options);
    auto fake_node = std::make_shared<rclcpp::Node>("rc_v2_fake_waypoints");
    std::shared_ptr<Goal> goal;
    unsigned accepted = 0, cancel_requests = 0;
    bool geometry_ok = true;
    auto action = rclcpp_action::create_server<Action>(
        fake_node, endpoint,
        [&](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> msg) {
            geometry_ok = geometry_ok && msg->poses.size() == 2 &&
                msg->poses[0].header.frame_id == "map" && msg->poses[0].pose.position.x == 1.25 &&
                msg->poses[1].header.frame_id == "map" && msg->poses[1].pose.position.y == -0.75;
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [&](const std::shared_ptr<Goal>) {
            ++cancel_requests;
            return rclcpp_action::CancelResponse::ACCEPT;
        },
        [&](const std::shared_ptr<Goal> handle) {
            ++accepted;
            goal = handle;
        });
    std::shared_ptr<PosesGoal> poses_goal;
    bool poses_geometry_ok = false;
    auto poses_action = rclcpp_action::create_server<PosesAction>(
        fake_node, poses_endpoint,
        [&](const rclcpp_action::GoalUUID &, std::shared_ptr<const PosesAction::Goal> msg) {
            poses_geometry_ok = msg->poses.size() == 2 &&
                msg->poses[0].header.frame_id == "map" && msg->poses[0].pose.position.x == 2.5 &&
                msg->poses[0].pose.orientation.w == 1.0 &&
                msg->poses[1].header.frame_id == "map" && msg->poses[1].pose.position.y == 0.625 &&
                msg->poses[1].pose.orientation.w == 1.0;
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](const std::shared_ptr<PosesGoal>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [&](const std::shared_ptr<PosesGoal> handle) { poses_goal = handle; });
    auto probe = rclcpp_action::create_client<Action>(navigator, endpoint);
    auto poses_probe = rclcpp_action::create_client<PosesAction>(navigator, poses_endpoint);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(navigator);
    executor.add_node(fake_node);
    const auto until = [&](auto predicate, std::chrono::milliseconds limit = 2s) {
        const auto end = std::chrono::steady_clock::now() + limit;
        while (!predicate() && std::chrono::steady_clock::now() < end) {
            executor.spin_some();
            std::this_thread::sleep_for(5ms);
        }
        return predicate();
    };
    require(until([&] {
        return probe->action_server_is_ready() && poses_probe->action_server_is_ready();
    }, 3s), "Fake navigation action servers not discovered");
    const auto write = [&](Navigation::NavCommandRequest req) {
        std::lock_guard<std::mutex> lock(svc.getMutex());
        *operator_commands->mutable_navcontrol() = std::move(req);
    };
    const auto read = [&] {
        std::lock_guard<std::mutex> lock(svc.getMutex());
        return operator_sensors->navcontrolstatus();
    };
    const auto state = [&](const std::string &id, Navigation::CommandStatus status) {
        const auto result = read();
        return result.command_id() == id && result.status() == status;
    };
    std::thread link([&] { agent.DataStreamExchange(); });
    const bool connected = until([&] {
        std::lock_guard<std::mutex> lock(svc.getMutex());
        return operator_sensors->has_robot_info();
    });

    Navigation::NavCommandRequest route;
    route.set_command_id("request-1");
    route.set_request_feedback(true);
    auto *pose = route.mutable_follow_waypoints()->add_waypoints();
    pose->set_x(1.25);
    pose->set_orientation_w(1.0);
    pose = route.mutable_follow_waypoints()->add_waypoints();
    pose->set_y(-0.75);
    pose->set_orientation_w(1.0);
    write(route);
    const bool accepted_first = until([&] {
        return accepted == 1 && navigator->hasAcceptedGoal() && state("request-1", Navigation::IN_PROGRESS);
    });
    bool feedback = false, success = false, dedup = false;
    if (accepted_first) {
        const auto request_feedback = std::make_shared<Action::Feedback>();
        request_feedback->current_waypoint = 1;
        // Do not flood the executor with feedback while the goal response is
        // pending. Send at a bounded 10 Hz once accepted.
        auto next_feedback = std::chrono::steady_clock::now();
        feedback = until([&] {
            const auto result = read();
            if (result.command_id() == "request-1" && result.response().has_follow_waypoints_feedback() &&
                result.response().follow_waypoints_feedback().current_waypoint() == 1) return true;
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_feedback) {
                goal->publish_feedback(request_feedback);
                next_feedback = now + 100ms;
            }
            return false;
        });
        goal->succeed(std::make_shared<Action::Result>());
        success = until([&] { return state("request-1", Navigation::SUCCESS); });
        dedup = !until([&] { return accepted > 1; }, 450ms);
    }

    route.set_command_id("request-2"); // same points, fresh explicit request
    write(route);
    const bool accepted_second = until([&] {
        return accepted == 2 && navigator->hasAcceptedGoal() && state("request-2", Navigation::IN_PROGRESS);
    });
    Navigation::NavCommandRequest cancel;
    cancel.set_command_id("cancel-2");
    cancel.mutable_cancel_task();
    write(cancel);
    const bool pending_cancel = accepted_second && until([&] {
        return goal->is_canceling() && state("cancel-2", Navigation::IN_PROGRESS);
    });
    if (pending_cancel) goal->canceled(std::make_shared<Action::Result>());
    const bool canceled = pending_cancel && until([&] { return state("cancel-2", Navigation::CANCELED); });

    route.set_command_id("request-3");
    write(route);
    const bool accepted_third = until([&] {
        return accepted == 3 && navigator->hasAcceptedGoal() && state("request-3", Navigation::IN_PROGRESS);
    });
    if (accepted_third) goal->abort(std::make_shared<Action::Result>());
    const bool aborted = accepted_third && until([&] { return state("request-3", Navigation::FAILURE); });

    Navigation::NavCommandRequest through_poses;
    through_poses.set_command_id("poses-1");
    through_poses.set_request_feedback(true);
    auto *via = through_poses.mutable_go_through_poses()->add_poses();
    via->set_x(2.5);
    via->set_orientation_w(1.0);
    via = through_poses.mutable_go_through_poses()->add_poses();
    via->set_y(0.625);
    via->set_orientation_w(1.0);
    write(through_poses);
    const bool poses_accepted = until([&] {
        return poses_goal && navigator->hasAcceptedGoal() && state("poses-1", Navigation::IN_PROGRESS);
    });
    bool poses_feedback = false, poses_succeeded = false;
    if (poses_accepted) {
        const auto update = std::make_shared<PosesAction::Feedback>();
        update->current_pose.header.frame_id = "map";
        update->current_pose.pose.position.x = 1.875;
        update->current_pose.pose.position.y = 0.125;
        auto next_feedback = std::chrono::steady_clock::now();
        poses_feedback = until([&] {
            const auto result = read();
            const auto &response = result.response();
            if (result.command_id() == "poses-1" && response.has_go_through_poses_feedback()) {
                const auto &current_pose = response.go_through_poses_feedback().current_pose();
                if (current_pose.x() == 1.875 && current_pose.y() == 0.125) return true;
            }
            const auto now = std::chrono::steady_clock::now();
            if (now >= next_feedback) {
                poses_goal->publish_feedback(update);
                next_feedback = now + 100ms;
            }
            return false;
        });
        poses_goal->succeed(std::make_shared<PosesAction::Result>());
        poses_succeeded = until([&] { return state("poses-1", Navigation::SUCCESS); });
    }

    route.set_command_id("request-4");
    write(route);
    const bool accepted_fourth = until([&] {
        return accepted == 4 && navigator->hasAcceptedGoal() && state("request-4", Navigation::IN_PROGRESS);
    });
    agent.stopStream(); // the goal must not keep running after the authenticated link is gone
    link.join();
    const bool disconnect_cancel = accepted_fourth && until([&] { return goal->is_canceling(); });
    if (disconnect_cancel) goal->canceled(std::make_shared<Action::Result>());
    const bool cleared = until([&] {
        std::lock_guard<std::mutex> lock(svc.getMutex());
        return !operator_commands->has_navcontrol() && !operator_sensors->has_navcontrolstatus();
    });
    server->Shutdown();
    require(connected && accepted_first && geometry_ok, "Waypoints did not reach fake Nav2 in the map frame");
    require(feedback, "Matching Nav2 waypoint feedback did not reach the operator");
    require(success, "Matching terminal Nav2 success did not reach the operator");
    require(dedup && accepted_second, "Repeated snapshots replayed a route or a fresh identical route was ignored");
    require(aborted, "A real aborted action did not return matching failure");
    require(canceled && cancel_requests == 2, "Cancellation did not wait for actual Nav2 result or was repeated");
    require(disconnect_cancel && cleared, "Disconnect did not cancel active goal and clear its snapshots");
    require(poses_accepted && poses_geometry_ok,
            "NavigateThroughPoses did not receive both ordered map poses");
    require(poses_feedback && poses_succeeded,
            "NavigateThroughPoses did not return matching pose feedback and real success");
    std::cout << "mTLS to isolated fake NavigateThroughPoses: ordered map poses, pose feedback and result PASS\n";
    std::cout << "mTLS to isolated fake Nav2: map waypoints, feedback, success, failure, dedup, cancel and disconnect PASS\n";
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
        exerciseNavigation(argv[1]);
        rclcpp::shutdown();
        std::cout << "mTLS to isolated ROS DDS: release, TTL, disconnect, no base PASS\n";
    } catch (const std::exception& e) {
        if (rclcpp::ok()) rclcpp::shutdown();
        std::cerr << e.what() << '\n';
        return 1;
    }
}
