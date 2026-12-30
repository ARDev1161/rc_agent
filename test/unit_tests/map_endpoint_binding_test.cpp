#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <mutex>
#include <memory>
#include <stdexcept>
#include <chrono>
#include <thread>
#include <functional>
#include <cstdint>
#include "modules/map/map_node.h"
#include "modules/map/path_downsample.h"
#include <tf2_ros/static_transform_broadcaster.h>

class MapEndpointBindingTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
};

TEST_F(MapEndpointBindingTest, LegacyProfile)
{
    auto map = std::make_shared<GetMapResponse>();
    auto mutex = std::make_shared<std::mutex>();
    MapNode node(map, "/map", "/mapannotator/rc_agent_zones", mutex);
    EXPECT_EQ(node.get_subscriptions_info_by_topic("/map").size(), 1u);
    EXPECT_EQ(node.get_parameter("map.tf_map_frame").as_string(), "map");
    EXPECT_EQ(node.get_parameter("map.tf_robot_frame").as_string(), "base_link");
}

TEST_F(MapEndpointBindingTest, AlternateRobotProfile)
{
    auto map = std::make_shared<GetMapResponse>();
    auto mutex = std::make_shared<std::mutex>();
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        rclcpp::Parameter("map.tf_map_frame", "robot_b/map"),
        rclcpp::Parameter("map.tf_robot_frame", "robot_b/base_link")
    });
    MapNode node(map, "/robot_b/map", "/robot_b/zones", mutex, options);
    EXPECT_EQ(node.get_subscriptions_info_by_topic("/robot_b/map").size(), 1u);
    EXPECT_EQ(node.get_subscriptions_info_by_topic("/robot_b/zones").size(), 1u);
    EXPECT_EQ(node.get_parameter("map.tf_map_frame").as_string(), "robot_b/map");
    EXPECT_EQ(node.get_parameter("map.tf_robot_frame").as_string(), "robot_b/base_link");
}

TEST_F(MapEndpointBindingTest, EmptyFrameRejected)
{
    auto map = std::make_shared<GetMapResponse>();
    auto mutex = std::make_shared<std::mutex>();
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("map.tf_robot_frame", "")});
    EXPECT_THROW(MapNode(map, "/map", "/zones", mutex, options), std::invalid_argument);
}


// P2: simultaneous ROS2 map profiles must not cross-populate their protobuf
// snapshots. A later update to A must leave B's sequence and payload intact.
TEST_F(MapEndpointBindingTest, TwoProfilesKeepOccupancyGridSnapshotsIsolated)
{
    using Grid = nav_msgs::msg::OccupancyGrid;
    auto snapshot_a = std::make_shared<GetMapResponse>();
    auto snapshot_b = std::make_shared<GetMapResponse>();
    auto mutex_a = std::make_shared<std::mutex>();
    auto mutex_b = std::make_shared<std::mutex>();
    auto node_a = std::make_shared<MapNode>(
        snapshot_a, "/profile_a/map", "/profile_a/zones", mutex_a);
    auto node_b = std::make_shared<MapNode>(
        snapshot_b, "/profile_b/map", "/profile_b/zones", mutex_b);
    auto publisher_node = std::make_shared<rclcpp::Node>("two_profile_map_publisher");
    auto publisher_a = publisher_node->create_publisher<Grid>("/profile_a/map", 10);
    auto publisher_b = publisher_node->create_publisher<Grid>("/profile_b/map", 10);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node_a);
    executor.add_node(node_b);
    executor.add_node(publisher_node);

    auto make_grid = [](int value) {
        Grid grid;
        grid.header.frame_id = "map";
        grid.info.width = 1;
        grid.info.height = 1;
        grid.info.resolution = 0.1f;
        grid.info.origin.orientation.w = 1.0;
        grid.data.push_back(static_cast<int8_t>(value));
        return grid;
    };
    const auto grid_a = make_grid(11);
    const auto grid_b = make_grid(22);
    auto spin_until = [&](const std::function<bool()> &predicate) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!predicate() && std::chrono::steady_clock::now() < deadline) {
            publisher_a->publish(grid_a);
            publisher_b->publish(grid_b);
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        return predicate();
    };
    ASSERT_TRUE(spin_until([&] {
        return snapshot_a->map_seq() > 0 && snapshot_b->map_seq() > 0;
    }));
    EXPECT_EQ(static_cast<unsigned char>(snapshot_a->map().data()[0]), 11u);
    EXPECT_EQ(static_cast<unsigned char>(snapshot_b->map().data()[0]), 22u);

    // Drain queued initial samples before checking that only A changes.
    for (int i = 0; i < 20; ++i) executor.spin_some();
    const auto b_sequence = snapshot_b->map_seq();
    const auto updated_a = make_grid(33);
    const auto a_sequence = snapshot_a->map_seq();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (snapshot_a->map_seq() == a_sequence &&
           std::chrono::steady_clock::now() < deadline) {
        publisher_a->publish(updated_a);
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    ASSERT_GT(snapshot_a->map_seq(), a_sequence);
    EXPECT_EQ(static_cast<unsigned char>(snapshot_a->map().data()[0]), 33u);
    EXPECT_EQ(snapshot_b->map_seq(), b_sequence);
    EXPECT_EQ(static_cast<unsigned char>(snapshot_b->map().data()[0]), 22u);
}


TEST(PathDownsample, SpacingKeepsEndsAndCapsLength)
{
    using rc::map::PathPoint;
    std::vector<PathPoint> line;
    for (int i = 0; i <= 1200; ++i) line.push_back({i * 0.01, 0.0});  // 12 m at 1 cm
    auto spaced = rc::map::downsamplePath(line, 0.05, 1000);
    EXPECT_EQ(spaced.size(), 241u);
    EXPECT_DOUBLE_EQ(spaced.front().x, 0.0);
    EXPECT_DOUBLE_EQ(spaced.back().x, 12.0);
    auto capped = rc::map::downsamplePath(line, 0.05, 50);
    EXPECT_EQ(capped.size(), 50u);
    EXPECT_DOUBLE_EQ(capped.back().x, 12.0);
    line[5].x = std::nan("");
    EXPECT_EQ(rc::map::downsamplePath(line, 0.0, 5000).size(), 1200u);
    EXPECT_TRUE(rc::map::downsamplePath({}, 0.05, 10).empty());
}

// Global plan is forwarded downsampled, the odom-frame local plan is moved to
// map, and the end of the goal (action status) clears both with a new seq.
TEST_F(MapEndpointBindingTest, NavPlansForwardedAndClearedWhenGoalEnds)
{
    using nav_msgs::msg::Path;
    using action_msgs::msg::GoalStatus;
    using action_msgs::msg::GoalStatusArray;
    auto snapshot = std::make_shared<GetMapResponse>();
    auto mutex = std::make_shared<std::mutex>();
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("map.local_plan_period_ms", 0)});
    auto node = std::make_shared<MapNode>(snapshot, "/plan_test/map", "/plan_test/zones", mutex, options);
    node->enablePlans("/plan_test/plan", "/plan_test/local_plan", {"/plan_test/nav/_action/status"});
    ASSERT_TRUE(snapshot->has_plan());
    EXPECT_EQ(snapshot->plan().points_size(), 0);
    const auto initial_seq = snapshot->plan_seq();

    auto pub_node = std::make_shared<rclcpp::Node>("plan_test_publisher");
    auto plan_pub = pub_node->create_publisher<Path>("/plan_test/plan", rclcpp::QoS(1).reliable());
    auto local_pub = pub_node->create_publisher<Path>("/plan_test/local_plan", rclcpp::QoS(1).best_effort());
    auto status_pub = pub_node->create_publisher<GoalStatusArray>(
        "/plan_test/nav/_action/status", rclcpp::QoS(1).reliable().transient_local());
    tf2_ros::StaticTransformBroadcaster tf_pub(pub_node);
    geometry_msgs::msg::TransformStamped map_odom;
    map_odom.header.frame_id = "map";
    map_odom.child_frame_id = "odom";
    map_odom.transform.translation.x = 10.0;
    map_odom.transform.rotation.z = std::sqrt(0.5);  // +90 deg
    map_odom.transform.rotation.w = std::sqrt(0.5);
    tf_pub.sendTransform(map_odom);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(pub_node);
    auto spin_until = [&](const std::function<void()> &publish, const std::function<bool()> &done) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!done() && std::chrono::steady_clock::now() < deadline) {
            publish();
            executor.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
        return done();
    };

    GoalStatusArray active;
    active.status_list.resize(1);
    active.status_list[0].status = GoalStatus::STATUS_EXECUTING;
    Path plan;
    plan.header.frame_id = "map";
    for (int i = 0; i <= 1000; ++i) {
        geometry_msgs::msg::PoseStamped p;
        p.pose.position.x = i * 0.01;
        p.pose.position.y = 1.0;
        plan.poses.push_back(p);
    }
    ASSERT_TRUE(spin_until([&] { status_pub->publish(active); plan_pub->publish(plan); },
                           [&] { std::lock_guard<std::mutex> l(*mutex); return snapshot->plan().points_size() > 0; }));
    {
        std::lock_guard<std::mutex> l(*mutex);
        EXPECT_EQ(snapshot->plan().frame_id(), "map");
        // 10 m of 1 cm poses at >= 5 cm (float steps may skip to 6 cm).
        EXPECT_GE(snapshot->plan().points_size(), 160);
        EXPECT_LE(snapshot->plan().points_size(), 201);
        EXPECT_DOUBLE_EQ(snapshot->plan().points(0).x(), 0.0);
        EXPECT_DOUBLE_EQ(snapshot->plan().points(snapshot->plan().points_size() - 1).x(), 10.0);
        EXPECT_GT(snapshot->plan_seq(), initial_seq);
    }

    Path local;
    local.header.frame_id = "odom";
    geometry_msgs::msg::PoseStamped lp;
    lp.pose.position.x = 1.0;
    local.poses.push_back(lp);
    ASSERT_TRUE(spin_until([&] { local_pub->publish(local); },
                           [&] { std::lock_guard<std::mutex> l(*mutex); return snapshot->local_plan().points_size() == 1; }));
    {
        std::lock_guard<std::mutex> l(*mutex);
        EXPECT_NEAR(snapshot->local_plan().points(0).x(), 10.0, 1e-6);  // odom (1,0) -> map (10,1)
        EXPECT_NEAR(snapshot->local_plan().points(0).y(), 1.0, 1e-6);
        EXPECT_GE(snapshot->plan().points_size(), 160);
    }

    GoalStatusArray done;
    done.status_list.resize(1);
    done.status_list[0].status = GoalStatus::STATUS_SUCCEEDED;
    std::uint64_t seq_before;
    { std::lock_guard<std::mutex> l(*mutex); seq_before = snapshot->plan_seq(); }
    ASSERT_TRUE(spin_until([&] { status_pub->publish(done); },
                           [&] { std::lock_guard<std::mutex> l(*mutex); return snapshot->plan().points_size() == 0; }));
    std::lock_guard<std::mutex> l(*mutex);
    EXPECT_TRUE(snapshot->has_plan());
    EXPECT_EQ(snapshot->local_plan().points_size(), 0);
    EXPECT_GT(snapshot->plan_seq(), seq_before);
}
