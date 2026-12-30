#include "map_node.h"
#include "path_downsample.h"
#include <cmath>
#include <stdexcept>
#ifdef HAVE_NLOHMANN_JSON
#include <nlohmann/json.hpp>
#endif

MapNode::MapNode(std::shared_ptr<GetMapResponse> mapPtr,
                 std::string mapTopicName,
                 std::string zonesTopicName,
                 std::shared_ptr<std::mutex> grpc_mutex,
                 const rclcpp::NodeOptions & options)
    : rclcpp::Node("map_node", options),
      proto_map_(mapPtr),
      grpc_mutex_(grpc_mutex),
      tf_buffer_(this->get_clock()) // Initialize tf_buffer_ with node's clock
{
    map_tf_frame_ = this->declare_parameter<std::string>("map.tf_map_frame", "map");
    robot_tf_frame_ = this->declare_parameter<std::string>("map.tf_robot_frame", "base_link");
    if (map_tf_frame_.empty() || robot_tf_frame_.empty()) {
        throw std::invalid_argument("MapNode TF2 frame names must not be empty");
    }
    if (mapTopicName.empty() || zonesTopicName.empty()) {
        throw std::invalid_argument("MapNode topic names must not be empty");
    }
    // Create a subscription for nav_msgs::msg::OccupancyGrid messages
    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        mapTopicName,
        10,
        std::bind(&MapNode::map_callback, this, std::placeholders::_1)
    );
    zones_sub_ = this->create_subscription<std_msgs::msg::String>(
        zonesTopicName,
        10,
        std::bind(&MapNode::zones_callback, this, std::placeholders::_1)
    );

    tfUpdateDelayMs = this->declare_parameter("pose_update_ms", tfUpdateDelayMs);
    // Create a timer with a period defined by tfUpdateDelayMs
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(tfUpdateDelayMs),
        std::bind(&MapNode::tfUpdateCallback, this)
    );
    // Last: nothing below may throw (see tf_listener_ in map_node.h).
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(tf_buffer_);

    RCLCPP_INFO(this->get_logger(), "MapNode subscribed to %s and %s",
                mapTopicName.c_str(), zonesTopicName.c_str());
}

void MapNode::enableZoneRename(std::shared_ptr<Robot::Controls> controls,
                               std::shared_ptr<std::mutex> lock, const std::string &topic)
{
    rename_pub_ = create_publisher<std_msgs::msg::String>(topic + "/rename", 10);
    rename_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this, controls, lock]() {
        Robot::ZoneRename r;
        {
            std::lock_guard<std::mutex> guard(*lock);
            if (!controls->has_zone_rename()) return;
            r = controls->zone_rename();
        }
        if (r.request_id().empty() || last_rename_ == r.request_id() || !r.zone_id() ||
            r.name().empty() || r.name().size() > 128 || r.expected_name().size() > 512 ||
            r.name().find_first_of("\r\n") != std::string::npos ||
            r.expected_name().find_first_of("\r\n") != std::string::npos) return;
        if (!rename_pub_->get_subscription_count()) return;
        std_msgs::msg::String msg;
        msg.data = std::to_string(r.zone_id()) + "\n" + r.expected_name() + "\n" + r.name();
        rename_pub_->publish(msg);
        last_rename_ = r.request_id();
    });
}

void MapNode::map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    RCLCPP_DEBUG(this->get_logger(), "MapHandler received new map data");
    {
        std::lock_guard<std::mutex> lock(*grpc_mutex_);
        fillOccupancyGridProtobuf(*proto_map_->mutable_map(), msg);
        proto_map_->set_map_seq(++map_seq_);
    }
}

void MapNode::zones_callback(const std_msgs::msg::String::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(*grpc_mutex_);
    if (!msg) {
        proto_map_->clear_zone_map();
        proto_map_->set_zone_seq(++zone_seq_);
        return;
    }

#ifdef HAVE_NLOHMANN_JSON
    try {
        const auto json = nlohmann::json::parse(msg->data);
        auto *zone_map = proto_map_->mutable_zone_map();
        zone_map->clear_zones();

        if (json.contains("zones") && json["zones"].is_array()) {
            for (const auto &zone : json["zones"]) {
                auto *proto_zone = zone_map->add_zones();
                proto_zone->set_id(zone.value("id", 0));
                proto_zone->set_type_id(zone.value("type_id", 0));
                proto_zone->set_name(zone.value("name", ""));
                proto_zone->set_type(zone.value("type", ""));

                if (zone.contains("centroid")) {
                    const auto &c = zone["centroid"];
                    proto_zone->mutable_centroid()->set_x(c.value("x", 0.0));
                    proto_zone->mutable_centroid()->set_y(c.value("y", 0.0));
                }
                if (zone.contains("color")) {
                    const auto &c = zone["color"];
                    proto_zone->mutable_color()->set_r(c.value("r", 0));
                    proto_zone->mutable_color()->set_g(c.value("g", 0));
                    proto_zone->mutable_color()->set_b(c.value("b", 0));
                }
                if (zone.contains("chain_code") && zone["chain_code"].is_array()) {
                    for (const auto &pt : zone["chain_code"]) {
                        auto *p = proto_zone->add_chain_code();
                        p->set_x(pt.value("x", 0.0));
                        p->set_y(pt.value("y", 0.0));
                    }
                }
                if (zone.contains("passages") && zone["passages"].is_array()) {
                    for (const auto &passage : zone["passages"]) {
                        auto *proto_passage = proto_zone->add_passages();
                        proto_passage->set_to_id(passage.value("to_id", 0));
                        if (passage.contains("chain_code") && passage["chain_code"].is_array()) {
                            for (const auto &pt : passage["chain_code"]) {
                                auto *pp = proto_passage->add_chain_code();
                                pp->set_x(pt.value("x", 0.0));
                                pp->set_y(pt.value("y", 0.0));
                            }
                        }
                    }
                }
            }
        }
    } catch (const std::exception &e) {
        RCLCPP_WARN(this->get_logger(), "Failed to parse zones JSON: %s", e.what());
        proto_map_->clear_zone_map();
    }
#else
    (void)msg;
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                         "Zones JSON received, but nlohmann_json is not available; ignoring.");
    proto_map_->clear_zone_map();
#endif

    proto_map_->set_zone_seq(++zone_seq_);
}

void MapNode::fillOccupancyGridProtobuf(OccupancyGrid &proto_map, const nav_msgs::msg::OccupancyGrid::SharedPtr& latest_map)
{
    if (!latest_map) {
        // Initialize proto_map with empty values
        proto_map.set_width(0);
        proto_map.set_height(0);
        proto_map.set_resolution(0.0f);
        proto_map.set_data("");
        proto_map.set_frame_id("");

        // Initialize origin with zero values
        Pose origin;
        origin.set_position_x(0.0f);
        origin.set_position_y(0.0f);
        origin.set_position_z(0.0f);
        origin.set_orientation_x(0.0f);
        origin.set_orientation_y(0.0f);
        origin.set_orientation_z(0.0f);
        origin.set_orientation_w(1.0f);
        proto_map.mutable_origin()->CopyFrom(origin);

        return;
    }

    // Fill in the basic map fields
    proto_map.set_width(latest_map->info.width);
    proto_map.set_height(latest_map->info.height);
    proto_map.set_resolution(latest_map->info.resolution);

    // Copy the map data as bytes
    proto_map.set_data(std::string(
        reinterpret_cast<char*>(latest_map->data.data()),
        latest_map->data.size()
    ));

    // Fill in the origin
    Pose origin;
    origin.set_position_x(latest_map->info.origin.position.x);
    origin.set_position_y(latest_map->info.origin.position.y);
    origin.set_position_z(latest_map->info.origin.position.z);
    origin.set_orientation_x(latest_map->info.origin.orientation.x);
    origin.set_orientation_y(latest_map->info.origin.orientation.y);
    origin.set_orientation_z(latest_map->info.origin.orientation.z);
    origin.set_orientation_w(latest_map->info.origin.orientation.w);
    proto_map.mutable_origin()->CopyFrom(origin);

    // Set the frame_id
    proto_map.set_frame_id(latest_map->header.frame_id);
}

void MapNode::tfUpdateCallback() {
    updatePlanTimers();
    Pose pose;
    if (getRobotPose(pose, map_tf_frame_, robot_tf_frame_)) {
        std::lock_guard<std::mutex> lock(*grpc_mutex_);
        proto_map_->mutable_robotpose()->CopyFrom(pose);
    }
}

bool MapNode::getRobotPose(Pose &robotPose, std::string mapTF, std::string robotTF)
{
    geometry_msgs::msg::TransformStamped transformStamped;
    try {
        // Lookup transform from mapTF to robotTF
        transformStamped = tf_buffer_.lookupTransform(mapTF, robotTF, tf2::TimePointZero,
                                                      std::chrono::milliseconds(42));
    }
    catch (tf2::TransformException &ex) {
        RCLCPP_WARN(this->get_logger(), "Could not get transform: %s", ex.what());
        return false;
    }

    // Set translation values
    robotPose.set_position_x(transformStamped.transform.translation.x);
    robotPose.set_position_y(transformStamped.transform.translation.y);
    robotPose.set_position_z(transformStamped.transform.translation.z);

    // Set rotation values
    robotPose.set_orientation_x(transformStamped.transform.rotation.x);
    robotPose.set_orientation_y(transformStamped.transform.rotation.y);
    robotPose.set_orientation_z(transformStamped.transform.rotation.z);
    robotPose.set_orientation_w(transformStamped.transform.rotation.w);

    return true;
}

void MapNode::enablePlans(const std::string &plan_topic, const std::string &local_plan_topic,
                          const std::vector<std::string> &goal_status_topics)
{
    if (plans_enabled_) return;
    if (plan_topic.empty()) throw std::invalid_argument("MapNode plan topic must not be empty");
    plan_spacing_m_ = declare_parameter<double>("map.plan_spacing_m", plan_spacing_m_);
    const auto max_points = declare_parameter<int>("map.plan_max_points", static_cast<int>(plan_max_points_));
    const auto local_period_ms = declare_parameter<int>("map.local_plan_period_ms",
                                                        static_cast<int>(local_plan_period_.count()));
    const auto stale_s = declare_parameter<double>("map.plan_stale_s", plan_stale_.count() / 1000.0);
    if (!std::isfinite(plan_spacing_m_) || plan_spacing_m_ < 0.0 || max_points < 2 ||
        local_period_ms < 0 || !std::isfinite(stale_s) || stale_s < 0.0) {
        throw std::invalid_argument("MapNode plan parameters out of range");
    }
    plan_max_points_ = static_cast<std::size_t>(max_points);
    local_plan_period_ = std::chrono::milliseconds(local_period_ms);
    plan_stale_ = std::chrono::milliseconds(static_cast<std::int64_t>(stale_s * 1000.0));

    // planner_server publishes "plan" reliable/volatile once per (re)plan.
    plan_sub_ = create_subscription<nav_msgs::msg::Path>(
        plan_topic, rclcpp::QoS(1).reliable(),
        std::bind(&MapNode::plan_callback, this, std::placeholders::_1));
    if (!local_plan_topic.empty()) {
        local_plan_sub_ = create_subscription<nav_msgs::msg::Path>(
            local_plan_topic, rclcpp::QoS(1).best_effort(),
            std::bind(&MapNode::local_plan_callback, this, std::placeholders::_1));
    }
    // Action status: reliable + transient_local, depth 1 (rcl_action default).
    const auto status_qos = rclcpp::QoS(1).reliable().transient_local();
    for (const auto &topic : goal_status_topics) {
        if (topic.empty() || status_active_.count(topic)) continue;
        status_active_[topic] = false;
        status_subs_.push_back(create_subscription<action_msgs::msg::GoalStatusArray>(
            topic, status_qos,
            [this, topic](const action_msgs::msg::GoalStatusArray::SharedPtr msg) {
                goal_status_callback(topic, msg);
            }));
    }
    plans_enabled_ = true;
    // Present-and-empty paths: a reconnecting operator clears a stale line.
    clearPlans();
    RCLCPP_INFO(get_logger(), "MapNode forwards Nav2 plan %s%s%s (%zu goal status topics)",
                plan_topic.c_str(), local_plan_topic.empty() ? "" : " and local plan ",
                local_plan_topic.c_str(), status_subs_.size());
}

bool MapNode::toMapPath(const nav_msgs::msg::Path &path, NavPath &out)
{
    const std::string frame = path.header.frame_id.empty() ? map_tf_frame_ : path.header.frame_id;
    double tx = 0.0, ty = 0.0, c = 1.0, s = 0.0;
    if (frame != map_tf_frame_ && !path.poses.empty()) {
        geometry_msgs::msg::TransformStamped t;
        try {
            t = tf_buffer_.lookupTransform(map_tf_frame_, frame, tf2::TimePointZero);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "Path in %s not shown: %s", frame.c_str(), ex.what());
            return false;
        }
        const auto &q = t.transform.rotation;
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        tx = t.transform.translation.x;
        ty = t.transform.translation.y;
        c = std::cos(yaw);
        s = std::sin(yaw);
    }
    std::vector<rc::map::PathPoint> points;
    points.reserve(path.poses.size());
    for (const auto &pose : path.poses) {
        const double x = pose.pose.position.x;
        const double y = pose.pose.position.y;
        points.push_back({tx + c * x - s * y, ty + s * x + c * y});
    }
    out.Clear();
    out.set_frame_id(map_tf_frame_);
    for (const auto &p : rc::map::downsamplePath(points, plan_spacing_m_, plan_max_points_)) {
        auto *pt = out.add_points();
        pt->set_x(p.x);
        pt->set_y(p.y);
    }
    return true;
}

void MapNode::plan_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    // A plan computed for a goal that has already ended must not reappear.
    if (!msg || goal_state_ == GoalState::Idle) return;
    NavPath out;
    if (!toMapPath(*msg, out)) return;
    last_plan_rx_ = Clock::now();
    has_paths_ = true;
    std::lock_guard<std::mutex> lock(*grpc_mutex_);
    *proto_map_->mutable_plan() = std::move(out);
    if (!proto_map_->has_local_plan()) proto_map_->mutable_local_plan()->set_frame_id(map_tf_frame_);
    proto_map_->set_plan_seq(++plan_seq_);
}

void MapNode::local_plan_callback(const nav_msgs::msg::Path::SharedPtr msg)
{
    if (!msg || goal_state_ == GoalState::Idle) return;
    pending_local_plan_ = msg;
    const auto now = Clock::now();
    if (now - last_local_flush_ >= local_plan_period_) flushLocalPlan(now);
}

void MapNode::flushLocalPlan(Clock::time_point now)
{
    if (!pending_local_plan_) return;
    NavPath out;
    const bool ok = toMapPath(*pending_local_plan_, out);
    pending_local_plan_.reset();
    last_local_flush_ = now;
    if (!ok) return;
    last_plan_rx_ = now;
    has_paths_ = true;
    std::lock_guard<std::mutex> lock(*grpc_mutex_);
    *proto_map_->mutable_local_plan() = std::move(out);
    if (!proto_map_->has_plan()) proto_map_->mutable_plan()->set_frame_id(map_tf_frame_);
    proto_map_->set_plan_seq(++plan_seq_);
}

void MapNode::goal_status_callback(const std::string &topic,
                                   const action_msgs::msg::GoalStatusArray::SharedPtr msg)
{
    if (!msg) return;
    bool active = false;
    for (const auto &st : msg->status_list) {
        if (st.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
            st.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
            st.status == action_msgs::msg::GoalStatus::STATUS_CANCELING) {
            active = true;
            break;
        }
    }
    status_active_[topic] = active;
    bool any = false;
    for (const auto &entry : status_active_) any = any || entry.second;
    const auto previous = goal_state_;
    goal_state_ = any ? GoalState::Active : GoalState::Idle;
    if (goal_state_ == GoalState::Idle && previous != GoalState::Idle) clearPlans();
}

void MapNode::updatePlanTimers()
{
    if (!plans_enabled_) return;
    const auto now = Clock::now();
    if (pending_local_plan_ && now - last_local_flush_ >= local_plan_period_) flushLocalPlan(now);
    // Without goal status (wrong action names, no bt_navigator) a path that
    // is no longer republished is cleared after plan_stale_s.
    if (goal_state_ == GoalState::Unknown && has_paths_ && plan_stale_.count() > 0 &&
        now - last_plan_rx_ > plan_stale_) {
        clearPlans();
    }
}

void MapNode::clearPlans()
{
    pending_local_plan_.reset();
    has_paths_ = false;
    std::lock_guard<std::mutex> lock(*grpc_mutex_);
    proto_map_->mutable_plan()->Clear();
    proto_map_->mutable_plan()->set_frame_id(map_tf_frame_);
    proto_map_->mutable_local_plan()->Clear();
    proto_map_->mutable_local_plan()->set_frame_id(map_tf_frame_);
    proto_map_->set_plan_seq(++plan_seq_);
}
