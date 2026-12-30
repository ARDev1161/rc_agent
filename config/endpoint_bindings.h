#ifndef RC_AGENT_ENDPOINT_BINDINGS_H
#define RC_AGENT_ENDPOINT_BINDINGS_H

#include "configprocessor.h"

#include <cstdlib>
#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <string>

// Endpoint names are trusted local libconfig values, never remote protobuf input.
// An omitted value preserves the legacy ROS2 name; malformed, empty or control-character values fail closed.
inline std::string endpointOrDefault(ConfigProcessor &config,
                                    const std::string &key,
                                    const std::string &fallback)
{
    const auto type = config.getType(key);
    if (type == libconfig::Setting::TypeNone) {
        return fallback;
    }
    std::string value;
    if (type != libconfig::Setting::TypeString ||
        config.searchString(key, value) != EXIT_SUCCESS || value.empty() || std::any_of(value.begin(), value.end(), [](unsigned char ch) { return std::isspace(ch) != 0 || std::iscntrl(ch) != 0; })) {
        throw std::invalid_argument("Invalid robot endpoint setting: " + key);
    }
    return value;
}

struct BaseControlEndpointProfile {
    std::string odom_topic;
    std::string cmd_vel_topic;
    std::string cmd_vel_type;
    std::string cmd_vel_frame;
    std::string cmd_vel_smoothed_topic;
    std::string cmd_vel_nav_topic;
};

// Both primary and auxiliary legacy outputs must be scoped to the selected
// robot's locally configured ROS graph. This does not enable v2 teleop.
inline BaseControlEndpointProfile loadBaseControlEndpointProfile(ConfigProcessor &config)
{
    // Member by member, not "return {f(), f(), ...}": GCC < 13 (PR 66139)
    // does not destroy the already built members when a later f() throws.
    BaseControlEndpointProfile profile;
    profile.odom_topic = endpointOrDefault(config, "Amur.API.endpoints.odom_topic", "/odom");
    profile.cmd_vel_topic = endpointOrDefault(config, "Amur.API.endpoints.cmd_vel_topic", "/cmd_vel");
    profile.cmd_vel_type = endpointOrDefault(config, "Amur.API.endpoints.cmd_vel_type", "twist");
    profile.cmd_vel_frame = endpointOrDefault(config, "Amur.API.endpoints.cmd_vel_frame", "base_link");
    profile.cmd_vel_smoothed_topic = endpointOrDefault(config, "Amur.API.endpoints.cmd_vel_smoothed_topic", "/cmd_vel_smoothed");
    profile.cmd_vel_nav_topic = endpointOrDefault(config, "Amur.API.endpoints.cmd_vel_nav_topic", "/cmd_vel_nav");
    return profile;
}


// Trusted Nav2 bindings are loaded together so the running gateway and
// the config tests use exactly the same names and legacy fallback values.
// No action types are selected by the remote operator.
struct Nav2EndpointProfile {
    std::string navigate_to_pose_action;
    std::string navigate_through_poses_action;
    std::string follow_waypoints_action;
    std::string spin_action;
    std::string initial_pose_topic;
};

inline Nav2EndpointProfile loadNav2EndpointProfile(ConfigProcessor &config)
{
    // Member by member, not "return {f(), f(), ...}": GCC < 13 (PR 66139)
    // does not destroy the already built members when a later f() throws.
    Nav2EndpointProfile profile;
    profile.navigate_to_pose_action = endpointOrDefault(config, "Amur.API.endpoints.navigate_to_pose_action", "navigate_to_pose");
    profile.navigate_through_poses_action = endpointOrDefault(config, "Amur.API.endpoints.navigate_through_poses_action", "navigate_through_poses");
    profile.follow_waypoints_action = endpointOrDefault(config, "Amur.API.endpoints.follow_waypoints_action", "follow_waypoints");
    profile.spin_action = endpointOrDefault(config, "Amur.API.endpoints.spin_action", "spin");
    profile.initial_pose_topic = endpointOrDefault(config, "Amur.API.endpoints.initial_pose_topic", "initialpose");
    return profile;
}


// Map and TF2 bindings come from the same locally trusted config as the
// velocity/Nav2 endpoints. No remote command can select arbitrary frames.
struct MapEndpointProfile {
    std::string map_topic;
    std::string zones_topic;
    std::string tf_map_frame;
    std::string tf_robot_frame;
    std::string plan_topic;
    std::string local_plan_topic;
};

inline MapEndpointProfile loadMapEndpointProfile(ConfigProcessor &config)
{
    // Member by member, not "return {f(), f(), ...}": GCC < 13 (PR 66139)
    // does not destroy the already built members when a later f() throws.
    MapEndpointProfile profile;
    profile.map_topic = endpointOrDefault(config, "Amur.API.endpoints.map_topic", "/map");
    profile.zones_topic = endpointOrDefault(config, "Amur.API.endpoints.zones_topic", "/mapannotator/rc_agent_zones");
    profile.tf_map_frame = endpointOrDefault(config, "Amur.API.endpoints.tf_map_frame", "map");
    profile.tf_robot_frame = endpointOrDefault(config, "Amur.API.endpoints.tf_robot_frame", "base_link");
    // Nav2 paths shown on the operator map (nav_msgs/Path). The local plan
    // is optional on the Nav2 side: RPP publishes none, DWB does.
    profile.plan_topic = endpointOrDefault(config, "Amur.API.endpoints.plan_topic", "/plan");
    profile.local_plan_topic = endpointOrDefault(config, "Amur.API.endpoints.local_plan_topic", "/local_plan");
    return profile;
}

#endif // RC_AGENT_ENDPOINT_BINDINGS_H
