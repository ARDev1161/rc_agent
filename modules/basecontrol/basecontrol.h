#ifndef BASE_CONTROL_HPP
#define BASE_CONTROL_HPP

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <memory>
#include <chrono>
#include <mutex>
#include <vector>
#include "robot.grpc.pb.h"
#include "../../network/v2_velocity_gate.h"

class VelocityWatchdogTestPeer;

class BaseControlNode : public rclcpp::Node {
public:
    enum class ControlStatus {
        RUNNING,
        IDLE,
        STOPPED,
        READY_OK
    };

    explicit BaseControlNode(Base::BaseControl *baseControlMsg, std::mutex &grpcMutex,
                             const rclcpp::NodeOptions &options = rclcpp::NodeOptions(),
                             const rc::api::v2::BaseInfo *profile = nullptr,
                             std::shared_ptr<Robot::Sensors> sensors = nullptr);
    ~BaseControlNode();

    void publishToBaseControlNode(const geometry_msgs::msg::Twist& twist_msg,
                                  const std::string& topic);

    ControlStatus getBaseControlStatus();

    // Internal callbacks for the authenticated transport only. Not ROS endpoints.
    bool grantVelocityLease(const std::string &session, const std::string &lease,
                            std::chrono::milliseconds duration);
    bool renewVelocityLease(const std::string &session, const std::string &lease,
                            std::chrono::milliseconds duration);
    bool applyVelocityCommand(const rc::api::v2::VelocityCommand &command);
    void revokeVelocityLease();

private:
    friend class VelocityWatchdogTestPeer; // DDS fixture, not a production grant API
    class ControlStateMachine;

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void checkVelocityWatchdog();
    void clearStaleOdometry();
    // Called only after the transport authenticates a session and grants a lease.
    // Never expose this method through a generic ROS command topic.
    bool publishLeasedVelocity(const rc::api::v2::Velocity& velocity,
                               const std::string& session, const std::string& lease,
                               bool deadman);

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_smoothed_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_unsafety_pub_;


    std::string cmd_vel_topic_;
    std::string cmd_vel_msg_type_;
    std::string cmd_vel_frame_id_;
    std::vector<std::string> velocity_axes_; // Trusted local robot descriptor
    rc::api::v2::BaseInfo base_info_; // Immutable copy of the advertised local profile

    double actual_linear_vel_ = 0.0;
    double actual_angular_vel_ = 0.0;

    Base::BaseControl* baseControlProtoMsg_;
    std::mutex &grpc_mutex_;
    std::shared_ptr<Robot::Sensors> sensors_;
    std::chrono::steady_clock::time_point last_odom_received_{};
    std::chrono::milliseconds odom_stale_timeout_{1000};
    rclcpp::TimerBase::SharedPtr odom_freshness_timer_;

    std::unique_ptr<ControlStateMachine> state_machine_;

    ControlStatus current_status_ = ControlStatus::READY_OK;
    std::mutex status_mutex_;

    rclcpp::Time last_cmd_time_;

    // Dormant until an authenticated v2 transport explicitly grants a lease.
    rc::api::v2::VelocityGate velocity_gate_;
    // Serialize guarded motion and watchdog/emergency zero DDS publication.
    std::mutex velocity_publish_mutex_;
    rclcpp::TimerBase::SharedPtr velocity_watchdog_timer_;

};

#endif // BASE_CONTROL_HPP
