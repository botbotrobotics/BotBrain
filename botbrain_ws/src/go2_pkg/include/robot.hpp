#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "driver/go2_driver.hpp"

// ROS 2 core
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

// ROS 2 messages
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <bot_custom_interfaces/msg/motor_temperature.hpp>
#include <bot_custom_interfaces/msg/robot_status.hpp>

// ROS 2 services
#include <std_srvs/srv/set_bool.hpp>
#include <bot_custom_interfaces/srv/mode.hpp>
#include <bot_custom_interfaces/srv/speed_level.hpp>
#include <bot_custom_interfaces/srv/current_mode.hpp>
#include <bot_custom_interfaces/srv/light_control.hpp>
#include <bot_custom_interfaces/srv/obstacle_avoidance.hpp>
#include <bot_custom_interfaces/srv/pose.hpp>

// TF2
#include <tf2_ros/transform_broadcaster.h>

class RobotNode : public rclcpp_lifecycle::LifecycleNode
{
public:
    RobotNode();
    ~RobotNode();

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_configure(const rclcpp_lifecycle::State & previous_state) override;

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_activate(const rclcpp_lifecycle::State & previous_state) override;

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_cleanup(const rclcpp_lifecycle::State & previous_state) override;

    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
    on_shutdown(const rclcpp_lifecycle::State & previous_state) override;

private:
    // ─────────────── Driver ───────────────

    std::shared_ptr<GO2Driver> driver_;

    // ─────────────── Read side ───────────────

    // Publishers
    rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr              odom_pub_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Imu>::SharedPtr                imu_pub_;
    rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float32>::SharedPtr                imu_temp_pub_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::BatteryState>::SharedPtr        battery_pub_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::JointState>::SharedPtr          joint_state_pub_;
    rclcpp_lifecycle::LifecyclePublisher<bot_custom_interfaces::msg::MotorTemperature>::SharedPtr
        motor_temp_pub_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr        lidar_pub_;

    // The robot's own L1 lidar. It publishes best effort, so the subscription
    // must too -- a reliable one silently receives nothing.
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr                        lidar_sub_;

    // Re-stamps and re-frames the raw cloud onto `pointcloud`.
    void lidar_callback(sensor_msgs::msg::PointCloud2::SharedPtr msg);

    // TF broadcaster
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Timer (20 Hz)
    rclcpp::TimerBase::SharedPtr read_timer_;

    // Polls driver buffers and publishes all read-side topics.
    void publish_state();

    // ─────────────── Write side ───────────────

    // Reentrant callback group (services + cmd_vel share this group)
    rclcpp::CallbackGroup::SharedPtr cbg_;

    // State flags
    std::atomic<bool> emergency_stop_active_{false};
    std::atomic<bool> light_state_{false};
    std::atomic<bool> obstacle_avoidance_state_{false};
    std::atomic<bool> pose_mode_flag_{false};

    // cmd_vel subscriber
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

    // Tracks whether the previously-handled cmd_vel was non-zero, so we can
    // send exactly one explicit Move(0,0,0) brake on the non-zero → zero edge
    // (and then go silent). The watchdog below guarantees the brake even when
    // cmd_vel_out stops arriving entirely (source died, twist_mux/DDS dropout).
    bool prev_cmd_vel_nonzero_{false};

    // cmd_vel watchdog: if no cmd_vel_out arrives while the robot is moving,
    // actively stop the base. Replaces the former upstream zero-velocity heartbeat.
    rclcpp::Time last_cmd_vel_time_;
    rclcpp::TimerBase::SharedPtr cmd_vel_watchdog_timer_;
    void cmd_vel_watchdog();

    // Odom drift compensation: when not in MOVING mode, freeze the published
    // pose; accumulated SDK drift during the freeze is subtracted on resume so
    // the published pose stays continuous.
    bool   odom_initialized_{false};
    double drift_x_{0.0}, drift_y_{0.0}, drift_z_{0.0};
    double frozen_x_{0.0}, frozen_y_{0.0}, frozen_z_{0.0};
    geometry_msgs::msg::Quaternion frozen_orientation_;
    bool   was_passthrough_{false};

    // Services
    rclcpp::Service<bot_custom_interfaces::srv::Mode>::SharedPtr              mode_srv_;
    rclcpp::Service<bot_custom_interfaces::srv::SpeedLevel>::SharedPtr        speed_level_srv_;
    rclcpp::Service<bot_custom_interfaces::srv::CurrentMode>::SharedPtr       current_mode_srv_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr                        emergency_stop_srv_;
    rclcpp::Service<bot_custom_interfaces::srv::LightControl>::SharedPtr      light_ctrl_srv_;
    rclcpp::Service<bot_custom_interfaces::srv::ObstacleAvoidance>::SharedPtr obstacle_avoidance_srv_;
    rclcpp::Service<bot_custom_interfaces::srv::Pose>::SharedPtr              pose_srv_;

    // robot_status publisher + 0.5 Hz timer
    rclcpp_lifecycle::LifecyclePublisher<bot_custom_interfaces::msg::RobotStatus>::SharedPtr
        robot_status_pub_;
    rclcpp::TimerBase::SharedPtr status_timer_;

    // cmd_vel callback: gates on emergency stop and mode, calls driver Move().
    void cmd_vel_callback(geometry_msgs::msg::Twist::SharedPtr msg);

    // Service callbacks
    void handle_mode_srv(
        std::shared_ptr<bot_custom_interfaces::srv::Mode::Request> request,
        std::shared_ptr<bot_custom_interfaces::srv::Mode::Response> response);

    void handle_speed_level_srv(
        std::shared_ptr<bot_custom_interfaces::srv::SpeedLevel::Request> request,
        std::shared_ptr<bot_custom_interfaces::srv::SpeedLevel::Response> response);

    void handle_current_mode_srv(
        std::shared_ptr<bot_custom_interfaces::srv::CurrentMode::Request> request,
        std::shared_ptr<bot_custom_interfaces::srv::CurrentMode::Response> response);

    void handle_emergency_stop_srv(
        std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        std::shared_ptr<std_srvs::srv::SetBool::Response> response);

    void handle_light_control_srv(
        std::shared_ptr<bot_custom_interfaces::srv::LightControl::Request> request,
        std::shared_ptr<bot_custom_interfaces::srv::LightControl::Response> response);

    void handle_obstacle_avoidance_srv(
        std::shared_ptr<bot_custom_interfaces::srv::ObstacleAvoidance::Request> request,
        std::shared_ptr<bot_custom_interfaces::srv::ObstacleAvoidance::Response> response);

    void handle_pose_srv(
        std::shared_ptr<bot_custom_interfaces::srv::Pose::Request> request,
        std::shared_ptr<bot_custom_interfaces::srv::Pose::Response> response);

    // Publishes RobotStatus at 0.5 Hz.
    void publish_robot_status();

};
