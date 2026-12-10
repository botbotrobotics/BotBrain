#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "g1_driver/g1_driver.hpp"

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
#include <std_msgs/msg/float32.hpp>

// ROS 2 services
#include <std_srvs/srv/set_bool.hpp>
#include <bot_custom_interfaces/srv/mode.hpp>
#include <bot_custom_interfaces/srv/current_mode.hpp>

// TF2
#include <tf2_ros/transform_broadcaster.h>

// Ament utilities
#include "ament_index_cpp/get_package_share_directory.hpp"

/**
 * @brief Lifecycle node that reads G1 state (IMU, battery, joints) and sends
 * commands (locomotion, FSM mode, emergency stop).
 * Mirrors go2_pkg's RobotNode structure: a single combined read+write node
 * over one driver instance.
 */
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

    std::shared_ptr<G1Driver> driver_;

    // ─────────────── Read side ───────────────

    std::string prefix_;

    // Locomotion configuration parameters (loaded in on_configure)
    int speed_mode_{0};
    bool keep_move_{false};

    // Publishers
    rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr          odom_pub_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::Imu>::SharedPtr           imu_pub_;
    rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float32>::SharedPtr           imu_temp_pub_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::BatteryState>::SharedPtr   battery_pub_;
    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::JointState>::SharedPtr     joint_state_pub_;

    // TF broadcaster: publishes odom -> base_link (mirrors odom_pub_ above):
    // x/y from rt/odommodestate, z fixed at the base_link height, orientation
    // from the IMU (see publish_state()).
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Timer (20 Hz)
    rclcpp::TimerBase::SharedPtr read_timer_;

    // Polls driver buffers (already throttled to 30 Hz by the driver) and
    // publishes all read-side topics.
    void publish_state();

    // ─────────────── Write side ───────────────

    // Reentrant callback group (services + cmd_vel share this group)
    rclcpp::CallbackGroup::SharedPtr cbg_;
    rclcpp::SubscriptionOptions sub_opts_;

    // Emergency stop flag (shared between callbacks)
    std::atomic<bool> emergency_flag_{false};

    // cmd_vel subscriber
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

    // Services
    rclcpp::Service<bot_custom_interfaces::srv::Mode>::SharedPtr        mode_srv_;
    rclcpp::Service<bot_custom_interfaces::srv::CurrentMode>::SharedPtr current_mode_srv_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr                  emergency_stop_srv_;

    // cmd_vel callback: gates on emergency stop, saturates and forwards to driver_->move().
    void cmd_vel_callback(geometry_msgs::msg::Twist::SharedPtr msg);

    // Service callbacks
    void handle_mode_srv(
        std::shared_ptr<bot_custom_interfaces::srv::Mode::Request> request,
        std::shared_ptr<bot_custom_interfaces::srv::Mode::Response> response);

    void handle_current_mode_srv(
        std::shared_ptr<bot_custom_interfaces::srv::CurrentMode::Request> request,
        std::shared_ptr<bot_custom_interfaces::srv::CurrentMode::Response> response);

    void handle_emergency_stop_srv(
        std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        std::shared_ptr<std_srvs::srv::SetBool::Response> response);

    // ─────────────── Utils functions ───────────────

    // Load node parameters from ROS param server.
    void load_parameters();

    // Convert FsmId to string.
    std::string fsm_id2string(FsmId fsm);

    // Convert string to FsmId ("run" depends on the G1 type, so it reads driver_).
    FsmId string2fsm_id(std::string s);

    // Poll get_fsm_id until it reports target_id. Returns false on timeout.
    bool wait_for_fsm(FsmId target_id, std::chrono::milliseconds timeout);

    // Convert string to a Unitree preset arm action (ArmAction::ERROR if not a gesture).
    static ArmAction string2arm_action(std::string s);
};
