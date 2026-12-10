#include "robot.hpp"

// Fixed base_link height above ground (meters): keeps the ground at Z=0 in the
// odom frame so the costmap min/max_obstacle_height filters work.
constexpr float BASE_LINK_HEIGHT = 0.416f;

RobotNode::RobotNode() : LifecycleNode("robot_node")
{
    RCLCPP_INFO(this->get_logger(), "Node created");
}

RobotNode::~RobotNode()
{
    if (read_timer_)   { read_timer_->cancel();   read_timer_.reset(); }
    if (status_timer_) { status_timer_->cancel(); status_timer_.reset(); }

    cmd_vel_sub_.reset();
    lidar_sub_.reset();
    mode_srv_.reset();
    speed_level_srv_.reset();
    current_mode_srv_.reset();
    emergency_stop_srv_.reset();
    light_ctrl_srv_.reset();

    odom_pub_.reset();
    imu_pub_.reset();
    imu_temp_pub_.reset();
    battery_pub_.reset();
    joint_state_pub_.reset();
    motor_temp_pub_.reset();
    lidar_pub_.reset();
    robot_status_pub_.reset();
    tf_broadcaster_.reset();

    if (cmd_vel_watchdog_timer_) { cmd_vel_watchdog_timer_->cancel(); cmd_vel_watchdog_timer_.reset(); }

    cbg_.reset();
    driver_.reset();
}

// ─────────────── Lifecycle ───────────────

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNode::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(this->get_logger(), "on_configure()");

    // Driver
    driver_ = std::make_shared<GO2Driver>();

    if (!driver_->init_sport_client())
    {
        RCLCPP_ERROR(this->get_logger(), "SportClient init FAILED");
        return CallbackReturn::FAILURE;
    }

    if (!driver_->init_state_subscribers())
    {
        RCLCPP_ERROR(this->get_logger(), "State subscribers init FAILED");
        return CallbackReturn::FAILURE;
    }

    // Read-side publishers
    odom_pub_       = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    imu_pub_        = this->create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    imu_temp_pub_   = this->create_publisher<std_msgs::msg::Float32>("imu_temp", 10);
    battery_pub_    = this->create_publisher<sensor_msgs::msg::BatteryState>("battery", 1);
    joint_state_pub_= this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    motor_temp_pub_ = this->create_publisher<bot_custom_interfaces::msg::MotorTemperature>("motor_temp", 10);
    // Reliable on purpose, unlike the source: it feeds pointcloud_to_laserscan
    // and rosbridge, and a reliable publisher satisfies best-effort subscribers
    // too, so neither can miss it over a QoS mismatch.
    lidar_pub_      = this->create_publisher<sensor_msgs::msg::PointCloud2>("pointcloud", 10);

    // TF broadcaster
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

    // VUI client (non-fatal — light control unavailable if init fails)
    if (!driver_->init_vui_client())
    {
        RCLCPP_WARN(this->get_logger(), "VuiClient init FAILED — light control unavailable");
    }

    // Write-side: reentrant callback group + robot_status publisher
    cbg_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    robot_status_pub_ = this->create_publisher<bot_custom_interfaces::msg::RobotStatus>(
        "robot_status", 1);

    RCLCPP_INFO(this->get_logger(), "Configured successfully");
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNode::on_activate(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(this->get_logger(), "on_activate()");

    // Activate read-side publishers
    odom_pub_->on_activate();
    imu_pub_->on_activate();
    imu_temp_pub_->on_activate();
    battery_pub_->on_activate();
    joint_state_pub_->on_activate();
    motor_temp_pub_->on_activate();
    lidar_pub_->on_activate();

    // 20 Hz publish timer
    read_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&RobotNode::publish_state, this));

    // ── Service mode activation sequence: confirms comms with the robot ──
    // StandUp is accepted from any state, so it doubles as the comms check.
    // StandDown is only accepted from STAND_UP, hence the up → down → up order.
    // Each command returns on acceptance, not on completion, so wait for the
    // mode to actually change before issuing the next one.
    const auto wait_for_mode = [this](GO2Mode target)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (driver_->GetMode() != static_cast<uint8_t>(target))
        {
            if (std::chrono::steady_clock::now() > deadline)
            {
                RCLCPP_WARN(this->get_logger(),
                    "Timeout waiting for mode %u during activation (current=%u)",
                    static_cast<unsigned>(target), static_cast<unsigned>(driver_->GetMode()));
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    };

    // 1. Stand up
    RCLCPP_INFO(this->get_logger(), "Sending StandUp during activation...");
    int32_t rc = driver_->StandUp();
    if (rc != 0)
    {
        RCLCPP_ERROR(this->get_logger(), "StandUp FAILED (rc=%d) — aborting activation", rc);
        return CallbackReturn::FAILURE;
    }
    wait_for_mode(GO2Mode::STAND_UP);

    // 2. Stand down
    RCLCPP_INFO(this->get_logger(), "Sending StandDown during activation...");
    rc = driver_->StandDown();
    if (rc != 0)
    {
        RCLCPP_ERROR(this->get_logger(), "StandDown FAILED (rc=%d) — aborting activation", rc);
        return CallbackReturn::FAILURE;
    }
    wait_for_mode(GO2Mode::STAND_DOWN);

    // 3. Stand up again — leaves the robot standing, ready to navigate
    RCLCPP_INFO(this->get_logger(), "Sending StandUp during activation...");
    rc = driver_->StandUp();
    if (rc != 0)
    {
        RCLCPP_ERROR(this->get_logger(), "StandUp FAILED (rc=%d) — aborting activation", rc);
        return CallbackReturn::FAILURE;
    }
    wait_for_mode(GO2Mode::STAND_UP);

    // Activate write-side publisher
    robot_status_pub_->on_activate();

    // cmd_vel subscriber (reentrant group)
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = cbg_;
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel_out", rclcpp::QoS(1),
        std::bind(&RobotNode::cmd_vel_callback, this, std::placeholders::_1), sub_opts);

    // Robot's own L1 lidar. SensorDataQoS (best effort, latest cloud only) matches
    // the Unitree publisher whether it is reliable or best effort.
    lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/utlidar/cloud", rclcpp::SensorDataQoS(),
        std::bind(&RobotNode::lidar_callback, this, std::placeholders::_1), sub_opts);

    // cmd_vel watchdog: brakes the base if cmd_vel_out goes silent while moving.
    last_cmd_vel_ns_.store(this->now().nanoseconds());
    cmd_vel_watchdog_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&RobotNode::cmd_vel_watchdog, this), cbg_);

    // Services (all in reentrant group)
    mode_srv_ = this->create_service<bot_custom_interfaces::srv::Mode>(
        "mode",
        std::bind(&RobotNode::handle_mode_srv, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, cbg_);

    speed_level_srv_ = this->create_service<bot_custom_interfaces::srv::SpeedLevel>(
        "speed_level",
        std::bind(&RobotNode::handle_speed_level_srv, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, cbg_);

    current_mode_srv_ = this->create_service<bot_custom_interfaces::srv::CurrentMode>(
        "current_mode",
        std::bind(&RobotNode::handle_current_mode_srv, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, cbg_);

    emergency_stop_srv_ = this->create_service<std_srvs::srv::SetBool>(
        "emergency_stop",
        std::bind(&RobotNode::handle_emergency_stop_srv, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, cbg_);

    light_ctrl_srv_ = this->create_service<bot_custom_interfaces::srv::LightControl>(
        "light_control",
        std::bind(&RobotNode::handle_light_control_srv, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, cbg_);

    // 10 Hz robot_status timer
    status_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&RobotNode::publish_robot_status, this), cbg_);

    RCLCPP_INFO(this->get_logger(), "Activated — publishing at 20 Hz, services active");
    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNode::on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(this->get_logger(), "on_deactivate()");

    // Read side
    if (read_timer_) { read_timer_->cancel(); read_timer_.reset(); }
    odom_pub_->on_deactivate();
    imu_pub_->on_deactivate();
    imu_temp_pub_->on_deactivate();
    battery_pub_->on_deactivate();
    joint_state_pub_->on_deactivate();
    motor_temp_pub_->on_deactivate();
    lidar_pub_->on_deactivate();

    // Write side
    if (status_timer_) { status_timer_->cancel(); status_timer_.reset(); }
    if (cmd_vel_watchdog_timer_) { cmd_vel_watchdog_timer_->cancel(); cmd_vel_watchdog_timer_.reset(); }
    cmd_vel_sub_.reset();
    lidar_sub_.reset();
    mode_srv_.reset();
    speed_level_srv_.reset();
    current_mode_srv_.reset();
    emergency_stop_srv_.reset();
    light_ctrl_srv_.reset();
    robot_status_pub_->on_deactivate();

    if (driver_) { driver_->StopMove(); }

    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNode::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(this->get_logger(), "on_cleanup()");

    if (read_timer_)   { read_timer_->cancel();   read_timer_.reset(); }
    if (status_timer_) { status_timer_->cancel(); status_timer_.reset(); }

    cmd_vel_sub_.reset();
    lidar_sub_.reset();
    mode_srv_.reset();
    speed_level_srv_.reset();
    current_mode_srv_.reset();
    emergency_stop_srv_.reset();
    light_ctrl_srv_.reset();

    odom_pub_.reset();
    imu_pub_.reset();
    imu_temp_pub_.reset();
    battery_pub_.reset();
    joint_state_pub_.reset();
    motor_temp_pub_.reset();
    lidar_pub_.reset();
    robot_status_pub_.reset();
    tf_broadcaster_.reset();

    if (cmd_vel_watchdog_timer_) { cmd_vel_watchdog_timer_->cancel(); cmd_vel_watchdog_timer_.reset(); }

    cbg_.reset();
    driver_.reset();

    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNode::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(this->get_logger(), "on_shutdown()");

    if (read_timer_)   { read_timer_->cancel();   read_timer_.reset(); }
    if (status_timer_) { status_timer_->cancel(); status_timer_.reset(); }

    cmd_vel_sub_.reset();
    lidar_sub_.reset();
    mode_srv_.reset();
    speed_level_srv_.reset();
    current_mode_srv_.reset();
    emergency_stop_srv_.reset();
    light_ctrl_srv_.reset();

    odom_pub_.reset();
    imu_pub_.reset();
    imu_temp_pub_.reset();
    battery_pub_.reset();
    joint_state_pub_.reset();
    motor_temp_pub_.reset();
    lidar_pub_.reset();
    robot_status_pub_.reset();
    tf_broadcaster_.reset();

    if (cmd_vel_watchdog_timer_) { cmd_vel_watchdog_timer_->cancel(); cmd_vel_watchdog_timer_.reset(); }

    cbg_.reset();
    driver_.reset();

    return CallbackReturn::SUCCESS;
}

// ─────────────── Read side ───────────────

void RobotNode::publish_state()
{
    const auto now = this->get_clock()->now();

    // ── Sport state (IMU, odom, TF) ──
    auto sport = driver_->GetSportState();
    if (sport)
    {
        // IMU
        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = now;
        imu_msg.header.frame_id = "imu";
        // SDK quaternion: [w, x, y, z] → ROS: .x .y .z .w
        imu_msg.orientation.x = sport->quaternion[1];
        imu_msg.orientation.y = sport->quaternion[2];
        imu_msg.orientation.z = sport->quaternion[3];
        imu_msg.orientation.w = sport->quaternion[0];
        imu_msg.angular_velocity.x = sport->gyroscope[0];
        imu_msg.angular_velocity.y = sport->gyroscope[1];
        imu_msg.angular_velocity.z = sport->gyroscope[2];
        imu_msg.linear_acceleration.x = sport->accelerometer[0];
        imu_msg.linear_acceleration.y = sport->accelerometer[1];
        imu_msg.linear_acceleration.z = sport->accelerometer[2];
        imu_pub_->publish(imu_msg);

        // IMU temperature (from sport state, same as Python _sport_callback)
        std_msgs::msg::Float32 imu_temp_msg;
        imu_temp_msg.data = sport->imu_temperature;
        imu_temp_pub_->publish(imu_temp_msg);

        // Decide whether to pass SDK odom through or freeze the pose.
        // Pass through only when the robot is in MOVING mode.
        const uint8_t mode = driver_->GetMode();
        const bool passthrough = (mode == static_cast<uint8_t>(GO2Mode::MOVING));

        // First-time init: anchor frozen pose to the current SDK reading.
        if (!odom_initialized_)
        {
            frozen_x_ = sport->position[0];
            frozen_y_ = sport->position[1];
            frozen_orientation_ = imu_msg.orientation;
            drift_x_ = 0.0;
            drift_y_ = 0.0;
            odom_initialized_ = true;
        }

        // Frozen → passthrough transition: recompute drift so the published
        // pose stays continuous (published = sdk - drift = frozen at this instant).
        if (passthrough && !was_passthrough_)
        {
            drift_x_ = sport->position[0] - frozen_x_;
            drift_y_ = sport->position[1] - frozen_y_;
            // Orientation snaps back to live IMU on resume — drift in yaw is
            // typically small and a jump is preferable to compounded error.
        }

        double pub_x, pub_y;
        geometry_msgs::msg::Quaternion pub_orientation;
        if (passthrough)
        {
            pub_x = sport->position[0] - drift_x_;
            pub_y = sport->position[1] - drift_y_;
            pub_orientation = imu_msg.orientation;
            // Track latest published pose so we can freeze on the next stop.
            frozen_x_ = pub_x;
            frozen_y_ = pub_y;
            frozen_orientation_ = pub_orientation;
        }
        else
        {
            pub_x = frozen_x_;
            pub_y = frozen_y_;
            pub_orientation = frozen_orientation_;
        }
        was_passthrough_ = passthrough;

        // Z is decoupled from the X/Y freeze pipeline: fixed design height in
        // balance_stand/moving, live SDK reading in every other mode. Carrying a
        // drift offset across a fixed-height mode is not meaningful, so there is
        // no freeze and no drift compensation on this axis.
        const bool z_fixed =
            mode == static_cast<uint8_t>(GO2Mode::BALANCE_STAND) ||
            mode == static_cast<uint8_t>(GO2Mode::MOVING);
        const double pub_z = z_fixed ? BASE_LINK_HEIGHT : sport->position[2];

        // Odometry
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id  = "base_link";
        odom_msg.pose.pose.position.x = pub_x;
        odom_msg.pose.pose.position.y = pub_y;
        odom_msg.pose.pose.position.z = pub_z;
        odom_msg.pose.pose.orientation = pub_orientation;
        odom_msg.twist.twist.linear.x  = sport->velocity[0];
        odom_msg.twist.twist.linear.y  = sport->velocity[1];
        odom_msg.twist.twist.linear.z  = sport->velocity[2];
        odom_msg.twist.twist.angular.z = sport->yaw_speed;
        odom_pub_->publish(odom_msg);

        // TF: odom → base_link
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = now;
        tf_msg.header.frame_id    = "odom";
        tf_msg.child_frame_id     = "base_link";
        tf_msg.transform.translation.x = pub_x;
        tf_msg.transform.translation.y = pub_y;
        tf_msg.transform.translation.z = pub_z;
        tf_msg.transform.rotation = pub_orientation;
        tf_broadcaster_->sendTransform(tf_msg);
    }

    // ── Low state (battery, joints, motor temps) ──
    auto low = driver_->GetLowState();
    if (low)
    {
        // Battery
        sensor_msgs::msg::BatteryState bat_msg;
        bat_msg.header.stamp = now;
        bat_msg.header.frame_id = "base";
        bat_msg.voltage    = low->power_v;
        bat_msg.current    = low->bms_current;
        bat_msg.percentage = static_cast<float>(low->bms_soc) / 100.0f;
        battery_pub_->publish(bat_msg);

        // Joint states (16 joints, reindexed)
        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = now;
        js_msg.name.resize(GO2_NUM_JOINTS);
        js_msg.position.resize(GO2_NUM_JOINTS);
        js_msg.velocity.resize(GO2_NUM_JOINTS);

        for (int j = 0; j < GO2_NUM_JOINTS; ++j)
        {
            js_msg.name[j]     = GO2_JOINT_NAMES[j];
            js_msg.position[j] = low->motor_q[GO2_MOTOR_INDICES[j]];
            js_msg.velocity[j] = low->motor_dq[GO2_MOTOR_INDICES[j]];
        }
        joint_state_pub_->publish(js_msg);

        // Motor temperatures (16 joints, reindexed)
        bot_custom_interfaces::msg::MotorTemperature mt_msg;
        mt_msg.header.stamp = now;
        mt_msg.motor_name.resize(GO2_NUM_JOINTS);
        mt_msg.temperature.resize(GO2_NUM_JOINTS);

        for (int j = 0; j < GO2_NUM_JOINTS; ++j)
        {
            mt_msg.motor_name[j]  = GO2_JOINT_NAMES[j];
            mt_msg.temperature[j] = low->motor_temperature[GO2_MOTOR_INDICES[j]];
        }
        motor_temp_pub_->publish(mt_msg);
    }
}

// Bridges the robot's own L1 lidar onto `pointcloud`, which
// pointcloud_to_laserscan and the dashboard consume.
//
// Two things have to be rewritten on the way through. The cloud is stamped with
// the lidar's own clock, which does not share an epoch with the ROS one, and it
// is labelled `utlidar_lidar` -- a frame no one publishes a TF for, so anything
// downstream would fail to place the points. `radar` is the URDF link that
// carries the real mount transform (radar_joint), and robot_state_publisher puts
// it on /tf_static as a direct child of base_link.
void RobotNode::lidar_callback(sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
    msg->header.stamp    = this->now();
    msg->header.frame_id = "radar";
    lidar_pub_->publish(*msg);
}

// ─────────────── Write side ───────────────

void RobotNode::cmd_vel_callback(geometry_msgs::msg::Twist::SharedPtr msg)
{
    if (emergency_stop_active_.load()) {return;}

    last_cmd_vel_ns_.store(this->now().nanoseconds());

    const uint8_t current_mode = driver_->GetMode();
    const bool mode_ok =
        current_mode == static_cast<uint8_t>(GO2Mode::BALANCE_STAND) ||
        current_mode == static_cast<uint8_t>(GO2Mode::MOVING);

    const bool nonzero =
        msg->linear.x != 0.0 || msg->linear.y != 0.0 || msg->angular.z != 0.0;

    if (mode_ok)
    {
        if (nonzero)
        {
            driver_->Move(msg->linear.x, msg->linear.y, msg->angular.z);
        }
        else if (prev_cmd_vel_nonzero_.load())
        {
            // Non-zero → zero edge: one explicit brake, then stay silent.
            // If cmd_vel_out stops arriving entirely, cmd_vel_watchdog() brakes instead.
            driver_->Move(0.0, 0.0, 0.0);
        }
    }

    prev_cmd_vel_nonzero_.store(nonzero);
}

void RobotNode::cmd_vel_watchdog()
{
    if (emergency_stop_active_.load()) {return;}

    // Only act when the base is (believed to be) moving and commands have stalled.
    if (prev_cmd_vel_nonzero_.load() &&
        (this->now().nanoseconds() - last_cmd_vel_ns_.load()) > 300000000)
    {
        RCLCPP_WARN(this->get_logger(),
            "cmd_vel_out silent for >0.3s while moving — stopping base");
        driver_->StopMove();
        prev_cmd_vel_nonzero_.store(false);  // fire once per idle episode
    }
}

void RobotNode::handle_mode_srv(
    std::shared_ptr<bot_custom_interfaces::srv::Mode::Request> request,
    std::shared_ptr<bot_custom_interfaces::srv::Mode::Response> response)
{
    if (emergency_stop_active_.load())
    {
        response->success = false;
        response->message = "Emergency stop is active; mode change blocked";
        return;
    }

    const std::string & mode = request->mode;
    uint8_t expected_mode = 0;
    int32_t rc = 0;

    if (mode == "damp")
    {
        expected_mode = static_cast<uint8_t>(GO2Mode::DAMP);
        rc = driver_->Damp();
    }
    else if (mode == "balance_stand")
    {
        expected_mode = static_cast<uint8_t>(GO2Mode::BALANCE_STAND);
        rc = driver_->BalanceStand();
    }
    else if (mode == "stand_up")
    {
        expected_mode = static_cast<uint8_t>(GO2Mode::STAND_UP);
        rc = driver_->StandUp();
    }
    else if (mode == "stand_down")
    {
        // Must be in STAND_UP before lying down; transition via StandUp if needed
        if (driver_->GetMode() != static_cast<uint8_t>(GO2Mode::STAND_UP))
        {
            const int32_t rc_up = driver_->StandUp();
            if (rc_up != 0)
            {
                response->success = false;
                response->message = "Failed to stand up before stand_down (rc=" + std::to_string(rc_up) + ")";
                return;
            }
            // Wait for STAND_UP
            const auto t0 = std::chrono::steady_clock::now();
            while (driver_->GetMode() != static_cast<uint8_t>(GO2Mode::STAND_UP))
            {
                if (std::chrono::steady_clock::now() - t0 > std::chrono::milliseconds(3000))
                {
                    response->success = false;
                    response->message = "Timeout waiting for stand_up before stand_down";
                    return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        expected_mode = static_cast<uint8_t>(GO2Mode::STAND_DOWN);
        rc = driver_->StandDown();
    }
    else
    {
        response->success = false;
        response->message = "Invalid mode '" + mode + "'. Valid: damp, balance_stand, stand_up, stand_down";
        return;
    }

    if (rc != 0)
    {
        response->success = false;
        response->message = "Driver rejected command for mode '" + mode + "' (rc=" + std::to_string(rc) + ")";
        return;
    }

    // Wait up to 5s for the robot to actually reach the expected mode
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (driver_->GetMode() == expected_mode)
        {
            RCLCPP_INFO(this->get_logger(), "Mode changed to '%s'", mode.c_str());
            response->success = true;
            response->message = "Mode changed to " + mode;
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    RCLCPP_WARN(this->get_logger(), "Timeout waiting for mode '%s' (current=%d)", mode.c_str(), driver_->GetMode());
    response->success = false;
    response->message = "Timeout: mode '" + mode + "' not confirmed within 5s";
}

void RobotNode::handle_speed_level_srv(
    std::shared_ptr<bot_custom_interfaces::srv::SpeedLevel::Request> request,
    std::shared_ptr<bot_custom_interfaces::srv::SpeedLevel::Response> response)
{
    if (request->level < -1 || request->level > 1)
    {
        response->success = false;
        response->message = "Speed level out of range [-1, 1]";
        return;
    }

    const int32_t rc = driver_->SpeedLevel(request->level);
    if (rc != 0)
    {
        response->success = false;
        response->message = "SpeedLevel command failed (rc=" + std::to_string(rc) + ")";
        return;
    }

    response->success = true;
    response->message = "Speed level set to " + std::to_string(request->level);
}

void RobotNode::handle_current_mode_srv(
    std::shared_ptr<bot_custom_interfaces::srv::CurrentMode::Request> /*request*/,
    std::shared_ptr<bot_custom_interfaces::srv::CurrentMode::Response> response)
{
    const uint8_t mode = driver_->GetMode();

    switch (mode)
    {
        case static_cast<uint8_t>(GO2Mode::BALANCE_STAND): response->mode = "balance_stand"; break;
        case static_cast<uint8_t>(GO2Mode::STAND_DOWN): response->mode = "stand_down"; break;
        case static_cast<uint8_t>(GO2Mode::STAND_UP): response->mode = "stand_up"; break;
        case static_cast<uint8_t>(GO2Mode::DAMP): response->mode = "damp"; break;
        default:
            response->mode = "unknown (" + std::to_string(mode) + ")";
            break;
    }
}

void RobotNode::handle_emergency_stop_srv(
    std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    // data=false releases the stop; data=true engages it. Repeating either is a no-op.
    if (!request->data)
    {
        const bool was_active = emergency_stop_active_.exchange(false);
        if (was_active) {RCLCPP_INFO(this->get_logger(), "Emergency stop reset");}
        response->success = true;
        response->message = was_active ? "Emergency stop reset" : "Emergency stop was not active";
        return;
    }

    if (emergency_stop_active_.load())
    {
        response->success = true;
        response->message = "Emergency stop already active";
        return;
    }

    // Activate emergency stop
    emergency_stop_active_.store(true);
    RCLCPP_WARN(this->get_logger(), "Emergency stop activated — running stop sequence");

    const auto log_rc = [this](const char * cmd, int32_t rc)
    {
        if (rc != 0)
        {
            RCLCPP_WARN(this->get_logger(), "Emergency stop: %s returned rc=%d", cmd, rc);
        }
    };
    // True once the robot reports `target`, false on timeout.
    const auto wait_mode = [this](GO2Mode target, int timeout_ms)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (driver_->GetMode() != static_cast<uint8_t>(target))
        {
            if (std::chrono::steady_clock::now() > deadline) {return false;}
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        return true;
    };

    log_rc("Move", driver_->Move(0.0f, 0.0f, 0.0f));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    log_rc("Euler", driver_->Euler(0.0f, 0.0f, 0.0f));
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    log_rc("StopMove", driver_->StopMove());
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // The GO2W only lies down from STAND_UP (locked joints) -- the same rule
    // handle_mode_srv applies to stand_down. Sent from balance_stand, StandDown
    // does not fold the legs and the Damp below would drop a standing robot.
    bool locked = driver_->GetMode() == static_cast<uint8_t>(GO2Mode::STAND_UP);
    if (!locked)
    {
        const int32_t rc = driver_->StandUp();
        log_rc("StandUp", rc);
        locked = (rc == 0) && wait_mode(GO2Mode::STAND_UP, 3000);
    }

    // STAND_DOWN is reported only once the legs have folded (~1.2 s on the GO2W),
    // so Damp is sent only after that, never on a timer.
    bool lying = false;
    if (locked)
    {
        const int32_t rc = driver_->StandDown();
        log_rc("StandDown", rc);
        lying = (rc == 0) && wait_mode(GO2Mode::STAND_DOWN, 5000);
        if (lying) {std::this_thread::sleep_for(std::chrono::milliseconds(500));}
    }

    response->success = true;
    if (lying)
    {
        log_rc("Damp", driver_->Damp());
        RCLCPP_INFO(this->get_logger(), "Emergency stop sequence completed (lying down, damped)");
        response->message = "Emergency stop activated";
    }
    else
    {
        // Not lying down: damping now would drop the robot. It stays stopped,
        // with cmd_vel and mode changes blocked until the stop is released.
        RCLCPP_ERROR(this->get_logger(),
            "Emergency stop: could not %s; robot left stopped, not damped",
            locked ? "confirm it lay down" : "lock the joints (StandUp)");
        response->message = "Emergency stop activated (robot not lying down; damping skipped)";
    }
}

void RobotNode::handle_light_control_srv(
    std::shared_ptr<bot_custom_interfaces::srv::LightControl::Request> request,
    std::shared_ptr<bot_custom_interfaces::srv::LightControl::Response> response)
{
    RCLCPP_INFO(this->get_logger(), "light_control: control=%s brightness=%d",
        request->control ? "true" : "false", request->brightness);

    int brightness = 0;

    if (request->control)
    {
        if (request->brightness < 1 || request->brightness > 10)
        {
            response->success = false;
            response->message = "Brightness out of range. Select a value from 1 to 10";
            return;
        }
        brightness = request->brightness;
    }

    // Fire-and-forget: VUI publish doesn't guarantee a clean SDK rc (e.g. SetBrightness(0)
    // can return non-zero even on success). Track state locally and always return success.
    const int32_t rc = driver_->SetBrightness(brightness);
    if (rc != 0)
    {
        RCLCPP_WARN(this->get_logger(), "SetBrightness(rc=%d) — continuing", rc);
    }

    light_state_.store(brightness > 0);
    response->success = true;
}

void RobotNode::publish_robot_status()
{
    bot_custom_interfaces::msg::RobotStatus msg;
    msg.emergency_stop           = emergency_stop_active_.load();
    msg.light_state              = light_state_.load();
    msg.obstacle_avoidance_state = false;
    msg.mode                     = driver_->GetMode();
    robot_status_pub_->publish(msg);
}

