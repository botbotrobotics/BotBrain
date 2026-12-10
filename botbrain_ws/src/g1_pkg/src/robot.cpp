#include <thread>
#include <chrono>

#include "robot.hpp"

constexpr float BASE_LINK_HEIGHT = 0.77f;

RobotNode::RobotNode() : LifecycleNode("robot_node")
{
    RCLCPP_INFO(this->get_logger(), "Node created");
}

RobotNode::~RobotNode()
{
    if (read_timer_)     { read_timer_->cancel();     read_timer_.reset(); }

    cmd_vel_sub_.reset();
    mode_srv_.reset();
    current_mode_srv_.reset();
    emergency_stop_srv_.reset();

    odom_pub_.reset();
    imu_pub_.reset();
    imu_temp_pub_.reset();
    battery_pub_.reset();
    joint_state_pub_.reset();

    cbg_.reset();
    if (driver_) { driver_->stop_move(); }
    driver_.reset();
}

// ─────────────── Lifecycle ───────────────

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNode::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(this->get_logger(), "on_configure()");

    // Parameters
    if (!this->has_parameter("prefix"))
        this->declare_parameter<std::string>("prefix", "");
    prefix_ = this->get_parameter("prefix").as_string();

    try
    {
        load_parameters();
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load parameters: %s", e.what());
    }

    // Driver
    driver_ = std::make_shared<G1Driver>();

    if (!driver_->init_loco_client(speed_mode_, keep_move_))
    {
        RCLCPP_ERROR(this->get_logger(), "G1Driver locomotion init FAILED");
        return CallbackReturn::FAILURE;
    }

    if (!driver_->init_low_level())
    {
        RCLCPP_ERROR(this->get_logger(), "G1Driver low-level init FAILED");
        return CallbackReturn::FAILURE;
    }

    // Wait briefly for the first rt/lowstate to learn the G1 type (mode_machine).
    // Non-fatal: "run" falls back to WALK (500) while it is unknown.
    for (int i = 0; i < 40 && driver_->GetModeMachine() == 0; ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const uint8_t mode_machine = driver_->GetModeMachine();
    const int waist_dof = g1_waist_dof(mode_machine);
    if (waist_dof == 0)
    {
        RCLCPP_WARN(this->get_logger(), "Unknown G1 type (mode_machine=%u) — walk will use FSM 500",
            static_cast<unsigned>(mode_machine));
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "G1 type: mode_machine=%u, waist DOF=%d",
            static_cast<unsigned>(mode_machine), waist_dof);
    }

    // Battery client (non-fatal — battery reporting unavailable if init fails)
    if (!driver_->init_bms_client())
    {
        RCLCPP_WARN(this->get_logger(), "BmsState subscriber init FAILED — battery reporting unavailable");
    }

    // Arm action client (non-fatal — preset gestures unavailable if init fails)
    if (!driver_->init_arm_action_client())
    {
        RCLCPP_WARN(this->get_logger(), "G1ArmActionClient init FAILED — arm actions unavailable");
    }

    // Odometry client (fatal — without it there is no position/velocity for odom + TF,
    // so navigation cannot work)
    if (!driver_->init_odom_client())
    {
        RCLCPP_ERROR(this->get_logger(), "OdomModeState subscriber init FAILED — odometry unavailable");
        return CallbackReturn::FAILURE;
    }

    // Read-side publishers (prefix applied to topic names)
    odom_pub_        = this->create_publisher<nav_msgs::msg::Odometry>(prefix_ + "odom", 10);
    imu_pub_         = this->create_publisher<sensor_msgs::msg::Imu>(prefix_ + "imu/data", 10);
    imu_temp_pub_    = this->create_publisher<std_msgs::msg::Float32>(prefix_ + "imu_temp", 10);
    battery_pub_     = this->create_publisher<sensor_msgs::msg::BatteryState>(prefix_ + "battery", 1);
    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(prefix_ + "joint_states", 10);

    // TF broadcaster (odom -> base_link, orientation-only — see robot.hpp comment)
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

    // Write-side: reentrant callback group for the command subscriber/services
    cbg_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    sub_opts_.callback_group = cbg_;

    RCLCPP_INFO(this->get_logger(), "Configured successfully (prefix='%s')", prefix_.c_str());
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

    // 20 Hz publish timer (driver buffers are already decimated to 30 Hz — see G1Driver)
    read_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&RobotNode::publish_state, this));

    // cmd_vel subscriber (reentrant group)
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        prefix_ + "cmd_vel_out", rclcpp::QoS(10),
        std::bind(&RobotNode::cmd_vel_callback, this, std::placeholders::_1), sub_opts_);

    // Services (all in reentrant group)
    mode_srv_ = this->create_service<bot_custom_interfaces::srv::Mode>(
        prefix_ + "mode",
        std::bind(&RobotNode::handle_mode_srv, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, cbg_);

    current_mode_srv_ = this->create_service<bot_custom_interfaces::srv::CurrentMode>(
        prefix_ + "current_mode",
        std::bind(&RobotNode::handle_current_mode_srv, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, cbg_);

    emergency_stop_srv_ = this->create_service<std_srvs::srv::SetBool>(
        prefix_ + "emergency_stop",
        std::bind(&RobotNode::handle_emergency_stop_srv, this, std::placeholders::_1, std::placeholders::_2),
        rmw_qos_profile_services_default, cbg_);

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

    // Write side
    cmd_vel_sub_.reset();
    mode_srv_.reset();
    current_mode_srv_.reset();
    emergency_stop_srv_.reset();

    if (driver_) { driver_->stop_move(); }

    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNode::on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(this->get_logger(), "on_cleanup()");

    if (read_timer_)     { read_timer_->cancel();     read_timer_.reset(); }

    cmd_vel_sub_.reset();
    mode_srv_.reset();
    current_mode_srv_.reset();
    emergency_stop_srv_.reset();

    odom_pub_.reset();
    imu_pub_.reset();
    imu_temp_pub_.reset();
    battery_pub_.reset();
    joint_state_pub_.reset();

    cbg_.reset();
    driver_.reset();

    return CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
RobotNode::on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/)
{
    RCLCPP_INFO(this->get_logger(), "on_shutdown()");

    if (read_timer_)     { read_timer_->cancel();     read_timer_.reset(); }

    cmd_vel_sub_.reset();
    mode_srv_.reset();
    current_mode_srv_.reset();
    emergency_stop_srv_.reset();

    odom_pub_.reset();
    imu_pub_.reset();
    imu_temp_pub_.reset();
    battery_pub_.reset();
    joint_state_pub_.reset();

    cbg_.reset();
    if (driver_) { driver_->stop_move(); }
    driver_.reset();

    return CallbackReturn::SUCCESS;
}

// ─────────────── Read side ───────────────

void RobotNode::publish_state()
{
    const auto now = this->get_clock()->now();

    // ── IMU (from rt/lowstate, via driver_->GetLowState()) ──
    auto low = driver_->GetLowState();
    if (low)
    {
        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = now;
        // "imu" nao existe no URDF: os dados vem de LowState::imu_state(), que
        // no G1 e a IMU do tronco -> imu_in_torso (filho de torso_link).
        // Com o frame antigo o TF nao resolvia e quem assinava descartava tudo.
        imu_msg.header.frame_id = prefix_ + "imu_in_torso";
        // SDK quaternion: [w, x, y, z] → ROS: .x .y .z .w
        imu_msg.orientation.w = low->quaternion[0];
        imu_msg.orientation.x = low->quaternion[1];
        imu_msg.orientation.y = low->quaternion[2];
        imu_msg.orientation.z = low->quaternion[3];
        imu_msg.angular_velocity.x = low->gyroscope[0];
        imu_msg.angular_velocity.y = low->gyroscope[1];
        imu_msg.angular_velocity.z = low->gyroscope[2];
        imu_msg.linear_acceleration.x = low->accelerometer[0];
        imu_msg.linear_acceleration.y = low->accelerometer[1];
        imu_msg.linear_acceleration.z = low->accelerometer[2];
        imu_pub_->publish(imu_msg);

        std_msgs::msg::Float32 imu_temp_msg;
        imu_temp_msg.data = low->imu_temperature;
        imu_temp_pub_->publish(imu_temp_msg);

        // Odometry + TF: odom -> base_link. Same message shape as go2_pkg's
        // publish_state(), minus the freeze/drift compensation (that logic
        // exists there only to smooth odom->position around mode transitions;
        // not needed here since we don't track a GO2Mode-style state machine).
        // x/y and velocity come from driver_->GetOdomState() (rt/odommodestate,
        // confirmed live on hardware — see TOPIC_ODOM_STATE in types.hpp); if
        // that subscriber hasn't received anything yet, they fall back to zero
        // while orientation still reflects the real IMU reading. z is fixed at
        // BASE_LINK_HEIGHT so the floor sits at z=0 in odom.
        auto odom = driver_->GetOdomState();

        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = prefix_ + "odom";
        odom_msg.child_frame_id  = prefix_ + "base_link";
        odom_msg.pose.pose.position.x = odom ? odom->position[0] : 0.0;
        odom_msg.pose.pose.position.y = odom ? odom->position[1] : 0.0;
        odom_msg.pose.pose.position.z = BASE_LINK_HEIGHT;
        odom_msg.pose.pose.orientation = imu_msg.orientation;
        odom_msg.twist.twist.linear.x  = odom ? odom->velocity[0] : 0.0;
        odom_msg.twist.twist.linear.y  = odom ? odom->velocity[1] : 0.0;
        odom_msg.twist.twist.linear.z  = odom ? odom->velocity[2] : 0.0;
        odom_msg.twist.twist.angular.z = odom ? odom->yaw_speed : 0.0;
        odom_pub_->publish(odom_msg);

        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = now;
        tf_msg.header.frame_id = prefix_ + "odom";
        tf_msg.child_frame_id  = prefix_ + "base_link";
        tf_msg.transform.translation.x = odom_msg.pose.pose.position.x;
        tf_msg.transform.translation.y = odom_msg.pose.pose.position.y;
        tf_msg.transform.translation.z = odom_msg.pose.pose.position.z;
        tf_msg.transform.rotation = imu_msg.orientation;
        tf_broadcaster_->sendTransform(tf_msg);
    }

    // ── Battery (from rt/bmsstate, via driver_->GetBmsState()) ──
    auto bms = driver_->GetBmsState();
    if (bms)
    {
        sensor_msgs::msg::BatteryState bat_msg;
        bat_msg.header.stamp = now;
        bat_msg.header.frame_id = prefix_ + "base";
        bat_msg.voltage    = bms->voltage;
        bat_msg.current    = bms->current;
        bat_msg.percentage = static_cast<float>(bms->soc) / 100.0f;
        battery_pub_->publish(bat_msg);
    }

    // ── Joint states (23 joints, reindexed — same names/order as former g1_read.py) ──
    auto motor = driver_->GetMotorState();
    if (motor)
    {
        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = now;
        js_msg.name.resize(G1_NUM_JOINTS);
        js_msg.position.resize(G1_NUM_JOINTS);
        js_msg.velocity.resize(G1_NUM_JOINTS);

        for (int j = 0; j < G1_NUM_JOINTS; ++j)
        {
            js_msg.name[j]     = prefix_ + G1_JOINT_NAMES[j];
            js_msg.position[j] = motor->q[G1_MOTOR_INDICES[j]];
            js_msg.velocity[j] = motor->dq[G1_MOTOR_INDICES[j]];
        }
        joint_state_pub_->publish(js_msg);
    }
}

// ─────────────── Write side ───────────────

void RobotNode::cmd_vel_callback(geometry_msgs::msg::Twist::SharedPtr msg)
{
    if (emergency_flag_.load()) return;

    auto saturate = [](double value, double limit) -> double
    {
        if (value > limit)  return limit;
        if (value < -limit) return -limit;
        return value;
    };

    const double vx = saturate(msg->linear.x, 0.6);
    const double vy = saturate(msg->linear.y, 0.6);
    const double wz = saturate(msg->angular.z, 1.0);

    if (driver_)
    {
        driver_->move(static_cast<float>(vx), static_cast<float>(vy), static_cast<float>(wz), false);
    }
}

void RobotNode::handle_mode_srv(
    std::shared_ptr<bot_custom_interfaces::srv::Mode::Request> request,
    std::shared_ptr<bot_custom_interfaces::srv::Mode::Response> response)
{
    if (emergency_flag_.load())
    {
        response->success = false;
        response->message = "Emergency is active; mode change is blocked";
        return;
    }

    if (request->mode == "start")
    {
        if (driver_->start() != 0)
        {
            response->success = false;
            response->message = "Failed to start locomotion";
            return;
        }
        response->success = true;
        response->message = "Locomotion started successfully";
        return;
    }

    if (request->mode == "squat")
    {
        // 706 is a toggle: from DAMPING (where the firmware leaves the robot after squatting
        // down) it stands up; from any standing FSM (4, 500, 501, 801) it squats down.
        int previous_id = -1;
        driver_->get_fsm_id(previous_id);
        const bool standing_up = (previous_id == static_cast<int>(FsmId::DAMPING));

        const int rs = driver_->set_fsm_id(static_cast<int>(FsmId::BALANCE_SQUAT_SQUAT_STAND));
        if (rs != 0 || !wait_for_fsm(FsmId::BALANCE_SQUAT_SQUAT_STAND, std::chrono::seconds(3)))
        {
            RCLCPP_WARN(this->get_logger(), "Failed to set mode 'squat' (FSM 706, rc=%d)", rs);
            response->success = false;
            response->message = "Failed to set mode";
            return;
        }

        if (standing_up)
        {
            // After standing up the firmware switches to RUN (801) by itself (~6 s);
            // switch back to this G1's walk.
            const FsmId walk_id = string2fsm_id("run");
            const bool in_run = wait_for_fsm(FsmId::RUN, std::chrono::seconds(10));
            std::this_thread::sleep_for(std::chrono::milliseconds(500));  // let it settle before switching gait

            if (!in_run ||
                driver_->set_fsm_id(static_cast<int>(walk_id)) != 0 ||
                !wait_for_fsm(walk_id, std::chrono::seconds(3)))
            {
                RCLCPP_WARN(this->get_logger(), "Stood up from squat but failed to switch to walk (FSM %d)",
                    static_cast<int>(walk_id));
                response->success = false;
                response->message = "Stood up but failed to switch to walk";
                return;
            }

            RCLCPP_INFO(this->get_logger(), "Stood up from squat and switched FSM 801 -> %d",
                static_cast<int>(walk_id));
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "FSM mode changed to 'squat' (FSM 706) successfully");
        }

        response->success = true;
        response->message = "Mode changed successfully";
        return;
    }

    const ArmAction action = string2arm_action(request->mode);
    if (action != ArmAction::ERROR)
    {
        // Preset gesture: does not change the FSM.
        const int rc = driver_->execute_arm_action(static_cast<int>(action));
        if (rc != 0)
        {
            RCLCPP_WARN(this->get_logger(), "Failed to execute arm action '%s' (id %d, rc=%d)",
                request->mode.c_str(), static_cast<int>(action), rc);
            response->success = false;
            response->message = "Failed to execute arm action";
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Arm action '%s' (id %d) executed successfully",
            request->mode.c_str(), static_cast<int>(action));
        response->success = true;
        response->message = "Arm action executed successfully";
        return;
    }

    FsmId target_id = string2fsm_id(request->mode);

    if (target_id == FsmId::ERROR)
    {
        RCLCPP_WARN(this->get_logger(), "handle_mode_srv(): invalid mode '%s'", request->mode.c_str());
        response->success = false;
        response->message = "Invalid mode";
        return;
    }

    auto rs = driver_->set_fsm_id(static_cast<int>(target_id));
    if (rs != 0)
    {
        RCLCPP_WARN(this->get_logger(), "Failed to set mode '%s' (rc=%d)", request->mode.c_str(), rs);
        response->success = false;
        response->message = "Failed to set mode";
        return;
    }

    if (wait_for_fsm(target_id, std::chrono::seconds(3)))
    {
        RCLCPP_INFO(this->get_logger(), "FSM mode changed to '%s' (FSM %d) successfully",
            request->mode.c_str(), static_cast<int>(target_id));
        response->success = true;
        response->message = "Mode changed successfully";
    }
    else
    {
        RCLCPP_WARN(this->get_logger(), "Timeout waiting for FSM mode '%s' (FSM %d)",
            request->mode.c_str(), static_cast<int>(target_id));
        response->success = false;
        response->message = "Timeout waiting for FSM mode";
    }
}

void RobotNode::handle_current_mode_srv(
    std::shared_ptr<bot_custom_interfaces::srv::CurrentMode::Request> /*request*/,
    std::shared_ptr<bot_custom_interfaces::srv::CurrentMode::Response> response)
{
    int current_id = -1;
    const int rc = driver_->get_fsm_id(current_id);

    if (rc != 0)
    {
        RCLCPP_WARN(this->get_logger(), "handle_current_mode_srv(): failed to get FSM ID");
        response->mode = "unknown";
        return;
    }

    response->mode = fsm_id2string(static_cast<FsmId>(current_id));
}

void RobotNode::handle_emergency_stop_srv(
    std::shared_ptr<std_srvs::srv::SetBool::Request> /*request*/,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
    if (emergency_flag_.load())
    {
        emergency_flag_.store(false);
        RCLCPP_INFO(this->get_logger(), "Emergency stop flag reset by user request");
        response->success = true;
        return;
    }

    emergency_flag_.store(true);

    if (!driver_)
    {
        RCLCPP_WARN(this->get_logger(), "Emergency stop requested but driver is null");
        response->success = false;
        emergency_flag_.store(false);
        return;
    }

    // 1) Stop current motion
    const int rc_stop = driver_->stop_move();
    if (rc_stop != 0)
    {
        RCLCPP_WARN(this->get_logger(), "stop_move() failed during emergency");
        response->success = false;
        emergency_flag_.store(false);
        return;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    // 2) Move to a safe squat pose + damp mode
    const int rc_bal = driver_->set_fsm_id(static_cast<int>(FsmId::BALANCE_SQUAT_SQUAT_STAND));
    if (rc_bal != 0)
    {
        RCLCPP_WARN(this->get_logger(), "set_fsm_id(BALANCE_SQUAT_SQUAT_STAND) failed");
        response->success = false;
        emergency_flag_.store(false);
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Emergency stop sequence completed successfully");
    response->success = true;
}


void RobotNode::load_parameters()
{
    if (!this->has_parameter("robot.keep_move"))
        this->declare_parameter<bool>("robot.keep_move", false);
    if (!this->has_parameter("robot.speed_mode"))
        this->declare_parameter<int>("robot.speed_mode", 0);

    keep_move_  = this->get_parameter("robot.keep_move").as_bool();
    speed_mode_ = this->get_parameter("robot.speed_mode").as_int();

    RCLCPP_INFO(this->get_logger(), "Parameters: keep_move=%s | speed_mode=%d",
        keep_move_ ? "true" : "false", speed_mode_);
}


std::string RobotNode::fsm_id2string(FsmId fsm)
{
    if (fsm == FsmId::ZERO_TORQUE) {return "zero_torque";}
    else if (fsm == FsmId::DAMPING) {return "damp";}
    else if (fsm == FsmId::LOCK_STAND) {return "preparation";}
    else if (fsm == FsmId::RUN) {return "run";}
    else if (fsm == FsmId::WALK) {return "run";}
    else if (fsm == FsmId::WALK3DOF) {return "run";}
    else if (fsm == FsmId::BALANCE_SQUAT_SQUAT_STAND) {return "squat";}
    else {return "unknown";}
}

FsmId RobotNode::string2fsm_id(std::string s)
{
    if (s == "zero_torque") {return FsmId::ZERO_TORQUE;}
    else if (s == "damp") {return FsmId::DAMPING;}
    else if (s == "preparation") {return FsmId::LOCK_STAND;}
    else if (s == "run")  // walk for now: 501 only for a free 3-DOF waist, 500 otherwise (incl. unknown G1 type)
    {
        return (g1_waist_dof(driver_->GetModeMachine()) == 3) ? FsmId::WALK3DOF : FsmId::WALK;
    }
    else if (s == "squat") {return FsmId::BALANCE_SQUAT_SQUAT_STAND;}
    else {return FsmId::ERROR;}
}

bool RobotNode::wait_for_fsm(FsmId target_id, std::chrono::milliseconds timeout)
{
    const auto start_time = std::chrono::steady_clock::now();
    int current_id = -1;

    while (std::chrono::steady_clock::now() - start_time < timeout)
    {
        if (driver_->get_fsm_id(current_id) == 0 && current_id == static_cast<int>(target_id))
        {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return false;
}

ArmAction RobotNode::string2arm_action(std::string s)
{
    if (s == "right_kiss") {return ArmAction::RIGHT_KISS;}
    else if (s == "clap") {return ArmAction::CLAP;}
    else if (s == "face_wave") {return ArmAction::FACE_WAVE;}
    else if (s == "high_wave") {return ArmAction::HIGH_WAVE;}
    else if (s == "release_arm") {return ArmAction::RELEASE_ARM;}
    else {return ArmAction::ERROR;}
}




