#include <mutex>
#include <thread>
#include <chrono>

#include "go2_driver.hpp"

GO2Driver::GO2Driver()
{
    // Initialize Unitree DDS ChannelFactory only once
    static std::once_flag unitree_dds_once;
    std::call_once(unitree_dds_once, []()
    {
        std::cerr << "[GO2Driver] ChannelFactory Init(0)\n";
        unitree::robot::ChannelFactory::Instance()->Init(0);
    });
}

GO2Driver::~GO2Driver()
{
    sport_client_.reset();
    vui_client_.reset();
    robot_state_client_.reset();
    obstacles_avoid_client_.reset();
    sport_state_sub_.reset();
    low_state_sub_.reset();
}

bool GO2Driver::init_sport_client()
{
    bool ok = false;
    auto backoff = std::chrono::milliseconds(500);

    try
    {
        sport_client_ = std::make_unique<unitree::robot::go2::SportClient>();
        sport_client_->SetTimeout(10.0f);

        for (int i = 1; i <= MAX_ATTEMPTS; ++i)
        {
            try
            {
                sport_client_->Init();
                ok = true;
                break;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[GO2Driver] SportClient Init() failed, attempt " << i << "/"
                    << MAX_ATTEMPTS << ": " << e.what() << "\n";
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)) { backoff += std::chrono::milliseconds(500); }
        }
        if (!ok) return false;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[GO2Driver] Exception in init: " << e.what() << "\n";
        return false;
    }
    catch (...)
    {
        std::cerr << "[GO2Driver] Unknown exception in init\n";
        return false;
    }

    std::cerr << "[GO2Driver] SportClient initialized successfully\n";
    return true;
}

bool GO2Driver::init_vui_client()
{
    bool ok = false;
    auto backoff = std::chrono::milliseconds(500);

    try
    {
        vui_client_ = std::make_unique<unitree::robot::go2::VuiClient>();
        vui_client_->SetTimeout(10.0f);

        for (int i = 1; i <= MAX_ATTEMPTS; ++i)
        {
            try
            {
                vui_client_->Init();
                ok = true;
                break;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[GO2Driver] VuiClient Init() failed, attempt " << i << "/"
                    << MAX_ATTEMPTS << ": " << e.what() << "\n";
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)) { backoff += std::chrono::milliseconds(500); }
        }
        if (!ok) return false;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[GO2Driver] Exception in VuiClient init: " << e.what() << "\n";
        return false;
    }
    catch (...)
    {
        std::cerr << "[GO2Driver] Unknown exception in VuiClient init\n";
        return false;
    }

    std::cerr << "[GO2Driver] VuiClient initialized successfully\n";
    return true;
}

bool GO2Driver::init_state_subscribers()
{
    auto backoff = std::chrono::milliseconds(500);

    // ── Sport mode state subscriber ──
    {
        bool ok = false;
        try
        {
            sport_state_sub_.reset(
                new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>(
                    TOPIC_SPORT_STATE));

            for (int i = 1; i <= MAX_ATTEMPTS; ++i)
            {
                try
                {
                    sport_state_sub_->InitChannel(
                        std::bind(&GO2Driver::sport_state_callback, this, std::placeholders::_1), 1);
                    ok = true;
                    break;
                }
                catch (const std::exception& e)
                {
                    std::cerr << "[GO2Driver] Sport state subscriber init failed, attempt " << i << "/"
                        << MAX_ATTEMPTS << ": " << e.what() << "\n";
                }
                std::this_thread::sleep_for(backoff);
                if (backoff < std::chrono::seconds(2)) { backoff += std::chrono::milliseconds(500); }
            }
            if (!ok) return false;
        }
        catch (const std::exception& e)
        {
            std::cerr << "[GO2Driver] Exception in sport state subscriber: " << e.what() << "\n";
            return false;
        }
        catch (...)
        {
            std::cerr << "[GO2Driver] Unknown exception in sport state subscriber\n";
            return false;
        }
        std::cerr << "[GO2Driver] Sport state subscriber initialized\n";
    }

    // ── Low state subscriber ──
    {
        bool ok = false;
        backoff = std::chrono::milliseconds(500);
        try
        {
            low_state_sub_.reset(
                new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>(
                    TOPIC_LOW_STATE));

            for (int i = 1; i <= MAX_ATTEMPTS; ++i)
            {
                try
                {
                    low_state_sub_->InitChannel(
                        std::bind(&GO2Driver::low_state_callback, this, std::placeholders::_1), 1);
                    ok = true;
                    break;
                }
                catch (const std::exception& e)
                {
                    std::cerr << "[GO2Driver] Low state subscriber init failed, attempt " << i << "/"
                        << MAX_ATTEMPTS << ": " << e.what() << "\n";
                }
                std::this_thread::sleep_for(backoff);
                if (backoff < std::chrono::seconds(2)) { backoff += std::chrono::milliseconds(500); }
            }
            if (!ok) return false;
        }
        catch (const std::exception& e)
        {
            std::cerr << "[GO2Driver] Exception in low state subscriber: " << e.what() << "\n";
            return false;
        }
        catch (...)
        {
            std::cerr << "[GO2Driver] Unknown exception in low state subscriber\n";
            return false;
        }
        std::cerr << "[GO2Driver] Low state subscriber initialized\n";
    }

    return true;
}

bool GO2Driver::init_robot_state_client()
{
    bool ok = false;
    auto backoff = std::chrono::milliseconds(500);

    try
    {
        robot_state_client_ = std::make_unique<unitree::robot::go2::RobotStateClient>();
        robot_state_client_->SetTimeout(10.0f);

        for (int i = 1; i <= MAX_ATTEMPTS; ++i)
        {
            try
            {
                robot_state_client_->Init();
                ok = true;
                break;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[GO2Driver] RobotStateClient Init() failed, attempt " << i << "/"
                    << MAX_ATTEMPTS << ": " << e.what() << "\n";
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)) { backoff += std::chrono::milliseconds(500); }
        }
        if (!ok) return false;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[GO2Driver] Exception in RobotStateClient init: " << e.what() << "\n";
        return false;
    }
    catch (...)
    {
        std::cerr << "[GO2Driver] Unknown exception in RobotStateClient init\n";
        return false;
    }

    std::cerr << "[GO2Driver] RobotStateClient initialized successfully\n";
    return true;
}

bool GO2Driver::init_obstacles_avoid_client()
{
    bool ok = false;
    auto backoff = std::chrono::milliseconds(500);

    try
    {
        obstacles_avoid_client_ = std::make_unique<unitree::robot::go2::ObstaclesAvoidClient>();
        obstacles_avoid_client_->SetTimeout(10.0f);

        for (int i = 1; i <= MAX_ATTEMPTS; ++i)
        {
            try
            {
                obstacles_avoid_client_->Init();
                ok = true;
                break;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[GO2Driver] ObstaclesAvoidClient Init() failed, attempt " << i << "/"
                    << MAX_ATTEMPTS << ": " << e.what() << "\n";
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)) { backoff += std::chrono::milliseconds(500); }
        }
        if (!ok) return false;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[GO2Driver] Exception in ObstaclesAvoidClient init: " << e.what() << "\n";
        return false;
    }
    catch (...)
    {
        std::cerr << "[GO2Driver] Unknown exception in ObstaclesAvoidClient init\n";
        return false;
    }

    std::cerr << "[GO2Driver] ObstaclesAvoidClient initialized successfully\n";
    return true;
}

int32_t GO2Driver::ServiceSwitch(const std::string& name, int32_t swit)
{
    if (!robot_state_client_) return -1;
    int32_t status = 0;
    return robot_state_client_->ServiceSwitch(name, swit, status);
}

// ─────────────── Sport mode commands ───────────────

int32_t GO2Driver::Damp()
{
    return sport_client_->Damp();
}

int32_t GO2Driver::BalanceStand()
{
    return sport_client_->BalanceStand();
}

int32_t GO2Driver::StopMove()
{
    return sport_client_->StopMove();
}

int32_t GO2Driver::StandUp()
{
    return sport_client_->StandUp();
}

int32_t GO2Driver::StandDown()
{
    return sport_client_->StandDown();
}

int32_t GO2Driver::Sit()
{
    return sport_client_->Sit();
}

int32_t GO2Driver::Euler(float roll, float pitch, float yaw)
{
    return sport_client_->Euler(roll, pitch, yaw);
}

int32_t GO2Driver::Move(float vx, float vy, float vyaw)
{
    return sport_client_->Move(vx, vy, vyaw);
}

int32_t GO2Driver::SpeedLevel(int level)
{
    return sport_client_->SpeedLevel(level);
}

int32_t GO2Driver::Pose(bool flag)
{
    return sport_client_->Pose(flag);
}

// ─────────────── VUI commands ───────────────

int32_t GO2Driver::SetBrightness(int brightness)
{
    if (!vui_client_) return -1;
    return vui_client_->SetBrightness(brightness);
}

// ─────────────── Obstacle avoidance commands ───────────────

int32_t GO2Driver::ObstacleAvoidance(bool enable)
{
    if (!obstacles_avoid_client_) return -1;
    return obstacles_avoid_client_->SwitchSet(enable);
}

// ─────────────── State access ───────────────

uint8_t GO2Driver::GetMode() const
{
    auto state = sport_state_buffer_.GetData();
    if (!state) return 0;
    return state->mode;
}

std::shared_ptr<const GO2SportState> GO2Driver::GetSportState() const
{
    return sport_state_buffer_.GetData();
}

std::shared_ptr<const GO2LowState> GO2Driver::GetLowState() const
{
    return low_state_buffer_.GetData();
}

// ─────────────── Callbacks ───────────────

void GO2Driver::sport_state_callback(const void* message)
{
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_sport_state_time_).count()
            < SUBSCRIBER_INTERVAL_MS)
        return;
    last_sport_state_time_ = now;

    const auto& msg = *(const unitree_go::msg::dds_::SportModeState_*)message;

    GO2SportState s;
    s.mode      = msg.mode();

    for (int i = 0; i < 3; ++i)
    {
        s.position[i] = msg.position()[i];
        s.velocity[i] = msg.velocity()[i];
    }
    s.yaw_speed = msg.yaw_speed();

    // IMU — SDK quaternion order: w, x, y, z
    for (int i = 0; i < 4; ++i)
        s.quaternion[i] = msg.imu_state().quaternion()[i];
    for (int i = 0; i < 3; ++i)
    {
        s.gyroscope[i]     = msg.imu_state().gyroscope()[i];
        s.accelerometer[i] = msg.imu_state().accelerometer()[i];
    }
    s.imu_temperature = msg.imu_state().temperature();

    sport_state_buffer_.SetData(s);
}

void GO2Driver::low_state_callback(const void* message)
{
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_low_state_time_).count()
            < SUBSCRIBER_INTERVAL_MS)
        return;
    last_low_state_time_ = now;

    const auto& msg = *(const unitree_go::msg::dds_::LowState_*)message;

    GO2LowState s;

    for (int i = 0; i < GO2_NUM_MOTOR; ++i)
    {
        s.motor_q[i]           = msg.motor_state()[i].q();
        s.motor_dq[i]          = msg.motor_state()[i].dq();
        s.motor_temperature[i] = msg.motor_state()[i].temperature();
    }

    s.power_v     = msg.power_v();
    s.bms_current = msg.bms_state().current();
    s.bms_soc     = msg.bms_state().soc();

    low_state_buffer_.SetData(s);
}
