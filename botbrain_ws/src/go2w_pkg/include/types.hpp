#pragma once

#include <array>
#include <memory>
#include <string>
#include <cstdint>
#include <shared_mutex>

#define MAX_ATTEMPTS 5 // max number of retry attempts

// Velocity thresholds for movement detection
#define LINEAR_THRESHOLD 0.08f
#define ANGULAR_THRESHOLD 0.1f

// DDS subscriber rate limit: 30 Hz → 33 ms between accepted messages.
constexpr int SUBSCRIBER_INTERVAL_MS = 33;

// DDS topics: the GO2W publishes state on the lf/ channels at 20 Hz. The non-lf
// channels run at ~455 Hz on other Unitree models but have no publisher here —
// subscribing to them leaves GetSportState() empty, so publish_state() emits no
// odom and no TF, which stalls the whole Nav2 lifecycle chain. 20 Hz is below
// SUBSCRIBER_INTERVAL_MS (33 ms), so the throttle is a no-op on this model.
constexpr const char* TOPIC_SPORT_STATE = "rt/lf/sportmodestate";
constexpr const char* TOPIC_LOW_STATE   = "rt/lf/lowstate";

// Number of motors on the GO2 (4 legs × 3 joints + 4 foot motors).
constexpr int GO2_NUM_MOTOR = 20;

// Number of published joints (4 legs × 4 joints: hip, thigh, calf, foot).
constexpr int GO2_NUM_JOINTS = 16;

// Maps published joint index (0-15) → raw SDK motor index (0-19).
// Order: FL(hip,thigh,calf,foot) FR(...) RL(...) RR(...)
constexpr std::array<int, GO2_NUM_JOINTS> GO2_MOTOR_INDICES = {
    3, 4, 5, 13,    // FL: hip, thigh, calf, foot
    0, 1, 2, 12,    // FR: hip, thigh, calf, foot
    9, 10, 11, 15,  // RL: hip, thigh, calf, foot
    6, 7, 8, 14     // RR: hip, thigh, calf, foot
};

// Joint names matching GO2_MOTOR_INDICES order.
inline const std::array<std::string, GO2_NUM_JOINTS> GO2_JOINT_NAMES = {
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint", "FL_foot_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint", "FR_foot_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint", "RL_foot_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint", "RR_foot_joint",
};

// Sport mode values reported by the robot.
enum class GO2Mode : uint8_t
{
    BALANCE_STAND = 1,
    POSE          = 2,
    MOVING        = 3,
    STAND_DOWN    = 5,
    STAND_UP      = 6,
    DAMP          = 7,
    SIT           = 10,
};

// Sport mode state tracked from DDS feedback.
struct GO2SportState
{
    uint8_t mode{0};
    uint8_t gait_type{0};

    // Body position [m]
    std::array<float, 3> position{};

    // Body velocity [m/s]
    std::array<float, 3> velocity{};

    // Yaw angular velocity [rad/s]
    float yaw_speed{0.0f};

    // IMU
    std::array<float, 4> quaternion{};    // w, x, y, z
    std::array<float, 3> gyroscope{};     // rad/s
    std::array<float, 3> accelerometer{}; // m/s²
    float imu_temperature{0.0f};          // °C
};

// Low-level state tracked from DDS feedback.
struct GO2LowState
{
    // Motor feedback (indexed by raw SDK order, 0–19).
    std::array<float, GO2_NUM_MOTOR> motor_q{};           // position  [rad]
    std::array<float, GO2_NUM_MOTOR> motor_dq{};          // velocity  [rad/s]
    std::array<float, GO2_NUM_MOTOR> motor_temperature{};  // temperature [°C]

    // Battery
    float power_v{0.0f};       // bus voltage [V]
    float bms_current{0.0f};   // battery current [A]
    uint8_t bms_soc{0};        // state of charge [0-100]
};

// Thread-safe buffer for the latest value of type T.
template <typename T>
class DataBuffer
{
public:
    void SetData(const T &newData)
    {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        data_ = std::make_shared<T>(newData);
    }

    std::shared_ptr<const T> GetData() const
    {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        return data_;
    }

private:
    std::shared_ptr<T> data_;
    mutable std::shared_mutex mutex_;
};


enum BatteryStatus : std::uint8_t
{
  NORMAL    = 0,  // battery >= 8%
  WARNING   = 1,  // battery > 5% and battery < 8%
  EMERGENCY = 2,  // battery <= 5%
};