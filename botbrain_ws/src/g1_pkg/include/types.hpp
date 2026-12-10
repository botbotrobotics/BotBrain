#pragma once
#include <array>
#include <cstdint>
#include <string>

#define MAX_ATTEMPTS 5 // max number of retry attempts

const int G1_NUM_MOTOR = 29; // number of motors stored in arrays (legs + waist + arms)

// DDS subscriber rate limits, measured live against the real robot (see g1_pkg git
// history for the throwaway probes used to confirm these):
//   rt/lowstate      publishes at ~1039 Hz → decimated to 30 Hz (33 ms).
//   rt/odommodestate publishes at ~489 Hz  → decimated to 30 Hz (33 ms), same as lowstate.
//   rt/lf/bmsstate   publishes at ~20 Hz   → decimated to 20 Hz (50 ms), i.e. kept
//                                             at its native rate (no headroom to cut).
// Without these throttles the driver callbacks (and everything downstream:
// joint_states/imu/battery/odom publishers) would run far more often than useful.
constexpr int SUBSCRIBER_INTERVAL_MS = 33;      // 30 Hz, for rt/lowstate and rt/odommodestate
constexpr int BMS_SUBSCRIBER_INTERVAL_MS = 50;  // 20 Hz, for rt/lf/bmsstate

// DDS topics read directly from the robot (no ROS bridge involved).
constexpr const char* TOPIC_LOW_STATE = "rt/lowstate";
// NOTE: unitree_hg::LowState_ has no embedded battery fields (unlike unitree_go::LowState_).
// Battery comes from a separate unitree_hg::BmsState_ message. Confirmed live against the
// real robot: "rt/bmsstate" (and 10 other no-lf variants tried) carry no data — only
// "rt/lf/bmsstate" does. Still a raw DDS ChannelSubscriber, no ROS bridge involved — "lf/"
// is simply the channel name the robot's own firmware uses for this particular signal.
constexpr const char* TOPIC_BMS_STATE = "rt/lf/bmsstate";
// NOTE: odometry (position/velocity) is NOT exposed by LocoClient, nor by
// unitree_hg::SportModeState_ (which only has fsm_id/fsm_mode/task_id/task_time).
// Confirmed live against the real robot: the G1 firmware instead publishes this data
// using the Go2-shaped unitree_go::msg::dds_::SportModeState_ message on "rt/odommodestate"
// (~489 Hz, real position/velocity/yaw_speed) — "rt/sportmodestate" carries nothing.
constexpr const char* TOPIC_ODOM_STATE = "rt/odommodestate";

// Number of joints published in JointState (subset of G1_NUM_MOTOR: legs + waist_yaw + arms,
// matches the 23 names/indices used by the former g1_read.py create_joint_msg()).
constexpr int G1_NUM_JOINTS = 23;

// Maps published joint index (0-22) → raw SDK motor index (0-28). Order: left leg, right leg,
// waist_yaw, left arm, right arm — mirrors the indices in the former g1_read.py.
constexpr std::array<int, G1_NUM_JOINTS> G1_MOTOR_INDICES = {
    0, 1, 2, 3, 4, 5,        // left leg: hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll
    6, 7, 8, 9, 10, 11,      // right leg: hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll
    12,                      // waist_yaw
    15, 16, 17, 18, 19,      // left arm: shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll
    22, 23, 24, 25, 26       // right arm: shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_roll
};

// Joint names matching G1_MOTOR_INDICES order (same names as the former g1_read.py).
inline const std::array<std::string, G1_NUM_JOINTS> G1_JOINT_NAMES = {
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    "waist_yaw_joint",
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint",
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint",
};

// IMU + battery state read from rt/lowstate + rt/bmsstate (DDS), decimated to 30 Hz.
struct G1LowState
{
    // IMU (unitree_hg::LowState_.imu_state())
    std::array<float, 4> quaternion{};    // w, x, y, z
    std::array<float, 3> gyroscope{};     // rad/s
    std::array<float, 3> accelerometer{}; // m/s²
    float imu_temperature{0.0f};          // °C
};

// Battery state read from rt/bmsstate (unitree_hg::BmsState_), decimated to 30 Hz.
struct G1BmsState
{
    float voltage{0.0f};  // V (bmsvoltage[0], mV → V)
    float current{0.0f};  // A (current, mA → A)
    uint8_t soc{0};       // state of charge [0-100]
};

// Odometry state read from rt/odommodestate (unitree_go::msg::dds_::SportModeState_ —
// yes, the Go2-shaped message; see TOPIC_ODOM_STATE note above), decimated to 30 Hz.
struct G1OdomState
{
    uint8_t mode{0};
    uint8_t gait_type{0};

    std::array<float, 3> position{}; // body position [m]
    std::array<float, 3> velocity{}; // body velocity [m/s]
    float yaw_speed{0.0f};           // yaw angular velocity [rad/s]
};

// FSM IDs used by the loco client.
enum class FsmId : int 
{
    ZERO_TORQUE = 0,
    DAMPING = 1,
    SQUAT_POS = 2,
    SIT_POS = 3,
    LOCK_STAND = 4,
    WALK = 500,
    WALK3DOF = 501,
    LIE_DOWN_STAND_UP = 702, // lie down or stand up
    BALANCE_SQUAT_SQUAT_STAND = 706, // balance squat or squat stand
    RUN = 801,
    ERROR = -1,
};

// Waist DOF from LowState_.mode_machine (G1 type), per unitree_ros/robots/g1_description.
// Locked-waist variants return 1: the 3 waist motors exist but the waist acts as 1 DOF.
// Returns 0 when unknown (no lowstate yet, simulation, or a value not in the table).
inline int g1_waist_dof(uint8_t mode_machine)
{
    switch (mode_machine)
    {
        case 2: case 5: case 11: case 13: case 15: case 18: return 3;  // 29 DoF
        case 1: case 4: case 10:                             return 1;  // 23 DoF
        case 3: case 6: case 12: case 14: case 16:           return 1;  // 29 DoF, waist locked
        default:                                             return 0;
    }
}

// Unitree preset arm actions (G1ArmActionClient::ExecuteAction ids, see
// unitree/robot/g1/arm/g1_arm_action_client.hpp). Only accepted in FSM 500/501/801.
enum class ArmAction : int
{
    RIGHT_KISS  = 12, // SDK maps both "left kiss" and "right kiss" to 12
    CLAP        = 17,
    FACE_WAVE   = 25,
    HIGH_WAVE   = 26,
    RELEASE_ARM = 99, // releases an action that holds its last keyframe
    ERROR       = -1,
};

// Preset base speed modes.
enum class Speed : int
{
    SPEED_1M_S   = 0,  // 1.0 m/s
    SPEED_2M_S   = 1,  // 2.0 m/s
    SPEED_2_7M_S = 2,  // 2.7 m/s
    SPEED_3M_S   = 3   // 3.0 m/s (modo Run)
};

// Balance mode reported by the robot.
enum class BalanceMode : int
{
    BALANCE_STANDING = 0,
    CONTINUOUS_MOVEMENT = 1,
    FORCED_STANDING = 2,
};

// FSM mode (high-level state).
enum class FmmMode : int
{
    STANDING = 0,
    MOVING = 1,
};

// Motor feedback state (position and velocity).
struct MotorState 
{
    std::array<float, G1_NUM_MOTOR> q  {};
    std::array<float, G1_NUM_MOTOR> dq {};
};

// Motor command struct used for higher-level planning.
struct MotorCommand 
{
    std::array<float, G1_NUM_MOTOR> q_target  {};
    std::array<float, G1_NUM_MOTOR> dq_target {};
    std::array<float, G1_NUM_MOTOR> kp        {};
    std::array<float, G1_NUM_MOTOR> kd        {};
    std::array<float, G1_NUM_MOTOR> tau_ff    {};
};

// Mode for PR/AB control.
enum PRorAB { PR = 0, AB = 1 };
