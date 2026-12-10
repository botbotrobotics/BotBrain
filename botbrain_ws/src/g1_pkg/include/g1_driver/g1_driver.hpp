#ifndef G1DRIVER_HPP
#define G1DRIVER_HPP

#include <cmath>
#include <mutex>
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <iomanip>
#include <fstream>
#include <unistd.h>
#include <iostream>
#include "types.hpp"
#include <algorithm>
#include <filesystem>
#include <shared_mutex>

// Unitree robot
#include <unitree/robot/g1/loco/g1_loco_client.hpp>
#include <unitree/robot/g1/loco/g1_loco_api.hpp>
#include <unitree/robot/g1/arm/g1_arm_action_client.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

// Unitree IDL
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/BmsState_.hpp>
// NOTE: the G1 firmware publishes odometry using the Go2-shaped SportModeState_
// message (unitree_go, not unitree_hg) — see TOPIC_ODOM_STATE in types.hpp.
#include <unitree/idl/go2/SportModeState_.hpp>

// Simple thread-safe buffer for the latest value of type T.
template <typename T>
class DataBuffer 
{
public:
    // Store a new value (overwrite the previous one).
    void SetData(const T &newData) 
    {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        data_ = std::make_shared<T>(newData);
    }

    /**
     * @brief Get the latest value.
     * @return Shared pointer to the value, or nullptr if empty.
     */
    std::shared_ptr<const T> GetData() const 
    {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        return data_;
    }
private:
  std::shared_ptr<T> data_;
  mutable std::shared_mutex mutex_;
};

// Driver for Unitree G1 locomotion and upper body control.
class G1Driver
{
private:
    std::atomic<uint8_t> mode_machine_{0};  // Last machine mode (G1 type) received from low state; 0 until the first message.

    DataBuffer<MotorState>   motor_state_buffer_; // Latest motor state (positions/velocities).
    DataBuffer<G1LowState>   low_state_buffer_;    // Latest IMU state (from rt/lowstate).
    DataBuffer<G1BmsState>   bms_state_buffer_;    // Latest battery state (from rt/bmsstate).
    DataBuffer<G1OdomState> odom_state_buffer_;  // Latest odometry state (from rt/odommodestate).

    std::unique_ptr<unitree::robot::g1::LocoClient> client_; // High-level loco client (walking/FSM).

    // Unitree preset arm actions client (clap, face wave, ...).
    std::unique_ptr<unitree::robot::g1::G1ArmActionClient> arm_action_client_;

    // Publisher for low-level commands.

    // Subscriber for low-level state.
    unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::LowState_> lowstate_subscriber_;

    // Subscriber for battery state (separate DDS topic — see TOPIC_BMS_STATE in types.hpp).
    unitree::robot::ChannelSubscriberPtr<unitree_hg::msg::dds_::BmsState_> bmsstate_subscriber_;

    // Subscriber for odometry state (Go2-shaped message — see TOPIC_ODOM_STATE in types.hpp).
    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::SportModeState_> odomstate_subscriber_;

    // Throttle bookkeeping (30 Hz decimation, mirrors GO2Driver).
    std::chrono::steady_clock::time_point last_low_state_time_{};
    std::chrono::steady_clock::time_point last_bms_state_time_{};
    std::chrono::steady_clock::time_point last_odom_state_time_{};

public:
    // Initializes Unitree DDS ChannelFactory once.
    G1Driver();

    // Destructor.
    ~G1Driver();

    // ─────────────── Loco client (walking / FSM) ───────────────

    /**
     * @brief Initialize the locomotion client and set basic parameters.
     * @param speed_mode Speed mode index.
     * @param keep_move  Enable or disable continuous gait.
     * @return true on success, false on failure.
    */
    bool init_loco_client(int speed_mode, bool keep_move);

    // Subscribe to rt/lowstate, the source of motor, IMU and temperature data.
    bool init_low_level();

    // Initialize the battery-state subscriber (rt/bmsstate). Non-fatal to overall
    // driver init if it fails — battery reporting is best-effort.
    bool init_bms_client();

    // Initialize the odometry-state subscriber (rt/odommodestate). Fatal to overall
    // driver init if it fails — without it there is no position/velocity for odom + TF.
    bool init_odom_client();

    // Initialize the Unitree preset arm actions client. Non-fatal to overall driver
    // init if it fails — only the preset gestures become unavailable.
    bool init_arm_action_client();

    // Execute a Unitree preset arm action by id (see ArmAction in types.hpp).
    // Returns the SDK rc (0 = success), or -1 if the client is not initialized.
    int execute_arm_action(int action_id);

    //Set FSM ID.
    int set_fsm_id(int fsm_id);

    // Get current FSM ID.
    int get_fsm_id(int& fsm_id);

    // Get current FSM mode (e.g. 0 = stand, 1 = move).
    int get_fsm_mode(int& fsm_mode);

    // Get current balance mode.
    int get_balance_mode(int& balance_mode);

    // Start locomotion client.
    int start();

    // Set speed mode.
    int set_speed_mode(int speed_mode);

    // Enable or disable continuous gait.
    int continuous_gait(bool flag);

    /**
     * @brief Command base velocity (continuous gait).
     *
     * @param vx   Linear velocity in X (m/s).
     * @param vy   Linear velocity in Y (m/s).
     * @param vyaw Angular velocity around Z (rad/s).
     */
    int move(float vx, float vy, float vyaw);

    // Command base velocity with continuous flag.
    int move(float vx, float vy, float vyaw, bool continous_move);

    // Stop base motion.
    int stop_move();

    // ─────────────── State access (only valid after init_low_level / init_bms_client) ───────────────

    // Latest IMU state (from rt/lowstate), or nullptr if not received yet.
    std::shared_ptr<const G1LowState> GetLowState() const;

    // Latest battery state (from rt/bmsstate), or nullptr if not received yet.
    std::shared_ptr<const G1BmsState> GetBmsState() const;

    // Latest motor state (positions/velocities for all G1_NUM_MOTOR joints, from
    // rt/lowstate), or nullptr if not received yet.
    std::shared_ptr<const MotorState> GetMotorState() const;

    // Latest odometry state (from rt/odommodestate), or nullptr if not received yet.
    std::shared_ptr<const G1OdomState> GetOdomState() const;

    // Latest G1 type (LowState_.mode_machine, from rt/lowstate), or 0 if not received yet.
    uint8_t GetModeMachine() const;

private:
    // Low State Callback function
    void low_state_callback(const void* message);

    // Battery State Callback function
    void bms_state_callback(const void* message);

    // Odom State Callback function
    void odom_state_callback(const void* message);

    // ─────────────── Utils functions ───────────────

    // Compute CRC32 for LowState_ messages.
    inline uint32_t crc3_2_core(uint32_t *ptr, uint32_t len);
};

#endif // G1DRIVER_HPP