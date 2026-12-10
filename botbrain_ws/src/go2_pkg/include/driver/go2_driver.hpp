#ifndef GO2DRIVER_HPP
#define GO2DRIVER_HPP

#include <mutex>
#include <atomic>
#include <chrono>
#include <iostream>

#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unitree/robot/go2/vui/vui_client.hpp>
#include <unitree/robot/go2/robot_state/robot_state_client.hpp>
#include <unitree/robot/go2/obstacles_avoid/obstacles_avoid_client.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/idl/go2/LowState_.hpp>

#include "types.hpp"

// Driver for Unitree GO2W using the SDK2 SportClient and VuiClient.
class GO2Driver
{
public:
    GO2Driver();
    ~GO2Driver();

    // Initialize sport client. Returns true on success.
    bool init_sport_client();

    // Initialize VUI client. Returns true on success.
    bool init_vui_client();

    // Initialize RobotState client. Returns true on success.
    bool init_robot_state_client();

    // Initialize ObstaclesAvoid client. Returns true on success.
    bool init_obstacles_avoid_client();

    // Switch a named service on (swit=1) or off (swit=0). Returns SDK status code.
    int32_t ServiceSwitch(const std::string& name, int32_t swit);

    // Initialize DDS subscribers (sport state + low state). Returns true on success.
    bool init_state_subscribers();

    // ─────────────── Sport mode commands ───────────────

    int32_t Damp();
    int32_t BalanceStand();
    int32_t StopMove();
    int32_t StandUp();
    int32_t StandDown();
    int32_t Sit();
    int32_t Euler(float roll, float pitch, float yaw);
    int32_t Move(float vx, float vy, float vyaw);
    int32_t SpeedLevel(int level);
    int32_t Pose(bool flag);

    // ─────────────── VUI commands ───────────────

    int32_t SetBrightness(int brightness);

    // ─────────────── Obstacle avoidance commands ───────────────

    int32_t ObstacleAvoidance(bool enable);

    // ─────────────── State access (only valid after init_state_subscribers) ───────────────

    uint8_t GetMode() const;

    std::shared_ptr<const GO2SportState> GetSportState() const;
    std::shared_ptr<const GO2LowState>   GetLowState() const;

private:
    std::unique_ptr<unitree::robot::go2::SportClient>          sport_client_;
    std::unique_ptr<unitree::robot::go2::VuiClient>            vui_client_;
    std::unique_ptr<unitree::robot::go2::RobotStateClient>     robot_state_client_;
    std::unique_ptr<unitree::robot::go2::ObstaclesAvoidClient> obstacles_avoid_client_;

    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> low_state_sub_;
    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::SportModeState_> sport_state_sub_;

    DataBuffer<GO2SportState> sport_state_buffer_;
    DataBuffer<GO2LowState>   low_state_buffer_;

    void sport_state_callback(const void* message);
    void low_state_callback(const void* message);

    std::chrono::steady_clock::time_point last_sport_state_time_{};
    std::chrono::steady_clock::time_point last_low_state_time_{};
};

#endif // GO2DRIVER_HPP
