#include <mutex>                                             
#include <thread>                                          
#include <chrono>    

#include "g1_driver.hpp"

G1Driver::G1Driver()
{
    // Initialize Unitree DDS ChannelFactory only once
    static std::once_flag unitree_dds_once;
    std::call_once(unitree_dds_once, []()
    {
        std::cerr << "[G1Driver] ChannelFactory Init(0)\n";
        unitree::robot::ChannelFactory::Instance()->Init(0);  
    });
}

G1Driver::~G1Driver()
{
    // Release loco and arm action clients
    arm_action_client_.reset();
    client_.reset();
}

bool G1Driver::init_arm_action_client()
{
    bool ok_init = false;
    auto backoff = std::chrono::milliseconds(500);

    try
    {
        arm_action_client_ = std::make_unique<unitree::robot::g1::G1ArmActionClient>();
        arm_action_client_->SetTimeout(10.0f);  // ExecuteAction blocks until the gesture ends

        for (int i = 1; i <= MAX_ATTEMPTS; ++i)
        {
            try
            {
                arm_action_client_->Init();
                ok_init = true;
                break;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[G1Driver] G1ArmActionClient Init() failed, attempt " << i << "/"
                    << MAX_ATTEMPTS << ": " << e.what() << "\n";
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)) {backoff += std::chrono::milliseconds(500);}
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "[G1Driver] Exception in init_arm_action_client: " << e.what() << "\n";
        return false;
    }
    catch (...)
    {
        std::cerr << "[G1Driver] Unknown exception in init_arm_action_client\n";
        return false;
    }

    if (!ok_init) arm_action_client_.reset();
    return ok_init;
}

int G1Driver::execute_arm_action(int action_id)
{
    if (!arm_action_client_) return -1;
    return arm_action_client_->ExecuteAction(action_id);
}

bool G1Driver::init_bms_client()
{
    bool ok_init = false;
    auto backoff = std::chrono::milliseconds(500);

    try
    {
        bmsstate_subscriber_.reset(
            new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::BmsState_>(TOPIC_BMS_STATE));

        for (int i = 1; i <= MAX_ATTEMPTS; ++i)
        {
            try
            {
                bmsstate_subscriber_->InitChannel(std::bind(&G1Driver::bms_state_callback, this,
                    std::placeholders::_1), 1);
                ok_init = true;
                break;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[G1Driver] Init BmsState channel failed, attempt " << i << "/"
                    << MAX_ATTEMPTS << ": " << e.what() << "\n";
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)) {backoff += std::chrono::milliseconds(500);}
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "[G1Driver] Exception in init_bms_client: " << e.what() << "\n";
        return false;
    }
    catch (...)
    {
        std::cerr << "[G1Driver] Unknown exception in init_bms_client\n";
        return false;
    }

    return ok_init;
}

bool G1Driver::init_odom_client()
{
    bool ok_init = false;
    auto backoff = std::chrono::milliseconds(500);

    try
    {
        odomstate_subscriber_.reset(
            new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>(TOPIC_ODOM_STATE));

        for (int i = 1; i <= MAX_ATTEMPTS; ++i)
        {
            try
            {
                odomstate_subscriber_->InitChannel(std::bind(&G1Driver::odom_state_callback, this,
                    std::placeholders::_1), 1);
                ok_init = true;
                break;
            }
            catch (const std::exception& e)
            {
                std::cerr << "[G1Driver] Init OdomModeState channel failed, attempt " << i << "/"
                    << MAX_ATTEMPTS << ": " << e.what() << "\n";
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)) {backoff += std::chrono::milliseconds(500);}
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "[G1Driver] Exception in init_odom_client: " << e.what() << "\n";
        return false;
    }
    catch (...)
    {
        std::cerr << "[G1Driver] Unknown exception in init_odom_client\n";
        return false;
    }

    return ok_init;
}

bool G1Driver::init_loco_client(int speed_mode, bool keep_move)
{
    bool ok_init = false;   
    auto backoff = std::chrono::milliseconds(500);  // initial backoff
    
    try 
    {
        client_ = std::make_unique<unitree::robot::g1::LocoClient>();
        client_->SetTimeout(2.0f);

        // 1) Init() with retries
        for (int i = 1; i <= MAX_ATTEMPTS; ++i) 
        {                
            try 
            {  
                client_->Init();
                ok_init = true;
                break;
            } 
            catch (const std::exception& e) 
            {
                std::cerr << "[G1Driver] LocoClient Init() failed, attempt " << i << "/"
                    << MAX_ATTEMPTS << ": " << e.what() << "\n";
            } 
            std::this_thread::sleep_for(backoff);  
            if (backoff < std::chrono::seconds(2)) {backoff += std::chrono::milliseconds(500);}            
        }
        if (!ok_init) return false;  

        ok_init = false; 
        std::this_thread::sleep_for(std::chrono::milliseconds(250)); 
        
        // 2) Continuous gait on/off with retries
        for (int i = 1; i <= MAX_ATTEMPTS; ++i) 
        {
            const int rc = continuous_gait(keep_move);
            if (rc == 0) 
            {
                ok_init = true;               
                break;                                               
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)) {backoff += std::chrono::milliseconds(500);} 
        }
        if (!ok_init) return false;                                        

        std::this_thread::sleep_for(std::chrono::milliseconds(250));  

        ok_init = false;   
        
        // 3) Set speed mode with retries
        for (int i = 1; i <= MAX_ATTEMPTS; ++i) 
        {
            const int rc = set_speed_mode(speed_mode);
            if (rc == 0) {
                ok_init = true;                                           
                break;                                                
            }
            std::this_thread::sleep_for(backoff);
            if (backoff < std::chrono::seconds(2)){backoff += std::chrono::milliseconds(500);} 
        }
        if (!ok_init) return false;                   
    } 
    catch (const std::exception& e) 
    {
        std::cerr << "[G1Driver] Exception in init_loco_client: " << e.what() << "\n"; 
        return false;
    } 
    catch (...) 
    {
        std::cerr << "[G1Driver] Unknown exception in init_loco_client\n"; 
        return false;
    }
    return true;
}

bool G1Driver::init_low_level()
{
    static const std::string hg_state_topic = "rt/lowstate";

    bool ok_init = false;   
    auto backoff = std::chrono::milliseconds(500);  

    try 
    {
        lowstate_subscriber_.reset(
            new unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowState_>(hg_state_topic));

        // Init LowState subscriber with retries
        for (int i = 1; i <= MAX_ATTEMPTS; ++i) 
        {                
            try 
            {  
                lowstate_subscriber_->InitChannel(std::bind(&G1Driver::low_state_callback, this, 
                    std::placeholders::_1), 1);
                ok_init = true;
                break;
            } 
            catch (const std::exception& e) 
            {
                std::cerr << "[G1Driver] Init LowState channel failed, attempt "
                    << i << "/" << MAX_ATTEMPTS << ": " << e.what() << "\n";
            } 
            std::this_thread::sleep_for(backoff);  
            if (backoff < std::chrono::seconds(2)) {backoff += std::chrono::milliseconds(500);}            
        }
        if (!ok_init) return false; 
    }  
    catch (const std::exception& e) 
    {
        std::cerr << "[G1Driver] Exception in init_low_level: " << e.what() << "\n";
        return false;
    } 
    catch (...) 
    {
        std::cerr << "[G1Driver] Unknown exception in init_low_level\n";  
        return false;
    }
    return true;
}

int G1Driver::set_fsm_id(int fsm_id)
{
    return client_->SetFsmId(fsm_id);
}

int G1Driver::get_fsm_id(int& fsm_id)
{
    return client_->GetFsmId(fsm_id);
}

int G1Driver::get_fsm_mode(int& fsm_mode)
{
    return client_->GetFsmMode(fsm_mode); // 0 = standing, 1 = moving
}

int G1Driver::get_balance_mode(int& balance_mode)
{
    return client_->GetBalanceMode(balance_mode);
}

int G1Driver::start()
{
    return client_->Start();
}

int G1Driver::set_speed_mode(int speed_mode)
{
    return client_->SetSpeedMode(speed_mode);
}

int G1Driver::continuous_gait(bool flag)
{
    return client_->ContinuousGait(flag);
}

// vy is passed as-is for WALK (500). RUN (801) needed -vy; restore it if "run" maps back to RUN.
int G1Driver::move(float vx, float vy, float vyaw)
{
    return client_->Move(vx, vy, vyaw);
}

int G1Driver::move(float vx, float vy, float vyaw, bool continous_move)
{
    return client_->Move(vx, vy, vyaw, continous_move);
}

int G1Driver::stop_move()
{
    return client_->StopMove();
}





void G1Driver::low_state_callback(const void* message)
{
    // Decimate to 30 Hz (rt/lowstate publishes well above this rate) — mirrors
    // GO2Driver::low_state_callback. Applied before CRC validation so that both
    // the CRC check and the copy below only run on the messages we actually keep.
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_low_state_time_).count() < SUBSCRIBER_INTERVAL_MS) return;
    last_low_state_time_ = now;

    unitree_hg::msg::dds_::LowState_ low_state =
        *(const unitree_hg::msg::dds_::LowState_ *)message;

    // Validate CRC
    if (low_state.crc() != crc3_2_core((uint32_t *)&low_state,
        (sizeof(unitree_hg::msg::dds_::LowState_) >> 2) - 1)) return;

    MotorState ms_tmp;

    // Copy joint positions and velocities
    for (int i = 0; i < G1_NUM_MOTOR; ++i)
    {
        ms_tmp.q[i]  = low_state.motor_state()[i].q();
        ms_tmp.dq[i] = low_state.motor_state()[i].dq();
    }

    motor_state_buffer_.SetData(ms_tmp);

    // Copy IMU state
    G1LowState ls_tmp;
    for (int i = 0; i < 4; ++i)
    {
        ls_tmp.quaternion[i] = low_state.imu_state().quaternion()[i];
    }
    for (int i = 0; i < 3; ++i)
    {
        ls_tmp.gyroscope[i]     = low_state.imu_state().gyroscope()[i];
        ls_tmp.accelerometer[i] = low_state.imu_state().accelerometer()[i];
    }
    ls_tmp.imu_temperature = static_cast<float>(low_state.imu_state().temperature());

    low_state_buffer_.SetData(ls_tmp);

    // Update mode_machine_ if it changed
    if (mode_machine_ != low_state.mode_machine())
    {
        mode_machine_ = low_state.mode_machine();
    }
}

void G1Driver::bms_state_callback(const void* message)
{
    // Decimate to 20 Hz (rt/lf/bmsstate's own native rate — see BMS_SUBSCRIBER_INTERVAL_MS
    // in types.hpp). Same rationale as low_state_callback, different rate: this topic
    // already publishes slower than rt/lowstate, so this just caps it at what it is.
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_bms_state_time_).count() < BMS_SUBSCRIBER_INTERVAL_MS) return;
    last_bms_state_time_ = now;

    const auto& bms_state = *(const unitree_hg::msg::dds_::BmsState_*)message;

    G1BmsState bs_tmp;
    bs_tmp.voltage = static_cast<float>(bms_state.bmsvoltage()[0]) / 1000.0f;
    bs_tmp.current = static_cast<float>(bms_state.current()) / 1000.0f;
    bs_tmp.soc     = bms_state.soc();

    bms_state_buffer_.SetData(bs_tmp);
}

void G1Driver::odom_state_callback(const void* message)
{
    // Decimate to 30 Hz (rt/odommodestate publishes at ~489 Hz — see
    // SUBSCRIBER_INTERVAL_MS in types.hpp). Same rationale as low_state_callback.
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(
            now - last_odom_state_time_).count() < SUBSCRIBER_INTERVAL_MS) return;
    last_odom_state_time_ = now;

    const auto& odom_state = *(const unitree_go::msg::dds_::SportModeState_*)message;

    G1OdomState os_tmp;
    os_tmp.mode      = odom_state.mode();
    os_tmp.gait_type = odom_state.gait_type();
    for (int i = 0; i < 3; ++i)
    {
        os_tmp.position[i] = odom_state.position()[i];
        os_tmp.velocity[i] = odom_state.velocity()[i];
    }
    os_tmp.yaw_speed = odom_state.yaw_speed();

    odom_state_buffer_.SetData(os_tmp);
}

std::shared_ptr<const G1LowState> G1Driver::GetLowState() const
{
    return low_state_buffer_.GetData();
}

std::shared_ptr<const G1BmsState> G1Driver::GetBmsState() const
{
    return bms_state_buffer_.GetData();
}

std::shared_ptr<const MotorState> G1Driver::GetMotorState() const
{
    return motor_state_buffer_.GetData();
}

std::shared_ptr<const G1OdomState> G1Driver::GetOdomState() const
{
    return odom_state_buffer_.GetData();
}

uint8_t G1Driver::GetModeMachine() const
{
    return mode_machine_.load();
}




inline uint32_t G1Driver::crc3_2_core(uint32_t *ptr, uint32_t len) 
{
    uint32_t xbit = 0;
    uint32_t data = 0;
    uint32_t CRC32 = 0xFFFFFFFF;
    const uint32_t dwPolynomial = 0x04c11db7;

    for (uint32_t i = 0; i < len; i++) 
    {
        xbit = 1 << 31;
        data = ptr[i];
        for (uint32_t bits = 0; bits < 32; bits++) 
        {
            if (CRC32 & 0x80000000) 
            {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            } else 
            {
                CRC32 <<= 1;
            }
            if (data & xbit) CRC32 ^= dwPolynomial;
            xbit >>= 1;
        }
    }
    return CRC32;
}

