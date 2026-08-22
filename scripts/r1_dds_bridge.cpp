

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>

static const std::string HG_CMD_TOPIC   = "rt/lowcmd";
static const std::string HG_STATE_TOPIC = "rt/lowstate";
static const std::string BRIDGE_CMD_FILE = "/tmp/r1ghand_bridge_cmd.txt";

using namespace unitree::common;
using namespace unitree::robot;
using namespace unitree_hg::msg::dds_;


constexpr int R1_MOTOR_COUNT = 12;


constexpr std::array<int, R1_MOTOR_COUNT> JOINT_IDX_IN_IDL = {
    15, 16, 17, 18, 19,   
    22, 23, 24, 25, 26,   
    29, 30                
};


const std::unordered_map<std::string, int> URDF_TO_BRIDGE_IDX = {
    {"left_shoulder_pitch_joint",   0},
    {"left_shoulder_roll_joint",    1},
    {"left_shoulder_yaw_joint",     2},
    {"left_elbow_joint",            3},
    {"left_wrist_roll_joint",       4},
    {"right_shoulder_pitch_joint",  5},
    {"right_shoulder_roll_joint",   6},
    {"right_shoulder_yaw_joint",    7},
    {"right_elbow_joint",           8},
    {"right_wrist_roll_joint",      9},
    {"head_pitch_joint",           10},
    {"head_yaw_joint",             11},
};


constexpr std::array<float, R1_MOTOR_COUNT> KP_DEFAULT = {
    80, 80, 60, 60, 40,   
    80, 80, 60, 60, 40,   
    30, 10                 
};
constexpr std::array<float, R1_MOTOR_COUNT> KD_DEFAULT = {
    2.0, 2.0, 1.5, 1.5, 1.0,
    2.0, 2.0, 1.5, 1.5, 1.0,
    1.0, 0.5
};


inline uint32_t Crc32Core(uint32_t *ptr, uint32_t len) {
    uint32_t xbit = 0, data = 0, CRC32 = 0xFFFFFFFF;
    const uint32_t dwPolynomial = 0x04c11db7;
    for (uint32_t i = 0; i < len; i++) {
        xbit = 1u << 31;
        data = ptr[i];
        for (uint32_t bits = 0; bits < 32; bits++) {
            if (CRC32 & 0x80000000) { CRC32 <<= 1; CRC32 ^= dwPolynomial; }
            else CRC32 <<= 1;
            if (data & xbit) CRC32 ^= dwPolynomial;
            xbit >>= 1;
        }
    }
    return CRC32;
}


struct SharedState {
    std::mutex mtx;
    std::array<float, R1_MOTOR_COUNT> target_q{};   
    std::array<float, R1_MOTOR_COUNT> current_q{};  
    std::array<float, R1_MOTOR_COUNT> kp = KP_DEFAULT;
    std::array<float, R1_MOTOR_COUNT> kd = KD_DEFAULT;
    std::atomic<bool> active{false};
    std::atomic<bool> running{true};
    uint8_t mode_machine = 0;
    int counter = 0;
};


void LowStateHandler(const void *message, SharedState &state) {
    const auto *low_state = static_cast<const LowState_ *>(message);
    if (low_state->crc() !=
        Crc32Core((uint32_t *)low_state, (sizeof(LowState_) >> 2) - 1)) {
        std::cerr << "[bridge] CRC error on lowstate" << std::endl;
        return;
    }
    std::lock_guard<std::mutex> lock(state.mtx);
    for (int i = 0; i < R1_MOTOR_COUNT; ++i) {
        state.current_q[i] = low_state->motor_state()[JOINT_IDX_IN_IDL[i]].q();
    }
    state.mode_machine = low_state->mode_machine();


    if (++state.counter % 500 == 0) {
        state.counter = 0;
        std::cout << "[bridge] heartbeat | active=" << state.active.load()
                  << " | left_shoulder_pitch=" << state.current_q[0]
                  << " | right_elbow=" << state.current_q[8] << std::endl;
    }
}


bool ReadCmdFile(SharedState &state) {
    std::ifstream f(BRIDGE_CMD_FILE);
    if (!f.is_open()) return false;

    std::string line;
    int active_val = state.active.load() ? 1 : 0;  

    while (std::getline(f, line)) {

        auto pos = line.find('#');
        if (pos != std::string::npos) line.resize(pos);

        while (!line.empty() && (line.back() == ' ' || line.back() == '\r'))
            line.pop_back();
        if (line.empty()) continue;

        auto eq = line.find('=');
        if (eq == std::string::npos) continue;

        std::string key = line.substr(0, eq);
        std::string val = line.substr(eq + 1);

        while (!key.empty() && key.front() == ' ') key.erase(0, 1);
        while (!key.empty() && key.back()  == ' ') key.pop_back();

        if (key == "active") {
            active_val = std::stoi(val);
            continue;
        }

        auto it = URDF_TO_BRIDGE_IDX.find(key);
        if (it != URDF_TO_BRIDGE_IDX.end()) {
            float rad = std::stof(val);
            std::lock_guard<std::mutex> lock(state.mtx);

            rad = std::max(-3.14f, std::min(3.14f, rad));
            state.target_q[it->second] = rad;
        }
    }

    state.active.store(active_val != 0);
    return true;
}


void ControlLoop(SharedState &state,
                 ChannelPublisherPtr<LowCmd_> &publisher) {
    constexpr double dt = 0.002;          
    constexpr float  max_vel = 2.0f;      
    constexpr float  step_max = max_vel * dt;  

    while (state.running.load()) {
        ReadCmdFile(state);

        if (!state.active.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }

        LowCmd_ cmd;
        cmd.mode_pr() = 0;
        {
            std::lock_guard<std::mutex> lock(state.mtx);
            cmd.mode_machine() = state.mode_machine;

            for (int i = 0; i < R1_MOTOR_COUNT; ++i) {
                float curr  = state.current_q[i];
                float tgt   = state.target_q[i];
                float delta = tgt - curr;


                if (delta >  step_max) delta =  step_max;
                if (delta < -step_max) delta = -step_max;

                float q_des = curr + delta;
                int idl = JOINT_IDX_IN_IDL[i];

                cmd.motor_cmd().at(idl).mode() = 1;   
                cmd.motor_cmd().at(idl).q()    = q_des;
                cmd.motor_cmd().at(idl).dq()   = 0;
                cmd.motor_cmd().at(idl).tau()  = 0;
                cmd.motor_cmd().at(idl).kp()   = state.kp[i];
                cmd.motor_cmd().at(idl).kd()   = state.kd[i];
            }
        }

        cmd.crc() = Crc32Core((uint32_t *)&cmd, (sizeof(cmd) >> 2) - 1);
        publisher->Write(cmd);

        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }


    std::cout << "[bridge] sending release command..." << std::endl;
    LowCmd_ release;
    release.mode_pr() = 0;
    release.mode_machine() = 0;
    for (int i = 0; i < R1_MOTOR_COUNT; ++i) {
        int idl = JOINT_IDX_IN_IDL[i];
        release.motor_cmd().at(idl).mode() = 1;
        release.motor_cmd().at(idl).q()    = 0;
        release.motor_cmd().at(idl).dq()   = 0;
        release.motor_cmd().at(idl).tau()  = 0;
        release.motor_cmd().at(idl).kp()   = 0;   
        release.motor_cmd().at(idl).kd()   = 0;
    }
    release.crc() = Crc32Core((uint32_t *)&release, (sizeof(release) >> 2) - 1);
    publisher->Write(release);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::cout << "[bridge] shutdown complete." << std::endl;
}

int main(int argc, char const *argv[]) {
    if (argc < 2) {
        std::cerr << "Usage: " << argv[0] << " <network_interface>" << std::endl;
        return 1;
    }
    std::string iface = argv[1];
    std::cout << "[bridge] Starting R1 DDS Bridge on " << iface << std::endl;


    ChannelFactory::Instance()->Init(0, iface);

    SharedState state;


    std::cout << "[bridge] Releasing motion control service..." << std::endl;
    auto msc = std::make_shared<unitree::robot::b2::MotionSwitcherClient>();
    msc->SetTimeout(5.0f);
    msc->Init();
    std::string form, name;
    while (msc->CheckMode(form, name), !name.empty()) {
        std::cout << "[bridge] Current mode: " << form << "/" << name
                  << ", releasing..." << std::endl;
        if (msc->ReleaseMode()) {
            std::cout << "[bridge] Release failed, retrying..." << std::endl;
        }
        sleep(3);
    }
    std::cout << "[bridge] Motion control released." << std::endl;


    {
        std::ofstream init_f(BRIDGE_CMD_FILE);
        init_f << "active=0\n";
        init_f.close();
    }


    auto publisher = std::make_shared<ChannelPublisher<LowCmd_>>(HG_CMD_TOPIC);
    publisher->InitChannel();


    auto subscriber = std::make_shared<ChannelSubscriber<LowState_>>(HG_STATE_TOPIC);
    subscriber->InitChannel(
        [&state](const void *msg) { LowStateHandler(msg, state); }, 1);


    std::cout << "[bridge] Waiting for robot state..." << std::endl;
    {
        int wait = 0;
        while (state.mode_machine == 0 && wait < 50) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            ++wait;
        }
        if (state.mode_machine == 0) {
            std::cout << "[bridge] Warning: did not receive robot state within 5s, "
                         "continuing anyway..." << std::endl;
        } else {
            std::cout << "[bridge] Robot connected. R1 type: "
                      << (int)state.mode_machine << std::endl;

            std::lock_guard<std::mutex> lock(state.mtx);
            state.target_q = state.current_q;
        }
    }


    ControlLoop(state, publisher);

    return 0;
}

