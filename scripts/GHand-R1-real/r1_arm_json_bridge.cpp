
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <string>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>

#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>

using namespace unitree::common;
using namespace unitree::robot;
using namespace unitree_hg::msg::dds_;

static const std::string HG_CMD_TOPIC  = "rt/lowcmd";
static const std::string HG_STATE_TOPIC = "rt/lowstate";
static const std::string SHM_NAME       = "/r1ghand_bridge_shm";
static const std::string SHM_STATE_NAME = "/r1ghand_bridge_state";
static const std::string SHM_LIMP_NAME  = "/r1ghand_bridge_limp";
static const std::string SHM_DIAG_NAME  = "/r1ghand_bridge_diag";
static const std::string SHM_HEADOFF_NAME = "/r1ghand_bridge_headoff";


struct ShmData {
    volatile int32_t active;
    volatile int32_t write_counter;
    volatile float   targets[13];
};

// 状态 SHM 布局(向后兼容):
//   q[13] 仍在前 52 字节 —— hand_eye_calib/common.py 的 read_arm_state() 只读这段,
//   改动不影响旧读者;其后依次追加 dq[13]、tau[13]。
//   t_ns 为 u64(需 8 字节对齐,3×52=156 后补 4B 到 160),seq 最后写 = 快照提交标记。
//   总大小 176B,对应 python struct "<13f13f13f4x2Q"。见下方 static_assert。


// 诊断共享内存布局（Python error_analyzer.py 用同一格式串 '<IB3x' + 35 x '<IB3x2hf'）：
// 头部 8B（seq u32 每次写自增 / mode_machine u8 / pad3），
// 电机槽 x35（motorstate u32 故障位图 / mode u8 / pad3 / temperature i16x2 / vol f32）。
// 槽序号 = DDS motor_state() 下标；R1 真实电机 27 个，槽 14/20/21/27/28/31-34 未使用。
struct DiagSlot {
    volatile uint32_t motorstate;
    volatile uint8_t  mode;
    volatile uint8_t  pad[3];
    volatile int16_t  temperature[2];
    volatile float    vol;
};
struct DiagShm {
    volatile uint32_t seq;
    volatile uint8_t  mode_machine;
    volatile uint8_t  pad[3];
    DiagSlot          slots[35];
};
static_assert(sizeof(DiagSlot) == 16, "DiagSlot must be 16 bytes");
static_assert(sizeof(DiagShm)  == 568, "DiagShm must be 568 bytes");


constexpr int NUM_MOTORS = 13;
constexpr int HEAD0_IDX  = 10;   // 头部两关节的起始下标(10=pitch, 11=yaw)

// 状态 SHM 结构:见上方布局注释(q 前缀 52B 与旧版一致)。
struct R1StateShm {
    float q[NUM_MOTORS];
    float dq[NUM_MOTORS];
    float tau[NUM_MOTORS];
    uint32_t _pad;
    volatile uint64_t t_ns;   // steady_clock 单调纳秒
    volatile uint64_t seq;    // 帧序号,最后写 = 提交标记
};
static_assert(sizeof(R1StateShm) == 13 * 4 * 3 + 4 + 16,
              "R1StateShm 布局改变会影响 python 读者,需同步改 struct 格式");

constexpr std::array<int, NUM_MOTORS> DDS_IDX = {
    15, 16, 17, 18, 19,   
    22, 23, 24, 25, 26,   
    29, 30,               
    13                    
};


constexpr std::array<float, NUM_MOTORS> LIMIT_LO = {
    -3.1416f, -0.2269f, -1.9199f, -0.9757f, -1.9199f,  
    -3.1416f, -2.4784f, -1.9199f, -0.9757f, -1.9199f,  
    -0.6283f, -1.8326f, -2.618f
};
constexpr std::array<float, NUM_MOTORS> LIMIT_HI = {
    2.0944f, 2.4784f, 1.9199f, 2.1850f, 1.9199f,        
    2.0944f, 0.2269f, 1.9199f, 2.1850f, 1.9199f,        
    0.6283f, 1.8326f, 2.618f
};

constexpr std::array<float, NUM_MOTORS> KP = {
    100, 100, 100, 100, 50, 100, 100, 100, 100, 50, 50, 10, 300
};
constexpr std::array<float, NUM_MOTORS> KD = {
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 0.1f, 5
};

inline uint32_t Crc32Core(uint32_t *ptr, uint32_t len) {
    uint32_t xbit = 0, data = 0, CRC32 = 0xFFFFFFFF;
    const uint32_t dwPolynomial = 0x04c11db7;
    for (uint32_t i = 0; i < len; i++) {
        xbit = 1u << 31; data = ptr[i];
        for (uint32_t bits = 0; bits < 32; bits++) {
            if (CRC32 & 0x80000000) { CRC32 <<= 1; CRC32 ^= dwPolynomial; }
            else CRC32 <<= 1;
            if (data & xbit) CRC32 ^= dwPolynomial;
            xbit >>= 1;
        }
    }
    return CRC32;
}


struct {
    std::array<float, NUM_MOTORS> current_q{};
    std::array<float, NUM_MOTORS> current_dq{};
    std::array<float, NUM_MOTORS> current_tau{};
    std::array<float, NUM_MOTORS> target_q{};
    std::array<float, NUM_MOTORS> q_ref{};
    std::array<int32_t, NUM_MOTORS> last_limp_flags{};
    std::array<float, 2> head_off{};   // 头部零点偏移(rad), 仅本会话内有效
    bool state_ready = false;
    bool first_ready_latched = false;
    uint8_t mode_machine = 0;
    int counter = 0;
    int last_shm_counter = 0;
    int last_active = 0;
} g_state;

ChannelPublisherPtr<LowCmd_> g_pub;
volatile R1StateShm *g_shm_state = nullptr;       // 176B 状态 shm(q|dq|tau|t_ns|seq),recorder 用
volatile int32_t *g_shm_limp = nullptr;           // per-motor limp flags (NUM_MOTORS x int32)
volatile float *g_shm_headoff = nullptr;          // 2xf32: pitch_off, yaw_off (GUI「记头部零点」写)
volatile DiagShm *g_shm_diag = nullptr;           // 35-slot diagnostic shm (error analysis)
std::array<DiagSlot, 35> g_diag{};                // DDS 回调采集、控制线程写出的中间缓冲
uint32_t g_diag_seq = 0;


void OnLowState(const void *msg_ptr) {
    auto *ls = static_cast<const LowState_ *>(msg_ptr);
    if (ls->crc() != Crc32Core((uint32_t *)ls, (sizeof(LowState_) >> 2) - 1)) return;
    for (int i = 0; i < NUM_MOTORS; ++i) {
        const auto &m = ls->motor_state()[DDS_IDX[i]];
        g_state.current_q[i]   = m.q();
        g_state.current_dq[i]  = m.dq();
        g_state.current_tau[i] = m.tau_est();   // 力矩估计(hg MotorState_ 无 tau(),该名在新版 SDK 已改名)
    }
    g_state.state_ready = true;
    g_state.mode_machine = ls->mode_machine();

    // 全 35 槽诊断采集（只拷贝不写 shm；写入集中在 2kHz 控制线程，与既有约定一致）
    for (int i = 0; i < 35; ++i) {
        const auto &m = ls->motor_state()[i];
        g_diag[i].motorstate     = m.motorstate();
        g_diag[i].mode           = m.mode();
        g_diag[i].temperature[0] = m.temperature()[0];
        g_diag[i].temperature[1] = m.temperature()[1];
        g_diag[i].vol            = m.vol();
    }


    static int st_cnt = 0;
    if (++st_cnt % 500 == 0) {
        for (int i = 0; i < NUM_MOTORS; ++i) {
            const auto &m = ls->motor_state()[DDS_IDX[i]];
            if (m.motorstate() || m.mode() == 0)
                std::cout << "[bridge] WARN motor[" << i << "](dds " << DDS_IDX[i]
                          << ") mode=" << (int)m.mode()
                          << " motorstate=" << (int)m.motorstate() << std::endl;
        }
    }
}


void ControlAndWrite() {
    constexpr float step_max = 0.004f;

    if (!g_state.state_ready) return;

    // 头部零点偏移(rad): GUI「记头部零点」写入。上电时编码器零点可能漂移,
    // 偏移只在本次桥运行内有效(启动时清零)。内部一律用电机域(raw)计算,
    // 只在两处边界换算: 读 cmd 目标 q_des(物理) → +off 转电机域;
    // 写 state q(raw) → −off 对外报物理角。
    float head_off[2] = {0.0f, 0.0f};
    if (g_shm_headoff) { head_off[0] = g_shm_headoff[0]; head_off[1] = g_shm_headoff[1]; }
    if (head_off[0] != g_state.head_off[0] || head_off[1] != g_state.head_off[1]) {
        std::cout << "[bridge] head zero offset -> pitch=" << head_off[0]
                  << " yaw=" << head_off[1] << std::endl;
        g_state.head_off = {head_off[0], head_off[1]};
    }


    static ShmData *shm = []() -> ShmData* {
        int fd = shm_open(SHM_NAME.c_str(), O_RDWR, 0666);
        if (fd < 0) { std::cerr << "[bridge] shm_open failed" << std::endl; return nullptr; }
        void *p = mmap(NULL, sizeof(ShmData), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        close(fd);
        return static_cast<ShmData*>(p);
    }();


    if (shm && shm->write_counter != g_state.last_shm_counter) {
        g_state.last_shm_counter = shm->write_counter;
        for (int i = 0; i < NUM_MOTORS; ++i) {
            float val = shm->targets[i];
            if (i >= HEAD0_IDX) val += head_off[i - HEAD0_IDX];   // 物理目标 → 电机域
            // 限位在电机域不变: LIMIT_LO/HI 是机械止挡处的编码器读数, 与零点无关
            g_state.target_q[i] = std::clamp(val, LIMIT_LO[i], LIMIT_HI[i]);
        }
        static int dbg = 0;
        if (++dbg % 25 == 0)
            std::cout << "[bridge] got SHM targets: counter=" << shm->write_counter
                      << " q[0]=" << shm->targets[0]
                      << " q[9]=" << shm->targets[9] << std::endl;
    }

    // 首帧状态就绪时把目标/参考锁到当前位姿：否则启动瞬间 target_q/q_ref
    // 都是 0，全部关节会被命令到位置 0（kp=100）——机器人猛冲向零位。
    // 放在 shm 目标读取之后：首拍丢弃任何旧 shm 内容（上一会话残留或
    // 桥死期间 GUI 周期重发的旧目标），之后正常拾取新写入的目标。
    if (!g_state.first_ready_latched) {
        g_state.target_q = g_state.current_q;
        g_state.q_ref    = g_state.current_q;
        g_state.first_ready_latched = true;
        std::cout << "[bridge] first state ready — latched current posture" << std::endl;
    }


    if (g_shm_state) {
        auto t = std::chrono::steady_clock::now().time_since_epoch().count();
        for (int i = 0; i < NUM_MOTORS; ++i) {
            float q_out = g_state.current_q[i];
            if (i >= HEAD0_IDX) q_out -= head_off[i - HEAD0_IDX];   // raw → 物理角
            g_shm_state->q[i]   = q_out;
            g_shm_state->dq[i]  = g_state.current_dq[i];
            g_shm_state->tau[i] = g_state.current_tau[i];
        }
        g_shm_state->t_ns = (uint64_t)t;
        g_shm_state->seq++;   // seq 最后写:读者以它作为快照提交标记
    }

    if (g_shm_diag) {
        // 先写数据后写 seq：seq 变化即表示本拍数据完整（读者以 seq 判断新鲜度）
        for (int i = 0; i < 35; ++i) {
            g_shm_diag->slots[i].motorstate     = g_diag[i].motorstate;
            g_shm_diag->slots[i].mode           = g_diag[i].mode;
            g_shm_diag->slots[i].temperature[0] = g_diag[i].temperature[0];
            g_shm_diag->slots[i].temperature[1] = g_diag[i].temperature[1];
            g_shm_diag->slots[i].vol            = g_diag[i].vol;
        }
        g_shm_diag->mode_machine = g_state.mode_machine;
        g_shm_diag->seq = ++g_diag_seq;   // seq 最后写:读者以它作为本拍提交标记
    }


    int active = shm ? (int)shm->active : 0;
    if (active != g_state.last_active) {
        // 进入 limp(2) 或退出同步(0) 时都立即把目标重新锁到当前位置：
        // 关同步 = 冻结在当前位姿，而不是继续追着旧目标跑（防甩动）。
        if (active == 2 || g_state.last_active == 2 || active == 0) {


            g_state.target_q = g_state.current_q;
            g_state.q_ref    = g_state.current_q;
            std::cout << "[bridge] mode " << g_state.last_active
                      << " -> " << active << " (re-latched q_ref)" << std::endl;
        }
        g_state.last_active = active;
    }
    bool limp = (active == 2);


    LowCmd_ cmd;
    cmd.mode_pr() = 0;
    cmd.mode_machine() = g_state.mode_machine;

    for (int i = 0; i < NUM_MOTORS; ++i) {
        // Per-motor limp: arms can be hand-dragged (kp=kd=0) while other joints
        // keep servo. Flags live in a side shm so the cmd-shm layout and all
        // existing clients stay compatible. On flag change, re-latch to current
        // position so the joint holds exactly where it is when re-locked.
        int32_t limp_flag = (g_shm_limp != nullptr) ? g_shm_limp[i] : 0;
        if (limp_flag != g_state.last_limp_flags[i]) {
            g_state.last_limp_flags[i] = limp_flag;
            g_state.target_q[i] = g_state.current_q[i];
            g_state.q_ref[i]    = g_state.current_q[i];
        }
        float tgt   = g_state.target_q[i];
        float ref   = g_state.q_ref[i];
        float delta = std::clamp(tgt - ref, -step_max, step_max);
        float q_des = std::clamp(ref + delta, LIMIT_LO[i], LIMIT_HI[i]);
        g_state.q_ref[i] = q_des;

        int idl = DDS_IDX[i];
        cmd.motor_cmd().at(idl).mode() = 1;
        if (limp || limp_flag != 0) {


            cmd.motor_cmd().at(idl).q()   = g_state.current_q[i];
            cmd.motor_cmd().at(idl).kp()  = 0.0f;
            cmd.motor_cmd().at(idl).kd()  = 0.0f;
        } else {
            cmd.motor_cmd().at(idl).q()   = q_des;
            cmd.motor_cmd().at(idl).kp()  = KP[i];
            cmd.motor_cmd().at(idl).kd()  = KD[i];
        }
        cmd.motor_cmd().at(idl).dq()  = 0;
        cmd.motor_cmd().at(idl).tau() = 0;
    }
    cmd.crc() = Crc32Core((uint32_t *)&cmd, (sizeof(cmd) >> 2) - 1);
    g_pub->Write(cmd);


    static int dbg_ct = 0;
    if (++dbg_ct % 100 == 0) {
        std::cout << "[bridge] CMD q[0]=" << cmd.motor_cmd().at(DDS_IDX[0]).q()
                  << " | q[4]=" << cmd.motor_cmd().at(DDS_IDX[4]).q()
                  << " | q[9]=" << cmd.motor_cmd().at(DDS_IDX[9]).q()
                  << " | mode_machine=" << (int)cmd.mode_machine()
                  << " mode_pr=" << (int)cmd.mode_pr() << std::endl;
    }

    if (++g_state.counter % 500 == 0) {
        std::cout << "[bridge] q[0]=" << g_state.current_q[0]
                  << " q[4]=" << g_state.current_q[4]
                  << " q[8]=" << g_state.current_q[8] << std::endl;
    }
}

int main(int argc, char const *argv[]) {
    if (argc < 2) { std::cerr << "Usage: " << argv[0] << " <iface>" << std::endl; return 1; }
    std::string iface = argv[1];
    std::cout << "[bridge] Starting on " << iface << std::endl;

    // 单实例锁：两个桥同时以 2kHz 抢发 rt/lowcmd 会让机器人抖动/甩动。
    // 锁随进程退出自动释放；重复启动会在这里直接报错退出。
    int lock_fd = open("/tmp/r1_arm_json_bridge.lock", O_CREAT | O_RDWR, 0666);
    if (lock_fd < 0 || flock(lock_fd, LOCK_EX | LOCK_NB) != 0) {
        std::cerr << "[bridge] ERROR: another r1_arm_json_bridge is already running. "
                     "Kill it first: pgrep -f r1_arm_json_bridge | xargs kill" << std::endl;
        return 1;
    }

    ChannelFactory::Instance()->Init(0, iface);


    std::cout << "[bridge] Releasing motion control..." << std::endl;
    auto msc = std::make_shared<unitree::robot::b2::MotionSwitcherClient>();
    msc->SetTimeout(5.0f); msc->Init();
    std::string form, name;
    while (msc->CheckMode(form, name), !name.empty()) {
        std::cout << "[bridge]   mode=" << form << "/" << name << std::endl;
        msc->ReleaseMode(); sleep(3);
    }
    std::cout << "[bridge] Motion control released." << std::endl;


    int shm_fd = shm_open(SHM_NAME.c_str(), O_RDWR | O_CREAT, 0666);
    if (shm_fd < 0) { std::cerr << "[bridge] shm_open failed" << std::endl; return 1; }
    ftruncate(shm_fd, sizeof(ShmData));
    auto *shm = static_cast<ShmData*>(mmap(NULL, sizeof(ShmData),
        PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0));
    close(shm_fd);
    if (shm == MAP_FAILED) { std::cerr << "[bridge] mmap failed" << std::endl; return 1; }
    memset((void*)shm, 0, sizeof(ShmData));


    int state_fd = shm_open(SHM_STATE_NAME.c_str(), O_RDWR | O_CREAT, 0666);
    if (state_fd >= 0) {
        ftruncate(state_fd, sizeof(R1StateShm));
        g_shm_state = static_cast<volatile R1StateShm*>(mmap(NULL, sizeof(R1StateShm),
            PROT_READ | PROT_WRITE, MAP_SHARED, state_fd, 0));
        close(state_fd);
        if (g_shm_state == MAP_FAILED) g_shm_state = nullptr;
        else memset((void*)g_shm_state, 0, sizeof(R1StateShm));
    } else {
        std::cerr << "[bridge] shm_open state failed (sync feedback disabled)" << std::endl;
    }


    int limp_fd = shm_open(SHM_LIMP_NAME.c_str(), O_RDWR | O_CREAT, 0666);
    if (limp_fd >= 0) {
        ftruncate(limp_fd, NUM_MOTORS * sizeof(int32_t));
        g_shm_limp = static_cast<int32_t*>(mmap(NULL, NUM_MOTORS * sizeof(int32_t),
            PROT_READ | PROT_WRITE, MAP_SHARED, limp_fd, 0));
        close(limp_fd);
        if (g_shm_limp == MAP_FAILED) g_shm_limp = nullptr;
        else memset((void*)g_shm_limp, 0, NUM_MOTORS * sizeof(int32_t));  // clear stale flags
    } else {
        std::cerr << "[bridge] shm_open limp failed (per-motor limp disabled)" << std::endl;
    }


    // 头部零点偏移 shm：GUI「记头部零点」写入。启动时必须清零——
    // 上电零点每次可能不同，上一会话的偏移会把正确的读数改错。
    int headoff_fd = shm_open(SHM_HEADOFF_NAME.c_str(), O_RDWR | O_CREAT, 0666);
    if (headoff_fd >= 0) {
        ftruncate(headoff_fd, 2 * sizeof(float));
        g_shm_headoff = static_cast<float*>(mmap(NULL, 2 * sizeof(float),
            PROT_READ | PROT_WRITE, MAP_SHARED, headoff_fd, 0));
        close(headoff_fd);
        if (g_shm_headoff == MAP_FAILED) g_shm_headoff = nullptr;
        else memset((void*)g_shm_headoff, 0, 2 * sizeof(float));
    } else {
        std::cerr << "[bridge] shm_open headoff failed (head zero calib disabled)" << std::endl;
    }


    // 诊断 shm 是附加功能：打开失败只告警不退出
    int diag_fd = shm_open(SHM_DIAG_NAME.c_str(), O_RDWR | O_CREAT, 0666);
    if (diag_fd >= 0) {
        ftruncate(diag_fd, sizeof(DiagShm));
        g_shm_diag = static_cast<DiagShm*>(mmap(NULL, sizeof(DiagShm),
            PROT_READ | PROT_WRITE, MAP_SHARED, diag_fd, 0));
        close(diag_fd);
        if (g_shm_diag == MAP_FAILED) g_shm_diag = nullptr;
        else memset((void*)g_shm_diag, 0, sizeof(DiagShm));
    } else {
        std::cerr << "[bridge] shm_open diag failed (error analysis disabled)" << std::endl;
    }


    g_pub = std::make_shared<ChannelPublisher<LowCmd_>>(HG_CMD_TOPIC);
    g_pub->InitChannel();
    auto sub = std::make_shared<ChannelSubscriber<LowState_>>(HG_STATE_TOPIC);
    sub->InitChannel(OnLowState, 1);


    std::cout << "[bridge] Waiting for robot state..." << std::endl;
    for (int w = 0; w < 50 && !g_state.state_ready; ++w)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (!g_state.state_ready) { std::cerr << "[bridge] ERROR: no state." << std::endl; return 1; }
    std::cout << "[bridge] Connected. R1 type=" << (int)g_state.mode_machine << std::endl;


    g_state.target_q = g_state.current_q;
    g_state.q_ref    = g_state.current_q;


    auto ctrl = CreateRecurrentThreadEx("bridge_ctrl", UT_CPU_ID_NONE, 2000, ControlAndWrite);
    std::cout << "[bridge] Ready (shared memory mode)." << std::endl;

    while (true) std::this_thread::sleep_for(std::chrono::seconds(1));
    return 0;
}

