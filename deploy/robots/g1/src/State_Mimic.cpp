#include "State_Mimic.h"
#include "RtPriority.h"
#include "LoopDiag.h"
#include "unitree_articulation.h"
#include "MaskedLocoController.h"   // deploy-clean foot_z gen + base_vel spline + arm-blend
#include "ModeRuntime.h"            // «지금 어느 모드인가» + 요청의 허용/거부 (ModeTable 의 성질)
#include "DeployFeatures.h"         // 슬롯이 요구하는 C++ 기능 ↔ 이 바이너리가 아는 기능
#include "HeightEstimator.h"
#include "Mode5Driver.h"
#include "Mode5PresetsCup.h"
#include "Mode5PresetsCupQ.h"
#include "MotionPreview.h"
#include "SafetyPolicy.h"           // 넘어짐·qd_warn 을 표의 안전 등급 + 명령·자세로 가른다
#include "CmdSlew.h"
#include "CmdLine.h"
#include "GuiPoll.h"               // GuiCtrl 구조체 + 프레임 판정(0x6704 v2 · 0x6705 중계)
#include "MaskedStatus.h"          // 상태 칸 /dev/shm/g1_masked_status (g1_ctrl → 중계, 정책 틱마다)
#include "LimbLut.h"                // mode6 사지 높이 명령 (학습 limb_lut 1:1, gen_limb_lut_header.py)                // base_vel 명령 필터 = 선형 slew 1.5 (유일한 필터)
#include "isaaclab/envs/mdp/observations/observations.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#if G1_HAVE_ARCADE
#include "ArcadeLink.h"            // 아케이드 경로(G1_ARCADE=1): 의도 칸 → core → q_des · 아케이드 상태 칸 (판정 = ArcadeGate.h)
#include "arcade/joint_target_clip.h"  // 코어의 관절 목표 자르기 전역 스위치 — config.yaml safety.joint_target_clip 을 그대로 넘긴다
#include "ArcadeLogMailbox.h"      // 정책 스레드 → 로그 스레드 한 칸 우편함(1 Hz 로그는 정책 스레드 밖)
#include "ArcadeWatchdog.h"        // 밀린 틱 몰아치기 금지 · 정책 멈춤/추론 실패 감시(FSM 1 kHz 검사 → Passive)
#endif
#include <atomic>
#include <cstdlib>     // getenv (G1_POLICY_SLOT)
#include <cstring>
#include <thread>
#include <algorithm>   // std::clamp
#include <array>
#include <optional>    // g_commanded_upright → SafetyPolicy.h commanded_upright
#include <string>

extern std::string g_network_iface;   // main.cpp — 진단 부하 · 아케이드 시험 주입 인터록 전용 (조작 경로 아님)
#include <string>
#include <cstdint>     // GUI shared-memory struct
#include <cstdio>      // printf (base_vel command readout)
#include <cmath>       // std::isfinite (GUI 프레임의 비유한 값 거름)
#include <cstdlib>     // std::getenv (G1_FOOTZ_SRC 진단 스위치)
#include <mutex>
#include <unordered_map>
#include <utility>

namespace g1 {
const char* build_commit();   // src/BuildInfo.cpp (빌드마다 cmake/build_info.cmake 가 쓴 커밋)
int build_dirty();
}  // namespace g1

namespace {
// ── G1_OBS_CSV 기록 감싸개 (P1 대조 계측, 기본 꺼짐) ─────────────────────────────────────────────────────
// env->alg(OrtRunner)를 감싸 «ONNX 에 실제로 넣은 obs» 와 «ONNX 원출력» 을 ObsDump 의 이 틱 칸에 복사한다 — 재계산이
// 아니라 env->step() 이 alg->act() 에 넘긴 그 버퍼다. 덤프가 켜진 체류의 enter() 에서만 끼운다(obs_dump_enter_) —
// 꺼져 있으면 env->alg 는 OrtRunner 그대로라 비용 0. 정책 스레드에서 할당 없음: obs 는 미리 잡은 칸에 memcpy,
// 원출력은 크기가 같은 action 버퍼에 복사(추론 자체의 할당은 원래대로 OrtRunner 안).
class ObsDumpAlg : public isaaclab::Algorithms
{
public:
    ObsDumpAlg(std::unique_ptr<isaaclab::Algorithms> inner, std::vector<std::pair<std::string, int>> groups)
    : inner_(std::move(inner)), groups_(std::move(groups))
    {
        action = inner_->action;
    }

    std::vector<float> act(std::unordered_map<std::string, std::vector<float>> obs) override
    {
        g1::ObsDump& d = g1::ObsDump::shared();
        float* dst = d.stage_obs();
        size_t off = 0;
        for (const auto& g : groups_) {
            const auto it = obs.find(g.first);
            if (it != obs.end() && it->second.size() == size_t(g.second))
                std::memcpy(dst + off, it->second.data(), sizeof(float) * size_t(g.second));
            off += size_t(g.second);
        }
        std::vector<float> a = inner_->act(std::move(obs));
        float* raw = d.stage().raw;
        for (size_t i = 0; i < a.size() && i < size_t(g1::ObsDumpRow::NJ); ++i) raw[i] = a[i];
        {
            std::lock_guard<std::mutex> lk(act_mtx_);
            if (action.size() == a.size()) std::copy(a.begin(), a.end(), action.begin());
        }
        return a;
    }

    void verify_inputs(const std::unordered_map<std::string, std::vector<float>>& obs,
                       const std::vector<isaaclab::ObsTermSpec>& terms = {}) const override
    {
        inner_->verify_inputs(obs, terms);
    }

private:
    std::unique_ptr<isaaclab::Algorithms> inner_;
    std::vector<std::pair<std::string, int>> groups_;
};
}  // namespace

static Eigen::Quaternionf init_quat;
std::shared_ptr<State_Mimic::MotionLoader_> State_Mimic::motion = nullptr;
std::shared_ptr<State_Mimic::MotionLoader_> State_Mimic::motion_stand = nullptr;
std::shared_ptr<State_Mimic::MotionLoader_> State_Mimic::motion_light = nullptr;
std::shared_ptr<State_Mimic::MotionLoader_> State_Mimic::motion_demo6 = nullptr;

// ===== 모드 =====
// 모드의 성질은 ModeTable.h(생성: mode_spec.py + config/modes.yaml)가 갖는다. 이 파일은 번호를 비교하지 않고
// g_mode.row() 의 성질을 묻는다 — 모드를 더하는 절차는 rules/ADDING_A_MODE.md.
static g1::ModeRuntime g_mode;
// ── 계약 v2 의 «이 틱의 값». 정책 루프가 env->step() 직전에 한 번 채우고, 관측 항은 읽기만 한다
//    (관측 항은 항마다 따로 불리므로 거기서 계산하면 미리보기 736칸을 세 번 만든다).
static float g_z_fk = 1e9f;                                  // 골반 높이 추정 (HeightEstimator.h)
static g1::TiltFilter g_tilt;                                // 걸러진 기울기 [deg]
static g1::safety::RecentHigh g_recent_high;                 // 최근 1 s 안에 «섰음»(명령 직립 ∧ z ≥ 0.65 ∧ 원시·걸러진 기울기 < 57.3°) (넘어짐 관문 — mode5 행. 클립 행은 안 묻는다)
static g1::Mode5Driver g_m5;                                 // mode5 자세 버튼 상태
static g1::Mode5Driver::Cmd g_m5_cmd{};                      // mode5_cmd_live 가 아니면 전부 0
// 사지 높이 명령 4칸(관측 ref_limb_height) — 정책 루프가 틱마다 채우고 관측 항이 읽는다. 기는 모드가 아니면 0.
static std::array<float, 4> g_limb_z{};
static g1::limb_lut::Clock g_limb_clock;           // mode6 에 들어올 때마다 위상 0 에서 (학습은 에피소드마다 무작위 위상)
static bool g_limb_prev = false;                   // 지난 틱이 기는 모드였나 (들어온 에지 = 시계 reset)
static std::vector<float> g_motion_block(g1::preview::DIM, 0.f);   // motion_preview 가 아니면 전부 0
// 컵 걷기 명령 줄(CmdLine.h). 생성자가 State_Mimic::cmd_line_cfg_ 에 담고 enter() 가 건다(인스턴스가 둘).
// g_cmd_raw = 다듬은 명령(지연 «전») — 관측 항 cmd_preview 가 읽는다. 정책 스레드가 틱마다 쓴다.
// 블록이 없는 슬롯은 꺼져 있다(g_cmd_line_cfg.on() == false) = 종전 slew 경로, g_cmd_raw 는 0 인 채 아무도 안 읽는다.
static g1::cmd_line::Config g_cmd_line_cfg;
static std::array<float, 3> g_cmd_raw{};
// 지금 들어간 슬롯이 미리보기 관측 항(motion_preview_on/_k1/motion_preview)을 «선언» 했나.
// 생성자가 State_Mimic::obs_has_preview_ 에 담고 enter() 가 건다(slot_modes_ 와 같은 이유 — 인스턴스가 둘).
// 🔴 false(계약 v1 슬롯)면 미리보기를 계산하지 않고 클립 속도 배열도 요구하지 않는다: v1 슬롯도
//    mode4 를 알지만 그 ONNX 는 미리보기 입력이 없다 — 계산하면 없는 배열을 읽고, 요구하면 기동이 막힌다.
static bool g_obs_has_preview = false;
// 모드 이탈 조건이 보는 로봇 상태 (ModeRuntime::request). B1 에선 기본값(«직립으로 친다») 이었다.
static g1::ExitContext g_exit_ctx() { return g1::ExitContext{g_z_fk, g_tilt.value(), g_m5.standing_hold()}; }
// «직립» 은 한 가지 뜻이다 — 이탈 조건(ModeRuntime.h)과 안전 규칙(SafetyPolicy.h)이 같은 문턱을 쓴다.
static_assert(g1::safety::UPRIGHT_MIN_Z == g1::EXIT_MIN_Z, "SafetyPolicy.h UPRIGHT_MIN_Z != ModeRuntime.h EXIT_MIN_Z");
static_assert(g1::safety::QD_FALLBACK_MAX_TILT == g1::EXIT_MAX_TILT_DEG,
              "SafetyPolicy.h QD_FALLBACK_MAX_TILT != ModeRuntime.h EXIT_MAX_TILT_DEG");
// mode5 자세 키 안내 = 표(Mode5Presets.h ← config/mode5_keys.yaml)의 키, 표 순서. 손으로 쓰지 않는다.
// 정적 버퍼(힙 없음)를 처음 부를 때 한 번 채운다 — 부르는 곳은 정책 스레드 하나(전환 에지).
static const char* g_m5_key_hint() {
    static char buf[2 * m5::N_PRESETS + 1] = {};
    if (!buf[0]) {
        int n = 0;
        for (const m5::Preset& p : m5::PRESETS)
            if (p.key != '\0') { if (n) buf[n++] = ' '; buf[n++] = p.key; }
    }
    return buf;
}
static constexpr int G1_N_LOWER = 12;
// 안전 폴백이 돌아갈 모드 = 표의 첫 행(명령만으로 서서 걷는 모드, 하드웨어에서 완전 관측 가능).
// ModeTable 의 «범위 밖 요청 -> 첫 행» 과 같은 약속이다 — 번호를 여기 한 곳에서만 이름으로 받는다.
static constexpr int G1_FALLBACK_MODE = mode_table::ROWS[0].id;

// 클립 슬롯 — ref_source=clip 인 모드가 읽는 클립들. 0 = 주 클립(motion_file), 그 뒤 = 설정에 있으면.
// rewind_on_enter: 그 모드에 «들어올 때마다» 처음부터 다시 튼다(옛 demo6 거동). 아니면 episode 시계 그대로(나갔다 오면 이어서).
struct ClipSlot {
    std::shared_ptr<State_Mimic::MotionLoader_> loader;
    const char* name;
    bool rewind_on_enter;
    float t0;                       // rewind_on_enter 클립의 시계 원점 [s]
    // 주 클립만 «에피소드 시계 + 트림 오프셋(time_range_[0])» 으로 돈다. 나머지는 자기 원점(t0).
    // 🔴 이걸 칸 번호(i == 0)로 판정하지 않는다 — 0번이 stand 칸이 되면서 어긋났다.
    bool uses_episode_clock;
};
static std::vector<ClipSlot> g_clips;
// 0번 칸 = «stand»(정지 자세 유지). 클립 재생 모드는 여기서 시작한다 — 들어가자마자 춤이 시작되지
// 않게, 그리고 재생 중에 언제든 돌아올 자리를 주려고(재생 중 클립 교체는 직립에서만 되는데, 그 직립으로
// 되돌아오는 수단이 이 칸이다). 없을 수 없다(enter() 가 로봇 기본 자세로 짓는다) — 없으면 옛 배치 그대로.
static constexpr const char* G1_STAND_CLIP = "stand";
static void g_build_clips(const std::vector<std::shared_ptr<State_Mimic::MotionLoader_>>& extra,
                          const std::vector<std::string>& extra_names) {
    g_clips.clear();
    if (State_Mimic::motion_stand) g_clips.push_back({State_Mimic::motion_stand, G1_STAND_CLIP, false, 0.f, false});
    if (State_Mimic::motion)       g_clips.push_back({State_Mimic::motion,       "primary", false, 0.f, true});
    if (State_Mimic::motion_light) g_clips.push_back({State_Mimic::motion_light, "light",   false, 0.f, false});
    if (State_Mimic::motion_demo6) g_clips.push_back({State_Mimic::motion_demo6, "demo6",   true,  0.f, false});
    // 슬롯 deploy.yaml 의 clips: (기능 clip_list) — 고정 칸 뒤에 목록 순서대로. 들어올 때마다 처음부터(demo6 와 같다).
    for (size_t i = 0; i < extra.size() && i < extra_names.size(); ++i)
        if (extra[i]) g_clips.push_back({extra[i], extra_names[i].c_str(), true, 0.f, false});
    // 슬롯이 줄어들 수 있다(State_Mimic 은 두 번 만들어지고 enter() 마다 주 클립이 다시 묶인다)
    // -> 고른 칸이 사라졌으면 주 클립으로 되돌린다. 범위 안이면 고른 그대로 둔다.
    if (g_mode.clip_id() >= (int)g_clips.size()) g_mode.select_clip(0, (int)g_clips.size());
}
static inline ClipSlot* active_clip() {
    const int i = g_mode.clip_id();
    return (i >= 0 && i < (int)g_clips.size()) ? &g_clips[i] : nullptr;
}
// 참조를 읽을 로더: 클립 모드면 선택된 클립, 아니면 주 로더(VR 버퍼를 갖고 있다).
static inline std::shared_ptr<State_Mimic::MotionLoader_> active_ref_loader() {
    if (g_mode.row().ref_source == mode_table::RefSource::Clip)
        if (ClipSlot* c = active_clip()) return c->loader;
    return State_Mimic::motion;
}
static inline bool g_ref_is_clip() { return g_mode.row().ref_source == mode_table::RefSource::Clip; }
// «stand» 칸의 번호(없으면 −1). 이름으로 찾는다 — 칸 구성은 슬롯 설정에 따라 달라진다.
static int g_stand_clip_id() {
    for (size_t i = 0; i < g_clips.size(); ++i)
        if (g_clips[i].name == G1_STAND_CLIP) return (int)i;
    return -1;
}
// 지금 로봇이 «직립» 인가 — 모드 이탈·진입이 쓰는 것과 같은 조건·같은 상수(ModeRuntime.h).
static inline bool g_upright_now() {
    return g_z_fk >= g1::EXIT_MIN_Z && g_tilt.value() < g1::EXIT_MAX_TILT_DEG;
}
// 넘어짐 관문(SafetyPolicy.h commanded_upright)에 «지금 명령의 자세» 를 모아 넘긴다 — 표의 성질로만(모드 번호 없음).
//   ref_source=clip → 재생 중인 클립의 현재 프레임 골반 기울기(quat_tilt_deg — yaw 무관이라 init_quat 정렬 불필요).
//                     quat() 는 root_quaternions(모든 클립에 있다)만 읽는다 — lin()/ang() 는 부르지 않는다
//                     (속도 배열은 미리보기 슬롯의 클립에만 있다).
//   mode5_cmd_live  → 활성 자세의 목표 높이(Mode5Presets.h).
//   그 밖           → 명령에 자세가 없다 → «직립 아님».
// 정책 스레드 전용: g_mode · g_clips · 로더 frame · g_m5 가 전부 그 스레드의 것이다.
static bool g_commanded_upright() {
    const mode_table::Row& row = g_mode.row();
    std::optional<float> clip_tilt;
    if (row.ref_source == mode_table::RefSource::Clip)
        if (ClipSlot* c = active_clip())
            if (c->loader && c->loader->frame >= 0 && c->loader->frame < (int)c->loader->root_quaternions.size())
                clip_tilt = g1::quat_tilt_deg(c->loader->quat(c->loader->frame));
    std::optional<double> m5_z;
    if (row.mode5_cmd_live && g_m5.active()) m5_z = g_m5.table()[g_m5.preset()].z;
    return g1::safety::commanded_upright(row, clip_tilt, m5_z);
}

#if G1_HAVE_ARCADE
// 아케이드 경로(G1_ARCADE=1): Mimic_Masked 생성자가 만든다(arcade_open_) — 프로세스 끝까지 산다(env 와 같다). 그 인스턴스만 이 경로로
// 돈다(Mimic_Dance1_subject2 는 옛 경로 그대로). 둘 다 생성자(main 스레드)에서 한 번 쓰고, FSM · 정책 스레드는 그 뒤에 읽기만 한다.
static g1::ArcadeLink* g_arc = nullptr;
static const State_Mimic* g_arc_owner = nullptr;
static g1::ArcadeLogMailbox* g_arc_log = nullptr;   // 정책 스레드 → 로그 스레드(arcade_open_ 이 만든다 — 프로세스 끝까지 산다)
#endif

// Deploy-clean controller (1:1 with mjlab_g1_motion loco_controller.py; golden-verified).
// Updated once per policy step (see policy_thread) BEFORE obs are computed; obs terms +
// run() read its cached base_vel / foot_z / arm_scale. ⚠ params assume 50 Hz control.
static MaskedLocoController g_loco;

// ── 🔬 진단 A/B: foot_z==Ref 인 모드의 발-z 원천 (env `G1_FOOTZ_SRC`) ──────────────
//   ref  (기본) = 레퍼런스 발 world-z. 학습 원장과 같다(aedcc77).
//   gen         = 생성기. aedcc77 이전의 종전 배포 동작 (그 모드들은 base_vel 이 0 이라 stance 상수).
//   ramp        = ref 이되 «스위치 램프» 를 같이 탄다 — 다리 q_ref 는 switch_alpha 로 1초에 걸쳐
//                 현재자세→클립으로 램프되는데(masked_joint_command), 발-z 만 즉시 점프하면
//                 그 1초 동안 «다리는 아직 서 있는데 발은 0.65 m» 라는 모순된 짝을 먹인다.
// 왜 스위치로 두나: sim 한 번 돌려 «어느 쪽이 원인인지» 를 재빌드 없이 가르기 위해서다.
enum class FootZSrc { Ref, Gen, Ramp };
static FootZSrc g_footz_src = FootZSrc::Ref;
static const char* g_footz_src_name = "ref";
static void g_load_footz_src() {
    const char* e = std::getenv("G1_FOOTZ_SRC");
    if (e && *e) {
        std::string v(e);
        if      (v == "gen")  { g_footz_src = FootZSrc::Gen;  g_footz_src_name = "gen"; }
        else if (v == "ramp") { g_footz_src = FootZSrc::Ramp; g_footz_src_name = "ramp"; }
        else if (v == "ref")  { g_footz_src = FootZSrc::Ref;  g_footz_src_name = "ref"; }
        else spdlog::warn("[diag] G1_FOOTZ_SRC='{}' 는 모르는 값 — ref 유지", v);
    }
    spdlog::info("[diag] ref_foot_height 원천 = {} (표의 foot_z==Ref 인 모드에만 영향)", g_footz_src_name);
}

// Accumulated keyboard velocity command (walker_teleop.py style: each keypress ±STEP, space=reset).
// Coexists with the joystick stick (base_vel_command sums them). Edge-triggered so one tap = one step.
static float g_kb_vx = 0.0f, g_kb_vy = 0.0f, g_kb_wz = 0.0f;
static std::string g_kb_last = "";
// 이 틱에 g_poll_inputs 가 먹은 키(글자 코드, 없으면 0, 한 글자가 아니면 −바이트 수) — G1_OBS_CSV 기록 전용.
// 정책 스레드만 쓰고 읽는다. 동작에는 쓰지 않는다.
static int g_kb_event = 0;
// deploy base_vel caps — set to the TRAINING base_vel range (20-motion manifest, yaw-local):
//   vx p99=3.10 (max 5.4) → 3.0 (running OK);  vy |.|p99=1.88 (lateral sparse) → 1.5;
//   wz |.|p99=4.88 → 2.0 (turning).
// 🔴 base_vel 하드캡 = «학습 봉투» 다. 임의로 키우면 그만큼 OOD 로 나간다.
//   출처: mjlab_g1_motion/tasks/stage4_mode1_env_cfg.py:39
//     CMD_BASE_VEL = vx(-1.5, 2.5) · vy(-0.8, 0.8) · wz(-2.0, 2.0)
//   ⚠ vx 는 «비대칭» 이다 — 전진 2.5 / 후진 1.5. 대칭 클램프로 두면 후진이 학습의 1.67배로 나간다.
//   종전 값(3.0 / 1.5 / 2.0)의 근거는 «20-motion manifest 클립 속도 p99» 였는데, 지금 mode1 은
//   클립이 아니라 CMD_BASE_VEL 로 학습한다 = 낡은 근거였다. 후진 2.0배·횡 1.9배 OOD 였다.
//   ⚠ mode2 봉투는 더 좁다(stage4_mode2_env_cfg.py:41 — vx(-1.0, 1.5)). 여기 값은 mode1 기준이라
//     mode2 에선 여전히 전진 1.67배가 가능하다. 모드별 봉투 분리는 별건으로 남겨 둔다.
static constexpr float KB_STEP     = 0.1f;
static constexpr float VX_MAX_FWD  = 2.5f;   // 전진 상한
static constexpr float VX_MAX_BWD  = 1.5f;   // 후진 상한(크기)
static constexpr float KB_MAXVY    = 0.8f;
static constexpr float KB_MAXW     = 2.0f;
// 🔴 모드별 명령 봉투 = 모드 표의 성질(ModeTable.h vx_bwd·vx_fwd·vy_max·wz_max ← config/modes.yaml vel_box
//    = 그 모드 head 의 학습 CMD_BASE_VEL). 풀스틱 = 그 모드 봉투의 끝이고, 키보드·GUI·VR 합도 여기서 자른다
//    (g_joystick_base_vel). 기는 모드(6)는 0.3/0.5/0.3/1.0(2026-10-28, 전엔 CRAWL_* 상수), 쭈그려 걷기(9)는
//    0.5/1.0/0.4/1.0(2026-11-14). 위의 VX_MAX_*·KB_MAX* 는 키보드 누적의 바깥 한계 = mode1 봉투 — 모든 행이 그 안이다.
static constexpr bool g1_vel_boxes_within_kb_caps() {
    for (const mode_table::Row& r : mode_table::ROWS)
        if (r.vx_bwd > VX_MAX_BWD || r.vx_fwd > VX_MAX_FWD || r.vy_max > KB_MAXVY || r.wz_max > KB_MAXW) return false;
    return true;
}
static_assert(g1_vel_boxes_within_kb_caps(), "modes.yaml vel_box 가 키보드 누적 한계(VX_MAX_*·KB_MAX*)보다 넓다 — 끝까지 못 민다");
// vx 전용 비대칭 클램프. 이 함수 밖에서 vx 를 clamp 하지 말 것(대칭으로 새기 쉽다).
static inline float clamp_vx(float v) { return std::clamp(v, -VX_MAX_BWD, VX_MAX_FWD); }

// ── Optional browser-GUI control channel (mjlab-style viser GUI -> shared memory) ──
// A Python viser GUI (deploy/robots/g1/tools/masked_gui.py) writes this packed struct to
// /dev/shm/g1_masked_gui; g_poll_gui() reads it each step and overrides mode / base_vel /
// foot-gen params. Optional: if the file is absent, keyboard + joystick drive everything.
// GuiCtrl 구조체·magic·프레임 판정은 include/GuiPoll.h (순수 함수 · tests/test_gui_poll.cpp).
// 체류(Mimic 진입)마다 한 번 «기준선 다시 잡기». enter() 가 g_gui_poll.rebase 를 세우고, 그 체류의 첫 g_poll_gui 가 내린다.
//   파일이 있으면(유효한 v2) seq·자세 seq 를 기준으로만 잡고 **아무것도 적용하지 않는다** — Mimic 밖
//   (Passive·FixStand·지난 세션)에서 눌린 모드·자세·클립·속도가 p→f→m 뒤 첫 틱에 발동하지 않게.
//   파일이 없으면 플래그만 내린다 → 그 체류의 첫 실제 쓰기는 그대로 먹는다.
static GuiPollState g_gui_poll;

// 조작자의 모드 요청이 들어오는 유일한 문. 거부되면 이유를 한 줄 남긴다(같은 모드 재요청은 조용히 통과).
// ⚠ GUI·VR 은 50 Hz 로 들어온다 — 같은 거부를 매 틱 찍으면 정책 스레드에서 초당 50번 I/O 다.
//    그래서 «값이 바뀔 때만» 남긴다.
// 🔴 «아무것도 안 눌렀다» 표시는 -1 이다. 0 이 아니다 — 초기화 안 된 shm 구조체는 0 으로 읽히므로
//    0 을 센티넬로 쓰면 그 쓰레기 값의 거부가 영영 안 찍힌다(있는데 안 보이는 고장).
static constexpr int G1_REJECT_NONE = -1;
static int g_reject_last = G1_REJECT_NONE;
// 상태 칸(MaskedStatus.h)의 «지난 요청» 넷 — 요청이 들어오는 문(아래 두 함수 · 자세 버튼)이 결과를 «그 자리에서» 적고, 정책 틱 끝
// g_status_frame() 이 그대로 옮긴다(재계산 없음). 거부를 로그에서 거르는 것(g_reject_last)과 별개로 칸은 요청마다 적는다.
// 정책 스레드 전용(g_poll_inputs · g_poll_vr 가 부른다). 체류를 넘어 남는다(프로세스 전체의 «지난 요청»).
static g1::masked_status::RequestRecord g_status_req;
// 자세 버튼이 있는 모드(표의 mode5_cmd_live 행) — 자세 거부의 refused_mode. 번호를 박지 않고 표에서 찾는다.
static constexpr int g1_posture_mode_id() {
    for (const mode_table::Row& r : mode_table::ROWS) if (r.mode5_cmd_live) return r.id;
    return 0;
}
static constexpr int G1_POSTURE_MODE = g1_posture_mode_id();
static void g_request_mode(int m, const char* src) {
    const g1::ModeResult r = g_mode.request(m, g_exit_ctx());
    // 거부 사유 = ModeRuntime 이 낸 문자열을 번호로(ModeRuntime.h 는 고치지 않는다 — MaskedStatus.h refusal_code_of).
    g_status_req.mode(m, r.accepted, r.accepted ? g1::masked_status::REFUSE_NONE : g1::masked_status::refusal_code_of(r.reason));
    if (r.accepted) { g_reject_last = G1_REJECT_NONE; return; }
    if (m == g_reject_last) return;
    g_reject_last = m;
    printf("\r\n[cmd_mode] %s -> %d 거부: %s\r\n", src, m, r.reason); fflush(stdout);
}

// 채널별로 요청할 수 있는 모드 (옛 «1 <= cmd_mode <= 3» 범위 검사를 성질로 옮긴 것을 채널마다 가른다).
// GUI = 사람이 화면을 보고 누르는 버튼(v2 부터 모드 4·5 버튼) → 표의 모든 모드. 슬롯이 아는가·지금 나갈 수
//       있는가는 ModeRuntime 이 본다(이탈 조건에 실측 z_fk·기울기).
// VR  = 남의 프로그램이 50 Hz 로 쓰는 바이트 → 직립 모드만(옛 «1 <= cmd_mode <= 3» 의 성질판, 그대로).
//       쓰레기 값이 저자세·클립재생 모드를 켜지 못하게 하는 필터이기도 하다.
enum class Channel { Gui, Vr };
static inline bool g_channel_may_request(int m, Channel ch) {
    if (!mode_table::valid(m)) return false;
    switch (ch) {
        case Channel::Gui: return true;
        case Channel::Vr:  return mode_table::row(m).safety == mode_table::Safety::UprightOnly;
    }
    return false;
}
// 채널에서 들어온 요청. 자격 없는 값은 옛 코드처럼 «아무 일도 안 일어난다»(한 줄만 남긴다).
static void g_request_mode_from_channel(int m, Channel ch, const char* src) {
    if (g_channel_may_request(m, ch)) { g_request_mode(m, src); return; }
    // 상태 칸: 채널 관문에서 막힘 — 표에 없는 모드면 1, 있는데 이 채널이 못 부르면 5 (로그 중복 억제 «전» 에, 요청마다).
    g_status_req.mode(m, false, g1::masked_status::channel_refusal_code(mode_table::valid(m)));
    if (m == g_reject_last) return;                      // 50 Hz — 같은 값은 한 번만
    g_reject_last = m;
    printf("\r\n[cmd_mode] %s -> %d 무시: %s\r\n", src, m,
           ch == Channel::Vr ? "이 채널은 직립 모드만 요청한다" : "표에 없는 모드"); fflush(stdout);
}

// 클립 선택의 유일한 문(키보드 [ ] · GUI).
// 🔴 여기서는 «고르기만» 한다 — 바뀐 클립을 실제로 태우는 일(crossfade · 다리 q_ref 램프 · 되감기 ·
//    init_quat 재앵커)은 정책 루프의 전환 블록이 한다(consume_clip_switch). 그 넷을 건너뛰고 로더만
//    갈면 전신 q_ref 가 한 틱에 점프하고 heading 은 옛 클립에 앵커된 채 남는다 — 실기에선 모터 보호정지다.
// 🔴 재생 중 교체는 «직립일 때만» — 새 클립은 frame 0(대개 서 있는 자세)부터 명령하는데 로봇이 바닥에
//    있으면 다리 참조가 1초 램프로 기립 자세까지 끌려간다. 조건·상수는 클립 모드에 «들어갈 때» 와 같다.
//    단 «stand» 칸으로 돌아오는 것은 언제나 허용한다 — 그게 다시 서는(= 다시 고를 수 있게 되는) 수단이다.
static void g_select_clip(int id, const char* src) {
    const int n = (int)g_clips.size();
    if (n == 0) { printf("\r\n[clip] %s: 이 슬롯엔 클립이 없다\r\n", src); fflush(stdout); return; }
    if (id < 0 || id >= n) { printf("\r\n[clip] %s: 없는 칸 %d (0..%d)\r\n", src, id, n - 1); fflush(stdout); return; }
    if (g_ref_is_clip() && id != g_stand_clip_id() && !g_upright_now()) {
        printf("\r\n[clip] %s: 재생 중 교체는 직립에서만 (골반 %.2f m / 기울기 %.0f° — 기준 %.2f m / %.0f°)."
               " «%s» 로 먼저 서거나 다른 모드로 나갈 것\r\n",
               src, g_z_fk, g_tilt.value(), g1::EXIT_MIN_Z, g1::EXIT_MAX_TILT_DEG, G1_STAND_CLIP);
        fflush(stdout);
        return;
    }
    if (!g_mode.select_clip(id, n)) { printf("\r\n[clip] %s: 없는 칸 %d (0..%d)\r\n", src, id, n - 1); fflush(stdout); return; }
    printf("\r\n[clip] %d/%d «%s»%s\r\n", id, n, g_clips[id].name,
           g_ref_is_clip() ? " — 다음 틱에 전환(crossfade·다리 램프·되감기·재앵커)" : ""); fflush(stdout);
}

static void g_poll_gui()
{
    // 파일 읽기는 그대로 — 판정(기준선·seq·NaN·끊김·0x6704/0x6705 구분)은 GuiPoll.h poll_gui_frame 이 한다.
    // 🔴 fclose 뒤에는 f 를 다시 보지 않는다(닫힌 포인터 값을 조건으로 쓰지 않게) — 읽은 바이트 수 n 만 본다.
    //    파일이 없으면 n == 0 이라 아래 두 조건이 저절로 거짓이다.
    GuiCtrl g{};
    size_t n = 0;
    if (FILE* f = std::fopen("/dev/shm/g1_masked_gui", "rb")) { n = std::fread(&g, 1, sizeof(g), f); std::fclose(f); }
    // 쓰는 쪽(gui_shm.write)은 os.replace 로 파일을 통째로 바꾼다 — 찢긴 읽기가 없으니, 규격 모양이 아닌 파일은
    // «남의 파일(옛 GUI 등)» 이다. 그때 이 체류의 기준선은 «없음» 으로 끝낸다 → 이 체류의 첫 쓰기는 그대로 먹는다.
    // (기준선을 계속 미루면 옛 0x6701 파일이 남은 채 새 v2 PICO 브리지를 띄웠을 때 그 첫 누름이 기준선으로 삼켜졌다
    //  — 최종 검토 M-14.)
    if (n >= sizeof(int32_t) && g.magic == GUI_CTRL_MAGIC_V1) {
        static bool warned = false;
        if (!warned) { warned = true; spdlog::warn("[gui] 옛 형식(0x6701) — 무시한다. tools/gui_shm.py 를 이 브랜치 것으로 (GUI·PICO 브리지 재시작)"); }
    }
    const GuiApply a = poll_gui_frame(n == sizeof(g) ? &g : nullptr, g_gui_poll);
    if (a.zero_vel) {
        // 중계(0x6705) 하트비트가 0.3 s 끊김 — GUI 속도 전역만 0. 모드 요청·다른 상태는 건드리지 않는다
        // (G1 리모컨 조이스틱은 지금처럼 그 위에 더해진다).
        g_kb_vx = 0.0f; g_kb_vy = 0.0f; g_kb_wz = 0.0f;
        printf("\r\n[gui relay stale] velocity zeroed\r\n");
        // 속도 문도 다시 닫혔다(열려 있었을 때만 알린다) — 다시 뜬 중계는 속도 0 프레임을 한 번 보내야 속도가 먹는다(GuiPoll.h).
        if (a.vel_gate_closed) printf("\r\n[gui relay] velocity gate closed until a zero frame\r\n");
        fflush(stdout);
        return;
    }
    if (a.rebased) {
        // 1회성 요청도 파일에는 «마지막 쓰기» 로 남는다 — 그대로 먹으면 Mimic 밖에서 누른 «5» 가 m 직후
        // 재생된다(서 있던 로봇이 드러눕는다). 속도·foot-gen 도 적용하지 않는다: 체류마다 다시 잡으므로
        // 적용하면 키보드로 멈춘(space) 뒤 p→f→m 할 때 GUI 에 남은 옛 속도로 걷기 시작한다.
        // 비유한 값이 든 프레임이어도 똑같이 기준으로만 삼킨다(아무것도 적용하지 않으니 값은 상관없다).
        printf("\r\n[gui] 진입 기준선 seq=%u — 파일에 남은 요청(mode_req=%d 자세=%d clip_req=%d)·속도는 적용하지 않는다. 다음 쓰기부터 먹는다\r\n",
               g.seq, g.mode_req, g.m5_preset, g.clip_req);
        fflush(stdout);
        return;
    }
    // 비유한(NaN·inf) 실수 칸이 하나라도 있으면 프레임을 통째로 버린다 — std::clamp 는 NaN 을 그대로 통과시켜
    // 속도 명령·발 생성기에 NaN 이 들어간다. seq 는 기준으로 삼아 같은 프레임을 매 틱 다시 읽지 않는다
    // (알림은 나쁜 프레임마다 한 번). 다음 정상 프레임은 그대로 먹는다.
    if (a.rejected_nonfinite) {
        printf("\r\n[gui seq=%u] 거부: 비유한 값(vx=%g vy=%g wz=%g turn_k=%g height_scale=%g) — 프레임 통째로 무시\r\n",
               g.seq, g.vx, g.vy, g.wz, g.turn_k, g.height_scale);
        fflush(stdout);
        return;
    }
    if (!a.apply) return;
    // 중계(0x6705) 안내 — 둘 다 체류마다 한 번뿐(GuiPoll.h 가 판정). 속도 문이 닫혀 있는 동안 중계 속도는 0 으로 적용된다
    // (W 를 누른 채 Mimic 에 들어온 경우 — 키를 한 번 놓으면 열린다). 모드 요청·자세는 문과 상관없이 아래에서 먹는다.
    if (a.relay_first || a.vel_gate_opened) {
        if (a.relay_first)     printf("\r\n[gui relay] active — keyboard velocity is overridden by the relay\r\n");
        if (a.vel_gate_opened) printf("\r\n[gui relay] velocity accepted after zero frame\r\n");
        fflush(stdout);
    }
    const bool mode_req_here = (a.mode_req != 0);
    if (mode_req_here) {
        g_reject_last = G1_REJECT_NONE;   // v2 의 mode_req 는 사람이 누른 1회성 입력 → 거부도 매번 한 줄 (키보드와 같다)
        g_request_mode_from_channel(a.mode_req, Channel::Gui, "gui");
    }
    // 자세가 실린 프레임만 누름으로 본다 — 자세 칸이 0 인 쓰는 쪽(PICO 브리지·replay_cmd)의 프레임이
    // 기준을 0 으로 옮기면, 다음 GUI 프레임이 GUI 의 마지막 자세(예: 드러누움)를 «다시 누름» 으로 만든다.
    if (a.m5_press) {
        // 범위는 뺄셈 «전» 에 본다 — m5_preset 은 남의 프로그램이 쓴 바이트라 INT_MIN 이면 −1 이 부호 넘침(UB)이다.
        const int p = (a.m5_preset >= 1 && a.m5_preset <= m5::N_PRESETS) ? a.m5_preset - 1 : -1;
        bool refused = true;
        if (p < 0) {
            printf("\r\n[m5] gui: 없는 자세 %d\r\n", a.m5_preset);
        } else if (m5::PRESETS[p].key == '\0') {
            // 키 없는 표 자세(베어 크롤·한쪽 낮춘 지지 L/R)는 운용자에게 아직 안 연다(Ruling 17 — 검증 뒤, B3).
            // GUI 는 그 버튼을 안 내지만 shm 은 남의 프로그램도 쓴다 — 제어기가 한 번 더 막는다(최종 검토 M-3).
            printf("\r\n[m5] gui «%s» — 키 없는 자세는 아직 안 연다 (config/mode5_keys.yaml 에 키를 준 자세만)\r\n", m5::PRESETS[p].name);
        } else if (!g_mode.row().mode5_cmd_live) {
            printf("\r\n[m5] gui «%s» — mode5 에서만 (지금 mode%d %s)\r\n", m5::PRESETS[p].name, g_mode.row().id, g_mode.row().name);
        } else {
            g_m5.press(p);
            refused = false;
            printf("\r\n[m5] gui → «%s»\r\n", m5::PRESETS[p].name);
        }
        // 상태 칸: 자세 거부(6). 같은 프레임에 모드 요청이 있었으면 그 결과를 남긴다 — 그 모드가 거부돼 자세도 거부된
        // 것이면 원인(1..5)을 6 으로 덮지 않게(모드 요청 넷은 한 줄에 같이 실린다).
        if (refused && !mode_req_here) g_status_req.posture_refused(G1_POSTURE_MODE);
        fflush(stdout);
    }
    if (a.clip_req >= 0) g_select_clip(a.clip_req, "gui");
    if (a.set_vel) { g_kb_vx = a.vx; g_kb_vy = a.vy; g_kb_wz = a.wz; }   // clamped in g_joystick_base_vel
    if (a.set_foot) {
        if (a.period_steps > 0)  g_loco.period_steps = a.period_steps;
        if (a.height_scale > 0)  g_loco.height_scale = a.height_scale;
        g_loco.turn_k = a.turn_k;
    }
    if (!a.log_line) return;
    // verify commands land (printed once per GUI change, not per step): if mode flaps or
    // base_vel oscillates here, the GUI is fighting the keyboard/joystick.
    // 0x6705 의 «속도만 바뀐» 줄은 0.5 s 에 한 번까지 · 0.05 이상 바뀌었을 때만(GuiPoll.h) — 찍히는 값은 그 틱의 최신 값.
    printf("\r\n[gui seq=%u] mode=%d base_vel=[%+.2f %+.2f %+.2f] foot{period=%d hscale=%.2f turnk=%.2f}\r\n",
           g.seq, g_mode.mode(), g_kb_vx, g_kb_vy, g_kb_wz,
           g_loco.period_steps, g_loco.height_scale, g_loco.turn_k);
    fflush(stdout);
}

// ── VR teleop reference channel (variant B) ──────────────────────────────────────
// A com1-local bridge (teleop/zmq_to_vr_bridge.py from ZMQ+GMR, or teleop/vr_replay.py for
// a recorded clip) writes this to /dev/shm/g1_vr_ref. g_poll_vr() feeds it into the
// MotionLoader so the masked obs (masked_joint_command / masked_root_ori_b) read the VR
// reference instead of the clip. base_vel/mode come from the VR thumbstick/buttons.
// valid=0 -> clear override (back to clip). ⚠ root_quat is wxyz (= GMR qpos[3:7]).
#pragma pack(push, 1)
struct VrRef {
    int32_t  magic;        // 0x6702
    uint32_t seq;
    int32_t  valid;
    int32_t  cmd_mode;     // 2 or 3
    float    base_vel[3];  // [vx,vy,wz] yaw-local thumbstick
    float    root_quat[4]; // pelvis wxyz
    float    dof_pos[29];  // = GMR qpos[7:36]
    float    dof_vel[29];  // finite-diff + EMA
    // ── v2 확장 (2026-08-20). 레퍼런스 발 world-z [z_L, z_R].
    // mode3 은 학습에 FOOT_GEN 이 없어 «레퍼런스 발 z» 가 obs 원천이다(생성기 아님).
    // ⚠ 구버전 publisher 는 여기까지 안 쓴다 → 아래 g_poll_vr 이 «짧은 파일»도 받아들이고,
    //   그 경우 이 필드는 0 으로 남아 사용되지 않는다(obs 는 stance 로 폴백).
    float    foot_z[2];
};
#pragma pack(pop)
// 확장 전 레이아웃 크기 — 이 길이로 온 파일도 정상 수신한다(구버전 호환).
static constexpr size_t VR_REF_LEGACY_BYTES = sizeof(VrRef) - sizeof(float) * 2;
static uint32_t g_vr_last_seq = 0;
static int g_vr_stale = 0;                      // polls since seq last advanced
static constexpr int VR_STALE_MAX = 25;         // ~0.5s @50Hz: writer stalled/dead -> release to clip

static void g_poll_vr()
{
    FILE* f = std::fopen("/dev/shm/g1_vr_ref", "rb");
    if (!f) {   // no VR channel -> release any active override (back to clip)
        if (State_Mimic::motion && State_Mimic::motion->vr_override) State_Mimic::motion->clear_vr();
        return;
    }
    VrRef v{};
    unsigned char buf[sizeof(VrRef)] = {};
    size_t n = std::fread(buf, 1, sizeof(buf), f);
    std::fclose(f);
    // 신(발-z 포함) / 구 레이아웃 둘 다 수신. v 는 0 초기화라 구버전이면 foot_z 가 0 으로 남는다.
    if (n != sizeof(VrRef) && n != VR_REF_LEGACY_BYTES) return;
    std::memcpy(&v, buf, n);
    const bool vr_has_foot_z = (n == sizeof(VrRef));
    if (v.magic != 0x6702) return;
    if (v.seq == g_vr_last_seq) {   // LIVENESS: seq frozen -> writer stalled/dead (or stale zombie)
        if (State_Mimic::motion && State_Mimic::motion->vr_override && ++g_vr_stale > VR_STALE_MAX)
            State_Mimic::motion->clear_vr();     // auto-return to clip (VR 끊김 안전, c00ac28 의도)
        return;
    }
    g_vr_last_seq = v.seq;
    g_vr_stale = 0;
    if (!v.valid) { if (State_Mimic::motion) State_Mimic::motion->clear_vr(); return; }
    g_request_mode_from_channel(v.cmd_mode, Channel::Vr, "vr");
    g_kb_vx = v.base_vel[0]; g_kb_vy = v.base_vel[1]; g_kb_wz = v.base_vel[2];
    if (State_Mimic::motion) {
        Eigen::VectorXf dp = Eigen::VectorXf::Map(v.dof_pos, 29);
        Eigen::VectorXf dv = Eigen::VectorXf::Map(v.dof_vel, 29);
        Eigen::Quaternionf rq(v.root_quat[0], v.root_quat[1], v.root_quat[2], v.root_quat[3]);  // wxyz
        State_Mimic::motion->set_vr(dp, dv, rq, {v.foot_z[0], v.foot_z[1]}, vr_has_foot_z);
    }
}

// Poll joystick d-pad (직립 모드 3개) + keyboard (표의 모드 키 전부) and keyboard velocity accumulation.
// Called every policy step (same thread as obs). Both input modes are always live.
static void g_poll_inputs(isaaclab::ManagerBasedRLEnv* env)
{
    g_kb_event = 0;
    g_poll_gui();   // browser GUI (shared memory) overrides; no-op if the file is absent
    // --- joystick d-pad -> mode (avoids A/B used by FSM transitions) ---
    if (auto joy = env->robot->data.joystick) {
        if      (joy->left.on_pressed)  g_request_mode(1, "joy");
        else if (joy->up.on_pressed)    g_request_mode(2, "joy");
        else if (joy->right.on_pressed) g_request_mode(3, "joy");
    }
    // --- keyboard (edge-triggered: act once per key change) ---
    if (!FSMState::keyboard) return;
    std::string k = FSMState::keyboard->key();
    if (k == g_kb_last) return;
    g_kb_last = k;
    if (k.empty()) return;
    g_kb_event = (k.size() == 1) ? int(static_cast<unsigned char>(k[0])) : -int(k.size());
    g_reject_last = G1_REJECT_NONE;   // 사람이 «누른» 입력에는 매번 한 줄 답한다 (중복 억제는 50 Hz 채널 전용)
    bool vel_changed = false;
    if      (k == "w") { g_kb_vx = clamp_vx(g_kb_vx + KB_STEP); vel_changed = true; }  // forward
    else if (k == "s") { g_kb_vx = clamp_vx(g_kb_vx - KB_STEP); vel_changed = true; }  // backward
    else if (k == "a") { g_kb_vy = std::clamp(g_kb_vy + KB_STEP, -KB_MAXVY, KB_MAXVY); vel_changed = true; }  // strafe left
    else if (k == "d") { g_kb_vy = std::clamp(g_kb_vy - KB_STEP, -KB_MAXVY, KB_MAXVY); vel_changed = true; }  // strafe right
    else if (k == "q") { g_kb_wz = std::clamp(g_kb_wz + KB_STEP, -KB_MAXW, KB_MAXW); vel_changed = true; }  // yaw CCW (반시계)
    else if (k == "e") { g_kb_wz = std::clamp(g_kb_wz - KB_STEP, -KB_MAXW, KB_MAXW); vel_changed = true; }  // yaw CW  (시계)
    else if (k == " ") { g_kb_vx = g_kb_vy = g_kb_wz = 0.0f;                          vel_changed = true; }  // stop
    else if (k == "[" || k == "]") {                       // 클립 선택 — 재생 중 거부는 g_select_clip 안에서
        const int n = (int)g_clips.size();
        if (n > 0) g_select_clip((g_mode.clip_id() + (k == "]" ? 1 : n - 1)) % n, "key");
    }
    else if (k.size() == 1 && m5::preset_by_key(k[0]) >= 0) {   // mode5 자세 버튼 (config/mode5_keys.yaml)
        const int p = m5::preset_by_key(k[0]);
        if (!g_mode.row().mode5_cmd_live) {
            printf("\r\n[m5] «%s» — mode5 에서만 (지금 mode%d %s)\r\n", m5::PRESETS[p].name,
                   g_mode.row().id, g_mode.row().name);
            g_status_req.posture_refused(G1_POSTURE_MODE);   // 상태 칸: 자세 거부(6)
        } else {
            g_m5.press(p);
            printf("\r\n[m5] → «%s» (목표 높이 %.2f m)\r\n", m5::PRESETS[p].name, m5::PRESETS[p].z);
        }
        fflush(stdout);
    }
    else {
        for (int m = 1; m <= mode_table::N_MODES; ++m) {
            const mode_table::Row& M = mode_table::row(m);
            if (k.size() == 1 && k[0] == M.key) {
                g_request_mode(m, "key");
                if (g_mode.mode() == m) { printf("\r\n[cmd_mode] -> %d (%s)\r\n", m, M.name); fflush(stdout); }
                break;
            }
        }
    }

    // Print the base_vel command ONLY when a velocity key changed it (not every frame).
    // 명령을 안 쓰는 모드는 downstream 에서 base_vel 을 0 으로 눌러 버리므로 그 사실을 같이 보인다.
    if (vel_changed) {
        const bool active = g_mode.row().base_vel_live;
        printf("\r\n[base_vel cmd] vx=%+.2f  vy=%+.2f  wz=%+.2f   (mode %d%s)\r\n",
               g_kb_vx, g_kb_vy, g_kb_wz, g_mode.mode(), active ? "" : ", 이 모드는 base_vel 을 안 쓴다");
        fflush(stdout);
    }
}


// Raw joystick + keyboard base_vel target [vx,vy,wz] (UNmasked; the controller masks mode3).
// Fed to g_loco.update() each step; base_vel_command obs returns the controller's splined value.
// ⚠ 조이스틱 스케일과 키보드 캡은 «학습 봉투»(CMD_BASE_VEL)와 같아야 한다 — 위 상수 주석 참조.
static std::array<float, 3> g_joystick_base_vel(isaaclab::ManagerBasedRLEnv* env)
{
    float jx = 0.0f, jy = 0.0f, jw = 0.0f;
    if (auto joy = env->robot->data.joystick) {
        // full-stick = the deploy cap (training range), consistent with GUI/PICO.
        constexpr float DEAD = 0.08f;
        // deadzone: a real pad always exists (data.joystick != null); centered-stick drift
        // would otherwise ADD to the GUI/keyboard command and make the robot judder.
        auto dz = [](float v, float d) { return std::abs(v) < d ? 0.0f : v; };
        // 풀스틱 = 그 모드 학습 봉투의 끝(표의 vel_box). vx 는 미는 방향에 따라 스케일이 다르다(mode1 전진 2.5 / 후진 1.5).
        const mode_table::Row& R = g_mode.row();
        const float sx = dz(joy->ly(), DEAD);
        jx =  sx * (sx >= 0.0f ? R.vx_fwd : R.vx_bwd);
        jy = -R.vy_max * dz(joy->lx(), DEAD);
        jw = -R.wz_max * dz(joy->rx(), DEAD);
    }
    const mode_table::Row& R = g_mode.row();
    return { std::clamp(g_kb_vx + jx, -R.vx_bwd, R.vx_fwd),
             std::clamp(g_kb_vy + jy, -R.vy_max, R.vy_max),
             std::clamp(g_kb_wz + jw, -R.wz_max, R.wz_max) };
}

Eigen::Quaternionf robot_quat_w(isaaclab::ManagerBasedRLEnv* env)
{
    using G1Type = unitree::BaseArticulation<LowState_t::SharedPtr>;
    G1Type* robot = dynamic_cast<G1Type*>(env->robot.get());

    auto root_quat = env->robot->data.root_quat_w;
    auto & motors = robot->lowstate->msg_.motor_state();

    Eigen::Quaternionf torso_quat = root_quat \
        * Eigen::AngleAxisf(motors[12].q(), Eigen::Vector3f::UnitZ()) \
        * Eigen::AngleAxisf(motors[13].q(), Eigen::Vector3f::UnitX()) \
        * Eigen::AngleAxisf(motors[14].q(), Eigen::Vector3f::UnitY());

//    return root_quat;
    return torso_quat;
}

Eigen::Quaternionf motion_anchor_quat_w(std::shared_ptr<State_Mimic::MotionLoader_> loader)
{
    const auto root_quat = loader->root_quaternion();
    const auto joint_pos = loader->joint_pos();
    Eigen::Quaternionf torso_quat = root_quat \
        * Eigen::AngleAxisf(joint_pos[12], Eigen::Vector3f::UnitZ()) \
        * Eigen::AngleAxisf(joint_pos[13], Eigen::Vector3f::UnitX()) \
        * Eigen::AngleAxisf(joint_pos[14], Eigen::Vector3f::UnitY());

//    return root_quat;
    return torso_quat;
}


namespace isaaclab
{
namespace mdp
{

REGISTER_OBSERVATION(motion_command)
{
    auto loader = active_ref_loader();
    std::vector<float> data;

    auto motion_joint_pos = loader->joint_pos();
    auto motion_joint_vel = loader->joint_vel();

    data.insert(data.end(),
                motion_joint_pos.data(),
                motion_joint_pos.data() + motion_joint_pos.size());
    data.insert(data.end(),
                motion_joint_vel.data(),
                motion_joint_vel.data() + motion_joint_vel.size());
    return data;
}

REGISTER_OBSERVATION(motion_anchor_ori_b)
{
    auto loader = active_ref_loader();
    std::vector<float> out;

    auto real_quat_w = robot_quat_w(env);
    auto ref_quat_w  = motion_anchor_quat_w(loader);

    auto rot_ = (init_quat * ref_quat_w).conjugate() * real_quat_w;
    // ⚠ auto 금지: toRotationMatrix() 는 Matrix3f 를 값으로 반환 -> .transpose() 는 그 임시를
    //   참조만 하는 표현식이라 auto 로 받으면 임시 소멸 후 해제된 스택을 읽는다(UB).
    //   -O0 에선 우연히 맞고 -O2/-O3 에선 쓰레기. 실기(-O3)에서만 터진 원인.
    const Eigen::Matrix3f rot = rot_.toRotationMatrix().transpose();

    Eigen::Matrix<float, 6, 1> data;
    data << rot(0, 0), rot(0, 1), rot(1, 0), rot(1, 1), rot(2, 0), rot(2, 1);
    return std::vector<float>(data.data(), data.data() + data.size());
}

// ---- Masked-3mode obs (mirror mjlab_g1_motion g1_mimic_env.calc_masked_*) ----

// q_ref(29)+q̇_ref(29) = 58, lower[:12]/upper[12:] groups zeroed per mode (추종하는 쪽만 남는다).
REGISTER_OBSERVATION(masked_joint_command)
{
    auto loader = active_ref_loader();
    const bool clip = g_ref_is_clip();   // 클립 재생 모드 = 클립 버퍼; 그 외 = VR 버퍼(클립 아님)
    auto q  = clip ? loader->joint_pos_clip() : loader->joint_pos_vr();
    auto qd = clip ? loader->joint_vel_clip() : loader->joint_vel_vr();
    const bool mu = g_mode.row().track_upper, ml = g_mode.row().track_lower;
    // Lower-body reference smoothing (하체를 추종하는 모드): ramp the LEG q_ref from the robot's CURRENT
    // measured pose toward the clip/VR target over the switch window (reuse switch_alpha), so the
    // policy tracks a smoothly-moving leg target and produces NATURAL STEPPING instead of a
    // joint-space slide. lb==1.0 outside a switch -> no effect. Upper body uses apply_switch_blend.
    if (ml && g_loco.leg_fresh) {
        for (int i = 0; i < G1_N_LOWER; ++i) g_loco.leg_from[i] = env->robot->data.joint_pos[i];
        g_loco.leg_fresh = false;
    }
    const float lb = g_loco.switch_alpha;
    std::vector<float> data;
    data.reserve(q.size() + qd.size());
    for (int i = 0; i < q.size(); ++i) {                 // q_ref (position)
        float x = q[i];
        if (i < G1_N_LOWER) {                            // leg
            if (!ml) x = 0.0f;                           // generated -> 0
            else if (lb < 1.0f) x = (1.0f - lb) * g_loco.leg_from[i] + lb * x;  // ramp current->target
        } else if (!mu) {                                // upper generated -> 0
            x = 0.0f;
        }
        data.push_back(x);
    }
    for (int i = 0; i < qd.size(); ++i) {                // qd_ref (velocity feedforward)
        float x = qd[i];
        if (i < G1_N_LOWER) {
            if (!ml) x = 0.0f;
            else if (lb < 1.0f) x = lb * x;              // leg feedforward ramps in from 0
        } else if (!mu) {
            x = 0.0f;
        }
        data.push_back(x);
    }
    return data;
}

// 계약 v1 = 표의 앞 2칸([mask_upper, mask_lower]). 🔴 폭을 늘리면 지금 배포된 ONNX(입력 1640)가
// 어긋난다 — 8칸 전부를 내는 것은 계약 v2 의 일이다.
REGISTER_OBSERVATION(command_mask)
{
    const auto& b = g_mode.row().bits;
    return std::vector<float>{ b[0], b[1] };
}

// ── 계약 v2 관측 항 (spec §4.2). 계약 v1 슬롯은 이 항들을 선언하지 않으므로 거동이 안 바뀐다.
// 모드 마스크 8칸 = 표의 비트 전부 (학습 `mask`, mode_spec.MASK_DIM). v1 은 위 command_mask(앞 2칸).
REGISTER_OBSERVATION(mode_mask)
{
    const auto& b = g_mode.row().bits;
    return std::vector<float>(b.begin(), b.end());
}
// mode5 명령 53칸 (학습 `mode5_cmd`). mode5_cmd_live 가 아닌 모드 = 정확히 0 (정책 루프가 채운다).
REGISTER_OBSERVATION(mode5_command)
{
    return std::vector<float>(g_m5_cmd.begin(), g_m5_cmd.end());
}
// 사지 높이 명령 4칸 (학습 `limb_z`, mode_spec.LIMB_Z_DIM = 손 L·R + 무릎 L·R, robot_spec.CRAWL_LIMB_BODIES 순).
// v6final 이후 base 는 모든 모드에서 이 칸을 받는다. limb_z_live 가 아닌 모드 = 정확히 0 — 학습
// (`G1MimicEnv.calc_ref_limb_height`)이 그 모드에서 0 으로 마스킹한다. mode6 의 사지 LUT 가 채운다.
REGISTER_OBSERVATION(ref_limb_height)
{
    return std::vector<float>(g_limb_z.begin(), g_limb_z.end());
}
// 클립 미래 미리보기 (학습 `motion` 그룹: preview_on 1 · preview_k1 35 · preview 700). history 1.
REGISTER_OBSERVATION(motion_preview_on)
{
    return std::vector<float>{g_motion_block[0]};
}
REGISTER_OBSERVATION(motion_preview_k1)
{
    return std::vector<float>(g_motion_block.begin() + 1, g_motion_block.begin() + 1 + g1::preview::STEP);
}
REGISTER_OBSERVATION(motion_preview)
{
    return std::vector<float>(g_motion_block.begin() + 1 + g1::preview::STEP, g_motion_block.end());
}

// 명령 미리보기 (학습 `cmd_preview` 그룹 3 칸, history 1) = 다듬은 명령의 «지금» 값. 컨트롤러가 실행하는 명령
// (base_vel_command)은 이것의 cmd_line.preview_steps 틱 전 값이다 — 정책이 곧 올 출발·정지를 먼저 본다.
REGISTER_OBSERVATION(cmd_preview)
{
    return std::vector<float>(g_cmd_raw.begin(), g_cmd_raw.end());
}

// yaw-local base velocity command [vx, vy, wz]. The controller (g_loco, updated once per
// step) splines this across mode switches and zeroes it where !base_vel_live. Raw joystick
// target is computed by g_joystick_base_vel() and fed to g_loco.update() in policy_thread.
REGISTER_OBSERVATION(base_vel_command)
{
    return std::vector<float>(g_loco.base_vel.begin(), g_loco.base_vel.end());
}

// Reference foot height [z_L, z_R]. MUST be the LAST policy obs term (after base_vel + mask),
// matching the trained obs order.
//
// 🔴 원천은 «모드마다 다르다» — mjlab_g1_motion g1_mimic_env.calc_ref_foot_height 그대로:
//     if loco_controller and use_foot_gen:  return loco_controller.foot_z   # 생성기
//     else:                                 return mc.body_pos_w[:, feet, 2]  # 레퍼런스 발 world-z
//   그 분기를 가르는 것은 학습 cfg 에 FOOT_GEN 이 있느냐다.
//     mode1 (stage4_mode1_env_cfg FOOT_GEN foot_source="lut") -> 생성기
//     mode2 (stage4_mode2_env_cfg FOOT_GEN foot_source="lut") -> 생성기
//     mode3 (stage4_mode3_env_cfg 에 FOOT_GEN «없음»)         -> 레퍼런스 발 world-z
//   그 «학습 사실» 이 표의 foot_z 칸이다 — 이 함수는 번호가 아니라 그 칸을 본다.
//   클립 재생 모드(mode4)는 mode3 과 같은 head 를 쓰므로 같은 Ref 다.
//
// 종전 배포는 모든 모드에서 생성기를 냈다. Ref 인 모드는 base_vel 이 0 으로 마스킹돼 eff=0 →
// 서있기 게이트 → 항상 {stance_z, stance_z} 상수. 즉 클립/VR 이 발을 들어 올리는 동안에도
// 정책에겐 «두 발 접지» 라고 말하고 있었다 = 학습과 정면으로 다른 obs.
REGISTER_OBSERVATION(ref_foot_height)
{
    // foot_z: none = 학습에서 foot_z_live=False → 발-z 명령 두 칸은 «정확히 0» 이다(생성기 stance 값이 아니다).
    if (g_mode.row().foot_z == mode_table::FootZ::None) return std::vector<float>{0.f, 0.f};
    if (g_footz_src != FootZSrc::Gen && g_mode.row().foot_z == mode_table::FootZ::Ref) {
        auto loader = active_ref_loader();     // 레퍼런스 발 z 가 원천인 모드
        bool have = false;
        std::array<float, 2> z = {0.f, 0.f};
        if (g_ref_is_clip()) {                  // 클립 재생
            if (loader->has_foot_z) { z = loader->foot_z_clip(); have = true; }
        } else if (loader->vr_override && loader->vr_has_foot_z) {   // VR live
            z = loader->vr_foot_z; have = true;
        }
        if (have) {
            if (g_footz_src == FootZSrc::Ramp) {
                // 다리 q_ref 와 «같은 시계»로 stance -> 레퍼런스. alpha=1 이면 no-op.
                const float a = g_loco.switch_alpha;
                const float s0 = g_loco.foot_z[0], s1 = g_loco.foot_z[1];   // 명령을 안 쓰는 모드에선 stance 상수
                z = { s0 + a * (z[0] - s0), s1 + a * (z[1] - s1) };
            }
            return std::vector<float>{ z[0], z[1] };
        }
        // 폴백: VR 미접속 standby, 또는 발-z 를 못 얻은 클립/구버전 publisher.
        // 이때 레퍼런스는 «기본 서있는 자세» 이므로 두 발 접지가 맞고, 그 값이 곧
        // 아래 g_loco.foot_z (명령을 안 쓰는 모드에선 항상 {stance_z, stance_z}) 다.
    }
    return std::vector<float>(g_loco.foot_z.begin(), g_loco.foot_z.end());
}

// pelvis anchor orientation error as Rot6D in robot base frame. mjlab anchor = PELVIS (=root),
// NOT torso (so no waist-joint offset, unlike motion_anchor_ori_b). 상체를 안 추종하는 모드에선 0.
REGISTER_OBSERVATION(masked_root_ori_b)
{
    std::vector<float> out(6, 0.0f);
    if (g_mode.row().track_upper) {
        auto loader = active_ref_loader();
        Eigen::Quaternionf real_quat_w = env->robot->data.root_quat_w;   // pelvis (IMU)
        Eigen::Quaternionf aligned;
        if (g_ref_is_clip()) {                       // 클립 재생: clip pelvis ori (enter-aligned)
            aligned = init_quat * loader->root_quaternion_clip();
        } else if (loader->vr_override) {            // VR live: VR pelvis ori (enter-aligned)
            aligned = init_quat * loader->root_quaternion_vr();
        } else {
            // standby (상체를 추종하는데 VR 이 없을 때): reference = upright at the robot's CURRENT heading.
            // Bypass init_quat (which is pinned to the ENTER heading) so these modes HOLD the current
            // heading instead of snapping back to where Mimic_Masked was entered. Keeps pitch/roll
            // feedback (only yaw is canceled) -> balance preserved, heading free.
            aligned = isaaclab::yawQuaternion(real_quat_w);
        }
        auto rot_ = aligned.conjugate() * real_quat_w;
        // ⚠ auto 금지: toRotationMatrix() 는 Matrix3f 를 값으로 반환 -> .transpose() 는 그 임시를
        //   참조만 하는 표현식이라 auto 로 받으면 임시 소멸 후 해제된 스택을 읽는다(UB).
        //   -O0 에선 우연히 맞고 -O2/-O3 에선 쓰레기. 실기(-O3)에서만 터진 원인.
        const Eigen::Matrix3f rot = rot_.toRotationMatrix().transpose();
        out = { rot(0,0), rot(0,1), rot(1,0), rot(1,1), rot(2,0), rot(2,1) };
    }
    return out;
}

// pelvis anchor POSITION error in robot base frame. x,y kept only in mode3 (mask_lower),
// z kept in modes 2,3 (mask_upper).
// ⚠ SIM2REAL OBSERVABILITY: real G1 LowState has NO global position (only IMU orientation).
// mode1 -> [0,0,0] EXACT (matches training, all generated). mode2 z (height) and mode3 x,y need
// odometry/height estimation not yet wired -> currently 0 (placeholder). See plan Phase 3b.
REGISTER_OBSERVATION(masked_root_pos_b)
{
    return std::vector<float>(3, 0.0f);
}

}
}


namespace {
// 후행 '/' 를 뗀다. std::filesystem 은 "a/b/" 의 parent_path() 를 "a/b" 로, filename() 을
// «빈 문자열» 로 준다 — config.yaml 의 policy_dir 이 '/' 로 끝나기 때문에 이 함정에 세 번
// 빠졌다(슬롯이 자기 안에 중첩 · slot_name 이 빈 문자열 · 슬롯 목록이 빈 목록).
inline std::filesystem::path trim_sep(std::filesystem::path p)
{
    std::string s = p.string();
    while (!s.empty() && (s.back() == '/' || s.back() == '\\')) s.pop_back();
    return std::filesystem::path(s);
}
// 기동 실패로 즉시 죽는다. std::exit 은 정적 소멸자를 돌리는데, 이 시점엔 아직 join 안 된
// 스레드가 있어 «terminate called without an active exception» 으로 abort(core dump)된다.
// 조작자에겐 위의 critical 메시지가 전부이므로, 로그만 비우고 깨끗한 종료코드로 끝낸다.
[[noreturn]] inline void die_startup()
{
    spdlog::default_logger()->flush();
    std::_Exit(1);
}
}  // namespace

State_Mimic::State_Mimic(int state_mode, std::string state_string)
: FSMState(state_mode, state_string) 
{
    auto cfg = param::config["FSM"][state_string];
    // 🔴 슬롯 전환 — 하루에 여러 정책을 시험할 때 «파일을 안 고치고» 바꾼다.
    //    G1_POLICY_SLOT=<슬롯이름> 이면 그 슬롯을, 없으면 config.yaml 의 policy_dir 을 쓴다.
    //    왜 환경변수인가: ① 로봇에서 코드·설정을 고치지 않는다(한 방향 규칙) ② 재빌드·pull 이
    //    없다 ③ param.h(공용 base, 6대 공유)를 안 건드린다. 같은 파일이 이미 G1_SAFETY_CSV ·
    //    G1_STATE_CSV · G1_FOOTZ_SRC 를 같은 방식으로 쓴다.
    //    🔴 «Mimic_Masked 에만» 적용한다. State_Mimic 은 Mimic_Dance1_subject2 로도 생성되는데
    //    (policy_dir = config/policy/mimic/dance1_subject2/), 거기까지 가로채면 슬롯 이름을
    //    엉뚱한 부모(mimic/dance1_subject2/)에 붙여 «없는 경로» 를 만든다. 실제로 그랬다 —
    //    테스트가 잡았다. 슬롯 시험의 대상은 multihead 정책 하나뿐이다.
    std::string slot_name;
    std::string policy_cfg = cfg["policy_dir"].as<std::string>();
    if (const char* env_slot = std::getenv("G1_POLICY_SLOT")) {
        if (*env_slot && state_string != "Mimic_Masked") {
            spdlog::info("[slot] G1_POLICY_SLOT 은 Mimic_Masked 에만 적용된다 — '{}' 는 config.yaml 대로",
                         state_string);
        } else if (*env_slot) {
            slot_name = env_slot;
            // 슬롯 «이름» 만 주면 되도록 부모(mimic_masked/)를 이어 붙인다.
            // 🔴 config 값이 '/' 로 끝난다 — 그대로 parent_path() 하면 «자기 자신» 이 나와
            //    슬롯이 자기 안에 중첩된다(.../v4_.../v3_...). 후행 구분자를 먼저 떼야 한다.
            //    테스트가 잡았다.
            std::filesystem::path base = trim_sep(policy_cfg).parent_path();
            policy_cfg = (base / slot_name).string() + "/";
            spdlog::warn("[slot] G1_POLICY_SLOT='{}' -> {} (config.yaml 대신 이것을 쓴다)",
                         slot_name, policy_cfg);
        }
    }
    // 🔴 존재 확인은 parser_policy_dir «앞» 에서 한다 — 그 함수는 exported/ 가 없으면
    //    디렉터리를 순회하는데, 경로 자체가 없으면 filesystem_error 를 던져 abort 된다
    //    (오타 하나에 core dump = 「내가 뭘 잘못 쳤나」를 알 수 없다). 테스트가 잡았다.
    {
        std::filesystem::path probe = policy_cfg;
        if (probe.is_relative()) probe = param::proj_dir / probe;
        if (!std::filesystem::exists(probe)) {
            spdlog::critical("[slot] 그런 슬롯이 없다: {}", probe.string());
            spdlog::critical("       G1_POLICY_SLOT='{}' 오타이거나, 아직 push/pull 이 안 된 슬롯이다.",
                             slot_name.empty() ? std::string("(미지정)") : slot_name);
            spdlog::critical("       있는 슬롯 목록:");
            std::error_code ec;
            std::filesystem::path parent = trim_sep(probe).parent_path();
            for (const auto& e : std::filesystem::directory_iterator(parent, ec))
                if (e.is_directory() && std::filesystem::exists(e.path() / "exported"))
                    spdlog::critical("         - {}", e.path().filename().string());
            die_startup();
        }
    }
    auto policy_dir = param::parser_policy_dir(policy_cfg);
    // 같은 이유로 filename() 도 빈 문자열이 된다 -> 후행 구분자를 뗀 뒤 이름을 뽑는다.
    if (slot_name.empty()) slot_name = trim_sep(policy_dir).filename().string();
    slot_name_ = slot_name;   // G1_OBS_CSV 머리용

    // 🔴 파생을 쓴다 — env->step() 이 obs 직전에 robot->update() 를 «한 번 더» 부르므로
    //    루프에서 후처리하면 덮인다. update() 안에서 보정해야 어느 경로로든 따라간다.
    auto articulation = std::make_shared<g1::G1Articulation<LowState_t::SharedPtr>>(FSMState::lowstate);

    std::filesystem::path motion_file = cfg["motion_file"].as<std::string>();
    if(!motion_file.is_absolute()) {
        motion_file = param::proj_dir / motion_file;
    }

    // Motion
    motion_ = std::make_shared<MotionLoader_>(motion_file.string());
    spdlog::info("Loaded motion file '{}' with duration {:.2f}s", motion_file.stem().string(), motion_->duration);
    motion = motion_;
    // 선택 클립 파일 경로 — 아래 미리보기 기동 검사가 «어느 파일» 인지 말하려고 담아 둔다.
    std::string light_path, demo6_path;

    // 선택 클립: 서기 + 상체 test (light). 없으면 그 칸이 안 생긴다 — 클립 칸은 재생 모드에서
    // 키 '[' / ']' 로 고른다(0 = 주 클립).
    if (cfg["motion_file_light"]) {
        std::filesystem::path light_file = cfg["motion_file_light"].as<std::string>();
        if (!light_file.is_absolute()) light_file = param::proj_dir / light_file;
        motion_light_ = std::make_shared<MotionLoader_>(light_file.string());
        motion_light = motion_light_;
        light_path = light_file.string();
        spdlog::info("Loaded light-demo clip '{}' with duration {:.2f}s",
                     light_file.stem().string(), motion_light_->duration);
    }
    // 선택 클립: 추가 데모(demo6). 이 칸만 «들어올 때마다 처음부터» 다시 튼다.
    // ⚠ 이 클립은 «배포 중인 정책이 학습한 것»이어야 한다 — 슬롯의 ONNX_META manifest 에
    //   없는 클립을 재생하면 OOD 라 실기에서 낙상이다.
    if (cfg["motion_file_demo6"]) {
        std::filesystem::path demo6_file = cfg["motion_file_demo6"].as<std::string>();
        if (!demo6_file.is_absolute()) demo6_file = param::proj_dir / demo6_file;
        motion_demo6_ = std::make_shared<MotionLoader_>(demo6_file.string());
        motion_demo6 = motion_demo6_;
        demo6_path = demo6_file.string();
        spdlog::info("Loaded demo6 clip '{}' with duration {:.2f}s",
                     demo6_file.stem().string(), motion_demo6_->duration);
    }
    if(cfg["time_start"]) {
        float time_start = cfg["time_start"].as<float>();
        time_range_[0] = std::clamp(time_start, 0.0f, motion_->duration);
    } else {
        time_range_[0] = 0.0f;
    }
    if(cfg["time_end"]) {
        float time_end = cfg["time_end"].as<float>();
        time_range_[1] = std::clamp(time_end, 0.0f, motion_->duration);
    } else {
        time_range_[1] = motion_->duration;
    }
    std::string end_state = "Velocity";
    if (cfg["end_state"]) {
        end_state = cfg["end_state"].as<std::string>();
    }
    // mode-switch crossfade window (ticks @50Hz). Tune on hardware without recompiling: edit
    // config.yaml + restart g1_ctrl. Default 50 = 1.0s (0=off/instant, 25=0.5s).
    if (cfg["switch_blend_steps"]) {
        g_loco.switch_blend_steps = cfg["switch_blend_steps"].as<int>();
        spdlog::info("mode-switch crossfade window = {} ticks (~{:.2f}s @50Hz)",
                     g_loco.switch_blend_steps, g_loco.switch_blend_steps / 50.0f);
    }

    auto dcfg = YAML::LoadFile(policy_dir / "params" / "deploy.yaml");
    // 관절 목표 자르기 전역 스위치(config.yaml `safety.joint_target_clip`, 2026-12-24 기본 끔).
    //   슬롯의 `actions.JointPositionAction.clip`(L1 1차) 과 `safety.enable_pos_clamp`(L1 2차) 는 목표 q_des 를 기계 한계로
    //   자른다. 학습(mjlab)에는 이 자르기가 없어(토크-속도 포락만) 정책이 한계 밖 목표를 토크 명령처럼 쓴다 — 자르면
    //   학습과 다른 동작이 된다(쟁반 점프 상승 17 → 11 ~ 13 cm). Unitree 원본 G1 설정도 `clip: null`.
    //   끔 = 슬롯에 값이 있어도 자르지 않는다. 켬(true) = 슬롯 값대로(옛 동작).
    js_joint_target_clip_ = false;
    try {
        const YAML::Node gs = param::config["safety"];
        if (gs && gs.IsMap() && gs["joint_target_clip"]) js_joint_target_clip_ = gs["joint_target_clip"].as<bool>();
    } catch (const std::exception& e) { spdlog::warn("[safety] joint_target_clip parse err -> OFF: {}", e.what()); }
    if (!js_joint_target_clip_ && dcfg["actions"] && dcfg["actions"]["JointPositionAction"])
        dcfg["actions"]["JointPositionAction"]["clip"] = YAML::Node();   // Null = action manager 가 자르지 않는다
    spdlog::info("[safety] joint_target_clip {} (config.yaml safety.joint_target_clip)", js_joint_target_clip_ ? "ON" : "OFF");
    // 🔴 config 계약: 이 슬롯이 요구하는 C++ 기능을 이 바이너리가 아는가.
    //    yaml 파서는 «모르는 키를 그냥 지나친다» — 그래서 옛 바이너리로 새 슬롯을 돌리면
    //    에러 없이 옛 거동이 나온다(2026-08-26 gait table/cadence/turn_asym 이 그럴 뻔했다).
    //    obs 계약과 같은 자리에서 같은 방식으로 죽인다. requires: 가 없는 옛 슬롯은 통과.
    if (dcfg["requires"] && dcfg["requires"].IsSequence()) {
        std::vector<std::string> req;
        for (const auto& n : dcfg["requires"]) req.push_back(n.as<std::string>());
        const auto miss = g1_features::missing(req);
        if (!miss.empty()) {
            spdlog::critical("[deploy 계약] {}", g1_features::explain(miss, slot_name));
            die_startup();
        }
        std::string joined;
        for (const auto& f : req) joined += (joined.empty() ? "" : " ") + f;
        spdlog::info("[deploy 계약] 슬롯 '{}' 요구 기능 {}개 전부 지원: {}",
                     slot_name, req.size(), joined);
    } else {
        spdlog::info("[deploy 계약] 슬롯 '{}' 은 requires: 를 선언하지 않았다 (옛 슬롯 — 검사 생략)",
                     slot_name);
    }
    // 이 슬롯(ONNX)이 아는 모드. 없으면 계약 v1 = {1,2,3,4}.
    // 🔴 여기서는 «읽어 담기만» 한다 — 거는 것은 enter() 다. 이 클래스는 FSM 상태마다 하나씩
    //    만들어지므로(Mimic_Dance1_subject2 / Mimic_Masked) 생성자에서 전역에 걸면 나중에
    //    만들어진 쪽이 남의 집합을 조용히 덮어쓴다(g_build_clips 와 같은 함정).
    // 🔴 검증하고 죽인다 — requires: 와 같은 자리, 같은 방식(critical + die_startup). 이유 셋:
    //    ① n.as<int>() 는 오타(`modes: [1, 2, tree]`)에 YAML::TypedBadConversion 을 던지는데 이
    //       생성자는 CtrlFSM(YAML) -> main() 까지 catch 가 하나도 없다 = std::terminate/abort.
    //       조작자에겐 core dump 뿐이고 «어느 슬롯의 무슨 값이 틀렸나» 가 안 남는다.
    //    ② 폴백 모드가 빠진 목록(또는 `modes: []`)은 qd 안전 래치를 «영원히» 못 풀게 만든다 —
    //       force() 는 supports() 를 안 보지만 request() 는 보므로, 조작자가 키를 눌러도
    //       requested() 가 폴백으로 안 바뀐다 (rules/ADDING_A_MODE.md 함정 (a)).
    //    ③ 표에 없는 번호는 row() 가 조용히 첫 행으로 바꿔 «아는 모드» 인 척한다.
    if (dcfg["modes"]) {
        if (!dcfg["modes"].IsSequence()) {
            spdlog::critical("[mode] 슬롯 '{}' 의 deploy.yaml 에 modes: 가 목록이 아니다 — `modes: [1, 2, 3, 4]` 형식이어야 한다",
                             slot_name);
            die_startup();
        }
        std::vector<int> ms;
        for (const auto& n : dcfg["modes"]) {
            int m = 0;
            try {
                m = n.as<int>();
            } catch (const std::exception& e) {
                spdlog::critical("[mode] 슬롯 '{}' 의 modes: 에 정수가 아닌 값이 있다: '{}' ({})",
                                 slot_name, n.Scalar(), e.what());
                die_startup();
            }
            if (!mode_table::valid(m)) {
                spdlog::critical("[mode] 슬롯 '{}' 의 modes: 에 표에 없는 모드 {} 가 있다 (표는 1~{}, config/modes.yaml)",
                                 slot_name, m, mode_table::N_MODES);
                die_startup();
            }
            ms.push_back(m);
        }
        // 폴백 = 표의 첫 행. 그 행이 없는 «한 skill 슬롯» 은 첫 모드가 스스로 서는 명령(직립 버튼 mode5_cmd_live ·
        // 명령만으로 서서 걷기)을 가질 때만 받는다(ModeRuntime.h slot_fallback_mode, 2026-11-03 · 11-14).
        if (g1::slot_fallback_mode(ms) == 0) {
            spdlog::critical("[mode] 슬롯 '{}' 의 modes: 에 폴백 모드 {} 가 없고, 첫 모드도 스스로 서는 명령(자세 버튼·서서 걷기)이 없다 "
                             "— qd 안전 래치를 조작자가 풀 수 없다 (rules/ADDING_A_MODE.md 함정 (a))",
                             slot_name, G1_FALLBACK_MODE);
            die_startup();
        }
        slot_modes_ = ms;
    }
    fallback_mode_ = g1::slot_fallback_mode(slot_modes_);
    // mode5 버튼 표(기능 mode5_presets_cup). 담기만 하고 거는 것은 enter() — 위 modes: 와 같은 이유 · 같은 죽이는 방식.
    if (dcfg["mode5_presets"]) {
        std::string v;
        try { v = dcfg["mode5_presets"].as<std::string>(); } catch (const std::exception&) { v = "?"; }
        if (v != "cup" && v != "cupq" && v != "cupq125" && v != "default") {
            spdlog::critical("[m5] 슬롯 '{}' 의 deploy.yaml mode5_presets: '{}' 는 모르는 값 — default · cup · cupq · cupq125 중 하나", slot_name, v);
            die_startup();
        }
        bool req = false;
        if (dcfg["requires"] && dcfg["requires"].IsSequence())
            for (const auto& n : dcfg["requires"]) req = req || n.as<std::string>() == "mode5_presets_" + v;
        if (v != "default" && !req) {
            spdlog::critical("[m5] 슬롯 '{}' 은 mode5_presets: {} 인데 requires 에 mode5_presets_{} 이 없다 — 옛 바이너리가 기본 표로 "
                             "조용히 돌린다. deploy.yaml 의 requires 에 더할 것", slot_name, v, v);
            die_startup();
        }
        m5_cup_ = (v == "cup");
        m5_cupq_ = (v == "cupq");
        m5_cupq125_ = (v == "cupq125");
    }
    if (m5_cup_)
        spdlog::info("[m5] 슬롯 '{}' 버튼 표 = 컵 판(Mode5PresetsCup.h — 컵 팔 «닿지 마라» · 드러누움 유지 t_goal {} s 상한)",
                     slot_name, m5::PRESETS_CUP[m5::preset_by_key('n')].hold_t_goal_max);
    if (m5_cupq_)
        spdlog::info("[m5] 슬롯 '{}' 버튼 표 = 컵 네발 판(Mode5PresetsCupQ.h — 컵 판 + 네발 기기 x 유지 z_mask 0 · 상한 없음)", slot_name);
    if (m5_cupq125_)
        spdlog::info("[m5] 슬롯 '{}' 버튼 표 = 컵 네발 판 · 대기 {} s(Mode5PresetsCupQ125.h — 컵 네발 판 + x 유지 t_goal 상한)",
                     slot_name, m5::PRESETS_CUPQ125[m5::preset_by_key('x')].hold_t_goal_max);
    {
        std::string s; for (int m : slot_modes_) s += std::to_string(m) + " ";
        spdlog::info("[mode] {} (슬롯 '{}') 이 아는 모드: {}  — 거는 것은 enter()",
                     state_string, slot_name, s);
        if (fallback_mode_ != G1_FALLBACK_MODE && mode_table::row(fallback_mode_).mode5_cmd_live)
            spdlog::warn("[mode] 슬롯 '{}' 은 mode{} 가 없는 한 skill 슬롯 — 안전 폴백 = mode{} «{}» "
                         "(체류는 직립 버튼으로 시작 · qd_warn 은 직립 버튼, 직립 유지에 도착하면 풀린다)",
                         slot_name, G1_FALLBACK_MODE, fallback_mode_, m5::PRESETS[m5::ENTER_PRESET].name);
        else if (fallback_mode_ != G1_FALLBACK_MODE)
            spdlog::warn("[mode] 슬롯 '{}' 은 mode{} 가 없는 한 skill 슬롯 — 안전 폴백 = mode{} «{}» "
                         "(명령만으로 서서 걷는 모드 · 체류는 이 모드로 시작 · qd_warn 은 키 '{}')",
                         slot_name, G1_FALLBACK_MODE, fallback_mode_, mode_table::row(fallback_mode_).name,
                         mode_table::row(fallback_mode_).key);
    }
    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(
        dcfg,
        articulation
    );
    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "policy.onnx");
    // 🔴 obs 계약을 «모터가 돌기 전에» 대조한다. deploy.yaml 의 항 합이 ONNX 입력과 다르면
    //    act() 가 obs 버퍼를 ONNX 개수만큼 읽어 범위 밖을 건드리거나(작을 때) 조용히
    //    자른다(클 때) — 둘 다 에러 없이 「정책이 이상하다」로만 보인다. 여기서 죽인다.
    //    (lowcmd 인터록과 같은 방식으로 읽히는 메시지 + exit(1). 우회 플래그는 두지 않는다.)
    try {
        // deploy.yaml 이 선언한 항 목록을 그대로 넘긴다 (선언 순서 = obs 배치 순서).
        std::vector<isaaclab::ObsTermSpec> obs_terms;
        for (const auto& t : env->observation_manager->group_terms("obs"))
            obs_terms.push_back({t.name, t.train_name, t.dim(), t.history_length});
        // 🔴 «선언» 을 대조한다 — compute() 가 아니다. 여기는 State::enter() 이전이라
        //    motion 이 아직 안 붙었고, masked_joint_command 같은 항은 빈 벡터를 낸다.
        //    compute() 로 재면 1640 대신 1060 이 나와 멀쩡한 정책이 기동 거부된다
        //    (2026-08-26 sim2sim 에서 실제로 발생). 폭은 deploy.yaml 이 이미 선언하고
        //    있고 그것이 ONNX 와 맞는지가 이 검사의 질문이다. 실행 중 실제 크기는
        //    OrtRunner::act() 의 크기 가드가 매 스텝 따로 지킨다.
        std::unordered_map<std::string, std::vector<float>> declared;
        for (const auto& kv : env->observation_manager->declared_sizes())
            declared[kv.first] = std::vector<float>(kv.second);
        env->alg->verify_inputs(declared, obs_terms);
    } catch (const std::exception& e) {
        spdlog::critical("[obs contract] {}", e.what());
        spdlog::critical("  정책: {}", (policy_dir / "exported" / "policy.onnx").string());
        spdlog::critical("  계약: {}", (policy_dir / "params" / "deploy.yaml").string());
        die_startup();
    }
    // 이 슬롯이 계약 v2 미리보기 항을 선언했나. 담기만 하고 거는 것은 enter() (slot_modes_ 와 같은 이유).
    for (const auto& t : env->observation_manager->group_terms("obs"))
        if (t.name == "motion_preview_on" || t.name == "motion_preview_k1" || t.name == "motion_preview")
            obs_has_preview_ = true;
    spdlog::info("[obs contract] {} (슬롯 '{}') 클립 미리보기 항: {}", state_string, slot_name,
                 obs_has_preview_ ? "있음 (계약 v2 — 미리보기 모드의 클립은 골반 선·각속도가 필요)"
                                  : "없음 (미리보기를 계산하지 않는다)");
    // 🔴 미리보기 항을 선언한 슬롯이면 이 인스턴스의 모든 클립이 골반 선·각속도를 가져야 한다. 없으면
    //    mode4 미리보기가 0(=«해당 없음»)으로 나가 학습과 다른 입력이 된다. 여기서 죽인다 — 생성자는
    //    모터가 PD 에 물리기 «전» 이다. enter() 는 이미 gain 을 건 뒤라 거기서 _Exit 하면 lowcmd 가 끊긴다.
    //    (Mimic_Masked 인스턴스에선 enter() 가 짓는 클립 칸 g_clips 가 이 세 로더다. 선택 클립을 안 싣는 인스턴스
    //     (Mimic_Dance1_subject2)의 enter() 는 주 클립만 자기 것이고 나머지 칸은 정적 motion_light/motion_demo6 —
    //     마지막으로 그것을 실은 인스턴스의 로더 — 가 채운다. 그 칸의 미리보기는 정책 루프의 has_preview 가드가 0 으로 막는다.)
    // 🔴 슬롯 deploy.yaml 의 clips: — 클립 재생 모드가 고를 클립 목록(기능 clip_list, 2026-10-28). 경로 = 슬롯 params/ 기준.
    //    파일이 없거나 목록 모양이 틀리면 여기서(PD 를 걸기 전) 기동을 거부한다.
    std::vector<std::string> clip_list_paths;
    if (dcfg["clips"]) {
        if (!dcfg["clips"].IsSequence()) {
            spdlog::critical("[clip] 슬롯 '{}' 의 deploy.yaml 에 clips: 가 목록이 아니다", slot_name);
            die_startup();
        }
        for (const auto& n : dcfg["clips"]) {
            std::filesystem::path p = n.as<std::string>();
            if (!p.is_absolute()) p = policy_dir / "params" / p;
            if (!std::filesystem::exists(p)) {
                spdlog::critical("[clip] 슬롯 '{}' 의 clips: 파일이 없다 — {}", slot_name, p.string());
                die_startup();
            }
            clip_list_.push_back(std::make_shared<MotionLoader_>(p.string()));
            clip_list_names_.push_back(p.stem().string());
            clip_list_paths.push_back(p.string());
        }
        spdlog::info("[clip] 슬롯 '{}' clips: {} 개 — 클립 칸 «demo6» 뒤에 이 순서로", slot_name, clip_list_.size());
    }
    // 명령 줄(다듬기 + 미리보기 지연, CmdLine.h) — 슬롯이 cmd_line: 을 선언했을 때만. 관측 항 cmd_preview 와 짝이다:
    // 항만 있고 지연이 없으면 정책이 «미리» 본 명령이 곧바로 실행되고, 지연만 있고 항이 없으면 조작만 늦어진다.
    // 둘 다 학습과 다른 입력이라 여기서 죽인다(생성자 = 모터가 PD 에 물리기 전).
    {
        bool obs_cmd_preview = false;
        for (const auto& t : env->observation_manager->group_terms("obs"))
            if (t.name == "cmd_preview") obs_cmd_preview = true;
        const YAML::Node cl = dcfg["cmd_line"];
        if (cl && !cl.IsNull()) {
            try {
                if (!cl.IsMap()) throw std::runtime_error("cmd_line: 은 맵이어야 한다");
                auto limits = [&](const char* key, g1::cmd_line::Limits& out) {
                    if (!cl[key]) return;
                    const auto v = cl[key].as<std::vector<float>>();
                    if (v.size() != 2 || !(v[0] > 0.f) || !(v[1] > 0.f))
                        throw std::runtime_error(std::string("cmd_line.") + key + " 는 양수 둘 [a_max, j_max]");
                    out = {v[0], v[1]};
                };
                limits("filter_lin", cmd_line_cfg_.lin);
                limits("filter_wz", cmd_line_cfg_.wz);
                if (cl["preview_steps"]) cmd_line_cfg_.delay_steps = cl["preview_steps"].as<int>();
                if (cmd_line_cfg_.delay_steps < 0 || cmd_line_cfg_.delay_steps > 250)
                    throw std::runtime_error("cmd_line.preview_steps 는 0 ~ 250 틱");
            } catch (const std::exception& e) {
                spdlog::critical("[cmd_line] 슬롯 '{}' 의 cmd_line: 을 읽지 못했다 — {}", slot_name, e.what());
                die_startup();
            }
        }
        if (obs_cmd_preview != (cmd_line_cfg_.delay_steps > 0)) {
            spdlog::critical("[cmd_line] 슬롯 '{}': 관측 항 cmd_preview({}) 와 cmd_line.preview_steps({}) 가 짝이 아니다 — "
                             "미리보기 정책은 둘 다 있어야 한다", slot_name, obs_cmd_preview ? "있음" : "없음",
                             cmd_line_cfg_.delay_steps);
            die_startup();
        }
        if (cmd_line_cfg_.on())
            spdlog::info("[cmd_line] {} (슬롯 '{}') 다듬기 선속도 a {:.2f} · j {:.2f} · wz {} · 미리보기 지연 {} 틱 "
                         "(slew 1.5 대신 이 줄, 이 슬롯의 모든 모드에)", state_string, slot_name,
                         cmd_line_cfg_.lin.a_max, cmd_line_cfg_.lin.j_max,
                         cmd_line_cfg_.wz.on() ? fmt::format("a {:.2f} · j {:.2f}", cmd_line_cfg_.wz.a_max, cmd_line_cfg_.wz.j_max)
                                               : std::string("통과"),
                         cmd_line_cfg_.delay_steps);
        else
            spdlog::info("[cmd_line] {} (슬롯 '{}') 없음 — 명령 필터는 slew 1.5 (CmdSlew.h)", state_string, slot_name);
    }
    if (obs_has_preview_) {
        auto need_preview = [&](const std::shared_ptr<MotionLoader_>& l, const char* name, const std::string& path) {
            if (!l || l->has_preview) return;
            spdlog::critical("[obs contract] 슬롯 '{}' 은 클립 미리보기 항을 선언했는데 클립 «{}» ({}) 에 "
                             "body_lin_vel_w·body_ang_vel_w 가 없다(또는 모양이 다르다) — 기동을 거부한다",
                             slot_name, name, path);
            die_startup();
        };
        need_preview(motion_, "primary", motion_file.string());
        need_preview(motion_light_, "light", light_path);
        need_preview(motion_demo6_, "demo6", demo6_path);
        for (size_t i = 0; i < clip_list_.size(); ++i)
            need_preview(clip_list_[i], clip_list_names_[i].c_str(), clip_list_paths[i]);
    }
    load_safety_cfg(dcfg["safety"]);   // fail-safe: 없거나/이상하면 전부 비활성 (아래 정의)
    load_gait_cfg(dcfg["gait"]);       // fail-safe: 없으면 종전 quintic 기본값 유지 (아래 정의)
    g_load_footz_src();                // 🔬 진단 A/B (env G1_FOOTZ_SRC): ref | gen | ramp
    spdlog::info("[cmd] base_vel 명령 필터 = 선형 slew (vx·vy {} m/s² · wz {} rad/s²)",
                 g1::cmd_slew::RATE_V, g1::cmd_slew::RATE_W);

    const auto & joy = FSMState::lowstate->joystick;
    // end_state가 자기자신이면(=masked/teleop) 클립 끝이 무의미 → 타임아웃 체크 미등록 = 무한 실행.
    // (Dance1 등 데모 clip은 end_state 기본값 "Velocity" != 자기이름 → 등록되어 1회 재생 후 복귀 유지.)
    if (end_state != state_string) {
        this->registered_checks.emplace_back(
            std::make_pair(
                [&]()->bool{ return (env->episode_length * env->step_dt) > time_range_[1]; }, // time out
                FSMStringMap.right.at(end_state)
            )
        );
    }
    this->registered_checks.emplace_back(
        std::make_pair(
            [this]()->bool{ // bad orientation
                // 판정은 bad_orientation() 단일 출처. tilt 는 로그·최댓값 기록용으로만 다시 구한다.
                const auto & g = env->robot->data.projected_gravity_b;
                const float tilt_deg = std::acos(std::clamp(-g[2], -1.0f, 1.0f)) * 57.29578f;
                if (tilt_deg > mon_tilt_max_deg_) mon_tilt_max_deg_ = tilt_deg;
                // GroundCapable 모드는 관문이 열렸을 때만 판정한다(SafetyPolicy.h — 클립 재생 = 클립 골반 기울기 < 57.3°,
                // mode5 = «명령 직립 ∧ 최근 1 s 에 섰음») — 관문은 정책 스레드가 매 틱 계산해 orient_gate_ 에 둔다.
                // UprightOnly 는 종전 그대로(항상 판정).
                // 한계는 SafetyPolicy.h 의 ORIENT_TRIP_RAD(1.0 rad) — «섰음» 기억이 같은 한계를 쓴다.
                const bool trip = isaaclab::mdp::bad_orientation(env.get(), g1::safety::ORIENT_TRIP_RAD) && orient_gate_.load();
                if (trip && !mon_exit_reason_) {
                    mon_exit_reason_ = "bad_orientation";
                    spdlog::warn("[safety] bad_orientation TRIPPED  tilt={:.1f}deg (limit 57.3) -> Passive", tilt_deg);
                    g1::SafetyLog::shared().event("bad_orientation", -1, "", tilt_deg, 57.3f, "-> Passive");
                }
                return trip;
            },
            FSMStringMap.right.at("Passive")
        )
    );
    this->registered_checks.emplace_back(
        std::make_pair(
            [this]()->bool{ // qd crit -> Passive
                const bool trip = js_enable_qd_guard_ && js_qd_crit_latched_.load();
                if (trip && !mon_exit_reason_) mon_exit_reason_ = "qd_crit";
                return trip;
            },
            FSMStringMap.right.at("Passive")
        )
    );
    this->registered_checks.emplace_back(
        std::make_pair(
            [this]()->bool{ // 바닥 자세 qd_warn -> Passive
                const bool trip = js_lowpose_passive_.load();
                if (trip && !mon_exit_reason_) mon_exit_reason_ = "qd_warn_lowpose";   // 체류 요약이 «operator» 로 적지 않게
                return trip;
            },
            FSMStringMap.right.at("Passive")
        )
    );
#if G1_HAVE_ARCADE
    if (state_string == "Mimic_Masked" &&
        g1::arcade_gate::arcade_request(std::getenv("G1_ARCADE")) == g1::arcade_gate::Request::On)
        arcade_open_();   // PD 를 걸기 «전»(여기서 죽어도 lowcmd 가 끊기지 않는다)
#endif
}

// deploy 관절 순서 29 (legL/legR/waist/armL/armR) — 로그를 사람이 읽게 하기 위한 이름표.
static const char* const G1_JOINT_NAME[29] = {
    "L_hip_pitch","L_hip_roll","L_hip_yaw","L_knee","L_ank_pitch","L_ank_roll",
    "R_hip_pitch","R_hip_roll","R_hip_yaw","R_knee","R_ank_pitch","R_ank_roll",
    "waist_yaw","waist_roll","waist_pitch",
    "L_sho_pitch","L_sho_roll","L_sho_yaw","L_elbow","L_wri_roll","L_wri_pitch","L_wri_yaw",
    "R_sho_pitch","R_sho_roll","R_sho_yaw","R_elbow","R_wri_roll","R_wri_pitch","R_wri_yaw"};
static inline const char* jname(int i) { return (i >= 0 && i < 29) ? G1_JOINT_NAME[i] : "?"; }

// 안전층이 값을 깎았는지 전/후 비교로 집계. NaN 이면 fabs(NaN)>mx 가 false 라 조용히 건너뛴다.
static inline void mon_track(const float* pre, const float* post, int n,
                             uint32_t& ticks, float& max_d, int& max_j) {
    float mx = 0.0f; int mj = -1;
    for (int i = 0; i < n; ++i) { float d = std::fabs(post[i] - pre[i]); if (d > mx) { mx = d; mj = i; } }
    if (mj >= 0) { ++ticks; if (mx > max_d) { max_d = mx; max_j = mj; } }
}

void State_Mimic::mon_reset()
{
    mon_clamp_ticks_ = mon_rate_ticks_ = 0;
    mon_nan_hold_ticks_ = 0;
    mon_clamp_max_ = mon_rate_max_ = mon_qd_max_ = mon_tilt_max_deg_ = 0.0f;
    mon_clamp_joint_ = mon_rate_joint_ = mon_qd_joint_ = -1;
    mon_exit_reason_ = nullptr;
}

// 체류 요약 — 실기 발산은 0.2s 라 눈으로 못 본다. 나간 뒤 이 한 덩어리가 유일한 증거다.
void State_Mimic::mon_log_summary()
{
    const float dwell = env->episode_length * env->step_dt;
    spdlog::info("[Mimic_Masked] 체류 {:.1f}s, 최종 mode{}, 종료사유 {}",
                 dwell, g_mode.mode(), mon_exit_reason_ ? mon_exit_reason_ : "operator");
#if G1_HAVE_ARCADE
    if (g_arc_owner == this && g_arc->refused()) {   // 이번 체류는 측정 비유한으로 거부됨 — core 는 시작하지 않았다(지난 체류 값을 찍지 않는다)
        spdlog::info("  arcade     : 이번 체류 거부됨(측정 관절각 비유한) — 정책 틱 0");
    } else
    if (g_arc_owner == this) {   // 아케이드 경로 — 위 «최종 mode» 는 g1_ctrl 모드 표(안 씀). core 쪽 마지막 상태(정책 스레드 join 뒤라 읽어도 된다)
        const auto& roles = g_arc->host().role_names();
        const int r = g_arc->host().info().role;
        spdlog::info("  arcade     : 최종 role {} (core mode{}) · 정책 틱 {} · tick_us 최대 {} µs",
                     (r >= 0 && r < (int)roles.size()) ? roles[r] : std::string("?"), g_arc->host().info().mode,
                     g_arc->host().ticks(), g_arc->host().max_tick_us());
        if (g_arc->dropped_event_count() > 0)   // 정책 스레드 계수 — join 뒤라 읽어도 된다
            spdlog::info("  arcade     : 실기에서 안 먹는 이벤트 0x{:x} 버림 (이 체류 {} 회)", g_arc->dropped_event_bits(),
                         g_arc->dropped_event_count());
    }
#endif
    if (mon_clamp_joint_ >= 0)
        spdlog::info("  pos_clamp  : {} tick (최대 {:.4f} rad 삭감 @ {} {})",
                     mon_clamp_ticks_, mon_clamp_max_, mon_clamp_joint_, jname(mon_clamp_joint_));
    else
        spdlog::info("  pos_clamp  : {} tick ({})", mon_clamp_ticks_, js_enable_pos_clamp_ ? "무개입" : "OFF");
    if (mon_rate_joint_ >= 0)
        spdlog::info("  rate_limit : {} tick (최대 {:.4f} rad 삭감 @ {} {})",
                     mon_rate_ticks_, mon_rate_max_, mon_rate_joint_, jname(mon_rate_joint_));
    else
        spdlog::info("  rate_limit : {} tick ({})", mon_rate_ticks_, js_enable_rate_limit_ ? "무개입" : "OFF");
    spdlog::info("  nan_hold   : {} tick (출력 NaN/Inf 를 직전값으로 홀드, 항상 ON)", mon_nan_hold_ticks_);
    spdlog::info("  |qd| 최대  : {:.2f} rad/s @ {} {}   (warn {:.1f} / crit {:.1f}, guard {})",
                 mon_qd_max_, mon_qd_joint_, jname(mon_qd_joint_),
                 js_qd_warn_, js_qd_crit_, js_enable_qd_guard_ ? "ON" : "OFF");
    spdlog::info("  기울기 최대: {:.1f} deg  (limit 57.3)", mon_tilt_max_deg_);
}

// deploy.yaml의 safety 블록 로드 (fail-safe): 블록이 없거나, pos_min/pos_max 길이가 29가 아니거나,
// 파싱 중 예외가 나면 무조건 clamp 비활성. 절대 예외를 밖으로 던지지 않고, 절대 0으로 clamp하지 않는다.
void State_Mimic::load_safety_cfg(const YAML::Node& s)
{
    js_enable_pos_clamp_ = false;
    if (!s || !s.IsMap()) { spdlog::warn("[safety] no safety block -> disabled"); return; }
    try {
        auto lo = s["pos_min"].as<std::vector<float>>();
        auto hi = s["pos_max"].as<std::vector<float>>();
        if (lo.size()!=29 || hi.size()!=29) { spdlog::warn("[safety] pos_min/max len!=29 -> clamp disabled"); return; }
        for (int i=0;i<29;++i){ js_pos_lo_[i]=lo[i]; js_pos_hi_[i]=hi[i]; }
        // std::clamp(v,lo,hi)는 lo>hi면 UB -> per-joint 순서 검증 없이는 무장 금지 (config 오타 방어).
        for (int i=0;i<29;++i) {
            if (js_pos_lo_[i] >= js_pos_hi_[i]) {
                spdlog::warn("[safety] pos_min[{}]>=pos_max[{}] -> clamp disabled", i, i);
                js_enable_pos_clamp_ = false;
                return;
            }
        }
        js_enable_pos_clamp_ = js_joint_target_clip_ && s["enable_pos_clamp"] && s["enable_pos_clamp"].as<bool>();
        spdlog::info("[safety] pos_clamp {} (mechanical limits loaded{})", js_enable_pos_clamp_?"ON":"OFF",
                     js_joint_target_clip_ ? "" : " · 전역 joint_target_clip OFF");
    } catch (const std::exception& e) {
        js_enable_pos_clamp_ = false;
        spdlog::warn("[safety] parse error -> clamp disabled: {}", e.what());
    }

    // L2: 속도 rate-limit용 vel_max 파싱 (fail-safe). 없거나/0이하/파싱 오류 -> 비활성.
    js_enable_rate_limit_ = false;
    // 스칼라(전 관절 공통) 또는 29개 리스트(관절별). 그 외 길이는 파싱 오류 = 비활성.
    //   2026-09-09: 관절별 = 하드웨어 최고속도의 90 %. 스칼라 15 는 hip pitch(hw 32)를 무릎(hw 20)
    //   값에 묶어 러닝 명령을 11~25 % 잘랐다 (260907 판독). 관절별 리스트는 «safety_per_joint» 기능이
    //   있는 바이너리만 읽는다 — 옛 바이너리는 리스트를 float 로 못 읽고 층을 «조용히 끄므로» requires 로 거부.
    auto read_per_joint = [&](const char* key, std::array<float,29>& out) -> bool {
        if (!s[key]) return false;
        std::vector<float> v;
        if (s[key].IsSequence()) for (const auto& e : s[key]) v.push_back(e.as<float>());
        else v.push_back(s[key].as<float>());
        return js_expand_per_joint(v.data(), (int)v.size(), out.data(), 29);
    };
    try {
        const bool have = read_per_joint("vel_max", js_vel_max_v_);
        float vmin = 0.f, vmaxv = 0.f;
        if (have) { vmin = *std::min_element(js_vel_max_v_.begin(), js_vel_max_v_.end());
                    vmaxv = *std::max_element(js_vel_max_v_.begin(), js_vel_max_v_.end()); }
        // run()은 CtrlFSM에서 1kHz로 호출된다(정책 step_dt=0.02는 policy_thread 전용). js_rate_limit이
        // 매 FSM tick 적용되므로 dt = 1kHz tick = 0.001. (max_step=vel_max*0.001 -> effective cap = vel_max rad/s;
        // 20ms 정책창당 최대 20*vel_max*0.001 = vel_max*0.02 이동.)
        const float dt = 0.001f;   // CtrlFSM run() tick (1kHz), NOT the 50Hz policy step_dt
        if (have && vmin > 0.0f) {
            for (int i=0;i<29;++i) js_max_step_[i] = js_vel_max_v_[i] * dt;
            js_enable_rate_limit_ = s["enable_rate_limit"] && s["enable_rate_limit"].as<bool>();
        }
        if (vmin == vmaxv)
            spdlog::info("[safety] rate_limit {} (vel_max={} rad/s)", js_enable_rate_limit_?"ON":"OFF", vmin);
        else
            spdlog::info("[safety] rate_limit {} (vel_max={}~{} rad/s 관절별: hip_pitch {} knee {} ankle_pitch {})",
                         js_enable_rate_limit_?"ON":"OFF", vmin, vmaxv, js_vel_max_v_[0], js_vel_max_v_[3], js_vel_max_v_[4]);
    } catch (const std::exception& e) {
        js_enable_rate_limit_ = false;
        spdlog::warn("[safety] rate parse err: {}", e.what());
    }

    // L3: 측정 qd 폭주 가드 파싱 (fail-safe). warn>0 이고 crit>warn 이어야 무장, 그 외엔 비활성.
    js_enable_qd_guard_ = false;
    try {
        const bool hw = read_per_joint("qd_warn", js_qd_warn_v_);
        const bool hc = read_per_joint("qd_crit", js_qd_crit_v_);
        js_over_ticks_ = s["over_ticks"] ? s["over_ticks"].as<int>() : 5;
        if (js_over_ticks_ < 1) js_over_ticks_ = 1;
        // 무장 조건: 모든 관절에서 warn>0 이고 crit>warn. 하나라도 어긋나면 비활성(fail-safe).
        bool ok = hw && hc;
        for (int i=0; ok && i<29; ++i) ok = (js_qd_warn_v_[i] > 0.f) && (js_qd_crit_v_[i] > js_qd_warn_v_[i]);
        js_qd_warn_ = ok ? *std::min_element(js_qd_warn_v_.begin(), js_qd_warn_v_.end()) : 0.f;
        js_qd_crit_ = ok ? *std::min_element(js_qd_crit_v_.begin(), js_qd_crit_v_.end()) : 0.f;
        if (ok) js_enable_qd_guard_ = s["enable_qd_guard"] && s["enable_qd_guard"].as<bool>();
        const float cmax = ok ? *std::max_element(js_qd_crit_v_.begin(), js_qd_crit_v_.end()) : 0.f;
        if (js_qd_crit_ == cmax)
            spdlog::info("[safety] qd_guard {} (warn={} crit={} rad/s, over_ticks={})",
                         js_enable_qd_guard_?"ON":"OFF", js_qd_warn_, js_qd_crit_, js_over_ticks_);
        else
            spdlog::info("[safety] qd_guard {} (warn={} crit={}~{} rad/s 관절별: hip_pitch {} knee {} ankle_pitch {}, over_ticks={})",
                         js_enable_qd_guard_?"ON":"OFF", js_qd_warn_, js_qd_crit_, cmax,
                         js_qd_crit_v_[0], js_qd_crit_v_[3], js_qd_crit_v_[4], js_over_ticks_);
        // 사다리 검사(관절별): warn < vel_max < crit. 어긋나도 끄진 않지만 기동 로그에 남긴다.
        if (ok && js_enable_rate_limit_)
            for (int i=0;i<29;++i)
                if (!(js_qd_warn_v_[i] < js_vel_max_v_[i] && js_vel_max_v_[i] < js_qd_crit_v_[i]))
                    spdlog::warn("[safety] 사다리 어긋남 @ {} {}: warn {} < vel_max {} < crit {} 이 아니다",
                                 i, jname(i), js_qd_warn_v_[i], js_vel_max_v_[i], js_qd_crit_v_[i]);
    } catch (const std::exception& e) {
        js_enable_qd_guard_ = false;
        spdlog::warn("[safety] qd parse err: {}", e.what());
    }
}

// deploy.yaml의 gait 블록 로드 (fail-safe): 없거나 파싱이 실패하면 손대지 않는다 →
// MaskedLocoController 의 기본값(전 모드 quintic / height_scale 1.0 / deadzone 없음)이 남아
// 종전 거동이 그대로 유지된다.
//
// ⚠ 왜 모드별인가: 배포 ONNX 의 head 는 각각 다른 시점에 학습돼 foot_z 생성 조건이 다르다
//    (ONNX_META.json 의 mode{N}_ckpt ↔ 그 시점 stage4_mode{N}_env_cfg.py 의 FOOT_GEN).
//    하나로 통일하면 반드시 어느 head 하나가 학습과 다른 발-z 명령을 받는다. 이 값은 weights
//    에 안 남는 런타임 스칼라라 config 로 받는 수밖에 없고, 정책과 같이 다니도록 policy 쪽
//    deploy.yaml 에 둔다(config.yaml 아님).
// ⚠ g_loco 는 파일 전역이고 State_Mimic 은 두 번 만들어진다(mimic=dance / mimic_masked).
//    그래서 «블록이 없으면 손대지 않는다» 가 중요하다 — gait 블록이 없는 dance 쪽 생성자가
//    나중에 돌아도 mimic_masked 가 실은 값을 지우지 않는다. 두 정책이 서로 다른 gait 블록을
//    갖게 되면 그때는 생성 순서가 승자를 정하므로, 그 시점에 모드표를 인스턴스로 옮길 것.
void State_Mimic::load_gait_cfg(const YAML::Node& g)
{
    if (!g || !g.IsMap()) { spdlog::warn("[gait] no gait block -> 전 모드 quintic 기본값 유지"); return; }
    try {
        if (g["walk_max"]) g_loco.walk_max = g["walk_max"].as<float>();
        if (g["run_min"])  g_loco.run_min  = g["run_min"].as<float>();
        // 정착 파라미터 — 파이썬도 이 둘은 스칼라, settle_steps 만 모드별.
        if (g["settle_eff"])   g_loco.settle_eff   = g["settle_eff"].as<float>();
        if (g["settle_phase"]) g_loco.settle_phase = g["settle_phase"].as<float>();
        for (int m = 1; m <= mode_table::N_MODES; ++m) {
            const YAML::Node n = g[mode_table::row(m).gait_key];
            if (!n || !n.IsMap()) continue;
            auto& mg = g_loco.mode_gait[m];
            const std::string src = n["source"] ? n["source"].as<std::string>() : "quintic";
            mg.lut = (src == "lut");
            // 표 판번호 — 이 head 가 «어느 시점의 구운 표» 로 학습됐나. 미지정 = 1 = 종전 배포 표.
            if (n["table"])     mg.table     = n["table"].as<int>();
            if (n["cadence"])   mg.cadence   = n["cadence"].as<float>();
            if (n["turn_asym"]) mg.turn_asym = n["turn_asym"].as<bool>();
            if (n["settle_steps"]) mg.settle_steps = n["settle_steps"].as<int>();
            if (n["min_swing"])    mg.min_swing    = n["min_swing"].as<float>();
            if (mg.table != 1 && mg.table != 2) {
                spdlog::warn("[gait] mode{}: table={} 은 없는 판번호 -> 1 로 되돌린다", m, mg.table);
                mg.table = 1;
            }
            // LUT 은 표가 stance 높이를 갖고 있다 — 파이썬도 foot_source=="lut" 이면
            // stance_z 를 gait_lut.STANCE_Z 로 덮어쓴다. 같은 순서로 덮고, yaml 이 명시하면 그것이 이긴다.
            // 🔴 «그 모드의 표» 의 stance 다. V1 6.6877 cm ↔ V2 3.5000 cm 로 3.2 cm 차이가 나므로
            //    표를 골라 놓고 stance 를 안 따라가면 발-z obs 가 통째로 어긋난다.
            if (mg.lut) mg.stance_z = MaskedLocoController::table_of(mg).stance_z;
            if (n["stance_z"])       mg.stance_z       = n["stance_z"].as<float>();
            if (n["height_scale"])   mg.height_scale   = n["height_scale"].as<float>();
            if (n["stand_deadzone"]) mg.stand_deadzone = n["stand_deadzone"].as<float>();
            spdlog::info("[gait] mode{}: source={} table=V{} cadence={:.3f} asym={} settle={} "
                         "min_swing={:.3f} height_scale={:.2f} stance_z={:.5f} deadzone={:.2f}",
                         m, mg.lut ? "lut" : "quintic", mg.table, mg.cadence,
                         mg.turn_asym ? "on" : "off", mg.settle_steps, mg.min_swing,
                         mg.height_scale, mg.stance_z, mg.stand_deadzone);
        }
        spdlog::info("[gait] walk_max={:.2f} run_min={:.2f} (lut gait 히스테리시스)",
                     g_loco.walk_max, g_loco.run_min);
    } catch (const std::exception& e) {
        spdlog::warn("[gait] parse error -> 남은 값 그대로 사용: {}", e.what());
    }
}

// ── G1_OBS_CSV 칸 채우기 (정책 스레드 전용) — 원본이 방금 쓴 값을 «그대로» 옮긴다(재계산 없음) ──
// obs 를 만든 상태 = robot->data (env->step() · env->reset() 안 robot->update 직후)
template <class Data>
static void od_copy_state(g1::ObsDumpRow& r, const Data& d)
{
    const int n = std::min<int>(g1::ObsDumpRow::NJ, static_cast<int>(d.joint_pos.size()));
    for (int i = 0; i < n; ++i) { r.q[i] = d.joint_pos[i]; r.dq[i] = d.joint_vel[i]; }
    r.quat[0] = d.root_quat_w.w(); r.quat[1] = d.root_quat_w.x();
    r.quat[2] = d.root_quat_w.y(); r.quat[3] = d.root_quat_w.z();
    for (int i = 0; i < 3; ++i) { r.gyro[i] = d.root_ang_vel_b[i]; r.pg[i] = d.projected_gravity_b[i]; }
}
// 루프 첫머리 robot->update() 직후(z_fk · 기울기 · mode5 도착 판정이 본 상태) — env->step() 이 다시 읽으면 덮이므로 그 자리에서
template <class Data>
static void od_copy_first_read(g1::ObsDumpRow& r, const Data& d)
{
    const int n = std::min<int>(g1::ObsDumpRow::NJ, static_cast<int>(d.joint_pos.size()));
    for (int i = 0; i < n; ++i) r.q1[i] = d.joint_pos[i];
    r.quat1[0] = d.root_quat_w.w(); r.quat1[1] = d.root_quat_w.x();
    r.quat1[2] = d.root_quat_w.y(); r.quat1[3] = d.root_quat_w.z();
    for (int i = 0; i < 3; ++i) r.g1[i] = d.projected_gravity_b[i];
}
static void od_mode_now(g1::ObsDumpRow& r)
{
    r.mode = g_mode.mode();
    r.mode_req = g_mode.requested();
    r.clip = g_mode.clip_id();
    r.init_quat[0] = init_quat.w(); r.init_quat[1] = init_quat.x();
    r.init_quat[2] = init_quat.y(); r.init_quat[3] = init_quat.z();
}
static void od_m5_now(g1::ObsDumpRow& r)
{
    r.preset = g_m5.preset();
    r.m5_hold = g_m5.holding() ? 1 : 0;
}
static void od_cmd_now(g1::ObsDumpRow& r)
{
    r.kb[0] = g_kb_vx; r.kb[1] = g_kb_vy; r.kb[2] = g_kb_wz;
    r.gui_seq = static_cast<int32_t>(g_gui_poll.last_seq);
    r.vr = (State_Mimic::motion && State_Mimic::motion->vr_override) ? 1 : 0;
}

// ── 상태 칸 /dev/shm/g1_masked_status (MaskedStatus.h, 기본 켬) — 정책 틱마다 한 줄 ─────────────────────────────────────────
// 칸마다 «원본이 이 틱에 쓰거나 본 값» 을 그대로 옮긴다(재계산 없음) — 칸과 원본의 대응은 여기 한 곳. 정책 스레드 전용
// (exit() 의 마지막 줄은 정책 스레드 join 뒤 FSM 스레드 — join 이 순서를 맺는다).
static uint32_t g_status_tick = 0;            // 쓴 줄 수(프로세스 전체) — 정책 틱마다 +1 (받는 쪽의 «살아 있나» 계측기)
static uint32_t g_status_m5_arrive_seq = 0;   // mode5 도착 선언(holding 이 켜지는 에지) 수 — 정책 루프의 «[m5] 도착» 로그와 같은 에지
static MaskedStatus g_status_frame(int active_mode, int fsm_state, int32_t safety)
{
    MaskedStatus s{};
    s.tick            = g_status_tick;
    s.active_mode     = active_mode;
    s.last_req_mode   = g_status_req.last_req_mode;      // 요청이 들어온 문(g_request_mode · 채널 관문 · 자세 버튼)이 적은 것
    s.last_req_result = g_status_req.last_req_result;
    s.refusal_code    = g_status_req.refusal_code;
    s.refused_mode    = g_status_req.refused_mode;
    s.m5_preset       = g_m5.preset() + 1;               // 드라이버의 지금 자세(−1 = 없음) → 0 없음 · 1..N(GuiCtrl 번호). 누가 눌렀든
                                                         // (GUI·키 · mode5 진입의 자동 «직립» · qd_warn 강제) 드라이버 상태 그대로
    s.m5_arrived      = g_m5.holding() ? 1 : 0;          // 드라이버의 도착 선언 — 이탈 조건·qd_warn 해제가 보는 hold 와 같은 상태
    s.m5_arrive_seq   = g_status_m5_arrive_seq;
    s.safety          = safety;
    s.fsm_state       = fsm_state;
    s.gui_seq_applied = g_gui_poll.last_seq;
    s.relay_stale     = gui_relay_stale(g_gui_poll) ? 1 : 0;
    s.z_fk            = g_z_fk;                          // 이 틱 첫머리 값 — 이 틱의 모드 이탈·진입 판정(g_exit_ctx)이 본 그 값
    s.tilt_deg        = g_tilt.value();
    s.vx_cmd          = g_loco.base_vel[0];              // base_vel_command 관측의 원천(봉투 → slew → 모드 마스크 뒤)
    s.vy_cmd          = g_loco.base_vel[1];
    s.wz_cmd          = g_loco.base_vel[2];
    return s;
}

// G1_OBS_CSV 가 있을 때만(기본 꺼짐) — 덤프를 열고(멱등), 이 인스턴스의 env->alg 를 기록 감싸개로 한 번 감싸고,
// 체류 시작을 표시한다. 반환 = 이 체류가 기록하나. FSM 스레드(enter) — 정책 스레드가 없을 때다.
bool State_Mimic::obs_dump_enter_()
{
    const char* path = std::getenv("G1_OBS_CSV");
    if (!path || !*path) return false;
    const double t_enter_abs = g1::ObsDump::now();   // 열기 «전» — 열기·감싸기 비용이 덤프에 보이게(t_gain − t_enter)
    if (!obs_dump_wrapped_) {
        g1::ObsDump::Meta& m = obs_dump_meta_;
        m.slot = slot_name_;
        m.state = getStateString();
        m.network = g_network_iface;
        m.commit = g1::build_commit();
        m.dirty = g1::build_dirty();
        m.groups.clear();
        for (const auto& kv : env->observation_manager->declared_sizes())
            m.groups.emplace_back(kv.first, static_cast<int>(kv.second));
        std::sort(m.groups.begin(), m.groups.end());   // ONNX 입력 이름 순 — 그룹이 하나면 "obs" 하나
        if (const auto* ort = dynamic_cast<const isaaclab::OrtRunner*>(env->alg.get())) {
            m.obs_contract = ort->obs_contract();
            m.obs_contract_version = ort->obs_contract_version();
        }
        m.obs_terms.clear();
        for (const auto& t : env->observation_manager->group_terms("obs"))
            m.obs_terms += (m.obs_terms.empty() ? "" : ",") + t.name + ":" + t.train_name + ":" +
                           std::to_string(t.dim()) + ":" + std::to_string(t.history_length);
    }
    if (!g1::ObsDump::shared().open_from_env("G1_OBS_CSV", obs_dump_meta_)) return false;
    if (!obs_dump_wrapped_) {
        // ⚠ isaaclab::Algorithms(🅑 algorithms.h)에는 가상 소멸자가 없다 — env->alg(unique_ptr<Algorithms>)가 이 감싸개를
        //    지우면 ObsDumpAlg·안의 OrtRunner 소멸자가 안 불리는 UB 다(감싸지 않은 OrtRunner 도 같은 UB 가 원래 있다).
        //    지금은 env 가 프로세스 끝까지 살아 지워지지 않는다. 🅑 는 고치지 않는다(6대 공용) — env->alg 를 지우거나 바꾸는
        //    코드를 더하면 여기를 먼저 볼 것.
        // ⚠ 감싼 뒤엔 dynamic_cast<OrtRunner*>(env->alg.get()) 가 nullptr 이다. 지금 그것을 쓰는 곳은 위 머리 짓기 하나
        //    (감싸기 «전» 에 한 번, obs_dump_meta_ 에 남긴다)뿐 — OrtRunner 가 필요한 코드를 더하면 감싸개를 풀어 볼 것.
        env->alg = std::make_unique<ObsDumpAlg>(std::move(env->alg), obs_dump_meta_.groups);
        obs_dump_wrapped_ = true;
        spdlog::warn("[obs_dump] G1_OBS_CSV={} — {} (슬롯 '{}', obs {} 칸) 정책 틱마다 obs·원출력·q_des 를 기록한다 "
                     "(P1 대조 계측, 커밋 {}{})", path, getStateString(), slot_name_,
                     g1::ObsDump::shared().n_obs(), obs_dump_meta_.commit, obs_dump_meta_.dirty == 1 ? " +변경" : "");
    }
    g1::ObsDump::shared().mark_enter(t_enter_abs);
    return true;
}

// State_Mimic::exit() 가 정책 스레드를 join 한 «뒤» 부른다(FSM 스레드 — 쓰는 쪽은 여전히 하나). 받는 쪽이 정책이 떠난 것을
// 바로 알게 active_mode 0 으로 한 줄(나머지 칸 = 떠나기 직전 값 — 예: 떠난 이유가 qd_crit 면 safety 2 가 남는다). 이 줄이 없으면
// tick 이 멈출 뿐이라 받는 쪽은 0.5 s 뒤에야 안다. syscall 없음 — 매핑은 enter() 가 이미 열었다(꺼져 있으면 no-op).
void State_Mimic::status_exit_frame_()
{
    ++g_status_tick;
    g1::masked_status::MaskedStatusWriter::shared().write(g_status_frame(
        0, getState(), g1::masked_status::safety_level(js_qd_crit_latched_.load(), js_qd_warn_latched_)));
}

void State_Mimic::enter()
{
    // 계측(기본 꺼짐) — 게인을 싣기 «전» 에 열어 이 체류의 시작 시각(t_enter)을 잡는다.
#if G1_HAVE_ARCADE
    // 경고: 끈 빌드 오브젝트 바이트 동일을 위해 «if (…) x; else» + 바로 뒤 #endif 모양 그대로 — 이 사이에 줄을 넣지 말 것.
    if (g_arc_owner == this) obs_dump_on_ = false; else   // 아케이드 경로는 env->step 을 안 거친다(G1_OBS_CSV 는 생성자가 경고만)
#endif
    obs_dump_on_ = obs_dump_enter_();
    // set gain
    for (int i = 0; i < env->robot->data.joint_stiffness.size(); i++)
    {
        lowcmd->msg_.motor_cmd()[i].kp() = env->robot->data.joint_stiffness[i];
        lowcmd->msg_.motor_cmd()[i].kd() = env->robot->data.joint_damping[i];
        lowcmd->msg_.motor_cmd()[i].dq() = 0;
        lowcmd->msg_.motor_cmd()[i].tau() = 0;
    }

    motion = motion_; // set for specific motion
    // 클립 슬롯은 «여기서» 짓는다 — 생성자가 아니라. State_Mimic 은 두 번 만들어지고(dance /
    // masked) 주 클립(motion)은 enter() 마다 그 인스턴스 것으로 다시 묶이므로, 생성자에서만
    // 지으면 0번 칸이 나중에 만들어진 쪽을 가리킨 채 남는다. 정책 루프가 뜨기 전이다.
    // 0번 칸 «stand» — 로봇 기본 자세(default_joint_pos = 학습의 action offset, FixStand 가 세워 둔 자세)를
    // «그대로 유지하라» 는 합성 참조. 한 번만 짓는다(자세도 FK 도 안 변한다). 클립 재생 모드는 여기서 시작하고,
    // 재생 중엔 이 칸으로 언제나 돌아올 수 있다(g_select_clip).
    if (!motion_stand_) {
        const auto& dj = env->robot->data.default_joint_pos;
        Eigen::VectorXf q((int)dj.size());
        for (int i = 0; i < (int)dj.size(); ++i) q[i] = dj[i];
        const float z_stand = g1::z_fk(dj.data(), Eigen::Quaternionf::Identity());
        motion_stand_ = std::make_shared<MotionLoader_>(q, z_stand);
        spdlog::info("[clip] 0번 칸 «{}» = 기본 자세 유지 (골반 FK {:.3f} m) — 재생 모드는 여기서 시작한다",
                     G1_STAND_CLIP, z_stand);
    }
    motion_stand = motion_stand_;
    g_build_clips(clip_list_, clip_list_names_);
    // 같은 이유로 «이 슬롯이 아는 모드» 도 여기서 건다 — 지금 들어가는 정책의 것이어야 한다.
    g_mode.set_supported(slot_modes_);
    // 지난 체류의 모드로 이 체류를 시작해도 되나 — 행을 읽는 어떤 코드(아래 mode5 블록 · 정책 루프)보다 먼저.
    //   ① 이 슬롯엔 없을 수 있다(예: 계약 v2 에서 mode5 로 나갔다가 v1 슬롯으로 진입) — 그대로 두면 ONNX 가
    //      모르는 모드로 첫 틱이 돈다.
    //   ② 클립 재생류(GroundCapable ∧ !mode5_cmd_live)면 시작하지 않는다 — 지난 체류가 넘어짐·Passive 로
    //      끝났다면 로봇은 바닥에 있고, 그 모드는 바닥에서 클립을 frame 0 부터 다시 틀며 이탈을 거부한다
    //      (출구 p 뿐 · base 는 첫 틱 bad_orientation 으로 Passive 였다 — 최종 검토 I-1, Ruling 34).
    //      Mimic_Dance1_subject2 가 Mimic_Masked 의 mode4 를 물려받는 입구(M-1)도 여기서 막힌다.
    //   mode5 는 시작한다(아래 블록이 진입 자세 = 직립 버튼으로 누른다 — Ruling 7·8).
    // 둘 다 표의 첫 행(안전 폴백)으로 내린다.
    {
        const int prev = g_mode.mode();
        if (const char* why = g_mode.begin_stay(fallback_mode_))
            spdlog::warn("[mode] 직전 모드 {} ({}) 는 {} -> mode{} 로 내린다",
                         prev, mode_table::row(prev).name, why, fallback_mode_);
    }
    // 미리보기 항 선언도 «지금 들어가는 슬롯» 의 것으로 (생성자가 담아 둔 값). 클립 속도 배열 검사는
    // 생성자가 이미 했다(모터 전 — 여기서 죽이면 PD 가 걸린 채 lowcmd 가 끊긴다).
    g_obs_has_preview = obs_has_preview_;
    // 명령 줄도 «지금 들어가는 슬롯» 의 것으로. 체류는 멈춤에서 시작한다 — 아래 env->reset() 의 이력 채우기도 0 을 본다.
    g_cmd_line_cfg = cmd_line_cfg_;
    g_cmd_raw = {0.f, 0.f, 0.f};
    // mode5 로 들어오는 또 하나의 길 = FSM 재진입. 모드는 체류를 넘어 남으므로(mode5 에서 p·안전 전이로
    // 나갔다가 다시 m) 정책 루프의 전환 에지가 안 생겨 진입 처리가 안 돈다 → 여기서 같은 규칙을 건다.
    // 안 걸면 지난 체류의 자세(예: 드러누움 hold)가 서 있는 로봇에 그대로 명령된다.
    // 🔴 관측 버퍼도 «여기서» 이 체류의 첫 틱 값으로 맞춘다 — 아래 env->reset()(이 함수 안, 그리고 정책
    //    스레드 시작 때 한 번 더)이 항의 지금 값을 이력 10칸 전부에 복사한다(ObservationTermCfg::reset).
    //    안 맞추면 지난 체류의 마지막 mode5 명령이 첫 0.2 s 이력을 채운다. 사본을 tick 해 진짜 드라이버는
    //    t=0 에 둔다(첫 틱 명령 = 가는 중 · t_goal 0 — 도착 누적 dt < HOLD_S 라 z·g 와 무관).
    // 버튼 표도 «지금 들어가는 슬롯» 의 것으로(생성자가 담아 둔 값) — 드라이버를 그 표로 새로 만든다(상태는 아래에서 정한다).
    g_m5 = g1::Mode5Driver(0.02, m5_cupq125_ ? &m5::PRESETS_CUPQ125 : m5_cupq_ ? &m5::PRESETS_CUPQ
                                 : m5_cup_ ? &m5::PRESETS_CUP : &m5::PRESETS);
    if (g_mode.row().mode5_cmd_live) {
        g_m5.press(m5::ENTER_PRESET);
        g_m5_cmd = g1::Mode5Driver(g_m5).tick(g_z_fk, {0.f, 0.f, -1.f});
    } else {
        g_m5.reset();
        g_m5_cmd.fill(0.f);
    }
    std::fill(g_motion_block.begin(), g_motion_block.end(), 0.f);
    // IMU 편향 보정. config.yaml 의 imu_cal 이 원장이고, 환경변수는 «실험용» override 다
    // (sim 에 일부러 편향을 만들어 증상을 재현할 때 쓴다 — G1_IMU_CAL_DEG="4.2,0").
    {
        const YAML::Node ic = param::config["imu_cal"];
        if (ic && ic.IsMap())
            imu_cal_.set(ic["pitch_deg"] ? ic["pitch_deg"].as<float>() : 0.0f,
                         ic["roll_deg"]  ? ic["roll_deg"].as<float>()  : 0.0f);
        // 🔴 sim(lo) 에는 실기 IMU 의 상쇄값을 걸지 않는다 — config.yaml 이 sim·실기 공용이라
        //    여기서 갈라야 한다. 안 가르면 sim 이 «편향 없는 로봇에 틀린 보정» 으로 넘어진다(65°).
        if (imu_cal_.on() && !g1::ImuCal::applies_to_network(g_network_iface)) {
            spdlog::warn("[imu_cal] --network={} (sim) → config 의 보정 {} 을 걸지 않는다. "
                         "sim 에 편향을 만들려면 G1_IMU_CAL_DEG 로.", g_network_iface, imu_cal_.describe());
            imu_cal_.set(0.0f, 0.0f, "lo");
        }
        const bool env_override = imu_cal_.set_from_env();
        spdlog::info("[imu_cal] {}{}", imu_cal_.describe(),
                     env_override ? "  ← 환경변수 override" : "");
        // 실제로 거는 곳은 articulation 이다(update() 마다 적용).
        if (auto* art = dynamic_cast<g1::G1Articulation<LowState_t::SharedPtr>*>(env->robot.get()))
            art->imu_cal = imu_cal_;
        else
            spdlog::error("[imu_cal] 🔴 G1Articulation 이 아니다 — 보정이 걸리지 않는다");
    }
    // 상태 칸(/dev/shm/g1_masked_status — 기본 켬, G1_STATUS_SHM=0 이면 끔). 첫 enter() 에서 열고 쪽을 미리 만진다. 멱등 —
    // 재진입·다른 Mimic 상태는 같은 매핑을 쓴다. 정책 스레드는 원자 저장만 한다(MaskedStatus.h).
    {
        g1::masked_status::MaskedStatusWriter& sw = g1::masked_status::MaskedStatusWriter::shared();
        const bool was_on = sw.on();
        if (sw.open_from_env_or_default() && !was_on)
            spdlog::info("[status] 상태 칸 {} (magic 0x6706, 80 B) — 정책 틱마다 모드·요청 결과·자세 도착·안전·명령 속도", sw.path());
    }
    // G1_SAFETY_CSV 가 있을 때만 켜진다(기본 꺼짐). 프로세스 공유 인스턴스 — 멱등이라
    // Mimic_Masked/Mimic_Dance1_subject2 전환·재진입마다 다시 불러도 두 번째부터는 no-op.
    g1::SafetyLog::shared().open_from_env();
    // stay 경계를 안전 로그에도 남긴다(분석용, 기존 열 포맷 그대로 — kind=edge, event=stay_enter,
    // detail 에 FSM 상태 이름). enabled() 가 아니면(=CSV 꺼짐) event() 내부에서 그냥 no-op.
    // 1 Hz 표본의 기준(누적값의 직전 값)도 여기서 0 으로 — 아래 mon_reset() 이 누적값을 0 으로 되돌리므로.
    g1::SafetyLog::shared().stay_enter(getStateString().c_str());
    // G1_STATE_CSV 가 있을 때만 (sim2sim ↔ 실기 대조 계측). 프로세스 공유 인스턴스 — 멱등이라
    // Mimic_Masked/Mimic_Dance1_subject2 전환마다 다시 불러도 두 번째부터는 no-op.
    g1::StateDump::shared().open_from_env("G1_STATE_CSV", GaitAux::header());
    std::remove("/dev/shm/g1_vr_ref");   // clear any stale VR ref so it can't hijack on entry
                                         // (a live bridge re-creates it next frame; g_poll_vr picks up new seq)
    gui_poll_begin_stay(g_gui_poll);     // GUI 파일은 지우지 않는다(GUI 가 다시 안 쓸 수 있다) — 이 체류의 첫 poll 이
                                         // 기준선만 잡는다(g_poll_gui). 아래에서 g_kb_* 를 0 으로 하므로 중계 로그 기준
                                         // 속도도 0 으로(GuiPoll.h). 중계 속도 문도 닫는다 — 이 체류에서 속도 0 인
                                         // 0x6705 를 적용할 때까지 중계 속도는 0(누른 채 들어와도 바로 걷지 않게).
                                         // 정책 스레드가 뜨기 전이라 경합 없음.
    // 🔴 모든 체류는 «멈춤» 으로 시작한다 — 속도 명령은 사람이 다시 준다. g_kb_* 는 체류를 넘어 남는데,
    //    Mimic 밖에서 쓴 «속도를 낮추는» 프레임(넘어져 Passive 인 동안 스틱을 놓음 vx=0 · FixStand 에서 GUI 정지)은
    //    위 기준선에 삼켜지므로, 안 지우면 p→f→m 뒤 스틱이 가운데인데도 옛 속도(최대 2.5 m/s)로 걷는다.
    //    컨트롤러의 명령·램프(g_loco)도 같이 — env->reset() 전이라 base_vel 관측 이력도 0 으로 채워진다.
    //    (계약 v1 슬롯의 재진입에도 걸리는 의도된 변화: 전엔 지난 체류의 키보드·GUI 속도가 이어졌다.)
    g_kb_vx = g_kb_vy = g_kb_wz = 0.0f;
    g_loco.reset_command();
    { // mode2/3 hold this neutral pose (robot default) until VR provides a reference — never the clip
        const auto& dj = env->robot->data.default_joint_pos;
        Eigen::VectorXf dpos((int)dj.size());
        for (int i = 0; i < (int)dj.size(); ++i) dpos[i] = dj[i];
        motion->set_standby(dpos);
    }
    env->reset();
    // L2 rate-limit용 q_prev를 측정 pose로 초기화 (레이어를 나중에 켜도 첫 틱 lurch 방지).
    // env->reset() 직후라 joint_pos는 방금 robot->update()로 갱신된 측정값이다.
    for (int i = 0; i < 29; ++i) js_q_prev_[i] = env->robot->data.joint_pos[i];
    js_q_prev_valid_ = true;
    // L3: qd 가드 래치·카운터 리셋 (재진입 시 깨끗이 시작 — 이전 FSM 체류의 래치가 남지 않도록).
    js_qd_crit_latched_ = false;
    js_qd_warn_latched_ = false;
    js_warn_run_ = js_crit_run_ = 0;
    // 안전 규칙(SafetyPolicy.h) 상태도 체류 단위로 — 정책 스레드가 뜨기 전이라 경합 없음.
    // 기울기 필터는 첫 update() 가 원시값으로 시작하게(지난 체류의 걸러진 값이 남지 않게).
    js_lowpose_passive_.store(false);
    orient_gate_.store(true);
    g_tilt.reset();
    g_recent_high.reset();     // 지난 체류의 «섰음» 이 남지 않게 — 첫 틱부터 다시 센다
    mon_reset();               // 모니터링 카운터도 체류 단위로 리셋 (요약이 이번 체류만 담게)
    // 진입 시 «조작자가 요청한 모드» 를 현재 모드와 일치시켜 시작(불일치 방지). 같은 모드 요청은
    // 이탈 조건을 안 타므로 requested 만 맞춰진다.
    (void)g_mode.request(g_mode.mode());
#if G1_HAVE_ARCADE
    // 아케이드: core 를 측정 자세로 체류 시작(q_des 잠금 · 1 kHz 직전 q = 측정 자세 · 의도 칸 기준선) — 정책 스레드 «전»(스레드 시작이
    // happens-before). 측정이 비유한이면 체류를 시작하지 않는다(kp 0 · registered_check → Passive).
    if (g_arc_owner == this && !arcade_enter_()) return;
#endif
    // Start policy thread
    policy_thread_running = true;
    policy_thread = std::thread([this]{
        using clock = std::chrono::high_resolution_clock;
        // 정책도 RT 로. 안전(FSM 1kHz)보다는 «아래»다 — 정책이 늦으면 행동이 낡을 뿐이고,
        // 안전이 늦으면 관절 가드가 안 돈다. 실패해도 경고만 남기고 종전대로 돈다.
        rtprio::raise_this_thread("정책 50Hz", rtprio::POLICY_50HZ);
#if G1_HAVE_ARCADE
        if (g_arc_owner == this) { arcade_policy_loop_(); return; }   // 아케이드 정책 루프(아래 «아케이드 경로» 절)
#endif
        const std::chrono::duration<double> desiredDuration(env->step_dt);
        const auto dt = std::chrono::duration_cast<clock::duration>(desiredDuration);

        // Initialize timing
        const auto start = clock::now();
        auto sleepTill = start + dt;
        // base_vel 명령 필터(slew) 상태 — 이 스레드(= 이 체류)의 지역 변수라 체류마다 0 에서 시작한다
        // (전엔 루프 안의 함수 static 이라 지난 체류의 값에서 이어졌다).
        g1::cmd_slew::State bv_f;   // 명령 필터 상태 — 체류마다 «멈춤» 에서 시작
        // 컵 걷기 명령 줄(슬롯이 cmd_line: 을 선언했을 때만 쓴다) — 같은 이유로 체류마다 멈춤 · 빈 줄에서 시작.
        g1::cmd_line::State cmd_line;
        g1::cmd_line::reset(cmd_line, g_cmd_line_cfg);
        // mode5 «도착» 로그의 에지 기억도 같은 이유로 이 스레드(= 이 체류)의 지역 변수다(전엔 함수 static 이라
        // 지난 체류의 hold 가 남아 재진입 첫 도착 줄이 빠질 수 있었다 — 로그만).
        bool m5_hold_prev = false;

        motion->reset(env->robot->data, time_range_[0]);   // 0번 칸 = 주 클립(구간 오프셋을 쓴다)
        for (size_t i = 1; i < g_clips.size(); ++i) {      // 나머지 칸: clip anchor = enter heading
            g_clips[i].loader->reset(env->robot->data, 0.0f);
            g_clips[i].t0 = 0.0f;   // env->reset() 이 episode_length 를 0 으로 되돌리므로 원점도 짝을 맞춘다
        }
        auto ref_yaw = isaaclab::yawQuaternion(motion->root_quaternion()).toRotationMatrix();
        auto robot_yaw = isaaclab::yawQuaternion(robot_quat_w(env.get())).toRotationMatrix();
        init_quat = robot_yaw * ref_yaw.transpose();
        env->reset();
        // G1_OBS_CSV(기본 꺼짐): 체류 줄 — 이력 backfill(위 env->reset)이 본 상태와 그때의 명령·모드. 이 줄의 q_des 칸은
        // 다음 틱 첫머리에 run() 의 마지막 기록으로 채워진다 = 첫 추론 «전» 에 나가던 값(새 프로세스면 processed 0).
        const bool od = obs_dump_on_;
        if (od) {
            g1::ObsDump& d = g1::ObsDump::shared();
            d.begin_row(0);
            g1::ObsDumpRow& r = d.stage();
            od_copy_state(r, env->robot->data);
            od_mode_now(r);
            od_m5_now(r);
            od_cmd_now(r);
            for (int i = 0; i < 3; ++i) r.base_vel[i] = g_loco.base_vel[i];
            r.z_fk = g_z_fk; r.tilt = g_tilt.value(); r.tilt_raw = g_tilt.raw();
            r.episode = env->episode_length;
            d.publish_step();
        }

        // ── 속도계 (LoopDiag.h). 로봇 동작은 안 바꾼다 — "지금 몇 ms 쓰나"만 본다.
        // 이 루프는 여태 한 바퀴가 몇 ms 인지 «아무도 안 재고 있었다»: sleep_until 뿐이고
        // sleepTill 은 따라잡기도 안 하므로 한 번 밀리면 누적된다. 새 계산(전환 생성기 등)을
        // 얹기 전에 «남은 예산»을 알아야 한다. 파이썬 브릿지엔 같은 [diag] 가 이미 있다.
        LoopDiag diag(env->step_dt * 1000.0, 1.0);
        static const char* DIAG_SEG[6] = {"poll", "safe", "ctrl", "obs", "ort", "act"};
        auto d_prev = clock::now();
        bool d_first = true;
        char d_buf[768];
        std::FILE* d_csv = nullptr;
        if (const char* path = std::getenv("G1_DIAG_CSV")) {
            d_csv = std::fopen(path, "w");
            if (d_csv) { std::fprintf(d_csv, "%s\n", LoopDiag::csv_header()); std::fflush(d_csv); }
            spdlog::info("[diag] CSV -> {} ({})", path, d_csv ? "열림" : "열기 실패");
        }

        // ── 진단용 부하 주입 (G1_DIAG_LOAD 이 있을 때만). 전환 생성기를 «붙이기 전에»
        // 「별도 스레드로 돌리면 되지 않나」를 실측으로 답하기 위한 것이다. 이 repo 에는
        // 우선순위 설정이 하나도 없으므로, 계산 스레드 하나가 50 Hz 정책과 1 kHz 안전 루프를
        // 얼마나 밀어내는지는 «재야» 안다.
        //   G1_DIAG_LOAD=<policy.onnx 경로>[:<몇 틱마다>]      예) .../policy.onnx:5
        // 진짜 ONNX 를 돌린다 — 캐시 거동까지 같아야 답이 답이 되기 때문. 합성 busy-loop 로는
        // 대역폭·캐시 압력이 재현되지 않는다.
        std::thread load_th;
        std::atomic<bool> load_run{false};
        // 🔴 인터록: 실로봇에서는 «절대» 켜지지 않는다. 환경변수는 스크립트·systemd·셸
        // 히스토리로 새기 쉬운데, 켜지면 관절 안전 루프와 다투는 스레드가 하나 더 생긴다.
        // 그래서 주석이 아니라 «코드»로 막는다 — sim2sim(--network=lo) 이 아니면 거부.
        if (std::getenv("G1_DIAG_LOAD") && g_network_iface != "lo") {
            spdlog::error("[diag:load] 🔴 G1_DIAG_LOAD 가 설정돼 있으나 --network={} 이다. "
                          "진단용 부하는 sim2sim(lo) 에서만 허용된다 — 무시한다.", g_network_iface);
        }
        else if (const char* spec = std::getenv("G1_DIAG_LOAD")) {
            std::string sp(spec);
            int every = 1;
            const auto colon = sp.rfind(':');
            if (colon != std::string::npos && sp.find(".onnx") < colon) {
                every = std::max(1, std::atoi(sp.substr(colon + 1).c_str()));
                sp = sp.substr(0, colon);
            }
            load_run = true;
            spdlog::warn("[diag:load] 🔴 진단용 부하 ON — {} 를 {}틱마다. 실운용에서 켜지 말 것.",
                         sp, every);
            load_th = std::thread([sp, every, &load_run, this]{
              // 예외 격리: OrtRunner 생성자는 경로가 틀리면 throw 한다. 스레드 밖으로 나가면
              // std::terminate -> 제어기 «전체»가 죽는다. 진단 도구가 제어기를 죽이면 안 된다.
              try {
                // 계산은 언제나 안전보다 «뒤». 얼마나 뒤로 미는지는 G1_DIAG_LOAD_SCHED 로 고른다:
                //   nice(기본) = SCHED_OTHER nice +10 · idle = SCHED_IDLE(권한 불필요, 더 강함)
                const char* sched = std::getenv("G1_DIAG_LOAD_SCHED");
                if (sched && std::string(sched) == "idle") rtprio::idle_this_thread("진단 부하");
                else                                       rtprio::lower_this_thread("진단 부하", 10);
                isaaclab::OrtRunner rr(sp);
                auto obs = rr.zero_obs();
                LoopDiag ld(env->step_dt * 1000.0 * every, 1.0);
                auto prev = clock::now();
                bool first = true;
                char buf[768];
                static const char* SEG[6] = {"-","-","-","-","-","-"};
                const auto period = std::chrono::duration_cast<clock::duration>(
                    std::chrono::duration<double>(env->step_dt * every));
                auto next = clock::now() + period;
                while (load_run) {
                    const auto t0 = clock::now();
                    rr.act(obs);
                    const auto t1 = clock::now();
                    auto ms = [](clock::time_point a, clock::time_point b) {
                        return std::chrono::duration<double, std::milli>(b - a).count(); };
                    ld.tick(ms(t0, t1), first ? 0.0 : ms(prev, t0));
                    prev = t0; first = false;
                    if (ld.window_closed()) {
                        ld.format(buf, sizeof buf, SEG);
                        if (char* nl = std::strchr(buf, '\n')) *nl = '\0';
                        spdlog::info("[diag:load] {}", buf + 7);
                        ld.reset();
                    }
                    std::this_thread::sleep_until(next);
                    next += period;
                }
              } catch (const std::exception& e) {
                spdlog::error("[diag:load] 부하 스레드 중단: {}", e.what());
              } catch (...) {
                spdlog::error("[diag:load] 부하 스레드 중단 (알 수 없는 예외)");
              }
            });
        }

        while (policy_thread_running)
        {
            const auto d_t0 = clock::now();
            // G1_OBS_CSV: 앞 줄을 마무리(run() 이 그 action 을 lowcmd 에 실은 기록과 합쳐 링에) · 이 틱 줄을 연다
            if (od) g1::ObsDump::shared().begin_row(1);
            env->robot->update();   // 보정은 G1Articulation::update() 안에서 이미 걸린다
            // 자세 추정(엔코더 + IMU 만): 이탈 조건·mode5 도착·안전 규칙이 같은 값을 본다.
            {
                const auto& rd = env->robot->data;
                g_z_fk = g1::z_fk(rd.joint_pos.data(), rd.root_quat_w);
                g_tilt.update({rd.projected_gravity_b[0], rd.projected_gravity_b[1], rd.projected_gravity_b[2]});
                // 넘어짐 관문(SafetyPolicy.h): 명령 → «섰음» 기억(원시·걸러진 기울기 둘 다) → 관문. 정책 스레드가
                // 여기서만 쓰고, FSM 스레드의 bad_orientation 람다는 orient_gate_ 원자값만 읽는다.
                // 기억은 직립 모드(UprightOnly)에서도 이어 채운다 — 넘어지는 도중 4·5 로 바꿔도 판정이 걸리게.
                // 관문 식 자체는 commanded_upright 그대로(UprightOnly 는 어차피 항상 적용). 클립 재생 행은
                // 기억을 묻지 않는다(클립 골반 기울기 < 57.3° 면 적용 — Ruling 34 I-2).
                const mode_table::Row& grow = g_mode.row();
                const bool cmd_upright = g_commanded_upright();
                g_recent_high.update(g_z_fk, g_tilt.raw(), g_tilt.value(),
                                     g1::safety::upright_for_memory(grow.safety, cmd_upright));
                orient_gate_.store(g1::safety::orientation_check_applies(grow, cmd_upright, g_recent_high.value()));
            }
            if (od) {   // G1_OBS_CSV: 첫 읽기 — z_fk · 기울기 · mode5 도착이 본 상태
                g1::ObsDumpRow& r = g1::ObsDump::shared().stage();
                od_copy_first_read(r, env->robot->data);
                r.z_fk = g_z_fk; r.tilt = g_tilt.value(); r.tilt_raw = g_tilt.raw();
            }
            g_poll_inputs(env.get());   // joystick d-pad + keyboard (모드 키 + WASD/QE vel)
            g_poll_vr();                // VR teleop ref (overrides obs/base_vel/mode if active)
            if (od) {   // G1_OBS_CSV: 이 틱의 입력(먹은 키 · 누적 속도 · GUI/VR 가 끼었나)
                g1::ObsDumpRow& r = g1::ObsDump::shared().stage();
                r.key = g_kb_event;
                od_cmd_now(r);
            }
            const auto d_t_poll = clock::now();
            // ── L3: 측정 qd 폭주 감지 (policy_thread 50Hz — g_mode/notify_mode_switch 같은 스레드) ──
            // 모니터링: |qd| 최댓값은 guard on/off 와 무관하게 항상 추적. 50Hz, I/O 없음.
            // qd_now/qd_j 는 아래 warn/crit 로그가 "지금 값"을 찍도록 재사용한다(체류 최댓값 아님).
            const int qd_j = js_qd_argmax(env->robot->data.joint_vel.data(),
                                          (int)env->robot->data.joint_vel.size());
            const float qd_now = (qd_j >= 0) ? std::fabs(env->robot->data.joint_vel[qd_j]) : 0.0f;
            if (qd_j >= 0 && std::isfinite(qd_now) && qd_now > mon_qd_max_) {
                mon_qd_max_ = qd_now; mon_qd_joint_ = qd_j;
            }
            if (js_enable_qd_guard_) {
                const int reqd = g_mode.requested();   // 조작자 실제 요청 모드(가드가 강제한 현재 모드와 분리; 요청이 받아들여질 때만 갱신)
                int sev = js_qd_severity_v(env->robot->data.joint_vel.data(),
                                           std::min((int)env->robot->data.joint_vel.size(), 29),
                                           js_qd_warn_v_.data(), js_qd_crit_v_.data());
                const bool warn_before = js_qd_warn_latched_;
                bool crit_l = js_qd_crit_latched_.load();
                const bool crit_before = crit_l;
                js_qd_step(sev, js_over_ticks_, js_warn_run_, js_crit_run_, js_qd_warn_latched_, crit_l);
                if (crit_l) js_qd_crit_latched_.store(true);
                if (!crit_before && crit_l)     // 래치되는 에지에서 1회만
                    spdlog::error("[safety] qd_crit LATCHED  |qd|={:.2f} rad/s @ {} {} (crit {:.1f} 을 {}틱 연속 초과) -> Passive",
                                  qd_now, qd_j, jname(qd_j), (qd_j>=0&&qd_j<29)?js_qd_crit_v_[qd_j]:js_qd_crit_, js_over_ticks_);
                if (!crit_before && crit_l)
                    g1::SafetyLog::shared().event("qd_crit", qd_j, jname(qd_j), qd_now, (qd_j>=0&&qd_j<29)?js_qd_crit_v_[qd_j]:js_qd_crit_, "-> Passive");
                // warn 수동복귀: 조작자가 폴백 모드(X/'1')를 명시하면 해제(qd 아직 높으면 다음 sustained서 재래치).
                // 직립 버튼이 폴백인 한 skill 슬롯은 «직립 유지 도착» 에서 푼다(ModeRuntime.h qd_warn_may_release).
                const mode_table::Row& fb_row = mode_table::row(fallback_mode_);
                if (js_qd_warn_latched_ && g1::qd_warn_may_release(fb_row, reqd, g_m5.standing_hold()))
                    js_qd_warn_latched_ = false;
                // g_poll_vr 뒤에 덮어써 폴백 모드 유지(soft).
                if (js_qd_warn_latched_) {
                    // 처분은 «그 순간의 모드» 행으로 정한다(SafetyPolicy.h qd_warn_action): UprightOnly 는 종전
                    // 그대로 폴백 모드, GroundCapable 의 낮거나 기운 자세는 Passive. 로그가 실제 처분을 말하게
                    // 먼저 구한다. ⚠ 래치 중 조작자가 GroundCapable 모드를 누른 그 틱이면 그 모드의 행으로
                    // 판정된다(z_fk < 0.65 ∨ 기울기 ≥ 30° 면 Passive, 아니면 같은 틱에 폴백 모드로 되돌린다) —
                    // spec §4.7 대로 «그 순간의 모드» 기준. 래치 중엔 폴백 모드로 서 있으므로 드물다.
                    // (클립 재생 모드는 «직립에서만 들어간다» 진입 가드가 낮거나 기운 상태의 요청을 먼저 거부 — 사실상 mode5 만.)
                    const bool to_passive = g1::safety::qd_warn_action(g_mode.row().safety, g_z_fk, g_tilt.value())
                                            == g1::safety::QdWarnAction::Passive;
                    // 래치 에지에서 로그 1줄 + CSV 1건. 해제 뒤라 폴백 모드에서는 같은 틱에 풀려(=no-op) 스팸이 안 난다.
                    if (!warn_before) {
                        if (to_passive) {
                            spdlog::error("[safety] qd_warn LATCHED  |qd|={:.2f} rad/s @ {} {} (warn {:.1f} 을 {}틱 연속 초과)"
                                          "  mode{} z_fk={:.2f} 기울기={:.0f}° -> Passive. 복귀=p→f→m",
                                          qd_now, qd_j, jname(qd_j), js_qd_warn_, js_over_ticks_,
                                          g_mode.row().id, g_z_fk, g_tilt.value());
                            g1::SafetyLog::shared().event("qd_warn", qd_j, jname(qd_j), qd_now, js_qd_warn_, "-> Passive. 복귀=p→f→m");
                        } else {
                            if (fb_row.mode5_cmd_live) {
                                spdlog::warn("[safety] qd_warn LATCHED  |qd|={:.2f} rad/s @ {} {} (warn {:.1f} 을 {}틱 연속 초과) -> 직립 버튼 강제. 복귀=직립 유지 도착",
                                             qd_now, qd_j, jname(qd_j), js_qd_warn_, js_over_ticks_);
                                g1::SafetyLog::shared().event("qd_warn", qd_j, jname(qd_j), qd_now, js_qd_warn_, "-> 직립 버튼 강제");
                            } else {
                                spdlog::warn("[safety] qd_warn LATCHED  |qd|={:.2f} rad/s @ {} {} (warn {:.1f} 을 {}틱 연속 초과) -> 폴백 모드 강제. 복귀=키 '{}'",
                                             qd_now, qd_j, jname(qd_j), js_qd_warn_, js_over_ticks_, fb_row.key);
                                g1::SafetyLog::shared().event("qd_warn", qd_j, jname(qd_j), qd_now, js_qd_warn_, "-> 폴백 모드 강제");
                            }
                        }
                    }
                    if (to_passive) {
                        // 래치 에지가 아닌데 처분이 Passive 가 된 경우(래치 중 모드가 바뀐 틱)만 따로 한 번 남긴다.
                        if (!js_lowpose_passive_.exchange(true) && warn_before) {
                            spdlog::error("[safety] qd_warn 래치 중 (mode{} z_fk={:.2f} 기울기={:.0f}°) -> Passive. 복귀=p→f→m",
                                          g_mode.row().id, g_z_fk, g_tilt.value());
                            g1::SafetyLog::shared().event("qd_warn_lowpose", qd_j, jname(qd_j), qd_now, js_qd_warn_, "-> Passive. 복귀=p→f→m");
                        }
                    } else {
                        g_mode.force(fallback_mode_);
                        // 직립 버튼이 폴백이면(한 skill 슬롯) 모드 강제는 제자리라 «직립» 을 눌러 둔다 — 조작자가 같은 틱에
                        // 다른 자세를 눌렀어도 덮는다(위 force 가 모드 요청을 덮는 것과 같다). 이미 직립이면 다시 누르지
                        // 않는다(누르면 t_goal 이 0 으로 돌아가 가던 길을 처음부터 다시 간다).
                        if (fb_row.mode5_cmd_live && g_m5.preset() != m5::ENTER_PRESET) {
                            g_m5.press(m5::ENTER_PRESET);
                            printf("\r\n[m5] qd_warn → «%s» 강제 (직립 유지에 도착하면 풀린다)\r\n", m5::PRESETS[m5::ENTER_PRESET].name);
                            fflush(stdout);
                        }
                    }
                }
                // crit은 아래 registered_check가 Passive로 전이시킴(여기선 latch만).
            }
            const auto d_t_safe = clock::now();
            if (od) g1::ObsDump::shared().stage().qd_warn = js_qd_warn_latched_ ? 1 : 0;   // G1_OBS_CSV
            // Controller: detect a mode switch (spline base_vel + mode1 arm-blend), then advance
            // one step so the obs (base_vel_command / ref_foot_height) see fresh values.
            // consume_switch() 는 «직전 consume 때의 모드와 지금» 을 견준다 — 조작 채널이 요청한
            // 것을 같은 틱에 위 qd 가드가 되돌렸으면 전환이 아니다(ModeRuntime.h).
            // 클립 모드로 «들어오면» 재생을 시작하지 않는다 — 0번 칸 «stand»(정지 자세 유지)로 시작한다.
            //   («4» 를 누르자마자 춤이 시작되면 사람이 자세를 고를 틈이 없다. 클립은 들어온 뒤에 고른다.)
            //   여기서 바꾼 칸도 아래 consume_clip_switch() 가 같은 틱에 소비한다 → 전환 처리는 한 번만 돈다.
            const bool mode_switched = g_mode.consume_switch();
            if (mode_switched && g_ref_is_clip() && g_stand_clip_id() >= 0)
                g_mode.select_clip(g_stand_clip_id(), (int)g_clips.size());
            // 클립이 바뀐 에지 = 모드 전환과 «같은 길» 로 태운다(g_select_clip 주석). 클립 모드가 아닐 때의
            // 선택(들어가기 전에 고르기)은 소비만 하고 지나간다 — 참조가 아직 그 클립이 아니다.
            const bool clip_switched = g_mode.consume_clip_switch();
            if (mode_switched || (clip_switched && g_ref_is_clip())) {
                const mode_table::Row& M = g_mode.row();
                g_loco.notify_mode_switch(M.id);
                // mode5 에 들어오면 진입 자세(직립)로 시작한다(spec §4.4) — 사람이 버튼을 누르기 전에도
                // 학습 문법 그대로의 명령이 나간다. 나가면 상태를 비운다(다음 진입은 새로 시작).
                if (mode_switched) {                 // 자세 상태는 «모드» 전환에서만 (클립 교체는 안 건드린다)
                    if (M.mode5_cmd_live) {
                        g_m5.press(m5::ENTER_PRESET);
                        printf("\r\n[m5] 진입 → «%s» (자세 키: %s)\r\n", m5::PRESETS[m5::ENTER_PRESET].name, g_m5_key_hint());
                        fflush(stdout);
                    } else {
                        g_m5.reset();
                    }
                }
                // 되감는 클립: «들어올 때마다» frame 0 으로. 아래 재앵커가 active_ref_loader()
                // 의 «현재 프레임» 자세를 기준으로 init_quat 을 잡으므로, 되감기는 반드시
                // 그보다 먼저다 — 순서가 바뀌면 중간 프레임 heading 에 정렬된 채로 첫
                // 동작이 재생돼 진입 순간 몸이 돈다.
                if (g_ref_is_clip()) if (ClipSlot* c = active_clip()) if (c->rewind_on_enter || clip_switched) {
                    c->t0 = env->episode_length * env->step_dt;
                    c->loader->reset(env->robot->data, 0.0f);
                }
                // RE-ANCHOR at mode change: pin the reference heading to the robot's CURRENT heading
                // so a referenced motion (clip playback / live VR) STARTS from where the robot faces now
                // — no heading snap/turn before it begins. The motion's OWN internal turning is kept
                // (only the start is re-aligned). init_quat was otherwise frozen at FSM enter, which
                // made the robot jump to the enter-heading. (참조가 없는 모드·VR 없는 standby 는 init_quat 을 안 쓴다.)
                if (motion && (g_ref_is_clip() || motion->vr_override)) {
                    auto dl = active_ref_loader();   // 클립 모드면 고른 클립, 아니면 주 로더
                    Eigen::Quaternionf ref_now = g_ref_is_clip() ? dl->root_quaternion_clip()
                                                                 : dl->root_quaternion_vr();
                    // ⚠ auto 금지(이 파일 위쪽 obs 항의 주석과 같은 이유) — 구체 타입으로 받는다.
                    const Eigen::Matrix3f ry = isaaclab::yawQuaternion(ref_now).toRotationMatrix();
                    const Eigen::Matrix3f rr = isaaclab::yawQuaternion(robot_quat_w(env.get())).toRotationMatrix();
                    init_quat = rr * ry.transpose();
                }
                // 🔬 전환 시점의 «레퍼런스 점프» 를 남긴다. 다리 q_ref 는 1초 램프를 타지만
                //    발-z 는(ref 모드) 즉시 점프한다 — 그 짝이 안 맞는지 여기서 바로 보인다.
                if (M.track_lower && motion) {
                    auto dl = active_ref_loader();
                    float qmax = 0.0f; int qj = -1;
                    if (g_ref_is_clip()) {
                        auto qc = dl->joint_pos_clip();
                        for (int i = 0; i < (int)qc.size() && i < 29; ++i) {
                            const float dv = std::fabs(qc[i] - env->robot->data.joint_pos[i]);
                            if (dv > qmax) { qmax = dv; qj = i; }
                        }
                    }
                    const auto fz = (g_ref_is_clip() && dl->has_foot_z) ? dl->foot_z_clip()
                                                                        : g_loco.foot_z;
                    spdlog::info("[diag:switch] -> mode{} ({}) {}  clip frame={}  q_ref 점프 max={:.2f} rad @{} {}"
                                 "  발-z 목표=({:.3f},{:.3f})  생성기=({:.3f},{:.3f})  원천={}",
                                 M.id, M.name,
                                 mode_switched ? "[모드 전환]" : fmt::format("[클립 -> «{}»]", active_clip() ? active_clip()->name : "-"),
                                 dl ? dl->frame : -1, qmax, qj, qj >= 0 ? jname(qj) : "-",
                                 fz[0], fz[1], g_loco.foot_z[0], g_loco.foot_z[1], g_footz_src_name);
                }
            }
            if (od) {   // G1_OBS_CSV: 전환 처리 결과(모드·요청·클립·재앵커)
                g1::ObsDumpRow& r = g1::ObsDump::shared().stage();
                r.switched = (mode_switched ? 1 : 0) | (clip_switched ? 2 : 0);
                od_mode_now(r);
            }
            // 명령 필터 = 선형 slew 1.5 (CmdSlew.h). 급한 조작이 걸음에 충격으로 가지 않게, 0 에는 정확히 닿게.
            {
                auto bv = g_joystick_base_vel(env.get());
                if (g_cmd_line_cfg.on()) {
                    // 다듬기 → raw(관측 cmd_preview) → 지연 → exec(컨트롤러 입력). slew 는 겹쳐 걸지 않는다(학습 줄과 같게).
                    g1::cmd_line::step(cmd_line, g_cmd_line_cfg, bv, 0.02f);
                    g_cmd_raw = cmd_line.raw;
                    bv_f.x = cmd_line.exec;
                } else {
                    g1::cmd_slew::step(bv_f, bv, 0.02f);
                }
                g_loco.update(bv_f.x, g_mode.mode());
                if (od) {   // G1_OBS_CSV: 봉투로 자른 명령 → slew → 컨트롤러가 정책에 보이는 base_vel
                    g1::ObsDumpRow& r = g1::ObsDump::shared().stage();
                    for (int i = 0; i < 3; ++i) { r.bv[i] = bv[i]; r.bvf[i] = bv_f.x[i]; r.base_vel[i] = g_loco.base_vel[i]; }
                }
            }
            // 클립 시계: 0번 칸 = 주 클립(구간 오프셋), 그 뒤 = 자기 원점(되감는 칸은 진입 시각이 원점).
            {
                const float t_ep = env->episode_length * env->step_dt;
                for (size_t i = 0; i < g_clips.size(); ++i) {
                    ClipSlot& c = g_clips[i];
                    c.loader->update(c.uses_episode_clock ? t_ep + time_range_[0] : t_ep - c.t0);
                }
            }
            // 계약 v2: 관측 항이 읽을 이 틱의 mode5 명령·미리보기 (클립 시계가 이 틱으로 옮겨진 뒤).
            {
                if (g_mode.row().mode5_cmd_live && g_m5.active()) {
                    const auto& gb = env->robot->data.projected_gravity_b;
                    g_m5_cmd = g_m5.tick(g_z_fk, {gb[0], gb[1], gb[2]});
                    if (g_m5.holding() && !m5_hold_prev) {
                        ++g_status_m5_arrive_seq;   // 상태 칸: 드라이버의 도착 선언마다 +1 (이 로그와 같은 에지)
                        spdlog::info("[m5] 도착 «{}»  z_fk={:.2f}  기울기={:.0f}°",
                                     m5::PRESETS[g_m5.preset()].name, g_z_fk, g_tilt.value());
                    }
                } else {
                    g_m5_cmd.fill(0.f);
                }
                m5_hold_prev = g_m5.holding();
                // 미리보기는 슬롯이 그 항을 선언했을 때만 (g_obs_has_preview — 계약 v1 슬롯은 계산조차 안 한다).
                // has_preview 는 생성자가 이미 요구했다 — 여기서 다시 보는 것은 lin()/ang() 의 빈 배열 인덱싱을 막는 보루.
                ClipSlot* c = g_ref_is_clip() ? active_clip() : nullptr;
                if (g_obs_has_preview && g_mode.row().motion_preview && c && c->loader->has_preview)
                    g1::preview::block(*c->loader, c->loader->frame, true, g_motion_block);
                else
                    std::fill(g_motion_block.begin(), g_motion_block.end(), 0.f);
            }
            // 사지 높이 4칸(ref_limb_height): 기는 모드면 사지 LUT, 아니면 정확히 0 (학습 calc_ref_limb_height 의 마스킹).
            //   입력 = 정책이 보는 base_vel 명령(g_loco.base_vel) — 학습 advance_limb 와 같은 입력·같은 순서(위상 먼저).
            {
                const bool crawl = g_mode.row().crawl_cmd_live;
                if (crawl && !g_limb_prev) g_limb_clock.reset();
                if (crawl) {
                    const auto& lbv = g_loco.base_vel;
                    g_limb_z = g_limb_clock.tick(lbv[0], lbv[1], lbv[2]);
                } else {
                    g_limb_z.fill(0.f);
                }
                g_limb_prev = crawl;
            }
            if (od) od_m5_now(g1::ObsDump::shared().stage());   // G1_OBS_CSV: 이 틱 mode5 명령을 만든 뒤의 자세·도착
            const auto d_t_ctrl = clock::now();
            env->step();
            if (od) {   // G1_OBS_CSV: obs 를 만든 상태(step 안 robot->update). obs·원출력은 감싸개가 이미 실었다
                g1::ObsDump& d = g1::ObsDump::shared();
                od_copy_state(d.stage(), env->robot->data);
                d.stage().episode = env->episode_length;
                d.publish_step();   // 이제부터 run() 의 기록에 이 줄 번호가 붙는다
            }
            // 상태 칸(기본 켬): 이 틱에 정한 모드·요청 결과·자세 도착·안전·정책에 들어간 명령을 한 줄. 원자 저장 20 개 — syscall·
            // 할당·락 없음(MaskedStatus.h · tests/test_masked_status.cpp 가 센다). 꺼져 있으면 no-op.
            ++g_status_tick;
            g1::masked_status::MaskedStatusWriter::shared().write(g_status_frame(
                g_mode.mode(), getState(),
                g1::masked_status::safety_level(js_qd_crit_latched_.load(), js_qd_warn_latched_)));
            const auto d_t1 = clock::now();

            // ── 계측 (틱당 ~1 ns. 구간 셋은 env->step() 이 채워 둔 값을 읽기만 한다)
            {
                auto ms = [](clock::time_point a, clock::time_point b) {
                    return std::chrono::duration<double, std::milli>(b - a).count();
                };
                diag.seg(0, ms(d_t0, d_t_poll));
                diag.seg(1, ms(d_t_poll, d_t_safe));
                diag.seg(2, ms(d_t_safe, d_t_ctrl));
                diag.seg(3, env->last_obs_us * 1e-3);
                diag.seg(4, env->last_ort_us * 1e-3);
                diag.seg(5, env->last_act_us * 1e-3);
                diag.tick(ms(d_t0, d_t1), d_first ? 0.0 : ms(d_prev, d_t0));
                d_prev = d_t0; d_first = false;
                if (diag.window_closed()) {
                    diag.format(d_buf, sizeof d_buf, DIAG_SEG);
                    // overrun 이 있으면 경고로 올린다 — 50 Hz 를 못 지킨 것이고, 조용히 지나가면
                    // 나중에 「로봇이 이상하다」로만 보인다.
                    if (diag.overrun() > 0) spdlog::warn("[diag:policy] {}", d_buf + 7);
                    else                    spdlog::info("[diag:policy] {}", d_buf + 7);
                    // 안전층 누적값을 1 Hz 로 시간축에 편다. I/O 는 «여기(50Hz)» 에서만 —
                    // 1 kHz 안전 루프는 이 파일을 건드리지 않는다.
                    g1::SafetyLog::shared().sample(mon_clamp_ticks_, mon_clamp_max_, mon_clamp_joint_,
                                       mon_rate_ticks_, mon_rate_max_, mon_rate_joint_,
                                       mon_tilt_max_deg_, &jname);
                    if (d_csv) {
                        char c[512];
                        diag.format_csv(c, sizeof c);
                        std::fprintf(d_csv, "%s\n", c);
                        std::fflush(d_csv);
                    }
                    diag.reset();
                }
            }

            // Sleep
            std::this_thread::sleep_until(sleepTill);
            sleepTill += dt;
        }
        if (od) g1::ObsDump::shared().flush_pending();   // G1_OBS_CSV: 이 체류의 마지막 줄
        load_run = false;
        if (load_th.joinable()) load_th.join();
        if (d_csv) std::fclose(d_csv);
        // 🔴 safety_log_ / state_dump_ 는 여기서 안 닫는다 — g1::SafetyLog::shared() /
        //    g1::StateDump::shared() 는 프로세스 공유 인스턴스라 stay 끝마다 닫으면 다음 FSM
        //    전환의 open_from_env() 가 다시 처음부터 열어야 하고, 그게 이 재진입 사고
        //    (std::thread 덮어쓰기/파일 truncate)의 근원이었다(state_dump_=Ruling 27,
        //    safety_log_=이번 Ruling 30 — 같은 패턴). 닫는 것은 shared() 의 소멸자(프로세스
        //    종료) 하나뿐.
    });
}


void State_Mimic::run()
{
    // G1_OBS_CSV(기본 꺼짐): processed_actions «전에» 읽는다 — 이 번호(정책 줄) 이상의 action 이 보인다.
    const bool od = obs_dump_on_;
    const int64_t od_from = od ? g1::ObsDump::shared().step_seq() : 0;
#if G1_HAVE_ARCADE
    // 아케이드: core 가 쓴 q_des 잠금(읽기 실패 = 직전 q — 첫 값은 enter 의 측정 자세, 0 rad 를 내지 않는다). 블렌드 둘은 건너뛴다 —
    // core 가 arm/switch 블렌드를 이미 반영했다(이중 적용 금지). 아래 pos_clamp · NaN 홀드 · rate_limit · q 기록은 그대로.
    const bool arc = (g_arc_owner == this);
    // 아케이드 = 스택 버퍼(할당 0). 끈 경로(processed_actions 복사)는 그대로 — 아래 뷰가 둘 다 받는다.
    struct ActView {
        float* p; size_t n;
        float* data() const { return p; }
        size_t size() const { return n; }
        float& operator[](size_t i) const { return p[i]; }
    };
    std::array<float, 29> arc_q;
    std::vector<float> off_q;
    if (arc) g_arc->run_q_des(arc_q); else off_q = env->action_manager->processed_actions();
    // 정책 감시(ArcadeWatchdog.h): 100 ms 멈춤 ∨ 추론 실패 5 연속이면 래치하고 이 틱 명령부터 kp 0(감쇠만 — Passive 와 같은 꼴). 같은 FSM 틱
    // 끝의 등록된 검사가 Passive 로 보낸다. 래치는 여기서 — 검사(post_run 뒤)에서 kp 를 바꾸면 exit() 의 join 전에 발행되지 않는다.
    // 1 kHz — 원자 읽기 셋 · 시계 한 번(vDSO), 할당 · I/O 없음(로그는 검사가).
    if (arc && !arc_dead_) {
        const int64_t now = g1::arcade_wd::now_ns();
        if (const g1::arcade_wd::Dead d = g_arc->dead_verdict(now); d != g1::arcade_wd::Dead::No) {
            arc_dead_ = static_cast<int>(d);
            arc_dead_age_ms_ = static_cast<float>(now - g_arc->last_tick_ns()) * 1e-6f;
            arc_dead_streak_ = g_arc->fail_streak();
            for (auto& mc : lowcmd->msg_.motor_cmd()) mc.kp() = 0;
        }
    }
    const ActView action = arc ? ActView{arc_q.data(), arc_q.size()} : ActView{off_q.data(), off_q.size()};
#else
    auto action = env->action_manager->processed_actions();   // = raw*scale + offset (target q)
#endif
    std::array<float, 29> od_proc{};
    if (od) for (int i = 0; i < 29 && i < (int)action.size(); ++i) od_proc[i] = action[i];
    // mode1 arm-blend: ease the upper-joint TARGETS toward the default pose, then release.
    // Interpolate toward default_joint_pos (= the action offset; joint_names=[.*] so action
    // index == robot joint index). arm_scale is 1.0 except during a mode1 transition.
#if G1_HAVE_ARCADE
    // 경고: 끈 빌드 바이트 동일을 위해 «if (!arc)» 바로 뒤 #endif 모양 그대로 — 이 사이에 줄을 넣지 말 것.
    if (!arc)
#endif
    g_loco.apply_arm_blend(action.data(), env->robot->data.default_joint_pos.data(),
                           static_cast<int>(action.size()));
    // mode-switch crossfade (+ NaN guard): ease the action from the frozen pre-switch pose to the
    // live action over the blend window so a mode change never sends a raw joint STEP to the
    // motors (which trips the onboard velocity/torque protection). No-op outside a switch.
#if G1_HAVE_ARCADE
    // 경고: 끈 빌드 바이트 동일을 위해 «if (!arc)» 바로 뒤 #endif 모양 그대로 — 이 사이에 줄을 넣지 말 것.
    if (!arc)
#endif
    g_loco.apply_switch_blend(action.data(), static_cast<int>(action.size()));
    // L1-2차: C++ 최종 위치 clamp (기계한계, gated). action.clip(process_actions)이 1차 방어이고
    // 이건 최종 출력 직전 보루 — 기본 off, sim2sim 검증 후 enable_pos_clamp:true로 켠다.
    // 모니터링 스냅샷 — 안전층이 실제로 값을 깎았는지 전/후 비교로 집계한다. 여기는 1kHz FSM
    // 스레드이므로 절대 I/O 를 하지 않는다(세기만; 출력은 exit() 요약). 29 float 복사는 무시할 비용.
    const int mon_n = static_cast<int>(action.size());
    std::array<float, 29> mon_pre{};
    const bool mon_on = (mon_n <= 29);
    if (mon_on) for (int i = 0; i < mon_n; ++i) mon_pre[i] = action[i];

    if (js_enable_pos_clamp_)
        js_clamp_position(action.data(), js_pos_lo_.data(), js_pos_hi_.data(),
                          static_cast<int>(action.size()));
    if (mon_on && js_enable_pos_clamp_) {
        mon_track(mon_pre.data(), action.data(), mon_n, mon_clamp_ticks_, mon_clamp_max_, mon_clamp_joint_);
        for (int i = 0; i < mon_n; ++i) mon_pre[i] = action[i];   // rate-limit 비교용 기준 갱신
    }
    // 출력 NaN/Inf 홀드 (항상 ON, 2026-09-09). L2 를 끄면서 js_rate_limit 이 겸하던 «NaN→이전값» 을 분리했다.
    // q_prev 는 enter() 에서 측정 pose 로 초기화되고 아래에서 매 틱 갱신되므로 체류 첫 틱부터 유효하다.
    // 1 kHz 스레드 — I/O 없이 세기만 한다(요약은 exit()).
    if (js_q_prev_valid_) {
        const int held = js_hold_nonfinite(action.data(), js_q_prev_.data(), static_cast<int>(action.size()));
        if (held > 0) ++mon_nan_hold_ticks_;
    }
    // L2: 관절 속도 rate-limit (gated, 기본 off). 출력 전용 — obs(last_action 등)는 raw action을
    // 그대로 읽으므로 parity 영향 없음. 비활성일 때도 q_prev는 계속 추적해서, 나중에 켤 때
    // stale q_prev로 인한 첫 틱 점프가 나지 않게 한다.
    if (js_enable_rate_limit_ && js_q_prev_valid_)
        js_rate_limit(action.data(), js_q_prev_.data(), js_max_step_.data(),
                      static_cast<int>(action.size()));
    else
        for (int i = 0; i < (int)action.size(); ++i) js_q_prev_[i] = action[i];
    if (mon_on && js_enable_rate_limit_ && js_q_prev_valid_)
        mon_track(mon_pre.data(), action.data(), mon_n, mon_rate_ticks_, mon_rate_max_, mon_rate_joint_);
    for(int i(0); i < env->robot->data.joint_ids_map.size(); i++) {
        lowcmd->msg_.motor_cmd()[env->robot->data.joint_ids_map[i]].q() = action[i];
    }
    // G1_OBS_CSV(기본 꺼짐): lowcmd 에 «실린» q · kp · kd 를 그대로 — 정책 스레드가 다음 틱 첫머리에 그 줄에 합친다.
    if (od && action.size() == 29 && env->robot->data.joint_ids_map.size() == 29) {
        std::array<float, 29> kp{}, kd{};
        for (int i = 0; i < 29; ++i) {
            const auto& mc = lowcmd->msg_.motor_cmd()[static_cast<int>(env->robot->data.joint_ids_map[i])];
            kp[i] = mc.kp();
            kd[i] = mc.kd();
        }
        g1::ObsDump::shared().record_out(od_from, od_proc.data(), action.data(), kp.data(), kd.data());
    }
    // 계측(기본 꺼짐). 명령을 다 실은 «뒤» 라 이 줄의 q_des 는 실제로 나가는 값과 같다.
    // g1::StateDump::shared() — 프로세스 공유 인스턴스. tick() 은 그 순간 활성인 이 State_Mimic
    // 의 run() 만 부르므로(FSM 은 한 번에 하나만 활성) 생산자는 여전히 하나뿐이다.
    if (g1::StateDump::shared().on()) {
        GaitAux aux = g_loco.probe(g_mode.mode());
        // 보정 «후» 중력 — 정책이 실제로 읽는 그 값. 재계산 아님, 그대로 나른다.
        const auto& pg = env->robot->data.projected_gravity_b;
        aux.pg_x = pg[0]; aux.pg_y = pg[1]; aux.pg_z = pg[2];
        g1::StateDump::shared().tick(FSMState::lowstate->msg_, lowcmd->msg_, aux);
    }
}

#if G1_HAVE_ARCADE
// ══ 아케이드 경로 (G1_ARCADE=1 ∧ Mimic_Masked) ═══════════════════════════════════════════════════════════════════════════
// 정책 틱 = 의도 칸 → core(전환 기계 + skill) → ORT → q_des 잠금(ArcadeLink · ArcadeHost). 옛 경로의 입력 폴링(g_poll_inputs ·
// g_poll_vr — 키보드 이동·모드·자세 키 · GuiCtrl 0x6704/0x6705 · VR · 리모컨 스틱·십자키) · 모드 전환 · slew · 클립 · mode5 · 사지 ·
// env->step() 을 부르지 않는다(설계 2B §5). FSM 전이(LT+B · p → Passive)는 CtrlFSM 이 그대로 본다.
// 남는 것: robot->update · z_fk · 기울기 · 넘어짐 관문(core 등급 — ArcadeGate.h) · qd 가드(감시 · crit 래치 · 낮은 자세 Passive) ·
// 상태 칸 v1(active_mode = core 모드) · 아케이드 상태 칸 · LoopDiag · SafetyLog 1 Hz(둘 다 로그 스레드가 찍는다 — ArcadeLogMailbox.h) ·
// run()(1 kHz pos_clamp · NaN 홀드 · q 기록 · StateDump) · registered_checks(+ 정책 감시: 100 ms 멈춤 · 추론 실패 5 틱 → Passive,
// ArcadeWatchdog.h) · E-stop.

// 생성자 끝(PD 를 걸기 전 · 정책 스레드 없음). 실패 = 기동 거부(die_startup — 이유는 critical 로그).
void State_Mimic::arcade_open_()
{
    const auto& rd = env->robot->data;
    if (rd.joint_stiffness.size() != 29 || rd.joint_damping.size() != 29) {
        spdlog::critical("[arcade] 기동 거부: 슬롯 '{}' 의 stiffness/damping 이 29 개가 아니다 ({}/{})", slot_name_,
                         rd.joint_stiffness.size(), rd.joint_damping.size());
        die_startup();
    }
    // 꾸러미를 읽기 전에: 코어도 제어기와 같은 스위치를 쓴다(끔 = 꾸러미의 action.clip · pos_clamp 를 쓰지 않는다)
    arcade::set_joint_target_clip(js_joint_target_clip_);
    spdlog::info("[arcade] joint_target_clip {} (config.yaml safety.joint_target_clip)", js_joint_target_clip_ ? "ON" : "OFF");
    g1::ArcadeLink::OpenArgs a;
    const char* bundle = std::getenv("G1_ARCADE_BUNDLE");
    a.bundle_dir = bundle ? bundle : "";
    a.slot_name = slot_name_;
    for (int i = 0; i < 29; ++i) { a.kp[i] = rd.joint_stiffness[i]; a.kd[i] = rd.joint_damping[i]; }
    a.joint_ids_map = rd.joint_ids_map;
    a.network_iface = g_network_iface;   // lo 가 아니면 ArcadeLink::open 이 G1_ARCADE_FAULT 를 거부한다(실기 주입 금지)
    std::string err, summary;
    auto* link = new g1::ArcadeLink();   // 프로세스 끝까지 산다(지우지 않는다 — env 와 같다)
    if (!link->open(a, err, summary)) {
        spdlog::critical("[arcade] 기동 거부: {}", err);
        spdlog::critical("  G1_ARCADE=1 · G1_ARCADE_BUNDLE={} · 슬롯 '{}'", a.bundle_dir.empty() ? "(없음)" : a.bundle_dir, slot_name_);
        die_startup();
    }
    g_arc = link;
    g_arc_owner = this;
    g_arc_log = new g1::ArcadeLogMailbox();   // 프로세스 끝까지 산다(g_arc 와 같다)
    spdlog::info("[arcade] {}", summary);
    if (const g1::arcade_wd::Fault& f = link->fault(); f.kind != g1::arcade_wd::Fault::None)
        spdlog::critical("[arcade] 🔴 시험 주입 켜짐 G1_ARCADE_FAULT={} — 정책 틱 {} 에서 {} (프로세스에 한 번). 실기 운용 금지 — 지우고 다시 띄울 것",
                         std::getenv("G1_ARCADE_FAULT"), f.tick,
                         f.kind == g1::arcade_wd::Fault::Stall ? fmt::format("{} ms 멈춤", f.arg)
                                                               : fmt::format("{} 틱 추론 실패(ok=false)", f.arg));
    // 묶음 · ORT 세션 · 예열이 끝난 뒤 — 지금 잡힌 쪽(모델 무게 · 세션)을 잠근다. 한도가 모자라면 생략, 실패해도 기동은 계속(R-B7)
    spdlog::info("[arcade] mlockall={}", g1::arcade_try_mlock_current());
    spdlog::warn("[arcade] 아케이드 경로 — 정책 틱 = core(의도 칸 {}). g1_ctrl 키보드 이동·모드·자세 키 · GUI/중계(0x6704/0x6705) · "
                 "VR · 리모컨 스틱은 정책에 안 닿는다. 넘어짐 관문 · qd_warn = core 안전 등급(폴백 모드 강제 없음)",
                 ARCADE_INTENT_PATH);
    if (std::getenv("G1_OBS_CSV"))
        spdlog::warn("[arcade] G1_OBS_CSV 는 아케이드 경로에서 기록하지 않는다(env->step 을 안 거친다) — q 는 G1_STATE_CSV 로");
    // 체류 시작 때 측정 자세가 비유한이면(arcade_enter_ 가 거부) 다음 FSM 틱에 Passive
    this->registered_checks.emplace_back(
        std::make_pair([]()->bool{ return g_arc && g_arc->refused(); }, FSMStringMap.right.at("Passive")));
    // 정책 스레드 감시(2026-11-09 결정): 마지막 정책 틱 뒤 100 ms 새 틱이 안 끝남(policy_stall) ∨ 추론 실패 5 틱 연속(inference_fail)
    // → Passive. 그동안 1 kHz 는 나이 확인 없이 직전 q_des 를 내고 있었다. 판정 = ArcadeWatchdog.h(첫 틱 전엔 안 봄). 감시용 새 스레드 없음.
    //    판정 = run()(1 kHz)이 래치(arc_dead_) — 그 틱에 kp 0 을 실어 보낸 뒤 여기서 Passive. 로그 · 사건 줄은 여기(트립 한 번).
    this->registered_checks.emplace_back(
        std::make_pair([this]()->bool{
            if (!arc_dead_) return false;
            const auto d = static_cast<g1::arcade_wd::Dead>(arc_dead_);
            if (!mon_exit_reason_) {   // 트립 한 번(이 FSM 틱 뒤 Passive) — 사건 줄은 다른 트립(bad_orientation)과 같은 자리
                mon_exit_reason_ = g1::arcade_wd::dead_reason(d);
                if (d == g1::arcade_wd::Dead::Stall) {
                    spdlog::error("[safety] policy_stall TRIPPED  마지막 정책 틱 뒤 {:.1f} ms (limit {:.0f}) -> kp 0 · Passive",
                                  arc_dead_age_ms_, g1::arcade_wd::STALL_LIMIT_NS * 1e-6);
                    g1::SafetyLog::shared().event("policy_stall", -1, "", arc_dead_age_ms_, g1::arcade_wd::STALL_LIMIT_NS * 1e-6f,
                                                  "-> Passive");
                } else {
                    spdlog::error("[safety] inference_fail TRIPPED  추론 실패 {} 틱 연속 (limit {}) -> kp 0 · Passive", arc_dead_streak_,
                                  g1::arcade_wd::FAIL_LIMIT);
                    g1::SafetyLog::shared().event("inference_fail", -1, "", static_cast<float>(arc_dead_streak_),
                                                  static_cast<float>(g1::arcade_wd::FAIL_LIMIT), "-> Passive");
                }
            }
            return true;
        }, FSMStringMap.right.at("Passive")));
}

// enter() — env->reset() 이 방금 update() 한 측정 상태로. 정책 스레드 전.
bool State_Mimic::arcade_enter_()
{
    g1::ArcadeSense m;
    g1::sense_of(env->robot->data, m);
    arc_dead_ = 0;                // 감시 래치 — 체류마다(ArcadeLink::enter 가 틱 건강도 0 으로)
    if (g_arc->enter(m, env->robot->data.default_joint_pos.data())) {
        const auto& roles = g_arc->host().role_names();
        const int r = g_arc->host().info().role;
        spdlog::info("[arcade] 체류 시작 — role {} · q_des = 측정 자세 · 의도 칸 기준선(재무장 = 축 중립 한 번)",
                     (r >= 0 && r < (int)roles.size()) ? roles[r] : std::string("?"));
        // 로그 스레드(보통 우선순위 — run_logger 가 SCHED_OTHER 로 내린다). 지난 체류 것은 exit 가 join 했다(혹시 남았으면 먼저 거둔다).
        arcade_exit_();
        arcade_log_running_.store(true);
        arcade_log_thread_ = std::thread([this] { g_arc_log->run_logger(arcade_log_running_); });
        return true;
    }
    // 측정 관절각에 비유한 값 — 체류를 시작하지 않는다. 잡지 않는다(kp 0 — Passive 와 같은 감쇠만), 다음 FSM 틱의 검사가 Passive 로.
    for (auto& mc : lowcmd->msg_.motor_cmd()) mc.kp() = 0;
    if (!mon_exit_reason_) mon_exit_reason_ = "arcade_nonfinite_pose";
    spdlog::critical("[arcade] 측정 관절각에 비유한 값 — 아케이드 체류를 시작하지 않는다 (kp 0) -> Passive");
    return false;
}

// exit()(FSM 스레드, 정책 스레드 join 뒤) — 로그 스레드를 깨워(100 ms 를 기다리지 않게) 마지막 창을 찍고 끝나기를 기다린다.
void State_Mimic::arcade_exit_()
{
    if (!arcade_log_thread_.joinable()) return;
    arcade_log_running_.store(false);
    g_arc_log->wake();
    arcade_log_thread_.join();
}

// 정책 스레드 — 아케이드 qd 가드. 옛 1867-1952 의 감시 · crit 래치 · 낮은 자세 Passive 를 그대로 두고, warn 래치의 풀기 · 처분만
// core 등급으로 판정한다(ArcadeGate.h qd_warn_verdict). g_mode.force · g_m5.press 는 부르지 않는다.
// 로그 · SafetyLog 사건은 여기서 쓰지 않는다(spdlog 동기 · fprintf+fflush = write syscall — 100 ms 감시기 아래 거짓 policy_stall 이 될
// 수 있다): 사건 칸을 채워 우편함 고리에 넣고(할당 · 시스템 콜 0) 로그 스레드가 같은 줄을 찍는다(ArcadeLink.cpp arcade_event_emit).
void State_Mimic::arcade_qd_guard_(const g1::arcade_gate::CoreSafety& cs)
{
    const auto& jv = env->robot->data.joint_vel;
    const int qd_j = js_qd_argmax(jv.data(), (int)jv.size());
    const float qd_now = (qd_j >= 0) ? std::fabs(jv[qd_j]) : 0.0f;
    if (qd_j >= 0 && std::isfinite(qd_now) && qd_now > mon_qd_max_) { mon_qd_max_ = qd_now; mon_qd_joint_ = qd_j; }
    if (!js_enable_qd_guard_) return;
    const int sev = js_qd_severity_v(jv.data(), std::min((int)jv.size(), 29), js_qd_warn_v_.data(), js_qd_crit_v_.data());
    const bool warn_before = js_qd_warn_latched_;
    bool crit_l = js_qd_crit_latched_.load();
    const bool crit_before = crit_l;
    js_qd_step(sev, js_over_ticks_, js_warn_run_, js_crit_run_, js_qd_warn_latched_, crit_l);
    if (crit_l) js_qd_crit_latched_.store(true);   // registered_check 가 Passive 로(하드 보호, 등급 무관)
    // 사건 한 건 → 우편함 고리(이름 · 처분 글 = 고정 칸, 관절 이름 = 정적 표 포인터, 시각 = 지금). 고리가 차면 버리고 계수만.
    auto post = [&](g1::ArcadeSafetyEvent::Kind kind, const char* name, const char* verdict, float limit) {
        g1::ArcadeSafetyEvent e{};
        e.kind = kind;
        g1::arcade_copy_text(e.name, name);
        g1::arcade_copy_text(e.verdict, verdict);
        e.joint = qd_j;
        e.jname = jname(qd_j);
        e.value = qd_now;
        e.limit = limit;
        e.over_ticks = js_over_ticks_;
        e.mode = cs.mode;
        e.safety_class = cs.safety_class;
        e.holds_qd = cs.holds_qd;
        e.z_fk = g_z_fk;
        e.tilt_deg = g_tilt.value();
        e.wall = g1::SafetyLog::wall_now();          // system_clock — vDSO
        e.mono_ns = g1::arcade_wd::now_ns();         // steady_clock — vDSO
        (void)g_arc_log->post_event(e);
    };
    if (!crit_before && crit_l) {
        const float lim = (qd_j >= 0 && qd_j < 29) ? js_qd_crit_v_[qd_j] : js_qd_crit_;
        post(g1::ArcadeSafetyEvent::QdCrit, "qd_crit", "-> Passive", lim);
    }
    if (!js_qd_warn_latched_) return;
    const g1::arcade_gate::QdWarn v = g1::arcade_gate::qd_warn_verdict(cs, mode_table::row(fallback_mode_), g_z_fk, g_tilt.value());
    if (v == g1::arcade_gate::QdWarn::Release) { js_qd_warn_latched_ = false; return; }   // core 가 걷기(폴백 모드)로 돌아왔다
    const bool to_passive = (v == g1::arcade_gate::QdWarn::Passive);
    if (!warn_before) {
        if (to_passive) post(g1::ArcadeSafetyEvent::QdWarnPassive, "qd_warn", "-> Passive. 복귀=p→f→m", js_qd_warn_);
        else            post(g1::ArcadeSafetyEvent::QdWarnHold, "qd_warn", "-> 처분 보류(아케이드)", js_qd_warn_);
    }
    if (to_passive && !js_lowpose_passive_.exchange(true) && warn_before)
        post(g1::ArcadeSafetyEvent::QdWarnLowpose, "qd_warn_lowpose", "-> Passive. 복귀=p→f→m", js_qd_warn_);
}

// 정책 스레드 본체(enter() 의 정책 스레드가 rtprio 를 올린 직후 부른다). 체류 하나 = 이 함수 한 번.
// 박자 = arcade_wd::next_deadline — 밀리면(멈춤 · 과부하) 놓친 틱을 몰아 돌리지 않고 «늦게 끝난 시각 + dt» 로 다시 잡는다(놓친 수는
// 로그). 멈춤 · 연속 추론 실패의 처분은 FSM 1 kHz 의 등록된 검사(arcade_open_ — Passive). 이 스레드는 로그를 찍지 않는다: 창(1 s)이
// 닫히면 우편함(ArcadeLogMailbox.h)에 넣기만 — spdlog(동기) · SafetyLog(fflush)는 로그 스레드가.
void State_Mimic::arcade_policy_loop_()
{
    using clock = std::chrono::steady_clock;
    g1::arcade_pretouch_stack();   // 스택 256 KiB 선터치 — 이 스레드 스택은 생성자 mlockall 뒤에 생겨 안 잠겼다(ArcadeLink.h)
    g1::ArcadeLink& A = *g_arc;
    const int64_t dt_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(env->step_dt)).count();
    int64_t deadline = g1::arcade_wd::now_ns();   // 이번 틱이 깨어나기로 한 시각(첫 틱 = 지금)
    LoopDiag diag(env->step_dt * 1000.0, 1.0);   // 옛 루프와 같은 속도계 — 구간 이름만 아케이드 것으로
    static const char* SEG[6] = {"intent", "safe", "core", "-", "-", "status"};
    auto d_prev = clock::now();
    bool d_first = true;
    int bad_ticks = 0;            // 창 안 TickOut.ok == false(추론 실패 · 비유한 q_des — 1 kHz 는 직전 q). 못 실으면 다음 창으로 이어 쌓는다
    uint32_t skipped = 0;         // 창 안 밀려서 건너뛴 틱 수(next_deadline). 같은 규칙
    g1::ArcadeSense sense;
    // 창 하나 = 우편함 항목 하나(할당 · 락 · 시스템 콜 0). 칸이 차 있으면 버리고 계수(bad · skipped · 버린 이벤트)만 다음 창으로 이어 간다.
    auto post_window = [&] {
        g1::ArcadeLogItem it{};
        diag.format(it.diag, sizeof it.diag, SEG);
        it.overrun = diag.overrun() > 0;
        it.bad_ticks = bad_ticks;
        it.skipped_ticks = skipped;
        it.clamp_ticks = mon_clamp_ticks_; it.clamp_max = mon_clamp_max_; it.clamp_joint = mon_clamp_joint_;
        it.rate_ticks = mon_rate_ticks_;   it.rate_max = mon_rate_max_;   it.rate_joint = mon_rate_joint_;
        it.tilt_deg = mon_tilt_max_deg_;
        it.jname = &jname;
        it.dropped_event_bits = A.window_dropped_bits();     // 정책 스레드 소유 계수 — 여기(정책 스레드)서 읽는다
        it.dropped_event_count = A.window_dropped_count();
        it.pick_count = A.pick_count();
        it.pick_refused = A.pick_refused();
        it.picks = A.picks();
        if (g_arc_log->post(it)) {
            bad_ticks = 0;
            skipped = 0;
            A.clear_window_dropped();
        }
        diag.reset();
    };
    while (policy_thread_running)
    {
        const auto d_t0 = clock::now();
        env->robot->update();     // 이 틱의 측정 — z_fk · 기울기 · 관문 · core 가 모두 이 한 번 읽은 값을 본다
        const auto& rd = env->robot->data;
        g_z_fk = g1::z_fk(rd.joint_pos.data(), rd.root_quat_w);
        g_tilt.update({rd.projected_gravity_b[0], rd.projected_gravity_b[1], rd.projected_gravity_b[2]});
        {   // 넘어짐 관문 = core 의 지난 틱 안전 등급 · 명령 직립(옛 경로의 g_mode 행 대신, 2b-facts B14)
            const g1::arcade_gate::CoreSafety cs = A.core_safety();
            g_recent_high.update(g_z_fk, g_tilt.raw(), g_tilt.value(), g1::arcade_gate::memory_upright(cs));
            orient_gate_.store(g1::arcade_gate::orient_gate(cs, g_recent_high.value()));
        }
        g1::sense_of(rd, sense);
        const g1::ArcadeLink::Tick t = A.tick(sense);   // 의도 칸 → poll → core begin_tick → ORT → end_tick → q_des 잠금 · 틱 건강 기록
        ++env->episode_length;                          // 체류 시간(exit 요약) — 옛 경로는 env->step() 이 센다
        if (!t.out.ok) ++bad_ticks;
        const auto d_t_core = clock::now();
        arcade_qd_guard_(A.core_safety());              // 이 틱 core 가 고른 skill 의 등급으로(«그 순간의 모드»)
        const auto d_t_safe = clock::now();
        ++g_status_tick;
        g1::masked_status::MaskedStatusWriter::shared().write(g_status_frame(
            t.out.info.mode, getState(),
            g1::masked_status::safety_level(js_qd_crit_latched_.load(), js_qd_warn_latched_)));
        A.write_status(t, getState(), g_tilt.value(), js_qd_warn_latched_, js_qd_crit_latched_.load());
        const auto d_t1 = clock::now();
        {
            auto ms = [](clock::time_point a, clock::time_point b) {
                return std::chrono::duration<double, std::milli>(b - a).count();
            };
            diag.seg(0, t.poll_us * 1e-3);
            diag.seg(1, ms(d_t_core, d_t_safe));
            diag.seg(2, t.out.tick_us * 1e-3);
            diag.seg(5, ms(d_t_safe, d_t1));
            diag.tick(ms(d_t0, d_t1), d_first ? 0.0 : ms(d_prev, d_t0));
            d_prev = d_t0; d_first = false;
            if (diag.window_closed()) post_window();
        }
        if (!policy_thread_running) break;   // exit() 가 기다리는 중 — 한 틱을 더 자지 않는다(FSM 스레드가 join 에서 덜 멈춘다)
        deadline = g1::arcade_wd::next_deadline(deadline, g1::arcade_wd::now_ns(), dt_ns, skipped);
        std::this_thread::sleep_until(clock::time_point(std::chrono::duration_cast<clock::duration>(std::chrono::nanoseconds(deadline))));
    }
    // 체류 끝(감시 Passive · p · E-stop): 닫히지 않은 마지막 창도 싣는다 — 멈춤 · 추론 실패로 끝났다면 그 직전 틱들(늦은 틱의 work ·
    // period)이 여기 있다. 로그 스레드는 exit 에서 이 스레드 join «뒤» 에 마지막으로 칸을 비운다.
    if (diag.ticks() > 0) post_window();
}
#endif  // G1_HAVE_ARCADE
