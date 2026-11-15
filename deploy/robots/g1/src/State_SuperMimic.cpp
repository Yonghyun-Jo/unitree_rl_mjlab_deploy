#include "State_SuperMimic.h"
#include "RtPriority.h"
#include "unitree_articulation.h"
#include "DeployFeatures.h"
#include "SafetyPolicy.h"           // ORIENT_TRIP_RAD (넘어짐 한계 — State_Mimic 과 같은 값)
#include "SafetyLog.h"
#include "StateDump.h"
#include "MaskedLocoController.h"   // GaitAux (StateDump 의 덧붙임 열 — 다른 상태와 같은 머리를 써야 한다)
#include "isaaclab/envs/mdp/observations/observations.h"
#include "isaaclab/envs/mdp/actions/joint_actions.h"
#include <cnpy.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

extern std::string g_network_iface;   // main.cpp — IMU 보정을 sim(lo)에 걸지 않으려고 읽는다

namespace sm = g1::smimic;

// ── 정책 스레드가 쓰고 관측 항이 읽는 참조 열 ────────────────────────────────────────────────
// 관측 항은 env->step() 안(= 정책 스레드)에서만 불린다. FSM 스레드는 이것을 읽지 않는다(orient_gate_ 원자값만).
namespace {
struct RefState {
    sm::Stream stream;
    int k = 0;              // 지금 프레임 (틱마다 +1, 끝에서 멈춤)
    int n_blend = 0;        // 앞쪽 이음 구간 프레임 수
    int clip = -1;          // 이 열이 싣고 있는 클립(−1 = 기본 자세로 가는 열)
} g_ref;

[[noreturn]] inline void die_startup()
{
    spdlog::default_logger()->flush();
    std::_Exit(1);
}

inline std::filesystem::path trim_sep(std::filesystem::path p)
{
    std::string s = p.string();
    while (!s.empty() && (s.back() == '/' || s.back() == '\\')) s.pop_back();
    return std::filesystem::path(s);
}

static const char* const SM_JOINT_NAME[29] = {
    "L_hip_pitch","L_hip_roll","L_hip_yaw","L_knee","L_ankle_pitch","L_ankle_roll",
    "R_hip_pitch","R_hip_roll","R_hip_yaw","R_knee","R_ankle_pitch","R_ankle_roll",
    "waist_yaw","waist_roll","waist_pitch",
    "L_sh_pitch","L_sh_roll","L_sh_yaw","L_elbow","L_wr_roll","L_wr_pitch","L_wr_yaw",
    "R_sh_pitch","R_sh_roll","R_sh_yaw","R_elbow","R_wr_roll","R_wr_pitch","R_wr_yaw"};
inline const char* sm_jname(int i) { return (i >= 0 && i < 29) ? SM_JOINT_NAME[i] : "?"; }

// 클립 npz: joint_pos (n,29) · joint_vel (n,29) · root_quat_w (n,4) [없으면 body_quat_w (n,B,4) 의 body 0] · fps = 50.
// [start_s, end_s] 구간만 싣는다. 형식이 다르면 예외 — 호출부가 «모터 전» 에 기동을 거부한다.
State_SuperMimic::Clip load_clip(const std::string& path, const std::string& name, float start_s, float end_s)
{
    cnpy::npz_t z = cnpy::npz_load(path);
    auto need = [&](const char* k) -> cnpy::NpyArray& {
        if (!z.count(k)) throw std::runtime_error(std::string("키 '") + k + "' 가 없다");
        return z[k];
    };
    cnpy::NpyArray& jp = need("joint_pos");
    cnpy::NpyArray& jv = need("joint_vel");
    if (jp.shape.size() != 2 || jp.shape[1] != 29 || jp.word_size != sizeof(float) ||
        jv.shape != jp.shape || jv.word_size != sizeof(float))
        throw std::runtime_error("joint_pos/joint_vel 이 (n, 29) float32 가 아니다");
    const size_t n = jp.shape[0];
    const float* quat = nullptr; size_t qstride = 4;
    if (z.count("root_quat_w")) {
        cnpy::NpyArray& rq = z["root_quat_w"];
        if (rq.shape.size() != 2 || rq.shape[0] != n || rq.shape[1] != 4 || rq.word_size != sizeof(float))
            throw std::runtime_error("root_quat_w 가 (n, 4) float32 가 아니다");
        quat = rq.data<float>();
    } else {
        cnpy::NpyArray& bq = need("body_quat_w");
        if (bq.shape.size() != 3 || bq.shape[0] != n || bq.shape[2] != 4 || bq.word_size != sizeof(float))
            throw std::runtime_error("body_quat_w 가 (n, B, 4) float32 가 아니다");
        quat = bq.data<float>(); qstride = bq.shape[1] * 4;
    }
    if (z.count("fps")) {
        cnpy::NpyArray& f = z["fps"];
        double fps = 0.0;
        if (f.word_size == sizeof(double)) fps = f.data<double>()[0];
        else if (f.word_size == sizeof(float)) fps = f.data<float>()[0];
        else fps = static_cast<double>(f.data<int64_t>()[0]);
        if (std::fabs(fps - 50.0) > 1e-6) throw std::runtime_error("fps 가 50 이 아니다 (" + std::to_string(fps) + ")");
    }
    const int f0 = std::clamp(static_cast<int>(std::lround(start_s / sm::DT)), 0, static_cast<int>(n) - 1);
    const int f1 = (end_s <= 0.0f) ? static_cast<int>(n)
                                   : std::clamp(static_cast<int>(std::lround(end_s / sm::DT)) + 1, f0 + 1, static_cast<int>(n));
    if (f1 - f0 < 50) throw std::runtime_error("구간이 1 s 보다 짧다");
    State_SuperMimic::Clip c;
    c.name = name;
    c.q.assign(jp.data<float>() + static_cast<size_t>(f0) * 29, jp.data<float>() + static_cast<size_t>(f1) * 29);
    c.qd.assign(jv.data<float>() + static_cast<size_t>(f0) * 29, jv.data<float>() + static_cast<size_t>(f1) * 29);
    c.quat.reserve(f1 - f0);
    for (int i = f0; i < f1; ++i) {
        const float* q = quat + static_cast<size_t>(i) * qstride;   // (w, x, y, z)
        c.quat.push_back(Eigen::Quaternionf(q[0], q[1], q[2], q[3]).normalized());
    }
    for (float v : c.q)  if (!std::isfinite(v)) throw std::runtime_error("joint_pos 에 유한하지 않은 값");
    for (float v : c.qd) if (!std::isfinite(v)) throw std::runtime_error("joint_vel 에 유한하지 않은 값");
    return c;
}
}  // namespace

// ── 관측 항: goal 640칸 (학습 goal 그룹의 command · motion_anchor_ori_b) ──────────────────────
namespace isaaclab
{
namespace mdp
{

REGISTER_OBSERVATION(smimic_command)
{
    std::vector<float> out(sm::GOAL_JOINT_DIM, 0.0f);
    if (g_ref.stream.n() == 0) return out;   // 기동 시 계약 대조 전(참조 열이 아직 없다) — 폭만 맞춘다
    float ori[sm::GOAL_ORI_DIM];
    sm::goal(g_ref.stream, g_ref.k, env->robot->data.root_quat_w, out.data(), ori);
    return out;
}

REGISTER_OBSERVATION(smimic_anchor_ori)
{
    std::vector<float> out(sm::GOAL_ORI_DIM, 0.0f);
    if (g_ref.stream.n() == 0) return out;
    float joint[sm::GOAL_JOINT_DIM];
    sm::goal(g_ref.stream, g_ref.k, env->robot->data.root_quat_w, joint, out.data());
    return out;
}

}  // namespace mdp
}  // namespace isaaclab


State_SuperMimic::State_SuperMimic(int state_mode, std::string state_string)
: FSMState(state_mode, state_string)
{
    auto cfg = param::config["FSM"][state_string];
    // 🔴 이 상태는 «G1_SMIMIC_SLOT 을 줬을 때만» 켜진다(런처 --smimic). 안 주면 아무것도 읽지 않는다 — ONNX 세션 · 클립 ·
    //    스레드 · 검사 0. 이유: SuperMimic 가중치는 git 에 없어 로봇에 따로 보내는데, 여기서 무조건 읽으면 가중치가 없는
    //    기계에서 g1_ctrl 전체(= mode 1~9 실행까지)가 기동을 거부한다. 기존 실행 경로는 이 상태가 없는 것과 같아야 한다.
    //    꺼져 있을 때 키 u 로 들어오면 한 줄 알리고 FixStand 로 되돌아간다(명령·gain 을 건드리지 않는다).
    const char* env_slot = std::getenv("G1_SMIMIC_SLOT");
    if (!env_slot || !*env_slot) {
        disabled_ = true;
        spdlog::info("[smimic] 꺼짐 — G1_SMIMIC_SLOT 이 없다(런처 --smimic <슬롯> 으로 켠다). 아무것도 싣지 않는다");
        this->registered_checks.clear();   // 조이스틱·키보드 전이도 필요 없다 — 들어오면 곧바로 FixStand 로
        this->registered_checks.emplace_back(std::make_pair([]()->bool{ return true; }, FSMStringMap.right.at("FixStand")));
        return;
    }
    // 슬롯 고르기 — 파일을 안 고치고 A/B/C 를 바꾼다(G1_POLICY_SLOT 과 같은 방식, 이 상태 전용 변수).
    // config.yaml 의 policy_dir 은 «슬롯들이 있는 부모 폴더» 를 알려 주는 데만 쓴다.
    std::string slot_name = env_slot;
    std::string policy_cfg = cfg["policy_dir"].as<std::string>();
    policy_cfg = (trim_sep(policy_cfg).parent_path() / slot_name).string() + "/";
    spdlog::warn("[smimic] G1_SMIMIC_SLOT='{}' -> {}", slot_name, policy_cfg);
    {
        std::filesystem::path probe = policy_cfg;
        if (probe.is_relative()) probe = param::proj_dir / probe;
        if (!std::filesystem::exists(probe / "exported" / "policy.onnx") ||
            !std::filesystem::exists(probe / "params" / "deploy.yaml")) {
            spdlog::critical("[smimic] 슬롯이 없거나 덜 찼다(exported/policy.onnx · params/deploy.yaml): {}", probe.string());
            spdlog::critical("         G1_SMIMIC_SLOT='{}'. 있는 슬롯:", slot_name.empty() ? std::string("(미지정)") : slot_name);
            std::error_code ec;
            for (const auto& e : std::filesystem::directory_iterator(trim_sep(probe).parent_path(), ec))
                if (e.is_directory() && std::filesystem::exists(e.path() / "exported" / "policy.onnx"))
                    spdlog::critical("           - {}", e.path().filename().string());
            die_startup();
        }
    }
    std::filesystem::path policy_dir = policy_cfg;
    if (policy_dir.is_relative()) policy_dir = param::proj_dir / policy_dir;
    policy_dir = trim_sep(policy_dir);
    if (slot_name.empty()) slot_name = policy_dir.filename().string();
    slot_name_ = slot_name;
    spdlog::info("[slot] G1_SMIMIC_SLOT='{}'  ({})", slot_name_, policy_dir.string());

    auto articulation = std::make_shared<g1::G1Articulation<LowState_t::SharedPtr>>(FSMState::lowstate);
    auto dcfg = YAML::LoadFile((policy_dir / "params" / "deploy.yaml").string());

    // config 계약: 이 슬롯이 요구하는 C++ 기능을 이 바이너리가 아는가 (State_Mimic 과 같은 방식).
    if (dcfg["requires"] && dcfg["requires"].IsSequence()) {
        std::vector<std::string> req;
        for (const auto& n : dcfg["requires"]) req.push_back(n.as<std::string>());
        const auto miss = g1_features::missing(req);
        if (!miss.empty()) {
            spdlog::critical("[deploy 계약] {}", g1_features::explain(miss, slot_name_));
            die_startup();
        }
        spdlog::info("[deploy 계약] 슬롯 '{}' 요구 기능 {}개 전부 지원", slot_name_, req.size());
    } else {
        spdlog::critical("[deploy 계약] 슬롯 '{}' 에 requires: 가 없다 — SuperMimic 슬롯은 반드시 선언한다", slot_name_);
        die_startup();
    }

    env = std::make_unique<isaaclab::ManagerBasedRLEnv>(dcfg, articulation);
    env->alg = std::make_unique<isaaclab::OrtRunner>(policy_dir / "exported" / "policy.onnx");
    // obs 계약을 «모터가 돌기 전에» 대조한다 (항 목록·순서·차원·history — ONNX metadata 의 obs_contract).
    try {
        std::vector<isaaclab::ObsTermSpec> obs_terms;
        for (const auto& t : env->observation_manager->group_terms("obs"))
            obs_terms.push_back({t.name, t.train_name, t.dim(), t.history_length});
        std::unordered_map<std::string, std::vector<float>> declared;
        for (const auto& kv : env->observation_manager->declared_sizes())
            declared[kv.first] = std::vector<float>(kv.second);
        env->alg->verify_inputs(declared, obs_terms);
        const auto* ort = dynamic_cast<const isaaclab::OrtRunner*>(env->alg.get());
        if (!ort || ort->obs_contract().empty())
            throw std::runtime_error("ONNX 에 obs_contract 가 없다 — SuperMimic 슬롯은 계약이 구워진 ONNX 만 받는다");
    } catch (const std::exception& e) {
        spdlog::critical("[obs contract] {}", e.what());
        spdlog::critical("  정책: {}", (policy_dir / "exported" / "policy.onnx").string());
        spdlog::critical("  계약: {}", (policy_dir / "params" / "deploy.yaml").string());
        die_startup();
    }
    if (env->robot->data.joint_ids_map.size() != 29 || env->robot->data.default_joint_pos.size() != 29) {
        spdlog::critical("[smimic] 슬롯 '{}' 의 joint_ids_map / default_joint_pos 가 29 가 아니다", slot_name_);
        die_startup();
    }

    // 클립 목록 — 형식·파일이 틀리면 여기서(PD 를 걸기 전) 기동을 거부한다.
    const YAML::Node sc = dcfg["smimic"];
    if (!sc || !sc["clips"] || !sc["clips"].IsSequence() || sc["clips"].size() == 0) {
        spdlog::critical("[smimic] 슬롯 '{}' 의 deploy.yaml 에 smimic.clips 목록이 없다", slot_name_);
        die_startup();
    }
    try {
        if (sc["blend"]) {
            if (sc["blend"]["min_s"])     blend_min_s_ = sc["blend"]["min_s"].as<float>();
            if (sc["blend"]["max_s"])     blend_max_s_ = sc["blend"]["max_s"].as<float>();
            if (sc["blend"]["avg_speed"]) blend_avg_speed_ = sc["blend"]["avg_speed"].as<float>();
        }
        if (!(blend_min_s_ >= 0.5f && blend_max_s_ >= blend_min_s_ && blend_avg_speed_ > 0.05f))
            throw std::runtime_error("smimic.blend 값이 이상하다 (min_s ≥ 0.5 · max_s ≥ min_s · avg_speed > 0.05)");
        for (const auto& n : sc["clips"]) {
            const std::string name = n["name"].as<std::string>();
            std::filesystem::path p = n["file"].as<std::string>();
            if (!p.is_absolute()) p = policy_dir / "params" / p;
            const float s0 = n["start_s"] ? n["start_s"].as<float>() : 0.0f;
            const float s1 = n["end_s"] ? n["end_s"].as<float>() : 0.0f;
            try {
                Clip c = load_clip(p.string(), name, s0, s1);
                // 구간 첫 프레임은 선 자세여야 한다 — 클립의 진행 방향을 로봇 방향에 맞출 때 yaw 를 거기서 읽는다.
                const float tilt0 = sm::tilt_rad(c.quat.front()) * 57.29578f;
                if (tilt0 > 25.0f)
                    throw std::runtime_error("구간 첫 프레임 골반 기울기 " + std::to_string(tilt0) + "° > 25° — 선 자세에서 시작하는 구간만 받는다");
                spdlog::info("[smimic] 클립 {} «{}»  {:.1f} s ({} 프레임)  첫 프레임 기울기 {:.1f}°",
                             clips_.size(), name, c.n() * sm::DT, c.n(), tilt0);
                clips_.push_back(std::move(c));
            } catch (const std::exception& e) {
                spdlog::critical("[smimic] 클립 «{}» ({}) 를 못 읽는다: {}", name, p.string(), e.what());
                die_startup();
            }
        }
    } catch (const std::exception& e) {
        spdlog::critical("[smimic] 슬롯 '{}' 의 smimic 블록이 틀렸다: {}", slot_name_, e.what());
        die_startup();
    }
    spdlog::info("[smimic] 슬롯 '{}' 클립 {} 개 · 이음 {:.1f}~{:.1f} s (평균 {:.2f} rad/s)",
                 slot_name_, clips_.size(), blend_min_s_, blend_max_s_, blend_avg_speed_);

    load_safety_cfg(dcfg["safety"]);

    this->registered_checks.emplace_back(
        std::make_pair(
            [this]()->bool{ // 넘어짐 — 참조가 선 자세일 때만 판정한다(바닥 동작 클립은 기울어지는 것이 정상)
                const auto & g = env->robot->data.projected_gravity_b;
                const float tilt_deg = std::acos(std::clamp(-g[2], -1.0f, 1.0f)) * 57.29578f;
                if (tilt_deg > mon_tilt_max_deg_) mon_tilt_max_deg_ = tilt_deg;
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
}

void State_SuperMimic::load_safety_cfg(const YAML::Node& s)
{
    js_enable_pos_clamp_ = js_enable_rate_limit_ = js_enable_qd_guard_ = false;
    if (!s || !s.IsMap()) { spdlog::warn("[safety] no safety block -> disabled"); return; }
    auto read_per_joint = [&](const char* key, std::array<float,29>& out) -> bool {
        if (!s[key]) return false;
        std::vector<float> v;
        if (s[key].IsSequence()) for (const auto& e : s[key]) v.push_back(e.as<float>());
        else v.push_back(s[key].as<float>());
        return js_expand_per_joint(v.data(), (int)v.size(), out.data(), 29);
    };
    try {   // L1: 위치 clamp (기본 off — 이 정책은 관절 한계 밖 목표를 토크 명령처럼 쓴다. deploy.yaml 주석 참고)
        const bool lo = read_per_joint("pos_min", js_pos_lo_), hi = read_per_joint("pos_max", js_pos_hi_);
        bool ok = lo && hi;
        for (int i = 0; ok && i < 29; ++i) ok = js_pos_lo_[i] < js_pos_hi_[i];
        js_enable_pos_clamp_ = ok && s["enable_pos_clamp"] && s["enable_pos_clamp"].as<bool>();
    } catch (const std::exception& e) { js_enable_pos_clamp_ = false; spdlog::warn("[safety] pos parse err: {}", e.what()); }
    try {   // L2: 명령 rate-limit (run() 은 1 kHz → dt 0.001)
        const bool have = read_per_joint("vel_max", js_vel_max_v_);
        bool ok = have;
        for (int i = 0; ok && i < 29; ++i) ok = js_vel_max_v_[i] > 0.0f;
        if (ok) for (int i = 0; i < 29; ++i) js_max_step_[i] = js_vel_max_v_[i] * 0.001f;
        js_enable_rate_limit_ = ok && s["enable_rate_limit"] && s["enable_rate_limit"].as<bool>();
    } catch (const std::exception& e) { js_enable_rate_limit_ = false; spdlog::warn("[safety] rate parse err: {}", e.what()); }
    try {   // L3: 측정 qd 감시 — warn 은 기록만(돌아갈 «안전 모드» 가 없다), crit 은 Passive
        const bool hw = read_per_joint("qd_warn", js_qd_warn_v_), hc = read_per_joint("qd_crit", js_qd_crit_v_);
        js_over_ticks_ = std::max(1, s["over_ticks"] ? s["over_ticks"].as<int>() : 5);
        bool ok = hw && hc;
        for (int i = 0; ok && i < 29; ++i) ok = (js_qd_warn_v_[i] > 0.f) && (js_qd_crit_v_[i] > js_qd_warn_v_[i]);
        js_enable_qd_guard_ = ok && s["enable_qd_guard"] && s["enable_qd_guard"].as<bool>();
    } catch (const std::exception& e) { js_enable_qd_guard_ = false; spdlog::warn("[safety] qd parse err: {}", e.what()); }
    spdlog::info("[safety] pos_clamp {} · rate_limit {} · qd_guard {} (warn = 기록만, crit {}~{} rad/s {}틱 → Passive)",
                 js_enable_pos_clamp_ ? "ON" : "OFF", js_enable_rate_limit_ ? "ON" : "OFF", js_enable_qd_guard_ ? "ON" : "OFF",
                 js_enable_qd_guard_ ? *std::min_element(js_qd_crit_v_.begin(), js_qd_crit_v_.end()) : 0.f,
                 js_enable_qd_guard_ ? *std::max_element(js_qd_crit_v_.begin(), js_qd_crit_v_.end()) : 0.f, js_over_ticks_);
}

void State_SuperMimic::enter()
{
    if (disabled_) {   // 꺼짐: lowcmd(직전 상태의 명령·gain)를 그대로 둔 채 다음 틱에 FixStand 로 돌아간다
        printf("\r\n[smimic] 꺼져 있다 — 런처에 --smimic <슬롯> 을 줘야 켜진다. FixStand 로 되돌아간다\r\n");
        fflush(stdout);
        return;
    }
    for (int i = 0; i < (int)env->robot->data.joint_stiffness.size(); i++)
    {
        lowcmd->msg_.motor_cmd()[i].kp() = env->robot->data.joint_stiffness[i];
        lowcmd->msg_.motor_cmd()[i].kd() = env->robot->data.joint_damping[i];
        lowcmd->msg_.motor_cmd()[i].dq() = 0;
        lowcmd->msg_.motor_cmd()[i].tau() = 0;
    }
    {   // IMU 장착 편향 보정 (config.yaml imu_cal — sim(lo)에는 걸지 않는다. State_Mimic 과 같은 규칙)
        const YAML::Node ic = param::config["imu_cal"];
        if (ic && ic.IsMap())
            imu_cal_.set(ic["pitch_deg"] ? ic["pitch_deg"].as<float>() : 0.0f,
                         ic["roll_deg"]  ? ic["roll_deg"].as<float>()  : 0.0f);
        if (imu_cal_.on() && !g1::ImuCal::applies_to_network(g_network_iface)) imu_cal_.set(0.0f, 0.0f, "lo");
        const bool env_override = imu_cal_.set_from_env();
        spdlog::info("[imu_cal] {}{}", imu_cal_.describe(), env_override ? "  ← 환경변수 override" : "");
        if (auto* art = dynamic_cast<g1::G1Articulation<LowState_t::SharedPtr>*>(env->robot.get()))
            art->imu_cal = imu_cal_;
    }
    g1::SafetyLog::shared().open_from_env();
    g1::SafetyLog::shared().stay_enter(getStateString().c_str());
    g1::StateDump::shared().open_from_env("G1_STATE_CSV", GaitAux::header());

    // 이 체류의 첫 참조 = «지금 잰 자세 → 기본 자세(골반은 지금 방향 그대로 수직)» 를 이은 뒤 유지.
    env->robot->update();
    const auto& rd = env->robot->data;
    float q_meas[29], q_stand[29];
    for (int i = 0; i < 29; ++i) { q_meas[i] = rd.joint_pos[i]; q_stand[i] = rd.default_joint_pos[i]; q_enter_[i] = q_meas[i]; }
    const Eigen::Quaternionf Q_meas = rd.root_quat_w.normalized();
    g_ref.stream.clear();
    g_ref.n_blend = sm::blend_frames(q_meas, q_stand, blend_min_s_, blend_max_s_, blend_avg_speed_);
    sm::append_blend(g_ref.stream, q_meas, Q_meas, q_stand, sm::yaw_only(Q_meas), g_ref.n_blend);
    sm::append_hold(g_ref.stream);
    g_ref.k = 0;
    g_ref.clip = -1;

    first_step_done_.store(false);
    env->reset();   // 관측 이력 10칸을 지금 값으로 채운다 (last_action = 0 — 학습의 에피소드 시작과 같다)
    for (int i = 0; i < 29; ++i) js_q_prev_[i] = rd.joint_pos[i];
    js_q_prev_valid_ = true;
    js_qd_crit_latched_ = false;
    js_qd_warn_latched_ = false;
    js_warn_run_ = js_crit_run_ = 0;
    orient_gate_.store(true);
    mon_clamp_ticks_ = mon_rate_ticks_ = mon_nan_hold_ticks_ = 0;
    mon_qd_max_ = 0.f; mon_qd_joint_ = -1; mon_tilt_max_deg_ = 0.f; mon_exit_reason_ = nullptr;
    kb_last_ = FSMState::keyboard ? FSMState::keyboard->key() : std::string();   // 들어올 때 누른 키(u)를 다시 먹지 않게

    printf("\r\n[smimic] 슬롯 «%s» — 기본 자세로 %.1f s 이은 뒤 유지.  키: [ ] 클립 고르기 · g 재생 · h 기본 자세 · p Passive · f FixStand\r\n",
           slot_name_.c_str(), g_ref.n_blend * sm::DT);
    for (size_t i = 0; i < clips_.size(); ++i)
        printf("           %zu  «%s»  %.1f s\r\n", i, clips_[i].name.c_str(), clips_[i].n() * sm::DT);
    fflush(stdout);

    policy_thread_running = true;
    policy_thread = std::thread([this]{
        using clock = std::chrono::high_resolution_clock;
        rtprio::raise_this_thread("정책 50Hz (smimic)", rtprio::POLICY_50HZ);
        const std::chrono::duration<double> desiredDuration(env->step_dt);
        const auto dt = std::chrono::duration_cast<clock::duration>(desiredDuration);
        auto sleepTill = clock::now() + dt;

        int sel = 0;                       // 고른 클립
        bool end_announced = true;         // 열의 끝에 닿았다는 한 줄을 이미 찍었나
        // 추종 계측(클립 구간만 — 이음·유지 제외): 관절 각 오차 평균·최대, 골반 자세 오차 평균·최대. 끝날 때 한 줄.
        double tr_q_sum = 0.0, tr_ori_sum = 0.0; float tr_q_max = 0.f, tr_ori_max = 0.f; int tr_q_joint = -1, tr_n = 0;
        // 계측: 10 s 창마다 추론·틱 시간 요약 (I/O 는 여기 50 Hz 스레드에서만)
        double d_ort_sum = 0.0, d_ort_max = 0.0, d_tick_max = 0.0; int d_n = 0, d_over = 0;
        auto d_prev = clock::now(); bool d_first = true;

        auto ms = [](clock::time_point a, clock::time_point b) {
            return std::chrono::duration<double, std::milli>(b - a).count();
        };
        // 지금 참조 자세(프레임 k)에서 목표로 가는 새 열을 짓는다. clip < 0 이면 기본 자세.
        auto build = [&](int clip) {
            const int kk = std::min(g_ref.k, g_ref.stream.n() - 1);
            float q_now[29];
            std::copy(g_ref.stream.q_at(kk), g_ref.stream.q_at(kk) + 29, q_now);
            const Eigen::Quaternionf Q_now = g_ref.stream.quat[kk];
            sm::Stream s;
            int nb = 0;
            if (clip < 0) {
                float q_stand[29];
                for (int i = 0; i < 29; ++i) q_stand[i] = env->robot->data.default_joint_pos[i];
                nb = sm::blend_frames(q_now, q_stand, blend_min_s_, blend_max_s_, blend_avg_speed_);
                sm::append_blend(s, q_now, Q_now, q_stand, sm::yaw_only(Q_now), nb);
            } else {
                const Clip& c = clips_[clip];
                // 클립 첫 프레임의 진행 방향을 «지금 참조» 의 방향에 맞춘다. 둘 다 선 자세라 yaw 가 믿을 만하다.
                const Eigen::Quaternionf align = sm::yaw_only(Q_now) * sm::yaw_only(c.quat.front()).conjugate();
                const Eigen::Quaternionf Q1 = align * c.quat.front();
                nb = sm::blend_frames(q_now, c.q.data(), blend_min_s_, blend_max_s_, blend_avg_speed_);
                sm::append_blend(s, q_now, Q_now, c.q.data(), Q1, nb);
                sm::append_clip(s, c.q.data(), c.qd.data(), c.quat.data(), 0, c.n(), align);
            }
            sm::append_hold(s);
            g_ref.stream = std::move(s);
            g_ref.k = 0;
            g_ref.n_blend = nb;
            g_ref.clip = clip;
            end_announced = false;
            tr_q_sum = tr_ori_sum = 0.0; tr_q_max = tr_ori_max = 0.f; tr_q_joint = -1; tr_n = 0;
            return nb;
        };

        while (policy_thread_running)
        {
            const auto t0 = clock::now();
            env->robot->update();

            // ── 입력 (에지: 키가 바뀔 때 한 번) ──
            if (FSMState::keyboard) {
                const std::string key = FSMState::keyboard->key();
                if (key != kb_last_) {
                    kb_last_ = key;
                    const bool holding = g_ref.k >= g_ref.stream.n() - 1;
                    if (key == "[" || key == "]") {
                        const int n = (int)clips_.size();
                        sel = (sel + (key == "]" ? 1 : n - 1)) % n;
                        printf("\r\n[smimic] 선택 %d «%s» (%.1f s) — g 로 재생\r\n", sel, clips_[sel].name.c_str(), clips_[sel].n() * sm::DT);
                    } else if (key == "g") {
                        // 서서 기다리는 중(기본 자세 유지)에만 시작한다. 클립 끝 자세에서 바로 다음 클립으로 가지 않는다 —
                        // 끝 자세가 어떤 자세든 h 로 기본 자세에 돌아온 뒤 시작하면 이음 구간이 늘 «선 자세 → 선 자세» 다.
                        if (!holding || g_ref.clip >= 0) {
                            printf("\r\n[smimic] g 거부 — %s. 먼저 h 로 기본 자세 유지에 간다\r\n",
                                   !holding ? "재생·이음 중" : "클립 끝 자세에서 멈춘 상태");
                        } else {
                            const int nb = build(sel);
                            printf("\r\n[smimic] ▶ %d «%s» — 이음 %.1f s 뒤 %.1f s 재생\r\n", sel, clips_[sel].name.c_str(),
                                   nb * sm::DT, clips_[sel].n() * sm::DT);
                            g1::SafetyLog::shared().event("smimic_go", sel, clips_[sel].name.c_str(), clips_[sel].n() * sm::DT, 0.f, "");
                        }
                    } else if (key == "h") {
                        const bool was_playing = !holding && g_ref.clip >= 0;
                        const int nb = build(-1);
                        printf("\r\n[smimic] ■ 기본 자세로 — 이음 %.1f s%s\r\n", nb * sm::DT, was_playing ? " (재생 중단)" : "");
                        g1::SafetyLog::shared().event("smimic_home", -1, "", nb * sm::DT, 0.f, was_playing ? "재생 중단" : "");
                    }
                    fflush(stdout);
                }
            }

            // ── L3: 측정 qd 감시 (warn = 한 줄 기록, crit = Passive 래치) ──
            {
                const int nq = std::min((int)env->robot->data.joint_vel.size(), 29);
                const int qd_j = js_qd_argmax(env->robot->data.joint_vel.data(), nq);
                const float qd_now = (qd_j >= 0) ? std::fabs(env->robot->data.joint_vel[qd_j]) : 0.0f;
                if (qd_j >= 0 && std::isfinite(qd_now) && qd_now > mon_qd_max_) { mon_qd_max_ = qd_now; mon_qd_joint_ = qd_j; }
                if (js_enable_qd_guard_) {
                    const int sev = js_qd_severity_v(env->robot->data.joint_vel.data(), nq, js_qd_warn_v_.data(), js_qd_crit_v_.data());
                    const bool warn_before = js_qd_warn_latched_;
                    bool crit_l = js_qd_crit_latched_.load();
                    const bool crit_before = crit_l;
                    js_qd_step(sev, js_over_ticks_, js_warn_run_, js_crit_run_, js_qd_warn_latched_, crit_l);
                    if (crit_l) js_qd_crit_latched_.store(true);
                    if (!crit_before && crit_l) {
                        spdlog::error("[safety] qd_crit LATCHED  |qd|={:.2f} rad/s @ {} {} ({}틱 연속) -> Passive",
                                      qd_now, qd_j, sm_jname(qd_j), js_over_ticks_);
                        g1::SafetyLog::shared().event("qd_crit", qd_j, sm_jname(qd_j), qd_now,
                                                      (qd_j >= 0 && qd_j < 29) ? js_qd_crit_v_[qd_j] : 0.f, "-> Passive");
                    }
                    if (!warn_before && js_qd_warn_latched_) {
                        spdlog::warn("[safety] qd_warn  |qd|={:.2f} rad/s @ {} {} ({}틱 연속) — 기록만",
                                     qd_now, qd_j, sm_jname(qd_j), js_over_ticks_);
                        g1::SafetyLog::shared().event("qd_warn", qd_j, sm_jname(qd_j), qd_now,
                                                      (qd_j >= 0 && qd_j < 29) ? js_qd_warn_v_[qd_j] : 0.f, "기록만");
                    }
                    if (sev == 0) js_qd_warn_latched_ = false;   // 내려오면 푼다 — 다음 초과를 다시 한 줄로 남긴다
                }
            }

            // 넘어짐 관문: 참조 골반이 선 자세일 때만 판정한다.
            {
                const int kk = std::min(g_ref.k, g_ref.stream.n() - 1);
                orient_gate_.store(sm::tilt_rad(g_ref.stream.quat[kk]) < g1::safety::ORIENT_TRIP_RAD);
            }

            env->step();                    // 관측(프레임 k) → 추론 → action
            first_step_done_.store(true);
            if (g_ref.clip >= 0 && g_ref.k >= g_ref.n_blend && g_ref.k < g_ref.stream.n() - 1) {
                // env->step() 이 방금 읽은 상태 대 그 프레임의 참조 (읽기만 — 제어에 안 쓴다)
                const auto& d = env->robot->data;
                const float* qr = g_ref.stream.q_at(g_ref.k);
                float e_sum = 0.f;
                for (int i = 0; i < 29; ++i) {
                    const float e = std::fabs(d.joint_pos[i] - qr[i]);
                    e_sum += e;
                    if (e > tr_q_max) { tr_q_max = e; tr_q_joint = i; }
                }
                const float eo = d.root_quat_w.normalized().angularDistance(g_ref.stream.quat[g_ref.k]) * 57.29578f;
                tr_q_sum += e_sum / 29.f; tr_ori_sum += eo; tr_ori_max = std::max(tr_ori_max, eo); ++tr_n;
            }
            if (g_ref.k < g_ref.stream.n() - 1) ++g_ref.k;
            if (!end_announced && g_ref.k >= g_ref.stream.n() - 1) {
                end_announced = true;
                if (g_ref.clip >= 0) {
                    printf("\r\n[smimic] «%s» 끝 — 끝 자세 유지. h 로 기본 자세\r\n", clips_[g_ref.clip].name.c_str());
                    if (tr_n > 0) {
                        spdlog::info("[smimic] 추종 «{}» {} 틱: 관절 오차 평균 {:.3f} rad · 최대 {:.2f} rad @ {} · 골반 자세 오차 평균 {:.1f}° · 최대 {:.1f}°",
                                     clips_[g_ref.clip].name, tr_n, tr_q_sum / tr_n, tr_q_max, sm_jname(tr_q_joint),
                                     tr_ori_sum / tr_n, tr_ori_max);
                        g1::SafetyLog::shared().event("smimic_end", g_ref.clip, clips_[g_ref.clip].name.c_str(),
                                                      static_cast<float>(tr_q_sum / tr_n), tr_q_max, "");
                    }
                } else {
                    printf("\r\n[smimic] 기본 자세 유지 — [ ] 로 고르고 g 로 재생\r\n");
                }
                fflush(stdout);
            }

            // ── 계측 ──
            const auto t1 = clock::now();
            {
                const double ort = env->last_ort_us * 1e-3, tick = ms(t0, t1);
                d_ort_sum += ort; d_ort_max = std::max(d_ort_max, ort); d_tick_max = std::max(d_tick_max, tick);
                if (!d_first && ms(d_prev, t0) > env->step_dt * 1000.0 * 1.5) ++d_over;
                d_prev = t0; d_first = false;
                if (++d_n >= 500) {
                    const int kk = std::min(g_ref.k, g_ref.stream.n() - 1);
                    if (d_over > 0)
                        spdlog::warn("[diag:smimic] 추론 평균 {:.2f} ms 최대 {:.2f} ms · 틱 최대 {:.2f} ms · 🔴 밀린 틱 {} / {}",
                                     d_ort_sum / d_n, d_ort_max, d_tick_max, d_over, d_n);
                    else
                        spdlog::info("[diag:smimic] 추론 평균 {:.2f} ms 최대 {:.2f} ms · 틱 최대 {:.2f} ms · 밀린 틱 0 · 참조 {} {}/{}",
                                     d_ort_sum / d_n, d_ort_max, d_tick_max,
                                     g_ref.clip >= 0 ? clips_[g_ref.clip].name : std::string("stand"), kk, g_ref.stream.n() - 1);
                    d_ort_sum = d_ort_max = d_tick_max = 0.0; d_n = d_over = 0;
                }
            }

            std::this_thread::sleep_until(sleepTill);
            sleepTill += dt;
        }
    });
}

void State_SuperMimic::run()
{
    if (disabled_) return;
    std::vector<float> action;
    if (first_step_done_.load()) {
        action = env->action_manager->processed_actions();   // = raw*scale + offset (목표 관절 각)
    } else {
        action.assign(q_enter_.begin(), q_enter_.end());      // 첫 추론 전: 들어올 때 잰 자세 그대로
    }
    if (action.size() != 29) return;
    std::array<float, 29> pre{};
    for (int i = 0; i < 29; ++i) pre[i] = action[i];
    auto changed = [&]() { for (int i = 0; i < 29; ++i) if (action[i] != pre[i]) return true; return false; };

    if (js_enable_pos_clamp_) {
        js_clamp_position(action.data(), js_pos_lo_.data(), js_pos_hi_.data(), 29);
        if (changed()) ++mon_clamp_ticks_;
        for (int i = 0; i < 29; ++i) pre[i] = action[i];
    }
    if (js_q_prev_valid_) {
        const int held = js_hold_nonfinite(action.data(), js_q_prev_.data(), 29);
        if (held > 0) ++mon_nan_hold_ticks_;
        for (int i = 0; i < 29; ++i) pre[i] = action[i];
    }
    if (js_enable_rate_limit_ && js_q_prev_valid_) {
        js_rate_limit(action.data(), js_q_prev_.data(), js_max_step_.data(), 29);
        if (changed()) ++mon_rate_ticks_;
    } else {
        for (int i = 0; i < 29; ++i) js_q_prev_[i] = action[i];
    }
    for (int i(0); i < 29; i++)
        lowcmd->msg_.motor_cmd()[static_cast<int>(env->robot->data.joint_ids_map[i])].q() = action[i];

    if (g1::StateDump::shared().on()) {
        GaitAux aux;
        const auto& pg = env->robot->data.projected_gravity_b;
        aux.pg_x = pg[0]; aux.pg_y = pg[1]; aux.pg_z = pg[2];
        g1::StateDump::shared().tick(FSMState::lowstate->msg_, lowcmd->msg_, aux);
    }
}

void State_SuperMimic::exit()
{
    if (disabled_) return;
    policy_thread_running = false;
    if (policy_thread.joinable()) policy_thread.join();
    // 다음 상태(FixStand)는 «마지막으로 명령한 q» 에서 출발해 선 자세로 잇는다. 이 정책의 목표는 관절 한계 밖일 수
    // 있으므로(토크 명령처럼 쓴다) 그대로 넘기지 않고 «지금 잰 자세» 로 바꿔 둔다.
    env->robot->update();
    for (int i = 0; i < 29; ++i)
        lowcmd->msg_.motor_cmd()[static_cast<int>(env->robot->data.joint_ids_map[i])].q() = env->robot->data.joint_pos[i];
    spdlog::info("[smimic] 체류 요약 — 나간 이유 {} · |qd| 최대 {:.1f} rad/s @ {} · 기울기 최대 {:.1f}° · "
                 "clamp {}틱 · rate {}틱 · NaN 홀드 {}틱",
                 mon_exit_reason_ ? mon_exit_reason_ : "조작자", mon_qd_max_, sm_jname(mon_qd_joint_), mon_tilt_max_deg_,
                 mon_clamp_ticks_, mon_rate_ticks_, mon_nan_hold_ticks_);
}
