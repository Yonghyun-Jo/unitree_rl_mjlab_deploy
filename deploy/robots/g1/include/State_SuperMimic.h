#pragma once
// State_SuperMimic.h — SuperMimic(world model 안에서만 학습한 범용 추종 정책) 전용 FSM 상태. (🅐 g1 전용)
//
// # 왜 State_Mimic 에 안 끼우나
//   State_Mimic 은 mask·모드 표·발 생성기·crossfade 로 짜인 «masked flow student» 의 제어기다. SuperMimic 은
//   모드도 mask 도 없고 입력이 다르다(센서 5항 × 이력 10 + 미래 참조 10 프레임). 모드 표의 한 줄로 넣으려면
//   학습 repo 의 mode_spec 까지 고쳐야 하고, 실기에서 도는 mode 1~9 경로를 건드리게 된다 → 상태를 따로 둔다.
//   공용 부품은 그대로 쓴다: ManagerBasedRLEnv(관측 이력·action) · OrtRunner(obs 계약 대조) · JointSafety ·
//   SafetyLog · StateDump · G1Articulation(IMU 보정).
//
// # 조작 (키보드)
//   [ ]  클립 고르기        g  고른 클립 재생(지금 자세 → 클립 첫 프레임을 이은 뒤 끝까지, 끝 자세에서 멈춤)
//   h    기본 자세로(지금 참조 자세 → 기본 자세를 이은 뒤 유지)        p  Passive        f  FixStand
//   들어오면 «기본 자세 유지» 로 시작한다 — 클립은 사람이 g 를 눌러야 시작된다.
//
// # 슬롯
//   config/policy/supermimic/<slot>/{exported/policy.onnx, params/deploy.yaml, params/clips/*.npz}
//   🔴 G1_SMIMIC_SLOT=<slot>(런처 --smimic) 을 줬을 때만 켜진다. 안 주면 이 상태는 아무것도 읽지 않는다 —
//      가중치가 없는 기계에서도 기존 실행(mode 1~9)이 그대로 뜬다. config.yaml 의 policy_dir 은 부모 폴더만 알려 준다.
#include "FSM/State_RLBase.h"
#include "JointSafety.h"
#include "ImuCal.h"
#include "G1Articulation.h"
#include "SuperMimicRef.h"
#include <array>
#include <atomic>
#include <string>
#include <thread>
#include <vector>

class State_SuperMimic : public FSMState
{
public:
    State_SuperMimic(int state_mode, std::string state_string);

    void enter();
    void run();
    void exit();

    // 클립 한 구간(슬롯 deploy.yaml smimic.clips 의 한 줄). 구간 [start_s, end_s] 만 싣는다.
    struct Clip {
        std::string name;
        std::vector<float> q, qd;               // n × 29
        std::vector<Eigen::Quaternionf> quat;   // n (클립 월드)
        int n() const { return static_cast<int>(quat.size()); }
    };

private:
    std::unique_ptr<isaaclab::ManagerBasedRLEnv> env;
    bool disabled_ = false;   // G1_SMIMIC_SLOT 이 없으면 true — 아무것도 싣지 않고, 들어오면 FixStand 로 되돌아간다
    std::string slot_name_;
    std::vector<Clip> clips_;
    float blend_min_s_ = 1.0f, blend_max_s_ = 4.0f, blend_avg_speed_ = 0.6f;

    std::thread policy_thread;
    bool policy_thread_running = false;

    // 첫 추론 전에는 processed_actions 가 아직 정책 출력이 아니다 → 그동안은 들어올 때 잰 자세를 그대로 명령한다.
    std::atomic<bool> first_step_done_{false};
    std::array<float, 29> q_enter_{};

    // ── 안전층 (JointSafety.h) — 슬롯 deploy.yaml 의 safety: 를 State_Mimic 과 같은 키로 읽는다 ──
    void load_safety_cfg(const YAML::Node& s);
    bool js_enable_pos_clamp_ = false;
    std::array<float, 29> js_pos_lo_{}, js_pos_hi_{};
    bool js_enable_rate_limit_ = false;
    std::array<float, 29> js_max_step_{}, js_vel_max_v_{};
    std::array<float, 29> js_q_prev_{};
    bool js_q_prev_valid_ = false;
    bool js_enable_qd_guard_ = false;
    std::array<float, 29> js_qd_warn_v_{}, js_qd_crit_v_{};
    int js_over_ticks_ = 5;
    int js_warn_run_ = 0, js_crit_run_ = 0;
    bool js_qd_warn_latched_ = false;
    std::atomic<bool> js_qd_crit_latched_{false};
    // 넘어짐 판정을 이 틱에 적용하나: 참조 골반이 선 자세(기울기 < 57.3°)일 때만. 정책 스레드가 쓰고 FSM 스레드가 읽는다.
    std::atomic<bool> orient_gate_{true};

    // 체류 요약(세기만 — 1 kHz 스레드에서 I/O 없음)
    uint32_t mon_clamp_ticks_ = 0, mon_rate_ticks_ = 0, mon_nan_hold_ticks_ = 0;
    float mon_qd_max_ = 0.f; int mon_qd_joint_ = -1;
    float mon_tilt_max_deg_ = 0.f;
    const char* mon_exit_reason_ = nullptr;

    g1::ImuCal imu_cal_;
    std::string kb_last_;
};

REGISTER_FSM(State_SuperMimic)
