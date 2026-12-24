#pragma once

#include "FSM/State_RLBase.h"
#include "JointSafety.h"
#include "SafetyLog.h"
#include "StateDump.h"
#include "ObsDump.h"
#include "ImuCal.h"
#include "CmdLine.h"
#include "G1Articulation.h"
#if G1_HAVE_ARCADE
#include "ArcadeGate.h"
#endif
#include <cnpy.h>
#include <array>
#include <atomic>
#include <vector>


class State_Mimic : public FSMState
{
public:
    State_Mimic(int state_mode, std::string state_string);

    void enter();
    void run();
    void exit()
    {
        policy_thread_running = false;
        if (policy_thread.joinable()) {
            policy_thread.join();
        }
#if G1_HAVE_ARCADE
        arcade_exit_();   // 아케이드 로그 스레드 join — 정책 스레드 «뒤»(그 마지막 창까지 찍고 끝난다)
#endif
        status_exit_frame_();   // 상태 칸 마지막 줄(active_mode 0) — join 뒤라 쓰는 쪽은 여전히 하나. 원자 저장만(syscall 0)
        mon_log_summary();   // join 이후라 policy_thread 가 쓴 mon_* 가 전부 보인다(경합 없음)
    }

    class MotionLoader_;

    static std::shared_ptr<MotionLoader_> motion; // for obs computation
    static std::shared_ptr<MotionLoader_> motion_stand; // 합성 «stand»(정지 자세 유지). 클립 칸 0 — 재생 모드는 여기서 시작한다.
    static std::shared_ptr<MotionLoader_> motion_light; // 선택 클립 «light»(서기+상체 test). null if unset.
    static std::shared_ptr<MotionLoader_> motion_demo6; // 선택 클립 «demo6»(진입마다 되감음). null if unset.
private:
    std::unique_ptr<isaaclab::ManagerBasedRLEnv> env;
    std::shared_ptr<MotionLoader_> motion_; // for saving
    std::shared_ptr<MotionLoader_> motion_stand_; // stand 칸 로더 (owns; enter() 가 로봇 기본 자세로 짓는다)
    std::shared_ptr<MotionLoader_> motion_light_; // light 클립 로더 (owns; motion_light aliases this)
    std::shared_ptr<MotionLoader_> motion_demo6_; // demo6 클립 로더 (owns; motion_demo6 aliases this)
    // 슬롯 deploy.yaml `clips:` 의 클립 로더들(기능 clip_list) — 칸 «demo6» 뒤에 이 순서로. 생성자가 싣고 enter() 가
    // 건다(slot_modes_ 와 같은 이유 — 인스턴스가 둘이라 정적에 바로 걸면 남의 목록을 덮는다). 이름 = 파일 stem.
    std::vector<std::shared_ptr<MotionLoader_>> clip_list_;
    std::vector<std::string> clip_list_names_;

    // 이 슬롯(ONNX)이 아는 모드. 생성자가 deploy.yaml 의 modes: 를 «여기» 에 담고, enter() 가
    // ModeRuntime 에 건다. 🔴 전역에 바로 걸면 안 된다 — State_Mimic 은 FSM 상태마다 하나씩
    // 만들어지므로(Mimic_Dance1_subject2 / Mimic_Masked) 나중 생성자가 남의 집합을 덮어쓴다.
    std::vector<int> slot_modes_ = {1, 2, 3, 4};   // 계약 v1
    // 이 슬롯의 안전 폴백 모드(체류 시작 · qd_warn) = g1::slot_fallback_mode(slot_modes_). 표의 첫 행을 아는
    // 슬롯은 그 행(종전과 같다), 없는 한 skill 슬롯은 직립 버튼이 있는 첫 모드. 생성자가 정한다.
    int fallback_mode_ = 1;
    // 이 슬롯의 mode5 버튼 표 = 컵 판인가(deploy.yaml `mode5_presets: cup`, 기능 mode5_presets_cup). 같은 이유로 생성자가
    // 담고 enter() 가 g_m5 를 그 표로 다시 만든다. false = 기본 판(종전).
    bool m5_cup_ = false;
    bool m5_cupq_ = false;   // 슬롯 mode5_presets: cupq — 컵 네발 판(Mode5PresetsCupQ.h, 2026-11-29)
    bool m5_cupq125_ = false;   // 슬롯 mode5_presets: cupq125 — 컵 네발 판 + x 대기 t_goal 1.25(Mode5PresetsCupQ125.h, 2026-12-08)
    // 이 슬롯의 deploy.yaml 이 클립 미리보기 항(motion_preview_on/_k1/motion_preview)을 선언했나.
    // 같은 이유로 생성자가 담고 enter() 가 건다. false(계약 v1)면 미리보기를 계산·요구하지 않는다.
    bool obs_has_preview_ = false;
    // 이 슬롯의 명령 줄(deploy.yaml `cmd_line:` — 다듬기 한계 + 미리보기 지연, CmdLine.h). 같은 이유로 생성자가 담고
    // enter() 가 건다. 블록이 없으면 꺼짐 = 종전 slew 경로.
    g1::cmd_line::Config cmd_line_cfg_;

    std::thread policy_thread;
    bool policy_thread_running = false;
    std::array<float, 2> time_range_;

    // ── 모드별 발-z 생성 조건 (MaskedLocoController::mode_gait) ──
    void load_gait_cfg(const YAML::Node& g);

    // ── deploy 안전층 config/state (JointSafety.h) ──
    void load_safety_cfg(const YAML::Node& s);
    bool  js_enable_pos_clamp_ = false;
    bool  js_joint_target_clip_ = false;   // config.yaml safety.joint_target_clip — 끔이면 action.clip · pos_clamp 둘 다 안 쓴다
    std::array<float,29> js_pos_lo_{}, js_pos_hi_{};

    // L2: 관절 속도 rate-limit (gated, 기본 off)
    bool js_enable_rate_limit_ = false;
    std::array<float,29> js_max_step_{};   // = vel_max * dt(0.001)
    std::array<float,29> js_q_prev_{};
    bool js_q_prev_valid_ = false;

    // L3: 측정 qd 폭주 감지 (gated, 기본 off). policy_thread(50Hz)에서 검사 -> warn(래치: 처분은 SafetyPolicy.h
    //     qd_warn_action — 폴백 모드 강제, GroundCapable 의 낮거나 기운 자세면 Passive)/crit(Passive 래치).
    bool  js_enable_qd_guard_ = false;
    float js_qd_warn_ = 0.f, js_qd_crit_ = 0.f;   // 로그용 대표값(관절별 최소). 판정은 아래 배열
    std::array<float,29> js_qd_warn_v_{}, js_qd_crit_v_{};   // 관절별 임계 (스칼라면 전 관절 복사)
    std::array<float,29> js_vel_max_v_{};                     // 관절별 명령 rate 캡 [rad/s] (로그·사다리 검사용)
    int   js_over_ticks_ = 5;               // @50Hz(policy_thread) => 0.1s sustained
    int   js_warn_run_ = 0, js_crit_run_ = 0;
    bool  js_qd_warn_latched_ = false;      // policy_thread 내부 전용
    std::atomic<bool> js_qd_crit_latched_{false};  // policy_thread set, registered_check(1kHz) read
    // 바닥 자세(GroundCapable 모드의 낮은 높이)에서 qd_warn → Passive 래치 (SafetyPolicy.h). enter() 에서 내린다.
    std::atomic<bool> js_lowpose_passive_{false};
    // 넘어짐 판정을 이 틱에 적용하나 (정책 스레드가 쓰고 FSM 스레드의 registered_check 가 읽는다).
    std::atomic<bool> orient_gate_{true};

    // ── 안전층 모니터링 (읽기 전용 관측 — 제어 경로에 영향 없음) ──
    // 원칙: 1kHz run()/검사 람다에서는 "세기만" 하고 I/O 를 하지 않는다. 출력은 드문 이벤트
    // (트립·래치)와 exit() 요약뿐 — 1kHz 스레드에서 spdlog 를 돌리면 실시간 지터가 생긴다.
    // 스레드: mon_clamp_*/mon_rate_*/mon_tilt_* = FSM 스레드(1kHz), mon_qd_* = policy_thread(50Hz).
    //   exit() 는 join() 뒤에 읽으므로 경합 없음.
    void mon_log_summary();
    void mon_reset();
    void status_exit_frame_();   // 상태 칸(MaskedStatus.h)의 «정책이 떠났다» 한 줄 — exit() 가 join 뒤에 부른다
    uint32_t mon_clamp_ticks_ = 0, mon_rate_ticks_ = 0;
    uint32_t mon_nan_hold_ticks_ = 0;   // 출력 NaN/Inf 를 직전값으로 홀드한 틱 수 (js_hold_nonfinite)
    float mon_clamp_max_ = 0.f;  int mon_clamp_joint_ = -1;
    float mon_rate_max_  = 0.f;  int mon_rate_joint_  = -1;
    float mon_qd_max_    = 0.f;  int mon_qd_joint_    = -1;
    float mon_tilt_max_deg_ = 0.f;
    // 안전층 사건을 «파일로» 남긴다. 세는 일은 위 mon_* 가 이미 한다 — 여기선 기록만.
    // 🔴 멤버로 안 둔다 — State_Mimic 은 FSM 상태마다 하나씩(Mimic_Masked/Mimic_Dance1_subject2)
    //    만들어지므로, 여기 뒀다간 재진입/전환마다 다른 인스턴스가 같은 G1_SAFETY_CSV 를
    //    truncate 한다(state_dump_ 와 같은 사고 패턴, 2026-09-22 — Ruling 30). g1::SafetyLog::shared()
    //    (프로세스에 하나) 를 쓴다 — SafetyLog.h 상단 주석 참고.
    // 계측용 상태 덤프 (env G1_STATE_CSV 가 있을 때만. 기본 꺼짐 → 거동 변화 0).
    // 🔴 멤버로 안 둔다 — State_Mimic 은 FSM 상태마다 하나씩(Mimic_Masked/Mimic_Dance1_subject2)
    //    만들어지므로, 여기 뒀다간 전환마다 다른 인스턴스가 같은 G1_STATE_CSV 를 truncate 한다.
    //    g1::StateDump::shared() (프로세스에 하나) 를 쓴다 — StateDump.h 상단 주석 참고.
    // 정책 틱 obs 덤프 (env G1_OBS_CSV 가 있을 때만 — g1_arcade P1 대조 계측. 기본 꺼짐 → 거동 변화 0).
    //    StateDump 와 같은 이유로 프로세스 공유 g1::ObsDump::shared() 를 쓴다(ObsDump.h 머리 주석).
    //    obs_dump_on_ = 이 체류가 기록하나(enter() 가 정한다 — 정책 스레드·run() 이 읽기만).
    //    obs_dump_wrapped_ = env->alg 를 기록 감싸개(State_Mimic.cpp ObsDumpAlg)로 감쌌나(인스턴스마다 한 번).
    bool obs_dump_enter_();
    bool obs_dump_on_ = false;
    bool obs_dump_wrapped_ = false;
    g1::ObsDump::Meta obs_dump_meta_;   // 첫 감쌀 때 지은 머리(슬롯 · 계약 · 항 · 커밋) — 재진입은 이것으로 멱등 open
    std::string slot_name_;   // 생성자가 정한 슬롯 이름(덤프 머리용)
    // IMU 장착 편향 보정 (config.yaml: imu_cal). 기본 0 = 꺼짐 = 종전 거동 비트 동일.
    g1::ImuCal imu_cal_;
    const char* mon_exit_reason_ = nullptr;   // null = 조작자 전이(p/v) 또는 정상 종료
#if G1_HAVE_ARCADE
    // ── 아케이드 경로 (G1_ARCADE=1 ∧ Mimic_Masked — State_Mimic.cpp «아케이드 경로» 절 · include/ArcadeLink.h · ArcadeGate.h) ──
    //    정책 틱 = 의도 칸 → core → ORT → q_des 잠금(옛 1859~2087 구간 대신). 안전층(넘어짐 관문 · qd 가드)은 core 등급으로.
    void arcade_open_();         // 생성자 끝: 묶음 열기 · 게인/슬롯/관절 순서 단언 · mlockall · Passive 검사 등록 (실패 = die_startup)
    bool arcade_enter_();        // enter(): 측정 자세로 체류 시작. false = 측정 비유한 → kp 0 · 다음 FSM 틱에 Passive
    void arcade_policy_loop_();  // 정책 스레드 본체
    void arcade_qd_guard_(const g1::arcade_gate::CoreSafety& cs);   // 감시 · crit 래치 · 낮은 자세 Passive (폴백 모드 강제 없음)
    void arcade_exit_();         // exit(): 로그 스레드를 깨워 join (정책 스레드 join 뒤 — 없으면 아무것도 안 한다)
    // 로그 스레드(보통 우선순위 — ArcadeLogMailbox.h): 정책 스레드가 창(1 s)마다 우편함에 넣은 [diag:policy] · 추론 실패 · 건너뛴 틱 ·
    // 버린 이벤트 · SafetyLog 표본을 찍는다. arcade_enter_ 가 띄우고 arcade_exit_ 가 join(체류 하나 = 스레드 하나, 정책 스레드와 같은 수명).
    std::thread arcade_log_thread_;
    std::atomic<bool> arcade_log_running_{false};
    // 정책 감시 트립 래치(FSM 스레드만 — run() 이 세우고 같은 FSM 틱 끝의 등록된 검사가 Passive 로). 0 = 살아 있음. run() 이 세우는 그
    // 틱에 kp 0 을 싣는다 — exit() 가 멈춘 정책 스레드를 join 하느라 FSM 이 묶여도 마지막으로 나간 명령은 감쇠뿐이게.
    int arc_dead_ = 0;                 // g1::arcade_wd::Dead 값
    float arc_dead_age_ms_ = 0.f;      // 트립 때 마지막 정책 틱 뒤 경과(로그용)
    int arc_dead_streak_ = 0;          // 트립 때 연속 추론 실패 수(로그용)
#endif
};


class State_Mimic::MotionLoader_
{
public:
    // npz `body_pos_w` 의 body 축 = MuJoCo g1.xml 의 body 순서에서 world 를 뺀 30개
    // (scripts/csv_to_npz.py 가 robot.data.body_link_pos_w[0, :] 를 그대로 저장한다):
    //   0 pelvis / 1 L_hip_pitch / 2 L_hip_roll / 3 L_hip_yaw / 4 L_knee /
    //   5 L_ankle_pitch / **6 L_ankle_roll** / 7 R_hip_pitch … **12 R_ankle_roll** / 13.. 상체
    // 학습(mjlab_g1_motion)의 calc_ref_foot_height 는 FOOT_BODIES =
    // (left_ankle_roll_link, right_ankle_roll_link) 의 world-z 를 쓴다 → 이 두 인덱스와 같다.
    // ⚠ 로봇/에셋이 바뀌면 여기가 조용히 틀어진다. body 수가 다르면 아래에서 has_foot_z=false
    //   로 떨어뜨려 «틀린 값» 대신 «없음» 이 되게 한다 (obs 는 stance 로 폴백).
    static constexpr int NPZ_NUM_BODIES  = 30;
    static constexpr int NPZ_FOOT_IDX[2] = {6, 12};   // [L, R]
    // 발-z 를 못 얻었을 때 쓰는 «두 발 접지» 높이 (= GaitLut GL_STANCE_Z, 생성기의 서있기 값).
    static constexpr float STANCE_Z_FALLBACK = 0.066877f;

    MotionLoader_(std::string motion_file)
    : dt(1.0f / 50.0f)
    {
        load_data_from_npz(motion_file);
        num_frames = dof_positions.size();
        duration = num_frames * dt;

        update(0.0f);
    }

    // «stand» 합성 클립 — 클립 재생 모드(mode4)의 0번 칸. 파일이 아니라 «로봇 기본 자세를 그대로 유지하라»
    // 는 참조다: 관절 = q_stand(= default_joint_pos, 학습의 action offset이자 FixStand 가 세워 둔 자세라
    // 진입 순간 점프가 0) · 관절 속도 0 · 골반 수직(identity) · 골반 높이 = 그 자세의 FK · 발-z = 두 발 접지.
    // 미리보기(has_preview)는 «미래 20틱도 전부 이 정지 자세» 로 참이다 — 미리보기를 요구하는 슬롯이
    // 이 칸에서 기동을 거부하지 않게, 그리고 «서 있으라» 가 미래 칸에도 그대로 가게.
    // 프레임이 여럿인 이유 = update() 의 나머지 연산(f % num_frames)이 0 나눗셈을 만나지 않게. 값은 다 같다.
    MotionLoader_(const Eigen::VectorXf& q_stand, float pelvis_z, int frames = 2)
    : dt(1.0f / 50.0f)
    {
        Eigen::VectorXf root_pos(3); root_pos << 0.f, 0.f, pelvis_z;
        const Eigen::VectorXf dq = Eigen::VectorXf::Zero(q_stand.size());
        for (int i = 0; i < frames; ++i) {
            root_positions.push_back(root_pos);
            root_quaternions.push_back(Eigen::Quaternionf::Identity());
            dof_positions.push_back(q_stand);
            dof_velocities.push_back(dq);
            foot_z_frames.push_back({STANCE_Z_FALLBACK, STANCE_Z_FALLBACK});
            root_lin_vel.push_back(Eigen::Vector3f::Zero());
            root_ang_vel.push_back(Eigen::Vector3f::Zero());
        }
        has_foot_z = true;
        has_preview = true;
        num_frames = frames;
        duration = num_frames * dt;
        update(0.0f);
    }

    void load_data_from_npz(const std::string& motion_file)
    {
        cnpy::npz_t npz_data = cnpy::npz_load(motion_file);

        auto body_pos_w  = npz_data["body_pos_w"];   // [frame, body_id, 3]
        auto body_quat_w = npz_data["body_quat_w"];  // [frame, body_id, 4]
        auto joint_pos   = npz_data["joint_pos"];    // [frame, dof]
        auto joint_vel   = npz_data["joint_vel"];    // [frame, dof]

        root_positions.clear();
        root_quaternions.clear();
        dof_positions.clear();
        dof_velocities.clear();
        foot_z_frames.clear();
        root_lin_vel.clear();
        root_ang_vel.clear();

        const size_t num_frames_npz = body_pos_w.shape[0];
        // 레퍼런스 발 world-z ([z_L, z_R]) — mode>=3 의 foot_z obs 원천. 학습에서 이 모드는
        // 생성기(FOOT_GEN)가 없어 «클립 발 world-z» 를 그대로 obs 로 먹인다.
        has_foot_z = (body_pos_w.shape.size() == 3 &&
                      body_pos_w.shape[1] == NPZ_NUM_BODIES &&
                      body_pos_w.shape[2] == 3);
        if (!has_foot_z) {
            spdlog::warn("motion npz body_pos_w 가 예상({} bodies) 과 다르다 -> ref_foot_height "
                         "는 stance 로 폴백한다 (mode>=3 학습과 불일치)", NPZ_NUM_BODIES);
        }

        // mode4 미리보기(MotionPreview.h)용 골반(body 0) 선·각속도. 없으면 has_preview=false —
        // 미리보기가 필요한 슬롯이면 State_Mimic 이 기동을 거부한다(0 을 «해당 없음» 으로 보내면 안 된다).
        const bool has_v = npz_data.count("body_lin_vel_w") && npz_data.count("body_ang_vel_w");
        cnpy::NpyArray* lv = has_v ? &npz_data["body_lin_vel_w"] : nullptr;
        cnpy::NpyArray* av = has_v ? &npz_data["body_ang_vel_w"] : nullptr;
        has_preview = has_v && lv->shape.size() == 3 && lv->shape[0] == num_frames_npz && lv->shape[2] == 3 &&
                      av->shape.size() == 3 && av->shape[0] == num_frames_npz && av->shape[2] == 3 &&
                      lv->word_size == sizeof(float) && av->word_size == sizeof(float);
        if (has_v && !has_preview) {
            spdlog::warn("motion npz body_lin_vel_w/body_ang_vel_w 가 예상과 다르다 -> mode4 미리보기 "
                         "는 없음으로 취급한다");
        }

        for (size_t i = 0; i < num_frames_npz; i++)
        {
            const size_t body_stride_pos  = body_pos_w.shape[1] * body_pos_w.shape[2];
            const size_t body_stride_quat = body_quat_w.shape[1] * body_quat_w.shape[2];

            Eigen::Vector3f root_pos = Eigen::Vector3f::Map(body_pos_w.data<float>() + i * body_stride_pos);
            root_positions.push_back(root_pos);

            Eigen::Quaternionf quat(
                body_quat_w.data<float>()[i * body_stride_quat + 0], // w
                body_quat_w.data<float>()[i * body_stride_quat + 1], // x
                body_quat_w.data<float>()[i * body_stride_quat + 2], // y
                body_quat_w.data<float>()[i * body_stride_quat + 3]  // z
            );
            root_quaternions.push_back(quat);

            if (has_foot_z) {
                const float* bp = body_pos_w.data<float>() + i * body_stride_pos;
                foot_z_frames.push_back({ bp[NPZ_FOOT_IDX[0] * 3 + 2],
                                          bp[NPZ_FOOT_IDX[1] * 3 + 2] });
            }

            Eigen::VectorXf joint_position(joint_pos.shape[1]);
            for (int j = 0; j < joint_pos.shape[1]; j++) {
                joint_position[j] = joint_pos.data<float>()[i * joint_pos.shape[1] + j];
            }

            Eigen::VectorXf joint_velocity(joint_vel.shape[1]);
            for (int j = 0; j < joint_vel.shape[1]; j++) {
                joint_velocity[j] = joint_vel.data<float>()[i * joint_vel.shape[1] + j];
            }

            dof_positions.push_back(joint_position);
            dof_velocities.push_back(joint_velocity);

            if (has_preview) {
                const size_t sl = lv->shape[1] * 3, sa = av->shape[1] * 3;
                root_lin_vel.push_back(Eigen::Vector3f::Map(lv->data<float>() + i * sl));
                root_ang_vel.push_back(Eigen::Vector3f::Map(av->data<float>() + i * sa));
            }
        }
    }

    void update(float time)
    {
        // LOOP the clip so the masked/demo reference plays continuously (infinite run) —
        // e.g. mode4 dance demo keeps dancing instead of freezing at the last frame after
        // one pass. (VR override bypasses this: accessors return the VR buffer when active.)
        float t = std::max(time, 0.0f);
        int f = static_cast<int>(std::floor(t / dt));
        frame = (num_frames > 0) ? (((f % num_frames) + num_frames) % num_frames) : 0;
    }

    void reset(const isaaclab::ArticulationData & data, float t = 0.0f)
    {
        update(t);
        auto init_to_anchor = isaaclab::yawQuaternion(this->root_quaternion()).toRotationMatrix();
        auto world_to_anchor = isaaclab::yawQuaternion(data.root_quat_w).toRotationMatrix();
        world_to_init_ = world_to_anchor * init_to_anchor.transpose();
    }

    // ── VR teleop override (variant B) ──────────────────────────────────────────
    // When a VR provider is active, the masked obs read the VR reference instead of the
    // clip frame. Fed by g_poll_vr (State_Mimic.cpp) from /dev/shm/g1_vr_ref. obs terms
    // are unchanged — they just call joint_pos()/joint_vel()/root_quaternion().
    // foot_z: VR 트래커/GMR 이 준 레퍼런스 발 world-z [z_L, z_R]. has_foot_z=false 면
    // (구버전 publisher) 값을 안 믿고 obs 가 stance 로 폴백한다.
    void set_vr(const Eigen::VectorXf& dof_pos, const Eigen::VectorXf& dof_vel,
                const Eigen::Quaternionf& root_quat,
                const std::array<float, 2>& foot_z = {0.f, 0.f}, bool has_foot_z_ = false) {
        vr_dof_pos = dof_pos; vr_dof_vel = dof_vel; vr_root_quat = root_quat;
        vr_foot_z = foot_z; vr_has_foot_z = has_foot_z_;
        vr_override = true;
    }
    // Neutral standby (= robot default pose). mode2/3 are a pure VR structure: they read the VR
    // buffer, which holds VR when live or this neutral pose when not — NEVER the dance clip.
    // (Only mode4 replays the clip.) Set once at enter() via set_standby().
    void set_standby(const Eigen::VectorXf& default_dof) {
        vr_standby_dof = default_dof;
        vr_dof_pos = default_dof;
        vr_dof_vel = Eigen::VectorXf::Zero(default_dof.size());
        vr_root_quat = Eigen::Quaternionf::Identity();
        vr_has_foot_z = false;
        vr_override = false;
    }
    void clear_vr() {   // VR dropped -> reset buffer to neutral standby (NOT the clip)
        vr_override = false;
        vr_has_foot_z = false;
        if (vr_standby_dof.size() > 0) {
            vr_dof_pos = vr_standby_dof;
            vr_dof_vel = Eigen::VectorXf::Zero(vr_standby_dof.size());
            vr_root_quat = Eigen::Quaternionf::Identity();
        }
    }

    Eigen::VectorXf root_position() {
        return root_positions[frame];   // global root pos: clip only (mode3 sim; VR later)
    }
    Eigen::Quaternionf root_quaternion() {
        return vr_override ? vr_root_quat : root_quaternions[frame];
    }
    Eigen::VectorXf joint_pos() {
        return vr_override ? vr_dof_pos : dof_positions[frame];
    }
    Eigen::VectorXf joint_vel() {
        return vr_override ? vr_dof_vel : dof_velocities[frame];
    }

    // Clip-forced accessors: ALWAYS return the clip frame, ignoring any VR override.
    // mode4 (dance demo) uses these so it replays the motion ref regardless of VR state.
    Eigen::Quaternionf root_quaternion_clip() { return root_quaternions[frame]; }
    // 레퍼런스 발 높이 [z_L, z_R] (클립). 발-z 가 없으면 «두 발 접지» 로 안전 폴백한다
    // (has_foot_z 로 먼저 거르는 것이 정상 경로이고, 이건 그걸 잊었을 때의 보루).
    std::array<float, 2> foot_z_clip() const {
        if (frame < 0 || frame >= static_cast<int>(foot_z_frames.size()))
            return {STANCE_Z_FALLBACK, STANCE_Z_FALLBACK};
        return foot_z_frames[frame];
    }
    Eigen::VectorXf joint_pos_clip() { return dof_positions[frame]; }
    Eigen::VectorXf joint_vel_clip() { return dof_velocities[frame]; }

    // VR-buffer accessors: ALWAYS return the VR/standby buffer, NEVER the clip.
    // mode1/2/3 use these (mode1's values are masked to zero anyway). This is what makes
    // mode2/3 a VR-only structure: no VR -> neutral standby, VR live -> tracks VR, never dances.
    Eigen::Quaternionf root_quaternion_vr() { return vr_root_quat; }
    Eigen::VectorXf joint_pos_vr() { return vr_dof_pos; }
    Eigen::VectorXf joint_vel_vr() { return vr_dof_vel; }

    // MotionPreview.h 의 Clip 접근자 (클립 프레임 i — VR 과 무관).
    int n() const { return num_frames; }
    Eigen::Quaternionf quat(int i) const { return root_quaternions[i]; }
    Eigen::Vector3f lin(int i) const { return root_lin_vel[i]; }
    Eigen::Vector3f ang(int i) const { return root_ang_vel[i]; }
    float z(int i) const { return root_positions[i][2]; }
    const float* dof(int i) const { return dof_positions[i].data(); }

    bool vr_override = false;
    bool vr_has_foot_z = false;
    std::array<float, 2> vr_foot_z = {0.f, 0.f};
    Eigen::VectorXf vr_dof_pos, vr_dof_vel, vr_standby_dof;
    Eigen::Quaternionf vr_root_quat = Eigen::Quaternionf::Identity();

    float dt;
    int num_frames;
    float duration;

    int frame;
    std::vector<Eigen::VectorXf> root_positions;
    std::vector<Eigen::Quaternionf> root_quaternions;
    std::vector<Eigen::VectorXf> dof_positions;
    std::vector<Eigen::VectorXf> dof_velocities;
    std::vector<std::array<float, 2>> foot_z_frames;   // [z_L, z_R] per frame (클립 레퍼런스)
    bool has_foot_z = false;
    std::vector<Eigen::Vector3f> root_lin_vel, root_ang_vel;   // MotionPreview.h 용 골반 선·각속도
    bool has_preview = false;
    Eigen::Matrix3f world_to_init_;
};


REGISTER_FSM(State_Mimic)