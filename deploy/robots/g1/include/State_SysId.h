#pragma once
// State_SysId.h — 매단 로봇의 관절 식별용 가진 궤적 재생 (g1 전용, 🅐 구역).
//
// tools/sysid_excite_gen.py 가 만든 CSV(관절 목표 위치 29 개, 100 Hz)를 선형 보간해 PD 목표로 넣는다.
// gain 은 CSV 머리 줄의 배포 gain(식별과 배포가 같은 gain 을 써야 한다). 정책 · ONNX 는 쓰지 않는다.
//
// 🔴 로봇을 «매단» 상태에서만 쓴다. 발이 바닥에 닿아 있으면 넘어진다.
//    순서: Passive → f(FixStand) → y(SysId). 진입하면 delay_s 동안 지금 자세로 기다렸다가(혼자 시험할 때 로봇 곁으로
//    갈 시간) ramp_s 동안 궤적 첫 자세로 옮기고 재생한다. run_s > 0 이면 그 시간만 재생한다.
//    재생이 끝나면(또는 run_s 가 차면) 첫 자세로 돌아와 end_hold_s 동안 버틴 뒤 스스로 감쇠(kp 0 · kd 3)로 풀린다.
//    p = Passive(즉시 정지).
// 안전: 목표는 관절 한계 안쪽으로 자른다 · 목표와 실측이 err_abort 넘게 벌어지거나 관절 속도가 vel_abort 를 넘으면
//       그 자리에서 kp 0 · kd 3(감쇠)으로 바꾸고 멈춘다(p 로 나간다).
// 설정(config.yaml FSM.SysId): file · amp_scale(첫 자세 기준 진폭 배율, 첫 시험은 0.5) · ramp_s · err_abort · vel_abort
//       · delay_s(G1_SYSID_DELAY) · run_s(G1_SYSID_RUN_S, 0 = 궤적 전체) · end_hold_s
#include "FSM/FSMState.h"
#include "StateDump.h"
#include "MaskedLocoController.h"   // GaitAux (StateDump 의 덧붙임 열)
#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <vector>

class State_SysId : public FSMState
{
public:
    State_SysId(int state, std::string state_string = "SysId")
    : FSMState(state, state_string)
    {
        auto cfg = param::config["FSM"]["SysId"];
        std::filesystem::path file = cfg["file"].as<std::string>();
        if (file.is_relative()) file = param::proj_dir / file;
        amp_scale_ = cfg["amp_scale"] ? cfg["amp_scale"].as<float>() : 0.5f;
        ramp_s_    = cfg["ramp_s"] ? cfg["ramp_s"].as<float>() : 4.0f;
        err_abort_ = cfg["err_abort"] ? cfg["err_abort"].as<float>() : 0.9f;
        vel_abort_ = cfg["vel_abort"] ? cfg["vel_abort"].as<float>() : 12.0f;
        delay_s_    = cfg["delay_s"] ? cfg["delay_s"].as<float>() : 5.0f;
        run_s_      = cfg["run_s"] ? cfg["run_s"].as<float>() : 0.0f;
        end_hold_s_ = cfg["end_hold_s"] ? cfg["end_hold_s"].as<float>() : 2.0f;
        if (const char* e = std::getenv("G1_SYSID_AMP")) amp_scale_ = std::atof(e);
        if (const char* e = std::getenv("G1_SYSID_DELAY")) delay_s_ = std::atof(e);
        if (const char* e = std::getenv("G1_SYSID_RUN_S")) run_s_ = std::atof(e);
        amp_scale_ = std::min(1.0f, std::max(0.0f, amp_scale_));
        delay_s_   = std::min(60.0f, std::max(0.0f, delay_s_));
        run_s_     = std::max(0.0f, run_s_);
        load(file.string());
    }

    void enter()
    {
        if (!ok_) { spdlog::critical("[sysid] 궤적 파일을 읽지 못했다 — 아무것도 하지 않는다(p 로 나갈 것)"); return; }
        for (int i = 0; i < 29; ++i) {
            auto& m = lowcmd->msg_.motor_cmd()[i];
            q_start_[i] = lowstate->msg_.motor_state()[i].q();
            m.q() = q_start_[i]; m.dq() = 0; m.tau() = 0;
            m.kp() = kp_[i]; m.kd() = kd_[i];
        }
        aborted_ = false; done_logged_ = false; released_ = false; seg_logged_ = -1; count_logged_ = -1;
        play_T_ = (run_s_ > 0 && run_s_ < t_.back()) ? run_s_ : t_.back();
        sample(play_T_ - 1e-6, q_stop_);                  // 재생을 끊는 순간의 목표 — 여기서 첫 자세로 되돌린다
        t0_ = now();
        g1::StateDump::shared().open_from_env("G1_STATE_CSV", GaitAux::header());
        spdlog::info("[sysid] {:.0f} s 뒤 시작 — 재생 {:.1f} s(궤적 {:.1f} s) · 진폭 배율 {:.2f} · 옮기기 {:.1f} s · 끝나면 스스로 감쇠 · p = 정지",
                     delay_s_, play_T_, t_.back(), amp_scale_, ramp_s_);
    }

    void run()
    {
        if (!ok_) return;
        if (aborted_ || released_) {                      // 감쇠만 — 목표는 실측을 따라간다
            for (int i = 0; i < 29; ++i) lowcmd->msg_.motor_cmd()[i].q() = lowstate->msg_.motor_state()[i].q();
            return;
        }
        const double t = now() - t0_ - delay_s_;         // 음수 = 시작 대기(지금 자세 유지)
        std::array<float, 29> qd;
        if (t < 0) {
            const int left = static_cast<int>(std::ceil(-t));
            if (left != count_logged_) { count_logged_ = left; spdlog::info("[sysid] 시작까지 {} s", left); }
            qd = q_start_;
        } else if (t < ramp_s_) {                                // 지금 자세 → 궤적 첫 자세 (부드러운 S 곡선)
            const float u = static_cast<float>(t / ramp_s_), s = u * u * (3 - 2 * u);
            for (int i = 0; i < 29; ++i) qd[i] = q_start_[i] + s * (q_[0][i] - q_start_[i]);
        } else if (t - ramp_s_ < play_T_) {
            sample(t - ramp_s_, qd);
        } else {                                          // 끊은 자리 → 첫 자세 → 버티기 → 감쇠
            const double te = t - ramp_s_ - play_T_;
            if (!done_logged_) {
                done_logged_ = true;
                spdlog::info("[sysid] 재생 끝({:.1f} s) — 첫 자세로 돌아간 뒤 {:.1f} s 버티고 감쇠로 풀린다", play_T_, end_hold_s_);
            }
            if (te < ramp_s_) {
                const float u = static_cast<float>(te / ramp_s_), s = u * u * (3 - 2 * u);
                for (int i = 0; i < 29; ++i) qd[i] = q_stop_[i] + s * (q_[0][i] - q_stop_[i]);
            } else if (te < ramp_s_ + end_hold_s_) {
                qd = q_[0];
            } else {
                release();
                return;
            }
        }
        for (int i = 0; i < 29; ++i) {
            qd[i] = std::min(hi_[i] - 0.03f, std::max(lo_[i] + 0.03f, qd[i]));
            const auto& ms = lowstate->msg_.motor_state()[i];
            if (t > ramp_s_ && (std::fabs(ms.q() - qd[i]) > err_abort_ || std::fabs(ms.dq()) > vel_abort_)) {
                abort(i, ms.q(), qd[i], ms.dq());
                return;
            }
            lowcmd->msg_.motor_cmd()[i].q() = qd[i];
        }
        if (g1::StateDump::shared().on()) {
            GaitAux aux;
            g1::StateDump::shared().tick(FSMState::lowstate->msg_, lowcmd->msg_, aux);
        }
    }

private:
    static double now() { return (double)unitree::common::GetCurrentTimeMillisecond() * 1e-3; }

    void damp()
    {
        for (int i = 0; i < 29; ++i) {
            auto& m = lowcmd->msg_.motor_cmd()[i];
            m.kp() = 0; m.kd() = 3; m.dq() = 0; m.tau() = 0;
            m.q() = lowstate->msg_.motor_state()[i].q();
        }
    }

    void release()
    {
        released_ = true;
        damp();
        spdlog::info("[sysid] 끝 — 감쇠(kp 0 · kd 3)로 풀었다. p 로 Passive, 다시 하려면 p → f → y");
    }

    void abort(int j, float q, float qd, float dq)
    {
        aborted_ = true;
        damp();
        spdlog::critical("[sysid] 🔴 중단 — 관절 {} 실측 {:.3f} 목표 {:.3f} 속도 {:.2f} (한도: 오차 {:.2f} rad · 속도 {:.1f} rad/s). 감쇠로 전환, p 로 나갈 것",
                         j, q, qd, dq, err_abort_, vel_abort_);
    }

    // 궤적 시각 tt 의 목표(선형 보간). 끝을 넘으면 첫 자세. 진폭 배율은 첫 자세 기준.
    void sample(double tt, std::array<float, 29>& out)
    {
        if (tt >= t_.back()) { out = q_[0]; return; }
        size_t k = static_cast<size_t>(tt * rate_);
        if (k + 1 >= t_.size()) k = t_.size() - 2;
        const float a = static_cast<float>((tt - t_[k]) * rate_);
        for (int i = 0; i < 29; ++i) {
            const float v = q_[k][i] + a * (q_[k + 1][i] - q_[k][i]);
            out[i] = q_[0][i] + amp_scale_ * (v - q_[0][i]);
        }
    }

    void load(const std::string& path)
    {
        std::ifstream f(path);
        if (!f) { spdlog::warn("[sysid] 궤적 파일 없음: {} (SysId 상태는 꺼진 채로 둔다)", path); return; }
        std::string line;
        bool got[4] = {false, false, false, false};
        while (std::getline(f, line)) {
            if (line.empty()) continue;
            if (line[0] == '#') {
                std::istringstream ss(line.substr(1));
                std::string tag; ss >> tag;
                std::array<float, 29>* dst = tag == "kp" ? &kp_ : tag == "kd" ? &kd_ : tag == "lo" ? &lo_ : tag == "hi" ? &hi_ : nullptr;
                if (!dst) continue;
                int n = 0; float v;
                while (n < 29 && (ss >> v)) (*dst)[n++] = v;
                if (n == 29) got[tag == "kp" ? 0 : tag == "kd" ? 1 : tag == "lo" ? 2 : 3] = true;
                continue;
            }
            for (auto& c : line) if (c == ',') c = ' ';
            std::istringstream ss(line);
            double tv; std::array<float, 29> row; int n = 0; float v;
            if (!(ss >> tv)) continue;
            while (n < 29 && (ss >> v)) row[n++] = v;
            if (n != 29) { spdlog::critical("[sysid] 행의 칸 수가 29 가 아니다: {}", path); return; }
            t_.push_back(tv); q_.push_back(row);
        }
        if (t_.size() < 10 || !(got[0] && got[1] && got[2] && got[3])) {
            spdlog::critical("[sysid] 궤적 파일이 불완전하다(행 {} · 머리 줄 kp/kd/lo/hi 필요): {}", t_.size(), path);
            return;
        }
        rate_ = (t_.size() - 1) / (t_.back() - t_.front());
        for (int i = 0; i < 29; ++i) {                       // gain 상식 범위 밖이면 쓰지 않는다
            if (!(kp_[i] > 0 && kp_[i] <= 200 && kd_[i] > 0 && kd_[i] <= 20)) {
                spdlog::critical("[sysid] gain 이 범위 밖이다(관절 {} kp {} kd {})", i, kp_[i], kd_[i]);
                return;
            }
        }
        ok_ = true;
        spdlog::info("[sysid] 궤적 {} 행 · {:.1f} s · {:.0f} Hz ({})", t_.size(), t_.back(), rate_, path);
    }

    bool ok_ = false, aborted_ = false, done_logged_ = false, released_ = false;
    int seg_logged_ = -1, count_logged_ = -1;
    float amp_scale_ = 0.5f, ramp_s_ = 4.0f, err_abort_ = 0.9f, vel_abort_ = 12.0f;
    float delay_s_ = 5.0f, run_s_ = 0.0f, end_hold_s_ = 2.0f;
    double t0_ = 0.0, rate_ = 100.0, play_T_ = 0.0;
    std::vector<double> t_;
    std::vector<std::array<float, 29>> q_;
    std::array<float, 29> kp_{}, kd_{}, lo_{}, hi_{}, q_start_{}, q_stop_{};
};

REGISTER_FSM(State_SysId)
