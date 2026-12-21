#pragma once
// State_SysId.h — 매단 로봇의 관절 식별용 가진 궤적 재생 (g1 전용, 🅐 구역).
//
// tools/sysid_excite_gen.py 가 만든 CSV(관절 목표 위치 29 개, 100 Hz)를 선형 보간해 PD 목표로 넣는다.
// gain 은 CSV 머리 줄의 배포 gain(식별과 배포가 같은 gain 을 써야 한다). 정책 · ONNX 는 쓰지 않는다.
//
// 🔴 로봇을 «매단» 상태에서만 쓴다. 발이 바닥에 닿아 있으면 넘어진다.
//    순서: Passive → f(FixStand) → y(SysId). 진입하면 ramp_s 동안 지금 자세에서 궤적 첫 자세로 옮기고 재생한다.
//    p = Passive(즉시 정지). 재생이 끝나면 첫 자세를 유지한다.
// 안전: 목표는 관절 한계 안쪽으로 자른다 · 목표와 실측이 err_abort 넘게 벌어지거나 관절 속도가 vel_abort 를 넘으면
//       그 자리에서 kp 0 · kd 3(감쇠)으로 바꾸고 멈춘다(p 로 나간다).
// 설정(config.yaml FSM.SysId): file · amp_scale(첫 자세 기준 진폭 배율, 첫 시험은 0.5) · ramp_s · err_abort · vel_abort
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
        if (const char* e = std::getenv("G1_SYSID_AMP")) amp_scale_ = std::atof(e);
        amp_scale_ = std::min(1.0f, std::max(0.0f, amp_scale_));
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
        aborted_ = false; done_logged_ = false; seg_logged_ = -1;
        t0_ = now();
        g1::StateDump::shared().open_from_env("G1_STATE_CSV", GaitAux::header());
        spdlog::info("[sysid] 시작 — 궤적 {:.1f} s · 진폭 배율 {:.2f} · 옮기기 {:.1f} s · p = 정지", t_.back(), amp_scale_, ramp_s_);
    }

    void run()
    {
        if (!ok_) return;
        if (aborted_) {                                   // 감쇠만 — 목표는 실측을 따라간다
            for (int i = 0; i < 29; ++i) lowcmd->msg_.motor_cmd()[i].q() = lowstate->msg_.motor_state()[i].q();
            return;
        }
        const double t = now() - t0_;
        std::array<float, 29> qd;
        if (t < ramp_s_) {                                // 지금 자세 → 궤적 첫 자세 (부드러운 S 곡선)
            const float u = static_cast<float>(t / ramp_s_), s = u * u * (3 - 2 * u);
            for (int i = 0; i < 29; ++i) qd[i] = q_start_[i] + s * (q_[0][i] - q_start_[i]);
        } else {
            sample(t - ramp_s_, qd);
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
        if (!done_logged_ && t - ramp_s_ >= t_.back()) {
            done_logged_ = true;
            spdlog::info("[sysid] 재생 끝 — 첫 자세 유지 중. p 로 Passive");
        }
        if (g1::StateDump::shared().on()) {
            GaitAux aux;
            g1::StateDump::shared().tick(FSMState::lowstate->msg_, lowcmd->msg_, aux);
        }
    }

private:
    static double now() { return (double)unitree::common::GetCurrentTimeMillisecond() * 1e-3; }

    void abort(int j, float q, float qd, float dq)
    {
        aborted_ = true;
        for (int i = 0; i < 29; ++i) {
            auto& m = lowcmd->msg_.motor_cmd()[i];
            m.kp() = 0; m.kd() = 3; m.dq() = 0; m.tau() = 0;
            m.q() = lowstate->msg_.motor_state()[i].q();
        }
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

    bool ok_ = false, aborted_ = false, done_logged_ = false;
    int seg_logged_ = -1;
    float amp_scale_ = 0.5f, ramp_s_ = 4.0f, err_abort_ = 0.9f, vel_abort_ = 12.0f;
    double t0_ = 0.0, rate_ = 100.0;
    std::vector<double> t_;
    std::vector<std::array<float, 29>> q_;
    std::array<float, 29> kp_{}, kd_{}, lo_{}, hi_{}, q_start_{};
};

REGISTER_FSM(State_SysId)
