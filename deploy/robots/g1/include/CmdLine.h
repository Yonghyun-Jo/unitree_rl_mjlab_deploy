#pragma once
// 컵 걷기(skill1) 명령 줄 = 다듬기(가속 · 저크 한계) + 미리보기 지연. 슬롯의 deploy.yaml `cmd_line:` 블록이 있을 때만 쓴다
// (없는 슬롯은 종전대로 CmdSlew.h 의 slew 1.5 하나 — 이 헤더는 그 경로를 건드리지 않는다).
//
//   조작자 목표 u ─ 다듬기 ─▶ raw ─ N 틱 지연 ─▶ exec
//                              │                 └ 컨트롤러 입력(g_loco.update) = base_vel 관측 · 걸음 생성 · foot_z
//                              └ ONNX 입력 맨 끝 3 칸(관측 항 cmd_preview) — 정책이 «곧 올 명령» 을 N 틱 먼저 본다
//
// 학습 원장 (mjlab_g1_motion, 브랜치 cup_auto_walk):
//   tasks/mdp/cmd_governor.py  governor_step · governor_step_event · fill_cmd_governor
//   tasks/mdp/cmd_preview.py   delay_base_vel_command · fill_cmd_delay
//   한계 숫자의 원장 = cmd_governor.DEPLOY_LIN (1.0 m/s² · 3.0 m/s³) · DEPLOY_WZ (4.0 rad/s² · 12.0 rad/s³) — 학습 env 의
//   값(2 · 6, wz 통과)과 일부러 다르다(급한 명령으로 학습, 부드러운 명령으로 배포 — 사용자 2026-11-19 · 11-20).
//   숫자는 이 헤더에 두지 않는다: deploy.yaml 이 갖고, check_slot_parity 가 ONNX 메타(cmd_filter_* · cmd_preview_steps)와 대조한다.
// 골든 = tests/golden_cmd_line.inc (deploy/scripts/gen_cmd_line_golden.py 가 위 학습 함수를 그대로 불러 만든다).
//
// 성질(tests/test_cmd_line.cpp): 축마다 독립 · 정지 명령은 «정확히» 0 에 닿는다(GaitLut 정지 게이트 stand_eps 1e-6 이 제때 열림) ·
// 지나치지 않는다 · exec == raw(t − N) · 체류 시작은 멈춤(줄을 0 으로 채움 = 학습 리셋의 fill).
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace g1::cmd_line {

struct Limits {
    float a_max = 0.f;   // 가속도 한계 [m/s² 또는 rad/s²]
    float j_max = 0.f;   // 저크 한계   [m/s³ 또는 rad/s³]
    bool on() const { return a_max > 0.f && j_max > 0.f; }   // 둘 다 양수일 때만 다듬는다 (0 · 0 = 그대로 통과)
};

struct Config {
    Limits lin;            // vx · vy (축마다 따로)
    Limits wz;             // 회전 — 꺼져 있으면 통과(학습 env 와 같은 꼴)
    int delay_steps = 0;   // 미리보기 지연 틱 수 (0 = exec 는 raw 그대로)
    bool on() const { return lin.on() || wz.on() || delay_steps > 0; }
};

struct State {
    std::array<float, 3> raw = {0.f, 0.f, 0.f};    // 다듬은 명령 [vx, vy, wz] = ONNX 입력 cmd_preview
    std::array<float, 3> acc = {0.f, 0.f, 0.f};    // 다듬기의 가속도 상태
    std::array<float, 3> exec = {0.f, 0.f, 0.f};   // 지연 뒤 = 컨트롤러 입력
    std::vector<std::array<float, 3>> line;        // 지연 줄 (delay_steps 칸 링버퍼)
    int ptr = 0;
};

// 한 틱: (v, a) 를 목표 u 쪽으로 — cmd_governor.governor_step 과 같은 식.
//   원하는 가속도 = 남은 거리에서 저크 한계로 멈출 수 있는 최대 sign(e)·min(a_max, √(jd²/4 + 2 j |e|) − jd/2),
//   가속도 변화는 j·dt 로 자른다. 이 틱에 목표를 넘으면 그 틱에 목표에 세운다(다음 틱 가속도 0).
inline void governor_step(float& v, float& a, float u, float dt, float a_max, float j_max) {
    const float e = u - v;
    const float s = static_cast<float>((e > 0.f) - (e < 0.f));
    const float jd = j_max * dt;
    const float brake = std::sqrt(std::max(jd * jd / 4.0f + 2.0f * j_max * std::abs(e), 0.0f)) - jd / 2.0f;
    const float a_star = s * std::min(brake, a_max);
    float a_new = a + std::clamp(a_star - a, -jd, jd);
    float v_new = v + a_new * dt;
    if ((u - v_new) * e <= 0.0f) {   // 넘어간다(또는 이미 목표) → 딱 맞게 내려앉는다
        v_new = u;
        a_new = e / dt;
    }
    v = v_new;
    a = a_new;
}

// 체류(Mimic 진입) 시작: 멈춤에서 시작하고 지연 줄도 멈춤으로 채운다 — 학습 리셋의 fill_cmd_governor · fill_cmd_delay.
inline void reset(State& s, const Config& c) {
    s.raw = {0.f, 0.f, 0.f};
    s.acc = {0.f, 0.f, 0.f};
    s.exec = {0.f, 0.f, 0.f};
    s.line.assign(static_cast<size_t>(std::max(c.delay_steps, 0)), std::array<float, 3>{0.f, 0.f, 0.f});
    s.ptr = 0;
}

// dt 초 한 틱 전진 (정책 주기에 한 번). 순서 = 학습 env step 이벤트: 다듬기 → 지연.
inline void step(State& s, const Config& c, const std::array<float, 3>& tgt, float dt) {
    for (int i = 0; i < 2; ++i) {
        if (c.lin.on()) governor_step(s.raw[i], s.acc[i], tgt[i], dt, c.lin.a_max, c.lin.j_max);
        else s.raw[i] = tgt[i];
    }
    if (c.wz.on()) governor_step(s.raw[2], s.acc[2], tgt[2], dt, c.wz.a_max, c.wz.j_max);
    else s.raw[2] = tgt[2];
    if (s.line.empty()) { s.exec = s.raw; return; }
    s.exec = s.line[static_cast<size_t>(s.ptr)];   // 가장 오래된 raw 를 꺼내고
    s.line[static_cast<size_t>(s.ptr)] = s.raw;    // 그 자리에 지금 raw 를 넣는다
    s.ptr = (s.ptr + 1) % static_cast<int>(s.line.size());
}

}  // namespace g1::cmd_line
