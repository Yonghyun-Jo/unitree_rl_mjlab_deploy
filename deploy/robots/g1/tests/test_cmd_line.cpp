// test_cmd_line.cpp — 컵 걷기 명령 줄(CmdLine.h: 다듬기 + 미리보기 지연)이 학습 함수와 같은가.
// 골든 = golden_cmd_line.inc (deploy/scripts/gen_cmd_line_golden.py — 학습 repo 의 cmd_governor · cmd_preview 를 그대로 부른 값).
// 빌드: g++ -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include test_cmd_line.cpp   (릴리스 빌드와 같은 최적화)
#include "CmdLine.h"
#include <array>
#include <cmath>
#include <cstdio>

#include "golden_cmd_line.inc"

using namespace g1::cmd_line;
static int fails = 0;
static void chk(bool ok, const char* what) {
    if (!ok) { std::printf("FAIL %s\n", what); ++fails; }
}

int main() {
    // 1) 골든: 학습 함수와 틱마다 같은 raw · exec (float32 반올림 차이만 허용)
    for (int c = 0; c < kCmdLineCaseN; ++c) {
        const CmdLineCase& k = kCmdLineCases[c];
        Config cfg;
        cfg.lin = {k.lin_a, k.lin_j};
        cfg.wz = {k.wz_a, k.wz_j};
        cfg.delay_steps = k.delay;
        State s;
        reset(s, cfg);
        float worst = 0.f;
        for (int t = 0; t < k.n; ++t) {
            const float* r = kCmdLineRows[k.off + t];
            step(s, cfg, {r[0], r[1], r[2]}, kCmdLineDt);
            for (int i = 0; i < 3; ++i) {
                worst = std::max(worst, std::abs(s.raw[i] - r[3 + i]));
                worst = std::max(worst, std::abs(s.exec[i] - r[6 + i]));
            }
        }
        if (worst >= 1e-5f) std::printf("  case %s: max|Δ| = %g\n", k.name, worst);
        chk(worst < 1e-5f, "골든(학습 함수)과 raw · exec 일치");
    }

    const float DT = 0.02f;
    Config dep;                       // 배포 한계 (골든 첫 경우와 같은 값)
    dep.lin = {kCmdLineCases[0].lin_a, kCmdLineCases[0].lin_j};
    dep.wz = {kCmdLineCases[0].wz_a, kCmdLineCases[0].wz_j};
    dep.delay_steps = kCmdLineCases[0].delay;
    chk(dep.lin.on() && dep.wz.on() && dep.delay_steps == 15, "배포 경우 = 선속도 · wz 한계 + 15 틱");

    // 2) 정지 명령은 «정확히» 0 에 닿고(정지 게이트 stand_eps 1e-6), exec 는 정확히 15 틱 뒤에 따라온다. 지나치지 않는다.
    {
        State s; reset(s, dep);
        for (int t = 0; t < 200; ++t) step(s, dep, {1.0f, 0.f, 0.f}, DT);
        chk(s.raw[0] == 1.0f && s.exec[0] == 1.0f, "1.0 에 정확히 도착");
        int n_raw = -1, n_exec = -1; bool under = false; float max_dv = 0.f, max_da = 0.f, prev_v = s.raw[0], prev_a = 0.f;
        for (int t = 1; t <= 400 && n_exec < 0; ++t) {
            step(s, dep, {0.f, 0.f, 0.f}, DT);
            const float a = (s.raw[0] - prev_v) / DT;
            max_dv = std::max(max_dv, std::abs(s.raw[0] - prev_v));
            if (n_raw < 0 && s.raw[0] != 0.0f) max_da = std::max(max_da, std::abs(a - prev_a));   // 도착 틱은 딱 맞게 내려앉는다
            prev_v = s.raw[0]; prev_a = a;
            if (s.raw[0] < 0.f || s.exec[0] < 0.f) under = true;
            if (n_raw < 0 && s.raw[0] == 0.0f) n_raw = t;
            if (n_exec < 0 && s.exec[0] == 0.0f) n_exec = t;
        }
        chk(n_raw > 0 && n_exec > 0, "raw · exec 가 정확히 0 에 도착");
        chk(n_exec == n_raw + 15, "exec 는 raw 보다 정확히 15 틱 늦다");
        chk(!under, "0 을 지나치지 않는다");
        chk(max_dv <= dep.lin.a_max * DT + 1e-6f, "틱당 속도 변화 ≤ a_max·dt");
        chk(max_da <= dep.lin.j_max * DT + 1e-4f, "틱당 가속도 변화 ≤ j_max·dt (도착 틱 전까지)");
        chk(n_raw >= 60 && n_raw <= 75, "1.0 → 0 은 약 1.33 s (가속 1.0 · 저크 3)");
    }

    // 3) 지연: 매 틱 exec == 15 틱 전의 raw
    {
        State s; reset(s, dep);
        std::array<std::array<float, 3>, 300> hist{};
        bool ok = true;
        for (int t = 0; t < 300; ++t) {
            const std::array<float, 3> u = {t < 100 ? 2.0f : -1.0f, t < 180 ? 0.4f : 0.f, t < 60 ? 1.5f : -1.5f};
            step(s, dep, u, DT);
            hist[t] = s.raw;
            if (t >= 15) for (int i = 0; i < 3; ++i) ok = ok && (s.exec[i] == hist[t - 15][i]);
            else for (int i = 0; i < 3; ++i) ok = ok && (s.exec[i] == 0.0f);          // 체류 시작 = 멈춤으로 채운 줄
        }
        chk(ok, "exec == raw(t − 15), 처음 15 틱은 0");
    }

    // 4) 축은 서로 독립(학습 함수는 축마다 따로 다듬는다) · wz 한계가 없으면 wz 는 그대로 통과
    {
        Config c = dep; c.wz = {0.f, 0.f};
        chk(!c.wz.on(), "wz 한계 0 = 통과");
        State s; reset(s, c);
        step(s, c, {1.0f, 0.f, 2.0f}, DT);
        chk(s.raw[2] == 2.0f, "wz 통과: 한 틱에 목표");
        chk(s.raw[0] > 0.f && s.raw[0] < 0.01f, "vx 는 다듬어진다");
        chk(s.raw[1] == 0.0f, "vy 는 vx 와 무관하게 0");
    }

    // 5) 지연 0 = exec 는 raw 그대로 / 꺼진 설정은 on() 이 false
    {
        Config c = dep; c.delay_steps = 0;
        State s; reset(s, c);
        step(s, c, {1.0f, 0.f, 0.f}, DT);
        chk(s.exec[0] == s.raw[0] && s.raw[0] > 0.f, "지연 0 = exec == raw");
        Config off;
        chk(!off.on() && dep.on(), "빈 설정은 꺼짐");
    }

    // 6) 체류 리셋: 가속도 상태 · 줄이 지워진다
    {
        State s; reset(s, dep);
        for (int t = 0; t < 30; ++t) step(s, dep, {2.0f, 0.5f, 1.0f}, DT);
        reset(s, dep);
        bool zero = true;
        for (int i = 0; i < 3; ++i) zero = zero && s.raw[i] == 0.f && s.exec[i] == 0.f && s.acc[i] == 0.f;
        step(s, dep, {0.f, 0.f, 0.f}, DT);
        for (int i = 0; i < 3; ++i) zero = zero && s.raw[i] == 0.f && s.exec[i] == 0.f;
        chk(zero, "reset 뒤 = 멈춤");
    }

    if (fails == 0) std::printf("test_cmd_line: all ok\n");
    return fails ? 1 : 0;
}
