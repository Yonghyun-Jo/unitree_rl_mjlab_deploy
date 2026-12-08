// test_mode5_driver.cpp — Mode5Driver 가 학습 쪽 GoalDriver 와 «틱 단위로» 같은가.
//   골든 = tests/golden_mode5_driver.inc (gen_mode5_presets_header.py 가 파이썬 GoalDriver 를 돌려 만든다).
//   g++ -std=gnu++17 -O2 -Wall -Wextra -Werror=switch -I../include test_mode5_driver.cpp -o /tmp/t && /tmp/t
#include "Mode5Driver.h"
#include "Mode5PresetsCup.h"
#include "Mode5PresetsCupQ.h"
#include "Mode5PresetsCupQ125.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include "golden_mode5_driver.inc"
#include "golden_mode5_driver_cup.inc"

static int g_fail = 0;
static void chk(bool c, const char* what) { std::printf("  %s %s\n", c ? "ok  " : "FAIL", what); if (!c) ++g_fail; }

int main() {
  // 1) 골든: 53칸 명령 · hold 상태가 파이썬과 같다
  g1::Mode5Driver d(kGoldenM5Dt);
  double worst = 0.0; int bad = 0;
  for (int i = 0; i < kGoldenM5N; ++i) {
    const GoldenStep& s = kGoldenM5[i];
    if (s.reset) d.reset();
    if (s.press >= 0) d.press(s.press);
    const g1::Mode5Driver::Cmd c = d.tick(s.z, {s.g[0], s.g[1], s.g[2]});
    for (int k = 0; k < m5::CMD_DIM; ++k) {
      const double e = std::fabs(double(c[k]) - double(s.cmd[k]));
      if (e > worst) worst = e;
      if (e > 1e-6 && bad < 5) { std::printf("  step %d slot %d: cpp %.7f py %.7f\n", i, k, c[k], s.cmd[k]); ++bad; }
    }
    if (d.holding() != bool(s.hold) && bad < 5) { std::printf("  step %d hold: cpp %d py %d\n", i, d.holding(), s.hold); ++bad; }
  }
  std::printf("[m5 golden] %d steps, worst %.2e\n", kGoldenM5N, worst);
  chk(bad == 0, "golden: 명령·hold 가 파이썬 GoalDriver 와 같다");

  // 2) 성질
  g1::Mode5Driver e;
  chk(!e.active() && e.tick(0.7, {0.f, 0.f, -1.f})[m5::SLOT_T_GOAL] == 0.f, "press 전 tick = 0 명령");
  chk(!e.press(-1) && !e.press(m5::N_PRESETS), "범위 밖 press 거부");
  chk(e.press(m5::ENTER_PRESET) && !e.standing_hold(), "진입 자세 press 직후는 hold 아님");
  for (int t = 0; t < 40; ++t) e.tick(m5::PRESETS[m5::ENTER_PRESET].z, {0.f, 0.f, -1.f});
  chk(e.standing_hold(), "직립 높이에 0.5 s 넘게 머물면 standing_hold");
  const int other = (m5::ENTER_PRESET + 1) % m5::N_PRESETS;
  e.press(other);
  chk(!e.standing_hold(), "다른 자세를 누르면 standing_hold 해제");
  int n_keys = 0;
  for (const m5::Preset& p : m5::PRESETS) if (p.key != '\0') { ++n_keys; chk(m5::preset_by_key(p.key) >= 0, p.name); }
  chk(n_keys == 6 && m5::preset_by_key('1') < 0 && m5::preset_by_key('w') < 0, "자세 키 6개, 모드·조작 키와 안 겹침");

  // 3) 컵 판(2026-11-28): 골든 = 컵 학습 원장의 GoalDriver(tests/golden_mode5_driver_cup.inc)
  g1::Mode5Driver dc(kGoldenM5CupDt, &m5::PRESETS_CUP);
  double worst_c = 0.0; int bad_c = 0;
  for (int i = 0; i < kGoldenM5CupN; ++i) {
    const GoldenStepCup& s = kGoldenM5Cup[i];
    if (s.reset) dc.reset();
    if (s.press >= 0) dc.press(s.press);
    const g1::Mode5Driver::Cmd c = dc.tick(s.z, {s.g[0], s.g[1], s.g[2]});
    for (int k = 0; k < m5::CMD_DIM; ++k) {
      const double e = std::fabs(double(c[k]) - double(s.cmd[k]));
      if (e > worst_c) worst_c = e;
      if (e > 1e-6 && bad_c < 5) { std::printf("  cup step %d slot %d: cpp %.7f py %.7f\n", i, k, c[k], s.cmd[k]); ++bad_c; }
    }
    if (dc.holding() != bool(s.hold) && bad_c < 5) { std::printf("  cup step %d hold: cpp %d py %d\n", i, dc.holding(), s.hold); ++bad_c; }
  }
  std::printf("[m5 golden cup] %d steps, worst %.2e\n", kGoldenM5CupN, worst_c);
  chk(bad_c == 0, "컵 골든: 명령·hold 가 컵 원장 GoalDriver 와 같다");
  chk(&g1::Mode5Driver().table() == &m5::PRESETS && &dc.table() == &m5::PRESETS_CUP, "표 선택: 기본 = PRESETS · 컵 = PRESETS_CUP");
  // 드러누움 6 s 유지 → 컵 판만 t_goal 이 1.25 에서 멈춘다(기본 판은 T_GOAL_MAX 까지)
  const int lie = m5::preset_by_key('n');
  auto lie_tgoal = [&](const g1::Mode5Driver::Table* tab) {
    g1::Mode5Driver d6(0.02, tab);
    d6.press(lie);
    const m5::Preset& p = (*tab)[lie];
    float t_goal = 0.f;
    for (int t = 0; t < 300; ++t) t_goal = d6.tick(p.z, p.g_pelvis_unit)[m5::SLOT_T_GOAL];
    return t_goal;
  };
  chk(std::fabs(lie_tgoal(&m5::PRESETS_CUP) - 1.25f) < 1e-6f, "컵 판 드러누움 유지 t_goal = 1.25 에서 멈춤");
  chk(std::fabs(lie_tgoal(&m5::PRESETS) - float(m5::T_GOAL_MAX)) < 1e-6f, "기본 판 드러누움 유지 t_goal = T_GOAL_MAX 까지");

  // 4) press_hold(2026-11-29): 곧장 유지 · t_goal 포화 — 학습 네발 유지 행(시작 유지 · 표 quad_hold = t_goal 3.0)
  const int qx = m5::preset_by_key('x'), qz = m5::preset_by_key('z');
  {  // press_hold_is_saturated_hold
    g1::Mode5Driver h(0.02, &m5::PRESETS);
    const m5::Preset& p = m5::PRESETS[qx];
    const float want = float(p.hold_t_goal_max >= 0.0 ? std::min(m5::T_GOAL_MAX, p.hold_t_goal_max) : m5::T_GOAL_MAX);
    chk(h.press_hold(qx), "press_hold(x) 받음");
    g1::Mode5Driver::Cmd c = h.tick(0.0, {0.f, 0.f, -1.f});
    chk(h.holding() && c[m5::SLOT_T_GOAL] == want && c[m5::SLOT_Z_MASK] == p.hold_z_mask, "press_hold 첫 tick = 유지 · t_goal 포화");
    bool same = true;
    for (int t = 0; t < 100; ++t) {
      c = h.tick(0.0, {0.f, 0.f, -1.f});
      same = same && h.holding() && c[m5::SLOT_T_GOAL] == want;
    }
    chk(same, "press_hold 뒤 100 tick 유지 · t_goal 그대로(도착 판정 안 함)");
  }
  {  // press_hold_then_press_is_normal_transit
    g1::Mode5Driver h(0.02, &m5::PRESETS);
    h.press_hold(qx);
    h.tick(0.42, {0.f, 0.f, -1.f});
    h.press(qz);
    const g1::Mode5Driver::Cmd c = h.tick(0.42, {0.f, 0.f, -1.f});
    chk(!h.holding() && c[m5::SLOT_T_GOAL] == 0.0f && c[m5::SLOT_Z_MASK] == m5::PRESETS[qz].transit_z_mask,
        "press_hold 뒤 press(z) = 보통 전이(t_goal 0 부터)");
  }
  {  // press_hold_out_of_range
    g1::Mode5Driver h;
    chk(!h.press_hold(-1) && !h.press_hold(m5::N_PRESETS) && !h.active(), "범위 밖 press_hold 거부");
  }
  // 5) 컵 네발 판(2026-11-29, Mode5PresetsCupQ.h): x 를 뺀 행 = 컵 판 · x 행 = 학습 네발 유지(z_mask 0 · 상한 없음)
  {  // cupq_rows_equal_cup_except_x
    bool same = true;
    for (int i = 0; i < m5::N_PRESETS; ++i) {
      if (i == qx) continue;
      const m5::Preset &a = m5::PRESETS_CUPQ[i], &b = m5::PRESETS_CUP[i];
      same = same && std::strcmp(a.name, b.name) == 0 && a.key == b.key && a.z == b.z && a.transit_z_mask == b.transit_z_mask &&
             a.hold_z_mask == b.hold_z_mask && a.hold_z_mask_s == b.hold_z_mask_s && a.hold_t_goal_max == b.hold_t_goal_max &&
             a.g_pelvis_unit == b.g_pelvis_unit && a.cmd == b.cmd && a.n == b.n;
    }
    chk(same, "컵 네발 판: x 를 뺀 행이 컵 판과 같다");
  }
  {  // cupq_x_row
    const m5::Preset &a = m5::PRESETS_CUPQ[qx], &b = m5::PRESETS_CUP[qx];
    chk(a.transit_z_mask == 0.0f && a.hold_z_mask == 0.0f && a.hold_z_mask_s == -1.0 && a.hold_t_goal_max == -1.0 &&
        a.cmd == b.cmd && a.g_pelvis_unit == b.g_pelvis_unit && a.z == b.z, "컵 네발 판 x 행 = z_mask 0 · 상한 없음 · cmd 는 컵 판 그대로");
  }
  {  // cupq_press_hold_x
    g1::Mode5Driver h(0.02, &m5::PRESETS_CUPQ);
    h.press_hold(qx);
    bool ok = true;
    for (int t = 0; t < 150; ++t) {
      const g1::Mode5Driver::Cmd c = h.tick(0.42, {0.9f, 0.f, -0.43f});
      ok = ok && c[m5::SLOT_Z_MASK] == 0.0f && c[m5::SLOT_T_GOAL] == 3.0f;
    }
    chk(ok, "컵 네발 판 press_hold(x): 150 tick 내내 z_mask 0 · t_goal 3.0");
  }
  // 6) 컵 네발 판 · 대기 1.25(2026-12-08, Mode5PresetsCupQ125.h): 컵 네발 판과 같고 x 행 유지 t_goal 상한만 1.25
  //    (논문 측정 measure_pq_efz 의 대기 t_goal ≤ 1.25 와 같은 조건 — PLUMB 71,498 이 t_goal 3.0 으로 2 s 넘게 기다리면 스스로 일어선다)
  {  // cupq125_rows_equal_cupq_except_x_hold_t
    bool same = true;
    for (int i = 0; i < m5::N_PRESETS; ++i) {
      const m5::Preset &a = m5::PRESETS_CUPQ125[i], &b = m5::PRESETS_CUPQ[i];
      same = same && std::strcmp(a.name, b.name) == 0 && a.key == b.key && a.z == b.z && a.transit_z_mask == b.transit_z_mask &&
             a.hold_z_mask == b.hold_z_mask && a.hold_z_mask_s == b.hold_z_mask_s &&
             (i == qx || a.hold_t_goal_max == b.hold_t_goal_max) &&
             a.g_pelvis_unit == b.g_pelvis_unit && a.cmd == b.cmd && a.n == b.n;
    }
    chk(same && m5::PRESETS_CUPQ125[qx].hold_t_goal_max == 1.25, "컵 네발 판 · 대기 1.25: x 유지 상한 1.25 밖은 컵 네발 판과 같다");
  }
  {  // cupq125_press_hold_x
    g1::Mode5Driver h(0.02, &m5::PRESETS_CUPQ125);
    h.press_hold(qx);
    bool ok = true;
    for (int t = 0; t < 350; ++t) {   // 7 s = 2B 대본의 K → G
      const g1::Mode5Driver::Cmd c = h.tick(0.42, {0.9f, 0.f, -0.43f});
      ok = ok && h.holding() && c[m5::SLOT_Z_MASK] == 0.0f && c[m5::SLOT_T_GOAL] == 1.25f;
    }
    chk(ok, "컵 네발 판 · 대기 1.25 press_hold(x): 350 tick(7 s) 내내 유지 · z_mask 0 · t_goal 1.25");
    h.press(qz);
    const g1::Mode5Driver::Cmd c = h.tick(0.42, {0.9f, 0.f, -0.43f});
    chk(!h.holding() && c[m5::SLOT_T_GOAL] == 0.0f, "컵 네발 판 · 대기 1.25: 그 뒤 직립 버튼 = 보통 전이(t_goal 0 부터, 상한은 유지에만)");
  }
  return g_fail ? 1 : 0;
}
