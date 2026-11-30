#pragma once
// Mode5Driver.h — mode5 자세 버튼 → 53칸 명령. 학습 원장 mjlab_g1_motion/mode5_presets.GoalDriver 의
// C++ 판 (로직 불변, spec §4.4):
//   press(p)  → transit · t=0 · 도착 누적 0
//   tick(z,g) → transit 이면 도착 판정(|z−z*|<TOL ∨ (g·g* ≥ ARRIVE_G_DOT ∧ |z−z*| < ARRIVE_Z_LOOSE))을
//               누적해 HOLD_S 이상이면 hold 로(t=0). 명령 = 프리셋 + z_mask(프리셋의 transit_z_mask /
//               hold_z_mask — 🔴 2026-10-05: 유지가 0 고정이 아니라 프리셋별이 됐다. 그리고
//               hold_z_mask_s >= 0 이면 그 초가 지나면 0 으로 «놓고» t_goal 을 리셋한다)
//               + t_goal = min(t, T_GOAL_MAX), 단 유지에서 hold_t_goal_max >= 0 이면 그 값이 상한.
//               + t_goal = min(t, T_GOAL_MAX). 그 뒤 t += dt.
//   press_hold(p) → 곧장 유지 · t = T_GOAL_MAX · 도착 판정 없음 (2026-11-29). 학습 네발 유지 행(시작 유지 행 ·
//               명령표 quad_hold)은 «그 자세 그대로 · t_goal 3.0» 이라, 이미 그 자세에 있는 로봇에 그 명령을 그대로 준다.
//               파이썬 GoalDriver 에는 없다(골든 밖) — 시험 = tests/test_mode5_driver.cpp 절 4.
// 표 = 생성자에서 고른다(기본 m5::PRESETS). 컵 판 = m5::PRESETS_CUP(Mode5PresetsCup.h, 슬롯 deploy.yaml `mode5_presets: cup`
//   — 2026-11-28). 두 판은 상수 · 키 · 이름 · 순서가 같고(그 헤더의 static_assert) 자세마다 cmd · 유지 상한만 다르다.
// 🔴 수치 규약까지 같게 한다: 시간·도착 누적·높이 차는 double(파이썬 float), g 내적은 float(torch float32).
//    이 규약이 어긋나면 도착 틱이 하나 밀려 hold 전환 시각이 달라진다 — 골든이 그것을 잡는다.
#include "Mode5Presets.h"
#include "ModeTable.h"
#include <algorithm>
#include <array>
#include <cmath>

// 두 생성 헤더가 같은 53칸 계약을 말하는지 컴파일 때 묶는다. Mode5Presets.h(mode5_presets.py + mode_spec.py 에서)와
// ModeTable.h(mode_spec.py + modes.yaml 에서)는 생성기가 따로라 각자의 --check 만으로는 한쪽만 재생성된 채
// 둘 다 통과할 수 있다 — 그러면 드라이버가 채우는 z_mask·t_goal 칸이 관측 계약의 칸과 어긋난다(최종 검토 M-15).
static_assert(m5::CMD_DIM == mode_table::MODE5_CMD_DIM, "Mode5Presets.h CMD_DIM != ModeTable.h MODE5_CMD_DIM");
static_assert(m5::SLOT_Z_MASK == mode_table::M5_Z_MASK.lo && mode_table::M5_Z_MASK.hi == m5::SLOT_Z_MASK + 1,
              "Mode5Presets.h SLOT_Z_MASK != ModeTable.h M5_Z_MASK");
static_assert(m5::SLOT_T_GOAL == mode_table::M5_T_GOAL.lo && mode_table::M5_T_GOAL.hi == m5::SLOT_T_GOAL + 1,
              "Mode5Presets.h SLOT_T_GOAL != ModeTable.h M5_T_GOAL");
static_assert(m5::T_GOAL_MAX == static_cast<double>(mode_table::M5_T_GOAL_MAX),
              "Mode5Presets.h T_GOAL_MAX != ModeTable.h M5_T_GOAL_MAX");

namespace g1 {

class Mode5Driver {
 public:
  using Cmd = std::array<float, m5::CMD_DIM>;
  using Table = std::array<m5::Preset, m5::N_PRESETS>;

  explicit Mode5Driver(double dt = 0.02, const Table* table = &m5::PRESETS) : dt_(dt), table_(table) {}
  const Table& table() const { return *table_; }

  // 버튼 = 새 목표. 같은 자세를 다시 눌러도 새 목표(트랜짓 재시작) — 학습의 «목표가 바뀌면 t_goal 리셋».
  bool press(int preset) {
    if (preset < 0 || preset >= m5::N_PRESETS) return false;
    preset_ = preset; hold_ = false; t_ = 0.0; arrive_ = 0.0; released_ = false;
    return true;
  }
  // 곧장 유지(머리 주석 press_hold). 유지 명령 = 프리셋 hold_z_mask · t_goal = min(T_GOAL_MAX, 유지 상한).
  bool press_hold(int preset) {
    if (preset < 0 || preset >= m5::N_PRESETS) return false;
    preset_ = preset; hold_ = true; t_ = m5::T_GOAL_MAX; arrive_ = 0.0; released_ = false;
    return true;
  }
  void reset() { preset_ = -1; hold_ = false; t_ = 0.0; arrive_ = 0.0; released_ = false; }

  bool active() const { return preset_ >= 0; }
  int preset() const { return preset_; }
  bool holding() const { return active() && hold_; }
  // 이탈 조건(ModeRuntime 의 Exit::StandingHold)이 묻는 것: 진입 자세(직립)에 도착해 유지 중인가.
  bool standing_hold() const { return preset_ == m5::ENTER_PRESET && hold_; }

  bool arrived(double z_now, const std::array<float, 3>& g) const {
    const m5::Preset& p = (*table_)[preset_];
    const double dz = std::fabs(z_now - p.z);
    if (dz < m5::TOL) return true;
    const float dot = g[0] * p.g_pelvis_unit[0] + g[1] * p.g_pelvis_unit[1] + g[2] * p.g_pelvis_unit[2];
    return static_cast<double>(dot) >= m5::ARRIVE_G_DOT && dz < m5::ARRIVE_Z_LOOSE;
  }

  // 한 제어 스텝(50 Hz). z_now = 골반 높이 추정, g = 골반 좌표계 중력(projected_gravity_b).
  // press() 전이면 0 명령 — 호출자는 mode5 가 아니면 부르지 않는다.
  Cmd tick(double z_now, const std::array<float, 3>& g) {
    Cmd cmd{};
    if (!active()) return cmd;
    const m5::Preset& p = (*table_)[preset_];
    if (!hold_) {
      arrive_ = arrived(z_now, g) ? arrive_ + dt_ : 0.0;
      if (arrive_ >= m5::HOLD_S) { hold_ = true; t_ = 0.0; arrive_ = 0.0; }
    } else if (!released_ && p.hold_z_mask_s >= 0.0 && t_ >= p.hold_z_mask_s) {
      // 정착 뒤 높이 명령을 놓는다 (Mode5Presets.h 의 hold_z_mask_s 주석). 목표 벡터가 바뀌므로
      // t_goal 리셋 — 도착 전환과 같은 규칙. released_ 는 한 방향이라 깜빡이지 않는다.
      released_ = true; t_ = 0.0;
    }
    cmd = p.cmd;
    cmd[m5::SLOT_Z_MASK] = hold_ ? (released_ ? 0.0f : p.hold_z_mask) : p.transit_z_mask;
    // 유지에서 t_goal 상한을 프리셋이 낮출 수 있다 (Mode5Presets.h 의 hold_t_goal_max). 전이는 전구간.
    double t_max = m5::T_GOAL_MAX;
    if (hold_ && p.hold_t_goal_max >= 0.0) t_max = std::min(t_max, p.hold_t_goal_max);
    cmd[m5::SLOT_T_GOAL] = static_cast<float>(std::min(t_, t_max));
    t_ += dt_;
    return cmd;
  }

 private:
  double dt_;
  const Table* table_;
  int preset_ = -1;
  bool hold_ = false, released_ = false;
  double t_ = 0.0, arrive_ = 0.0;
};

}  // namespace g1
