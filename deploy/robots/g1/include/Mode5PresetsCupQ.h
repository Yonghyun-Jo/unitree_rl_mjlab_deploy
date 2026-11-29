#pragma once
// Mode5PresetsCupQ.h — 🔴 생성 파일. 손으로 고치지 않는다.  deploy/scripts/gen_mode5_presets_header.py --variant cupq --write
//   학습 사실: mjlab_g1_motion/mode5_presets.py @ 39168a975208 (컵 판 + 네발 기기 x 행 = 학습 네발 유지)
//   배포 사실: deploy/robots/g1/config/mode5_keys.yaml
// 슬롯 deploy.yaml 의 `mode5_presets: cupq` 가 이 표를 고른다(Mode5Driver(dt, &m5::PRESETS_CUPQ)) — 컵 네발 기립(2026-11-29).
// 컵 판(Mode5PresetsCup.h)과 다른 것 = x 행의 transit_z_mask · hold_z_mask 0 · hold_z_mask_s · hold_t_goal_max −1 뿐
// (cmd · 목표 · 키 · 이름 = 컵 판 그대로). 근거(학습 네발 유지 = «그 자세 그대로 · z_mask 0 · t_goal 3.0»):
//   시작 유지 행 qstart_v1.npz(sha256 f99bc51635af) 네발 유지 2248 행 · z_mask 0 100 % · t_goal 3.0 100 %
//   명령표 mode5_cmd_graphC_cupR_qstart quad_hold 8906 프레임 · z_mask 0 87 % · t_goal 중앙 3.00
// t_goal 3.0 고정은 Mode5Driver::press_hold 가 낸다(누르는 순간 유지 · t = T_GOAL_MAX).
#include "Mode5PresetsCup.h"

namespace m5 {

static_assert(CMD_DIM == 53 && SLOT_Z_MASK == 4 && SLOT_T_GOAL == 52,
              "컵 네발 판과 기본 판의 명령 칸이 다르다 — 같은 학습 계약에서 다시 생성할 것");
static_assert(T_GOAL_MAX == 3.0 && ARRIVE_G_DOT == 0.85 &&
              ARRIVE_Z_LOOSE == 0.1 && TOL == 0.05 && HOLD_S == 0.5,
              "컵 네발 판과 기본 판의 도착 · t_goal 상수가 다르다 — Mode5Driver 는 상수를 기본 판에서 읽는다");
static_assert(N_PRESETS == 9 && ENTER_PRESET == 0, "컵 네발 판과 기본 판의 자세 수 · 진입 자세가 다르다");

inline constexpr std::array<Preset, N_PRESETS> PRESETS_CUPQ = {{
  {"직립", 'z', 0.76, 1.0f, 1.0f, 1.5, -1.0, {{-0.0179970842f, 0.0f, -0.999837995f}}, {{0.0f, 0.0f, 0.0f, 0.75999999f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.296965271f, 0.0f, -0.954888344f, -0.0179970842f, 0.0f, -0.999837995f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 145},
  {"베어 크롤(배아래)", '\0', 0.42, 1.0f, 0.0f, -1.0, -1.0, {{0.62591368f, 0.0f, -0.779892385f}}, {{0.0f, 0.0f, 0.0f, 0.419999987f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.98234731f, 0.0f, -0.187066153f, 0.62591368f, 0.0f, -0.779892385f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 9},
  {"크랩(배위)", 'h', 0.2, 0.0f, 0.0f, -1.0, -1.0, {{-0.819372892f, 0.0f, -0.573260903f}}, {{0.0f, 0.0f, 0.0f, 0.200000003f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, -0.50505203f, 0.0f, -0.863088906f, -0.819372892f, 0.0f, -0.573260903f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 11},
  {"네발 기기", 'x', 0.42, 0.0f, 0.0f, -1.0, -1.0, {{0.90228653f, 0.0f, -0.431136906f}}, {{0.0f, 0.0f, 0.0f, 0.419999987f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.90228653f, 0.0f, -0.431136906f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 17},
  {"낮은 포복", 'c', 0.181, 0.0f, 1.0f, -1.0, -1.0, {{0.671245039f, 0.730266631f, -0.127046391f}}, {{0.0f, 0.0f, 0.0f, 0.180999994f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.821157277f, 0.570109189f, 0.0260049831f, 0.671245039f, 0.730266631f, -0.127046391f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 7},
  {"바닥 앉기", 'b', 0.1, 1.0f, 0.0f, -1.0, -1.0, {{-0.847266912f, 0.0f, -0.531167328f}}, {{0.0f, 0.0f, 0.0f, 0.100000001f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, -0.204952255f, 0.0f, -0.978771985f, -0.847266912f, 0.0f, -0.531167328f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 8},
  {"드러누움", 'n', 0.08, 1.0f, 0.0f, -1.0, 1.25, {{-0.995852172f, 0.0f, 0.0909864977f}}, {{0.0f, 0.0f, 0.0f, 0.0799999982f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, -0.97791934f, 0.0f, -0.208982766f, -0.995852172f, 0.0f, 0.0909864977f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 24},
  {"한쪽 낮춘 지지(L)", '\0', 0.2, 1.0f, 0.0f, -1.0, -1.0, {{-0.196973518f, 0.747899473f, -0.633914769f}}, {{0.0f, 0.0f, 0.0f, 0.200000003f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.529039383f, 0.41703108f, -0.739055097f, -0.196973518f, 0.747899473f, -0.633914769f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 5},
  {"한쪽 낮춘 지지(R)", '\0', 0.2, 1.0f, 0.0f, -1.0, -1.0, {{-0.196973518f, -0.747899473f, -0.633914769f}}, {{0.0f, 0.0f, 0.0f, 0.200000003f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.529039383f, -0.41703108f, -0.739055097f, -0.196973518f, -0.747899473f, -0.633914769f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}}, 5},
}};

namespace cupq_detail {
constexpr bool same_buttons() {
  for (int i = 0; i < N_PRESETS; ++i)
    if (PRESETS_CUPQ[i].key != PRESETS[i].key || !cup_detail::streq(PRESETS_CUPQ[i].name, PRESETS[i].name)) return false;
  return true;
}
constexpr bool same_targets() {
  for (int i = 0; i < N_PRESETS; ++i) {
    if (PRESETS_CUPQ[i].z != PRESETS[i].z) return false;
    for (int k = 0; k < 3; ++k)
      if (PRESETS_CUPQ[i].g_pelvis_unit[k] != PRESETS[i].g_pelvis_unit[k]) return false;
  }
  return true;
}
// x 를 뺀 모든 행 · x 행의 cmd 가 컵 판과 같다(바뀐 것은 x 의 유지 네 값뿐)
constexpr bool same_as_cup_except_x() {
  for (int i = 0; i < N_PRESETS; ++i) {
    const Preset &a = PRESETS_CUPQ[i], &b = PRESETS_CUP[i];
    for (int k = 0; k < CMD_DIM; ++k)
      if (a.cmd[k] != b.cmd[k]) return false;
    if (a.key == 'x') continue;
    if (a.transit_z_mask != b.transit_z_mask || a.hold_z_mask != b.hold_z_mask || a.hold_z_mask_s != b.hold_z_mask_s ||
        a.hold_t_goal_max != b.hold_t_goal_max || a.n != b.n)
      return false;
  }
  return true;
}
}  // namespace cupq_detail
static_assert(cupq_detail::same_buttons(), "컵 네발 판과 기본 판의 자세 이름 · 키 · 순서가 다르다");
static_assert(cupq_detail::same_targets(), "컵 네발 판과 기본 판의 목표 높이 · 골반 중력 방향이 다르다");
static_assert(cupq_detail::same_as_cup_except_x(), "컵 네발 판이 x 행의 유지 값 밖에서 컵 판과 다르다");

}  // namespace m5
