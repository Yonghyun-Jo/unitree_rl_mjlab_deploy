#pragma once
// ModeRuntime.h — «지금 어느 모드인가» 의 유일한 자리. 순수 C++ (DDS·ONNX·Eigen 무의존 = 단위 테스트 가능).
//   · 조작자 요청(request)은 표의 이탈 조건(지금 모드의 exit)·진입 조건(목적지의 exit — upright 면 직립에서만)과
//     슬롯이 아는 모드로 걸러진다. 안전 폴백(force)은 거르지 않는다.
//   · 코드 어디서도 모드를 번호로 비교하지 않는다 — row() 의 성질을 묻는다 (rules/ADDING_A_MODE.md).
#include "ModeTable.h"
#include <algorithm>
#include <vector>

namespace g1 {

// 이탈 판정에 쓰는 로봇 상태. 기본값 = «서 있다» — B1 에는 높이 추정이 없어 기본값이 그대로 쓰인다(B2 가 실측을 채운다).
struct ExitContext {
  float z_fk = 1e9f;              // 골반 높이 추정 [m]
  float tilt_deg = 0.f;           // 기울기 [deg]
  bool  m5_standing_hold = true;  // mode5: 직립 프리셋의 hold 단계인가
};
struct ModeResult { bool accepted; const char* reason; };

inline constexpr float EXIT_MIN_Z = 0.65f;          // spec §4.6
inline constexpr float EXIT_MAX_TILT_DEG = 30.f;
// 🔴 기는 모드(crawl_cmd_live)의 진입 자세 — «네발» 에서만 (2026-10-28). 그 head 는 mode5 «네발 기기» 도착 상태
//    (시작 은행 m5graphC90k_v2: 골반 0.32~0.50 m · 기울기 33~85°, 중앙 0.35 m · 67°)와 기기 클립 프레임에서만
//    시작해 봤다. 서서(0.76 m)·앉아서·누워서(0.07 m) 들어가면 학습 밖 시작이다 → 거부하고 mode5 «x» 를 먼저 하라고 답한다.
inline constexpr float CRAWL_ENTER_MIN_Z = 0.25f, CRAWL_ENTER_MAX_Z = 0.55f;
inline constexpr float CRAWL_ENTER_MIN_TILT_DEG = 30.f, CRAWL_ENTER_MAX_TILT_DEG = 85.f;

// ── 이탈·진입 조건의 «판정만» (순수 함수) ────────────────────────────────────────────────
// 표의 행 두 개와 실측 자세만 본다. ModeRuntime::request 가 이것을 부른다.
// 🔴 순수 함수로 빼 둔 이유: 표의 exit 열은 «데이터» 라 운용 중에 꺼 둘 수 있는데(2026-09-23 현재 전부
//    always = 언제나 전환), 그러면 조건 코드가 실제 표로는 한 번도 안 돌아 회귀를 못 잡는다. 여기 있으면
//    단위 테스트가 «가짜 행» 으로 네 조건을 전부 돌려 본다 — 다시 조일 때 그 거동이 살아 있음을 보증한다.
inline bool upright_of(const ExitContext& ctx) {
  return ctx.z_fk >= EXIT_MIN_Z && ctx.tilt_deg < EXIT_MAX_TILT_DEG;
}

// 지금 모드(from)에서 나가도 되나. 기본은 «거부» — 각 case 가 허용을 켠다. switch 에 default 를 두지
// 않는 것은 새 Exit 값이 생겼을 때 빠진 case 를 잡으려는 것(단위 테스트가 -Werror=switch 로 빌드한다).
inline bool exit_allowed(const mode_table::Row& from, const mode_table::Row& to,
                         const ExitContext& ctx, const char** why) {
  using mode_table::Exit;
  const bool upright = upright_of(ctx);
  switch (from.exit) {
    case Exit::Always:
      return true;
    case Exit::Upright:
      *why = "먼저 직립 (높이·기울기 조건)";
      return upright;
    case Exit::StandingHold:
      // 직립 유지 없이 나갈 수 있는 곳은 «땅을 거쳐 들어가는» 모드(to.exit==ViaGround)뿐이다 — 그 모드
      // 자체가 네발 진입을 전제하기 때문. 나머지는 직립 버튼 유지(m5_standing_hold) ∧ upright 를 요구 (Ruling 33).
      *why = "먼저 직립 버튼 (직립 유지 상태에서만 나간다)";
      return to.exit == Exit::ViaGround || (ctx.m5_standing_hold && upright);
    case Exit::ViaGround:
      // 🔴 땅을 거쳐 들어간 모드는 «땅 모드로» 나간다. 그 땅 모드의 exit 가 always 로 풀리면(2026-09-23)
      //    여기 조건도 같이 풀어야 한다 — 안 그러면 나갈 곳이 없는 방이 된다. 그래서 «바닥 가능 모드» 로 본다.
      *why = "바닥 모드를 거쳐서만 나간다";
      return to.safety == mode_table::Safety::GroundCapable;
  }
  return false;                                   // 도달 불가(위 switch 가 전부 반환) — fail-closed
}

inline bool crawl_pose_of(const ExitContext& ctx) {
  return ctx.z_fk >= CRAWL_ENTER_MIN_Z && ctx.z_fk <= CRAWL_ENTER_MAX_Z &&
         ctx.tilt_deg >= CRAWL_ENTER_MIN_TILT_DEG && ctx.tilt_deg <= CRAWL_ENTER_MAX_TILT_DEG;
}

// 목적지(to)로 들어가도 되나. exit == Upright 인 모드는 «직립에서만 나가는» 모드라 들어갈 때도 직립이어야
// 한다: 바닥에서 들어가면 스스로 일어서는 명령이 없고 이탈도 거부돼 출구가 p 뿐이다 (Ruling 34, I-1).
// 기는 모드(crawl_cmd_live)는 표의 exit 열과 별개로 «네발 자세» 를 요구한다(위 CRAWL_ENTER_*).
inline bool enter_allowed(const mode_table::Row& to, const ExitContext& ctx) {
  using mode_table::Exit;
  if (to.crawl_cmd_live && !crawl_pose_of(ctx)) return false;
  switch (to.exit) {
    case Exit::Upright:
      return upright_of(ctx);
    case Exit::Always:
    case Exit::StandingHold:
    case Exit::ViaGround:
      return true;
  }
  return false;                                   // 도달 불가 — fail-closed
}

// ── 슬롯의 안전 폴백 모드 (2026-11-03 · 11-14) ──────────────────────────────────────────────
// 안전 폴백(체류 시작 begin_stay · qd_warn 강제)이 돌아갈 모드. 표의 첫 행(명령만으로 서서 걷는 모드)을 아는
// 슬롯은 종전 그대로 그 행이다. 첫 행이 없는 «한 skill 슬롯»(예: skill5 독립 policy — 그 ONNX 의 첫 행 칸은
// 학습 안 한 base 다)은 슬롯 목록의 첫 모드를 쓰되, 그 모드가 스스로 서는 명령을 가질 때만이다:
//   ① 자세 버튼(직립, mode5_cmd_live) — skill5 독립 슬롯
//   ② 명령만으로 서서 걷기(참조 없음 ∧ 직립 판정 ∧ 속도 명령 = 첫 행과 같은 성질) — 쭈그려 걷기(9) 독립 슬롯
// 0 = 쓸 폴백이 없다 → 기동 거부 (rules/ADDING_A_MODE.md 함정 (a)).
inline bool walks_on_command_alone(const mode_table::Row& r) {
  return r.ref_source == mode_table::RefSource::None && r.safety == mode_table::Safety::UprightOnly &&
         r.base_vel_live;
}
inline int slot_fallback_mode(const std::vector<int>& slot_modes) {
  const int first_row = mode_table::ROWS[0].id;
  if (std::find(slot_modes.begin(), slot_modes.end(), first_row) != slot_modes.end()) return first_row;
  if (!slot_modes.empty() && mode_table::valid(slot_modes.front())) {
    const mode_table::Row& r = mode_table::row(slot_modes.front());
    if (r.mode5_cmd_live || walks_on_command_alone(r)) return slot_modes.front();
  }
  return 0;
}
// qd_warn 래치를 풀어도 되나. 폴백이 자세 버튼 모드가 아니면 종전 그대로 «조작자가 폴백 모드를 요청»(키 '1').
// 자세 버튼 모드가 폴백이면 그 슬롯의 요청 모드는 늘 폴백이라 종전 규칙은 래치를 같은 틱에 풀어 버린다(낮은 자세
// Passive 까지 지운다) → «직립 자세에 도착해 유지 중» 일 때만 푼다. 래치 중엔 호출자가 직립 버튼을 다시 누른다.
inline bool qd_warn_may_release(const mode_table::Row& fallback, int requested, bool m5_standing_hold) {
  return fallback.mode5_cmd_live ? m5_standing_hold : requested == fallback.id;
}

class ModeRuntime {
 public:
  void set_supported(const std::vector<int>& modes) { supported_ = modes; }
  bool supports(int m) const { return std::find(supported_.begin(), supported_.end(), m) != supported_.end(); }

  int mode() const { return mode_; }
  int requested() const { return requested_; }
  const mode_table::Row& row() const { return mode_table::row(mode_); }

  ModeResult request(int m, const ExitContext& ctx = {}) {
    if (!mode_table::valid(m)) return {false, "없는 모드"};
    if (!supports(m))          return {false, "이 슬롯(ONNX)이 모르는 모드"};
    if (m != mode_) {
      const char* why = "알 수 없는 이탈 조건";
      if (!exit_allowed(row(), mode_table::row(m), ctx, &why)) return {false, why};
      if (!enter_allowed(mode_table::row(m), ctx))
        return {false, mode_table::row(m).crawl_cmd_live ? "네발 자세에서만 들어간다 (mode5 에서 «네발 기기» x 를 먼저)"
                                                         : "직립에서만 들어간다 (높이·기울기 조건)"};
      mode_ = m;
    }
    requested_ = m;
    return {true, ""};
  }

  // 안전 폴백 — 가드를 타지 않고, 조작자의 요청(requested)은 남긴다(수동 복귀 판정용).
  void force(int m) { if (mode_table::valid(m)) mode_ = m; }

  // 체류(FSM 진입, p→f→m 재진입 포함)를 지금 모드로 «시작» 해도 되나. 모드는 체류를 넘어 남는다.
  // 바닥 모드 중 스스로 일어서는 명령이 없는 것(GroundCapable ∧ !mode5_cmd_live = 클립 재생·기기)은 안 된다 —
  // 지난 체류가 넘어짐·Passive 로 끝났으면 로봇은 바닥에 있고, 그 모드는 이탈이 거부돼(직립에서만·ground 경유)
  // 출구가 p 뿐이다. mode5 는 된다(진입 자세 = 직립 버튼으로 시작, State_Mimic::enter). (Ruling 34, I-1)
  static bool may_start_stay_in(const mode_table::Row& r) {
    return !(r.safety == mode_table::Safety::GroundCapable && !r.mode5_cmd_live);
  }
  // 체류 시작(State_Mimic::enter, set_supported 뒤·행을 읽는 어떤 코드보다 앞). 지난 체류의 모드로 이 체류를
  // 시작하면 안 되면 fallback 으로 내린다(force — requested 는 enter 가 뒤에서 맞춘다).
  // 반환 = 내린 이유(로그용), 그대로 두면 nullptr.
  const char* begin_stay(int fallback) {
    const char* why = nullptr;
    if (!supports(mode_))                 why = "이 슬롯이 모른다";
    else if (!may_start_stay_in(row()))   why = "스스로 일어서는 명령이 없는 바닥 모드다(클립 재생류) — 체류는 폴백으로 시작한다";
    if (why) force(fallback);
    return why;
  }

  // 직전 consume 때의 모드와 지금이 다르면 true — 한 틱 안에서 바뀌었다가 되돌아온 것은 전환이 아니다.
  // (조작 채널이 모드를 요청한 같은 틱에 안전 폴백이 그것을 되돌리는 경우가 그렇다. 전이마다 래치를
  //  세우면 그 틱이 «전환» 으로 보여 crossfade·램프가 매 틱 재무장한다.)
  //
  // 🔴 계약: 이름은 질문처럼 생겼지만 «상태를 소비한다» — 한 번 true 를 내면 그 에지는 사라진다.
  //    ▸ 제어 틱마다 **호출자는 정확히 하나**다 = 정책 루프(State_Mimic.cpp policy_thread).
  //    ▸ 둘째 소비자를 두지 않는다. 두면 먼저 부른 쪽이 에지를 «훔쳐» 다른 쪽은 전환을 영영 못 본다
  //      (crossfade·다리 램프·되감기·재앵커가 조용히 빠진다 — 에러 없이 거동만 틀려진다).
  //    ▸ 전환을 알아야 하는 코드가 더 생기면 여기를 또 부르지 말고 **첫 호출자의 결과(bool)를 받아 쓴다.**
  //    ▸ 「지금 무슨 모드인가」만 알고 싶으면 mode()/row() 를 쓴다 — 이건 그 질문의 답이 아니다.
  bool consume_switch() { const bool s = mode_ != last_consumed_; last_consumed_ = mode_; return s; }

  int  clip_id() const { return clip_id_; }
  bool select_clip(int id, int n_clips) { if (id < 0 || id >= n_clips) return false; clip_id_ = id; return true; }
  // 클립이 «바뀐 에지». consume_switch() 와 같은 모양 — 정책 루프가 한 틱에 한 번 소비해서, 모드 전환과
  // 똑같은 전환 처리(crossfade · 다리 q_ref 램프 · 되감기 · init_quat 재앵커)를 태운다. 클립 모드가
  // 아닐 때(들어가기 전에 고르는 경우)도 여기서 소비돼 없어진다 — 나중에 뒤늦게 발동하지 않게.
  bool consume_clip_switch() { const bool s = clip_id_ != last_consumed_clip_; last_consumed_clip_ = clip_id_; return s; }

 private:
  int mode_ = 1, requested_ = 1, clip_id_ = 0;
  int last_consumed_ = 1;                         // consume_switch() 가 마지막으로 본 모드
  int last_consumed_clip_ = 0;                    // consume_clip_switch() 가 마지막으로 본 클립 칸
  std::vector<int> supported_ = {1, 2, 3, 4};      // 계약 v1 슬롯의 기본
};

}  // namespace g1
