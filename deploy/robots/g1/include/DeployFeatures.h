#pragma once
// DeployFeatures.h — 슬롯이 «요구하는 C++ 기능» 과 이 바이너리가 «아는 기능» 을 맞춘다.
//
// # 왜 필요한가 — deploy.yaml 의 모르는 키는 «조용히 무시된다»
// 2026-08-26, mode1 을 COLMOv2 표로 옮기면서 deploy.yaml 에 table/cadence/turn_asym 을 넣었다.
// 그 키들을 파싱하는 코드가 없는 바이너리로 그 슬롯을 돌리면 — **에러가 안 난다.** yaml 파서는
// 모르는 키를 그냥 지나치고, 컨트롤러는 옛 거동(V1 표·cadence 1.0)으로 조용히 돈다.
// 로그도 정상으로 보인다. 「재빌드가 필요한가?」를 사람 기억에 맡기고 있었던 것이다.
//
// # 어떻게 막나 — obs 계약과 정확히 같은 사고방식
//   학습이 굽는 계약  ↔  ONNX metadata      (obs 항 목록·순서·차원)
//   슬롯이 선언하는 계약 ↔ deploy.yaml `requires:`  (필요한 C++ 기능)
// 둘 다 «선언» 을 기동 시점에 대조하고, 어긋나면 죽인다. 사람이 판단하지 않는다.
//
// # 기능을 언제 추가하나
// **거동을 바꾸는 새 deploy.yaml 키/블록을 넣을 때.** 없으면 조용히 무시될 것 = 기능 이름을
// 만들 것. 이름은 한 번 정하면 안 바꾼다(옛 슬롯의 requires 가 그 이름을 적고 있다).
#include <algorithm>
#include <sstream>
#include <string>
#include <vector>

namespace g1_features {

// 이 바이너리가 «실제로 구현하고 있는» 기능. 코드를 넣을 때 여기에 같이 넣는다.
inline const std::vector<std::string>& known()
{
    static const std::vector<std::string> k = {
        // 기동 시 ONNX 메타데이터의 obs 계약을 deploy.yaml 과 대조한다 (7e39148 · f8dcef8)
        "obs_contract",
        // gait: 모드별 table(V1/V2) · cadence · turn_asym 을 읽어 발-z 생성기에 적용 (c3e103f)
        "gait_mode_table",
        // mode>=3 의 ref_foot_height 를 «레퍼런스 발 world-z» 에서 얻는다 (aedcc77)
        "ref_foot_height_ref",
        // 슬롯을 G1_POLICY_SLOT 으로 갈아끼울 수 있다 (하루 여러 정책 시험)
        "policy_slot_env",
        // 정지 정착: 명령이 0 이 되면 위상을 settle_phase 까지 더 돌려 «한 걸음 더» 구른다.
        // gait: settle_eff · settle_phase (스칼라) + 모드별 settle_steps — 0f9b31e
        "gait_settle",
        // 2026-08-28: gait: mode{N}.min_swing — 저속 스윙 최소 클리어런스.
        //   모르는 바이너리는 이 키를 «조용히 무시» 하고 발을 낮게 든다 -> 거부해야 한다.
        "gait_min_swing",
        // 2026-09-09: safety.vel_max / qd_warn / qd_crit 를 29개 리스트(관절별)로 읽는다.
        //   모르는 바이너리는 리스트를 float 로 못 읽고 그 층을 «조용히 끈다» -> 거부해야 한다.
        "safety_per_joint",
        // 2026-09-21: 모드를 ModeTable(성질)로 다룬다 — deploy.yaml 의 modes: 로 «이 슬롯이 아는 모드»
        //   를 선언할 수 있고, 모르는 모드 요청은 거부된다. 옛 바이너리는 modes: 를 «조용히 무시» 하고
        //   1~4 를 전부 받아 준다 -> 저자세/기기 모드를 아는 슬롯은 이 기능을 요구해야 한다.
        "mode_table",
        // 관측 계약 v2 항: mode_mask(8) · mode5_command(53) · motion_preview_on/k1/preview(1/35/700). 2026-09-22.
        "obs_contract_v2",
        // mode5 자세 버튼(Mode5Driver) + 골반 높이 추정(z_fk) + 이탈 조건에 실측 자세. 2026-09-22.
        "mode5_driver",
        // 2026-11-28: 슬롯 deploy.yaml 의 mode5_presets: cup — mode5 버튼 표를 컵 판(Mode5PresetsCup.h: 컵 팔 R_hand · R_elbow
        //   모든 자세 «닿지 마라» · 드러누움 유지 t_goal 1.25 s 상한)으로. 옛 바이너리는 이 키를 «조용히 무시» 하고 기본 표를
        //   준다(컵 head 가 누워 기다리다 2.4 s 쯤 옆으로 돌아눕는다, 11-22 sim2sim) -> 컵 판 슬롯은 이 기능을 요구한다.
        "mode5_presets_cup",
        // 2026-11-29: mode5_presets: cupq — 컵 네발 판(Mode5PresetsCupQ.h: 컵 판 + 네발 기기 x 행 = 학습 네발 유지 z_mask 0 ·
        //   유지 상한 없음). 컵 네발 기립 head(네발 출발 학습)의 슬롯이 요구한다. 옛 바이너리는 기본 표로 조용히 돈다.
        "mode5_presets_cupq",
        // 2026-12-08: mode5_presets: cupq125 — 컵 네발 판 + x 유지 t_goal 상한 1.25(Mode5PresetsCupQ125.h, 논문 측정 대기 조건).
        //   PLUMB 71,498 이 t_goal 3.0 으로 2 s 넘게 기다리면 G 없이 일어선다. 옛 바이너리는 기본 표로 조용히 돈다.
        "mode5_presets_cupq125",
        // 넘어짐·qd_warn 을 표의 안전 등급으로 가른다(SafetyPolicy.h). 2026-09-22. GroundCapable 모드의
        //   넘어짐 판정 관문: 클립 재생 = 클립 현재 프레임 골반 기울기 < 57.3° (이력 안 봄) · mode5 = «명령 직립 ∧
        //   최근 1 s 에 섰음(z_fk ≥ 0.65 ∧ 기울기 < 57.3°)» · 명령에 자세가 없는 모드 = 판정 안 함.
        //   qd_warn 은 낮거나 기운 자세(z_fk < 0.65 ∨ 기울기 ≥ 30°)면 Passive. UprightOnly 는 종전 그대로.
        "ground_safety",
        // 2026-10-28: 관측 항 ref_limb_height(4, 학습 `limb_z`) — v6final 이후 base 의 계약. mode6 이 아니면 0.
        //   모르는 바이너리는 obs 계약 대조에서 «모르는 항» 으로 죽지만, 거동 기능이라 이름으로도 막는다.
        "limb_z_obs",
        // 2026-10-28: 슬롯 deploy.yaml 의 clips: (클립 재생 모드가 고를 클립 목록, 고정 칸 «demo6» 뒤). 옛 바이너리는
        //   이 키를 «조용히 무시» 하고 config.yaml 의 클립 셋만 보여 준다 -> 목록을 쓰는 슬롯은 이 기능을 요구해야 한다.
        "clip_list",
        // 2026-10-28: 기는 모드(mode6) — ref_limb_height 를 사지 LUT(LimbLut.h, 학습 limb_lut 1:1)로 채우고, 명령 봉투를
        //   그 모드의 학습 범위(vx −0.3~0.5 · vy ±0.3 · wz ±1.0)로 자르고, 네발 자세에서만 들어가게 한다(ModeRuntime).
        //   옛 바이너리는 사지 칸을 0 으로 두고 mode1 봉투(2.5 m/s)를 준다 -> modes: 에 6 을 둔 슬롯은 이 기능을 요구한다.
        "mode6_crawl",
        // 2026-11-03: 표의 첫 행(mode1)이 없는 «한 skill 슬롯» — 안전 폴백(체류 시작 · qd_warn)이 그 슬롯의 첫 모드(직립
        //   버튼이 있는 mode5)가 된다(ModeRuntime.h slot_fallback_mode). 옛 바이너리는 «modes: 에 폴백 모드가 없다» 로
        //   기동을 거부하지만, 거부 이유가 «재빌드» 로 읽히도록 이름으로도 막는다.
        "slot_fallback",
        // 2026-11-15: SuperMimic 상태(State_SuperMimic) — 슬롯 deploy.yaml 의 smimic: 블록(클립 구간 목록 · 이음 설정)과
        //   관측 항 smimic_command(580) · smimic_anchor_ori(60) = 미래 참조 10 프레임(5 프레임 간격). 이 상태가 없는
        //   바이너리는 config.yaml 의 FSM type 에서 먼저 죽지만, 슬롯 쪽에서도 이름으로 막는다.
        "smimic_ref_stream",
        // 2026-11-21: 컵 걷기 명령 줄 — 슬롯 deploy.yaml 의 cmd_line: 블록(다듬기 한계 filter_lin · filter_wz + 미리보기 지연
        //   preview_steps, CmdLine.h)과 관측 항 cmd_preview(3, 다듬은 명령의 지금 값 = ONNX 입력 맨 끝). 이 블록이 있으면
        //   slew 1.5 대신 이 줄이 명령을 다듬고, 컨트롤러는 preview_steps 틱 늦은 명령을 실행한다. 옛 바이너리는 블록을
        //   «조용히 무시» 하고 관측 계약 대조에서야 죽는다 -> 이름으로도 막는다.
        "cmd_line",
    };
    return k;
}

inline bool has(const std::string& f)
{
    const auto& k = known();
    return std::find(k.begin(), k.end(), f) != k.end();
}

// 요구 목록 중 «이 바이너리가 모르는 것» 을 돌려준다. 비어 있으면 통과.
inline std::vector<std::string> missing(const std::vector<std::string>& required)
{
    std::vector<std::string> out;
    for (const auto& f : required)
        if (!f.empty() && !has(f)) out.push_back(f);
    return out;
}

// 사람이 «무엇을 해야 하는지» 를 바로 알 수 있는 문구. 재빌드 명령까지 준다.
inline std::string explain(const std::vector<std::string>& miss, const std::string& slot)
{
    std::ostringstream m;
    m << "이 슬롯이 요구하는 기능을 이 바이너리가 모른다 — 기동을 거부한다.";
    if (!slot.empty()) m << "\n  슬롯: " << slot;
    for (const auto& f : miss) m << "\n  - 모르는 기능: '" << f << "'";
    m << "\n  이 바이너리가 아는 기능:";
    for (const auto& f : known()) m << " " << f;
    m << "\n  → 이 슬롯은 «지금 도는 바이너리보다 새 코드» 를 전제로 만들어졌다. 재빌드할 것:"
         "\n       cd deploy/robots/g1/build && cmake .. && make -j4"
         "\n     (로봇이면 먼저 com1 에서 push -> 로봇에서 robot.sh deploy)"
         "\n  ⚠ 이 검사가 없으면 모르는 키는 «조용히 무시» 되어 옛 거동으로 돈다 — 에러도 안 난다.";
    return m.str();
}

}  // namespace g1_features
