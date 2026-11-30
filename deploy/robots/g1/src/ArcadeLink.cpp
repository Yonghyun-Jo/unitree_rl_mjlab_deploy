// ArcadeLink — 머리 설명은 include/ArcadeLink.h. CMake 가 G1_ARCADE_DIR 이 있을 때만 이 파일을 넣는다(ArcadeHost.cpp 와 같다).
#if G1_HAVE_ARCADE
#include "ArcadeLink.h"
#include "ArcadeLogMailbox.h"
#include "SafetyLog.h"

#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include "arcade_host/bundle_loader.h"  // arcade::md5_file(묶음 manifest md5 — 기동 로그)

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <thread>

namespace g1 {

ArcadeLink::ArcadeLink() = default;

namespace {
// 이름표 파일(기동 때 한 번 — open · FSM 스레드, 정책 틱 경로 아님). 상태 칸(0x6708)은 role · skill · notice 를 core 표 번호로만 싣는다 —
// 중계가 이 표로 이름을 붙인다. G1_ARCADE_NAMES: 없음 = /dev/shm/g1_arcade_names.json · "0" = 안 씀 · 그 밖 = 그 경로(시험).
// tmp(<경로>.tmp.<pid>)에 쓰고 rename(읽는 쪽이 반쯤 쓴 파일을 보지 않는다). 실패는 기동을 거부하지 않는다 — 경고 한 줄(summary 에 붙는다).
constexpr const char* kNamesDefaultPath = "/dev/shm/g1_arcade_names.json";
std::string write_names_file(const ArcadeHost& host, const std::string& slot, const std::string& bundle_dir) {
  const char* env = std::getenv("G1_ARCADE_NAMES");
  const std::string path = (env && *env) ? env : kNamesDefaultPath;
  if (path == "0") return "이름표 (off — G1_ARCADE_NAMES=0)";
  std::string md5;
  if (!arcade::md5_file(bundle_dir + "/manifest.json", md5)) md5 = "?";
  nlohmann::json j;
  j["proto"] = 2;
  j["boot_id"] = std::to_string(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count());
  j["slot"] = slot;
  j["bundle"] = md5;
  j["roles"] = host.role_names();
  j["skills"] = host.skill_names();
  nlohmann::json cands = nlohmann::json::array();  // 후보 꾸러미 표 — 번호 = 고르기 낱말 · 상태 칸 picks 의 role 번호
  for (const auto& c : host.candidates()) cands.push_back({{"role", c.role}, {"ids", c.ids}});
  j["candidates"] = std::move(cands);
  nlohmann::json notices = nlohmann::json::object();
  for (int c = 0; c < arcade::kNoticeCount; ++c) notices[std::to_string(c)] = arcade::notice_text(c);
  j["notices"] = notices;
  const std::string tmp = path + ".tmp." + std::to_string(static_cast<long>(::getpid()));
  bool ok = false;
  {
    std::ofstream f(tmp, std::ios::out | std::ios::trunc);
    if (f) {
      f << j.dump() << '\n';
      f.flush();
      ok = f.good();
    }
  }
  if (ok && std::rename(tmp.c_str(), path.c_str()) == 0) return "이름표 " + path;
  std::remove(tmp.c_str());
  const std::string w = "경고: 이름표 파일 " + path + " 을 못 썼다(" + std::strerror(errno) + ") — 중계는 번호로 보낸다";
  spdlog::warn("[arcade] {}", w);
  return w;
}
}  // namespace

bool ArcadeLink::open(const OpenArgs& a, std::string& err, std::string& summary) {
  if (!arcade_gate::ids_identity(a.joint_ids_map)) {
    err = "슬롯 deploy.yaml 의 joint_ids_map 이 0..28 항등이 아니다 — 아케이드 경로는 정책 순서 = SDK 순서 = core 순서로만 쓴다";
    return false;
  }
  if (a.bundle_dir.empty()) {
    err = "G1_ARCADE_BUNDLE(아케이드 묶음 폴더 — g1_arcade tools/arcade bundle 이 만든 것)이 없다";
    return false;
  }
  // 시험 주입 훅(V2) — 기동 때 한 번만 읽는다(틱 경로는 미리 읽은 값의 분기뿐). 오타로 주입 없이 시험이 돌지 않게 틀린 형식은 거부.
  fault_ = arcade_wd::FaultInjector{};
  // 🔴 실기 NIC(lo 가 아님)에서는 설정돼 있기만 해도 거부 — 형식 판정보다 먼저(틀린 값이어도 «lo 에서만» 이 이유)
  if (const char* fe = std::getenv("G1_ARCADE_FAULT"); fe && a.network_iface != "lo") {
    err = std::string("G1_ARCADE_FAULT='") + fe + "' 가 설정돼 있는데 --network=" +
          (a.network_iface.empty() ? std::string("(모름)") : a.network_iface) +
          " — 시험 주입은 sim2sim(--network=lo)에서만. 실기에서는 G1_ARCADE_FAULT 를 지우고 다시 띄울 것";
    return false;
  }
  if (const char* fe = std::getenv("G1_ARCADE_FAULT"); !arcade_wd::parse_fault(fe, fault_.f)) {
    err = std::string("G1_ARCADE_FAULT='") + fe + "' 형식이 틀렸다 — stall:<tick>:<ms> | fail:<tick>:<n> (tick ≥ 0 · ms/n ≥ 1), 끄려면 지울 것";
    return false;
  }
  // 아케이드 상태 칸(0x6708) — 열기 · flock 이 실패하면 거부(HUD 없이 뜨지 않는다, 검토 M10). 묶음 · ORT 를 싣기 전에(빨리 거부).
  //   G1_ARCADE_STATUS_SHM=0(일부러 끔)만 상태 칸 없이 뜬다(기동 로그 «status (off — G1_ARCADE_STATUS_SHM=0)»).
  arcade_status::ArcadeStatusWriter& sw = arcade_status::ArcadeStatusWriter::shared();
  if (!sw.open_from_env_or_default() && !sw.off_by_env()) {
    err = std::string("아케이드 상태 칸(0x6708)을 못 연다: ") + sw.last_error() +
          " — HUD 없이 뜨지 않는다(다른 g1_ctrl 이 쥐고 있으면 그것부터 끌 것 · 경로 = G1_ARCADE_STATUS_SHM)";
    return false;
  }
  std::string why;
  if (!host_.open(a.bundle_dir, a.kp, a.kd, why)) {
    err = "ArcadeHost::open(" + a.bundle_dir + "): " + why;
    return false;
  }
  if (host_.base_slot().empty() || host_.base_slot() != a.slot_name) {
    err = "g1_ctrl 슬롯 '" + a.slot_name + "' ≠ 묶음의 처음 role 꾸러미 슬롯 '" + host_.base_slot() +
          "' — 안전층(pos_clamp 한계 · qd 임계 · 폴백 모드)이 그 슬롯의 것이어야 한다. G1_POLICY_SLOT=" + host_.base_slot() +
          " 로 띄울 것";
    return false;
  }
  intent_path_ = a.intent_path;
  bridge_role_ = -1;
  const std::vector<std::string>& roles = host_.role_names();
  for (size_t i = 0; i < roles.size(); ++i)
    if (roles[i] == "bridge") bridge_role_ = static_cast<int>(i);
  intent_.events.clear();
  intent_.events.reserve(8);  // 이벤트 비트 6 종(ArcadeIntent.h INTENT_EV_REAL) — 틱의 push_back 이 이 용량 안
  obs_ = arcade::ObservableState{};

  std::string role_list;
  for (const std::string& r : roles) role_list += (role_list.empty() ? "" : ",") + r;
  char buf[640];
  std::snprintf(buf, sizeof(buf),
                "bundle=%s sessions=%d warm_up ok · roles [%s] · gains match slot '%s' (꾸러미 %d 개 kp/kd) · joint_ids_map "
                "identity · intent %s · status %s",
                a.bundle_dir.c_str(), host_.session_count(), role_list.c_str(), a.slot_name.c_str(), host_.session_count(),
                intent_path_.c_str(), sw.on() ? sw.path() : "(off — G1_ARCADE_STATUS_SHM=0)");
  summary = std::string(buf) + " · " + bundle_manifest_info(a.bundle_dir);  // 묶음 출처(정보만 — 거부 조건 아님, 검토 M4)
  {  // 후보 꾸러미 표(화면에서 갈아끼우는 것 — 번호 순서가 고르기 낱말 · 상태 칸 picks 의 번호다)
    std::string cs;
    for (const auto& c : host_.candidates()) {
      cs += (cs.empty() ? "" : " | ") + c.role + ":";
      for (size_t i = 0; i < c.ids.size(); ++i) cs += (i ? "," : "") + c.ids[i];
    }
    summary += " · 후보 [" + (cs.empty() ? std::string("없음") : cs) + "]";
  }
  summary += " · " + write_names_file(host_, a.slot_name, a.bundle_dir);     // 이름표 파일(기동 때 한 번 · 실패해도 기동은 계속)
  return true;
}

std::string bundle_manifest_info(const std::string& bundle_dir) {
  const std::string mp = bundle_dir + "/manifest.json";
  std::string md5;
  if (!arcade::md5_file(mp, md5)) md5 = "?";
  std::string board = "?", commit = "?", dirty = "?";
  try {  // manifest = JSON(= YAML 흐름 꼴) — yaml-cpp 로 읽는다. 칸이 없거나 형이 다르면 «?»
    const YAML::Node m = YAML::LoadFile(mp);
    auto scalar = [&](const char* k) -> std::string {
      const YAML::Node n = m[k];
      return (n && n.IsScalar() && !n.Scalar().empty()) ? n.Scalar() : std::string("?");
    };
    if (m.IsMap()) {
      board = scalar("board");
      commit = scalar("g1_arcade_commit");
      dirty = scalar("dirty");
    }
  } catch (const std::exception&) {
  }
  return "manifest md5 " + md5 + " · board " + board + " · g1_arcade " + commit + " · dirty " + dirty;
}

bool ArcadeLink::enter(const ArcadeSense& m, const float* default_q) {
  health_.reset();          // 첫 틱이 끝나기 전엔 멈춤 판정 안 함(지난 체류의 마지막 틱 시각이 남지 않게 — 거부여도)
  fault_.enter();           // 주입 훅의 남은 실패 창을 새 체류로 넘기지 않는다
  dropped_event_bits_ = dropped_event_count_ = 0;   // 버린 이벤트 — 이 체류 누적 · 로그 창
  win_drop_bits_ = win_drop_count_ = 0;
  pick_count_ = pick_refused_ = 0;
  bool finite = true;
  for (int i = 0; i < 29; ++i) finite = finite && std::isfinite(m.q[i]);
  refused_.store(!finite, std::memory_order_relaxed);
  if (!finite) {  // 잠금은 그대로(ArcadeHost::enter 도 비유한 측정은 싣지 않는다) — 호출부가 Passive. 직전 q = 유한 칸은 측정, 아니면 default
    arcade_gate::refusal_fallback_q(m.q.data(), default_q, q_last_.data());
    return false;
  }
  arcade::ObservableState s;
  for (int i = 0; i < 4; ++i) s.quat_wxyz[i] = static_cast<double>(m.quat_wxyz[i]);
  for (int i = 0; i < 3; ++i) s.gyro[i] = static_cast<double>(m.gyro[i]);
  for (int i = 0; i < 29; ++i) {
    s.q[i] = static_cast<double>(m.q[i]);
    s.dq[i] = static_cast<double>(m.dq[i]);
  }
  host_.enter(s);           // Runtime::reset · 틱 번호 0 · q_des 잠금 = 측정 q
  reset_for_stay_start(poll_);  // 체류 시작: 첫 프레임은 기준선만 · 재무장 필요
  q_last_ = m.q;            // 1 kHz 의 직전 q = 측정 자세(잠금 읽기가 실패해도 0 rad 가 나가지 않는다)
  status_tick_ = 0;
  return true;
}

ArcadeLink::Tick ArcadeLink::tick(const ArcadeSense& s) noexcept {
  Tick t;
  const int k = host_.ticks();  // 이 틱 번호(체류 안 0 부터) — 주입 훅만 쓴다
  if (const int ms = fault_.stall_ms(k)) std::this_thread::sleep_for(std::chrono::milliseconds(ms));  // G1_ARCADE_FAULT=stall(꺼짐 = 0)
  const auto t0 = std::chrono::steady_clock::now();
  ArcadeIntentFrame f{};
  t.frame = read_intent_file(intent_path_.c_str(), f);
  t.in = poll_intent(t.frame ? &f : nullptr, poll_);
  intent_.move.fwd = t.in.fwd;
  intent_.move.side = t.in.side;
  intent_.move.turn = t.in.turn;
  intent_.move.run = t.in.run != 0;
  intent_.events.clear();  // 용량은 그대로 — 아래 push_back 은 할당하지 않는다
  static constexpr uint32_t kBits[] = {INTENT_EV_JUMP, INTENT_EV_CRAWL, INTENT_EV_GETUP, INTENT_EV_POSTURE_Z, INTENT_EV_POSTURE_N,
                                       INTENT_EV_CUP};
  if (t.in.dropped_events) {  // 실기에서 안 먹는 이벤트 — 센다만(로그 = 정책 루프가 우편함으로 → 로그 스레드) · 할당 0 · 시스템 콜 0
    dropped_event_bits_ |= t.in.dropped_events;
    ++dropped_event_count_;
    win_drop_bits_ |= t.in.dropped_events;
    ++win_drop_count_;
  }
  if (t.in.pick) {  // 후보 꾸러미 고르기 — 이번 틱의 core 가 돌기 전에(그 role 이 도는 중이면 core 가 거절한다)
    t.pick_rc = host_.pick(intent_pick_role(t.in.pick), intent_pick_index(t.in.pick));
    ++pick_count_;
    if (t.pick_rc != 0) ++pick_refused_;
  }
  for (uint32_t b : kBits)
    if ((t.in.events & b) && intent_.events.size() < intent_.events.capacity())
      intent_.events.push_back(static_cast<arcade::Event>(b));
  for (int i = 0; i < 4; ++i) obs_.quat_wxyz[i] = static_cast<double>(s.quat_wxyz[i]);
  for (int i = 0; i < 3; ++i) obs_.gyro[i] = static_cast<double>(s.gyro[i]);
  for (int i = 0; i < 29; ++i) {
    obs_.q[i] = static_cast<double>(s.q[i]);
    obs_.dq[i] = static_cast<double>(s.dq[i]);
  }
  const auto us = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0).count();
  t.poll_us = static_cast<int>(us);
  t.out = host_.tick(obs_, intent_);  // obs_.t 는 ArcadeHost 가 틱 번호 × step_dt 로 채운다
  t.out.ok = fault_.filter_ok(k, t.out.ok);  // G1_ARCADE_FAULT=fail(꺼짐 = 그대로)
  health_.on_tick(t.out.ok, arcade_wd::now_ns());  // q_des 잠금 단계를 지난 시각 · 연속 실패 수(FSM 감시가 읽는다)
  return t;
}

arcade_gate::CoreSafety ArcadeLink::core_safety() const noexcept {
  const arcade::TickInfo i = host_.info();
  arcade_gate::CoreSafety c;
  c.mode = i.mode;
  c.safety_class = i.safety_class;
  c.commanded_upright = i.commanded_upright;
  // core Runtime::step_safety 가 처분을 보류하는 skill: 모드 표 밖(점프 head mode7) · 브리지 추종기(role bridge, 폴백 없음)
  c.holds_qd = !mode_table::valid(i.mode) || (bridge_role_ >= 0 && i.role == bridge_role_);
  return c;
}

void ArcadeLink::write_status(const Tick& t, int fsm_state, float tilt_deg, bool qd_warn, bool qd_crit) noexcept {
  ++status_tick_;
  arcade_status::ArcadeStatusWriter::shared().write(arcade_status_frame(t, status_tick_, fsm_state, tilt_deg, qd_warn, qd_crit));
}

void ArcadeLink::run_q_des(std::array<float, 29>& out) {
  std::array<float, 29> q;
  if (host_.read_q_des(q)) q_last_ = q;  // 실패(첫 기록 전 · 읽기 4 번 엇갈림) = 직전 q 그대로
  out = q_last_;
}

// /proc/self/status 의 VmSize · VmRSS · VmLck [kB] · CapEff(16 진). 못 읽은 칸은 -1 / 0(기동 때 한 번 — 실시간 경로 밖).
struct ProcStatus {
  long long vmsize_kb = -1, vmrss_kb = -1, vmlck_kb = -1;
  std::uint64_t cap_eff = 0;
  bool have_cap = false;
};
static ProcStatus read_proc_status() {
  ProcStatus ps;
  if (std::FILE* f = std::fopen("/proc/self/status", "r")) {
    char line[256];
    while (std::fgets(line, sizeof(line), f)) {
      std::uint64_t v = 0;
      if (arcade_gate::proc_status_field(line, "VmSize:", 10, v)) ps.vmsize_kb = static_cast<long long>(v);
      else if (arcade_gate::proc_status_field(line, "VmRSS:", 10, v)) ps.vmrss_kb = static_cast<long long>(v);
      else if (arcade_gate::proc_status_field(line, "VmLck:", 10, v)) ps.vmlck_kb = static_cast<long long>(v);
      else if (arcade_gate::proc_status_field(line, "CapEff:", 16, v)) { ps.cap_eff = v; ps.have_cap = true; }
    }
    std::fclose(f);
  }
  return ps;
}

// 잠근 양을 로봇에서 실제로 보려고(잠근 뒤라 VmLck 가 실제 잠긴 양)
static std::string vm_tail() {
  const ProcStatus ps = read_proc_status();
  char b[120];
  std::snprintf(b, sizeof(b), " · VmSize %.1f MB · VmRSS %.1f MB · VmLck %.1f MB", ps.vmsize_kb / 1024.0, ps.vmrss_kb / 1024.0,
                ps.vmlck_kb / 1024.0);
  return b;
}

std::string arcade_try_mlock_current() {
  rlimit rl{};
  if (getrlimit(RLIMIT_MEMLOCK, &rl) != 0) return std::string("skip (getrlimit 실패: ") + std::strerror(errno) + ")";
  const ProcStatus ps = read_proc_status();
  const std::uint64_t vmsize = ps.vmsize_kb > 0 ? static_cast<std::uint64_t>(ps.vmsize_kb) * 1024u : 0u;
  const bool cap = ps.have_cap && arcade_gate::cap_ipc_lock_in(ps.cap_eff);
  const bool unlimited = rl.rlim_cur == RLIM_INFINITY;
  const std::uint64_t soft = unlimited ? 0 : static_cast<std::uint64_t>(rl.rlim_cur);
  const arcade_gate::MlockVerdict v = arcade_gate::mlock_verdict(unlimited, soft, vmsize, cap);
  char lim[48];
  if (unlimited) std::snprintf(lim, sizeof(lim), "unlimited");
  else std::snprintf(lim, sizeof(lim), "%.1f MB", soft / 1048576.0);
  // 판정 근거: 한도 · VmSize(×1.2) · CAP_IPC_LOCK(CapEff 비트 14) — 로봇에서 «왜 잠갔나/안 잠갔나» 를 로그 한 줄로
  char basis[256];
  std::snprintf(basis, sizeof(basis), "memlock soft %s · VmSize %.1f MB (x1.2 = %.1f MB) · CAP_IPC_LOCK %s · 판정 %s", lim,
                vmsize / 1048576.0, (vmsize + vmsize / 5) / 1048576.0,
                !ps.have_cap ? "? (CapEff 못 읽음)" : (cap ? "있음" : "없음"), v.why);
  if (!v.try_lock) return std::string("skip (") + basis + " — 잠그지 않는다)" + vm_tail();
  if (mlockall(MCL_CURRENT) != 0) {
    const int e = errno;
    char buf[96];
    std::snprintf(buf, sizeof(buf), "fail errno=%d %s (", e, std::strerror(e));
    return std::string(buf) + basis + ") — 잠그지 않고 계속" + vm_tail();
  }
  return std::string("ok (MCL_CURRENT · ") + basis + " · MCL_FUTURE 안 씀)" + vm_tail();
}

// ── 로그 스레드(ArcadeLogMailbox.h — 정책 스레드가 창마다 넣은 항목을 찍는다) ─────────────────────────────────────────────────
// 항목 하나 = 옛 정책 루프의 1 Hz 블록과 같은 줄([diag:policy] · 추론 실패 · SafetyLog 표본) + 건너뛴 틱 · 버린 이벤트 · 못 실은 창.
static void arcade_log_emit(const ArcadeLogItem& it, uint32_t posts_dropped_new) {
  const char* d = it.diag;
  if (std::strncmp(d, "[diag] ", 7) == 0) d += 7;
  if (it.overrun) spdlog::warn("[diag:policy] {}", d);
  else spdlog::info("[diag:policy] {}", d);
  if (it.skipped_ticks > 0)
    spdlog::warn("[arcade] 밀린 정책 틱 {} 개를 몰아 돌리지 않고 건너뛰었다(다음 틱 = 늦게 끝난 시각 + dt)", it.skipped_ticks);
  if (it.bad_ticks > 0)
    spdlog::warn("[arcade] 추론 실패 · 비유한 q_des {} 틱 (지난 창) — 그 틱은 q_des 를 바꾸지 않았다", it.bad_ticks);
  if (it.dropped_event_count > 0)
    spdlog::warn("[arcade] 실기에서 안 먹는 이벤트 0x{:x} 버림 ({} 회, 지난 창)", it.dropped_event_bits, it.dropped_event_count);
  {  // 후보 꾸러미 고르기 — 받은 수가 바뀐 창에 한 줄(어느 후보로 돌았는지의 기록). 로그 스레드만 쓰는 값
    static uint32_t last_picks_seen = 0;
    if (it.pick_count < last_picks_seen) last_picks_seen = 0;  // 새 체류
    if (it.pick_count != last_picks_seen) {
      spdlog::info("[arcade] 후보 꾸러미 고르기 — picks 0x{:x} (후보 role k 의 번호 = 4 비트씩 · 이 체류 받음 {} · 거절 {})", it.picks,
                   it.pick_count, it.pick_refused);
      last_picks_seen = it.pick_count;
    }
  }
  if (posts_dropped_new > 0)
    spdlog::warn("[arcade] 로그 창 {} 개를 못 실었다(로그 스레드가 1 s 넘게 못 돎) — 그 창들의 [diag] 줄은 없고, 틱 · 이벤트 계수는 "
                 "이 줄에 합쳤다",
                 posts_dropped_new);
  SafetyLog::shared().sample(it.clamp_ticks, it.clamp_max, it.clamp_joint, it.rate_ticks, it.rate_max, it.rate_joint, it.tilt_deg,
                             it.jname);
}

// 안전 사건 하나(정책 스레드 arcade_qd_guard_ 의 래치 에지) — 옛날 그 자리의 spdlog 줄과 같은 글 + «n ms 뒤에 찍음», SafetyLog 는
// 사건 시각(event_at). 콘솔 줄 모양은 kind 로(State_Mimic.cpp arcade_qd_guard_ 가 채우는 칸과 짝).
static void arcade_event_emit(const ArcadeSafetyEvent& e) {
  const double late_ms = static_cast<double>(arcade_wd::now_ns() - e.mono_ns) * 1e-6;
  const char* jn = e.jname ? e.jname : "?";
  switch (e.kind) {
    case ArcadeSafetyEvent::QdCrit:
      spdlog::error("[safety] qd_crit LATCHED  |qd|={:.2f} rad/s @ {} {} (crit {:.1f} 을 {}틱 연속 초과) -> Passive  [{:.0f} ms 뒤에 찍음]",
                    e.value, e.joint, jn, e.limit, e.over_ticks, late_ms);
      break;
    case ArcadeSafetyEvent::QdWarnPassive:
      spdlog::error("[safety] qd_warn LATCHED  |qd|={:.2f} rad/s @ {} {} (warn {:.1f} 을 {}틱 연속 초과)  core mode{} 등급 {} "
                    "z_fk={:.2f} 기울기={:.0f}° -> Passive. 복귀=p→f→m  [{:.0f} ms 뒤에 찍음]",
                    e.value, e.joint, jn, e.limit, e.over_ticks, e.mode, e.safety_class, e.z_fk, e.tilt_deg, late_ms);
      break;
    case ArcadeSafetyEvent::QdWarnHold:
      spdlog::warn("[safety] qd_warn LATCHED  |qd|={:.2f} rad/s @ {} {} (warn {:.1f} 을 {}틱 연속 초과)  core mode{}{} -> 처분 보류"
                   "(아케이드 — 모드 강제 없음). core 가 걷기로 돌아오면 풀린다  [{:.0f} ms 뒤에 찍음]",
                   e.value, e.joint, jn, e.limit, e.over_ticks, e.mode, e.holds_qd ? " (점프·브리지)" : "", late_ms);
      break;
    case ArcadeSafetyEvent::QdWarnLowpose:
      spdlog::error("[safety] qd_warn 래치 중 (core mode{} z_fk={:.2f} 기울기={:.0f}°) -> Passive. 복귀=p→f→m  [{:.0f} ms 뒤에 찍음]",
                    e.mode, e.z_fk, e.tilt_deg, late_ms);
      break;
    default:
      spdlog::error("[safety] {} (kind {}) |qd|={:.2f} @ {} {} limit {:.1f} {}  [{:.0f} ms 뒤에 찍음]", e.name, e.kind, e.value, e.joint,
                    jn, e.limit, e.verdict, late_ms);
  }
  SafetyLog::shared().event_at(e.wall, e.name, e.joint, e.jname ? e.jname : "", e.value, e.limit, e.verdict);
}

void ArcadeLogMailbox::run_logger(std::atomic<bool>& running) {
  // FSM 스레드(SCHED_FIFO)에서 띄웠으면 그 우선순위를 물려받는다 — 보통(SCHED_OTHER) 으로 내린다(내리기는 권한이 필요 없다).
  sched_param sp{};
  sp.sched_priority = 0;
  if (const int rc = pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp); rc != 0)
    spdlog::warn("[arcade] 로그 스레드를 SCHED_OTHER 로 못 내렸다: {} — 띄운 스레드의 우선순위로 돈다", std::strerror(rc));
  uint32_t seen_dropped = posts_dropped(), seen_ev_dropped = events_dropped();
  ArcadeLogItem it;
  ArcadeSafetyEvent ev;
  for (;;) {
    {
      std::unique_lock<std::mutex> lk(m_);
      cv_.wait_for(lk, std::chrono::milliseconds(kLoggerPeriodMs), [&] { return !running.load(std::memory_order_acquire); });
    }
    // running 을 내리는 쪽(exit)은 정책 스레드를 먼저 join 한다 — 내려간 것을 봤다면 그 마지막 post 도 보인다(아래 take 가 마지막 창).
    const bool stop = !running.load(std::memory_order_acquire);
    while (take_event(ev)) arcade_event_emit(ev);   // 사건 먼저(대개 아래 창 안에서 났다) — 들어온 순서
    if (const uint32_t ed = events_dropped(); ed != seen_ev_dropped) {
      spdlog::error("[arcade] 안전 사건 {} 건을 못 실었다(고리 {} 칸이 참 — 로그 스레드가 못 돎). 콘솔 · SafetyLog 에 빠졌다",
                    ed - seen_ev_dropped, kEventCap);
      seen_ev_dropped = ed;
    }
    if (take(it)) {
      const uint32_t pd = posts_dropped();
      arcade_log_emit(it, pd - seen_dropped);
      seen_dropped = pd;
    }
    if (stop) return;
  }
}

// 정책 스레드 스택 선터치(최종 검토 I7) — 머리 설명은 ArcadeLink.h. 따로 된 함수(noinline)라 돌아온 뒤 그 자리를 뒤 호출
// (ArcadeLink::tick → ArcadeHost::tick → ORT Run)이 다시 쓴다(부르는 쪽 지역 변수로 두면 그 프레임 «아래» 가 쓰여 소용없다).
__attribute__((noinline)) void arcade_pretouch_stack() noexcept {
  volatile unsigned char touch[kArcadePretouchStackBytes];
  for (std::size_t i = sizeof(touch); i > 0; i -= 4096) touch[i - 1] = 0;  // 위(지금 스택 꼭대기 쪽)에서 아래로, 쪽마다 한 번
  touch[0] = 0;
}

}  // namespace g1
#endif  // G1_HAVE_ARCADE
