#pragma once
// ArcadeIntent.h — 아케이드 «의도» 칸 /dev/shm/g1_arcade_intent (magic 0x6707, 36 B). g1 전용(🅐 구역).
//   브라우저는 «의도»(이동 축 + 눌린 이벤트)만 보내고, 로봇 위 중계가 이 칸에 50 Hz 로 쓴다(tools/arcade_intent_shm.py
//   write_intent). g1_ctrl 의 정책 스레드가 틱마다 읽어 core 에 넘긴다. 칸 배치는 tools/arcade_intent_shm.py FMT 와 같은
//   커밋으로만 바꾼다(tests/test_arcade_shm_layout.py 가 정규식으로 대조 — 칸은 int32_t · uint32_t · float 만).
//
// 헤더 온리 · 순수 C++17 · core 헤더를 include 하지 않는다(아케이드 없는 빌드에서도 시험이 돈다). Event 비트는 아래 상수로 두고
// tests/test_arcade_shm.cpp 가 core 의 arcade::Event 와 같은지 대조한다(G1_HAVE_ARCADE 일 때만).
//
// 끈적한 이벤트: 쓰는 쪽(write_intent)이 마지막 비 0 events 와 그 event_seq 를 다음 이벤트까지 계속 싣고 event_age_ms 만 갱신한다 —
//   읽는 쪽이 이벤트를 실은 프레임을 놓쳐도(50 Hz 읽기가 한 틱 늦으면) 소실되지 않는다. 중복 적용은 event_seq 가 막는다.
//
// poll_intent(frame, state) = 파일을 읽지 않는 순수 함수(무할당·무시스템콜). 파일 읽기는 read_intent_file 이 따로 한다
// (GuiPoll 의 fopen/fread 와 같은 방식). 둘 다 정책 스레드에서 50 Hz.
//
// 판정 규칙 (2A 안전 점검 A#2 · B HIGH-1 · B HIGH-2 · 2B V2-3 · V2-5):
//   · 끊김(stale): seq 가 INTENT_STALE_TICKS(15) 정책 틱 안 바뀌거나 파일이 없으면(frame == nullptr · magic 다름) 이동 0 · run 0 ·
//     이벤트 버림. stale 중에 바뀐 event_seq 도 «먹은 것으로 치고» 버린다(이동 0 과 같은 원칙 — 되살아난 뒤 늦게 발동하지 않게).
//   · 조용한 구간(quiet): stale 이 풀리는 틱(끊김 뒤 새 seq 가 처음 온 틱 — 15 틱 무변화 · 파일 없음 · magic 다름 뒤 모두)을 첫 틱으로
//     INTENT_RECOVERY_QUIET_TICKS(5) 정책 틱(0.1 s) 동안은 체류 시작 첫 프레임처럼 «기준선만»: seq · event_seq 를 기록하고 바뀐
//     event_seq 는 소비만 한다(적용 안 함). 이동 축은 아래 재무장 규칙 그대로. 여섯째 틱부터의 새 event_seq 는 평소대로. stale 이 아니었던
//     공백(14 틱 이하)에는 조용한 구간이 없다. 까닭(V2 경우 3 · Ruling V2-3 · V2-5): 멈췄다 풀린 중계 · 끊겼다 이어진 WiFi 는 그동안 쌓인
//     브라우저 프레임을 한꺼번에 쓰고, 그 이벤트 나이에는 묶여 있던 시간이 안 들어가 젊어 보인다(500 ms 나이 규칙으로 못 거른다). 밀린
//     쓰기가 poll 경계에 걸치면 풀리는 틱은 이벤트 전 프레임을, 그다음 틱이 이벤트 프레임을 읽으므로 한 틱만으로는 모자라다.
//     남는 것: stale 에 못 미친 멈춤(< 15 틱)의 밀린 이벤트, 밀린 쓰기가 0.1 s 넘게 이어져 여섯째 틱 뒤에 처음 보인 이벤트 — 늦게 적용될 수 있다.
//   · 이벤트: event_seq 가 바뀐 틱에 한 번만. 그 틱의 event_age_ms > INTENT_EVENT_MAX_AGE_MS(500) 이면 버린다(바뀐 event_seq 는 소비).
//     체류 시작 뒤 첫 프레임은 «기준선만» — seq·event_seq 를 기록하고 하트비트로 치지 않는다(stale 카운터를 되돌리지 않는다:
//     새 seq 가 와야 이동이 먹는다 · 첫 프레임의 event_seq 는 적용 안 함. GuiPoll.h gui_poll_begin_stay 와 같은 원칙).
//   · 재무장(rearm): 체류 시작 · 끊김 뒤에는 세 축이 한 번 |·| < INTENT_NEUTRAL_EPS(0.05) 가 될 때까지 이동 0 · run 0.
//     중립을 본 틱도 이동 0 이고 그 다음 틱부터 값이 먹는다. 비유한 축이 있는 프레임은 중립으로 치지 않는다.
//   · 축은 [-1, 1] 로 clamp, 비유한은 0.
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cerrno>

#include <fcntl.h>
#include <unistd.h>

#pragma pack(push, 1)
struct ArcadeIntentFrame {       // tools/arcade_intent_shm.py FMT 와 같은 커밋으로만 바꾼다
    int32_t  magic;              // ARCADE_INTENT_MAGIC
    uint32_t seq;                // 쓰는 쪽이 50 Hz 로 +1 (하트비트)
    float    fwd, side, turn;    // 이동 축 [-1, 1]
    int32_t  run;                // 0/1
    uint32_t events;             // 마지막 이벤트 비트(INTENT_EV_* = core Event) — event_seq 와 짝. 다음 이벤트까지 계속 실린다(끈적한 이벤트)
    uint32_t event_seq;          // 새 이벤트마다 +1 (읽는 쪽은 이것이 바뀐 틱에 한 번만 적용)
    uint32_t event_age_ms;       // 쓰는 쪽이 아는 «그 이벤트의 나이» — 프레임마다 갱신
};
#pragma pack(pop)
static_assert(sizeof(ArcadeIntentFrame) == 9 * 4, "ArcadeIntentFrame = arcade_intent_shm.FMT 9칸 36 바이트 (tests/test_arcade_shm_layout.py)");

static constexpr int32_t ARCADE_INTENT_MAGIC = 0x6707;   // 0x6701 gui v1 · 0x6702 vr · 0x6703 estop · 0x6704 gui v2 · 0x6705 relay · 0x6706 상태 칸 · 0x6708 아케이드 상태 와 다르게
static constexpr int      INTENT_STALE_TICKS = 15;       // 0.3 s @ 50 Hz
static constexpr int      INTENT_RECOVERY_QUIET_TICKS = 5;  // stale 이 풀린 뒤 이벤트를 소비만 하는 정책 틱 수(풀리는 틱 포함, 0.1 s) — Ruling V2-5
static constexpr uint32_t INTENT_EVENT_MAX_AGE_MS = 500;
static constexpr float    INTENT_NEUTRAL_EPS = 0.05f;
static constexpr const char* ARCADE_INTENT_PATH = "/dev/shm/g1_arcade_intent";

// core 의 arcade::Event 와 같은 값(types.h: Jump 1 · Crawl 2 · Getup 4 · Lie 8 · Box 16 · Interact 32 · PostureZ 64 · PostureB 128 · PostureN 256 …)
static constexpr uint32_t INTENT_EV_JUMP = 1, INTENT_EV_CRAWL = 2, INTENT_EV_GETUP = 4, INTENT_EV_LIE = 8, INTENT_EV_BOX = 16;
static constexpr uint32_t INTENT_EV_POSTURE_Z = 64, INTENT_EV_POSTURE_N = 256;   // 숫자 1(서기) · 숫자 3(눕기)
static constexpr uint32_t INTENT_EV_CUP = 2048;   // K — 지금 자세에 맞는 컵 정책으로(서 있음 · 누움 · 네발, 판 bt5 — 2026-11-30)
// 실기에서 정책에 넘기는 이벤트 = 점프 · 포복 · 일어서기 + 서기(z) · 눕기(n). F(interact 32) · 자세 b/h/c · 상자(16) · 옛 눕기(8)는 버린다(사용자 결정 11-09).
// 후보 꾸러미 고르기(2026-11-30): events 의 맨 위 비트가 서면 그 낱말은 이벤트 비트가 아니라 «고르기» 다 —
//   events = INTENT_EV_PICK | (후보 role 번호 << 8) | 후보 번호. 번호 = 이름표 파일 candidates 순서(core Runtime::candidates()).
//   이벤트와 같은 칸 · 같은 규칙(event_seq 가 바뀐 틱에 한 번 · 나이 500 ms · 끊김 · 조용한 구간)을 탄다. 칸 배치는 그대로(36 B).
static constexpr uint32_t INTENT_EV_PICK = 0x80000000u;
inline constexpr int intent_pick_role(uint32_t w) noexcept { return static_cast<int>((w >> 8) & 0xFFu); }
inline constexpr int intent_pick_index(uint32_t w) noexcept { return static_cast<int>(w & 0xFFu); }
static constexpr uint32_t INTENT_EV_REAL =
    INTENT_EV_JUMP | INTENT_EV_CRAWL | INTENT_EV_GETUP | INTENT_EV_POSTURE_Z | INTENT_EV_POSTURE_N | INTENT_EV_CUP;

struct IntentPollState {
    bool     have_frame = false;    // 이 체류에서 유효 프레임을 본 적 있나(없으면 첫 프레임의 event_seq 는 기준선만)
    uint32_t last_seq = 0;
    int      stale_ticks = 0;       // 마지막으로 seq 가 바뀐 뒤의 poll 수(15 에서 멈춘다)
    uint32_t last_event_seq = 0;
    bool     armed = false;         // 재무장 완료(축이 중립을 한 번 봤다). 체류 시작 = false
    int      quiet_ticks = 0;       // 조용한 구간의 남은 poll 수(stale 이 풀리는 틱에 INTENT_RECOVERY_QUIET_TICKS 로 두고 poll 마다 하나씩 줄인다)
};

// 체류 시작(State_Mimic::enter() — 정책 스레드가 뜨기 전)에 호출부가 부른다. «체류 시작» 을 알리는 방법이 이것 하나다.
inline void reset_for_stay_start(IntentPollState& st) { st = IntentPollState{}; }

struct IntentApply {
    float    fwd = 0.f, side = 0.f, turn = 0.f;   // core 에 넘길 값(재무장 전 · 끊김 중 = 0)
    int32_t  run = 0;
    uint32_t events = 0;                          // 이 틱에 core 로 보낼 이벤트 비트(대개 0)
    uint32_t dropped_events = 0;                  // 새 이벤트 틱에 INTENT_EV_REAL 밖이라 버린 비트(대개 0)
    uint32_t pick = 0;                            // 이 틱의 «고르기» 낱말(INTENT_EV_PICK 이 선 events 그대로, 없으면 0)
    bool     stale = false;                       // 끊김 중(상태 칸 intent_stale)
    bool     rearmed = false;                     // 재무장 완료 상태(상태 칸 rearmed)
};

inline float intent_axis(float v) noexcept {
    if (!std::isfinite(v)) return 0.f;
    return v > 1.f ? 1.f : (v < -1.f ? -1.f : v);
}

// frame == nullptr 이면 «이번 틱엔 프레임이 없다»(파일 없음 · 짧음 · magic 다름 — read_intent_file 이 false 일 때).
inline IntentApply poll_intent(const ArcadeIntentFrame* f, IntentPollState& st) noexcept {
    IntentApply r;
    const bool valid = f != nullptr && f->magic == ARCADE_INTENT_MAGIC;
    const bool was_stale = st.stale_ticks >= INTENT_STALE_TICKS;   // 이 틱 전까지 끊김이었나
    if (!valid) {
        if (st.stale_ticks < INTENT_STALE_TICKS) ++st.stale_ticks;
    } else if (st.have_frame && f->seq != st.last_seq) {
        st.last_seq = f->seq;
        st.stale_ticks = 0;
    } else if (st.stale_ticks < INTENT_STALE_TICKS) {
        ++st.stale_ticks;
    }
    r.stale = st.stale_ticks >= INTENT_STALE_TICKS;
    if (r.stale) st.armed = false;                      // 끊김 = 재무장 필요(되살아나도 중립을 한 번 봐야 한다)
    if (was_stale && !r.stale) st.quiet_ticks = INTENT_RECOVERY_QUIET_TICKS;   // stale 이 풀리는 틱(새 seq) = 조용한 구간의 첫 틱
    const bool quiet = st.quiet_ticks > 0;              // 이 틱은 바뀐 event_seq 를 소비만
    if (quiet) --st.quiet_ticks;                        // 프레임이 없는 틱도 정책 틱 하나로 센다

    if (valid) {
        const bool first = !st.have_frame;
        if (first) st.last_seq = f->seq;                // 기준선 — 하트비트로 세지 않는다(위에서 stale_ticks 만 올랐다)
        const bool ev_changed = !first && f->event_seq != st.last_event_seq;
        st.have_frame = true;
        st.last_event_seq = f->event_seq;               // 적용·버림 모두 소비
        if (ev_changed && !r.stale && !quiet && f->event_age_ms <= INTENT_EVENT_MAX_AGE_MS)
        {
            if (f->events & INTENT_EV_PICK) {
                r.pick = f->events;                     // 고르기 — 이벤트 비트로 읽지 않는다
            } else {
                r.events = f->events & INTENT_EV_REAL;
                r.dropped_events = f->events & ~INTENT_EV_REAL;
            }
        }
    }

    if (valid && !r.stale) {
        const bool finite = std::isfinite(f->fwd) && std::isfinite(f->side) && std::isfinite(f->turn);
        const float a = intent_axis(f->fwd), b = intent_axis(f->side), c = intent_axis(f->turn);
        if (st.armed) {
            r.fwd = a; r.side = b; r.turn = c; r.run = f->run != 0 ? 1 : 0;
        } else if (finite && std::fabs(a) < INTENT_NEUTRAL_EPS && std::fabs(b) < INTENT_NEUTRAL_EPS && std::fabs(c) < INTENT_NEUTRAL_EPS) {
            st.armed = true;                            // 중립을 본 틱은 이동 0 · 다음 틱부터
        }
    }
    r.rearmed = st.armed;
    return r;
}

// 파일 읽기. 🔴 정책 틱의 시스템 콜 3 개(open · read · close) = 의도 칸 읽기의 예외다(기존 GuiPoll 의 파일 읽기 선례 —
// 쓰는 쪽이 os.replace 로 파일을 통째 바꾸므로 mmap 한 번으로는 새 파일을 못 본다). stdio(fopen)는 glibc malloc·락을 타므로 쓰지 않는다:
// 할당 0(tests/test_arcade_shm.cpp read_intent_file_allocates_nothing). 37 B 까지 읽어 정확히 36 B 이고 magic 이 맞을 때만 true —
// 짧은 파일 · 긴 파일(36 B 가 아님 = 다른 배치 · 덧붙은 쓰기, 검토 M2) · EINTR · 열기 실패 = «프레임 없음»(호출부가 nullptr 로
// poll_intent). 열린 파일은 한 프레임이다(찢김 없음).
inline bool read_intent_file(const char* path, ArcadeIntentFrame& out) noexcept {
    const int fd = ::open(path ? path : ARCADE_INTENT_PATH, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return false;
    unsigned char buf[sizeof(ArcadeIntentFrame) + 1];   // 한 바이트 더 — 긴 파일을 36 B 로 잘라 읽지 않게
    const ssize_t n = ::read(fd, buf, sizeof(buf));
    ::close(fd);
    if (n != static_cast<ssize_t>(sizeof(ArcadeIntentFrame))) return false;
    ArcadeIntentFrame g;
    std::memcpy(&g, buf, sizeof(g));
    if (g.magic != ARCADE_INTENT_MAGIC) return false;
    out = g;
    return true;
}
