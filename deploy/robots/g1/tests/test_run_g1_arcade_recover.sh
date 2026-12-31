#!/usr/bin/env bash
# run_g1_arcade.sh 가 꼬인 기동에서 스스로 빠져나오는가 (2026-12-31 LARR 실기: 같은 꼬임 여섯 번).
#   ① 중계 bind 기본값 = 그 로봇의 wlan0 주소(로봇마다 다르다 — .2 고정이면 다른 로봇에서 중계가 죽는다). 없으면 192.168.3.2, lo 는 127.0.0.1
#   ② «g1_ctrl 이 이미 떠 있다» 거부 문구 — 창(tmux 세션) 없이 혼자 남은 제어기면 끄는 명령을 그대로 준다
#   ③ 기동이 🔴 로 끝났을 때 창 ctrl 의 제어기(Passive)를 스스로 끈다 — «tmux kill-session» 은 g1_ctrl 을 끄지 못한다
# 가짜 ip · 가짜 g1_ctrl · 따로 떼어 낸 tmux 서버(TMUX_TMPDIR)만 쓴다. 로봇 · 시뮬 · 쓰는 중인 tmux 세션에 닿지 않는다. 끝 코드 0 = 통과.
set -uo pipefail
cd "$(dirname "$0")/.." || exit 1
RUN="$PWD/tools/run_g1_arcade.sh"
T="$(mktemp -d)"
cleanup() { TMUX_TMPDIR="$T/tmux" tmux kill-server 2>/dev/null; rm -rf "$T"; }
trap cleanup EXIT
fail=0
no() { echo "FAIL: $*"; fail=1; }

# ── ① 중계 bind 기본값 ─────────────────────────────────────────────────────────
mkdir -p "$T/bin_wlan" "$T/bin_none"
cat > "$T/bin_wlan/ip" <<'EOF'
#!/usr/bin/env bash
[[ "$*" == *wlan0* ]] && echo "3: wlan0    inet 192.168.3.3/24 brd 192.168.3.255 scope global wlan0\\       valid_lft forever preferred_lft forever"
exit 0
EOF
cat > "$T/bin_none/ip" <<'EOF'
#!/usr/bin/env bash
exit 0
EOF
chmod +x "$T/bin_wlan/ip" "$T/bin_none/ip"
got="$(PATH="$T/bin_wlan:$PATH" bash "$RUN" __default_bind eth0 2>&1)"
[[ "$got" == 192.168.3.3 ]] || no "① wlan0 주소가 있으면 그것이어야 한다: '$got'"
got="$(PATH="$T/bin_none:$PATH" bash "$RUN" __default_bind eth0 2>&1)"
[[ "$got" == 192.168.3.2 ]] || no "① wlan0 주소가 없으면 192.168.3.2: '$got'"
got="$(PATH="$T/bin_wlan:$PATH" bash "$RUN" __default_bind lo 2>&1)"
[[ "$got" == 127.0.0.1 ]] || no "① lo 는 127.0.0.1: '$got'"

# ── ② 이미 떠 있을 때 문구 ─────────────────────────────────────────────────────
got="$(bash "$RUN" __busy_hint 0 "4971 " 2>&1)"
[[ "$got" == *"4971"* ]] || no "② PID 가 없다: $got"
[[ "$got" == *"pkill -x g1_ctrl"* ]] || no "② 창 없이 남은 제어기인데 끄는 명령이 없다: $got"
[[ "$got" != *"kill-session"* ]] || no "② 창이 없는데 kill-session 을 권한다: $got"
got="$(bash "$RUN" __busy_hint 1 "4971 " 2>&1)"
[[ "$got" == *"tmux attach -t g1_arcade"* ]] || no "② 창이 있으면 들어가라고 해야 한다: $got"
[[ "$got" != *"pkill"* ]] || no "② 창이 있는 제어기(쓰는 중일 수 있다)에 pkill 을 권한다: $got"

# ── ③ 🔴 뒤 창 ctrl 의 제어기를 끈다 ───────────────────────────────────────────
if command -v tmux >/dev/null; then
  export TMUX_TMPDIR="$T/tmux"; mkdir -p "$TMUX_TMPDIR"
  unset TMUX
  cat > "$T/fake_g1_ctrl" <<EOF
#!/usr/bin/env bash
trap 'echo int > "$T/got_int"; exit 130' INT
trap '' HUP
echo up > "$T/up"
while :; do sleep 0.2; done
EOF
  chmod +x "$T/fake_g1_ctrl"
  CMD="$(printf '%q ' bash "$RUN" __ctrl "$T/go" lo /b/bundle walk_slot "$T/state.csv" 0 "$T/fake_g1_ctrl")"
  tmux new-session -d -s g1_arcade -n ctrl -x 200 -y 50 "$CMD" || no "③ 시험용 tmux 세션을 못 만들었다"
  tmux set-option -w -t g1_arcade:ctrl remain-on-exit on >/dev/null
  touch "$T/go"
  for ((i = 0; i < 50; i++)); do [[ -e "$T/up" ]] && break; sleep 0.1; done
  [[ -e "$T/up" ]] || no "③ 가짜 g1_ctrl 이 안 떴다"
  out="$(bash "$RUN" __stop_ctrl 5 2>&1)"; rc=$?
  [[ $rc -eq 0 ]] || no "③ __stop_ctrl 끝 코드 $rc: $out"
  [[ -e "$T/got_int" ]] || no "③ 제어기가 Ctrl-C 를 못 받았다"
  [[ "$(tmux list-panes -t g1_arcade:ctrl -F '#{pane_dead}' 2>/dev/null)" == 1 ]] || no "③ 창 ctrl 이 아직 살아 있다"
  tmux kill-session -t g1_arcade 2>/dev/null
  # 창이 없으면 실패로 답한다(멈추지 않고)
  out="$(bash "$RUN" __stop_ctrl 1 2>&1)"; rc=$?
  [[ $rc -ne 0 ]] || no "③ 창이 없는데 껐다고 답했다: $out"
else
  echo "skip ③ (tmux 없음)"
fi

# ── 안내 문구: «정리: tmux kill-session» 을 조건 없이 권하지 않는다 ────────────
if grep -nE '정리: tmux kill-session' "$RUN" | grep -vE 'g1_ctrl 이 끝난 뒤|^[0-9]+:#' ; then
  no "«정리: tmux kill-session» 이 조건(«g1_ctrl 이 끝난 뒤») 없이 남아 있다 — 그대로 따르면 제어기가 혼자 남는다"
fi
grep -qF '이 줄을 다시 치지 않는다' "$RUN" || no "🟢 줄에 «이 줄을 다시 치지 않는다» 가 없다"

[[ $fail -eq 0 ]] && echo "ok" || exit 1
