#!/usr/bin/env python3
"""Inspire 오른손(Modbus TCP) — 중계 v2 가 화면 단추(열기 · 쥐기 …)를 손에 보내는 자리.

g1_ctrl 과 무관하다(손가락은 정책 밖). 중계 프로세스의 데몬 스레드 하나가 소켓을 쥐고 5 Hz 로 상태를 읽고, 단추가 오면 목표를 한 번 쓴다.
asyncio 루프는 손을 기다리지 않는다(command · state 는 값만 주고받는다). 표준 라이브러리만 — 로봇 logger venv(python 3.8)에 pymodbus 가 없다.
  - 붙는 것만으로는 아무것도 쓰지 않는다 — 손가락은 단추를 눌렀을 때만 움직인다. 끊기거나 중계가 끝나도 손은 마지막 자세를 지킨다(컵을 놓지 않는다).
  - 손이 안 붙었을 때 온 단추는 버린다(나중에 붙은 뒤 뒤늦게 움직이지 않게). 스레드가 0.5 s 넘게 못 꺼낸 단추도 버린다.
  - 레지스터 · 순서 · 기본 자세 = aiws unitree_rl_mjlab/tools/inspire_hand/hand.py 와 같다. 각도 0 = 다 굽힘, 1000 = 다 폄.
    DOF 순서: 새끼 · 약지 · 중지 · 검지 · 엄지 굽힘 · 엄지 회전.
규약 = g1_arcade docs/protocol_relay_v2.md «손».
"""
import json
import logging
import os
import socket
import struct
import threading
import time

log = logging.getLogger("arcade_relay2.hand")

PORT, UNIT = 6000, 1
REG_ANGLE_SET, REG_FORCE_SET, REG_SPEED_SET = 1486, 1498, 1522
REG_ANGLE_ACT, REG_FORCE_ACT, REG_ERR, REG_TEMP = 1546, 1582, 1606, 1618
NAMES = ("little", "ring", "middle", "index", "thumb_bend", "thumb_rot")
ERR_BITS = ("stall", "overtemp", "overcurrent", "motor", "comm")
OPEN = [1000, 1000, 1000, 1000, 1000, 1000]
CLOSE = [0, 0, 0, 0, 300, 0]
GRIP = [400, 400, 400, 400, 500, 0]     # 컵 쥐기 시작값 — tighter · looser 로 맞추면 그 값이 grip 이 된다(grip_file 에 남는다)
STEP = 40                               # tighter · looser 한 번(엄지 회전은 그대로)
SPEED, FORCE = 300, 500                 # 천천히(0 ~ 1000) · 손가락 힘 상한 g(0 ~ 3000)
COMMANDS = ("open", "grip", "close", "tighter", "looser", "stop")
POLL_S, RETRY_S, TIMEOUT_S, CMD_MAX_AGE_S = 0.2, 2.0, 0.5, 0.5


class ModbusError(Exception):
    pass


class Modbus:
    """Modbus TCP 두 기능(3 = 읽기, 16 = 쓰기)만."""

    def __init__(self, ip, port=PORT, unit=UNIT, timeout=TIMEOUT_S):
        self.unit, self.tid = unit, 0
        self.s = socket.create_connection((ip, port), timeout=timeout)
        self.s.settimeout(timeout)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def close(self):
        try:
            self.s.close()
        except OSError:
            pass

    def _recv(self, n):
        b = b""
        while len(b) < n:
            c = self.s.recv(n - len(b))
            if not c:
                raise ModbusError("closed")
            b += c
        return b

    def _call(self, pdu):
        self.tid = (self.tid + 1) & 0xFFFF
        self.s.sendall(struct.pack(">HHHB", self.tid, 0, len(pdu) + 1, self.unit) + pdu)
        tid, _, n, _ = struct.unpack(">HHHB", self._recv(7))
        body = self._recv(n - 1)
        if tid != self.tid or not body:
            raise ModbusError("bad reply")
        if body[0] & 0x80:
            raise ModbusError("exception %d" % (body[1] if len(body) > 1 else -1))
        return body

    def read(self, addr, n):
        b = self._call(struct.pack(">BHH", 3, addr, n))
        if len(b) != 2 + 2 * n or b[1] != 2 * n:
            raise ModbusError("short reply")
        return list(struct.unpack(">%dh" % n, b[2:]))

    def read_bytes(self, addr, n):
        out = []
        for x in self.read(addr, n):
            out += [(x >> 8) & 255, x & 255]
        return out

    def write(self, addr, vals):
        n = len(vals)
        self._call(struct.pack(">BHHB", 16, addr, n, 2 * n) + struct.pack(">%dH" % n, *[v & 0xFFFF for v in vals]))


def _valid(a):
    return isinstance(a, list) and len(a) == 6 and all(type(x) is int and 0 <= x <= 1000 for x in a)


class HandLink:
    def __init__(self, ip, port=PORT, grip_file=None, poll_s=POLL_S):
        self.ip, self.port, self.grip_file, self.poll_s = ip, port, grip_file, poll_s
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._pending = None                # (이름, 목표|None, 시각)
        self._grip = self._load_grip()
        self._last_cmd = None
        self._st = {"ok": False, "why": "connecting", "cmd": None, "n": 0, "target": None,
                    "angle": None, "force": None, "temp": None, "err": [], "grip": list(self._grip)}
        self._thread = threading.Thread(target=self._run, name="hand", daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        """손 자세는 그대로 두고 소켓만 닫는다."""
        self._stop.set()
        self._wake.set()
        if self._thread.is_alive():
            self._thread.join(2 * TIMEOUT_S)

    def state(self):
        with self._lock:
            return dict(self._st)

    def command(self, cmd):
        """단추 하나. (받았나, 사유) — 쓰기는 스레드가 한다."""
        with self._lock:
            if cmd not in COMMANDS:
                return False, "unknown command %r" % (cmd,)
            if not self._st["ok"]:
                return False, "hand not connected"
            if cmd in ("tighter", "looser"):
                if self._last_cmd != "grip":
                    return False, "press grip first"
                d = -STEP if cmd == "tighter" else STEP
                self._grip = [max(0, min(1000, v + d)) if i < 5 else v for i, v in enumerate(self._grip)]
                self._st["grip"] = list(self._grip)
                self._save_grip()
            target = {"open": OPEN, "close": CLOSE, "stop": None}.get(cmd, self._grip)
            self._last_cmd = "grip" if cmd in ("grip", "tighter", "looser") else cmd
            self._pending = (cmd, None if target is None else list(target), time.monotonic())
        self._wake.set()
        return True, ""

    # ── grip 값 보관(다음 기동에도 맞춘 값으로) ──
    def _load_grip(self):
        try:
            with open(self.grip_file) as f:
                a = json.load(f)["grip"]
            if _valid(a):
                return a
            log.warning("grip 파일 값이 이상하다(%s) — 기본값으로", self.grip_file)
        except (TypeError, FileNotFoundError):
            pass
        except (OSError, ValueError, KeyError) as e:
            log.warning("grip 파일을 못 읽었다(%s: %s) — 기본값으로", self.grip_file, e)
        return list(GRIP)

    def _save_grip(self):
        if not self.grip_file:
            return
        try:
            tmp = self.grip_file + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"grip": self._grip, "order": NAMES}, f)
            os.replace(tmp, self.grip_file)
        except OSError as e:
            log.warning("grip 파일을 못 썼다: %s", e)

    # ── 스레드 ──
    def _set(self, **kw):
        with self._lock:
            self._st.update(kw)

    def _run(self):
        said = None
        while not self._stop.is_set():
            mb = None
            try:
                mb = Modbus(self.ip, self.port)
                self._poll(mb)                       # 첫 읽기가 되면 붙은 것
                log.info("손 붙음 %s:%d — 각도 %s · grip %s", self.ip, self.port, self.state()["angle"], self._grip)
                said = None
                while not self._stop.is_set():
                    self._wake.wait(self.poll_s)
                    self._wake.clear()
                    self._send_pending(mb)
                    self._poll(mb)
            except (OSError, ModbusError, struct.error) as e:
                why = "%s: %s" % (type(e).__name__, e)
                if why != said:
                    log.info("손 끊김 %s:%d (%s) — %.0f s 마다 다시", self.ip, self.port, why, RETRY_S)
                    said = why
                with self._lock:
                    self._pending = None             # 다시 붙은 뒤 뒤늦게 움직이지 않는다
                    self._st.update(ok=False, why="not connected", angle=None, force=None, temp=None, err=[])
            finally:
                if mb is not None:
                    mb.close()
            self._stop.wait(RETRY_S)

    def _send_pending(self, mb):
        with self._lock:
            p, self._pending = self._pending, None
        if p is None or self._stop.is_set():
            return
        cmd, target, at = p
        if time.monotonic() - at > CMD_MAX_AGE_S:
            log.warning("손 %s 버림 — %.1f s 늦음", cmd, time.monotonic() - at)
            return
        if target is None:                           # stop = 지금 각도에서 선다
            target = [max(0, min(1000, v)) for v in mb.read(REG_ANGLE_ACT, 6)]
        mb.write(REG_SPEED_SET, [SPEED] * 6)
        mb.write(REG_FORCE_SET, [FORCE] * 6)
        mb.write(REG_ANGLE_SET, target)
        log.info("손 %s → 목표 %s (속도 %d · 힘 상한 %d g)", cmd, target, SPEED, FORCE)
        with self._lock:
            self._st.update(cmd=cmd, target=target, n=self._st["n"] + 1)

    def _poll(self, mb):
        angle, force = mb.read(REG_ANGLE_ACT, 6), mb.read(REG_FORCE_ACT, 6)
        err, temp = mb.read_bytes(REG_ERR, 3), mb.read_bytes(REG_TEMP, 3)
        bad = ["%s %s" % (NAMES[i], "+".join(b for j, b in enumerate(ERR_BITS) if e >> j & 1) or e) for i, e in enumerate(err) if e]
        if bad and bad != self.state()["err"]:
            log.warning("손 오류 %s", ", ".join(bad))
        self._set(ok=True, why="", angle=angle, force=force, temp=max(temp), err=bad)
