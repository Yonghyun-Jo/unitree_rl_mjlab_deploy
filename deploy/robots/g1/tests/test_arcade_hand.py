#!/usr/bin/env python3
"""arcade_hand.py(Inspire 손 Modbus TCP) + 중계 v2 «손» 프레임 시험 — 가짜 Modbus 서버(127.0.0.1)로만. 진짜 손에는 닿지 않는다.
  python3 -m pytest deploy/robots/g1/tests/test_arcade_hand.py -q
"""
import asyncio
import json
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import msgpack

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tools"))
sys.path.insert(0, str(HERE))
import arcade_hand  # noqa: E402
import arcade_relay2  # noqa: E402
from test_arcade_relay2 import connect, intent, next_state, write_names, write_status  # noqa: E402


class FakeHand:
    """기능 3 · 16 만. angle_set 을 쓰면 angle_act 가 바로 따라간다. writes = 쓴 순서대로 (주소, 값들)."""

    def __init__(self, port=0):
        self.reg = {a: 0 for a in range(1000, 1700)}
        for i in range(6):
            self.reg[1546 + i] = 700 + i
        self.reg[1618] = (31 << 8) | 32
        self.writes, self.conns, self.freeze = [], 0, False
        self.srv = socket.socket()
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(("127.0.0.1", port))
        self.srv.listen(4)
        self.port = self.srv.getsockname()[1]
        self.socks = []
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while True:
            try:
                s, _ = self.srv.accept()
            except OSError:
                return
            self.conns += 1
            self.socks.append(s)
            threading.Thread(target=self._serve, args=(s,), daemon=True).start()

    def _serve(self, s):
        try:
            while True:
                h = s.recv(7, socket.MSG_WAITALL)
                if len(h) < 7:
                    return
                tid, _, n, unit = struct.unpack(">HHHB", h)
                b = s.recv(n - 1, socket.MSG_WAITALL)
                while self.freeze:
                    time.sleep(0.01)
                fn, addr, cnt = struct.unpack(">BHH", b[:5])
                if fn == 3:
                    v = [self.reg[addr + i] & 0xFFFF for i in range(cnt)]
                    out = struct.pack(">BB%dH" % cnt, 3, 2 * cnt, *v)
                else:
                    assert fn == 16 and b[5] == 2 * cnt
                    v = list(struct.unpack(">%dH" % cnt, b[6:]))
                    self.writes.append((addr, v))
                    for i, x in enumerate(v):
                        self.reg[addr + i] = x
                        if addr == 1486:
                            self.reg[1546 + i] = x
                    out = struct.pack(">BHH", 16, addr, cnt)
                s.sendall(struct.pack(">HHHB", tid, 0, len(out) + 1, unit) + out)
        except OSError:
            pass

    def drop(self):
        self.srv.shutdown(socket.SHUT_RDWR)     # accept 에 묶인 스레드가 포트를 놓게
        self.srv.close()
        for s in self.socks:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            s.close()


def until(f, t=3.0):
    end = time.monotonic() + t
    while time.monotonic() < end:
        if f():
            return True
        time.sleep(0.01)
    return False


def linked(fake, tmp_path):
    h = arcade_hand.HandLink("127.0.0.1", fake.port, grip_file=str(tmp_path / "grip.json"), poll_s=0.02)
    h.start()
    assert until(lambda: h.state()["ok"])
    return h


def test_connecting_reads_only_never_moves(tmp_path):
    fake = FakeHand()
    h = linked(fake, tmp_path)
    time.sleep(0.2)
    st = h.state()
    assert st["angle"] == [700, 701, 702, 703, 704, 705] and st["temp"] == 32 and st["err"] == [] and st["cmd"] is None
    h.stop()
    time.sleep(0.05)
    assert fake.writes == []              # 붙기 · 읽기 · 끝내기 어디서도 쓰지 않는다


def test_buttons_write_slow_speed_force_cap_then_angles(tmp_path):
    fake = FakeHand()
    h = linked(fake, tmp_path)
    for cmd, want in (("open", [1000] * 6), ("grip", [400, 400, 400, 400, 500, 0]), ("close", [0, 0, 0, 0, 300, 0])):
        fake.writes.clear()
        assert h.command(cmd) == (True, "")
        assert until(lambda: len(fake.writes) == 3)
        assert fake.writes == [(1522, [300] * 6), (1498, [500] * 6), (1486, want)]
        assert until(lambda: h.state()["cmd"] == cmd and h.state()["angle"] == want)
    assert h.state()["n"] == 3
    h.stop()


def test_stop_holds_present_angle(tmp_path):
    fake = FakeHand()
    h = linked(fake, tmp_path)
    assert h.command("stop")[0]
    assert until(lambda: fake.writes and fake.writes[-1][0] == 1486)
    assert fake.writes[-1] == (1486, [700, 701, 702, 703, 704, 705])
    h.stop()


def test_tighter_looser_tune_grip_and_persist(tmp_path):
    fake = FakeHand()
    h = linked(fake, tmp_path)
    assert h.command("tighter") == (False, "press grip first")      # 편 손을 모르는 값으로 움직이지 않는다
    assert h.command("grip")[0]
    assert until(lambda: h.state()["cmd"] == "grip")
    assert h.command("tighter")[0]
    assert until(lambda: h.state()["cmd"] == "tighter")
    assert fake.writes[-1] == (1486, [360, 360, 360, 360, 460, 0])
    assert h.command("open")[0]
    assert until(lambda: h.state()["cmd"] == "open")
    assert h.command("looser")[0] is False
    assert h.command("grip")[0]                                     # 맞춘 값으로 다시 쥔다
    assert until(lambda: h.state()["n"] == 4)
    assert fake.writes[-1] == (1486, [360, 360, 360, 360, 460, 0])
    h.stop()
    assert json.loads((tmp_path / "grip.json").read_text())["grip"] == [360, 360, 360, 360, 460, 0]
    h2 = arcade_hand.HandLink("127.0.0.1", 1, grip_file=str(tmp_path / "grip.json"))
    assert h2.state()["grip"] == [360, 360, 360, 360, 460, 0]
    (tmp_path / "grip.json").write_text('{"grip": [1, 2]}')         # 망가진 파일 → 기본값
    assert arcade_hand.HandLink("127.0.0.1", 1, grip_file=str(tmp_path / "grip.json")).state()["grip"] == arcade_hand.GRIP


def test_no_late_motion_after_reconnect_or_stall(tmp_path, monkeypatch):
    monkeypatch.setattr(arcade_hand, "RETRY_S", 0.1)
    fake = FakeHand()
    h = linked(fake, tmp_path)
    port = fake.port
    fake.drop()
    assert until(lambda: not h.state()["ok"])
    assert h.command("open") == (False, "hand not connected")
    fake2 = FakeHand(port)
    assert until(lambda: h.state()["ok"])
    time.sleep(0.15)
    assert fake2.writes == []                                       # 끊긴 동안 누른 것은 붙은 뒤에도 안 움직인다
    with h._lock:                                                   # 스레드가 늦게 꺼낸 단추(0.5 s 넘음)도 버린다
        h._pending = ("open", [1000] * 6, time.monotonic() - 1.0)
    h._wake.set()
    time.sleep(0.15)
    assert fake2.writes == []
    h.stop()


def test_errors_are_named(tmp_path):
    fake = FakeHand()
    fake.reg[1606] = (0 << 8) | 0b101                               # DOF 1(약지) = stall + overcurrent
    h = linked(fake, tmp_path)
    assert h.state()["err"] == ["ring stall+overcurrent"]
    h.stop()


def test_unreachable_hand_never_blocks_command():
    h = arcade_hand.HandLink("127.0.0.1", 1)
    h.start()
    t = time.monotonic()
    assert h.command("open") == (False, "hand not connected")
    assert time.monotonic() - t < 0.1
    h.stop()


def frame(cmd):
    return msgpack.packb({"t": "hand", "cmd": cmd})


def test_relay_controller_only_and_state(tmp_path):
    fake = FakeHand()

    async def go():
        write_names(tmp_path / "names.json")
        write_status(tmp_path / "status", 1)
        hand = arcade_hand.HandLink("127.0.0.1", fake.port, poll_s=0.02)
        relay = arcade_relay2.Relay(bind="127.0.0.1", port=0, intent_shm=str(tmp_path / "intent"), status_shm=str(tmp_path / "status"),
                                    names_path=str(tmp_path / "names.json"), logger_url="ws://127.0.0.1:1", hand=hand)
        await relay.start()
        try:
            ctl, h1 = await connect(relay)
            await ctl.send(intent(1))
            view, h2 = await connect(relay)
            assert (h1["role"], h2["role"]) == ("controller", "viewer")
            for _ in range(100):
                st = await next_state(ctl)
                if st["hand"]["ok"]:
                    break
            assert st["hand"]["ok"] and st["hand"]["angle"][0] == 700 and st["hand"]["note"] == ""
            await view.send(frame("open"))
            await asyncio.sleep(0.2)
            assert fake.writes == []                                # viewer 는 손을 못 움직인다
            await ctl.send(frame("wave"))
            await asyncio.sleep(0.1)
            assert fake.writes == [] and "unknown command" in relay.hand_note
            await ctl.send(frame("open"))
            for _ in range(100):
                st = await next_state(ctl)
                if st["hand"]["cmd"] == "open":
                    break
            assert fake.writes[-1] == (1486, [1000] * 6) and st["hand"]["note"] == ""
            seq = relay_seq(tmp_path)
            await ctl.send(frame("grip"))
            await asyncio.sleep(0.1)
            assert relay_seq(tmp_path) == seq                       # 손 단추는 의도 칸(하트비트)을 건드리지 않는다
            await ctl.close()
            await view.close()
        finally:
            n = len(fake.writes)
            await relay.stop()
            assert len(fake.writes) == n                            # 중계가 끝나도 손은 그대로
    asyncio.run(go())


def relay_seq(tmp_path):
    import arcade_intent_shm
    return arcade_intent_shm.read(str(tmp_path / "intent"))["seq"]


def test_relay_without_hand(tmp_path):
    async def go():
        write_status(tmp_path / "status", 1)
        relay = arcade_relay2.Relay(bind="127.0.0.1", port=0, intent_shm=str(tmp_path / "intent"), status_shm=str(tmp_path / "status"),
                                    names_path=str(tmp_path / "names.json"), logger_url="ws://127.0.0.1:1")
        await relay.start()
        try:
            ws, _ = await connect(relay)
            assert (await next_state(ws))["hand"] is None
            await ws.send(frame("open"))
            await ws.send(intent(1))                                # 연결은 살아 있다
            await asyncio.sleep(0.05)
            assert (await next_state(ws))["hand"] is None
            await ws.close()
        finally:
            await relay.stop()
    asyncio.run(go())


def test_args_default_off():
    a = arcade_relay2.parse_args([])
    assert a.hand == "off" and a.hand_grip_file is None
