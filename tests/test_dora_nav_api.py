import json
import socket
import threading
import time

import pytest

from nav_base_node.dora_nav_api import NavApiClient, NavApiError, parse_addr
from nav_base_node.fake_dora_nav import FakeDoraNav
from tests.fakes import closed_udp_port


def test_parse_addr():
    assert parse_addr("127.0.0.1:9999") == ("127.0.0.1", 9999)
    assert parse_addr(" localhost:7 ") == ("localhost", 7)
    for bad in ("9999", "127.0.0.1", "127.0.0.1:", ":9999", "h:0", "h:70000", "h:x"):
        with pytest.raises(ValueError):
            parse_addr(bad)


def test_commands_against_the_fake():
    with FakeDoraNav(auto_step=False) as fake:
        api = NavApiClient(fake.addr, timeout_s=0.5)
        r = api.goal(1.0, 2.0, yaw=0.5)
        assert (r["v"], r["result"], r["ok"]) == (1, "ok", True)
        assert r["goal_id"] == fake.goal["id"]
        assert api.status()["goal"]["state"] == "ACTIVE"
        assert api.cancel()["ok"] is True
        assert api.initial_pose(0.1, 0.2, 0.3)["ok"] is True
        assert api.request("arm")["result"] == "not_allowed"
        assert api.estop()["ok"] is True
        assert api.goal(1.0, 2.0)["result"] == "estop_active"
        assert api.disarm()["ok"] is True
        sent = [r["cmd"] for r in fake.requests]
        assert sent == ["goal", "status", "cancel", "initialpose", "arm", "estop", "goal", "disarm"]
        assert len({r["id"] for r in fake.requests}) == len(sent)  # one id per request


def test_goal_rejects_non_finite_numbers():
    api = NavApiClient(f"127.0.0.1:{closed_udp_port()}")
    with pytest.raises(ValueError):
        api.goal(float("nan"), 0.0)
    with pytest.raises(ValueError):
        api.goal(0.0, 0.0, yaw=float("inf"))


class _OddServer:
    """Answers each request with a reply for another id first, then (optionally) the real one."""

    def __init__(self, answer: bool = True) -> None:
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.answer = answer
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    @property
    def addr(self) -> str:
        return f"127.0.0.1:{self.sock.getsockname()[1]}"

    def _run(self) -> None:
        raw, peer = self.sock.recvfrom(65536)
        req = json.loads(raw)
        self.sock.sendto(b"not json", peer)
        self.sock.sendto(json.dumps({"id": "someone-else", "result": "ok"}).encode(), peer)
        if self.answer:
            reply = {"v": 1, "id": req["id"], "cmd": req["cmd"], "result": "ok", "ok": True}
            self.sock.sendto(json.dumps(reply).encode(), peer)

    def close(self) -> None:
        self.thread.join(timeout=2)
        self.sock.close()


def test_replies_for_other_requests_are_skipped():
    srv = _OddServer()
    try:
        r = NavApiClient(srv.addr, timeout_s=1.0).request("cancel")
        assert r["cmd"] == "cancel" and r["ok"] is True
    finally:
        srv.close()


def test_no_reply_times_out():
    srv = _OddServer(answer=False)
    try:
        t0 = time.monotonic()
        with pytest.raises(NavApiError, match="no reply"):
            NavApiClient(srv.addr, timeout_s=0.3).request("status")
        assert 0.25 < time.monotonic() - t0 < 1.0
    finally:
        srv.close()


def test_nothing_listening_fails_at_once():
    t0 = time.monotonic()
    with pytest.raises(NavApiError, match="not reachable"):
        NavApiClient(f"127.0.0.1:{closed_udp_port()}", timeout_s=2.0).estop()
    assert time.monotonic() - t0 < 0.5


def test_status_raises_when_refused():
    class Refusing(NavApiClient):
        def request(self, cmd, **fields):
            return {"v": 1, "id": "x", "cmd": cmd, "result": "bad_request", "ok": False}

    with pytest.raises(NavApiError, match="bad_request"):
        Refusing("127.0.0.1:9").status()
