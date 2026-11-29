from nav_base_node.dora_nav_api import NavApiClient, NavApiError
from nav_base_node.fake_dora_nav import FakeDoraNav
from nav_base_node.nav_bridge import DoraNavBridge, NavReply
from tests.fakes import closed_udp_port


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


def test_view_before_any_poll():
    bridge = DoraNavBridge(NavApiClient("127.0.0.1:9"))
    view = bridge.view()
    assert view.connected is False
    assert view.pose() == (None, "no status from Dora Nav yet")


def test_poll_then_pose_and_summary():
    clock = Clock()
    with FakeDoraNav(auto_step=False, robot_id="hunter") as fake:
        fake.handle({"cmd": "initialpose", "x": 1.5, "y": -0.5, "yaw": 0.25})
        bridge = DoraNavBridge(NavApiClient(fake.addr, timeout_s=0.5), clock=clock)
        bridge.poll_status()
    clock.t += 0.5
    view = bridge.view()
    assert view.connected is True
    pose, why = view.pose()
    assert why == ""
    assert pose == {"x": 1.5, "y": -0.5, "theta": 0.25, "frame": "map", "age_s": 0.5}
    s = view.summary()
    assert (s["connected"], s["robot_id"], s["armed"], s["estop"]) == (True, "hunter", True, False)
    assert s["goal"] is None and s["stale"] == []
    clock.t += 2.0  # 2.5 s after the poll: too old
    assert bridge.view().connected is False
    assert "2.5 s old" in bridge.view().pose()[1]


def test_failed_poll_disconnects_but_keeps_the_last_status():
    with FakeDoraNav(auto_step=False) as fake:
        bridge = DoraNavBridge(NavApiClient(fake.addr, timeout_s=0.3))
        bridge.poll_status()
    bridge.poll_status()  # the fake is gone
    view = bridge.view()
    assert view.connected is False
    assert view.status is not None
    assert "not reachable" in (view.error or "") or "no reply" in (view.error or "")
    assert view.summary()["connected"] is False


def test_commands_map_to_replies():
    with FakeDoraNav(auto_step=False) as fake:
        bridge = DoraNavBridge(NavApiClient(fake.addr, timeout_s=0.5))
        r = bridge.send_goal(1.0, 0.0, 0.0)
        assert r.ok and r.goal_id == fake.goal["id"]
        assert bridge.cancel() == NavReply(ok=True, result="ok")
        assert bridge.set_initial_pose(0.0, 0.0, 0.0).ok
        assert bridge.estop().ok
        refused = bridge.send_goal(1.0, 0.0, 0.0)
        assert (refused.ok, refused.result) == (False, "estop_active")
        assert refused.reason


def test_unreachable_reply():
    bridge = DoraNavBridge(NavApiClient(f"127.0.0.1:{closed_udp_port()}"))
    r = bridge.send_goal(1.0, 0.0, 0.0)
    assert (r.ok, r.result) == (False, "unreachable")
    assert "not reachable" in r.reason


def test_estop_is_retried_once():
    class Flaky(NavApiClient):
        calls = 0

        def estop(self):
            Flaky.calls += 1
            if Flaky.calls == 1:
                raise NavApiError("no reply")
            return {"v": 1, "id": "x", "cmd": "estop", "result": "ok", "ok": True}

    assert DoraNavBridge(Flaky("127.0.0.1:9")).estop().ok
    assert Flaky.calls == 2


def test_reply_parsing():
    assert NavReply.from_api({"result": "not_armed", "reason": "r", "ok": False}) == NavReply(
        ok=False, result="not_armed", reason="r")
    assert NavReply.from_api({"ok": True}) == NavReply(ok=True, result="ok")
    assert NavReply.from_api({"result": "ok", "goal_id": "g"}).goal_id == "g"
