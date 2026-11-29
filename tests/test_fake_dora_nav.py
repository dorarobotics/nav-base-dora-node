"""The toy Dora Nav behaves like nav_command's application port where nav-base relies on it."""
from nav_base_node.fake_dora_nav import FakeDoraNav


def _fake(**kw):
    fake = FakeDoraNav(auto_step=False, **kw)
    fake.stop()  # handle() and step() need no server thread
    return fake


def test_goal_drives_to_the_pose_and_succeeds():
    fake = _fake(speed_mps=1.0)
    r = fake.handle({"cmd": "goal", "id": "a", "x": 2.0, "y": 0.0, "yaw": 1.0})
    assert (r["result"], r["goal_id"]) == ("ok", "a")
    fake.step(1.0)
    assert (fake.x, fake.goal["state"]) == (1.0, "ACTIVE")
    fake.step(1.5)
    assert (fake.x, fake.yaw, fake.goal["state"]) == (2.0, 1.0, "SUCCEEDED")


def test_goal_id_prefers_goal_id_then_request_id():
    fake = _fake()
    assert fake.handle({"cmd": "goal", "id": "req", "goal_id": "mine", "x": 0, "y": 0})[
        "goal_id"] == "mine"
    assert fake.handle({"cmd": "goal", "id": "req2", "x": 0, "y": 0})["goal_id"] == "req2"


def test_goal_refusals():
    fake = _fake(armed=False)
    assert fake.handle({"cmd": "goal", "x": 1, "y": 1})["result"] == "not_armed"
    fake.handle({"cmd": "estop"})
    assert fake.handle({"cmd": "goal", "x": 1, "y": 1})["result"] == "estop_active"
    assert fake.handle({"cmd": "goal", "x": "1", "y": 1})["result"] == "bad_request"


def test_arm_and_release_are_not_for_applications():
    fake = _fake(armed=False)
    assert fake.handle({"cmd": "arm"})["result"] == "not_allowed"
    assert fake.handle({"cmd": "release"})["result"] == "not_allowed"
    assert fake.armed is False


def test_operator_must_release_before_arming():
    fake = _fake()
    fake.operator("estop")
    fake.operator("arm")
    assert fake.armed is False
    fake.operator("release")
    fake.operator("arm")
    assert (fake.armed, fake.estop) == (True, False)


def test_cancel():
    fake = _fake()
    fake.handle({"cmd": "goal", "id": "a", "x": 5, "y": 0})
    assert fake.handle({"cmd": "cancel", "goal_id": "b"})["result"] == "not_active"
    assert fake.goal["state"] == "ACTIVE"
    assert fake.handle({"cmd": "cancel"})["ok"] is True
    assert (fake.goal["state"], fake.goal["reason"], fake.armed) == ("CANCELED", "user", True)


def test_disarm_and_estop_end_the_goal():
    for cmd, reason in (("disarm", "disarm"), ("estop", "estop")):
        fake = _fake()
        fake.handle({"cmd": "goal", "id": "a", "x": 5, "y": 0})
        fake.handle({"cmd": cmd})
        assert (fake.goal["state"], fake.goal["reason"]) == ("CANCELED", reason)
        fake.step(10.0)
        assert fake.x == 0.0


def test_status_shape():
    fake = _fake(robot_id="r1")
    st = fake.handle({"cmd": "status", "id": "s"})["status"]
    assert st["robot_id"] == "r1"
    assert st["goal"] is None
    assert set(st) >= {"pose", "localization", "gate", "chassis", "stale"}
    assert st["gate"] == {"armed": True, "estop": False, "reason": "ok", "age_s": 0.0}


def test_garbage_is_a_bad_request():
    fake = _fake()
    assert fake.handle_raw(b"{nope")["result"] == "bad_request"
    assert fake.handle({"cmd": "fly"})["result"] == "bad_request"


def test_drive_is_the_kinematics_hook():
    """A subclass swaps the motion model; the interface around it stays."""

    class Teleport(FakeDoraNav):
        def drive(self, goal, dt):
            self.x, self.y = goal["x"], goal["y"]
            return True

    fake = Teleport(auto_step=False)
    fake.stop()
    fake.handle({"cmd": "goal", "id": "a", "x": 3.0, "y": -1.0})
    fake.step(0.01)
    assert (fake.x, fake.y, fake.goal["state"]) == (3.0, -1.0, "SUCCEEDED")
    fake.handle({"cmd": "goal", "id": "b", "x": 5.0, "y": 0.0})
    fake.handle({"cmd": "estop"})
    fake.step(0.01)  # no drive while e-stopped
    assert (fake.x, fake.goal["state"]) == (3.0, "CANCELED")
