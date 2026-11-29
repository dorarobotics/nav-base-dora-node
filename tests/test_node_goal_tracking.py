"""A goal is a motion until Dora Nav's status shows it ended (the node watches the polls)."""
from nav_base_node.node import NavBaseNode
from tests.fakes import FakeNavBridge, dora_nav_status

GO = "vendor.dora_nav.base.go_to_pose"
POSE = {"position": [1.0, 0.0, 0.0], "orientation": [0, 0, 0, 1]}


def _moving():
    b = FakeNavBridge()
    n = NavBaseNode(robot_id="nav-base-test", nav_bridge=b)
    n.install_common_verbs()
    n.install_motion_verbs()
    assert n.dispatch(GO, {"pose": POSE, "control_source": "octos"})["data"]["goal_id"] == "g1"
    return n, b


def _in_motion(n):
    return n._guard.holder == "octos" and n._watchdog._armed


def _show(n, b, goal_id, state, **kw):
    b.set_status(dora_nav_status(goal=(goal_id, state), **kw))
    n.poll_dora_nav()


def test_goal_end_frees_the_slot_and_disarms_the_deadman():
    n, b = _moving()
    _show(n, b, "g1", "ACTIVE")
    assert _in_motion(n)
    _show(n, b, "g1", "SUCCEEDED")
    assert n._guard.holder is None
    assert n._watchdog._armed is False
    assert b.polls == 2


def test_any_terminal_state_ends_the_motion():
    for state in ("ABORTED", "CANCELED"):
        n, b = _moving()
        _show(n, b, "g1", state)
        assert not _in_motion(n), state


def test_a_resent_goal_is_the_same_goal():
    n, b = _moving()
    _show(n, b, "g1-r1", "ACTIVE")
    assert _in_motion(n)
    _show(n, b, "g1-r1", "SUCCEEDED")
    assert not _in_motion(n)


def test_the_previous_goal_ending_does_not_end_the_new_one():
    # Right after a goal is sent, the status can still show the goal before it.
    n, b = _moving()
    _show(n, b, "g0", "SUCCEEDED")
    _show(n, b, "g10", "CANCELED")  # not a resend of g1 either
    assert _in_motion(n)


def test_a_goal_replaced_by_another_client_ends_the_motion():
    n, b = _moving()
    _show(n, b, "g1", "ACTIVE")
    _show(n, b, "operator-7", "ACTIVE")
    assert not _in_motion(n)


def test_no_status_change_while_disconnected():
    n, b = _moving()
    b.set_status(dora_nav_status(goal=("g1", "SUCCEEDED")), age_s=5.0)  # old status
    n.poll_dora_nav()
    assert _in_motion(n)


def test_dora_nav_estop_raises_one_safety_event():
    n, b = _moving()
    _show(n, b, "g1", "ACTIVE")
    assert n.drain_safety_events() == []
    _show(n, b, "g1", "CANCELED", estop=True)
    _show(n, b, "g1", "CANCELED", estop=True)
    events = n.drain_safety_events()
    assert [(e["kind"], e["reason"], e["source"]) for e in events] == [
        ("estop", "dora_nav:estop", "dora_nav")
    ]
    assert not _in_motion(n)


def test_no_dora_nav_estop_event_when_nav_base_estopped_itself():
    n, b = _moving()
    n.dispatch("robot.estop", {"reason": "octos"})
    n.drain_safety_events()
    _show(n, b, "g1", "CANCELED", estop=True)
    assert n.drain_safety_events() == []
